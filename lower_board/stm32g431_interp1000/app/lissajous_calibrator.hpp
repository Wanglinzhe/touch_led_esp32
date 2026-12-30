#ifndef LISSAJOUS_CALIBRATOR_HPP
#define LISSAJOUS_CALIBRATOR_HPP

#include <cmath>
#include <cstdint>
#include <cstring>

#include "interp_config.hpp"

namespace grating::interp1000 {

/**
 * Real-time 5-parameter Heydemann Lissajous ellipse calibrator.
 *
 * Model:
 *   S_raw = o_s + A_s * sin(theta)
 *   C_raw = o_c + A_c * cos(theta + delta)
 *         = o_c + A_c * (cos(delta)*cos(theta) - sin(delta)*sin(theta))
 *
 * Inverse correction (pure integer Q14 in ISR):
 *   s_cal = ((S_raw - o_s) * gain_sin_q14 + 8192) >> 14        -> R * sin(theta)
 *   c_cal = ((C_raw - o_c) * gain_cos_q14 + 8192) >> 14
 *           + ((s_cal * phase_k_q14 + 8192) >> 14)             -> R * cos(theta)
 * where:
 *   gain_sin_q14 = (kTargetRadius / A_s) * 16384
 *   gain_cos_q14 = (kTargetRadius / (A_c * cos(delta))) * 16384
 *   phase_k_q14  = tan(delta) * 16384
 *
 * Background fitting collects 32 uniform angular sectors (11.25 deg each)
 * so pauses/non-uniform speed never bias the direct algebraic ellipse fit.
 */
class OnlineLissajousCalibrator {
public:
    static constexpr uint32_t kNumSectors       = 32U;
    static constexpr uint32_t kFullSectorMask   = 0xFFFFFFFFU;
    static constexpr uint32_t kRefitHitInterval = 64U;
    /* Reject samples exceeding 30 deg/sample (~2.1 kHz @ 25 kHz cal feed rate) to prevent aliasing */
    static constexpr int32_t  kMaxStepQ31       = 357913941;

    OnlineLissajousCalibrator() { reset(); }

    void reset() {
        params_ = HeydemannParams{};
        sector_mask_ = 0U;
        sector_updates_ = 0U;
        last_fit_updates_ = 0U;
        last_sector_bin_ = 0xFFU;
        prev_sector_bin_ = 0xFFU;
        last_sample_phase_q31_ = 0;
        has_last_sample_ = false;
        running_rad_q4_ = 0U;
        rad_outlier_streak_ = 0U;
        fit_ready_ = false;
        std::memset(sector_sin_q3_, 0, sizeof(sector_sin_q3_));
        std::memset(sector_cos_q3_, 0, sizeof(sector_cos_q3_));
    }

    void resetCollection() {
        sector_mask_ = 0U;
        sector_updates_ = 0U;
        last_fit_updates_ = 0U;
        last_sector_bin_ = 0xFFU;
        prev_sector_bin_ = 0xFFU;
        last_sample_phase_q31_ = 0;
        has_last_sample_ = false;
        running_rad_q4_ = 0U;
        rad_outlier_streak_ = 0U;
        fit_ready_ = false;
        std::memset(sector_sin_q3_, 0, sizeof(sector_sin_q3_));
        std::memset(sector_cos_q3_, 0, sizeof(sector_cos_q3_));
    }

    void loadParams(int16_t off_s, int16_t off_c,
                    int32_t gain_s_q14, int32_t gain_c_q14, int32_t phase_k_q14,
                    bool valid) {
        params_.offset_sin   = off_s;
        params_.offset_cos   = off_c;
        params_.gain_sin_q14 = gain_s_q14;
        params_.gain_cos_q14 = gain_c_q14;
        params_.phase_k_q14  = phase_k_q14;
        params_.valid        = valid;
        if (valid && (gain_s_q14 > 0) && (gain_c_q14 > 0)) {
            const double tan_d = static_cast<double>(phase_k_q14) / 16384.0;
            const double cos_d = 1.0 / std::sqrt(1.0 + tan_d * tan_d);
            params_.amp_sin = static_cast<float>((static_cast<double>(kTargetRadius) * 16384.0) /
                                                 static_cast<double>(gain_s_q14));
            params_.amp_cos = static_cast<float>((static_cast<double>(kTargetRadius) * 16384.0) /
                                                 (static_cast<double>(gain_c_q14) * cos_d));
            params_.phase_err_deg = static_cast<float>(std::atan(tan_d) * (180.0 / 3.14159265358979323846));
        }
    }

    /** Fast integer Q14 correction suitable for 100 kHz ADC ISR. */
    inline void apply(int16_t raw_sin, int16_t raw_cos, bool bypass,
                      int16_t &cal_sin, int16_t &cal_cos) const {
        if (bypass || !params_.valid) {
            cal_sin = raw_sin;
            cal_cos = raw_cos;
            return;
        }
        const int32_t s0 = static_cast<int32_t>(raw_sin) - static_cast<int32_t>(params_.offset_sin);
        const int32_t c0 = static_cast<int32_t>(raw_cos) - static_cast<int32_t>(params_.offset_cos);

        const int32_t s_q = (s0 * params_.gain_sin_q14 + 8192) >> 14;
        const int32_t c_g = (c0 * params_.gain_cos_q14 + 8192) >> 14;
        const int32_t c_q = c_g + ((s_q * params_.phase_k_q14 + 8192) >> 14);

        cal_sin = saturate14(s_q);
        cal_cos = saturate14(c_q);
    }

    /** Collect raw sample into one of 32 uniform angular sectors (ISR-safe, integer only). */
    inline void feedSample(int16_t raw_sin, int16_t raw_cos,
                           int32_t rough_phase_q31, uint16_t rough_radius,
                           CalMode mode) {
        if ((mode != CalMode::AutoOnline) || (rough_radius < kCalCollectMinRad)) {
            has_last_sample_ = false;
            return;
        }

        /* 1. Speed / aliasing guard: skip samples jumping > 30 deg/sample */
        if (has_last_sample_) {
            const int32_t dphi = static_cast<int32_t>(
                static_cast<uint32_t>(rough_phase_q31) - static_cast<uint32_t>(last_sample_phase_q31_));
            const int32_t abs_dphi = (dphi < 0) ? (0 - dphi) : dphi;
            last_sample_phase_q31_ = rough_phase_q31;
            if (abs_dphi > kMaxStepQ31) {
                return;
            }
        } else {
            last_sample_phase_q31_ = rough_phase_q31;
            has_last_sample_ = true;
        }

        /* 2. Transient radius-dropout / spike rejection (+/-25% vs running radius)
         * with sustained airgap-shift recovery (prevents permanent deadlock on small circle). */
        const uint32_t r_q4 = static_cast<uint32_t>(rough_radius) << 4U;
        if (running_rad_q4_ == 0U) {
            running_rad_q4_ = r_q4;
            rad_outlier_streak_ = 0U;
        } else {
            const uint32_t avg_r = running_rad_q4_ >> 4U;
            const uint32_t lo_r  = (avg_r * 6U) >> 3U;   /* 75% zero-div lower bound */
            const uint32_t hi_r  = (avg_r * 10U) >> 3U;  /* 125% zero-div upper bound */
            if ((rough_radius < lo_r) || (rough_radius > hi_r)) {
                if (++rad_outlier_streak_ >= 8U) {
                    /* Sustained real amplitude shift: re-anchor and restart partial sectors
                     * without wiping active params_ so two different-sized circles never mix. */
                    running_rad_q4_     = r_q4;
                    rad_outlier_streak_ = 0U;
                    sector_mask_        = 0U;
                    sector_updates_     = 0U;
                    last_fit_updates_   = 0U;
                    last_sector_bin_    = 0xFFU;
                    prev_sector_bin_    = 0xFFU;
                    fit_ready_          = false;
                }
                return;
            }
            rad_outlier_streak_ = 0U;
            const int32_t dr = static_cast<int32_t>(r_q4) - static_cast<int32_t>(running_rad_q4_);
            running_rad_q4_ = static_cast<uint32_t>(static_cast<int32_t>(running_rad_q4_) + (dr >> 4));
        }

        const uint32_t bin = static_cast<uint32_t>(rough_phase_q31) >> 27U;  /* 0..31 */
        const uint32_t bit = (1U << bin);
        const bool is_first = (sector_mask_ & bit) == 0U;
        const bool is_new_sector = (static_cast<uint8_t>(bin) != last_sector_bin_);

        if (is_first || is_new_sector) {
            const int32_t s_q3 = static_cast<int32_t>(raw_sin) * 8;
            const int32_t c_q3 = static_cast<int32_t>(raw_cos) * 8;
            if (is_first) {
                sector_sin_q3_[bin] = s_q3;
                sector_cos_q3_[bin] = c_q3;
                sector_mask_ |= bit;
            } else {
                /* EMA alpha = 1/8 */
                sector_sin_q3_[bin] += (s_q3 - sector_sin_q3_[bin]) >> 3;
                sector_cos_q3_[bin] += (c_q3 - sector_cos_q3_[bin]) >> 3;
            }
            if (is_new_sector) {
                const bool moved_past_prev = (static_cast<uint8_t>(bin) != prev_sector_bin_);
                prev_sector_bin_ = last_sector_bin_;
                last_sector_bin_ = static_cast<uint8_t>(bin);
                if (moved_past_prev) {
                    sector_updates_++;
                    if (sector_mask_ == kFullSectorMask) {
                        if (!params_.valid || ((sector_updates_ - last_fit_updates_) >= kRefitHitInterval)) {
                            fit_ready_ = true;
                        }
                    }
                } else if ((sector_mask_ == kFullSectorMask) && !params_.valid) {
                    fit_ready_ = true;
                }
            }
        }
    }

    bool fitReady() const { return fit_ready_; }
    uint32_t sectorMask() const { return sector_mask_; }
    const HeydemannParams &params() const { return params_; }

    /**
     * Exact 5-parameter algebraic conic fit run from main loop:
     *   a*u^2 + b*u*v + c*v^2 + d*u + e*v = 1
     * Uses normalized coordinates for optimal numerical conditioning.
     */
    bool runFit(HeydemannParams &out) {
        if (sector_mask_ != kFullSectorMask) {
            return false;
        }

        double s_pts[kNumSectors];
        double c_pts[kNumSectors];
        for (uint32_t i = 0U; i < kNumSectors; ++i) {
            s_pts[i] = static_cast<double>(sector_sin_q3_[i]) * 0.125;
            c_pts[i] = static_cast<double>(sector_cos_q3_[i]) * 0.125;
        }
        fit_ready_ = false;
        last_fit_updates_ = sector_updates_;

        /* 1. Compute mean and RMS scale */
        double mean_s = 0.0;
        double mean_c = 0.0;
        for (uint32_t i = 0U; i < kNumSectors; ++i) {
            mean_s += s_pts[i];
            mean_c += c_pts[i];
        }
        mean_s /= static_cast<double>(kNumSectors);
        mean_c /= static_cast<double>(kNumSectors);

        double var_s = 0.0;
        double var_c = 0.0;
        for (uint32_t i = 0U; i < kNumSectors; ++i) {
            const double ds = s_pts[i] - mean_s;
            const double dc = c_pts[i] - mean_c;
            var_s += ds * ds;
            var_c += dc * dc;
        }
        const double rms_s = std::sqrt(var_s / static_cast<double>(kNumSectors));
        const double rms_c = std::sqrt(var_c / static_cast<double>(kNumSectors));
        const double r_scale = (rms_s > rms_c) ? rms_s : rms_c;
        if (r_scale < 50.0) {
            return false;
        }

        /* 2. Build 5x5 symmetric normal equations (M^T M) p = M^T 1 */
        double ata[5][6]{};
        for (uint32_t i = 0U; i < kNumSectors; ++i) {
            const double u = (s_pts[i] - mean_s) / r_scale;
            const double v = (c_pts[i] - mean_c) / r_scale;
            const double row[5] = { u * u, u * v, v * v, u, v };
            for (int r = 0; r < 5; ++r) {
                for (int c = 0; c < 5; ++c) {
                    ata[r][c] += row[r] * row[c];
                }
                ata[r][5] += row[r];
            }
        }

        /* 3. Gauss-Jordan elimination with partial pivoting */
        for (int col = 0; col < 5; ++col) {
            int piv = col;
            double max_abs = std::fabs(ata[col][col]);
            for (int r = col + 1; r < 5; ++r) {
                const double v = std::fabs(ata[r][col]);
                if (v > max_abs) {
                    max_abs = v;
                    piv = r;
                }
            }
            if (max_abs < 1e-12) {
                return false;
            }
            if (piv != col) {
                for (int k = col; k < 6; ++k) {
                    const double tmp = ata[col][k];
                    ata[col][k] = ata[piv][k];
                    ata[piv][k] = tmp;
                }
            }
            const double diag = ata[col][col];
            for (int k = col; k < 6; ++k) {
                ata[col][k] /= diag;
            }
            for (int r = 0; r < 5; ++r) {
                if (r == col) {
                    continue;
                }
                const double factor = ata[r][col];
                for (int k = col; k < 6; ++k) {
                    ata[r][k] -= factor * ata[col][k];
                }
            }
        }

        const double a = ata[0][5];
        const double b = ata[1][5];
        const double c = ata[2][5];
        const double d = ata[3][5];
        const double e = ata[4][5];

        /* 4. Check ellipse invariants */
        const double delta = 4.0 * a * c - b * b;
        if ((a <= 0.0) || (c <= 0.0) || (delta <= 1e-9)) {
            return false;
        }

        /* Note: for S = As*sin(t), C = Ac*cos(t+delta), eliminating t gives:
         *   (S/As)^2 + (2*sin(delta)/(As*Ac))*S*C + (C/Ac)^2 = cos^2(delta)
         * So b / (2*sqrt(a*c)) = +sin(delta). */
        const double sin_delta = b / (2.0 * std::sqrt(a * c));
        if (std::fabs(sin_delta) > 0.50) {  /* Reject > +/-30 deg non-orthogonality */
            return false;
        }

        const double u0 = (b * e - 2.0 * c * d) / delta;
        const double v0 = (b * d - 2.0 * a * e) / delta;
        const double k_val = 1.0 + a * u0 * u0 + b * u0 * v0 + c * v0 * v0;
        if (k_val <= 1e-9) {
            return false;
        }

        const double off_s = mean_s + u0 * r_scale;
        const double off_c = mean_c + v0 * r_scale;
        const double amp_s = r_scale * std::sqrt((4.0 * c * k_val) / delta);
        const double amp_c = r_scale * std::sqrt((4.0 * a * k_val) / delta);

        if ((amp_s < 200.0) || (amp_s > 12000.0) ||
            (amp_c < 200.0) || (amp_c > 12000.0) ||
            (std::fabs(off_s) > 4000.0) || (std::fabs(off_c) > 4000.0)) {
            return false;
        }
        const double ratio = amp_s / amp_c;
        if ((ratio < 0.5) || (ratio > 2.0)) {
            return false;
        }

        const double cos_delta = std::sqrt(1.0 - sin_delta * sin_delta);
        const double tan_delta = sin_delta / cos_delta;

        const double gs_f = (static_cast<double>(kTargetRadius) / amp_s) * 16384.0;
        const double gc_f = (static_cast<double>(kTargetRadius) / (amp_c * cos_delta)) * 16384.0;
        const double pk_f = tan_delta * 16384.0;
        if ((gs_f < 4096.0) || (gs_f > 65536.0) || (gc_f < 4096.0) || (gc_f > 65536.0)) {
            return false;
        }

        /* 5. Post-fit normalized radial RMS residual check (strict 3.5% gate) */
        double err_sq_sum = 0.0;
        for (uint32_t i = 0U; i < kNumSectors; ++i) {
            const double sn = (s_pts[i] - off_s) / amp_s;
            const double cn = ((c_pts[i] - off_c) / (amp_c * cos_delta)) + sn * tan_delta;
            const double rad = std::sqrt(sn * sn + cn * cn);
            const double dr = rad - 1.0;
            err_sq_sum += dr * dr;
        }
        const double rms_pct = std::sqrt(err_sq_sum / static_cast<double>(kNumSectors)) * 100.0;
        if (rms_pct > 3.5) {
            return false;
        }

        /* Quality monotonicity guard: never let a noisy sweep degrade a clean lock */
        if (params_.valid && (rms_pct > (static_cast<double>(params_.fit_rms_pct) + 1.0)) && (rms_pct > 1.5)) {
            return false;
        }

        HeydemannParams candidate{};
        candidate.amp_sin       = static_cast<float>(amp_s);
        candidate.amp_cos       = static_cast<float>(amp_c);
        candidate.phase_err_deg = static_cast<float>(std::asin(sin_delta) *
                                                     (180.0 / 3.14159265358979323846));
        candidate.fit_rms_pct   = static_cast<float>(rms_pct);
        candidate.valid         = true;
        candidate.fit_count     = params_.fit_count + 1U;

        if (!params_.valid) {
            /* First valid lock: adopt immediately */
            candidate.offset_sin   = static_cast<int16_t>(std::lround(off_s));
            candidate.offset_cos   = static_cast<int16_t>(std::lround(off_c));
            candidate.gain_sin_q14 = static_cast<int32_t>(std::lround(gs_f));
            candidate.gain_cos_q14 = static_cast<int32_t>(std::lround(gc_f));
            candidate.phase_k_q14  = static_cast<int32_t>(std::lround(pk_f));
        } else {
            /* Smooth refinement (8% new) when steady; faster (35% new) on clean >15% airgap shift */
            const bool amp_shifted = (rms_pct < 1.5) && (params_.amp_sin > 1.0f) &&
                                     (std::fabs(amp_s - static_cast<double>(params_.amp_sin)) >
                                      0.15 * static_cast<double>(params_.amp_sin));
            const double kBlend = amp_shifted ? 0.35 : 0.08;
            const double kKeep  = 1.0 - kBlend;
            candidate.offset_sin   = static_cast<int16_t>(std::lround(kBlend * off_s + kKeep * params_.offset_sin));
            candidate.offset_cos   = static_cast<int16_t>(std::lround(kBlend * off_c + kKeep * params_.offset_cos));
            candidate.gain_sin_q14 = static_cast<int32_t>(std::lround(kBlend * gs_f  + kKeep * params_.gain_sin_q14));
            candidate.gain_cos_q14 = static_cast<int32_t>(std::lround(kBlend * gc_f  + kKeep * params_.gain_cos_q14));
            candidate.phase_k_q14  = static_cast<int32_t>(std::lround(kBlend * pk_f  + kKeep * params_.phase_k_q14));
        }

        out = candidate;
        return true;
    }

    /** Commit fitted params (caller holds IRQ guard on MCU). */
    void commitParams(const HeydemannParams &p) {
        params_ = p;
    }

private:
    static inline int16_t saturate14(int32_t v) {
        if (v > 16383)  { return 16383; }
        if (v < -16383) { return -16383; }
        return static_cast<int16_t>(v);
    }

    HeydemannParams params_{};
    int32_t  sector_sin_q3_[kNumSectors]{};
    int32_t  sector_cos_q3_[kNumSectors]{};
    uint32_t sector_mask_           = 0U;
    uint32_t sector_updates_        = 0U;
    uint32_t last_fit_updates_      = 0U;
    uint8_t  last_sector_bin_       = 0xFFU;
    uint8_t  prev_sector_bin_       = 0xFFU;
    int32_t  last_sample_phase_q31_ = 0;
    bool     has_last_sample_       = false;
    uint32_t running_rad_q4_        = 0U;
    uint8_t  rad_outlier_streak_    = 0U;
    bool     fit_ready_             = false;
};

}  // namespace grating::interp1000

#endif  // LISSAJOUS_CALIBRATOR_HPP
