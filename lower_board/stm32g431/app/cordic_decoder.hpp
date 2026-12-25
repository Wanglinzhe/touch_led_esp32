#ifndef GRATING_LOWER_CORDIC_DECODER_HPP
#define GRATING_LOWER_CORDIC_DECODER_HPP

#include <climits>
#include <cstdint>

#include "board_hal.hpp"

extern "C" {
#include "lower_link_protocol.h"
}

namespace grating::lower {

/**
 * 1Vpp optical grating CORDIC interpolator, Lissajous amplitude analyzer,
 * zero-point manager, and forward/reverse direction detector (C++17, zero heap).
 *
 * Design notes:
 *   - Uses IBoardHal::cordicPhaseModulus() (STM32G431 hardware CORDIC in
 *     zero-overhead mode, ~6 cycles @ 170 MHz) to extract simultaneous
 *     phase_q31 (atan2(sin, cos) / pi) and Euclidean radius sqrt(sin^2 + cos^2).
 *   - Lissajous amplitude vpp_avg_mv is computed directly from CORDIC modulus,
 *     making readhead air-gap alignment accurate even when the scale is
 *     completely stationary at any electrical phase angle.
 *   - Sliding-window peak-to-peak statistics (sin_vpp_mv, cos_vpp_mv,
 *     radius_min_mv, radius_max_mv) expose channel balance and circle roundness
 *     during slow or fast movement.
 *   - Phase unwrapping uses signed 32-bit two's-complement wraparound
 *     (phase_now - phase_prev) accumulated into 64-bit Q32 electrical cycles.
 *   - zeroPosition() latches zero_phase_64_ = accum_phase_64_ so the current
 *     interpolated position immediately becomes 0 regardless of phase angle.
 *   - Direction detection applies angular hysteresis (1/256 cycle ~ 1.4 deg)
 *     plus idle timeout to cleanly report +1 (正相), -1 (反相), or 0 (静止).
 */
class CordicDecoder {
public:
    struct ScaleConfig {
        uint32_t adc_lsb_nv;          /* STM32G431 14-bit diff @ 2.5V VREFBUF: 305176 */
        uint32_t afe_gain_milli;      /* THS4521 AFE differential gain x1000:  3000   */
        uint16_t min_lock_counts;     /* Radius threshold (~50 mVpp) to lock tracking */
        uint16_t vpp_lost_mv;         /* < 100 mV: signal lost                        */
        uint16_t vpp_weak_mv;         /* < 700 mV (1Vpp) / < 600 mVpp (TTL): weak     */
        uint16_t vpp_ok_min_mv;       /* Optimal green band lower bound (850 mV 1Vpp) */
        uint16_t vpp_ok_max_mv;       /* Optimal green band upper bound (1150 mV 1Vpp)*/
        uint16_t vpp_clip_mv;         /* > 1300 mV (1Vpp) / > 2700 mVpp (TTL): clip   */
        int16_t  adc_clip_counts;     /* |ADC code| >= 7800 -> ADC near saturation    */
        uint32_t amp_window_samples;  /* Peak-to-peak refresh window (25000 = 0.5 s)  */
        uint32_t idle_timeout_samples;/* Motion stop timeout (2500 = 50 ms @ 50 kHz)  */
        uint8_t  vpp_iir_shift;       /* IIR alpha = 1 / 2^shift (5 @ 50kHz, 2 @ 50Hz)*/
        uint16_t vpp_comp_thresh_mv;  /* Apply additive comp only when raw vpp >= thresh (0 = off) */
        uint16_t vpp_comp_add_mv;     /* Additive comp in vpp units (TTL: 2*150=300mV -> +0.15V R) */
    };

    static constexpr int32_t  kDirHysteresisQ31 = (1 << 24); /* 1/256 cycle (~1.4 deg) */

    static constexpr ScaleConfig defaultConfig() {
        return ScaleConfig{
            305176U,  /* 5.0 V / 16384 = 305.176 uV/LSB */
            3000U,    /* 3.0x THS4521 gain              */
            250U,     /* ~51 mVpp minimum lock radius   */
            100U,     /* < 0.10 V -> LOST               */
            700U,     /* < 0.70 V -> WEAK (PWM21)       */
            850U,     /* 0.85 V green OK lower bound    */
            1150U,    /* 1.15 V green OK upper bound    */
            1300U,    /* > 1.30 V -> CLIP (PWM21)       */
            7800,     /* ~95% of +-8192 14-bit span     */
            25000U,   /* 0.5 s @ 50 kHz                 */
            2500U,    /* 50 ms @ 50 kHz                 */
            5U,       /* alpha = 1/32 (~0.64 ms @ 50kHz)*/
            0U,       /* No offset compensation in 1Vpp */
            0U        /* No offset compensation in 1Vpp */
        };
    }

    /**
     * Scale configuration for TTL readhead's internal STC32 12-bit ADC
     * (A+ - A-, B+ - B- over 3.3 V reference, polled via J2 USART3 at ~50 Hz).
     */
    static constexpr ScaleConfig stc32Config() {
        return ScaleConfig{
            805861U,  /* 3.3 V / 4095 = 805.861 uV/LSB  */
            1000U,    /* 1.0x direct bridge output      */
            40U,      /* ~64 mVpp minimum lock radius   */
            200U,     /* R < 100 mV -> LOST             */
            1400U,    /* R < 700 mV -> WEAK             */
            1700U,    /* R >= 850 mV green OK lower     */
            2300U,    /* R <= 1150 mV green OK upper    */
            2600U,    /* R > 1300 mV -> CLIP (1400..1699 & 2301..2600 -> USABLE blue) */
            3900,     /* ~95% of +-4095 12-bit diff     */
            500U,     /* 0.5 s @ 1 ms smoothed tick     */
            50U,      /* 50 ms @ 1 ms tick              */
            3U,       /* alpha = 1/8 (~8 ms IIR)        */
            800U,     /* Gate: raw R >= 400 mV (0.40 V) -> 2*400 = 800 mVpp */
            300U      /* Comp: +150 mV (+0.15 V) on R   -> 2*150 = 300 mVpp */
        };
    }

    CordicDecoder() : cfg_(defaultConfig()) {
        initScaleFactors();
        reset();
    }
    explicit CordicDecoder(const ScaleConfig &cfg) : cfg_(cfg) {
        initScaleFactors();
        reset();
    }

    void reset() {
        interp_ = LOWER_INTERP_1VPP_DEFAULT;
        invert_dir_ = false;
        locked_ = false;
        prev_phase_q31_ = 0;
        accum_phase_64_ = 0;
        zero_phase_64_ = 0;
        phase_u16_ = 0U;
        radius_counts_ = 0U;
        vpp_iir_q8_ = 0U;
        vpp_avg_mv_ = 0U;
        dir_accum_ = 0;
        idle_samples_ = 0U;
        dir_ = LOWER_DIR_STOPPED;
        moving_ = false;
        adc_clipped_ = false;
        resetAmpStats();
    }

    void setInterpolation(uint16_t interp) {
        if (interp < LOWER_INTERP_1VPP_MIN) {
            interp = LOWER_INTERP_1VPP_MIN;
        } else if (interp > LOWER_INTERP_1VPP_MAX) {
            interp = LOWER_INTERP_1VPP_MAX;
        }
        interp_ = interp;
    }

    uint16_t interpolation() const { return interp_; }

    void setInvertDirection(bool invert) {
        if (invert_dir_ != invert) {
            invert_dir_ = invert;
            dir_accum_ = -dir_accum_;
            dir_ = static_cast<int8_t>(-dir_);
        }
    }

    /** Latch current continuous phase as zero so position() immediately == 0. */
    void zeroPosition() {
        zero_phase_64_ = accum_phase_64_;
        dir_accum_ = 0;
        idle_samples_ = 0U;
        dir_ = LOWER_DIR_STOPPED;
        moving_ = false;
    }

    /** Reset Lissajous peak-to-peak / min-max statistics window for fresh alignment. */
    void resetAmpStats() {
        cur_win_.reset();
        prev_win_.reset();
        has_prev_win_ = false;
        cyc_primed_ = false;
        cyc_start_phase64_ = 0;
        cyc_sector_mask_ = 0U;
        cyc_sin_min_ = 32767;
        cyc_sin_max_ = -32768;
        cyc_cos_min_ = 32767;
        cyc_cos_max_ = -32768;
        has_complete_cyc_ = false;
        held_sin_min_ = 0;
        held_sin_max_ = 0;
        held_cos_min_ = 0;
        held_cos_max_ = 0;
        tv_a_iir_q8_ = 0;
        tv_b_iir_q8_ = 0;
        tv_a_permille_ = LOWER_TV_INVALID;
        tv_b_permille_ = LOWER_TV_INVALID;
    }

    /**
     * Feed one synchronous 1Vpp (sin, cos) sample (called at full 50 kHz ADC rate).
     * Runs hardware CORDIC PHASE+MODULUS, unwraps phase, updates direction and
     * Lissajous amplitude statistics.
     */
    void update(int16_t sin_val, int16_t cos_val, IBoardHal &hal) {
        int32_t phase_q31 = 0;
        uint16_t radius = 0U;
        hal.cordicPhaseModulus(cos_val, sin_val, phase_q31, radius);

        radius_counts_ = radius;
        const uint16_t inst_vpp_mv = applyAmplitudeComp(radiusToVppMv(radius));

        /* Rate-matched IIR smoothing (alpha = 1/2^vpp_iir_shift) for steady yet responsive readout */
        if (vpp_iir_q8_ == 0U) {
            vpp_iir_q8_ = static_cast<uint32_t>(inst_vpp_mv) << 8U;
        } else {
            const int32_t target_q8 = static_cast<int32_t>(static_cast<uint32_t>(inst_vpp_mv) << 8U);
            const int32_t diff = target_q8 - static_cast<int32_t>(vpp_iir_q8_);
            vpp_iir_q8_ = static_cast<uint32_t>(
                static_cast<int32_t>(vpp_iir_q8_) + (diff >> cfg_.vpp_iir_shift));
        }
        vpp_avg_mv_ = static_cast<uint16_t>((vpp_iir_q8_ + 128U) >> 8U);

        const bool sample_clipped =
            (sin_val >= cfg_.adc_clip_counts) || (sin_val <= -cfg_.adc_clip_counts) ||
            (cos_val >= cfg_.adc_clip_counts) || (cos_val <= -cfg_.adc_clip_counts);
        adc_clipped_ = sample_clipped;

        /* Sliding-window peak-to-peak, roundness and latched clip statistics */
        cur_win_.feed(sin_val, cos_val, inst_vpp_mv, sample_clipped);
        if (cur_win_.count >= cfg_.amp_window_samples) {
            prev_win_ = cur_win_;
            has_prev_win_ = true;
            cur_win_.reset();
        }

        /* Unsigned 0..65535 angle mapping [0, 360 deg) */
        phase_u16_ = static_cast<uint16_t>(static_cast<uint32_t>(phase_q31) >> 16U);

        /* Lock & phase unwrapping only when signal is above noise floor */
        if (radius < cfg_.min_lock_counts) {
            locked_ = false;
            cyc_primed_ = false;
            dir_accum_ = 0;
            dir_ = LOWER_DIR_STOPPED;
            moving_ = false;
            return;
        }

        if (!locked_) {
            locked_ = true;
            prev_phase_q31_ = phase_q31;
            /* Keep accum_phase_64_ continuous across transient dropouts */
            return;
        }

        /* Two's-complement 32-bit wraparound yields exact signed delta in [-pi, +pi). */
        int32_t dphi = static_cast<int32_t>(
            static_cast<uint32_t>(phase_q31) - static_cast<uint32_t>(prev_phase_q31_));
        prev_phase_q31_ = phase_q31;

        if (invert_dir_) {
            dphi = (dphi == INT32_MIN) ? INT32_MAX : -dphi;
        }

        accum_phase_64_ += static_cast<int64_t>(dphi);

        /* Track complete 360-deg Lissajous circle (= 1 full 20 um grating pitch) for TV A / TV B */
        if (!cyc_primed_) {
            cyc_primed_ = true;
            cyc_start_phase64_ = accum_phase_64_;
            cyc_sector_mask_ = 0U;
            cyc_sin_min_ = sin_val;
            cyc_sin_max_ = sin_val;
            cyc_cos_min_ = cos_val;
            cyc_cos_max_ = cos_val;
        } else {
            if (sin_val < cyc_sin_min_) { cyc_sin_min_ = sin_val; }
            if (sin_val > cyc_sin_max_) { cyc_sin_max_ = sin_val; }
            if (cos_val < cyc_cos_min_) { cyc_cos_min_ = cos_val; }
            if (cos_val > cyc_cos_max_) { cyc_cos_max_ = cos_val; }
        }
        cyc_sector_mask_ |= static_cast<uint16_t>(1U << (phase_u16_ >> 12U));
        const int64_t cyc_dph = accum_phase_64_ - cyc_start_phase64_;
        const uint64_t cyc_abs = (cyc_dph < 0) ? static_cast<uint64_t>(-cyc_dph)
                                               : static_cast<uint64_t>(cyc_dph);
        if ((cyc_sector_mask_ == 0xFFFFU) && (cyc_abs >= (1ULL << 32U))) {
            held_sin_min_ = cyc_sin_min_;
            held_sin_max_ = cyc_sin_max_;
            held_cos_min_ = cyc_cos_min_;
            held_cos_max_ = cyc_cos_max_;
            has_complete_cyc_ = true;

            const uint16_t inst_tva = computeSineDutyPermille(cyc_sin_min_, cyc_sin_max_);
            const uint16_t inst_tvb = computeSineDutyPermille(cyc_cos_min_, cyc_cos_max_);
            if (inst_tva <= 1000U) {
                const int32_t ta_q8 = static_cast<int32_t>(inst_tva) * 256;
                tv_a_iir_q8_ = (tv_a_permille_ > 1000U) ? ta_q8
                                                        : (tv_a_iir_q8_ + (ta_q8 - tv_a_iir_q8_) / 4);
                tv_a_permille_ = static_cast<uint16_t>((tv_a_iir_q8_ + 128) / 256);
            }
            if (inst_tvb <= 1000U) {
                const int32_t tb_q8 = static_cast<int32_t>(inst_tvb) * 256;
                tv_b_iir_q8_ = (tv_b_permille_ > 1000U) ? tb_q8
                                                        : (tv_b_iir_q8_ + (tb_q8 - tv_b_iir_q8_) / 4);
                tv_b_permille_ = static_cast<uint16_t>((tv_b_iir_q8_ + 128) / 256);
            }
            resetInProgressCircle(accum_phase_64_);
        }

        /* Direction detection with hysteresis and idle timeout */
        dir_accum_ += static_cast<int64_t>(dphi);
        if (dir_accum_ >= static_cast<int64_t>(kDirHysteresisQ31)) {
            dir_ = LOWER_DIR_FORWARD;
            moving_ = true;
            dir_accum_ = 0;
            idle_samples_ = 0U;
        } else if (dir_accum_ <= -static_cast<int64_t>(kDirHysteresisQ31)) {
            dir_ = LOWER_DIR_REVERSE;
            moving_ = true;
            dir_accum_ = 0;
            idle_samples_ = 0U;
        } else {
            if (idle_samples_ < cfg_.idle_timeout_samples) {
                idle_samples_++;
            } else {
                dir_ = LOWER_DIR_STOPPED;
                moving_ = false;
                dir_accum_ = 0;
                idle_samples_ = 0U;
            }
        }
    }

    /**
     * Amplitude-only update for TTL mode: feeds a millisecond-window-smoothed
     * STC32 modulus radius without relying on STC32 phase.
     */
    void updateAmplitudeFromRadius(uint16_t radius_counts, bool clipped) {
        radius_counts_ = radius_counts;
        const uint16_t inst_vpp_mv = applyAmplitudeComp(radiusToVppMv(radius_counts));
        if (vpp_iir_q8_ == 0U) {
            vpp_iir_q8_ = static_cast<uint32_t>(inst_vpp_mv) << 8U;
        } else {
            const int32_t target_q8 = static_cast<int32_t>(static_cast<uint32_t>(inst_vpp_mv) << 8U);
            const int32_t diff = target_q8 - static_cast<int32_t>(vpp_iir_q8_);
            vpp_iir_q8_ = static_cast<uint32_t>(
                static_cast<int32_t>(vpp_iir_q8_) + (diff >> cfg_.vpp_iir_shift));
        }
        vpp_avg_mv_ = static_cast<uint16_t>((vpp_iir_q8_ + 128U) >> 8U);
        adc_clipped_ = clipped;

        cur_win_.feed(0, 0, inst_vpp_mv, clipped);
        if (cur_win_.count >= cfg_.amp_window_samples) {
            prev_win_ = cur_win_;
            has_prev_win_ = true;
            cur_win_.reset();
        }
        locked_ = (radius_counts >= cfg_.min_lock_counts);
    }

    /** Override display phase and motion flag (used for velocity-simulated TTL circle). */
    void setDisplayPhase(uint16_t phase_u16, bool moving) {
        phase_u16_ = phase_u16;
        moving_ = moving;
    }

    /** Relative interpolated 1Vpp count (0 immediately after zeroPosition()). */
    int32_t position() const {
        return scalePhase(accum_phase_64_ - zero_phase_64_, interp_);
    }

    /** Signed relative full electrical cycles (truncation toward zero). */
    int32_t cycles() const {
        const int64_t rel = accum_phase_64_ - zero_phase_64_;
        const bool neg = (rel < 0);
        const uint64_t mag = neg ? static_cast<uint64_t>(-rel) : static_cast<uint64_t>(rel);
        const uint64_t whole = mag >> 32U;
        const int64_t signed_whole = neg ? -static_cast<int64_t>(whole) : static_cast<int64_t>(whole);
        if (signed_whole > INT32_MAX) { return INT32_MAX; }
        if (signed_whole < INT32_MIN) { return INT32_MIN; }
        return static_cast<int32_t>(signed_whole);
    }

    uint16_t phaseU16() const { return phase_u16_; }
    int64_t  accumPhase64() const { return accum_phase_64_; }
    uint16_t radiusCounts() const { return radius_counts_; }
    uint16_t vppAvgMv() const { return vpp_avg_mv_; }
    int8_t   direction() const { return dir_; }
    bool     isLocked() const { return locked_; }
    bool     isMoving() const { return moving_; }

    uint16_t sinVppMv() const { return spanToVppMv(effectiveSinSpan()); }
    uint16_t cosVppMv() const { return spanToVppMv(effectiveCosSpan()); }
    uint16_t tvAPermille() const { return tv_a_permille_; }
    uint16_t tvBPermille() const { return tv_b_permille_; }

    uint16_t radiusMinMv() const {
        if (has_prev_win_ && cur_win_.count > 0U) {
            return (prev_win_.r_min_mv < cur_win_.r_min_mv) ? prev_win_.r_min_mv : cur_win_.r_min_mv;
        }
        if (cur_win_.count > 0U) { return cur_win_.r_min_mv; }
        if (has_prev_win_) { return prev_win_.r_min_mv; }
        return 0U;
    }

    uint16_t radiusMaxMv() const {
        if (has_prev_win_ && cur_win_.count > 0U) {
            return (prev_win_.r_max_mv > cur_win_.r_max_mv) ? prev_win_.r_max_mv : cur_win_.r_max_mv;
        }
        if (cur_win_.count > 0U) { return cur_win_.r_max_mv; }
        if (has_prev_win_) { return prev_win_.r_max_mv; }
        return 0U;
    }

    uint8_t signalQuality() const {
        uint8_t flags = 0U;
        const bool any_clipped = adc_clipped_ || cur_win_.clipped ||
                                 (has_prev_win_ && prev_win_.clipped);
        if (vpp_avg_mv_ < cfg_.vpp_lost_mv) {
            flags |= LOWER_SIG_LOST;
        } else if (any_clipped || (vpp_avg_mv_ > cfg_.vpp_clip_mv)) {
            flags |= LOWER_SIG_CLIP;
        } else if (vpp_avg_mv_ < cfg_.vpp_weak_mv) {
            flags |= LOWER_SIG_WEAK;
        } else if ((vpp_avg_mv_ >= cfg_.vpp_ok_min_mv) && (vpp_avg_mv_ <= cfg_.vpp_ok_max_mv)) {
            flags |= LOWER_SIG_OK;
        } else {
            flags |= LOWER_SIG_USABLE;
        }
        if (moving_) { flags |= LOWER_SIG_MOVING; }
        if (locked_) { flags |= LOWER_SIG_CORDIC_LOCKED; }
        return flags;
    }

    /** Estimated SIN/COS DC offsets (counts) from the active Lissajous window (zero ISR cost). */
    int16_t sinOffsetCounts() const {
        int16_t mn = 0, mx = 0;
        if (!effectiveSinBounds(mn, mx)) { return 0; }
        return static_cast<int16_t>((static_cast<int32_t>(mn) + static_cast<int32_t>(mx)) / 2);
    }

    int16_t cosOffsetCounts() const {
        int16_t mn = 0, mx = 0;
        if (!effectiveCosBounds(mn, mx)) { return 0; }
        return static_cast<int16_t>((static_cast<int32_t>(mn) + static_cast<int32_t>(mx)) / 2);
    }

    bool effectiveSinBounds(int16_t &out_min, int16_t &out_max) const {
        if (has_complete_cyc_) {
            out_min = held_sin_min_;
            out_max = held_sin_max_;
            return true;
        }
        if (has_prev_win_ && cur_win_.count > 0U) {
            out_min = (prev_win_.sin_min < cur_win_.sin_min) ? prev_win_.sin_min : cur_win_.sin_min;
            out_max = (prev_win_.sin_max > cur_win_.sin_max) ? prev_win_.sin_max : cur_win_.sin_max;
            return true;
        }
        if (cur_win_.count > 0U) {
            out_min = cur_win_.sin_min;
            out_max = cur_win_.sin_max;
            return true;
        }
        if (has_prev_win_) {
            out_min = prev_win_.sin_min;
            out_max = prev_win_.sin_max;
            return true;
        }
        return false;
    }

    bool effectiveCosBounds(int16_t &out_min, int16_t &out_max) const {
        if (has_complete_cyc_) {
            out_min = held_cos_min_;
            out_max = held_cos_max_;
            return true;
        }
        if (has_prev_win_ && cur_win_.count > 0U) {
            out_min = (prev_win_.cos_min < cur_win_.cos_min) ? prev_win_.cos_min : cur_win_.cos_min;
            out_max = (prev_win_.cos_max > cur_win_.cos_max) ? prev_win_.cos_max : cur_win_.cos_max;
            return true;
        }
        if (cur_win_.count > 0U) {
            out_min = cur_win_.cos_min;
            out_max = cur_win_.cos_max;
            return true;
        }
        if (has_prev_win_) {
            out_min = prev_win_.cos_min;
            out_max = prev_win_.cos_max;
            return true;
        }
        return false;
    }

    /** Convert radius in ADC counts to input-referred mVpp using precomputed Q16 multiply (no 64-bit div in ISR). */
    uint16_t radiusToVppMv(uint16_t radius_counts) const {
        if (radius_to_mv_q16_ == 0U) { return 0U; }
        const uint64_t mv = (static_cast<uint64_t>(radius_counts) *
                             static_cast<uint64_t>(radius_to_mv_q16_) + 32768ULL) >> 16U;
        return (mv > 65535ULL) ? 65535U : static_cast<uint16_t>(mv);
    }

    /** Apply conditional additive amplitude compensation (0 when raw_vpp_mv < threshold). */
    uint16_t applyAmplitudeComp(uint16_t raw_vpp_mv) const {
        if ((cfg_.vpp_comp_add_mv == 0U) || (raw_vpp_mv < cfg_.vpp_comp_thresh_mv)) {
            return raw_vpp_mv;
        }
        const uint32_t comp = static_cast<uint32_t>(raw_vpp_mv) +
                              static_cast<uint32_t>(cfg_.vpp_comp_add_mv);
        return (comp > 65535U) ? 65535U : static_cast<uint16_t>(comp);
    }

    /** Convert peak-to-peak ADC span (max - min) to input-referred mVpp (Q16 fixed-point). */
    uint16_t spanToVppMv(uint32_t span_counts) const {
        if (span_to_mv_q16_ == 0U) { return 0U; }
        const uint64_t mv = (static_cast<uint64_t>(span_counts) *
                             static_cast<uint64_t>(span_to_mv_q16_) + 32768ULL) >> 16U;
        return (mv > 65535ULL) ? 65535U : static_cast<uint16_t>(mv);
    }

private:
    void initScaleFactors() {
        if (cfg_.afe_gain_milli == 0U) {
            radius_to_mv_q16_ = 0U;
            span_to_mv_q16_ = 0U;
            return;
        }
        const uint64_t denom = static_cast<uint64_t>(cfg_.afe_gain_milli) * 1000ULL;
        const uint64_t r_q16 = ((2ULL * static_cast<uint64_t>(cfg_.adc_lsb_nv) << 16U) + (denom / 2ULL)) / denom;
        const uint64_t s_q16 = ((static_cast<uint64_t>(cfg_.adc_lsb_nv) << 16U) + (denom / 2ULL)) / denom;
        radius_to_mv_q16_ = (r_q16 > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : static_cast<uint32_t>(r_q16);
        span_to_mv_q16_   = (s_q16 > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : static_cast<uint32_t>(s_q16);
    }

    struct AmpWindow {
        uint32_t count = 0U;
        int16_t  sin_min = 32767;
        int16_t  sin_max = -32768;
        int16_t  cos_min = 32767;
        int16_t  cos_max = -32768;
        uint16_t r_min_mv = 65535U;
        uint16_t r_max_mv = 0U;
        bool     clipped = false;

        void reset() {
            count = 0U;
            sin_min = 32767;
            sin_max = -32768;
            cos_min = 32767;
            cos_max = -32768;
            r_min_mv = 65535U;
            r_max_mv = 0U;
            clipped = false;
        }

        void feed(int16_t s, int16_t c, uint16_t r_mv, bool is_clip) {
            if (s < sin_min) { sin_min = s; }
            if (s > sin_max) { sin_max = s; }
            if (c < cos_min) { cos_min = c; }
            if (c > cos_max) { cos_max = c; }
            if (r_mv < r_min_mv) { r_min_mv = r_mv; }
            if (r_mv > r_max_mv) { r_max_mv = r_mv; }
            if (is_clip) { clipped = true; }
            count++;
        }

        uint32_t sinSpan() const {
            return (count > 0U && sin_max >= sin_min)
                ? static_cast<uint32_t>(static_cast<int32_t>(sin_max) - static_cast<int32_t>(sin_min))
                : 0U;
        }

        uint32_t cosSpan() const {
            return (count > 0U && cos_max >= cos_min)
                ? static_cast<uint32_t>(static_cast<int32_t>(cos_max) - static_cast<int32_t>(cos_min))
                : 0U;
        }
    };

    void resetInProgressCircle(int64_t phase64) {
        cyc_primed_ = true;
        cyc_start_phase64_ = phase64;
        cyc_sector_mask_ = 0U;
        cyc_sin_min_ = 32767;
        cyc_sin_max_ = -32768;
        cyc_cos_min_ = 32767;
        cyc_cos_max_ = -32768;
    }

    static uint32_t isqrtU32(uint32_t n) {
        uint32_t res = 0U;
        uint32_t bit = 1U << 30U;
        while (bit > n) { bit >>= 2U; }
        while (bit != 0U) {
            if (n >= res + bit) {
                n -= res + bit;
                res = (res >> 1U) + bit;
            } else {
                res >>= 1U;
            }
            bit >>= 2U;
        }
        return res;
    }

    static int32_t asinPolyQ14(int32_t x_q14) {
        const int64_t x = static_cast<int64_t>(x_q14);
        const int64_t x2 = (x * x) >> 14U;
        const int64_t x3 = (x2 * x) >> 14U;
        const int64_t x5 = (x3 * x2) >> 14U;
        return static_cast<int32_t>(x + (x3 / 6LL) + ((3LL * x5) / 40LL));
    }

    /**
     * Sinusoidal 0-crossing high duty ratio (TV A / TV B in 0.1% permille):
     *   D = 500 + (1000 / pi) * arcsin((vmax + vmin) / (vmax - vmin))
     * Returns LOWER_TV_INVALID when span <= 16 counts.
     */
    static uint16_t computeSineDutyPermille(int16_t vmin, int16_t vmax) {
        const int32_t span = static_cast<int32_t>(vmax) - static_cast<int32_t>(vmin);
        if (span <= 16) {
            return LOWER_TV_INVALID;
        }
        const int32_t sum = static_cast<int32_t>(vmax) + static_cast<int32_t>(vmin);
        int64_t x_q14 = (static_cast<int64_t>(sum) * 16384LL) / static_cast<int64_t>(span);
        if (x_q14 > 16384LL) { x_q14 = 16384LL; }
        if (x_q14 < -16384LL) { x_q14 = -16384LL; }

        const bool neg = (x_q14 < 0LL);
        const int32_t u_q14 = static_cast<int32_t>(neg ? -x_q14 : x_q14);
        int32_t asin_q14;
        if (u_q14 <= 8192) {
            asin_q14 = asinPolyQ14(u_q14);
        } else {
            const uint32_t t_q28 = static_cast<uint32_t>(16384 - u_q14) << 13U;
            const int32_t w_q14 = static_cast<int32_t>(isqrtU32(t_q28));
            asin_q14 = 25736 - (2 * asinPolyQ14(w_q14));
        }
        if (neg) {
            asin_q14 = -asin_q14;
        }
        const int64_t num = static_cast<int64_t>(asin_q14) * 1000LL;
        const int64_t delta_pm = (num >= 0LL) ? ((num + 25736LL) / 51472LL)
                                              : ((num - 25736LL) / 51472LL);
        const int64_t tv = 500LL + delta_pm;
        if (tv < 0LL) { return 0U; }
        if (tv > 1000LL) { return 1000U; }
        return static_cast<uint16_t>(tv);
    }

    uint32_t effectiveSinSpan() const {
        if (has_complete_cyc_ && (held_sin_max_ >= held_sin_min_)) {
            return static_cast<uint32_t>(static_cast<int32_t>(held_sin_max_) -
                                         static_cast<int32_t>(held_sin_min_));
        }
        const uint32_t cur = cur_win_.sinSpan();
        const uint32_t prev = has_prev_win_ ? prev_win_.sinSpan() : 0U;
        return (cur > prev) ? cur : prev;
    }

    uint32_t effectiveCosSpan() const {
        if (has_complete_cyc_ && (held_cos_max_ >= held_cos_min_)) {
            return static_cast<uint32_t>(static_cast<int32_t>(held_cos_max_) -
                                         static_cast<int32_t>(held_cos_min_));
        }
        const uint32_t cur = cur_win_.cosSpan();
        const uint32_t prev = has_prev_win_ ? prev_win_.cosSpan() : 0U;
        return (cur > prev) ? cur : prev;
    }

    static int32_t scalePhase(int64_t rel, uint16_t interp) {
        const bool neg = (rel < 0);
        const uint64_t mag = neg ? static_cast<uint64_t>(-rel) : static_cast<uint64_t>(rel);
        const uint64_t whole = mag >> 32U;
        const uint64_t frac  = mag & 0xFFFFFFFFULL;
        const uint64_t total = whole * static_cast<uint64_t>(interp) +
                               ((frac * static_cast<uint64_t>(interp)) >> 32U);
        const int64_t signed_pos = neg ? -static_cast<int64_t>(total)
                                       : static_cast<int64_t>(total);
        if (signed_pos > INT32_MAX) { return INT32_MAX; }
        if (signed_pos < INT32_MIN) { return INT32_MIN; }
        return static_cast<int32_t>(signed_pos);
    }

    ScaleConfig cfg_;
    uint32_t radius_to_mv_q16_ = 0U;
    uint32_t span_to_mv_q16_   = 0U;
    uint16_t interp_        = LOWER_INTERP_1VPP_DEFAULT;
    bool     invert_dir_    = false;
    bool     locked_        = false;
    int32_t  prev_phase_q31_ = 0;
    int64_t  accum_phase_64_ = 0;
    int64_t  zero_phase_64_  = 0;
    uint16_t phase_u16_      = 0U;
    uint16_t radius_counts_  = 0U;
    uint32_t vpp_iir_q8_     = 0U;
    uint16_t vpp_avg_mv_     = 0U;
    int64_t  dir_accum_      = 0;
    uint32_t idle_samples_   = 0U;
    int8_t   dir_            = LOWER_DIR_STOPPED;
    bool     moving_         = false;
    bool     adc_clipped_    = false;
    AmpWindow cur_win_{};
    AmpWindow prev_win_{};
    bool      has_prev_win_  = false;

    /* Complete 360-deg Lissajous circle tracker & held bounds/TV A/B (1Vpp) */
    bool     cyc_primed_        = false;
    int64_t  cyc_start_phase64_ = 0;
    uint16_t cyc_sector_mask_   = 0U;
    int16_t  cyc_sin_min_       = 32767;
    int16_t  cyc_sin_max_       = -32768;
    int16_t  cyc_cos_min_       = 32767;
    int16_t  cyc_cos_max_       = -32768;
    bool     has_complete_cyc_  = false;
    int16_t  held_sin_min_      = 0;
    int16_t  held_sin_max_      = 0;
    int16_t  held_cos_min_      = 0;
    int16_t  held_cos_max_      = 0;
    int32_t  tv_a_iir_q8_       = 0;
    int32_t  tv_b_iir_q8_       = 0;
    uint16_t tv_a_permille_     = LOWER_TV_INVALID;
    uint16_t tv_b_permille_     = LOWER_TV_INVALID;
};

}  // namespace grating::lower

#endif
