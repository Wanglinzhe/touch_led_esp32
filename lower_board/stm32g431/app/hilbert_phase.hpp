#ifndef GRATING_LOWER_HILBERT_PHASE_HPP
#define GRATING_LOWER_HILBERT_PHASE_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace grating::lower {

/**
 * Header-only discrete Hilbert transform quadrature phase-error estimator
 * (C++17, zero heap, -fno-exceptions -fno-rtti).
 *
 * Computes the positive-frequency analytic spectra of two real quadrature
 * signals x[n], y[n] packed into a single radix-2 complex FFT (zero IFFT
 * required via Parseval's theorem):
 *   C = sum_{k in band} X[k] * conj(Y[k])
 *   err_deg = atan2(-Re(C), |Im(C)|) * 180 / pi   (ideal 90 deg -> 0.0 deg)
 *   signed_dph_deg = atan2(-Im(C), Re(C)) * 180 / pi
 *
 * SRAM footprint: single reusable 256-point float workspace (2048 bytes).
 */
class HilbertPhaseEstimator {
public:
    static constexpr size_t kMaxN = 256U;
    static constexpr size_t k1VppN = 128U;

    struct Result {
        bool     valid = false;
        int16_t  err_ddeg = 0;           /* 0.1 deg error vs 90 deg, clamped [-900, +900]   */
        int16_t  signed_dph_ddeg = 0;    /* 0.1 deg signed shift, clamped [-1800, +1800]    */
        uint16_t coherence_permille = 0; /* 0..1000 analytic cross-coherence                */
        uint16_t peak_bin = 0;           /* Dominant positive-frequency FFT bin             */
    };

    /**
     * Load a 1Vpp (sin, cos) uniform-time block directly into the internal
     * workspace so callers can release IrqGuard before running the FFT.
     * Returns false if n is invalid or either channel lacks minimum span.
     */
    bool load1Vpp(const int16_t *sin_buf, const int16_t *cos_buf, size_t n) {
        if ((sin_buf == nullptr) || (cos_buf == nullptr) || !isValidN(n)) {
            loaded_n_ = 0U;
            return false;
        }
        int16_t s_min = sin_buf[0];
        int16_t s_max = sin_buf[0];
        int16_t c_min = cos_buf[0];
        int16_t c_max = cos_buf[0];
        for (size_t i = 1U; i < n; ++i) {
            if (sin_buf[i] < s_min) { s_min = sin_buf[i]; }
            if (sin_buf[i] > s_max) { s_max = sin_buf[i]; }
            if (cos_buf[i] < c_min) { c_min = cos_buf[i]; }
            if (cos_buf[i] > c_max) { c_max = cos_buf[i]; }
        }
        if (((static_cast<int32_t>(s_max) - static_cast<int32_t>(s_min)) < 100) ||
            ((static_cast<int32_t>(c_max) - static_cast<int32_t>(c_min)) < 100)) {
            loaded_n_ = 0U;
            return false;
        }

        const float w_step = (2.0f * kPi) / static_cast<float>(n - 1U);
        float w_sum = 0.0f;
        float s_wsum = 0.0f;
        float c_wsum = 0.0f;
        for (size_t i = 0U; i < n; ++i) {
            const float w = 0.5f * (1.0f - std::cos(w_step * static_cast<float>(i)));
            const float s = static_cast<float>(sin_buf[i]);
            const float c = static_cast<float>(cos_buf[i]);
            re_[i] = s;
            im_[i] = c;
            w_sum += w;
            s_wsum += s * w;
            c_wsum += c * w;
        }
        if (w_sum <= 1e-6f) {
            loaded_n_ = 0U;
            return false;
        }
        const float dc_s = s_wsum / w_sum;
        const float dc_c = c_wsum / w_sum;
        for (size_t i = 0U; i < n; ++i) {
            const float w = 0.5f * (1.0f - std::cos(w_step * static_cast<float>(i)));
            re_[i] = (re_[i] - dc_s) * w;
            im_[i] = (im_[i] - dc_c) * w;
        }
        loaded_n_ = n;
        return true;
    }

    /** Compute the Hilbert result from a block previously prepared by load1Vpp(). */
    bool computeLoaded1Vpp(Result &out) {
        out = Result{};
        const size_t n = loaded_n_;
        loaded_n_ = 0U;
        if (n == 0U) {
            return false;
        }
        return solvePacked(n, false, out);
    }

    /** Convenience wrapper for 1Vpp estimation (single call). */
    bool estimate1Vpp(const int16_t *sin_buf, const int16_t *cos_buf, size_t n, Result &out) {
        out = Result{};
        if (!load1Vpp(sin_buf, cos_buf, n)) {
            return false;
        }
        return computeLoaded1Vpp(out);
    }

    /**
     * Estimate quadrature phase shift and error vs 90 deg from hardware-captured
     * TTL A/B GPIO port words. Removes Hann-weighted mean to eliminate duty-cycle
     * DC bias and band-limits around the fundamental to reject 3rd/5th harmonics.
     */
    bool estimateTtlSquare(const uint16_t *port_a, uint16_t mask_a,
                           const uint16_t *port_b, uint16_t mask_b,
                           bool invert_b, size_t n, Result &out) {
        out = Result{};
        loaded_n_ = 0U;
        if ((port_a == nullptr) || (port_b == nullptr) || !isValidN(n)) {
            return false;
        }

        uint32_t trans_a = 0U;
        uint32_t trans_b = 0U;
        bool prev_a = (port_a[0] & mask_a) != 0U;
        bool prev_b = invert_b ? ((port_b[0] & mask_b) == 0U) : ((port_b[0] & mask_b) != 0U);
        for (size_t i = 1U; i < n; ++i) {
            const bool cur_a = (port_a[i] & mask_a) != 0U;
            const bool cur_b = invert_b ? ((port_b[i] & mask_b) == 0U) : ((port_b[i] & mask_b) != 0U);
            if (cur_a != prev_a) { trans_a++; prev_a = cur_a; }
            if (cur_b != prev_b) { trans_b++; prev_b = cur_b; }
        }
        if ((trans_a < 4U) || (trans_b < 4U)) {
            return false;
        }

        const float w_step = (2.0f * kPi) / static_cast<float>(n - 1U);
        float w_sum = 0.0f;
        float a_wsum = 0.0f;
        float b_wsum = 0.0f;
        for (size_t i = 0U; i < n; ++i) {
            const float w = 0.5f * (1.0f - std::cos(w_step * static_cast<float>(i)));
            const float a = ((port_a[i] & mask_a) != 0U) ? 1.0f : -1.0f;
            const bool b_hi = invert_b ? ((port_b[i] & mask_b) == 0U) : ((port_b[i] & mask_b) != 0U);
            const float b = b_hi ? 1.0f : -1.0f;
            re_[i] = a;
            im_[i] = b;
            w_sum += w;
            a_wsum += a * w;
            b_wsum += b * w;
        }
        if (w_sum <= 1e-6f) {
            return false;
        }
        const float mean_a = a_wsum / w_sum;
        const float mean_b = b_wsum / w_sum;
        for (size_t i = 0U; i < n; ++i) {
            const float w = 0.5f * (1.0f - std::cos(w_step * static_cast<float>(i)));
            re_[i] = (re_[i] - mean_a) * w;
            im_[i] = (im_[i] - mean_b) * w;
        }

        return solvePacked(n, true, out);
    }

private:
    static constexpr float kPi = 3.14159265358979323846f;
    static constexpr float kRadToDeg = 57.2957795130823208768f;

    static bool isValidN(size_t n) {
        return (n >= 16U) && (n <= kMaxN) && ((n & (n - 1U)) == 0U);
    }

    static int16_t clampI16(int32_t v, int32_t lo, int32_t hi) {
        if (v < lo) { return static_cast<int16_t>(lo); }
        if (v > hi) { return static_cast<int16_t>(hi); }
        return static_cast<int16_t>(v);
    }

    static int32_t roundToInt(float v) {
        return static_cast<int32_t>((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
    }

    void fftRadix2(size_t n) {
        /* Bit-reversal permutation */
        size_t j = 0U;
        for (size_t i = 1U; i < n; ++i) {
            size_t bit = n >> 1U;
            while ((j & bit) != 0U) {
                j ^= bit;
                bit >>= 1U;
            }
            j ^= bit;
            if (i < j) {
                const float tr = re_[i];
                const float ti = im_[i];
                re_[i] = re_[j];
                im_[i] = im_[j];
                re_[j] = tr;
                im_[j] = ti;
            }
        }

        /* Iterative Cooley-Tukey butterflies */
        for (size_t len = 2U; len <= n; len <<= 1U) {
            const size_t half = len >> 1U;
            const float ang = (-2.0f * kPi) / static_cast<float>(len);
            const float wlen_r = std::cos(ang);
            const float wlen_i = std::sin(ang);
            for (size_t i = 0U; i < n; i += len) {
                float wr = 1.0f;
                float wi = 0.0f;
                for (size_t k = 0U; k < half; ++k) {
                    const size_t u = i + k;
                    const size_t v = u + half;
                    const float vr = re_[v] * wr - im_[v] * wi;
                    const float vi = re_[v] * wi + im_[v] * wr;
                    const float ur = re_[u];
                    const float ui = im_[u];
                    re_[u] = ur + vr;
                    im_[u] = ui + vi;
                    re_[v] = ur - vr;
                    im_[v] = ui - vi;
                    const float nwr = wr * wlen_r - wi * wlen_i;
                    wi = wr * wlen_i + wi * wlen_r;
                    wr = nwr;
                }
            }
        }
    }

    bool solvePacked(size_t n, bool is_square, Result &out) {
        fftRadix2(n);

        const size_t half = n >> 1U;
        size_t k0 = 1U;
        float best_p = -1.0f;
        for (size_t k = 1U; k < half; ++k) {
            const size_t mk = n - k;
            const float spr = re_[k];
            const float spi = im_[k];
            const float smr = re_[mk];
            const float smi = im_[mk];
            const float xr = 0.5f * (spr + smr);
            const float xi = 0.5f * (spi - smi);
            const float yr = 0.5f * (spi + smi);
            const float yi = 0.5f * (smr - spr);
            const float p = (xr * xr + xi * xi) + (yr * yr + yi * yi);
            if (p > best_p) {
                best_p = p;
                k0 = k;
            }
        }
        if ((k0 < 2U) || (k0 > (n >> 3U))) {
            return false;
        }

        (void)is_square;
        size_t k_lo = (k0 > 3U) ? (k0 - 3U) : 1U;
        const size_t k_bw = k0 + 3U;
        const size_t k_harm = (k0 * 11U) / 5U; /* <= 2.2 * k0 rejects harmonics */
        size_t k_hi = (k_bw < k_harm) ? k_bw : k_harm;
        if (k_hi >= half) { k_hi = half - 1U; }

        float sum_re = 0.0f;
        float sum_im = 0.0f;
        float px = 0.0f;
        float py = 0.0f;
        for (size_t k = k_lo; k <= k_hi; ++k) {
            const size_t mk = n - k;
            const float spr = re_[k];
            const float spi = im_[k];
            const float smr = re_[mk];
            const float smi = im_[mk];
            const float xr = 0.5f * (spr + smr);
            const float xi = 0.5f * (spi - smi);
            const float yr = 0.5f * (spi + smi);
            const float yi = 0.5f * (smr - spr);

            sum_re += xr * yr + xi * yi;
            sum_im += xi * yr - xr * yi;
            px += xr * xr + xi * xi;
            py += yr * yr + yi * yi;
        }

        if ((px <= 1e-3f) || (py <= 1e-3f)) {
            return false;
        }
        const float denom = std::sqrt(px * py);
        if (denom <= 1e-6f) {
            return false;
        }
        const float coh = std::hypot(sum_re, sum_im) / denom;
        if (coh < 0.95f) {
            return false;
        }

        const float err_deg = std::atan2(-sum_re, std::fabs(sum_im)) * kRadToDeg;
        const float signed_dph_deg = std::atan2(-sum_im, sum_re) * kRadToDeg;

        out.valid = true;
        out.err_ddeg = clampI16(roundToInt(err_deg * 10.0f), -900, 900);
        out.signed_dph_ddeg = clampI16(roundToInt(signed_dph_deg * 10.0f), -1800, 1800);
        int32_t coh_pm = roundToInt(coh * 1000.0f);
        if (coh_pm < 0) { coh_pm = 0; }
        if (coh_pm > 1000) { coh_pm = 1000; }
        out.coherence_permille = static_cast<uint16_t>(coh_pm);
        out.peak_bin = static_cast<uint16_t>(k0);
        return true;
    }

    float re_[kMaxN]{};
    float im_[kMaxN]{};
    size_t loaded_n_ = 0U;
};

}  // namespace grating::lower

#endif
