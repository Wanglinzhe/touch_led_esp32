#ifndef PHASE_INTERPOLATOR_HPP
#define PHASE_INTERPOLATOR_HPP

#include <cstdint>

#include "interp_config.hpp"

namespace grating::interp1000 {

/**
 * Unwraps Q1.31 phase (atan2 / pi, full cycle = 2^32) into unlimited-range
 * 1000-cycle / 4000-edge quadrature target count with configurable hysteresis
 * deadband and loss-of-signal freeze.
 */
class PhaseInterpolator {
public:
    static constexpr uint32_t kStillEnterSamples = 20000U;  /* 200 ms @ 100 kHz ADC rate */

    PhaseInterpolator() { reset(); }

    void reset() {
        initialized_         = false;
        prev_phase_q31_      = 0;
        unwrapped_cycles_    = 0;
        unwrapped_frac_q32_  = 0U;
        target_edge_64_      = 0;
        target_edge_32_      = 0;
        logical_zero_offset_ = 0;
        los_fault_           = false;
        still_locked_        = false;
        still_center_q16_    = 0;
        still_min_q16_       = 0;
        still_max_q16_       = 0;
        still_timer_samples_ = 0U;
        filt_frac_q16_       = 0;
        vel_q16_             = 0;
    }

    void zeroLogicalOrigin() {
        logical_zero_offset_ = target_edge_64_;
    }

    void setLogicalOrigin(int64_t edge64) {
        logical_zero_offset_ = edge64;
    }

    /**
     * Update unwrapped phase and target quadrature edge count.
     * phase_q31: Q1.31 in [-2^31, +2^31-1] representing [-pi, +pi).
     * hyst_q8:   hysteresis margin in 1/256 edge units (clamped to <= kHystQ8Max).
     */
    inline void update(int32_t phase_q31, uint16_t radius,
                       uint16_t hyst_q8, uint16_t los_min_radius,
                       bool invert_dir, uint8_t still_band_edges = 0U,
                       uint8_t lpf_shift = 0U) {
        if (radius < los_min_radius) {
            los_fault_ = true;
            vel_q16_   = 0;
            return;
        }
        los_fault_ = false;

        const int32_t p = invert_dir ? (0 - phase_q31) : phase_q31;
        if (!initialized_) {
            initialized_         = true;
            prev_phase_q31_      = p;
            unwrapped_cycles_    = 0;
            unwrapped_frac_q32_  = static_cast<uint32_t>(p);
            const int64_t init_edge = computeRoundedEdge();
            target_edge_64_      = init_edge;
            logical_zero_offset_ = init_edge;
            target_edge_32_      = static_cast<int32_t>(init_edge);
            still_center_q16_    = init_edge * 65536LL;
            still_min_q16_       = still_center_q16_;
            still_max_q16_       = still_center_q16_;
            filt_frac_q16_       = still_center_q16_;
            vel_q16_             = 0;
            still_timer_samples_ = 0U;
            still_locked_        = false;
            return;
        }

        /* Exact two's-complement phase difference in (-pi, +pi] */
        const int32_t dphi = static_cast<int32_t>(
            static_cast<uint32_t>(p) - static_cast<uint32_t>(prev_phase_q31_));
        prev_phase_q31_ = p;

        /* Accumulate into split (unwrapped_cycles_, unwrapped_frac_q32_) */
        const uint32_t old_frac = unwrapped_frac_q32_;
        const uint32_t new_frac = old_frac + static_cast<uint32_t>(dphi);
        if (dphi >= 0) {
            if (new_frac < old_frac) {
                unwrapped_cycles_++;
            }
        } else {
            if (new_frac > old_frac) {
                unwrapped_cycles_--;
            }
        }
        unwrapped_frac_q32_ = new_frac;

        /* Compute exact lossless unwrapped fractional edge coordinate in Q16 */
        const int64_t raw_frac_q16 =
            (unwrapped_cycles_ * static_cast<int64_t>(kEdgesPerCycle)) * 65536LL +
            static_cast<int64_t>((static_cast<uint64_t>(unwrapped_frac_q32_) * kEdgesPerCycle) >> 16U);

        /* Type-II critically damped (zeta = 1.0) alpha-beta phase tracker in pure Q16:
         *   alpha = 2^-s, beta = alpha^2 / 4 = 2^-(2s+2)
         * Guarantees EXACT zero steady-state velocity lag with zero sudden-stop overshoot,
         * while strongly attenuating standstill zero-mean noise without false bypasses. */
        int64_t frac_q16 = raw_frac_q16;
        if (lpf_shift == 0U) {
            filt_frac_q16_ = raw_frac_q16;
            vel_q16_       = 0;
        } else {
            const int64_t pred = filt_frac_q16_ + vel_q16_;
            const int64_t err  = raw_frac_q16 - pred;
            const bool opposing = ((err > 0) && (vel_q16_ < 0)) || ((err < 0) && (vel_q16_ > 0));
            const int64_t abs_err = (err < 0) ? (0 - err) : err;
            if (opposing && (abs_err > 32768LL)) {
                /* Deceleration / stop / reversal: brake velocity integrator immediately to prevent overshoot */
                vel_q16_ = shrSigned(vel_q16_, 1U);
                const int64_t pred2 = filt_frac_q16_ + vel_q16_;
                filt_frac_q16_ = pred2 + shrSigned(raw_frac_q16 - pred2, lpf_shift);
            } else {
                const uint8_t beta_shift = static_cast<uint8_t>(2U * lpf_shift + 2U);
                filt_frac_q16_ = pred + shrSigned(err, lpf_shift);
                vel_q16_      += shrSigned(err, beta_shift);
            }
            frac_q16 = filt_frac_q16_;
        }

        /* Adaptive standstill lock: suppress nano-scale bench vibration while stationary */
        if (still_band_edges == 0U) {
            still_locked_        = false;
            still_timer_samples_ = 0U;
        } else {
            const int64_t band_q16 = static_cast<int64_t>(still_band_edges) * 65536LL;
            if (still_locked_) {
                const int64_t diff_lock = frac_q16 - still_center_q16_;
                if ((diff_lock <= band_q16) && (diff_lock >= -band_q16)) {
                    return;
                }
                /* Real motion broke out of lock band -> unlock immediately */
                still_locked_        = false;
                still_timer_samples_ = 0U;
                still_min_q16_       = frac_q16;
                still_max_q16_       = frac_q16;
                still_center_q16_    = frac_q16;
            }
        }

        const uint16_t h_clamped = (hyst_q8 > kHystQ8Max) ? kHystQ8Max : hyst_q8;
        const int64_t hyst_q16   = static_cast<int64_t>(h_clamped) << 8U;
        const int64_t thresh_q16 = 32768LL + hyst_q16;
        const int64_t center_q16 = target_edge_64_ * 65536LL;
        const int64_t err_q16    = frac_q16 - center_q16;

        if (err_q16 >= thresh_q16) {
            /* Advance: floor((frac - hyst + 0.5)) */
            const int64_t shifted = frac_q16 - hyst_q16 + 32768LL;
            const int64_t next_e  = floorDiv65536(shifted);
            if (next_e > target_edge_64_) {
                target_edge_64_ = next_e;
                target_edge_32_ = static_cast<int32_t>(next_e);
            }
        } else if (err_q16 <= -thresh_q16) {
            /* Retreat: ceil((frac + hyst - 0.5)) */
            const int64_t shifted = frac_q16 + hyst_q16 - 32768LL;
            const int64_t next_e  = ceilDiv65536(shifted);
            if (next_e < target_edge_64_) {
                target_edge_64_ = next_e;
                target_edge_32_ = static_cast<int32_t>(next_e);
            }
        }

        if ((still_band_edges > 0U) && !still_locked_) {
            const int64_t band_q16 = static_cast<int64_t>(still_band_edges) * 65536LL;
            if (frac_q16 < still_min_q16_) { still_min_q16_ = frac_q16; }
            if (frac_q16 > still_max_q16_) { still_max_q16_ = frac_q16; }
            if ((still_max_q16_ - still_min_q16_) <= (2LL * band_q16)) {
                if (++still_timer_samples_ >= kStillEnterSamples) {
                    still_center_q16_ = (still_min_q16_ + still_max_q16_) / 2LL;
                    still_locked_     = true;
                }
            } else {
                still_min_q16_       = frac_q16;
                still_max_q16_       = frac_q16;
                still_center_q16_    = frac_q16;
                still_timer_samples_ = 0U;
            }
        }
    }

    int32_t targetEdge32() const { return target_edge_32_; }
    int64_t targetEdge64() const { return target_edge_64_; }
    int64_t logicalTargetEdge64() const { return target_edge_64_ - logical_zero_offset_; }
    int64_t logicalZeroOffset() const { return logical_zero_offset_; }
    bool    losFault() const { return los_fault_; }
    bool    isInitialized() const { return initialized_; }
    bool    isStillLocked() const { return still_locked_; }

private:
    static inline int64_t shrSigned(int64_t v, uint8_t shift) {
        return (v >= 0) ? static_cast<int64_t>(static_cast<uint64_t>(v) >> shift)
                        : -static_cast<int64_t>(static_cast<uint64_t>(-v) >> shift);
    }

    static inline int64_t floorDiv65536(int64_t x) {
        if (x >= 0) {
            return static_cast<int64_t>(static_cast<uint64_t>(x) >> 16U);
        }
        return -static_cast<int64_t>((static_cast<uint64_t>(-x) + 65535ULL) >> 16U);
    }

    static inline int64_t ceilDiv65536(int64_t x) {
        if (x >= 0) {
            return static_cast<int64_t>((static_cast<uint64_t>(x) + 65535ULL) >> 16U);
        }
        return -static_cast<int64_t>(static_cast<uint64_t>(-x) >> 16U);
    }

    inline int64_t computeRoundedEdge() const {
        const int64_t frac_q16 =
            (unwrapped_cycles_ * static_cast<int64_t>(kEdgesPerCycle)) * 65536LL +
            static_cast<int64_t>((static_cast<uint64_t>(unwrapped_frac_q32_) * kEdgesPerCycle) >> 16U);
        return floorDiv65536(frac_q16 + 32768LL);
    }

    bool             initialized_         = false;
    int32_t          prev_phase_q31_      = 0;
    int64_t          unwrapped_cycles_    = 0;
    uint32_t         unwrapped_frac_q32_  = 0U;
    int64_t          target_edge_64_      = 0;
    volatile int32_t target_edge_32_      = 0;
    int64_t          logical_zero_offset_ = 0;
    bool             los_fault_           = false;
    bool             still_locked_        = false;
    int64_t          still_center_q16_    = 0;
    int64_t          still_min_q16_       = 0;
    int64_t          still_max_q16_       = 0;
    uint32_t         still_timer_samples_ = 0U;
    int64_t          filt_frac_q16_       = 0;
    int64_t          vel_q16_             = 0;
};

}  // namespace grating::interp1000

#endif  // PHASE_INTERPOLATOR_HPP
