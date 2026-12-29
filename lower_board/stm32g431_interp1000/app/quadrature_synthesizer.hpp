#ifndef QUADRATURE_SYNTHESIZER_HPP
#define QUADRATURE_SYNTHESIZER_HPP

#include <cstdint>

#include "interp_config.hpp"

namespace grating::interp1000 {

/**
 * Timer-paced Gray-code quadrature A/B/Z pulse synthesizer.
 *
 * Called from Priority-0 TIM7 ISR at period = min_edge_us.
 * Guarantees:
 *   - Every A/B transition changes strictly 1 bit (00 -> 10 -> 11 -> 01 -> 00).
 *   - Minimum edge-to-edge spacing >= min_edge_us in hardware.
 *   - Zero skipped states even under transient overspeed bursts.
 *   - Index Z pulse synchronized to A=1, B=1 state (when moving) and held
 *     for exact z_width_edges quadrature counts (with stationary timeout).
 */
class QuadratureSynthesizer {
public:
    static constexpr int32_t  kOverspeedThreshEdges = static_cast<int32_t>(kEdgesPerCycle);
    static constexpr uint32_t kZStationaryTicks     = 16U;

    QuadratureSynthesizer() { reset(); }

    void reset() {
        emitted_edge_32_   = 0;
        emitted_edge_64_   = 0;
        cycle_pos_         = 0;
        backlog_           = 0;
        peak_backlog_      = 0;
        overspeed_flag_    = false;
        z_pending_         = false;
        z_active_          = false;
        z_start_edge_      = 0;
        z_stationary_cnt_  = 0U;
        z_in_count_        = 0U;
        z_out_count_       = 0U;
        prev_out_z_        = false;
        last_dir_          = 0;
        hold_ticks_        = 2U;
        decoded_count_     = 0;
        illegal_jumps_     = 0U;
        dec_prev_ab_       = 0U;
        dec_init_          = false;
    }

    /** Reset self-decoded & Z counters without breaking Gray-code state continuity. */
    void zeroSelfCount() {
        decoded_count_ = 0;
        illegal_jumps_ = 0U;
        z_in_count_    = 0U;
        z_out_count_   = 0U;
    }

    /** Independent x4 quadrature self-decoder verifying emitted A/B pin levels. */
    inline void observeOutputAb(bool a_lvl, bool b_lvl) {
        const uint8_t cur = static_cast<uint8_t>((a_lvl ? 2U : 0U) | (b_lvl ? 1U : 0U));
        if (!dec_init_) {
            dec_init_    = true;
            dec_prev_ab_ = cur;
            return;
        }
        if (cur == dec_prev_ab_) {
            return;
        }
        const uint8_t trans = static_cast<uint8_t>((dec_prev_ab_ << 2U) | cur);
        switch (trans) {
            case 0b0010: case 0b1011: case 0b1101: case 0b0100:
                decoded_count_++;
                break;
            case 0b0001: case 0b0111: case 0b1110: case 0b1000:
                decoded_count_--;
                break;
            default:
                illegal_jumps_++;
                break;
        }
        dec_prev_ab_ = cur;
    }

    /** Align synthesizer origin cleanly without emitting false edges (call while TIM7 stopped). */
    void syncToEdge(int32_t edge32, int64_t edge64) {
        emitted_edge_32_ = edge32;
        emitted_edge_64_ = edge64;
        constexpr int64_t kMod = static_cast<int64_t>(kEdgesPerCycle);
        int64_t m = edge64 % kMod;
        if (m < 0) { m += kMod; }
        cycle_pos_       = static_cast<int32_t>(m);
        backlog_         = 0;
        last_dir_        = 0;
        hold_ticks_      = 2U;
        dec_init_        = false;
    }

    /** True when synthesizer is fully caught up and dwell interval has elapsed. */
    inline bool isIdle() const {
        return (backlog_ == 0) && (hold_ticks_ >= 2U) && !z_active_ && !z_pending_;
    }

    /** True when target edge moved or a Z pulse needs servicing immediately. */
    inline bool hasPendingWork(int32_t target_edge_32) const {
        return (target_edge_32 != emitted_edge_32_) || z_pending_ || z_active_;
    }

    void clearPeakAndOverspeed() {
        peak_backlog_   = 0;
        overspeed_flag_ = false;
    }

    /** Latch incoming J1 Z pulse (called from EXTI0 ISR). */
    inline void triggerZ() {
        z_in_count_++;
        z_pending_ = true;
    }

    /** Step at most +/-1 Gray-code state toward target_edge_32. */
    inline void stepTick(int32_t target_edge_32, uint8_t z_width_edges, ZMode z_mode,
                         bool &out_a, bool &out_b, bool &out_z) {
        const int32_t diff = static_cast<int32_t>(
            static_cast<uint32_t>(target_edge_32) - static_cast<uint32_t>(emitted_edge_32_));
        backlog_ = diff;

        const int32_t abs_diff = (diff < 0) ? (0 - diff) : diff;
        if (abs_diff > peak_backlog_) {
            peak_backlog_ = abs_diff;
        }
        if (abs_diff > kOverspeedThreshEdges) {
            overspeed_flag_ = true;
        }

        if (hold_ticks_ < 255U) {
            hold_ticks_++;
        }
        const int8_t want_dir = (diff > 0) ? 1 : ((diff < 0) ? -1 : 0);

        bool moved = false;
        /* Enforce >= 2 * TMIN minimum same-channel pulse width on direction reversal
         * to prevent narrow runt glitches through PCB RC filters and downstream counters. */
        const bool reversal_dwell = (want_dir != 0) && (last_dir_ != 0) &&
                                    (want_dir != last_dir_) && (hold_ticks_ < 2U);
        if (!reversal_dwell) {
            if (want_dir > 0) {
                emitted_edge_32_++;
                emitted_edge_64_++;
                if (++cycle_pos_ >= static_cast<int32_t>(kEdgesPerCycle)) {
                    cycle_pos_ = 0;
                }
                last_dir_   = 1;
                hold_ticks_ = 0U;
                moved       = true;
            } else if (want_dir < 0) {
                emitted_edge_32_--;
                emitted_edge_64_--;
                if (--cycle_pos_ < 0) {
                    cycle_pos_ = static_cast<int32_t>(kEdgesPerCycle) - 1;
                }
                last_dir_   = -1;
                hold_ticks_ = 0U;
                moved       = true;
            }
        }

        const uint8_t state = static_cast<uint8_t>(static_cast<uint32_t>(emitted_edge_32_) & 3U);
        /* Forward (+1): 00 -> 10 -> 11 -> 01 -> 00 (A leads B by 90 deg) */
        out_a = (state == 1U) || (state == 2U);
        out_b = (state == 2U) || (state == 3U);

        /* Index Z pulse management */
        if (z_mode == ZMode::PerCycle) {
            /* Phase-locked: 1 Z pulse per 4000 quadrature edges (1000 A/B cycles = 1 1Vpp period),
             * aligned to exact Gray-code state A=1, B=1 (m == 2). Zero 64-bit modulo in Priority-0 ISR. */
            z_pending_ = false;
            z_active_  = false;
            const int32_t m = cycle_pos_;
            const int32_t w = (z_width_edges < kZWidthMin) ? 1 : static_cast<int32_t>(z_width_edges);
            out_z = (m >= 2) && (m < (2 + w));
            if (out_z && !prev_out_z_) {
                z_out_count_++;
            }
            prev_out_z_ = out_z;
        } else {
            if (z_pending_) {
                if (state == 2U) {
                    z_pending_        = false;
                    z_active_         = true;
                    z_start_edge_     = emitted_edge_32_;
                    z_stationary_cnt_ = 0U;
                    z_out_count_++;
                } else if (!moved) {
                    z_stationary_cnt_++;
                    if (z_stationary_cnt_ >= 2U) {
                        z_pending_        = false;
                        z_active_         = true;
                        z_start_edge_     = emitted_edge_32_;
                        z_stationary_cnt_ = 0U;
                        z_out_count_++;
                    }
                } else {
                    z_stationary_cnt_ = 0U;
                }
            }

            if (z_active_) {
                const int32_t zd = static_cast<int32_t>(
                    static_cast<uint32_t>(emitted_edge_32_) - static_cast<uint32_t>(z_start_edge_));
                const int32_t abs_zd = (zd < 0) ? (0 - zd) : zd;
                const int32_t w = (z_width_edges < kZWidthMin) ? 1 : static_cast<int32_t>(z_width_edges);
                if (abs_zd >= w) {
                    z_active_ = false;
                } else if (!moved) {
                    z_stationary_cnt_++;
                    if (z_stationary_cnt_ >= kZStationaryTicks) {
                        z_active_ = false;
                    }
                } else {
                    z_stationary_cnt_ = 0U;
                }
            }

            out_z = z_active_;
            prev_out_z_ = out_z;
        }
    }

    int32_t  emittedEdge32() const { return emitted_edge_32_; }
    int64_t  emittedEdge64() const { return emitted_edge_64_; }
    int32_t  backlog() const { return backlog_; }
    int32_t  peakBacklog() const { return peak_backlog_; }
    bool     overspeedFlag() const { return overspeed_flag_; }
    uint32_t zInCount() const { return z_in_count_; }
    uint32_t zOutCount() const { return z_out_count_; }
    bool     zActive() const { return z_active_; }
    int64_t  decodedCount() const { return decoded_count_; }
    uint32_t illegalJumps() const { return illegal_jumps_; }

private:
    volatile int32_t  emitted_edge_32_  = 0;
    volatile int64_t  emitted_edge_64_  = 0;
    int32_t           cycle_pos_        = 0;
    volatile int32_t  backlog_          = 0;
    volatile int32_t  peak_backlog_     = 0;
    volatile bool     overspeed_flag_   = false;
    volatile bool     z_pending_        = false;
    volatile bool     z_active_         = false;
    int32_t           z_start_edge_     = 0;
    uint32_t          z_stationary_cnt_ = 0U;
    volatile uint32_t z_in_count_       = 0U;
    volatile uint32_t z_out_count_      = 0U;
    bool              prev_out_z_       = false;
    int8_t            last_dir_         = 0;
    uint8_t           hold_ticks_       = 2U;
    volatile int64_t  decoded_count_    = 0;
    volatile uint32_t illegal_jumps_    = 0U;
    uint8_t           dec_prev_ab_      = 0U;
    bool              dec_init_         = false;
};

}  // namespace grating::interp1000

#endif  // QUADRATURE_SYNTHESIZER_HPP
