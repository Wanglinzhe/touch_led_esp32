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
    static constexpr uint16_t kMaxBurstEdges        = 512U;
    static constexpr uint16_t kMaxBurstWords        = kMaxBurstEdges + 4U; /* 1 lead NOP + 512 edges + 2 tail NOPs */
    static constexpr uint16_t kNoZRise              = 0xFFFFU;

    struct BurstPlan {
        uint16_t real_edges        = 0U;
        uint8_t  lead_nops         = 0U;
        uint16_t total_words       = 0U;
        int8_t   dir               = 0;
        uint16_t z_rise_step       = kNoZRise; /* 1-based real step index where Z rises 0->1 (PerCycle or HeadIndex) */
        bool     z_head_triggered  = false;    /* True if HeadIndex z_pending_ latched inside burst */
        uint16_t z_head_trig_step  = kNoZRise;
        uint16_t z_head_clear_step = kNoZRise; /* 1-based step where HeadIndex z_active_ clears */
        int32_t  z_head_start_edge = 0;
        bool     end_z             = false;
    };

    static inline uint32_t encodeAbzBsrr(uint8_t state, bool z,
                                         uint32_t pin_a, uint32_t pin_b, uint32_t pin_z) {
        const bool a = (state == 1U) || (state == 2U);
        const bool b = (state == 2U) || (state == 3U);
        uint32_t bsrr = 0U;
        bsrr |= a ? pin_a : (pin_a << 16U);
        bsrr |= b ? pin_b : (pin_b << 16U);
        bsrr |= z ? pin_z : (pin_z << 16U);
        return bsrr;
    }

    inline uint32_t currentAbzBsrr(uint32_t pin_a, uint32_t pin_b, uint32_t pin_z) const {
        const uint8_t state = static_cast<uint8_t>(static_cast<uint32_t>(emitted_edge_32_) & 3U);
        return encodeAbzBsrr(state, prev_out_z_, pin_a, pin_b, pin_z);
    }

    inline int8_t lastDir() const { return last_dir_; }

    inline void updateLiveBacklog(int32_t diff) {
        backlog_ = diff;
        const int32_t abs_diff = (diff < 0) ? (0 - diff) : diff;
        if (abs_diff > peak_backlog_) {
            peak_backlog_ = abs_diff;
        }
        if (abs_diff > kOverspeedThreshEdges) {
            overspeed_flag_ = true;
        }
    }

    /**
     * Build a zero-CPU GPIOA->BSRR DMA burst without mutating committed synthesizer state.
     * Caller invokes commitDmaBurst() after stopping/reaping DMA with the exact count transferred.
     */
    bool buildDmaBurst(int32_t target_edge_32, uint16_t max_edges, uint8_t lead_nops,
                       uint8_t z_width_edges, ZMode z_mode,
                       uint32_t pin_a, uint32_t pin_b, uint32_t pin_z,
                       uint32_t *out_bsrr, BurstPlan &plan) {
        const int32_t diff = static_cast<int32_t>(
            static_cast<uint32_t>(target_edge_32) - static_cast<uint32_t>(emitted_edge_32_));
        updateLiveBacklog(diff);
        if (diff == 0) {
            return false;
        }

        const int8_t dir = (diff > 0) ? 1 : -1;
        const uint32_t abs_diff = static_cast<uint32_t>((diff < 0) ? (0 - diff) : diff);
        uint16_t cap = (max_edges > kMaxBurstEdges) ? kMaxBurstEdges : max_edges;
        if (cap == 0U) {
            cap = 1U;
        }
        const uint16_t steps = static_cast<uint16_t>((abs_diff < cap) ? abs_diff : cap);
        const uint8_t ln = (lead_nops > 1U) ? 1U : lead_nops;

        plan = BurstPlan{};
        for (uint8_t i = 0U; i < ln; ++i) {
            out_bsrr[i] = 0U; /* Hardware BSRR NO-OP for reversal dwell */
        }

        const int32_t w = (z_width_edges < kZWidthMin) ? 1 : static_cast<int32_t>(z_width_edges);
        int32_t e32    = emitted_edge_32_;
        int32_t cpos   = cycle_pos_;
        bool    prev_z = prev_out_z_;
        bool    zp     = z_pending_;
        bool    za     = z_active_;
        int32_t zstart = z_start_edge_;

        for (uint16_t i = 0U; i < steps; ++i) {
            e32 = static_cast<int32_t>(static_cast<uint32_t>(e32) + static_cast<uint32_t>(dir));
            cpos += dir;
            if (cpos >= static_cast<int32_t>(kEdgesPerCycle)) {
                cpos = 0;
            } else if (cpos < 0) {
                cpos = static_cast<int32_t>(kEdgesPerCycle) - 1;
            }
            const uint8_t state = static_cast<uint8_t>(static_cast<uint32_t>(e32) & 3U);

            bool z = false;
            if (z_mode == ZMode::PerCycle) {
                z = (cpos >= 2) && (cpos < (2 + w));
                if (z && !prev_z && (plan.z_rise_step == kNoZRise)) {
                    plan.z_rise_step = static_cast<uint16_t>(i + 1U);
                }
            } else {
                if (zp && (state == 2U)) {
                    zp     = false;
                    za     = true;
                    zstart = e32;
                    plan.z_head_triggered  = true;
                    plan.z_head_trig_step  = static_cast<uint16_t>(i + 1U);
                    plan.z_head_start_edge = e32;
                    if (plan.z_rise_step == kNoZRise) {
                        plan.z_rise_step = static_cast<uint16_t>(i + 1U);
                    }
                }
                if (za) {
                    const int32_t zd = static_cast<int32_t>(
                        static_cast<uint32_t>(e32) - static_cast<uint32_t>(zstart));
                    const int32_t abs_zd = (zd < 0) ? (0 - zd) : zd;
                    if (abs_zd >= w) {
                        za = false;
                        if (plan.z_head_clear_step == kNoZRise) {
                            plan.z_head_clear_step = static_cast<uint16_t>(i + 1U);
                        }
                    }
                }
                z = za;
            }

            out_bsrr[ln + i] = encodeAbzBsrr(state, z, pin_a, pin_b, pin_z);
            prev_z = z;
        }

        /* Two trailing BSRR NO-OP guard words measure post-edge elapsed ticks accurately */
        out_bsrr[ln + steps]      = 0U;
        out_bsrr[ln + steps + 1U] = 0U;

        plan.real_edges  = steps;
        plan.lead_nops   = ln;
        plan.total_words = static_cast<uint16_t>(ln + steps + 2U);
        plan.dir         = dir;
        plan.end_z       = prev_z;
        return true;
    }

    /** Commit exact number of real quadrature edges transferred by DMA (safe on preemption). */
    void commitDmaBurst(const BurstPlan &plan, uint32_t real_done,
                        ZMode z_mode, uint8_t z_width_edges,
                        bool verify_pins, bool actual_a, bool actual_b) {
        if (real_done > plan.real_edges) {
            real_done = plan.real_edges;
        }
        if (real_done == 0U) {
            return;
        }

        const int32_t signed_delta = static_cast<int32_t>(plan.dir) * static_cast<int32_t>(real_done);
        emitted_edge_32_ = static_cast<int32_t>(
            static_cast<uint32_t>(emitted_edge_32_) + static_cast<uint32_t>(signed_delta));
        emitted_edge_64_ += signed_delta;
        decoded_count_   += signed_delta;

        int32_t c = cycle_pos_ + signed_delta;
        constexpr int32_t kMod = static_cast<int32_t>(kEdgesPerCycle);
        while (c < 0)     { c += kMod; }
        while (c >= kMod) { c -= kMod; }
        cycle_pos_  = c;
        last_dir_   = plan.dir;
        hold_ticks_ = 0U;

        const int32_t w = (z_width_edges < kZWidthMin) ? 1 : static_cast<int32_t>(z_width_edges);
        if (z_mode == ZMode::PerCycle) {
            z_pending_ = false;
            z_active_  = false;
            if ((plan.z_rise_step != kNoZRise) && (real_done >= plan.z_rise_step)) {
                z_out_count_++;
            }
            prev_out_z_ = (cycle_pos_ >= 2) && (cycle_pos_ < (2 + w));
        } else {
            if (plan.z_head_triggered && (real_done >= plan.z_head_trig_step)) {
                z_pending_        = false;
                z_active_         = true;
                z_start_edge_     = plan.z_head_start_edge;
                z_stationary_cnt_ = 0U;
                z_out_count_++;
            }
            if ((plan.z_head_clear_step != kNoZRise) && (real_done >= plan.z_head_clear_step)) {
                z_active_ = false;
            }
            prev_out_z_ = z_active_;
        }

        if (verify_pins) {
            const uint8_t state = static_cast<uint8_t>(static_cast<uint32_t>(emitted_edge_32_) & 3U);
            const bool exp_a = (state == 1U) || (state == 2U);
            const bool exp_b = (state == 2U) || (state == 3U);
            if ((actual_a != exp_a) || (actual_b != exp_b)) {
                illegal_jumps_++;
            }
        }
    }

    /**
     * Service HeadIndex Z pulse while stationary (diff == 0).
     * Returns true and populates out_bsrr when the Z output pin needs updating.
     */
    bool serviceStandstillZ(uint8_t z_width_edges, ZMode z_mode,
                            uint32_t pin_a, uint32_t pin_b, uint32_t pin_z,
                            uint32_t &out_bsrr) {
        (void)z_width_edges;
        if (z_mode == ZMode::PerCycle) {
            return false;
        }
        bool changed = false;
        if (z_pending_) {
            const uint8_t state = static_cast<uint8_t>(static_cast<uint32_t>(emitted_edge_32_) & 3U);
            if (state == 2U) {
                z_pending_        = false;
                z_active_         = true;
                z_start_edge_     = emitted_edge_32_;
                z_stationary_cnt_ = 0U;
                z_out_count_++;
                changed = true;
            } else if (++z_stationary_cnt_ >= 2U) {
                z_pending_        = false;
                z_active_         = true;
                z_start_edge_     = emitted_edge_32_;
                z_stationary_cnt_ = 0U;
                z_out_count_++;
                changed = true;
            }
        } else if (z_active_) {
            if (++z_stationary_cnt_ >= kZStationaryTicks) {
                z_active_         = false;
                z_stationary_cnt_ = 0U;
                changed = true;
            }
        }
        if (changed) {
            prev_out_z_ = z_active_;
            out_bsrr = currentAbzBsrr(pin_a, pin_b, pin_z);
        }
        return changed;
    }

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
