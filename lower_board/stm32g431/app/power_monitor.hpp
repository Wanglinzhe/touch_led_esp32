#ifndef GRATING_LOWER_POWER_MONITOR_HPP
#define GRATING_LOWER_POWER_MONITOR_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

extern "C" {
#include "lower_link_protocol.h"
}

namespace grating::lower {

/**
 * Evaluates the sealed 5V supply / battery pack rail monitored on PB1
 * (ADC1_IN12 via 100k/47k divider, 4x 12-bit injected sum -> 14-bit code).
 */
class PowerMonitor {
public:
    struct Policy {
        uint16_t good_mv     = 4500U;
        uint16_t low_mv      = 4600U;
        uint16_t low_exit_mv = 4700U; /* 100 mV hysteresis prevents alarm chatter */
    };

    PowerMonitor() : policy_{4500U, 4600U, 4700U} {
        std::memset(&state_, 0, sizeof(state_));
    }

    explicit PowerMonitor(Policy policy) : policy_(policy) {
        if (policy_.low_exit_mv < policy_.low_mv) {
            policy_.low_exit_mv = policy_.low_mv;
        }
        std::memset(&state_, 0, sizeof(state_));
    }

    static uint16_t code14ToMillivolts(int32_t code14, uint32_t vref_mv, uint32_t ratio_milli) {
        if (code14 <= 0) {
            return 0U;
        }
        const uint64_t mv =
            (static_cast<uint64_t>(static_cast<uint32_t>(code14)) * vref_mv * ratio_milli +
             (16384ULL * 1000ULL / 2ULL)) /
            (16384ULL * 1000ULL);
        return static_cast<uint16_t>(mv > 0xFFFFU ? 0xFFFFU : mv);
    }

    void evaluateRailMv(uint16_t rail_mv) {
        const bool was_low = (state_.flags & LOWER_POWER_FLAG_LOW_BATT) != 0U;
        std::memset(&state_, 0, sizeof(state_));
        state_.vbat_mv       = rail_mv;
        state_.soc_percent   = LOWER_SOC_UNKNOWN;
        state_.charge_state  = LOWER_CHG_DISCHARGING;
        state_.temperature_c = 0;
        if (rail_mv >= policy_.good_mv) {
            state_.flags |= LOWER_POWER_FLAG_INPUT_GOOD;
        }
        const bool now_low = was_low ? (rail_mv < policy_.low_exit_mv)
                                     : (rail_mv < policy_.low_mv);
        if (now_low) {
            state_.flags |= LOWER_POWER_FLAG_LOW_BATT;
        }
    }

    void updateFromCode14(int32_t code14, uint32_t vref_mv, uint32_t ratio_milli) {
        const uint16_t raw_mv = code14ToMillivolts(code14, vref_mv, ratio_milli);
        if (!iir_primed_) {
            iir_primed_ = true;
            rail_iir_q8_ = static_cast<uint32_t>(raw_mv) << 8U;
        } else {
            const int32_t target_q8 = static_cast<int32_t>(static_cast<uint32_t>(raw_mv) << 8U);
            const int32_t diff = target_q8 - static_cast<int32_t>(rail_iir_q8_);
            rail_iir_q8_ = static_cast<uint32_t>(static_cast<int32_t>(rail_iir_q8_) + (diff >> 2));
        }
        evaluateRailMv(static_cast<uint16_t>((rail_iir_q8_ + 128U) >> 8U));
    }

    void resetFilter() {
        iir_primed_ = false;
        rail_iir_q8_ = 0U;
    }

    void setPower(const lower_power_t &power) { state_ = power; }
    const lower_power_t &state() const { return state_; }
    bool isCharging() const { return state_.charge_state == LOWER_CHG_CHARGING; }
    bool isLowBattery() const { return (state_.flags & LOWER_POWER_FLAG_LOW_BATT) != 0U; }

    size_t encode(uint8_t *buf, size_t capacity) const {
        return lower_encode_power(&state_, buf, capacity);
    }

private:
    Policy policy_;
    lower_power_t state_{};
    uint32_t rail_iir_q8_ = 0U;
    bool     iir_primed_  = false;
};

}  // namespace grating::lower

#endif
