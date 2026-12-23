#ifndef GRATING_LOWER_HEYDEMANN_CALIBRATOR_HPP
#define GRATING_LOWER_HEYDEMANN_CALIBRATOR_HPP

#include <cstddef>
#include <cstdint>

extern "C" {
#include "lower_link_protocol.h"
}

namespace grating::lower {

/**
 * Real-time Heydemann 5-parameter Q14 fixed-point calibrator (16384 = 1.0).
 *   s_cal = g_s * (s - o_s) / 16384
 *   c_cal = (g_c * (c - o_c) + k_phi * s_cal) / 16384
 *   dac   = clamp(2048 + val * dac_scale / 16384, 0, 4095)
 */
class HeydemannCalibrator {
public:
    static constexpr uint16_t kDefaultDacScaleQ14 = 4096U; /* 1/4: 14b -> 12b */
    static constexpr uint16_t kDacMidCode         = 2048U;

    struct Result {
        int16_t cal_sin;
        int16_t cal_cos;
        uint16_t dac_sin;
        uint16_t dac_cos;
    };

    HeydemannCalibrator() { reset(); }

    void reset() {
        params_.offset_sin    = 0;
        params_.offset_cos    = 0;
        params_.gain_sin_q14  = LOWER_CAL_Q14_ONE;
        params_.gain_cos_q14  = LOWER_CAL_Q14_ONE;
        params_.phase_k_q14   = 0;
        params_.dac_scale_q14 = kDefaultDacScaleQ14;
        dirty_ = false;
        (void)lower_encode_cal_params(&params_, staging_, sizeof(staging_));
    }

    Result apply(int16_t raw_sin, int16_t raw_cos) const {
        const int64_t ds = static_cast<int64_t>(raw_sin) - static_cast<int64_t>(params_.offset_sin);
        const int64_t dc = static_cast<int64_t>(raw_cos) - static_cast<int64_t>(params_.offset_cos);
        const int32_t s_cal = divQ14Round64(ds * static_cast<int64_t>(params_.gain_sin_q14));
        const int32_t c_cal = divQ14Round64(dc * static_cast<int64_t>(params_.gain_cos_q14) +
                                            static_cast<int64_t>(s_cal) * static_cast<int64_t>(params_.phase_k_q14));
        const int64_t scale = static_cast<int64_t>(params_.dac_scale_q14);

        return Result{
            clampI16(s_cal),
            clampI16(c_cal),
            clampDac12(static_cast<int32_t>(kDacMidCode) + divQ14Round64(static_cast<int64_t>(s_cal) * scale)),
            clampDac12(static_cast<int32_t>(kDacMidCode) + divQ14Round64(static_cast<int64_t>(c_cal) * scale)),
        };
    }

    /**
     * Estimate DC-offset and channel-gain Heydemann parameters from observed
     * Lissajous min/max bounds so SIN & COS become centered with balanced radius.
     */
    static lower_cal_params_t estimateFromBounds(int16_t sin_min, int16_t sin_max,
                                                 int16_t cos_min, int16_t cos_max,
                                                 uint16_t target_radius_counts,
                                                 uint16_t dac_scale_q14 = kDefaultDacScaleQ14) {
        lower_cal_params_t p{};
        p.offset_sin    = static_cast<int16_t>((static_cast<int32_t>(sin_min) + static_cast<int32_t>(sin_max)) / 2);
        p.offset_cos    = static_cast<int16_t>((static_cast<int32_t>(cos_min) + static_cast<int32_t>(cos_max)) / 2);
        const int32_t half_s = (static_cast<int32_t>(sin_max) - static_cast<int32_t>(sin_min)) / 2;
        const int32_t half_c = (static_cast<int32_t>(cos_max) - static_cast<int32_t>(cos_min)) / 2;
        p.gain_sin_q14  = computeGainQ14(half_s, target_radius_counts);
        p.gain_cos_q14  = computeGainQ14(half_c, target_radius_counts);
        p.phase_k_q14   = 0;
        p.dac_scale_q14 = dac_scale_q14;
        return p;
    }

    void stageByte(size_t offset, uint8_t value) {
        if (offset < sizeof(staging_)) {
            staging_[offset] = value;
            dirty_ = true;
        }
    }

    bool commitStaged() {
        if (!dirty_) {
            return false;
        }
        dirty_ = false;
        return lower_parse_cal_params(staging_, sizeof(staging_), &params_) == LOWER_PARSE_OK;
    }

    void setParams(const lower_cal_params_t &p) {
        params_ = p;
        dirty_ = false;
        (void)lower_encode_cal_params(&params_, staging_, sizeof(staging_));
    }

    const lower_cal_params_t &params() const { return params_; }

    size_t encode(uint8_t *buf, size_t capacity) const {
        return lower_encode_cal_params(&params_, buf, capacity);
    }

private:
    static int32_t divQ14Round64(int64_t v) {
        const int64_t r = (v >= 0) ? ((v + 8192LL) >> 14) : -(((-v) + 8192LL) >> 14);
        if (r > 2147483647LL) { return 2147483647; }
        if (r < -2147483648LL) { return -2147483647 - 1; }
        return static_cast<int32_t>(r);
    }

    static int16_t computeGainQ14(int32_t half_span, uint16_t target_radius) {
        if ((half_span <= 0) || (target_radius == 0U)) {
            return LOWER_CAL_Q14_ONE;
        }
        const int64_t g = (static_cast<int64_t>(target_radius) * LOWER_CAL_Q14_ONE + (half_span / 2)) / half_span;
        if (g > 32767LL) { return 32767; }
        if (g < 1024LL)  { return 1024; }
        return static_cast<int16_t>(g);
    }

    static int16_t clampI16(int32_t v) {
        if (v > 32767) return 32767;
        if (v < -32768) return -32768;
        return static_cast<int16_t>(v);
    }

    static uint16_t clampDac12(int32_t v) {
        if (v < 0) return 0U;
        if (v > 4095) return 4095U;
        return static_cast<uint16_t>(v);
    }

    lower_cal_params_t params_{};
    uint8_t staging_[LOWER_CAL_PARAMS_LEN]{};
    bool dirty_ = false;
};

}  // namespace grating::lower

#endif
