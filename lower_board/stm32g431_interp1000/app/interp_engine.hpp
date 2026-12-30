#ifndef INTERP_ENGINE_HPP
#define INTERP_ENGINE_HPP

#include <cstdint>

#include "interp_config.hpp"
#include "lissajous_calibrator.hpp"
#include "phase_interpolator.hpp"
#include "quadrature_synthesizer.hpp"

namespace grating::interp1000 {

/** Callback computing atan2(sin, cos)/pi (Q1.31) and sqrt(sin^2+cos^2). */
using PhaseModFn = void (*)(int16_t cos_val, int16_t sin_val,
                            int32_t &phase_q31, uint16_t &radius);

/**
 * Top-level zero-heap C++17 interpolation engine orchestrating:
 *   1. Raw J1 SIN/COS acquisition -> Online 5-parameter Lissajous calibration
 *   2. Phase extraction (hardware CORDIC on STM32, std::atan2 in PC tests)
 *   3. 1000-cycle / 4000-edge phase unwrapping with hysteresis & LOS guard
 *   4. Priority-0 TIM7-paced glitch-free A/B/Z Gray-code synthesis
 */
class InterpEngine {
public:
    InterpEngine();

    void resetAll();
    void resetCalibration();

    void applyNvRecord(const InterpNvRecord &rec);
    void exportNvRecord(InterpNvRecord &rec) const;

    /* Configuration accessors */
    const RuntimeConfig &config() const { return cfg_; }
    void setOutputMode(OutputMode m) { cfg_.out_mode = m; }
    void setDacAmpCounts(uint16_t amp);
    void setDacZeroTrim(int16_t trim);
    void setDriveMode(DriveMode m) { cfg_.drive_mode = m; }
    void setCalMode(CalMode m) { cfg_.cal_mode = m; }
    void setMinEdgeUs(uint16_t us);
    void setMinEdgeNs(uint32_t ns);
    void setHystQ8(uint16_t h);
    void setZWidthEdges(uint8_t w);
    void setInvertDir(bool inv) { cfg_.invert_dir = inv ? 1U : 0U; }
    void setLosMinRadius(uint16_t r) { cfg_.los_min_radius = r; }
    void setLpfShift(uint8_t s);
    void setStillBandEdges(uint8_t edges);
    void setZMode(ZMode m) { cfg_.z_mode = m; }

    void zeroPosition();
    void clearFaults();

    void setBoardStatus(uint16_t v5_mv, bool pwr_fault, bool j1_p, bool j1_q) {
        v5_mv_     = v5_mv;
        pwr_fault_ = pwr_fault;
        j1_p_      = j1_p;
        j1_q_      = j1_q;
    }

    /** Called inside DMA1_Channel1 ISR (100 kSPS hardware differential ADC).
     *  When out_dac_word != nullptr, writes packed DAC1->DHR12RD word (COS<<16 | SIN). */
    void onAdcSampleIsr(int16_t raw_sin, int16_t raw_cos, PhaseModFn phase_fn,
                        bool feed_cal = true, uint32_t *out_dac_word = nullptr);

    /** Clean 1-per-cycle Z trigger pulse (~5% duty around 0 deg) for Analog1Vpp oscilloscope view. */
    inline bool analogCycleZHigh() const {
        if (interp_.losFault()) {
            return false;
        }
        const int32_t p = last_phase_q31_;
        const int32_t abs_p = (p < 0) ? ((p == INT32_MIN) ? INT32_MAX : (0 - p)) : p;
        return abs_p < 107374182;  /* +/-9 deg (18 deg / 360 deg = 5% duty) */
    }

    /** Pack normalized (sin, cos) into STM32 DAC1->DHR12RD (CH2=COS<<16 | CH1=SIN). */
    uint32_t packCalibratedDacWord(int16_t norm_sin, int16_t norm_cos, bool los) const;

    /** Called inside Priority-0 TIM7 ISR (period = min_edge_us). */
    inline void onTim7TickIsr(bool &out_a, bool &out_b, bool &out_z) {
        synth_.stepTick(interp_.targetEdge32(), cfg_.z_width_edges, cfg_.z_mode, out_a, out_b, out_z);
    }

    /** Feed actual J3 A/B output pad levels into independent x4 self-decoder. */
    inline void observeOutputAbIsr(bool a_lvl, bool b_lvl) {
        synth_.observeOutputAb(a_lvl, b_lvl);
    }

    /** Update hardware J2 loopback (TIM2/TIM4) counters from main loop. */
    void setJ2LoopbackStatus(int32_t tim2_cnt, uint32_t j2_z_cnt) {
        j2_tim2_count_ = tim2_cnt;
        j2_z_count_    = j2_z_cnt;
    }

    /** Called inside EXTI0 ISR (J1 Z rising edge). */
    inline void onJ1ZeroIsr() {
        synth_.triggerZ();
    }

    /**
     * Background main-loop service:
     *   - Runs 5-parameter Heydemann ellipse fit when 32 sectors are full.
     *   - Updates velocity estimate every 20 ms.
     */
    bool serviceMainLoop(uint32_t now_ms, bool (*irq_lock_fn)(void *ctx, HeydemannParams &p,
                                                             OnlineLissajousCalibrator &cal) = nullptr,
                         void *ctx = nullptr);

    InterpTelemetry telemetry() const;
    const OnlineLissajousCalibrator &calibrator() const { return cal_; }
    const PhaseInterpolator         &interpolator() const { return interp_; }
    const QuadratureSynthesizer     &synthesizer() const { return synth_; }
    QuadratureSynthesizer           &synthesizerMut() { return synth_; }

private:
    RuntimeConfig             cfg_{};
    OnlineLissajousCalibrator cal_{};
    PhaseInterpolator         interp_{};
    QuadratureSynthesizer     synth_{};

    volatile int16_t  last_raw_sin_   = 0;
    volatile int16_t  last_raw_cos_   = 0;
    volatile int16_t  last_cal_sin_   = 0;
    volatile int16_t  last_cal_cos_   = 0;
    volatile uint16_t last_raw_rad_   = 0U;
    volatile uint16_t last_cal_rad_   = 0U;
    volatile int32_t  last_phase_q31_ = 0;
    volatile uint32_t adc_sample_cnt_ = 0U;
    uint32_t          agc_gain_q14_   = 16384U;
    uint32_t          dac_scale_q14_  = 3557U;

    uint32_t last_vel_ms_  = 0U;
    uint32_t last_fit_ms_  = 0U;
    int64_t  last_vel_e64_ = 0;
    int32_t  vel_edges_s_  = 0;

    uint16_t v5_mv_         = 0U;
    bool     pwr_fault_     = false;
    bool     j1_p_          = false;
    bool     j1_q_          = false;
    int32_t  j2_tim2_count_ = 0;
    uint32_t j2_z_count_    = 0U;
};

}  // namespace grating::interp1000

#endif  // INTERP_ENGINE_HPP
