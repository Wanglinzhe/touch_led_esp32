#include "interp_engine.hpp"

#include <climits>
#include <cstring>

namespace grating::interp1000 {

InterpEngine::InterpEngine() {
    resetAll();
}

void InterpEngine::resetAll() {
    cfg_ = RuntimeConfig{};
    cal_.reset();
    interp_.reset();
    synth_.reset();
    last_raw_sin_   = 0;
    last_raw_cos_   = 0;
    last_cal_sin_   = 0;
    last_cal_cos_   = 0;
    last_raw_rad_   = 0U;
    last_cal_rad_   = 0U;
    last_phase_q31_ = 0;
    adc_sample_cnt_ = 0U;
    agc_gain_q14_   = 16384U;
    setDacAmpCounts(kDac1VppAmpDefault);
    last_vel_ms_    = 0U;
    last_fit_ms_    = 0U;
    last_vel_e64_   = 0;
    vel_edges_s_    = 0;
    j2_tim2_count_  = 0;
    j2_z_count_     = 0U;
}

void InterpEngine::resetCalibration() {
    cal_.reset();
    agc_gain_q14_ = 16384U;
    last_fit_ms_  = 0U;
}

void InterpEngine::setDacAmpCounts(uint16_t amp) {
    if (amp < kDac1VppAmpMin) { amp = kDac1VppAmpMin; }
    if (amp > kDac1VppAmpMax) { amp = kDac1VppAmpMax; }
    cfg_.dac_amp_counts = amp;
    /* Precompute Q14 scale outside ISR: dac_delta = norm * (amp / 4914) */
    dac_scale_q14_ = (static_cast<uint32_t>(amp) * 16384U + (static_cast<uint32_t>(kTargetRadius) / 2U)) /
                     static_cast<uint32_t>(kTargetRadius);
}

void InterpEngine::setDacZeroTrim(int16_t trim) {
    if (trim < kDacTrimMin) { trim = kDacTrimMin; }
    if (trim > kDacTrimMax) { trim = kDacTrimMax; }
    cfg_.dac_zero_trim = trim;
}

uint32_t InterpEngine::packCalibratedDacWord(int16_t norm_sin, int16_t norm_cos, bool los) const {
    int32_t center = static_cast<int32_t>(kDacMidCode) + static_cast<int32_t>(cfg_.dac_zero_trim);
    if (center < 0)    { center = 0; }
    if (center > 4095) { center = 4095; }
    if (los) {
        const uint32_t c = static_cast<uint32_t>(center);
        return (c << 16U) | c;
    }
    const int32_t ds = (static_cast<int32_t>(norm_sin) * static_cast<int32_t>(dac_scale_q14_) + 8192) >> 14;
    const int32_t dc = (static_cast<int32_t>(norm_cos) * static_cast<int32_t>(dac_scale_q14_) + 8192) >> 14;
    int32_t dac_s = center + ds;
    int32_t dac_c = center + dc;
    if (dac_s < 0)    { dac_s = 0; }
    if (dac_s > 4095) { dac_s = 4095; }
    if (dac_c < 0)    { dac_c = 0; }
    if (dac_c > 4095) { dac_c = 4095; }
    return (static_cast<uint32_t>(dac_c) << 16U) | static_cast<uint32_t>(dac_s);
}

void InterpEngine::setMinEdgeUs(uint16_t us) {
    if (us < kMinEdgeUsMin) { us = kMinEdgeUsMin; }
    if (us > kMinEdgeUsMax) { us = kMinEdgeUsMax; }
    setMinEdgeNs(static_cast<uint32_t>(us) * 1000U);
}

void InterpEngine::setMinEdgeNs(uint32_t ns) {
    if (ns < kMinEdgeNsMin) { ns = kMinEdgeNsMin; }
    if (ns > kMinEdgeNsMax) { ns = kMinEdgeNsMax; }
    cfg_.min_edge_ns = ns;
    uint32_t us = (ns + 500U) / 1000U;
    if (us < kMinEdgeUsMin) { us = kMinEdgeUsMin; }
    if (us > kMinEdgeUsMax) { us = kMinEdgeUsMax; }
    cfg_.min_edge_us = static_cast<uint16_t>(us);
}

void InterpEngine::setHystQ8(uint16_t h) {
    if (h > kHystQ8Max) { h = kHystQ8Max; }
    cfg_.hyst_q8 = h;
}

void InterpEngine::setZWidthEdges(uint8_t w) {
    if (w < kZWidthMin) { w = kZWidthMin; }
    if (w > kZWidthMax) { w = kZWidthMax; }
    cfg_.z_width_edges = w;
}

void InterpEngine::setLpfShift(uint8_t s) {
    if (s > kLpfShiftMax) { s = kLpfShiftMax; }
    cfg_.lpf_shift = s;
}

void InterpEngine::setStillBandEdges(uint8_t edges) {
    if (edges > kStillBandMax) { edges = kStillBandMax; }
    cfg_.still_band_edges = edges;
}

void InterpEngine::zeroPosition() {
    /* Keep Gray-code output phase continuous (do not jump emitted_edge_32_) so ZERO
     * mid-motion never injects an illegal 2-bit transition or J2 mismatch. */
    interp_.setLogicalOrigin(synth_.emittedEdge64());
    synth_.zeroSelfCount();
    synth_.clearPeakAndOverspeed();
    j2_tim2_count_ = 0;
    j2_z_count_    = 0U;
    last_vel_e64_  = synth_.emittedEdge64();
}

void InterpEngine::clearFaults() {
    synth_.clearPeakAndOverspeed();
}

void InterpEngine::applyNvRecord(const InterpNvRecord &rec) {
    if (!rec.isValid()) {
        return;
    }
    cfg_.drive_mode     = static_cast<DriveMode>(rec.drive_mode);
    cfg_.out_mode       = static_cast<OutputMode>(rec.out_mode);
    setDacAmpCounts(rec.dac_amp_counts);
    setDacZeroTrim(rec.dac_zero_trim);
    cfg_.cal_mode       = static_cast<CalMode>(rec.cal_mode);
    setMinEdgeNs(rec.min_edge_ns);
    cfg_.hyst_q8        = rec.hyst_q8;
    cfg_.z_width_edges  = rec.z_width_edges;
    cfg_.invert_dir     = rec.invert_dir;
    cfg_.los_min_radius   = rec.los_min_radius;
    cfg_.lpf_shift        = rec.lpf_shift;
    cfg_.still_band_edges = rec.still_band_edges;
    cfg_.z_mode           = static_cast<ZMode>(rec.z_mode);
    if (rec.cal_valid != 0U) {
        cal_.loadParams(rec.offset_sin, rec.offset_cos,
                        rec.gain_sin_q14, rec.gain_cos_q14,
                        rec.phase_k_q14, true);
    }
}

void InterpEngine::exportNvRecord(InterpNvRecord &rec) const {
    std::memset(&rec, 0, sizeof(rec));
    rec.magic          = kNvMagic;
    rec.version        = kNvVersion;
    rec.drive_mode     = static_cast<uint8_t>(cfg_.drive_mode);
    rec.out_mode       = static_cast<uint8_t>(cfg_.out_mode);
    rec.dac_amp_counts = cfg_.dac_amp_counts;
    rec.dac_zero_trim  = cfg_.dac_zero_trim;
    rec.cal_mode       = static_cast<uint8_t>(cfg_.cal_mode);
    rec.min_edge_us    = cfg_.min_edge_us;
    rec.min_edge_ns    = cfg_.min_edge_ns;
    rec.hyst_q8        = cfg_.hyst_q8;
    rec.z_width_edges  = cfg_.z_width_edges;
    rec.invert_dir     = cfg_.invert_dir;
    rec.los_min_radius = cfg_.los_min_radius;

    const HeydemannParams &p = cal_.params();
    rec.offset_sin   = p.offset_sin;
    rec.offset_cos   = p.offset_cos;
    rec.gain_sin_q14 = p.gain_sin_q14;
    rec.gain_cos_q14 = p.gain_cos_q14;
    rec.phase_k_q14  = p.phase_k_q14;
    rec.cal_valid        = p.valid ? 1U : 0U;
    rec.lpf_shift        = cfg_.lpf_shift;
    rec.still_band_edges = cfg_.still_band_edges;
    rec.z_mode           = static_cast<uint8_t>(cfg_.z_mode);
    rec.updateCrc();
}

void InterpEngine::onAdcSampleIsr(int16_t raw_sin, int16_t raw_cos, PhaseModFn phase_fn,
                                  bool feed_cal, uint32_t *out_dac_word) {
    /* Always feed UNFILTERED raw (SIN, COS) into Lissajous calibrator & CORDIC so fast motion
     * never shrinks the circle or biases the Heydemann ellipse fit. LPF runs in phase domain. */
    last_raw_sin_ = raw_sin;
    last_raw_cos_ = raw_cos;

    const bool bypass = (cfg_.cal_mode == CalMode::Bypass);
    const bool cal_valid = cal_.params().valid;

    int16_t cal_sin = raw_sin;
    int16_t cal_cos = raw_cos;
    int32_t cal_phase = 0;
    uint16_t cal_rad  = 0U;

    if (bypass || !cal_valid) {
        int32_t rough_phase = 0;
        uint16_t rough_rad  = 0U;
        phase_fn(raw_cos, raw_sin, rough_phase, rough_rad);
        last_raw_rad_ = rough_rad;
        if (feed_cal) {
            cal_.feedSample(raw_sin, raw_cos, rough_phase, rough_rad, cfg_.cal_mode);
        }
        cal_sin   = raw_sin;
        cal_cos   = raw_cos;
        cal_phase = rough_phase;
        cal_rad   = rough_rad;
    } else if (feed_cal) {
        int32_t rough_phase = 0;
        uint16_t rough_rad  = 0U;
        phase_fn(raw_cos, raw_sin, rough_phase, rough_rad);
        last_raw_rad_ = rough_rad;
        cal_.feedSample(raw_sin, raw_cos, rough_phase, rough_rad, cfg_.cal_mode);
        cal_.apply(raw_sin, raw_cos, false, cal_sin, cal_cos);
        phase_fn(cal_cos, cal_sin, cal_phase, cal_rad);
    } else {
        /* Fast path for 250 kSPS intermediate samples once locked: skip redundant raw CORDIC */
        cal_.apply(raw_sin, raw_cos, false, cal_sin, cal_cos);
        phase_fn(cal_cos, cal_sin, cal_phase, cal_rad);
    }

    last_phase_q31_ = cal_phase;

    /* Common-mode AGC updates once per frame (feed_cal) for telemetry & 1Vpp DAC output.
     * interp_.update() receives PRE-AGC cal_phase and cal_rad (0.000 deg phase error, LOS preserved). */
    int16_t disp_sin = cal_sin;
    int16_t disp_cos = cal_cos;
    if (feed_cal || (out_dac_word != nullptr)) {
        if (bypass || !cal_valid) {
            if (feed_cal) {
                agc_gain_q14_ = 16384U;
            }
        } else {
            if (feed_cal && (cal_rad >= cfg_.los_min_radius)) {
                const uint32_t r_out = (static_cast<uint32_t>(cal_rad) * agc_gain_q14_) >> 14U;
                int32_t err = kTargetRadius - static_cast<int32_t>(r_out);
                if (err > kTargetRadius)  { err = kTargetRadius; }
                if (err < -kTargetRadius) { err = -kTargetRadius; }
                const int32_t prod = err * static_cast<int32_t>(agc_gain_q14_);
                int32_t step = (prod >= 0) ? (prod >> 16) : -((-prod) >> 16);
                /* Rate-limit AGC step (<= 0.39%/frame) so isolated 1-sample glitches never jerk gain */
                if (step > 64)  { step = 64; }
                if (step < -64) { step = -64; }
                int32_t next_g = static_cast<int32_t>(agc_gain_q14_) + step;
                if (next_g < 4096)  { next_g = 4096; }
                if (next_g > 65536) { next_g = 65536; }
                agc_gain_q14_ = static_cast<uint32_t>(next_g);
            }
            const int32_t ds = (static_cast<int32_t>(cal_sin) * static_cast<int32_t>(agc_gain_q14_) + 8192) >> 14;
            const int32_t dc = (static_cast<int32_t>(cal_cos) * static_cast<int32_t>(agc_gain_q14_) + 8192) >> 14;
            disp_sin = static_cast<int16_t>((ds > 16383) ? 16383 : ((ds < -16383) ? -16383 : ds));
            disp_cos = static_cast<int16_t>((dc > 16383) ? 16383 : ((dc < -16383) ? -16383 : dc));
        }

        if (feed_cal) {
            last_cal_sin_ = disp_sin;
            last_cal_cos_ = disp_cos;
            last_cal_rad_ = (bypass || !cal_valid)
                                ? cal_rad
                                : static_cast<uint16_t>((static_cast<uint32_t>(cal_rad) * agc_gain_q14_ + 8192U) >> 14U);
        }
    }

    const bool was_init = interp_.isInitialized();
    interp_.update(cal_phase, cal_rad, cfg_.hyst_q8, cfg_.los_min_radius,
                   cfg_.invert_dir != 0U, cfg_.still_band_edges, cfg_.lpf_shift);
    if (!was_init && interp_.isInitialized()) {
        synth_.syncToEdge(interp_.targetEdge32(), interp_.targetEdge64());
        last_vel_e64_ = synth_.emittedEdge64();
    }

    if (out_dac_word != nullptr) {
        *out_dac_word = packCalibratedDacWord(disp_sin, disp_cos, interp_.losFault());
    }

    adc_sample_cnt_++;
}

bool InterpEngine::serviceMainLoop(uint32_t now_ms,
                                   bool (*irq_lock_fn)(void *ctx, HeydemannParams &p,
                                                       OnlineLissajousCalibrator &cal),
                                   void *ctx) {
    bool fitted = false;
    const bool need_fit = !cal_.params().valid || ((now_ms - last_fit_ms_) >= 250U);
    if (cal_.fitReady() && (cfg_.cal_mode == CalMode::AutoOnline) && need_fit) {
        last_fit_ms_ = now_ms;
        HeydemannParams next_p{};
        if (cal_.runFit(next_p)) {
            if (irq_lock_fn != nullptr) {
                (void)irq_lock_fn(ctx, next_p, cal_);
            } else {
                cal_.commitParams(next_p);
            }
            fitted = true;
        }
    }

    const uint32_t dt_ms = now_ms - last_vel_ms_;
    if (dt_ms >= 20U) {
        const int64_t cur_e64 = synth_.emittedEdge64();
        const int64_t de = cur_e64 - last_vel_e64_;
        vel_edges_s_ = static_cast<int32_t>((de * 1000LL) / static_cast<int64_t>(dt_ms));
        last_vel_e64_ = cur_e64;
        last_vel_ms_  = now_ms;
    }

    return fitted;
}

InterpTelemetry InterpEngine::telemetry() const {
    InterpTelemetry t{};
    t.raw_sin         = last_raw_sin_;
    t.raw_cos         = last_raw_cos_;
    t.cal_sin         = last_cal_sin_;
    t.cal_cos         = last_cal_cos_;
    t.raw_radius      = last_raw_rad_;
    t.cal_radius      = last_cal_rad_;
    /* phase_q31 / 2^31 * 180000 mdeg */
    t.phase_deg_milli = static_cast<int32_t>(
        (static_cast<int64_t>(last_phase_q31_) * 180000LL) / 2147483648LL);
    t.target_edge_64  = interp_.logicalTargetEdge64();
    t.emitted_edge_64 = synth_.emittedEdge64() - interp_.logicalZeroOffset();
    t.decoded_edge_64 = synth_.decodedCount();
    t.illegal_jumps   = synth_.illegalJumps();
    t.j2_tim2_count   = j2_tim2_count_;
    t.j2_z_count      = j2_z_count_;
    t.backlog         = synth_.backlog();
    t.peak_backlog    = synth_.peakBacklog();
    t.vel_edges_s     = vel_edges_s_;
    t.z_in_count      = synth_.zInCount();
    t.z_out_count     = synth_.zOutCount();
    t.sector_mask     = cal_.sectorMask();
    t.adc_sample_cnt  = adc_sample_cnt_;
    t.v5_mv           = v5_mv_;
    t.los_fault       = interp_.losFault();
    t.overspeed_fault = synth_.overspeedFlag();
    t.pwr_fault       = pwr_fault_;
    t.still_locked    = interp_.isStillLocked();
    t.j1_p            = j1_p_;
    t.j1_q            = j1_q_;
    t.cal             = cal_.params();
    return t;
}

}  // namespace grating::interp1000
