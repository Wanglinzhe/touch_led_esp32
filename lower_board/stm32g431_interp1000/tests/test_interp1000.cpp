#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>

#include "interp_engine.hpp"

using namespace grating::interp1000;

namespace {

constexpr double kPi = 3.14159265358979323846;

/* Software reference matching STM32 CORDIC Q1.31 output */
void swPhaseMod(int16_t cos_val, int16_t sin_val, int32_t &phase_q31, uint16_t &radius) {
    if ((cos_val == 0) && (sin_val == 0)) {
        phase_q31 = 0;
        radius = 0U;
        return;
    }
    const double dcos = static_cast<double>(cos_val);
    const double dsin = static_cast<double>(sin_val);
    const double ang_norm = std::atan2(dsin, dcos) / kPi;  /* [-1, +1] */
    double scaled = ang_norm * 2147483648.0;
    if (scaled >= 2147483647.0)  { scaled = 2147483647.0; }
    if (scaled <= -2147483648.0) { scaled = -2147483648.0; }
    phase_q31 = static_cast<int32_t>(std::llround(scaled));
    radius = static_cast<uint16_t>(std::lround(std::sqrt(dcos * dcos + dsin * dsin)));
}

/* Independent software x4 quadrature decoder */
struct QuadDecoder {
    bool init = false;
    uint8_t prev = 0U;
    int64_t count = 0;
    int illegal_jumps = 0;

    void feed(bool a, bool b) {
        const uint8_t cur = static_cast<uint8_t>((a ? 2U : 0U) | (b ? 1U : 0U));
        if (!init) {
            init = true;
            prev = cur;
            return;
        }
        if (cur == prev) {
            return;
        }
        /* Expected Gray code forward: 0(00) -> 2(10) -> 3(11) -> 1(01) -> 0(00) */
        const uint8_t trans = static_cast<uint8_t>((prev << 2U) | cur);
        switch (trans) {
            case 0b0010: case 0b1011: case 0b1101: case 0b0100:
                count++;
                break;
            case 0b0001: case 0b0111: case 0b1110: case 0b1000:
                count--;
                break;
            default:
                illegal_jumps++;
                break;
        }
        prev = cur;
    }
};

void fail(const char *msg, const char *detail = "") {
    std::fprintf(stderr, "FAIL: %s %s\n", msg, detail);
    std::exit(1);
}

void assertTrue(bool cond, const char *msg) {
    if (!cond) {
        fail(msg);
    }
}

void testHeydemannCalibration() {
    std::printf("[1/10] Testing 5-parameter Heydemann ellipse calibration (1.000 Vpp = %d)...\n", kTargetRadius);
    constexpr double kOffS   = 240.0;
    constexpr double kOffC   = -195.0;
    constexpr double kAmpS   = 4400.0;
    constexpr double kAmpC   = 3550.0;
    constexpr double kDeltaD = 11.5;
    constexpr double kDeltaR = kDeltaD * kPi / 180.0;

    OnlineLissajousCalibrator cal;
    std::mt19937 rng(42U);
    std::uniform_real_distribution<double> noise(-3.0, 3.0);

    /* Simulate non-uniform motion with pauses in quadrant 1 */
    for (int i = 0; i < 4000; ++i) {
        double theta = 0.0;
        if (i < 500) {
            theta = 0.4 + 0.02 * std::sin(i * 0.1);  /* Stall/pause in Q1 */
        } else {
            theta = (static_cast<double>(i - 500) / 3500.0) * (6.0 * kPi);
        }
        const int16_t rs = static_cast<int16_t>(std::lround(kOffS + kAmpS * std::sin(theta) + noise(rng)));
        const int16_t rc = static_cast<int16_t>(std::lround(kOffC + kAmpC * std::cos(theta + kDeltaR) + noise(rng)));
        int32_t ph = 0;
        uint16_t rad = 0U;
        swPhaseMod(rc, rs, ph, rad);
        cal.feedSample(rs, rc, ph, rad, CalMode::AutoOnline);
    }

    assertTrue(cal.fitReady(), "calibrator should have all 32 sectors ready");
    HeydemannParams p{};
    assertTrue(cal.runFit(p), "runFit should succeed");
    cal.commitParams(p);

    const double err_os = std::fabs(p.offset_sin - kOffS);
    const double err_oc = std::fabs(p.offset_cos - kOffC);
    const double err_as_pct = std::fabs(p.amp_sin - kAmpS) / kAmpS * 100.0;
    const double err_ac_pct = std::fabs(p.amp_cos - kAmpC) / kAmpC * 100.0;
    const double err_deg = std::fabs(p.phase_err_deg - kDeltaD);

    std::printf("  recovered: off=(%d,%d) amp=(%.1f,%.1f) dphi=%.3f deg rms=%.3f%%\n",
                p.offset_sin, p.offset_cos, p.amp_sin, p.amp_cos, p.phase_err_deg, p.fit_rms_pct);

    assertTrue(err_os <= 3.5, "offset_sin error > 3.5 counts");
    assertTrue(err_oc <= 3.5, "offset_cos error > 3.5 counts");
    assertTrue(err_as_pct <= 0.5, "amp_sin error > 0.5%");
    assertTrue(err_ac_pct <= 0.5, "amp_cos error > 0.5%");
    assertTrue(err_deg <= 0.15, "phase_err_deg error > 0.15 deg");

    /* Verify post-calibration radial ripple & max angular error (clean input) */
    double max_rad_err_pct = 0.0;
    double max_ang_err_deg = 0.0;
    for (int i = 0; i < 1000; ++i) {
        const double theta = (static_cast<double>(i) / 1000.0) * (2.0 * kPi);
        const int16_t rs = static_cast<int16_t>(std::lround(kOffS + kAmpS * std::sin(theta)));
        const int16_t rc = static_cast<int16_t>(std::lround(kOffC + kAmpC * std::cos(theta + kDeltaR)));
        int16_t cs = 0, cc = 0;
        cal.apply(rs, rc, false, cs, cc);
        const double r = std::sqrt(static_cast<double>(cs) * cs + static_cast<double>(cc) * cc);
        const double rad_err = std::fabs(r - kTargetRadius) / kTargetRadius * 100.0;
        if (rad_err > max_rad_err_pct) { max_rad_err_pct = rad_err; }

        double a_err = std::atan2(static_cast<double>(cs), static_cast<double>(cc)) -
                       std::atan2(std::sin(theta), std::cos(theta));
        while (a_err > kPi)  { a_err -= 2.0 * kPi; }
        while (a_err < -kPi) { a_err += 2.0 * kPi; }
        const double a_deg = std::fabs(a_err) * (180.0 / kPi);
        if (a_deg > max_ang_err_deg) { max_ang_err_deg = a_deg; }
    }
    std::printf("  post-cal max radial ripple=%.3f%%, max angle error=%.3f deg\n",
                max_rad_err_pct, max_ang_err_deg);
    assertTrue(max_rad_err_pct < 0.5, "post-cal radial ripple >= 0.5%");
    assertTrue(max_ang_err_deg < 0.15, "post-cal angle error >= 0.15 deg");

    /* Confirm staying in a single sector does NOT trigger repeated refits */
    for (int i = 0; i < 2000; ++i) {
        const double theta = 0.5 + 0.002 * std::sin(i * 0.1);
        const int16_t rs = static_cast<int16_t>(std::lround(kOffS + kAmpS * std::sin(theta)));
        const int16_t rc = static_cast<int16_t>(std::lround(kOffC + kAmpC * std::cos(theta + kDeltaR)));
        int32_t ph = 0;
        uint16_t rad = 0U;
        swPhaseMod(rc, rs, ph, rad);
        cal.feedSample(rs, rc, ph, rad, CalMode::AutoOnline);
    }
    assertTrue(!cal.fitReady(), "stationary samples in one sector must not re-trigger fit");

    /* Confirm oscillating 5000 times right across a sector boundary (k <-> k+1)
     * does NOT trigger a refit storm */
    const double boundary_theta = kPi / 16.0;  /* 11.25 deg boundary */
    for (int i = 0; i < 5000; ++i) {
        const double theta = boundary_theta + ((i & 1) ? 0.015 : -0.015);
        const int16_t rs = static_cast<int16_t>(std::lround(kOffS + kAmpS * std::sin(theta)));
        const int16_t rc = static_cast<int16_t>(std::lround(kOffC + kAmpC * std::cos(theta + kDeltaR)));
        int32_t ph = 0;
        uint16_t rad = 0U;
        swPhaseMod(rc, rs, ph, rad);
        cal.feedSample(rs, rc, ph, rad, CalMode::AutoOnline);
    }
    assertTrue(!cal.fitReady(), "boundary oscillation (k <-> k+1) must not re-trigger fit");
}

void testInterpolationAndReversal() {
    std::printf("[2/10] Testing 1000x (4000 edge/cycle) interpolation & reversal...\n");
    InterpEngine eng;
    eng.setCalMode(CalMode::Bypass);
    eng.setLpfShift(0U);
    eng.setStillBandEdges(0U);
    QuadDecoder dec;

    auto feedTheta = [&](double theta, int synth_ticks) {
        const int16_t rs = static_cast<int16_t>(std::lround(4096.0 * std::sin(theta)));
        const int16_t rc = static_cast<int16_t>(std::lround(4096.0 * std::cos(theta)));
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod);
        for (int t = 0; t < synth_ticks; ++t) {
            bool a = false, b = false, z = false;
            eng.onTim7TickIsr(a, b, z);
            eng.observeOutputAbIsr(a, b);
            dec.feed(a, b);
        }
    };

    /* Prime at theta = 0 */
    feedTheta(0.0, 4);

    /* Sweep +3 full cycles (+12000 edges) */
    constexpr int kStepsFwd = 6000;
    for (int i = 1; i <= kStepsFwd; ++i) {
        const double theta = (static_cast<double>(i) / static_cast<double>(kStepsFwd)) * (6.0 * kPi);
        feedTheta(theta, 4);
    }
    /* Sweep -2 full cycles (-8000 edges) */
    constexpr int kStepsRev = 4000;
    for (int i = 1; i <= kStepsRev; ++i) {
        const double theta = 6.0 * kPi - (static_cast<double>(i) / static_cast<double>(kStepsRev)) * (4.0 * kPi);
        feedTheta(theta, 4);
    }
    /* Let synthesizer settle */
    for (int t = 0; t < 20; ++t) {
        bool a = false, b = false, z = false;
        eng.onTim7TickIsr(a, b, z);
        dec.feed(a, b);
    }

    const InterpTelemetry tel = eng.telemetry();
    std::printf("  decoded=%lld emitted=%lld target=%lld illegal_jumps=%d\n",
                static_cast<long long>(dec.count),
                static_cast<long long>(tel.emitted_edge_64),
                static_cast<long long>(tel.target_edge_64),
                dec.illegal_jumps);

    assertTrue(dec.illegal_jumps == 0, "illegal 2-bit Gray-code jump detected");
    assertTrue(std::llabs(tel.emitted_edge_64 - 4000LL) <= 1LL, "net emitted count != +4000 (+/-1)");
    assertTrue(dec.count == tel.emitted_edge_64, "decoder count mismatch vs emitted count");
    assertTrue(tel.illegal_jumps == 0U, "self-decoder reported illegal jumps");
    assertTrue(tel.decoded_edge_64 == tel.emitted_edge_64, "self-decoder count mismatch");

    /* Verify ZERO pressed while lag != 0 keeps Gray-code phase continuous (0 illegal jumps) */
    for (int i = 1; i <= 50; ++i) {
        const double theta = 2.0 * kPi + (static_cast<double>(i) / 200.0) * (2.0 * kPi);
        const int16_t rs = static_cast<int16_t>(std::lround(4096.0 * std::sin(theta)));
        const int16_t rc = static_cast<int16_t>(std::lround(4096.0 * std::cos(theta)));
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod);
    }
    assertTrue(eng.synthesizer().backlog() != 0 ||
               eng.interpolator().targetEdge32() != eng.synthesizer().emittedEdge32(),
               "expected nonzero lag before mid-motion ZERO");
    eng.zeroPosition();
    for (int t = 0; t < 2000; ++t) {
        bool a = false, b = false, z = false;
        eng.onTim7TickIsr(a, b, z);
        eng.observeOutputAbIsr(a, b);
        dec.feed(a, b);
    }
    const InterpTelemetry tel_z = eng.telemetry();
    assertTrue(dec.illegal_jumps == 0, "illegal Gray-code jump after mid-motion ZERO");
    assertTrue(tel_z.illegal_jumps == 0U, "self-decoder illegal jump after mid-motion ZERO");
    assertTrue(tel_z.decoded_edge_64 == tel_z.emitted_edge_64,
               "self-decoder mismatch vs logical emitted count after mid-motion ZERO");
    assertTrue(tel_z.backlog == 0, "synthesizer failed to settle after mid-motion ZERO");
}

void testStandstillHysteresis() {
    std::printf("[3/10] Testing standstill anti-jitter hysteresis...\n");
    InterpEngine eng;
    eng.setCalMode(CalMode::Bypass);
    eng.setLpfShift(0U);
    eng.setStillBandEdges(0U);
    eng.setHystQ8(90U);  /* 0.352 edge deadband */

    /* Place right on an edge boundary: 0.5 edges = 0.5 / 4000 * 2pi */
    const double base_theta = (0.5 / 4000.0) * (2.0 * kPi);
    const int16_t s0 = static_cast<int16_t>(std::lround(4096.0 * std::sin(base_theta)));
    const int16_t c0 = static_cast<int16_t>(std::lround(4096.0 * std::cos(base_theta)));
    eng.onAdcSampleIsr(s0, c0, &swPhaseMod);

    std::mt19937 rng(123U);
    std::uniform_real_distribution<double> jitter(-0.25, 0.25);

    int toggles = 0;
    bool prev_a = false, prev_b = false, prev_z = false;
    eng.onTim7TickIsr(prev_a, prev_b, prev_z);

    for (int i = 0; i < 10000; ++i) {
        const double theta = base_theta + (jitter(rng) / 4000.0) * (2.0 * kPi);
        const int16_t rs = static_cast<int16_t>(std::lround(4096.0 * std::sin(theta)));
        const int16_t rc = static_cast<int16_t>(std::lround(4096.0 * std::cos(theta)));
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod);
        bool a = false, b = false, z = false;
        eng.onTim7TickIsr(a, b, z);
        if ((a != prev_a) || (b != prev_b)) {
            toggles++;
        }
        prev_a = a;
        prev_b = b;
    }

    std::printf("  spurious toggles over 10000 noisy samples: %d\n", toggles);
    assertTrue(toggles == 0, "expected 0 spurious toggles at standstill");
}

void testIndexZAlignmentAndWidth() {
    std::printf("[4/10] Testing index Z pulse alignment & width...\n");
    InterpEngine eng;
    eng.setCalMode(CalMode::Bypass);
    eng.setLpfShift(0U);
    eng.setStillBandEdges(0U);
    eng.setZMode(ZMode::HeadIndex);
    eng.setZWidthEdges(2U);

    int z_high_edges = 0;
    bool z_aligned_ab_11 = false;
    bool z_prev = false;
    bool a_prev = false, b_prev = false;
    int64_t e_prev = 0;

    auto step = [&](double theta) {
        const int16_t rs = static_cast<int16_t>(std::lround(4096.0 * std::sin(theta)));
        const int16_t rc = static_cast<int16_t>(std::lround(4096.0 * std::cos(theta)));
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod);
        for (int t = 0; t < 4; ++t) {
            bool a = false, b = false, z = false;
            eng.onTim7TickIsr(a, b, z);
            const int64_t e_cur = eng.synthesizer().emittedEdge64();
            if (!z_prev && z) {
                z_aligned_ab_11 = (a && b);
            }
            if (z && (e_cur != e_prev || !z_prev)) {
                z_high_edges++;
            }
            z_prev = z;
            a_prev = a;
            b_prev = b;
            e_prev = e_cur;
        }
    };

    (void)a_prev;
    (void)b_prev;

    for (int i = 0; i < 40; ++i) {
        if (i == 10) {
            eng.onJ1ZeroIsr();
        }
        step((static_cast<double>(i) / 4000.0) * (2.0 * kPi));
    }

    std::printf("  z_aligned_ab_11=%d z_high_edges=%d z_out_count=%u\n",
                z_aligned_ab_11 ? 1 : 0, z_high_edges, eng.synthesizer().zOutCount());
    assertTrue(eng.synthesizer().zOutCount() == 1U, "expected exactly 1 Z output pulse");
    assertTrue(z_aligned_ab_11, "Z pulse did not align to A=1, B=1");
    assertTrue(z_high_edges == 2, "Z pulse width != 2 quadrature counts");
    assertTrue(!eng.synthesizer().zActive(), "Z pulse stayed stuck HIGH");
}

void testLosAndOverspeed() {
    std::printf("[5/10] Testing LOS freeze & overspeed pacing...\n");
    InterpEngine eng;
    eng.setCalMode(CalMode::Bypass);
    eng.setLpfShift(0U);
    eng.setStillBandEdges(0U);
    eng.setLosMinRadius(400U);

    eng.onAdcSampleIsr(0, 4096, &swPhaseMod);
    const int64_t e_before = eng.interpolator().targetEdge64();

    /* Signal drops out (radius = 100 < 400) */
    eng.onAdcSampleIsr(100, 0, &swPhaseMod);
    assertTrue(eng.interpolator().losFault(), "LOS fault not asserted");
    assertTrue(eng.interpolator().targetEdge64() == e_before, "target moved during LOS");

    /* Recover signal and inject rapid step > 1 full cycle (4500 edges) */
    for (int i = 1; i <= 3; ++i) {
        const double theta = static_cast<double>(i) * (0.75 * kPi);  /* +3/8 cycle per sample = +1500 edges */
        const int16_t rs = static_cast<int16_t>(std::lround(4096.0 * std::sin(theta)));
        const int16_t rc = static_cast<int16_t>(std::lround(4096.0 * std::cos(theta)));
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod);
    }
    assertTrue(!eng.interpolator().losFault(), "LOS fault did not clear");

    /* Pump TIM7 and verify zero illegal jumps and overspeed flagged */
    QuadDecoder dec;
    bool a = false, b = false, z = false;
    for (int t = 0; t < 5000; ++t) {
        eng.onTim7TickIsr(a, b, z);
        dec.feed(a, b);
    }
    const InterpTelemetry tel = eng.telemetry();
    std::printf("  peak_backlog=%d overspeed=%d illegal_jumps=%d final_lag=%d\n",
                tel.peak_backlog, tel.overspeed_fault ? 1 : 0, dec.illegal_jumps, tel.backlog);
    assertTrue(tel.overspeed_fault, "overspeed flag not set on >4000-edge burst");
    assertTrue(dec.illegal_jumps == 0, "illegal Gray-code jump during overspeed catch-up");
    assertTrue(tel.backlog == 0, "synthesizer failed to catch up to target");
}

void testNvRecordCrc() {
    std::printf("[6/10] Testing NV record CRC32 round-trip & corruption check...\n");
    InterpEngine eng1;
    eng1.setDriveMode(DriveMode::DacSymmetric);
    eng1.setOutputMode(OutputMode::Ttl1000x);
    eng1.setDacAmpCounts(1234U);
    eng1.setDacZeroTrim(-42);
    eng1.setCalMode(CalMode::Frozen);
    eng1.setMinEdgeNs(100U);
    eng1.setHystQ8(64U);
    eng1.setZWidthEdges(3U);
    eng1.setInvertDir(true);
    eng1.setLosMinRadius(650U);
    eng1.setLpfShift(5U);
    eng1.setStillBandEdges(8U);
    eng1.setZMode(ZMode::HeadIndex);

    InterpNvRecord rec{};
    eng1.exportNvRecord(rec);
    assertTrue(rec.isValid(), "exported NV record should be valid");

    InterpEngine eng2;
    eng2.applyNvRecord(rec);
    assertTrue(eng2.config().drive_mode == DriveMode::DacSymmetric, "drive_mode mismatch");
    assertTrue(eng2.config().out_mode == OutputMode::Ttl1000x, "out_mode mismatch");
    assertTrue(eng2.config().dac_amp_counts == 1234U, "dac_amp_counts mismatch");
    assertTrue(eng2.config().dac_zero_trim == -42, "dac_zero_trim mismatch");
    assertTrue(eng2.config().cal_mode == CalMode::Frozen, "cal_mode mismatch");
    assertTrue(eng2.config().min_edge_ns == 100U, "min_edge_ns mismatch");
    assertTrue(eng2.config().min_edge_us == 1U, "min_edge_us mismatch");
    assertTrue(eng2.config().hyst_q8 == 64U, "hyst_q8 mismatch");
    assertTrue(eng2.config().z_width_edges == 3U, "z_width_edges mismatch");
    assertTrue(eng2.config().invert_dir == 1U, "invert_dir mismatch");
    assertTrue(eng2.config().los_min_radius == 650U, "los_min_radius mismatch");
    assertTrue(eng2.config().lpf_shift == 5U, "lpf_shift mismatch");
    assertTrue(eng2.config().still_band_edges == 8U, "still_band_edges mismatch");
    assertTrue(eng2.config().z_mode == ZMode::HeadIndex, "z_mode mismatch");

    rec.min_edge_ns ^= 0x01U;
    assertTrue(!rec.isValid(), "corrupted NV record should be rejected");

    /* Verify EMA pre-filter attenuates wideband standstill noise */
    InterpEngine eng_raw, eng_lpf;
    eng_raw.setCalMode(CalMode::Bypass);
    eng_raw.setLpfShift(0U);
    eng_lpf.setCalMode(CalMode::Bypass);
    eng_lpf.setLpfShift(4U);
    std::mt19937 rng(7U);
    std::uniform_int_distribution<int> n(-60, 60);
    int64_t span_raw_min = 0, span_raw_max = 0, span_lpf_min = 0, span_lpf_max = 0;
    for (int i = 0; i < 400; ++i) {
        const int16_t s = static_cast<int16_t>(-1800 + n(rng));
        const int16_t c = static_cast<int16_t>(6300 + n(rng));
        eng_raw.onAdcSampleIsr(s, c, &swPhaseMod);
        eng_lpf.onAdcSampleIsr(s, c, &swPhaseMod);
        if (i >= 50) {
            const int64_t er = eng_raw.interpolator().logicalTargetEdge64();
            const int64_t el = eng_lpf.interpolator().logicalTargetEdge64();
            if (i == 50) {
                span_raw_min = span_raw_max = er;
                span_lpf_min = span_lpf_max = el;
            } else {
                if (er < span_raw_min) { span_raw_min = er; }
                if (er > span_raw_max) { span_raw_max = er; }
                if (el < span_lpf_min) { span_lpf_min = el; }
                if (el > span_lpf_max) { span_lpf_max = el; }
            }
        }
    }
    const int64_t jit_raw = span_raw_max - span_raw_min;
    const int64_t jit_lpf = span_lpf_max - span_lpf_min;
    std::printf("  LPF noise jitter span: raw=%lld edges -> lpf4=%lld edges\n",
                static_cast<long long>(jit_raw), static_cast<long long>(jit_lpf));
    assertTrue(jit_lpf * 2 <= jit_raw, "LPF should cut standstill jitter by at least 2x");
}

void testStandstillVibrationLock() {
    std::printf("[7/10] Testing adaptive standstill lock (+/-6 edges = +/-30 nm, 200ms)...\n");
    InterpEngine eng;
    eng.setCalMode(CalMode::Bypass);
    eng.setLpfShift(4U);
    eng.setStillBandEdges(6U);

    const double base_theta = 1.64;  /* ~94 deg, worst-case COS slope */
    bool a = false, b = false, z = false;
    int64_t locked_edge_start = 0;
    int locked_toggles = 0;

    for (int i = 0; i < 24000; ++i) {
        /* +/-4.5 edges (+/-22.5 nm) bench vibration */
        const double vib_edges = 4.5 * std::sin(i * 0.037);
        const double theta = base_theta + (vib_edges / 4000.0) * (2.0 * kPi);
        const int16_t rs = static_cast<int16_t>(std::lround(4660.0 * std::sin(theta)));
        const int16_t rc = static_cast<int16_t>(std::lround(4660.0 * std::cos(theta)));
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod);
        eng.onTim7TickIsr(a, b, z);
        if (i == 21000) {
            assertTrue(eng.interpolator().isStillLocked(), "should be still-locked after 20000+ samples");
            locked_edge_start = eng.synthesizer().emittedEdge64();
        } else if (i > 21000) {
            if (eng.synthesizer().emittedEdge64() != locked_edge_start) {
                locked_toggles++;
            }
        }
    }
    std::printf("  locked=%d toggles_while_vibrating=%d\n",
                eng.interpolator().isStillLocked() ? 1 : 0, locked_toggles);
    assertTrue(locked_toggles == 0, "expected 0 output pulses while bench vibrates within +/-6 edges");

    /* Sweep +100 edges -> must immediately unlock and track accurately */
    for (int i = 1; i <= 480; ++i) {
        const double move_edges = (i <= 400) ? ((static_cast<double>(i) / 400.0) * 100.0) : 100.0;
        const double theta = base_theta + (move_edges / 4000.0) * (2.0 * kPi);
        const int16_t rs = static_cast<int16_t>(std::lround(4660.0 * std::sin(theta)));
        const int16_t rc = static_cast<int16_t>(std::lround(4660.0 * std::cos(theta)));
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod);
        eng.onTim7TickIsr(a, b, z);
    }
    const int64_t delta_e = eng.synthesizer().emittedEdge64() - locked_edge_start;
    std::printf("  unlocked=%d delta_after_100_move=%lld\n",
                eng.interpolator().isStillLocked() ? 0 : 1, static_cast<long long>(delta_e));
    assertTrue(!eng.interpolator().isStillLocked(), "must unlock on +100 edge motion");
    assertTrue(std::llabs(delta_e - 100LL) <= 5LL, "tracking mismatch after unlock");
}

void testPerCycleZOutput() {
    std::printf("[8/10] Testing phase-locked 1-Z-per-cycle output (4000 edges/cycle)...\n");
    InterpEngine eng;
    eng.setCalMode(CalMode::Bypass);
    eng.setLpfShift(0U);
    eng.setStillBandEdges(0U);
    eng.setZMode(ZMode::PerCycle);
    eng.setZWidthEdges(2U);

    int64_t last_z_rise_e = 0;
    bool have_last = false;
    bool prev_z = false;
    int z_pulses = 0;
    int z_width_cur = 0;
    int64_t prev_e = 0;
    bool ab_ok = true;
    bool spacing_ok = true;
    bool width_ok = true;

    auto step = [&](double theta, bool is_fwd) {
        const int16_t rs = static_cast<int16_t>(std::lround(4096.0 * std::sin(theta)));
        const int16_t rc = static_cast<int16_t>(std::lround(4096.0 * std::cos(theta)));
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod);
        for (int t = 0; t < 4; ++t) {
            bool a = false, b = false, z = false;
            eng.onTim7TickIsr(a, b, z);
            const int64_t cur_e = eng.synthesizer().emittedEdge64();
            if (z && !prev_z) {
                z_pulses++;
                if (is_fwd) {
                    if (!(a && b)) { ab_ok = false; }
                    if (have_last && (std::llabs(cur_e - last_z_rise_e) != 4000LL)) {
                        spacing_ok = false;
                    }
                    last_z_rise_e = cur_e;
                    have_last = true;
                }
                z_width_cur = 1;
            } else if (z && prev_z) {
                if (cur_e != prev_e) { z_width_cur++; }
            } else if (!z && prev_z) {
                if (z_width_cur != 2) { width_ok = false; }
            }
            prev_z = z;
            prev_e = cur_e;
        }
    };

    /* Forward 3 full cycles = 12,000 edges */
    step(0.0, true);
    for (int i = 1; i <= 12000; ++i) {
        step((static_cast<double>(i) / 4000.0) * (2.0 * kPi), true);
    }
    const int fwd_pulses = z_pulses;

    /* Reverse 2 full cycles = -8,000 edges */
    for (int i = 1; i <= 8000; ++i) {
        step((static_cast<double>(12000 - i) / 4000.0) * (2.0 * kPi), false);
    }
    std::printf("  fwd_z=%d total_z=%d ab_11=%d spacing_4000=%d width_2=%d\n",
                fwd_pulses, z_pulses, ab_ok ? 1 : 0, spacing_ok ? 1 : 0, width_ok ? 1 : 0);
    assertTrue(fwd_pulses == 3, "expected exactly 3 Z pulses in 3 forward cycles");
    assertTrue(z_pulses == 5, "expected 5 total Z pulses after 3 fwd + 2 rev cycles");
    assertTrue(ab_ok, "per-cycle Z rising edge must align to A=1, B=1");
    assertTrue(spacing_ok, "per-cycle Z spacing must be 4000 edges");
    assertTrue(width_ok, "per-cycle Z width must be 2 edges");
}

void testDirectionReversalQuality() {
    std::printf("[9/10] Testing rapid direction-reversal dwell & pulse widths...\n");
    InterpEngine eng;
    eng.setCalMode(CalMode::Bypass);
    eng.setLpfShift(0U);
    eng.setStillBandEdges(0U);

    QuadDecoder dec;
    bool prev_a = false, prev_b = false, init = false;
    int a_run = 0, b_run = 0;
    int min_a_ticks = 999999, min_b_ticks = 999999;
    int a_pulses = 0, b_pulses = 0;

    auto tick = [&](double theta, int n_ticks) {
        const int16_t rs = static_cast<int16_t>(std::lround(4096.0 * std::sin(theta)));
        const int16_t rc = static_cast<int16_t>(std::lround(4096.0 * std::cos(theta)));
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod);
        for (int t = 0; t < n_ticks; ++t) {
            bool a = false, b = false, z = false;
            eng.onTim7TickIsr(a, b, z);
            eng.observeOutputAbIsr(a, b);
            dec.feed(a, b);
            if (!init) {
                init = true;
                prev_a = a; prev_b = b;
                a_run = 1; b_run = 1;
                continue;
            }
            if (a != prev_a) {
                if (a_pulses > 0 && a_run < min_a_ticks) { min_a_ticks = a_run; }
                a_pulses++;
                a_run = 1;
                prev_a = a;
            } else {
                a_run++;
            }
            if (b != prev_b) {
                if (b_pulses > 0 && b_run < min_b_ticks) { min_b_ticks = b_run; }
                b_pulses++;
                b_run = 1;
                prev_b = b;
            } else {
                b_run++;
            }
        }
    };

    /* Test reversals around 0 deg, +180/-180 deg wrap, and +90 deg with +/-1, +/-2, +/-15 edge swings */
    const double centers[] = { 0.0, kPi, 0.5 * kPi };
    const int amps[] = { 1, 2, 15 };
    for (double base : centers) {
        tick(base, 4);
        for (int amp : amps) {
            for (int rep = 0; rep < 100; ++rep) {
                const double fwd = base + (static_cast<double>(amp) / 4000.0) * (2.0 * kPi);
                const double rev = base - (static_cast<double>(amp) / 4000.0) * (2.0 * kPi);
                tick(fwd, 1);
                tick(rev, 1);
            }
        }
        tick(base, 64);
    }

    const InterpTelemetry tel = eng.telemetry();
    std::printf("  illegal_jumps=%d min_a_ticks=%d min_b_ticks=%d decoded=%lld emitted=%lld lag=%d\n",
                dec.illegal_jumps, min_a_ticks, min_b_ticks,
                static_cast<long long>(dec.count),
                static_cast<long long>(tel.emitted_edge_64),
                tel.backlog);
    assertTrue(dec.illegal_jumps == 0, "illegal Gray-code jump during rapid reversals");
    assertTrue(min_a_ticks >= 2, "A channel produced runt pulse < 2*TMIN on reversal");
    assertTrue(min_b_ticks >= 2, "B channel produced runt pulse < 2*TMIN on reversal");
    assertTrue(tel.backlog == 0, "synthesizer failed to settle after reversals");
    assertTrue(dec.count == tel.emitted_edge_64, "decoder count mismatch after rapid reversals");
    assertTrue(tel.illegal_jumps == 0U, "self-decoder illegal jumps during reversals");
    assertTrue(tel.decoded_edge_64 == tel.emitted_edge_64, "self-decoder mismatch after reversals");
}

void testHighSpeedCalibrationStability() {
    std::printf("[10/10] Testing high-speed (3 kHz) 1.000 Vpp calibration stability with LPF=4...\n");
    constexpr double kOffS   = 180.0;
    constexpr double kOffC   = -140.0;
    constexpr double kAmpS   = 4300.0;
    constexpr double kAmpC   = 3700.0;
    constexpr double kDeltaR = 8.0 * kPi / 180.0;

    InterpEngine eng;
    eng.setCalMode(CalMode::AutoOnline);
    eng.setLpfShift(4U);
    eng.setStillBandEdges(0U);

    /* Phase 1: Slow sweep (2 cycles over 4000 samples) to lock clean 1.000 Vpp calibration */
    for (int i = 0; i < 4000; ++i) {
        const double th = (static_cast<double>(i) / 2000.0) * (2.0 * kPi);
        const int16_t rs = static_cast<int16_t>(std::lround(kOffS + kAmpS * std::sin(th)));
        const int16_t rc = static_cast<int16_t>(std::lround(kOffC + kAmpC * std::cos(th + kDeltaR)));
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod);
        (void)eng.serviceMainLoop(static_cast<uint32_t>(i / 100));
    }
    assertTrue(eng.calibrator().params().valid, "initial calibration did not lock");

    /* Phase 2: Fast 3 kHz sweep (10 cycles @ 33.3 samples/cycle = ~10.8 deg/sample) + glitch spikes */
    uint16_t min_cal_r = 65535U;
    uint16_t max_cal_r = 0U;
    for (int i = 0; i < 333; ++i) {
        const double th = (static_cast<double>(i) / 33.3333) * (2.0 * kPi);
        int16_t rs = static_cast<int16_t>(std::lround(kOffS + kAmpS * std::sin(th)));
        int16_t rc = static_cast<int16_t>(std::lround(kOffC + kAmpC * std::cos(th + kDeltaR)));
        const bool is_glitch = (i == 100) || (i == 200);
        if (is_glitch) {
            rs = 1200;
            rc = 800;
        }
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod);
        (void)eng.serviceMainLoop(40U + static_cast<uint32_t>(i));
        if (!is_glitch) {
            const uint16_t cr = eng.telemetry().cal_radius;
            if (cr < min_cal_r) { min_cal_r = cr; }
            if (cr > max_cal_r) { max_cal_r = cr; }
        }
    }

    const HeydemannParams p = eng.calibrator().params();
    std::printf("  3kHz cal_R=[%u..%u] (target=%d) rms=%.3f%% fits=%u\n",
                min_cal_r, max_cal_r, kTargetRadius, p.fit_rms_pct, p.fit_count);
    assertTrue(min_cal_r >= (kTargetRadius - 50) && max_cal_r <= (kTargetRadius + 50),
               "cal_radius jumped > +/-1% from standard 1.000 Vpp (4914) during 3 kHz sweep");
    assertTrue(p.fit_rms_pct < 1.0f, "fit RMS degraded during high-speed sweep + glitches");
}

void testZeroLagSteadyMotion() {
    std::printf("[11/11] Testing zero-lag steady motion tracking (0.5 mm/s @ 200 kHz)...\n");
    for (uint8_t lpf : { uint8_t{1U}, uint8_t{4U} }) {
        InterpEngine eng;
        eng.setCalMode(CalMode::Bypass);
        eng.setLpfShift(lpf);
        eng.setStillBandEdges(0U);
        eng.setHystQ8(64U);

        /* Prime at theta = 0 */
        eng.onAdcSampleIsr(0, 4914, &swPhaseMod);

        /* Steady 0.5 mm/s = 100 kEdges/s = 0.5 edge/sample @ 200 kHz fs */
        int64_t lag_at_10 = 0;
        int64_t final_lag = 0;
        for (int i = 1; i <= 200; ++i) {
            const double ideal_edge = 0.5 * static_cast<double>(i);
            const double theta = (ideal_edge / 4000.0) * (2.0 * kPi);
            const int16_t rs = static_cast<int16_t>(std::lround(4914.0 * std::sin(theta)));
            const int16_t rc = static_cast<int16_t>(std::lround(4914.0 * std::cos(theta)));
            eng.onAdcSampleIsr(rs, rc, &swPhaseMod);
            const int64_t cur_lag = std::llabs(std::llround(ideal_edge) - eng.interpolator().logicalTargetEdge64());
            if (i == 10) { lag_at_10 = cur_lag; }
            if (i == 200) { final_lag = cur_lag; }
        }
        std::printf("  lpf=%u: lag@10_samples(50us)=%lld edges, lag@200_samples(1ms)=%lld edges\n",
                    lpf, static_cast<long long>(lag_at_10), static_cast<long long>(final_lag));
        if (lpf == 1U) {
            assertTrue(lag_at_10 <= 1LL, "lpf=1 dynamic lag after 10 samples (50 us) exceeded 1 edge (5 nm)");
        }
        assertTrue(final_lag <= 1LL, "steady-state dynamic lag exceeded 1 edge (5 nm)");
    }
}

void testDmaBurstHighSpeedAndZeroTail() {
    std::printf("[12/12] Testing zero-CPU DMA burst (100kSPS, 3kHz sine, 12 MEdges/s, zero tail)...\n");
    constexpr uint32_t kPinA = (1U << 4);
    constexpr uint32_t kPinB = (1U << 5);
    constexpr uint32_t kPinZ = (1U << 3);

    InterpEngine eng;
    eng.setCalMode(CalMode::Bypass);
    eng.setLpfShift(1U);
    eng.setStillBandEdges(0U);
    eng.setHystQ8(64U);
    eng.setZMode(ZMode::PerCycle);
    eng.setZWidthEdges(2U);
    eng.setMinEdgeNs(80U);  /* HW floor: 14 ticks @ 170 MHz = 82.35 ns = 12.14 MEdges/s */

    uint32_t bsrr_buf[QuadratureSynthesizer::kMaxBurstWords]{};
    QuadratureSynthesizer::BurstPlan plan{};
    QuadDecoder dec;
    bool cur_a = false, cur_b = false, cur_z = false, prev_z = false;
    int z_pulses = 0;
    bool z_ab_ok = true;

    auto applyBsrr = [&](uint32_t w) {
        if (w & kPinA)         { cur_a = true; }
        if (w & (kPinA << 16)) { cur_a = false; }
        if (w & kPinB)         { cur_b = true; }
        if (w & (kPinB << 16)) { cur_b = false; }
        if (w & kPinZ)         { cur_z = true; }
        if (w & (kPinZ << 16)) { cur_z = false; }
        dec.feed(cur_a, cur_b);
        if (cur_z && !prev_z) {
            z_pulses++;
            if (!(cur_a && cur_b)) { z_ab_ok = false; }
        }
        prev_z = cur_z;
    };

    /* Prime at theta = 0 */
    eng.onAdcSampleIsr(0, 4914, &swPhaseMod);
    const uint32_t init_bsrr = eng.synthesizer().currentAbzBsrr(kPinA, kPinB, kPinZ);
    applyBsrr(init_bsrr);

    /* 100 kSPS = 4 samples per 40.0 us frame.
     * 3.03 kHz sine = 12.12 MEdges/s = 485 edges per 40.0 us frame (< 512 burst max, <= 485 HW max).
     * Stop just before 4th wrap so a brick-wall 60 mm/s -> 0 stop tests exact zero-tail recovery
     * without crossing the 5th Z mark at edge 16002. */
    constexpr int kTotalCycles = 4;
    constexpr int kSamplesPerCycle = 33;  /* 100 kHz / 3.03 kHz */
    constexpr int kRunSamples = kTotalCycles * kSamplesPerCycle - 2;
    int max_frame_lag = 0;
    int64_t max_emitted = 0;

    for (int s = 1; s <= kRunSamples; ++s) {
        const double theta = (static_cast<double>(s) / static_cast<double>(kSamplesPerCycle)) * (2.0 * kPi);
        const int16_t rs = static_cast<int16_t>(std::lround(4914.0 * std::sin(theta)));
        const int16_t rc = static_cast<int16_t>(std::lround(4914.0 * std::cos(theta)));
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod, (s % 4) == 0);

        if ((s % 4) == 0) {
            if (eng.synthesizerMut().buildDmaBurst(
                    eng.interpolator().targetEdge32(), 485U, 0U,
                    eng.config().z_width_edges, eng.config().z_mode,
                    kPinA, kPinB, kPinZ, bsrr_buf, plan)) {
                for (uint16_t i = 0U; i < plan.total_words; ++i) {
                    applyBsrr(bsrr_buf[i]);
                }
                eng.synthesizerMut().commitDmaBurst(
                    plan, plan.real_edges, eng.config().z_mode, eng.config().z_width_edges,
                    true, cur_a, cur_b);
            }
            const int32_t lag = eng.interpolator().targetEdge32() - eng.synthesizer().emittedEdge32();
            if (std::abs(lag) > max_frame_lag) { max_frame_lag = std::abs(lag); }
            if (eng.synthesizer().emittedEdge64() > max_emitted) { max_emitted = eng.synthesizer().emittedEdge64(); }
        }
    }

    /* Sudden hard stop at exact end of kRunSamples: must settle with 0 backlog in 1 frame (40 us)! */
    const double final_theta = (static_cast<double>(kRunSamples) / static_cast<double>(kSamplesPerCycle)) * (2.0 * kPi);
    const int16_t fs = static_cast<int16_t>(std::lround(4914.0 * std::sin(final_theta)));
    const int16_t fc = static_cast<int16_t>(std::lround(4914.0 * std::cos(final_theta)));
    for (int f = 0; f < 4; ++f) {
        for (int i = 0; i < 4; ++i) {
            eng.onAdcSampleIsr(fs, fc, &swPhaseMod, (i == 3));
        }
        if (eng.synthesizerMut().buildDmaBurst(
                eng.interpolator().targetEdge32(), 485U, 0U,
                eng.config().z_width_edges, eng.config().z_mode,
                kPinA, kPinB, kPinZ, bsrr_buf, plan)) {
            for (uint16_t i = 0U; i < plan.total_words; ++i) {
                applyBsrr(bsrr_buf[i]);
            }
            eng.synthesizerMut().commitDmaBurst(
                plan, plan.real_edges, eng.config().z_mode, eng.config().z_width_edges,
                true, cur_a, cur_b);
        }
        if (eng.synthesizer().emittedEdge64() > max_emitted) { max_emitted = eng.synthesizer().emittedEdge64(); }
    }

    const int32_t post_stop_lag = eng.interpolator().targetEdge32() - eng.synthesizer().emittedEdge32();
    const InterpTelemetry tel = eng.telemetry();
    std::printf("  3kHz run: emitted=%lld dec=%lld tgt=%lld max_e=%lld max_frame_lag=%d post_stop_lag=%d ill=%d z=%d synth_z=%u\n",
                static_cast<long long>(tel.emitted_edge_64),
                static_cast<long long>(dec.count),
                static_cast<long long>(tel.target_edge_64),
                static_cast<long long>(max_emitted),
                max_frame_lag, post_stop_lag, dec.illegal_jumps, z_pulses,
                tel.z_out_count);

    assertTrue(dec.illegal_jumps == 0, "DMA burst caused illegal Gray-code jump");
    assertTrue(tel.illegal_jumps == 0U, "DMA commit pin check reported mismatch");
    assertTrue(dec.count == tel.emitted_edge_64, "DMA decoder count != emitted");
    assertTrue(std::llabs(tel.emitted_edge_64 - tel.target_edge_64) <= 1LL, "DMA emitted != target");
    assertTrue(post_stop_lag == 0, "DMA output had catch-up tail after hard stop");
    assertTrue(z_pulses == kTotalCycles, "DMA PerCycle Z pulse count != 4");
    assertTrue(tel.z_out_count == static_cast<uint32_t>(kTotalCycles), "DMA synth Z count != 4");
    assertTrue(z_ab_ok, "DMA PerCycle Z pulse not aligned to A=1, B=1");

    /* Also verify partial-burst preemption + direction reversal lead_nops dwell */
    const int32_t pre_e = eng.synthesizer().emittedEdge32();
    const int32_t tgt_fwd = pre_e + 40;
    assertTrue(eng.synthesizerMut().buildDmaBurst(
                   tgt_fwd, 40U, 0U, eng.config().z_width_edges, eng.config().z_mode,
                   kPinA, kPinB, kPinZ, bsrr_buf, plan), "build fwd burst failed");
    /* Simulate DMA stopped after only 17 of 40 real edges */
    for (uint16_t i = 0U; i < 17U; ++i) {
        applyBsrr(bsrr_buf[plan.lead_nops + i]);
    }
    eng.synthesizerMut().commitDmaBurst(plan, 17U, eng.config().z_mode, eng.config().z_width_edges,
                                        true, cur_a, cur_b);
    assertTrue(eng.synthesizer().emittedEdge32() == (pre_e + 17), "partial preemption emitted mismatch");

    /* Immediately reverse with 1 lead NOP dwell word */
    const int32_t tgt_rev = pre_e - 10;
    assertTrue(eng.synthesizerMut().buildDmaBurst(
                   tgt_rev, 40U, 1U, eng.config().z_width_edges, eng.config().z_mode,
                   kPinA, kPinB, kPinZ, bsrr_buf, plan), "build rev burst failed");
    assertTrue(bsrr_buf[0] == 0U && plan.lead_nops == 1U, "lead NOP guard missing on reversal");
    for (uint16_t i = 0U; i < plan.total_words; ++i) {
        applyBsrr(bsrr_buf[i]);
    }
    eng.synthesizerMut().commitDmaBurst(plan, plan.real_edges, eng.config().z_mode, eng.config().z_width_edges,
                                        true, cur_a, cur_b);
    assertTrue(eng.synthesizer().emittedEdge32() == tgt_rev, "reversal emitted mismatch");
    assertTrue(dec.illegal_jumps == 0, "preemption/reversal caused illegal Gray-code jump");
    assertTrue(eng.synthesizer().illegalJumps() == 0U, "self-check mismatch on preemption/reversal");
    assertTrue(dec.count == eng.synthesizer().emittedEdge64(), "decoder mismatch after preemption/reversal");
}

void testAmplitudeShiftNoDeadlockAndAgc() {
    std::printf("[13/13] Testing radius-gate deadlock recovery & zero-phase common-mode AGC...\n");
    constexpr double kOffS   = 60.0;
    constexpr double kOffC   = -80.0;
    constexpr double kDeltaR = 6.0 * kPi / 180.0;

    InterpEngine eng;
    eng.setCalMode(CalMode::AutoOnline);
    eng.setLpfShift(1U);
    eng.setStillBandEdges(0U);

    /* Phase 1: Lock on small circle (amp_s=2000, amp_c=1850; 7.2 deg/cal-sample < 11.25 deg sector) */
    for (int i = 0; i < 600; ++i) {
        const double th = (static_cast<double>(i) / 200.0) * (2.0 * kPi);
        const int16_t rs = static_cast<int16_t>(std::lround(kOffS + 2000.0 * std::sin(th)));
        const int16_t rc = static_cast<int16_t>(std::lround(kOffC + 1850.0 * std::cos(th + kDeltaR)));
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod, (i % 4) == 0);
        (void)eng.serviceMainLoop(static_cast<uint32_t>(i));
    }
    assertTrue(eng.calibrator().params().valid, "Phase 1 small-circle cal did not lock");
    const uint32_t fits_p1 = eng.calibrator().params().fit_count;

    /* Phase 2: Step amplitude UP 2.25x (amp_s=4500, amp_c=4160; 4500 > 2000 * 1.375) */
    uint16_t p2_min_r = 65535U, p2_max_r = 0U;
    double max_ang_err_deg = 0.0;
    for (int i = 0; i < 1200; ++i) {
        const double th = (static_cast<double>(i) / 200.0) * (2.0 * kPi);
        const int16_t rs = static_cast<int16_t>(std::lround(kOffS + 4500.0 * std::sin(th)));
        const int16_t rc = static_cast<int16_t>(std::lround(kOffC + 4160.0 * std::cos(th + kDeltaR)));
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod, (i % 4) == 0);
        (void)eng.serviceMainLoop(600U + static_cast<uint32_t>(i));
        if (i >= 1100 && (i % 4) == 0) {
            const InterpTelemetry t = eng.telemetry();
            if (t.cal_radius < p2_min_r) { p2_min_r = t.cal_radius; }
            if (t.cal_radius > p2_max_r) { p2_max_r = t.cal_radius; }
            double a_err = std::atan2(static_cast<double>(t.cal_sin), static_cast<double>(t.cal_cos)) -
                           std::atan2(std::sin(th), std::cos(th));
            while (a_err > kPi)  { a_err -= 2.0 * kPi; }
            while (a_err < -kPi) { a_err += 2.0 * kPi; }
            const double deg = std::fabs(a_err) * (180.0 / kPi);
            if (deg > max_ang_err_deg) { max_ang_err_deg = deg; }
        }
    }
    const uint32_t fits_p2 = eng.calibrator().params().fit_count;

    /* Phase 3: Step amplitude DOWN to 2400 / 2220 */
    uint16_t p3_min_r = 65535U, p3_max_r = 0U;
    for (int i = 0; i < 800; ++i) {
        const double th = (static_cast<double>(i) / 200.0) * (2.0 * kPi);
        const int16_t rs = static_cast<int16_t>(std::lround(kOffS + 2400.0 * std::sin(th)));
        const int16_t rc = static_cast<int16_t>(std::lround(kOffC + 2220.0 * std::cos(th + kDeltaR)));
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod, (i % 4) == 0);
        (void)eng.serviceMainLoop(1900U + static_cast<uint32_t>(i));
        if (i >= 700 && (i % 4) == 0) {
            const uint16_t cr = eng.telemetry().cal_radius;
            if (cr < p3_min_r) { p3_min_r = cr; }
            if (cr > p3_max_r) { p3_max_r = cr; }
        }
    }

    std::printf("  fits: %u -> %u | up 2.25x R=[%u..%u] ang_err=%.3f deg | down R=[%u..%u]\n",
                fits_p1, fits_p2, p2_min_r, p2_max_r, max_ang_err_deg, p3_min_r, p3_max_r);
    assertTrue(fits_p2 > fits_p1, "calibrator deadlocked on small circle instead of re-fitting");
    assertTrue(p2_min_r >= (kTargetRadius - 150) && p2_max_r <= (kTargetRadius + 150),
               "AGC failed to stabilize 2.25x up-step near 4914 +/- 150");
    assertTrue(p3_min_r >= (kTargetRadius - 150) && p3_max_r <= (kTargetRadius + 150),
               "AGC failed to stabilize down-step near 4914 +/- 150");
    assertTrue(max_ang_err_deg < 0.25, "phase error exceeded 0.25 deg after amplitude shift + AGC");
}

void testCalibrated1VppDacOutput() {
    std::printf("[14/14] Testing calibrated 1.000 Vpp DAC1->DHR12RD output & 1VPP<->TTL switch...\n");
    InterpEngine eng;
    assertTrue(eng.config().out_mode == OutputMode::Analog1Vpp, "default out_mode must be Analog1Vpp");
    assertTrue(eng.config().dac_amp_counts == 1067U, "default dac_amp_counts must be 1067");
    assertTrue(eng.config().dac_zero_trim == -57, "default dac_zero_trim must be -57");

    /* Verify exact packing at 0/90/180/270 deg around center 2048 - 57 = 1991 */
    const uint32_t w0 = eng.packCalibratedDacWord(0, 4914, false);
    assertTrue((w0 & 0xFFFFU) == 1991U && (w0 >> 16U) == 3058U, "DAC 0 deg pack mismatch");
    const uint32_t w90 = eng.packCalibratedDacWord(4914, 0, false);
    assertTrue((w90 & 0xFFFFU) == 3058U && (w90 >> 16U) == 1991U, "DAC 90 deg pack mismatch");
    const uint32_t w180 = eng.packCalibratedDacWord(0, -4914, false);
    assertTrue((w180 & 0xFFFFU) == 1991U && (w180 >> 16U) == 924U, "DAC 180 deg pack mismatch");
    const uint32_t w270 = eng.packCalibratedDacWord(-4914, 0, false);
    assertTrue((w270 & 0xFFFFU) == 924U && (w270 >> 16U) == 1991U, "DAC 270 deg pack mismatch");

    /* LOS must safely park both channels at 0.000 V diff center (1991, 1991) */
    const uint32_t w_los = eng.packCalibratedDacWord(4914, -4914, true);
    assertTrue((w_los & 0xFFFFU) == 1991U && (w_los >> 16U) == 1991U, "DAC LOS park mismatch");

    /* Live closed-loop calibration + AGC must produce 1991 +/- 1067 sinusoids even on 0.6 Vpp input */
    eng.setCalMode(CalMode::AutoOnline);
    for (int i = 0; i < 600; ++i) {
        const double th = (static_cast<double>(i) / 200.0) * (2.0 * kPi);
        const int16_t rs = static_cast<int16_t>(std::lround(120.0 + 2800.0 * std::sin(th)));
        const int16_t rc = static_cast<int16_t>(std::lround(-90.0 + 2500.0 * std::cos(th + 0.12)));
        uint32_t dw = 0U;
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod, (i % 4) == 0, &dw);
        (void)eng.serviceMainLoop(static_cast<uint32_t>(i));
    }
    int min_s = 4096, max_s = 0, min_c = 4096, max_c = 0;
    int z_hi_cnt = 0;
    for (int i = 0; i < 200; ++i) {
        const double th = (static_cast<double>(i) / 200.0) * (2.0 * kPi);
        const int16_t rs = static_cast<int16_t>(std::lround(120.0 + 2800.0 * std::sin(th)));
        const int16_t rc = static_cast<int16_t>(std::lround(-90.0 + 2500.0 * std::cos(th + 0.12)));
        uint32_t dw = 0U;
        eng.onAdcSampleIsr(rs, rc, &swPhaseMod, (i % 4) == 0, &dw);
        const int ds = static_cast<int>(dw & 0xFFFFU);
        const int dc = static_cast<int>(dw >> 16U);
        if (ds < min_s) { min_s = ds; }
        if (ds > max_s) { max_s = ds; }
        if (dc < min_c) { min_c = dc; }
        if (dc > max_c) { max_c = dc; }
        if (eng.analogCycleZHigh()) { z_hi_cnt++; }
    }
    const int pp_s = max_s - min_s;
    const int pp_c = max_c - min_c;
    std::printf("  1Vpp DAC pp: sin=%d cos=%d (target=%d) z_hi=%d/200\n",
                pp_s, pp_c, 2 * 1067, z_hi_cnt);
    assertTrue(std::abs(pp_s - 2134) <= 60, "DAC SIN peak-to-peak out of +/-3% tolerance");
    assertTrue(std::abs(pp_c - 2134) <= 60, "DAC COS peak-to-peak out of +/-3% tolerance");
    assertTrue(z_hi_cnt >= 6 && z_hi_cnt <= 16, "analogCycleZHigh duty out of expected ~5% band");

    /* Switch to TTL mode and confirm zero-error toggle */
    eng.setOutputMode(OutputMode::Ttl1000x);
    assertTrue(eng.config().out_mode == OutputMode::Ttl1000x, "switch to TTL failed");
    eng.setOutputMode(OutputMode::Analog1Vpp);
    assertTrue(eng.config().out_mode == OutputMode::Analog1Vpp, "switch back to 1VPP failed");
}

}  // namespace

int main() {
    testHeydemannCalibration();
    testInterpolationAndReversal();
    testStandstillHysteresis();
    testIndexZAlignmentAndWidth();
    testLosAndOverspeed();
    testNvRecordCrc();
    testStandstillVibrationLock();
    testPerCycleZOutput();
    testDirectionReversalQuality();
    testHighSpeedCalibrationStability();
    testZeroLagSteadyMotion();
    testDmaBurstHighSpeedAndZeroTail();
    testAmplitudeShiftNoDeadlockAndAgc();
    testCalibrated1VppDacOutput();
    std::printf("\nALL 14 TEST SUITES PASSED.\n");
    return 0;
}
