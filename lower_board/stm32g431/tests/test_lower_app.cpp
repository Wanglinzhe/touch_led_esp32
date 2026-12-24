/*
 * PC unit tests for the C++17 object-oriented STM32G431 lower-board firmware.
 * Built with: -std=c++17 -fno-exceptions -fno-rtti -Wall -Wextra -Werror
 */
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "lower_board_app.hpp"

using grating::lower::CordicDecoder;
using grating::lower::HeydemannCalibrator;
using grating::lower::IBoardHal;
using grating::lower::LowerBoardApp;
using grating::lower::PowerMonitor;
using grating::lower::SampleFifo;
using grating::lower::StcSerialHost;

namespace {

class MockBoardHal final : public IBoardHal {
public:
    void setAcquisition(bool run, uint16_t rate_div) override {
        acq_run = run;
        acq_rate_div = rate_div;
    }
    void setDrdy(bool asserted) override { drdy = asserted; }
    void writeDac(uint16_t ds, uint16_t dc) override {
        dac_sin = ds;
        dac_cos = dc;
        dac_writes++;
    }
    void setHeadPower(uint8_t mask) override { head_pwr = mask; }
    void setJ3Limits(bool p, bool q) override {
        j3_p = p;
        j3_q = q;
    }
    void setJ3Zero(bool asserted) override { j3_z = asserted; }
    void applyEncoderCtrl(uint8_t ctrl, bool clr) override {
        enc_ctrl = ctrl;
        enc_cleared = clr;
    }
    void applySerialConfig(uint32_t baud, bool swap) override {
        ser_baud = baud;
        ser_swap = swap;
        ser_cfg_calls++;
    }
    void uartSend(bool port_j1, const uint8_t *data, size_t len) override {
        uart_port_j1 = port_j1;
        uart_tx_len = (len < sizeof(uart_tx)) ? len : sizeof(uart_tx);
        std::memcpy(uart_tx, data, uart_tx_len);
        uart_tx_calls++;
    }
    void cordicPhaseModulus(int16_t cos_val, int16_t sin_val,
                            int32_t &phase_q31, uint16_t &radius_counts) override {
        if ((cos_val == 0) && (sin_val == 0)) {
            phase_q31 = 0;
            radius_counts = 0U;
            return;
        }
        constexpr double kPi = 3.14159265358979323846;
        const double ang = std::atan2(static_cast<double>(sin_val), static_cast<double>(cos_val));
        double norm = ang / kPi; /* [-1.0, +1.0] */
        if (norm >= 1.0) { norm = -1.0; }
        const double scaled = norm * 2147483648.0;
        if (scaled >= 2147483647.0) {
            phase_q31 = INT32_MAX;
        } else if (scaled <= -2147483648.0) {
            phase_q31 = INT32_MIN;
        } else {
            phase_q31 = static_cast<int32_t>(std::llround(scaled));
        }
        const double r = std::hypot(static_cast<double>(cos_val), static_cast<double>(sin_val));
        radius_counts = (r >= 65535.0) ? 65535U : static_cast<uint16_t>(std::llround(r));
    }
    uint32_t nextSessionSalt() override {
        return 0x5A170000U | (++salt_counter_);
    }

    uint32_t salt_counter_ = 0U;

    bool acq_run = false;
    uint16_t acq_rate_div = 0U;
    bool drdy = false;
    uint16_t dac_sin = 0U;
    uint16_t dac_cos = 0U;
    int dac_writes = 0;
    uint8_t head_pwr = 0U;
    bool j3_p = false;
    bool j3_q = false;
    bool j3_z = false;
    uint8_t enc_ctrl = 0U;
    bool enc_cleared = false;
    uint32_t ser_baud = 0U;
    bool ser_swap = false;
    int ser_cfg_calls = 0;
    bool uart_port_j1 = false;
    uint8_t uart_tx[64]{};
    size_t uart_tx_len = 0U;
    int uart_tx_calls = 0;
};

struct SecHostClient {
    uint8_t master_key[LOWER_SEC_KEY_LEN]{};
    lower_sec_session_t session{};
    uint8_t plain_buf[LOWER_FIFO_BURST_LEN(LOWER_FIFO_MAX_BURST)]{};

    void handshake(LowerBoardApp &app) {
        lower_sec_get_master_key(master_key);
        const uint8_t *raw = nullptr;
        app.onI2cRxByte(0U, LOWER_REG_SEC_HELLO);
        const size_t n = app.prepareI2cRead(raw);
        assert(n >= LOWER_SEC_HELLO_LEN);
        uint8_t fw = 0U;
        uint32_t salt = 0U;
        assert(lower_sec_verify_hello(master_key, raw, &fw, &salt));
        assert(fw == LowerBoardApp::kFwVersion);
        lower_sec_derive_session(&session, master_key, salt);
    }

    void write(LowerBoardApp &app, const uint8_t *bytes, unsigned n) {
        uint8_t frame[LOWER_SEC_OVERHEAD + 64U]{};
        const uint32_t seq = ++session.seq;
        const size_t flen = lower_sec_seal_frame(&session, LOWER_SEC_FLAG_WRITE,
                                                 LOWER_SEC_DIR_HOST_TO_LOWER, seq,
                                                 bytes, n, frame, sizeof(frame));
        assert(flen > 0U);
        for (unsigned i = 0U; i < flen; ++i) {
            app.onI2cRxByte(i, frame[i]);
        }
        app.onI2cCommit();
    }

    size_t read(LowerBoardApp &app, uint8_t reg, size_t want_len, const uint8_t *&data) {
        const uint8_t req_plain[3] = {
            reg,
            static_cast<uint8_t>(want_len & 0xFFU),
            static_cast<uint8_t>(want_len >> 8U),
        };
        uint8_t req_frame[LOWER_SEC_OVERHEAD + sizeof(req_plain)]{};
        const uint32_t seq = ++session.seq;
        const size_t rlen = lower_sec_seal_frame(&session, LOWER_SEC_FLAG_READ_REQ,
                                                 LOWER_SEC_DIR_HOST_TO_LOWER, seq,
                                                 req_plain, sizeof(req_plain),
                                                 req_frame, sizeof(req_frame));
        assert(rlen > 0U);
        for (unsigned i = 0U; i < rlen; ++i) {
            app.onI2cRxByte(i, req_frame[i]);
        }
        const uint8_t *resp_raw = nullptr;
        const size_t resp_cap = app.prepareI2cRead(resp_raw);
        assert(resp_cap >= LOWER_SEC_OVERHEAD + want_len);
        uint8_t flags = 0U;
        uint32_t resp_seq = 0U;
        size_t out_len = 0U;
        assert(lower_sec_open_frame(&session, LOWER_SEC_FLAG_READ_RESP,
                                    LOWER_SEC_DIR_LOWER_TO_HOST,
                                    resp_raw, LOWER_SEC_OVERHEAD + want_len,
                                    &flags, &resp_seq,
                                    plain_buf, sizeof(plain_buf), &out_len));
        assert(resp_seq == seq && out_len == want_len);
        data = plain_buf;
        return out_len;
    }

    size_t readFifo(LowerBoardApp &app, uint8_t requested, const uint8_t *&data) {
        const size_t want_len = LOWER_FIFO_BURST_LEN(requested);
        const uint8_t req_plain[4] = {
            LOWER_REG_FIFO_DATA,
            static_cast<uint8_t>(want_len & 0xFFU),
            static_cast<uint8_t>(want_len >> 8U),
            requested,
        };
        uint8_t req_frame[LOWER_SEC_OVERHEAD + sizeof(req_plain)]{};
        const uint32_t seq = ++session.seq;
        const size_t rlen = lower_sec_seal_frame(&session, LOWER_SEC_FLAG_READ_REQ,
                                                 LOWER_SEC_DIR_HOST_TO_LOWER, seq,
                                                 req_plain, sizeof(req_plain),
                                                 req_frame, sizeof(req_frame));
        assert(rlen > 0U);
        for (unsigned i = 0U; i < rlen; ++i) {
            app.onI2cRxByte(i, req_frame[i]);
        }
        const uint8_t *resp_raw = nullptr;
        const size_t resp_cap = app.prepareI2cRead(resp_raw);
        assert(resp_cap >= LOWER_SEC_OVERHEAD + want_len);
        uint8_t flags = 0U;
        uint32_t resp_seq = 0U;
        size_t out_len = 0U;
        assert(lower_sec_open_frame(&session, LOWER_SEC_FLAG_READ_RESP,
                                    LOWER_SEC_DIR_LOWER_TO_HOST,
                                    resp_raw, LOWER_SEC_OVERHEAD + want_len,
                                    &flags, &resp_seq,
                                    plain_buf, sizeof(plain_buf), &out_len));
        assert(resp_seq == seq && out_len == want_len);
        data = plain_buf;
        return out_len;
    }
};

SecHostClient g_sec;

void i2cWrite(LowerBoardApp &app, const uint8_t *bytes, unsigned n) {
    g_sec.write(app, bytes, n);
}

size_t i2cRead(LowerBoardApp &app, uint8_t reg, const uint8_t *&data) {
    size_t len = 16U;
    switch (reg) {
    case LOWER_REG_LATEST:       len = LOWER_LATEST_LEN; break;
    case LOWER_REG_POWER:        len = LOWER_POWER_LEN; break;
    case LOWER_REG_ENCODER:      len = LOWER_ENCODER_LEN; break;
    case LOWER_REG_SER_STATS:    len = LOWER_SER_STATS_LEN; break;
    case LOWER_REG_SER_CFG:      len = 1U; break;
    case LOWER_REG_WORK_MODE:    len = 7U; break;
    case LOWER_REG_CORDIC_TELEM: len = LOWER_CORDIC_TELEM_LEN; break;
    case LOWER_REG_CAL_PARAMS:   len = LOWER_CAL_PARAMS_LEN; break;
    case LOWER_REG_TUNNEL_RX:    len = LOWER_TUNNEL_RX_MAX_LEN; break;
    default:                     len = 16U; break;
    }
    return g_sec.read(app, reg, len, data);
}

void xteaEnc(uint32_t v[2]) {
    static const uint32_t kKey[4] = {0x13579BDFU, 0x2468ACE0U, 0x0F1E2D3CU, 0x4B5A6978U};
    uint32_t v0 = v[0], v1 = v[1], sum = 0U;
    for (unsigned i = 0; i < 32U; ++i) {
        v0 += (((v1 << 4) ^ (v1 >> 5)) + v1) ^ (sum + kKey[sum & 3U]);
        sum += 0x9E3779B9U;
        v1 += (((v0 << 4) ^ (v0 >> 5)) + v0) ^ (sum + kKey[(sum >> 11) & 3U]);
    }
    v[0] = v0;
    v[1] = v1;
}

size_t buildStcResponse(uint8_t seq, uint16_t sample_id,
                        uint16_t a11, uint16_t a10, uint16_t a9, uint16_t a8,
                        uint8_t out[24]) {
    const uint8_t plain[16] = {
        ADC_DEBUG_STATUS_OK, ADC_DEBUG_CMD_GET_ADC_ONCE,
        static_cast<uint8_t>(sample_id >> 8), static_cast<uint8_t>(sample_id),
        static_cast<uint8_t>(a11 >> 8), static_cast<uint8_t>(a11),
        static_cast<uint8_t>(a10 >> 8), static_cast<uint8_t>(a10),
        static_cast<uint8_t>(a9 >> 8),  static_cast<uint8_t>(a9),
        static_cast<uint8_t>(a8 >> 8),  static_cast<uint8_t>(a8),
        0U, 0U, 0U, 0U,
    };
    out[0] = ADC_DEBUG_SYNC0;
    out[1] = ADC_DEBUG_SYNC1;
    out[2] = ADC_DEBUG_VERSION;
    out[3] = ADC_DEBUG_TYPE_RESPONSE;
    out[4] = seq;
    out[5] = 16U;
    for (unsigned b = 0; b < 2U; ++b) {
        uint32_t w[2];
        std::memcpy(w, &plain[b * 8U], 8U);
        xteaEnc(w);
        std::memcpy(&out[6U + b * 8U], w, 8U);
    }
    const uint16_t crc = lower_crc16(&out[2], 20U);
    out[22] = static_cast<uint8_t>(crc >> 8);
    out[23] = static_cast<uint8_t>(crc);
    return 24U;
}

void testCalibrator() {
    HeydemannCalibrator cal;
    lower_cal_params_t p{};
    p.offset_sin = 100;
    p.offset_cos = -50;
    p.gain_sin_q14 = 16384;
    p.gain_cos_q14 = 32767;
    p.phase_k_q14 = 1638;
    p.dac_scale_q14 = 4096;
    cal.setParams(p);

    const auto r = cal.apply(1100, 450);
    assert(r.cal_sin == 1000);
    assert(r.cal_cos >= 1099 && r.cal_cos <= 1101);
    assert(r.dac_sin == 2048U + 250U);
    assert(r.dac_cos == 2048U + 275U);

    const auto sat = cal.apply(20000, -20000);
    assert(sat.dac_sin == 4095U && sat.dac_cos == 0U);

    /* Overflow-safe 64-bit Q14 path + window-based Heydemann offset/gain estimator */
    p.gain_sin_q14 = 32767;
    p.gain_cos_q14 = 32767;
    p.phase_k_q14  = 16384;
    cal.setParams(p);
    const auto extreme = cal.apply(30000, 30000);
    assert(extreme.cal_sin == 32767 && extreme.cal_cos == 32767);
    assert(extreme.dac_sin == 4095U && extreme.dac_cos == 4095U);

    const auto est = HeydemannCalibrator::estimateFromBounds(-3800, 4200, -4400, 3600, 4915U);
    assert(est.offset_sin == 200 && est.offset_cos == -400);
    assert(est.gain_sin_q14 > 20000 && est.gain_sin_q14 < 20300);
    assert(est.gain_cos_q14 == est.gain_sin_q14);
}

void testSampleFifo() {
    SampleFifo<int, 4> f;
    assert(f.isEmpty() && !f.overflow());
    for (int i = 0; i < 4; ++i) {
        assert(f.push(100 + i));
    }
    assert(f.isFull() && f.count() == 4U);
    assert(!f.push(999));
    assert(f.overflow());

    int v = 0;
    assert(f.pop(v) && v == 100);
    assert(f.count() == 3U);
    f.clear();
    assert(f.isEmpty() && !f.overflow());
}

void testPowerMonitor() {
    PowerMonitor pm;
    /* 5.000 V through 100k/47k -> 1.5986 V -> 12-bit 2619 -> 4x sum = 10476 */
    pm.updateFromCode14(2619 * 4, 2500U, 3128U);
    assert(pm.state().vbat_mv >= 4995U && pm.state().vbat_mv <= 5005U);
    assert((pm.state().flags & LOWER_POWER_FLAG_INPUT_GOOD) != 0U);
    assert(!pm.isLowBattery());

    pm.evaluateRailMv(4550U);
    assert(pm.isLowBattery());
    assert(pm.state().soc_percent == LOWER_SOC_UNKNOWN);

    /* 100 mV hysteresis band (4600..4700 mV): stays low at 4650 mV, clears at 4720 mV */
    pm.evaluateRailMv(4650U);
    assert(pm.isLowBattery());
    pm.evaluateRailMv(4720U);
    assert(!pm.isLowBattery());
}

void testAppEndToEnd() {
    MockBoardHal hal;
    static LowerBoardApp app(hal);
    const uint8_t *d = nullptr;

    app.init();
    g_sec.handshake(app);
    assert(hal.head_pwr == 0U);
    assert(hal.acq_rate_div == LowerBoardApp::kRateDivDefault);
    assert(hal.dac_sin == 2048U && hal.dac_cos == 2048U);
    assert(hal.ser_baud == 460800U && !hal.ser_swap);
    assert(!hal.drdy);

    /* WHO_AM_I & FW_VER */
    (void)i2cRead(app, LOWER_REG_WHO_AM_I, d);
    assert(d[0] == LOWER_WHO_AM_I_VALUE && d[1] == LowerBoardApp::kFwVersion);

    /* Write Heydemann calibration via I2C */
    {
        const lower_cal_params_t cal = {10, -20, 16384, 16384, 0, 4096};
        lower_cal_params_t rb{};
        uint8_t msg[1U + LOWER_CAL_PARAMS_LEN];
        msg[0] = LOWER_REG_CAL_PARAMS;
        assert(lower_encode_cal_params(&cal, &msg[1], LOWER_CAL_PARAMS_LEN) == LOWER_CAL_PARAMS_LEN);
        i2cWrite(app, msg, sizeof(msg));
        (void)i2cRead(app, LOWER_REG_CAL_PARAMS, d);
        assert(lower_parse_cal_params(d, LOWER_CAL_PARAMS_LEN, &rb) == LOWER_PARSE_OK);
        assert(rb.offset_sin == 10 && rb.offset_cos == -20);
    }

    /* Configure CAL ADC source, avg=4 (log2=2), DRDY_TH=1, RUN=1 */
    {
        const uint8_t cfg[] = {LOWER_REG_AVG_LOG2, 2U, 1U};
        const uint8_t src[] = {LOWER_REG_SRC_SEL, LOWER_SRC_J1_ADC_CAL};
        const uint8_t run[] = {LOWER_REG_CTRL, LOWER_CTRL_RUN};
        i2cWrite(app, cfg, sizeof(cfg));
        i2cWrite(app, src, sizeof(src));
        i2cWrite(app, run, sizeof(run));
        assert(hal.acq_run);
    }

    hal.dac_writes = 0;
    for (int i = 0; i < 4; ++i) {
        app.onAdcSample(410, -420, 0x00123456 + i);
    }
    assert(hal.dac_writes == 4);
    assert(hal.dac_sin == 2048U + 100U && hal.dac_cos == 2048U - 100U);
    assert(hal.drdy);

    /* Burst read FIFO with encrypted envelope + CRC16 verification */
    {
        lower_sample_t rec[2]{};
        unsigned cnt = 0U;
        uint32_t seq_s = 0U;
        (void)g_sec.readFifo(app, 2U, d);
        assert(lower_parse_fifo_burst(d, LOWER_FIFO_BURST_LEN(2), 2U, rec, &cnt, &seq_s) == LOWER_PARSE_OK);
        assert(cnt == 1U);
        assert(rec[0].ch[0] == 400 && rec[0].ch[1] == -400);
        assert(static_cast<uint16_t>(rec[0].ch[2]) == 0x3459U);
        assert(static_cast<uint16_t>(rec[0].ch[3]) == 0x0012U);
        assert(!hal.drdy);
    }

    /* DAC_EN=0 must immediately park J3 DAC at mid-scale */
    {
        const uint8_t off[] = {LOWER_REG_OUT_CFG, 0x00U};
        i2cWrite(app, off, sizeof(off));
        assert(hal.dac_sin == 2048U && hal.dac_cos == 2048U);
    }

    /* Encoder invert & clear + Z forwarding + P/Q forwarding */
    {
        const uint8_t enc_inv[] = {
            LOWER_REG_ENC_CTRL,
            LOWER_ENC_CTRL_ENABLE | LOWER_ENC_CTRL_INVERT | LOWER_ENC_CTRL_CLEAR_CNT,
        };
        i2cWrite(app, enc_inv, sizeof(enc_inv));
        assert((hal.enc_ctrl & LOWER_ENC_CTRL_INVERT) != 0U && hal.enc_cleared);

        const uint8_t out_j2[] = {
            LOWER_REG_OUT_CFG,
            LOWER_OUT_CFG_DAC_EN | LOWER_OUT_CFG_Z_FROM_J2 | (2U << LOWER_OUT_CFG_PQ_SHIFT),
        };
        i2cWrite(app, out_j2, sizeof(out_j2));

        app.onJ2Zero(-777, true);
        assert(hal.j3_z && ((app.status() & LOWER_STATUS_ZERO_EVENT) != 0U));
        lower_encoder_t enc{};
        (void)i2cRead(app, LOWER_REG_ENCODER, d);
        assert(lower_parse_encoder(d, LOWER_ENCODER_LEN, &enc) == LOWER_PARSE_OK);
        assert(enc.j2_index_pos == -777 && enc.j2_index_count == 1U);
        assert((app.status() & LOWER_STATUS_ZERO_EVENT) == 0U);

        app.updateIoStatus(LOWER_IO_J2_P | LOWER_IO_J1_Q);
        assert(hal.j3_p && hal.j3_q);
        app.updateIoStatus(0U);
        assert(!hal.j3_p && !hal.j3_q);
    }

    /* Dynamic serial baud rate + hardware TX/RX swap */
    {
        const uint8_t scfg[] = {LOWER_REG_SER_CFG, 1U | StcSerialHost::kSerCfgSwapTxRx};
        i2cWrite(app, scfg, sizeof(scfg));
        assert(hal.ser_baud == 115200U && hal.ser_swap);
        const uint8_t sdef[] = {LOWER_REG_SER_CFG, 0U};
        i2cWrite(app, sdef, sizeof(sdef));
        assert(hal.ser_baud == 460800U && !hal.ser_swap);
    }

    /* STC32 host polling + tunnel mode (stop first before changing source) */
    {
        const uint8_t stp[] = {LOWER_REG_CTRL, 0U};
        const uint8_t src[] = {LOWER_REG_SRC_SEL, LOWER_SRC_J2_STC};
        const uint8_t clr[] = {LOWER_REG_CTRL, LOWER_CTRL_RUN | LOWER_CTRL_FIFO_CLEAR};
        i2cWrite(app, stp, sizeof(stp));
        i2cWrite(app, src, sizeof(src));
        i2cWrite(app, clr, sizeof(clr));

        hal.uart_tx_calls = 0;
        app.tickStc(10U);
        assert(hal.uart_tx_calls == 1 && !hal.uart_port_j1 && hal.uart_tx_len == 16U);

        uint8_t resp[24]{};
        buildStcResponse(hal.uart_tx[4], 55U, 2500U, 1500U, 2200U, 1800U, resp);
        for (uint8_t b : resp) {
            app.onStcRxByte(false, b);
        }
        assert(app.fifoCount() == 1U);
        lower_sample_t latest{};
        (void)i2cRead(app, LOWER_REG_LATEST, d);
        assert(lower_parse_latest(d, LOWER_LATEST_LEN, &latest) == LOWER_PARSE_OK);
        assert(latest.ch[0] == 2500 && latest.ch[3] == 1800);

        /* Tunnel */
        const uint8_t tj1[]   = {LOWER_REG_SER_CFG, LOWER_SER_CFG_TUNNEL_J1};
        const uint8_t tmode[] = {LOWER_REG_CTRL, LOWER_CTRL_TUNNEL};
        const uint8_t ttx[]   = {LOWER_REG_TUNNEL_TX, 0xA5U, 0x5AU, 0x01U, 0x10U};
        i2cWrite(app, tj1, sizeof(tj1));
        i2cWrite(app, tmode, sizeof(tmode));
        hal.uart_tx_calls = 0;
        i2cWrite(app, ttx, sizeof(ttx));
        app.tickStc(20U);
        assert(hal.uart_tx_calls == 1 && hal.uart_port_j1 && hal.uart_tx_len == 4U);
        app.onStcRxByte(true, 0xDEU);
        app.onStcRxByte(true, 0xADU);
        (void)i2cRead(app, LOWER_REG_TUNNEL_RX, d);
        assert(d[0] == 2U && d[1] == 0xDEU && d[2] == 0xADU);
    }

    /* Soft reset restores defaults cleanly */
    {
        const uint8_t rst[] = {LOWER_REG_CTRL, LOWER_CTRL_SOFT_RESET};
        i2cWrite(app, rst, sizeof(rst));
        assert(!hal.acq_run && hal.head_pwr == 0U);
        assert(hal.ser_baud == 460800U && !hal.ser_swap);
    }
}

void testCordic1VppAndTtlWorkflow() {
    MockBoardHal hal;
    static LowerBoardApp app(hal);
    const uint8_t *d = nullptr;
    constexpr double kTwoPi = 6.28318530717958647692;
    constexpr double kIdealAmp = 4915.2; /* 1.000 Vpp input -> +-1.5 V @ 3x AFE -> 4915.2 LSB */

    auto readTelem = [&]() -> lower_cordic_telem_t {
        lower_cordic_telem_t t{};
        (void)i2cRead(app, LOWER_REG_CORDIC_TELEM, d);
        assert(lower_parse_cordic_telem(d, LOWER_CORDIC_TELEM_LEN, &t) == LOWER_PARSE_OK);
        return t;
    };

    app.init();
    g_sec.handshake(app);

    /* 1. Select 1Vpp mode, CAL_OUT_EN=0, interp_1vpp=256, interp_ttl=5 (20um/4/5=1um), pitch=20000nm */
    {
        const uint8_t cmd[] = {
            LOWER_REG_WORK_MODE,
            LOWER_MODE_1VPP,           /* 1Vpp mode, calibration output OFF */
            0x00U, 0x01U,              /* interp_1vpp = 256 (0x0100 LE)     */
            0x05U, 0x00U,              /* interp_ttl = 5 (20um/4/5 = 1.0um) */
            0x20U, 0x4EU,              /* pitch_nm = 20000 (0x4E20 LE)      */
        };
        const uint8_t run[] = {LOWER_REG_CTRL, LOWER_CTRL_RUN};
        i2cWrite(app, cmd, sizeof(cmd));
        i2cWrite(app, run, sizeof(run));

        /* Read back 0x51..0x57 (7 bytes) */
        (void)i2cRead(app, LOWER_REG_WORK_MODE, d);
        assert(d[0] == LOWER_MODE_1VPP);
        assert((static_cast<uint16_t>(d[1]) | (static_cast<uint16_t>(d[2]) << 8U)) == 256U);
        assert((static_cast<uint16_t>(d[3]) | (static_cast<uint16_t>(d[4]) << 8U)) == 5U);
        assert((static_cast<uint16_t>(d[5]) | (static_cast<uint16_t>(d[6]) << 8U)) == 20000U);
    }

    /* 2. Stationary 1Vpp readhead at 37 deg -> Lissajous amplitude ~1000 mVpp even while still! */
    hal.dac_writes = 0;
    const double start_angle = 37.0 * kTwoPi / 360.0;
    for (int i = 0; i < 10; ++i) {
        const auto s = static_cast<int16_t>(std::llround(kIdealAmp * std::sin(start_angle)));
        const auto c = static_cast<int16_t>(std::llround(kIdealAmp * std::cos(start_angle)));
        app.onAdcSample(s, c, 0);
    }
    assert(hal.dac_writes == 0); /* CAL_OUT_EN=0 must keep J3 DAC silent */
    {
        const auto t = readTelem();
        assert(t.vpp_avg_mv >= 995U && t.vpp_avg_mv <= 1005U);
        assert(t.radius_counts >= 4910U && t.radius_counts <= 4920U);
        assert((t.signal_quality & LOWER_SIG_OK) != 0U);
        assert((t.signal_quality & LOWER_SIG_CORDIC_LOCKED) != 0U);
        assert(t.dir_1vpp == LOWER_DIR_STOPPED);
        assert(t.pos_active == 0 && t.pos_1vpp == 0);
    }

    /* 3. Forward (正相) rotation: +3.25 electrical cycles (325 steps @ 1/100 cycle/step) */
    double angle = start_angle;
    for (int i = 1; i <= 325; ++i) {
        angle = start_angle + (static_cast<double>(i) * 0.01) * kTwoPi;
        const auto s = static_cast<int16_t>(std::llround(kIdealAmp * std::sin(angle)));
        const auto c = static_cast<int16_t>(std::llround(kIdealAmp * std::cos(angle)));
        app.onAdcSample(s, c, 0);
    }
    {
        const auto t = readTelem();
        assert(t.dir_1vpp == LOWER_DIR_FORWARD);
        assert((t.signal_quality & LOWER_SIG_MOVING) != 0U);
        assert(t.cycles_1vpp == 3);
        /* 3.25 cycles * 256 = 832 counts; 3.25 * 20000 nm = 65000 nm (65.000 um) */
        assert(t.pos_1vpp >= 831 && t.pos_1vpp <= 833);
        assert(t.pos_active == t.pos_1vpp);
        assert(t.pos_nm >= 64900 && t.pos_nm <= 65100);
        /* Full-circle peak-to-peak amplitude check */
        assert(t.sin_vpp_mv >= 990U && t.sin_vpp_mv <= 1010U);
        assert(t.cos_vpp_mv >= 990U && t.cos_vpp_mv <= 1010U);
        assert(t.radius_min_mv >= 990U && t.radius_max_mv <= 1010U);
    }

    /* 4. Acquisition-lock check: while RUN=1, 1Vpp/TTL type & subdivision MUST NOT change!
     *    Stopping acquisition unlocks them, then restarting applies the new N=1024 cleanly. */
    {
        const uint8_t try_ttl[] = {LOWER_REG_WORK_MODE, LOWER_MODE_TTL};
        const uint8_t set1024[] = {LOWER_REG_INTERP_1VPP, 0x00U, 0x04U}; /* 1024 LE */
        const uint8_t stop_cmd[] = {LOWER_REG_CTRL, 0U};
        const uint8_t run_cmd[]  = {LOWER_REG_CTRL, LOWER_CTRL_RUN};

        /* Rejected while acquiring */
        i2cWrite(app, try_ttl, sizeof(try_ttl));
        i2cWrite(app, set1024, sizeof(set1024));
        assert((app.workMode() & LOWER_MODE_TTL) == 0U);
        assert(app.interp1vpp() == 256U);

        /* Stop -> change N=1024 -> Start */
        i2cWrite(app, stop_cmd, sizeof(stop_cmd));
        i2cWrite(app, set1024, sizeof(set1024));
        assert(app.interp1vpp() == 1024U);
        i2cWrite(app, run_cmd, sizeof(run_cmd));
        const auto t = readTelem();
        assert(t.pos_1vpp >= 3326 && t.pos_1vpp <= 3330);
        assert(t.pos_nm >= 64950 && t.pos_nm <= 65050);
    }

    /* 5. Host sends ZERO_ALL at non-zero angle (37+90=127 deg) -> current position MUST become 0! */
    {
        const uint8_t zero_cmd[] = {LOWER_REG_WORK_MODE, LOWER_MODE_1VPP | LOWER_MODE_ZERO_ALL};
        i2cWrite(app, zero_cmd, sizeof(zero_cmd));
        const auto t = readTelem();
        assert(t.pos_active == 0 && t.pos_1vpp == 0 && t.pos_ttl == 0 && t.cycles_1vpp == 0);
        assert(t.pos_nm == 0);
        assert(t.dir_1vpp == LOWER_DIR_STOPPED);
        assert(hal.enc_cleared);
    }

    /* 6. Idle timeout -> STOP, then slow reverse (反相) rotation MUST recover to REV(-1)! */
    {
        const auto s0 = static_cast<int16_t>(std::llround(kIdealAmp * std::sin(angle)));
        const auto c0 = static_cast<int16_t>(std::llround(kIdealAmp * std::cos(angle)));
        for (int i = 0; i < 2600; ++i) {
            app.onAdcSample(s0, c0, 0);
        }
        const auto t_stop = readTelem();
        assert(t_stop.dir_1vpp == LOWER_DIR_STOPPED);
    }

    const double zero_angle = angle;
    for (int i = 1; i <= 1500; ++i) {
        /* Fine 0.001-cycle steps (0.36 deg/sample < 1.4 deg hysteresis) after STOP */
        angle = zero_angle - (static_cast<double>(i) * 0.001) * kTwoPi;
        const auto s = static_cast<int16_t>(std::llround(kIdealAmp * std::sin(angle)));
        const auto c = static_cast<int16_t>(std::llround(kIdealAmp * std::cos(angle)));
        app.onAdcSample(s, c, 0);
    }
    {
        const auto t = readTelem();
        assert(t.dir_1vpp == LOWER_DIR_REVERSE);
        assert(t.cycles_1vpp == -1);
        assert(t.pos_1vpp >= -1538 && t.pos_1vpp <= -1534);
        assert(t.pos_active == t.pos_1vpp);
        assert(t.pos_nm <= -29950 && t.pos_nm >= -30050);
    }

    /* 7. Stop -> enable calibration output (CAL_OUT_EN=1) -> Start -> J3 DAC actively updates */
    {
        const uint8_t stop_cmd[] = {LOWER_REG_CTRL, 0U};
        const uint8_t cal_on[] = {
            LOWER_REG_WORK_MODE,
            LOWER_MODE_1VPP | LOWER_MODE_CAL_OUT_EN | LOWER_MODE_CORDIC_USE_CAL,
        };
        const uint8_t run_cmd[] = {LOWER_REG_CTRL, LOWER_CTRL_RUN};
        i2cWrite(app, stop_cmd, sizeof(stop_cmd));
        i2cWrite(app, cal_on, sizeof(cal_on));
        i2cWrite(app, run_cmd, sizeof(run_cmd));
        hal.dac_writes = 0;
        app.onAdcSample(2000, 2000, 0);
        assert(hal.dac_writes == 1);
    }

    /* 8. Weak & Lost signal diagnostics + RESET_AMP_STATS */
    {
        const uint8_t rst_amp[] = {LOWER_REG_WORK_MODE, LOWER_MODE_1VPP | LOWER_MODE_RESET_AMP_STATS};
        i2cWrite(app, rst_amp, sizeof(rst_amp));
        /* Feed weak signal (~400 mVpp -> radius ~1966 counts) long enough for IIR to settle */
        for (int i = 0; i < 250; ++i) {
            app.onAdcSample(1966, 0, 0);
        }
        auto t = readTelem();
        assert((t.signal_quality & LOWER_SIG_WEAK) != 0U);
        assert(t.vpp_avg_mv >= 390U && t.vpp_avg_mv <= 410U);

        /* Lost signal (< 100 mVpp) */
        for (int i = 0; i < 250; ++i) {
            app.onAdcSample(0, 0, 0);
        }
        t = readTelem();
        assert((t.signal_quality & LOWER_SIG_LOST) != 0U);
        assert((t.signal_quality & LOWER_SIG_CORDIC_LOCKED) == 0U);
    }

    /* 9. Stop -> switch to TTL mode -> Start:
     *    - Auto-routes J2 STC32 UART polling -> hardware CORDIC Lissajous amplitude & phase
     *    - 16-bit TTL subdivision (5 / 50 / 256) locked while running, editable when stopped
     *    - Real-time TTL pulse density (ttl_edge_rate_hz) + direction + zeroing */
    {
        const uint8_t stop_cmd[] = {LOWER_REG_CTRL, 0U};
        const uint8_t run_cmd[]  = {LOWER_REG_CTRL, LOWER_CTRL_RUN};
        const uint8_t ttl_mode[] = {LOWER_REG_WORK_MODE, LOWER_MODE_TTL | LOWER_MODE_ZERO_ALL};
        i2cWrite(app, stop_cmd, sizeof(stop_cmd));
        i2cWrite(app, ttl_mode, sizeof(ttl_mode));
        /* Switching to TTL mode parks J3 DAC at mid-scale & enables J2 STC32 source */
        assert(hal.dac_sin == 2048U && hal.dac_cos == 2048U);
        (void)i2cRead(app, LOWER_REG_SRC_SEL, d);
        assert(d[0] == LOWER_SRC_J2_STC);

        /* Configure TTL subdivision while stopped: verify staged write N=256 then N=50 */
        const uint8_t set256[] = {LOWER_REG_INTERP_TTL, 0x00U, 0x01U};
        i2cWrite(app, set256, sizeof(set256));
        assert(app.interpTtl() == 256U);

        const uint8_t set50[] = {LOWER_REG_INTERP_TTL, 50U, 0x00U};
        i2cWrite(app, set50, sizeof(set50));
        assert(app.interpTtl() == 50U);

        /* Start TTL acquisition */
        i2cWrite(app, run_cmd, sizeof(run_cmd));

        /* Attempt to change TTL subdivision or switch back to 1Vpp while running -> MUST stay locked! */
        const uint8_t set5[] = {LOWER_REG_INTERP_TTL, 5U, 0x00U};
        const uint8_t back_1vpp[] = {LOWER_REG_WORK_MODE, LOWER_MODE_1VPP | LOWER_MODE_CAL_OUT_EN};
        i2cWrite(app, set5, sizeof(set5));
        i2cWrite(app, back_1vpp, sizeof(back_1vpp));
        assert(app.interpTtl() == 50U);
        assert((app.workMode() & LOWER_MODE_TTL) != 0U);

        /* Poll STC32 on J2 USART3 and inject a 45-deg quadrature bridge response:
         * A+ - A- = +1000, B+ - B- = +1000 -> radius = 1414 -> Vpp = 2*1414*3300/4095 = 2279 mVpp */
        hal.uart_tx_calls = 0;
        app.tickStc(100U);
        assert(hal.uart_tx_calls == 1 && !hal.uart_port_j1);
        uint8_t resp[24]{};
        buildStcResponse(hal.uart_tx[4], 1U, 2548U, 1548U, 2548U, 1548U, resp);
        for (uint8_t b : resp) {
            app.onStcRxByte(false, b);
        }

        /* Prime and measure TTL pulse density: +500 edges in 50 ms = 10,000 Hz */
        app.updatePeriodicMetrics(100U, 0);
        app.updatePeriodicMetrics(150U, 500);
        auto t = readTelem();
        assert((t.mode_echo & LOWER_MODE_TTL) != 0U);
        assert(t.dir_ttl == LOWER_DIR_FORWARD);
        assert(t.pos_ttl == 500 && t.pos_active == 500);
        assert(t.pos_nm == 50000); /* 500 * 20000 / (50 * 4) = 50,000 nm = 50.000 um */
        assert(t.ttl_edge_rate_hz == 10000U);
        /* TTL Lissajous amplitude & phase come from STC32 UART via hardware CORDIC! */
        assert(t.radius_counts >= 1412U && t.radius_counts <= 1416U);
        assert(t.vpp_avg_mv >= 2270U && t.vpp_avg_mv <= 2290U);
        /* 45 deg -> 65536 / 8 = 8192 */
        assert(t.phase_u16 >= 8180U && t.phase_u16 <= 8205U);
        assert((t.signal_quality & LOWER_SIG_OK) != 0U);

        /* Stop -> change TTL subdivision N=5 (res = 20000/5/4 = 1000 nm = 1.0 um/cnt) -> 500,000 nm */
        i2cWrite(app, stop_cmd, sizeof(stop_cmd));
        i2cWrite(app, set5, sizeof(set5));
        t = readTelem();
        assert(t.pos_ttl == 500 && t.pos_nm == 500000);

        /* N=1 (raw 4x quad, res = 20000/4/1 = 5000 nm = 5.0 um/cnt) -> 2,500,000 nm */
        const uint8_t set1[] = {LOWER_REG_INTERP_TTL, 1U, 0x00U};
        i2cWrite(app, set1, sizeof(set1));
        t = readTelem();
        assert(t.pos_ttl == 500 && t.pos_nm == 2500000);

        /* KS20-N T20KD (N=5000, res = 20um/4/5000 = 1 nm/cnt) -> 500 nm */
        const uint8_t set5000[] = {LOWER_REG_INTERP_TTL, 0x88U, 0x13U};
        i2cWrite(app, set5000, sizeof(set5000));
        assert(app.interpTtl() == 5000U);
        t = readTelem();
        assert(t.pos_ttl == 500 && t.pos_nm == 500);

        /* KS20-N T80KD (N=20000, res = 20um/4/20000 = 0.25 nm/cnt) -> 125 nm */
        const uint8_t set20000[] = {LOWER_REG_INTERP_TTL, 0x20U, 0x4EU};
        i2cWrite(app, set20000, sizeof(set20000));
        assert(app.interpTtl() == 20000U);
        t = readTelem();
        assert(t.pos_ttl == 500 && t.pos_nm == 125);

        /* Reverse TTL movement under N=5 after restarting acquisition */
        i2cWrite(app, set5, sizeof(set5));
        i2cWrite(app, run_cmd, sizeof(run_cmd));
        app.updatePeriodicMetrics(200U, 250);
        t = readTelem();
        assert(t.dir_ttl == LOWER_DIR_REVERSE);
        assert(t.pos_ttl == 250 && t.pos_nm == 250000);
        assert(t.ttl_edge_rate_hz == 5000U);

        /* Zero in TTL mode (allowed while running!) -> count, nm position & rate immediately 0 */
        const uint8_t zero_ttl[] = {LOWER_REG_WORK_MODE, LOWER_MODE_TTL | LOWER_MODE_ZERO_ALL};
        i2cWrite(app, zero_ttl, sizeof(zero_ttl));
        t = readTelem();
        assert(t.pos_ttl == 0 && t.pos_active == 0 && t.pos_nm == 0);
        assert(t.ttl_edge_rate_hz == 0U && t.dir_ttl == LOWER_DIR_STOPPED);

        /* Fast STC32 weak-signal detection (< 0.4 s @ 50 Hz = 20 samples):
         * drop A+-A- = +250, B+-B- = 0 (~403 mVpp < 500 mVpp WEAK threshold) */
        for (int k = 0; k < 20; ++k) {
            app.tickStc(static_cast<uint32_t>(300 + k * 20));
            uint8_t wresp[24]{};
            buildStcResponse(hal.uart_tx[4], static_cast<uint8_t>(2 + k),
                             2173U, 1923U, 2048U, 2048U, wresp);
            for (uint8_t b : wresp) {
                app.onStcRxByte(false, b);
            }
        }
        t = readTelem();
        assert(t.vpp_avg_mv < 500U);
        assert((t.signal_quality & LOWER_SIG_WEAK) != 0U);

        /* Stop -> switch back to 1Vpp mode -> auto-restores J1 ADC source */
        i2cWrite(app, stop_cmd, sizeof(stop_cmd));
        i2cWrite(app, back_1vpp, sizeof(back_1vpp));
        (void)i2cRead(app, LOWER_REG_SRC_SEL, d);
        assert(d[0] == LOWER_SRC_J1_ADC_RAW);
    }
}

void testEncryptedI2cSecurity() {
    MockBoardHal hal;
    static LowerBoardApp app(hal);
    app.init();

    /* 1. Plaintext write MUST be rejected (cannot start acquisition without encryption) */
    app.onI2cRxByte(0U, LOWER_REG_CTRL);
    app.onI2cRxByte(1U, LOWER_CTRL_RUN);
    app.onI2cCommit();
    assert(!hal.acq_run);
    assert(app.secAuthErrors() == 1U);

    /* 2. Plaintext read MUST be rejected with zero plaintext disclosure */
    {
        const uint8_t *raw = nullptr;
        app.onI2cRxByte(0U, LOWER_REG_WHO_AM_I);
        (void)app.prepareI2cRead(raw);
        assert(raw[0] == LOWER_REG_SEC_FRAME && raw[1] == LOWER_SEC_FLAG_ERR_AUTH);
        assert(app.secAuthErrors() == 2U);
    }

    /* 3. Valid authenticated HELLO + encrypted write succeeds */
    SecHostClient cli;
    cli.handshake(app);
    const uint8_t run_cmd[2] = {LOWER_REG_CTRL, LOWER_CTRL_RUN};
    uint8_t valid_frame[LOWER_SEC_OVERHEAD + 2U]{};
    const uint32_t seq1 = ++cli.session.seq;
    const size_t flen = lower_sec_seal_frame(&cli.session, LOWER_SEC_FLAG_WRITE,
                                             LOWER_SEC_DIR_HOST_TO_LOWER, seq1,
                                             run_cmd, sizeof(run_cmd),
                                             valid_frame, sizeof(valid_frame));
    assert(flen == sizeof(valid_frame));
    for (unsigned i = 0U; i < flen; ++i) {
        app.onI2cRxByte(i, valid_frame[i]);
    }
    app.onI2cCommit();
    assert(hal.acq_run);

    /* 4. Replay of the exact same encrypted frame MUST be blocked */
    const uint8_t stop_cmd[2] = {LOWER_REG_CTRL, 0U};
    cli.write(app, stop_cmd, sizeof(stop_cmd));
    assert(!hal.acq_run);
    for (unsigned i = 0U; i < flen; ++i) {
        app.onI2cRxByte(i, valid_frame[i]);
    }
    app.onI2cCommit();
    assert(!hal.acq_run); /* Replay MUST NOT re-enable RUN */
    assert(app.secReplayErrors() == 1U);

    /* 5. 1-bit ciphertext tampering MUST fail Poly1305 authentication */
    uint8_t tampered[LOWER_SEC_OVERHEAD + 2U]{};
    const uint32_t seq3 = ++cli.session.seq;
    (void)lower_sec_seal_frame(&cli.session, LOWER_SEC_FLAG_WRITE,
                               LOWER_SEC_DIR_HOST_TO_LOWER, seq3,
                               run_cmd, sizeof(run_cmd),
                               tampered, sizeof(tampered));
    tampered[LOWER_SEC_HDR_LEN] ^= 0x01U;
    for (unsigned i = 0U; i < sizeof(tampered); ++i) {
        app.onI2cRxByte(i, tampered[i]);
    }
    app.onI2cCommit();
    assert(!hal.acq_run);
    assert(app.secAuthErrors() == 3U);

    /* 6. Wrong 256-bit key MUST fail authentication */
    {
        lower_sec_session_t forged = cli.session;
        forged.session_key[0] ^= 0x80U;
        uint8_t bad_frame[LOWER_SEC_OVERHEAD + 2U]{};
        (void)lower_sec_seal_frame(&forged, LOWER_SEC_FLAG_WRITE,
                                   LOWER_SEC_DIR_HOST_TO_LOWER, ++cli.session.seq,
                                   run_cmd, sizeof(run_cmd),
                                   bad_frame, sizeof(bad_frame));
        for (unsigned i = 0U; i < sizeof(bad_frame); ++i) {
            app.onI2cRxByte(i, bad_frame[i]);
        }
        app.onI2cCommit();
        assert(!hal.acq_run);
        assert(app.secAuthErrors() == 4U);
    }

    /* 7. Re-handshake issues fresh salt & new session key; old session fails, new succeeds */
    const lower_sec_session_t old_session = cli.session;
    cli.handshake(app);
    assert(cli.session.session_salt != old_session.session_salt);
    assert(std::memcmp(cli.session.session_key, old_session.session_key, LOWER_SEC_KEY_LEN) != 0);
    {
        uint8_t stale_frame[LOWER_SEC_OVERHEAD + 2U]{};
        (void)lower_sec_seal_frame(&old_session, LOWER_SEC_FLAG_WRITE,
                                   LOWER_SEC_DIR_HOST_TO_LOWER, old_session.seq + 10U,
                                   run_cmd, sizeof(run_cmd),
                                   stale_frame, sizeof(stale_frame));
        for (unsigned i = 0U; i < sizeof(stale_frame); ++i) {
            app.onI2cRxByte(i, stale_frame[i]);
        }
        app.onI2cCommit();
        assert(!hal.acq_run);
    }
    cli.write(app, run_cmd, sizeof(run_cmd));
    assert(hal.acq_run);
}

void testStm32Optimizations() {
    MockBoardHal hal;
    static LowerBoardApp app(hal);
    app.init();
    SecHostClient cli;
    cli.handshake(app);

    /* 1. Windowed ADC clipping latch: transient peak clip MUST remain flagged even after
     *    subsequent samples cross zero, and clear cleanly after RESET_AMP_STATS. */
    {
        const uint8_t run_cmd[] = {LOWER_REG_CTRL, LOWER_CTRL_RUN};
        cli.write(app, run_cmd, sizeof(run_cmd));
        app.onAdcSample(8000, 0, 0); /* Peak clip (>= 7800) */
        for (int i = 0; i < 60; ++i) {
            app.onAdcSample(0, 4915, 0); /* Normal samples */
        }
        auto t = app.cordicTelem();
        assert((t.signal_quality & LOWER_SIG_CLIP) != 0U);

        const uint8_t rst_amp[] = {LOWER_REG_WORK_MODE, LOWER_MODE_1VPP | LOWER_MODE_RESET_AMP_STATS};
        cli.write(app, rst_amp, sizeof(rst_amp));
        for (int i = 0; i < 120; ++i) {
            app.onAdcSample(0, 4915, 0);
        }
        t = app.cordicTelem();
        assert((t.signal_quality & LOWER_SIG_CLIP) == 0U);
        assert((t.signal_quality & LOWER_SIG_OK) != 0U);
    }

    /* 2. Debounced TPS2051B overcurrent protection (OCP) & host re-arm */
    {
        assert(hal.head_pwr == 0U && !app.isOcpTripped());
        const uint8_t pwr_j1[] = {LOWER_REG_HEAD_PWR, LOWER_HEAD_PWR_J1};
        cli.write(app, pwr_j1, sizeof(pwr_j1));
        assert(hal.head_pwr == LOWER_HEAD_PWR_J1 && !app.isOcpTripped());
        /* Short glitch (< kOcpDebounceCnt) must NOT trip head power */
        for (uint16_t i = 0; i < LowerBoardApp::kOcpDebounceCnt - 1U; ++i) {
            app.updateIoStatus(LOWER_IO_PWR_FAULT);
        }
        assert(!app.isOcpTripped() && hal.head_pwr == LOWER_HEAD_PWR_J1);
        app.updateIoStatus(0U); /* Glitch cleared -> counter resets */

        /* Sustained overcurrent (>= kOcpDebounceCnt) MUST cut head power to 0 */
        for (uint16_t i = 0; i < LowerBoardApp::kOcpDebounceCnt; ++i) {
            app.updateIoStatus(LOWER_IO_PWR_FAULT);
        }
        assert(app.isOcpTripped() && hal.head_pwr == 0U && app.headPower() == 0U);

        /* Host re-arms head power via LOWER_REG_HEAD_PWR */
        app.updateIoStatus(0U);
        const uint8_t rearm[] = {LOWER_REG_HEAD_PWR, LOWER_HEAD_PWR_J1 | LOWER_HEAD_PWR_J2};
        cli.write(app, rearm, sizeof(rearm));
        assert(!app.isOcpTripped() && hal.head_pwr == (LOWER_HEAD_PWR_J1 | LOWER_HEAD_PWR_J2));
    }

    /* 3. I2C bus error abort recovery: partial frame aborted cleanly without poisoning next write */
    {
        const uint32_t err_before = app.secAuthErrors();
        app.onI2cRxByte(0U, LOWER_REG_SEC_FRAME);
        app.onI2cRxByte(1U, LOWER_SEC_FLAG_WRITE);
        app.onI2cRxByte(2U, 0xFFU);
        app.onI2cAbort();
        assert(app.secAuthErrors() == err_before);

        const uint8_t stop_cmd[] = {LOWER_REG_CTRL, 0U};
        cli.write(app, stop_cmd, sizeof(stop_cmd));
        assert(!hal.acq_run);
        assert(app.secAuthErrors() == err_before);
    }
}

void testHilbertPhaseAndZeroCapture() {
    using grating::lower::HilbertPhaseEstimator;
    constexpr double kPi = 3.14159265358979323846;

    HilbertPhaseEstimator est;
    const double test_eps[] = {-10.0, -2.5, -0.4, 0.0, 0.4, 2.5, 10.0};

    /* 1. 1Vpp forward & reverse with DC offset and gain imbalance */
    int16_t sbuf[128]{};
    int16_t cbuf[128]{};
    for (double eps : test_eps) {
        const int dirs[] = {1, -1};
        for (int dir : dirs) {
            for (size_t i = 0; i < 128; ++i) {
                const double th = static_cast<double>(dir) * (2.0 * kPi * 5.7 * static_cast<double>(i) / 128.0);
                sbuf[i] = static_cast<int16_t>(std::llround(3600.0 * std::sin(th) + 420.0));
                cbuf[i] = static_cast<int16_t>(std::llround(2700.0 * std::cos(th + eps * kPi / 180.0) - 310.0));
            }
            HilbertPhaseEstimator::Result r{};
            assert(est.estimate1Vpp(sbuf, cbuf, 128, r));
            assert(r.valid);
            const double got = static_cast<double>(r.err_ddeg) / 10.0;
            assert(std::fabs(got - eps) < 0.15);
            assert(r.coherence_permille >= 990U);
        }
    }

    /* 2. 1Vpp strong 2x speed chirp */
    for (double eps : test_eps) {
        double th = 0.3;
        for (size_t i = 0; i < 128; ++i) {
            th += 2.0 * kPi * (3.5 + 4.0 * static_cast<double>(i) / 128.0) / 128.0;
            sbuf[i] = static_cast<int16_t>(std::llround(3400.0 * std::sin(th) + 250.0));
            cbuf[i] = static_cast<int16_t>(std::llround(2900.0 * std::cos(th + eps * kPi / 180.0) - 180.0));
        }
        HilbertPhaseEstimator::Result r{};
        assert(est.estimate1Vpp(sbuf, cbuf, 128, r));
        assert(r.valid);
        const double got = static_cast<double>(r.err_ddeg) / 10.0;
        assert(std::fabs(got - eps) < 0.15);
    }

    /* 3. Static / single-channel rejection for 1Vpp */
    {
        for (size_t i = 0; i < 128; ++i) {
            sbuf[i] = 1000;
            cbuf[i] = static_cast<int16_t>(std::llround(3000.0 * std::cos(2.0 * kPi * 5.0 * static_cast<double>(i) / 128.0)));
        }
        HilbertPhaseEstimator::Result r{};
        assert(!est.estimate1Vpp(sbuf, cbuf, 128, r) && !r.valid);
    }

    /* 4. TTL square wave with invert_b=true & asymmetric duty cycle */
    uint16_t pa[256]{};
    uint16_t pb[256]{};
    const uint16_t kMaskA = (1U << 15);
    const uint16_t kMaskB = (1U << 3);
    for (double eps : test_eps) {
        double sum = 0.0;
        int ok_cnt = 0;
        for (int p = 0; p < 6; ++p) {
            const double p0 = 0.5 * static_cast<double>(p);
            for (size_t i = 0; i < 256; ++i) {
                const double th = p0 + 2.0 * kPi * 4.7 * static_cast<double>(i) / 256.0;
                const bool a_hi = std::sin(th) > 0.10;
                const bool b_hi = std::cos(th + eps * kPi / 180.0) > -0.10;
                pa[i] = a_hi ? kMaskA : 0U;
                pb[i] = b_hi ? 0U : kMaskB; /* Inverted hardware pin: 0 = B+ > B- */
            }
            HilbertPhaseEstimator::Result r{};
            assert(est.estimateTtlSquare(pa, kMaskA, pb, kMaskB, true, 256, r));
            assert(r.valid);
            const double got = static_cast<double>(r.err_ddeg) / 10.0;
            sum += got;
            ok_cnt++;
        }
        const double mean = sum / static_cast<double>(ok_cnt);
        assert(std::fabs(mean - eps) < 0.6);
    }

    /* 5. TTL single-edge / dithering rejection */
    {
        for (size_t i = 0; i < 256; ++i) {
            pa[i] = (i == 128) ? kMaskA : 0U;
            pb[i] = 0U;
        }
        HilbertPhaseEstimator::Result r{};
        assert(!est.estimateTtlSquare(pa, kMaskA, pb, kMaskB, true, 256, r) && !r.valid);
    }

    /* 6. End-to-end LowerBoardApp 1Vpp adaptive Hilbert + TTL wave Hilbert + Z capture/release */
    {
        MockBoardHal hal;
        LowerBoardApp app(hal);
        app.init();
        SecHostClient cli;
        cli.handshake(app);

        const uint8_t run_1vpp[] = {LOWER_REG_CTRL, LOWER_CTRL_RUN | LOWER_CTRL_FIFO_CLEAR};
        cli.write(app, run_1vpp, sizeof(run_1vpp));

        /* Inject +1.5 deg phase error at 50 kHz with 6 cycles / 4096 samples */
        bool computed = false;
        for (int i = 0; i < 5000; ++i) {
            const double th = 2.0 * kPi * (static_cast<double>(i) / 640.0);
            const int16_t s = static_cast<int16_t>(std::llround(3200.0 * std::sin(th) + 120.0));
            const int16_t c = static_cast<int16_t>(std::llround(3000.0 * std::cos(th + 1.5 * kPi / 180.0) - 90.0));
            app.onAdcSample(s, c, 0);
            if ((i % 50) == 0) {
                app.onMillisTick(static_cast<uint32_t>(i / 50), 0);
            }
            if (app.processHilbert1Vpp()) {
                computed = true;
            }
        }
        assert(computed);
        const auto t1 = app.cordicTelem();
        assert((t1.signal_quality & LOWER_SIG_PHASE_VALID) != 0U);
        assert(t1.phase_err_ddeg >= 12 && t1.phase_err_ddeg <= 18);

        /* Switch to TTL and verify TTL phase_err_ddeg + single-channel fault clearing */
        const uint8_t stop_cmd[] = {LOWER_REG_CTRL, 0U};
        const uint8_t ttl_mode[] = {LOWER_REG_WORK_MODE, LOWER_MODE_TTL};
        const uint8_t run_cmd[]  = {LOWER_REG_CTRL, LOWER_CTRL_RUN | LOWER_CTRL_FIFO_CLEAR};
        cli.write(app, stop_cmd, sizeof(stop_cmd));
        cli.write(app, ttl_mode, sizeof(ttl_mode));
        cli.write(app, run_cmd, sizeof(run_cmd));

        lower_ttl_wave_t w{};
        w.sample_rate_hz = 8000U;
        w.vel_edges_s = 400;
        w.phase_diff_ddeg = 924; /* +2.4 deg error */
        w.flags = LOWER_TTL_WAVE_A_ACTIVE | LOWER_TTL_WAVE_B_ACTIVE | LOWER_TTL_WAVE_PHASE_VALID;
        app.updateTtlWave(100U, w);
        auto tt = app.cordicTelem();
        assert((tt.signal_quality & LOWER_SIG_PHASE_VALID) != 0U);
        assert(tt.phase_err_ddeg == 24);

        /* Single-channel fault clears LOWER_SIG_PHASE_VALID */
        w.flags = LOWER_TTL_WAVE_A_ACTIVE;
        app.updateTtlWave(120U, w);
        tt = app.cordicTelem();
        assert((tt.signal_quality & LOWER_SIG_PHASE_VALID) == 0U);

        /* Verify J2 Z latch, count, clear-on-read, and J3 Z level release */
        const uint8_t out_j2[] = {LOWER_REG_OUT_CFG, LOWER_OUT_CFG_DAC_EN | LOWER_OUT_CFG_Z_FROM_J2};
        cli.write(app, out_j2, sizeof(out_j2));
        app.onJ2Zero(1234, true);
        assert(hal.j3_z);
        app.updateZeroLevels(false, false);
        assert(!hal.j3_z);

        const uint8_t *enc_raw = nullptr;
        (void)cli.read(app, LOWER_REG_ENCODER, LOWER_ENCODER_LEN, enc_raw);
        lower_encoder_t enc{};
        assert(lower_parse_encoder(enc_raw, LOWER_ENCODER_LEN, &enc) == LOWER_PARSE_OK);
        assert(enc.j2_index_pos == 1234 && enc.j2_index_count == 1U);
        assert((enc.flags & LOWER_ENC_FLAG_J2_Z_LATCH) != 0U);
        assert((enc.flags & LOWER_ENC_FLAG_J2_Z_VALID) != 0U);

        /* Second read clears LATCH bit while preserving VALID and count */
        (void)cli.read(app, LOWER_REG_ENCODER, LOWER_ENCODER_LEN, enc_raw);
        assert(lower_parse_encoder(enc_raw, LOWER_ENCODER_LEN, &enc) == LOWER_PARSE_OK);
        assert((enc.flags & LOWER_ENC_FLAG_J2_Z_LATCH) == 0U);
        assert((enc.flags & LOWER_ENC_FLAG_J2_Z_VALID) != 0U);
        assert(enc.j2_index_count == 1U);
    }
}

}  // namespace

int main() {
    assert(adc_debug_protocol_self_test());
    assert(lower_link_crypto_self_test());
    testCalibrator();
    testSampleFifo();
    testPowerMonitor();
    testEncryptedI2cSecurity();
    testAppEndToEnd();
    testCordic1VppAndTtlWorkflow();
    testStm32Optimizations();
    testHilbertPhaseAndZeroCapture();
    std::printf("LowerBoardApp (C++17 OOP + CORDIC + RFC8439 AEAD + Hilbert v2.8): all unit tests passed!\n");
    return 0;
}
