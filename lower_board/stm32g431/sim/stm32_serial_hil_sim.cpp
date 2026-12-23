/*
 * PC Hardware-in-the-Loop (HIL) STM32G431 Lower-Board Simulator over Serial (COMx).
 *
 * Runs the REAL STM32G431 C++17 OOP firmware (LowerBoardApp + CordicDecoder +
 * HeydemannCalibrator + PowerMonitor + StcSerialHost + RFC 8439 ChaCha20-Poly1305
 * + XTEA-128 STC32 protocol) on Windows and bridges the encrypted I2C bus over
 * UART0 (COM17 @ 460800 bps) to the live ESP32-S3-Touch-LCD-7!
 *
 * Usage:
 *   stm32_serial_hil_sim.exe COM17 [--seconds 30]
 */

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "lower_board_app.hpp"

using grating::lower::IBoardHal;
using grating::lower::LowerBoardApp;

namespace {

constexpr double kTwoPi    = 6.28318530717958647692;
constexpr double kIdealAmp = 4915.2;  /* 1.000 Vpp input -> +-1.5V @ 3x AFE -> 4915.2 LSB */

/* XTEA-128 encrypt matching real STC32 readhead firmware */
void xteaEncryptBlock(uint32_t v[2]) {
    static const uint32_t kKey[4] = {0x13579BDFU, 0x2468ACE0U, 0x0F1E2D3CU, 0x4B5A6978U};
    uint32_t v0 = v[0], v1 = v[1], sum = 0U;
    for (unsigned i = 0U; i < 32U; ++i) {
        v0 += (((v1 << 4) ^ (v1 >> 5)) + v1) ^ (sum + kKey[sum & 3U]);
        sum += 0x9E3779B9U;
        v1 += (((v0 << 4) ^ (v0 >> 5)) + v0) ^ (sum + kKey[(sum >> 11) & 3U]);
    }
    v[0] = v0;
    v[1] = v1;
}

size_t buildXteaStcResponse(uint8_t seq, uint16_t sample_id,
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
    for (unsigned b = 0U; b < 2U; ++b) {
        uint32_t w[2];
        std::memcpy(w, &plain[b * 8U], 8U);
        xteaEncryptBlock(w);
        std::memcpy(&out[6U + b * 8U], w, 8U);
    }
    const uint16_t crc = lower_crc16(&out[2], 20U);
    out[22] = static_cast<uint8_t>(crc >> 8);
    out[23] = static_cast<uint8_t>(crc);
    return 24U;
}

class HilBoardHal final : public IBoardHal {
public:
    void setAcquisition(bool run, uint16_t rate_div) override {
        acq_run = run;
        acq_rate_div = rate_div;
    }
    void setDrdy(bool asserted) override { drdy = asserted; }
    void writeDac(uint16_t ds, uint16_t dc) override {
        dac_sin = ds;
        dac_cos = dc;
    }
    void setHeadPower(uint8_t mask) override { head_pwr = mask; }
    void setJ3Limits(bool p, bool q) override { j3_p = p; j3_q = q; }
    void setJ3Zero(bool asserted) override { j3_z = asserted; }
    void applyEncoderCtrl(uint8_t ctrl, bool clr) override {
        enc_ctrl = ctrl;
        if (clr) {
            ttl_zero_cycles = current_cycles;
            ttl_count = 0;
            zero_events++;
        }
    }
    void applySerialConfig(uint32_t baud, bool swap) override {
        ser_baud = baud;
        ser_swap = swap;
    }
    void uartSend(bool port_j1, const uint8_t *data, size_t len) override {
        /* Emulate XTEA-encrypted STC32 readhead responding immediately on J1/J2 UART */
        if ((app == nullptr) || (len < 16U) || (data[0] != ADC_DEBUG_SYNC0) || (data[1] != ADC_DEBUG_SYNC1)) {
            return;
        }
        const uint8_t seq = data[4];
        const double ang = current_cycles * kTwoPi;
        /* Realistic STC32 internal bridge (mid=2048, amp=+-1100 -> diff=+-2200 -> ~3546 mVpp)
         * scaled by amp_scale so weak-signal alignment & normal alignment can both be verified. */
        const double stc_amp = 1100.0 * amp_scale;
        const double s = std::sin(ang);
        const double c = std::cos(ang);
        const auto a_p = static_cast<uint16_t>(2048 + static_cast<int>(std::llround(stc_amp * s)));
        const auto a_n = static_cast<uint16_t>(2048 - static_cast<int>(std::llround(stc_amp * s)));
        const auto b_p = static_cast<uint16_t>(2048 + static_cast<int>(std::llround(stc_amp * c)));
        const auto b_n = static_cast<uint16_t>(2048 - static_cast<int>(std::llround(stc_amp * c)));

        uint8_t resp[24]{};
        buildXteaStcResponse(seq, ++stc_sample_id, a_p, a_n, b_p, b_n, resp);
        for (uint8_t b : resp) {
            app->onStcRxByte(port_j1, b);
        }
        stc_frames++;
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
        double norm = ang / kPi;
        if (norm >= 1.0) { norm = -1.0; }
        const double scaled = norm * 2147483648.0;
        if (scaled >= 2147483647.0) { phase_q31 = INT32_MAX; }
        else if (scaled <= -2147483648.0) { phase_q31 = INT32_MIN; }
        else { phase_q31 = static_cast<int32_t>(std::llround(scaled)); }
        const double r = std::hypot(static_cast<double>(cos_val), static_cast<double>(sin_val));
        radius_counts = (r >= 65535.0) ? 65535U : static_cast<uint16_t>(std::llround(r));
    }
    uint32_t nextSessionSalt() override {
        uint32_t x = static_cast<uint32_t>(GetTickCount()) ^ (++salt_seq * 0x9E3779B9U);
        x ^= (x >> 16U); x *= 0x85EBCA6BU; x ^= (x >> 13U); x *= 0xC2B2AE35U; x ^= (x >> 16U);
        handshakes++;
        return (x == 0U) ? 0xA55A1234U : x;
    }

    LowerBoardApp *app = nullptr;
    bool acq_run = false;
    uint16_t acq_rate_div = 19U;
    bool drdy = false;
    uint16_t dac_sin = 2048U;
    uint16_t dac_cos = 2048U;
    uint8_t head_pwr = 0U;
    bool j3_p = false, j3_q = false, j3_z = false;
    uint8_t enc_ctrl = 0U;
    uint32_t ser_baud = 460800U;
    bool ser_swap = false;

    double current_cycles = 0.0;
    double ttl_zero_cycles = 0.0;
    double amp_scale = 1.0;
    int32_t ttl_count = 0;
    uint16_t stc_sample_id = 0U;
    uint32_t salt_seq = 0U;
    uint32_t handshakes = 0U;
    uint32_t zero_events = 0U;
    uint32_t stc_frames = 0U;
};

HANDLE openSerial(const char *port_name, DWORD baud) {
    std::string path = std::string("\\\\.\\") + port_name;
    HANDLE h = CreateFileA(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                           OPEN_EXISTING, 0, nullptr);
    if (h == INVALID_HANDLE_VALUE) {
        std::fprintf(stderr, "ERROR: Failed to open %s (Win32 err=%lu)\n",
                     port_name, static_cast<unsigned long>(GetLastError()));
        return INVALID_HANDLE_VALUE;
    }
    SetupComm(h, 8192, 8192);
    DCB dcb{};
    dcb.DCBlength = sizeof(dcb);
    GetCommState(h, &dcb);
    dcb.BaudRate = baud;
    dcb.ByteSize = 8;
    dcb.Parity   = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fDtrControl = DTR_CONTROL_DISABLE;
    dcb.fRtsControl = RTS_CONTROL_DISABLE;
    SetCommState(h, &dcb);

    COMMTIMEOUTS to{};
    to.ReadIntervalTimeout         = 1;
    to.ReadTotalTimeoutMultiplier  = 0;
    to.ReadTotalTimeoutConstant    = 2;
    to.WriteTotalTimeoutMultiplier = 0;
    to.WriteTotalTimeoutConstant   = 50;
    SetCommTimeouts(h, &to);
    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
    return h;
}

uint32_t hiResMs() {
    static LARGE_INTEGER freq = []() {
        LARGE_INTEGER f{};
        QueryPerformanceFrequency(&f);
        return f;
    }();
    LARGE_INTEGER now{};
    QueryPerformanceCounter(&now);
    return static_cast<uint32_t>((now.QuadPart * 1000LL) / freq.QuadPart);
}

bool readExact(HANDLE h, uint8_t *dst, size_t len, DWORD timeout_ms) {
    const DWORD deadline = GetTickCount() + timeout_ms;
    size_t got = 0U;
    while (got < len) {
        DWORD n = 0;
        if (ReadFile(h, dst + got, static_cast<DWORD>(len - got), &n, nullptr) && n > 0) {
            got += n;
            continue;
        }
        if (static_cast<int32_t>(GetTickCount() - deadline) >= 0) {
            return false;
        }
    }
    return true;
}

void writeAll(HANDLE h, const uint8_t *src, size_t len) {
    size_t sent = 0U;
    while (sent < len) {
        DWORD n = 0;
        if (!WriteFile(h, src + sent, static_cast<DWORD>(len - sent), &n, nullptr) || n == 0) {
            break;
        }
        sent += n;
    }
}

}  // namespace

int main(int argc, char **argv) {
    const char *port = (argc >= 2) ? argv[1] : "COM17";
    int run_seconds = 0; /* 0 = run indefinitely */
    for (int i = 2; i < argc; ++i) {
        if (std::strcmp(argv[i], "--seconds") == 0 && (i + 1 < argc)) {
            run_seconds = std::atoi(argv[++i]);
        }
    }

    if (!adc_debug_protocol_self_test() || !lower_link_crypto_self_test()) {
        std::fprintf(stderr, "FATAL: Crypto self-test failed!\n");
        return 1;
    }

    HANDLE hCom = openSerial(port, 460800);
    if (hCom == INVALID_HANDLE_VALUE) {
        return 1;
    }

    HilBoardHal hal;
    static LowerBoardApp app(hal);
    hal.app = &app;
    app.init();
    /* Simulate 5.02V sealed battery pack */
    app.updatePowerRailCode14(2630 * 4, 2500U, 3128U);

    std::printf("=== STM32G431 HIL Encrypted Serial Simulator ===\n");
    std::printf("Port: %s @ 460800 bps | Crypto: RFC 8439 ChaCha20-Poly1305 + XTEA STC32\n", port);
    std::printf("Motion pattern (20s loop): 0-5s FWD(+2.5cyc/s) -> 5-9s FAST(+12.5cyc/s) -> 9-11s STOP -> 11-16s REV(-5cyc/s) -> 16-18s WEAK(0.12x) -> 18-20s STOP\n");
    std::fflush(stdout);

    const uint32_t start_ms = hiResMs();
    uint32_t last_phys_ms   = start_ms;
    uint32_t last_rate_ms   = start_ms;
    uint32_t last_log_ms    = start_ms;

    uint32_t tx_writes = 0U, tx_reads = 0U, fifo_popped = 0U;
    uint8_t sync_state = 0U;
    uint8_t rx_buf[1024]{};
    uint8_t tx_buf[1024]{};

    while (true) {
        const uint32_t now_ms = hiResMs();
        const uint32_t elapsed_ms = now_ms - start_ms;
        if ((run_seconds > 0) && (elapsed_ms >= static_cast<uint32_t>(run_seconds) * 1000U)) {
            break;
        }

        /* 1. Advance optical grating physics & feed synthetic ADC/TTL/STC32 samples */
        const uint32_t dt_ms = now_ms - last_phys_ms;
        if (dt_ms >= 2U) {
            last_phys_ms = now_ms;
            const double dt_s = static_cast<double>(dt_ms) * 0.001;
            const double phase_t = std::fmod(static_cast<double>(elapsed_ms) * 0.001, 20.0);
            double vel_cyc_s = 0.0;
            hal.amp_scale = 1.0;
            if (phase_t < 5.0) {
                vel_cyc_s = +2.5;          /* Medium FWD (+50 um/s) */
            } else if (phase_t < 9.0) {
                vel_cyc_s = +12.5;         /* High-speed FWD (+250 um/s, dense TTL pulses!) */
            } else if (phase_t < 11.0) {
                vel_cyc_s = 0.0;           /* STOP */
            } else if (phase_t < 16.0) {
                vel_cyc_s = -5.0;          /* REV (-100 um/s) */
            } else if (phase_t < 18.0) {
                vel_cyc_s = -2.0;          /* Weak readhead gap alignment demo (~425 mVpp) */
                hal.amp_scale = 0.12;
            } else {
                vel_cyc_s = 0.0;           /* STOP */
            }

            /* Generate sub-steps so FIFO gets crisp Lissajous points (~32 samples per 2 ms) */
            const unsigned sub_steps = (dt_ms <= 10U) ? (dt_ms * 16U) : 160U;
            const double step_cyc = (vel_cyc_s * dt_s) / static_cast<double>(sub_steps);
            const uint32_t ttl_edges_per_pitch = static_cast<uint32_t>(app.interpTtl()) * LOWER_TTL_QUAD_FACTOR;

            for (unsigned s = 0U; s < sub_steps; ++s) {
                hal.current_cycles += step_cyc;
                const double ang = hal.current_cycles * kTwoPi;
                const auto raw_sin = static_cast<int16_t>(std::llround(kIdealAmp * hal.amp_scale * std::sin(ang)));
                const auto raw_cos = static_cast<int16_t>(std::llround(kIdealAmp * hal.amp_scale * std::cos(ang)));
                hal.ttl_count = static_cast<int32_t>(
                    std::llround((hal.current_cycles - hal.ttl_zero_cycles) *
                                 static_cast<double>(ttl_edges_per_pitch)));
                app.onAdcSample(raw_sin, raw_cos, hal.ttl_count);
            }

            /* Run STC32 UART poller at true 2 ms cadence (active automatically in TTL mode!) */
            app.tickStc(now_ms);
        }

        /* 2. Periodic 50 ms TTL pulse density metric update */
        if ((now_ms - last_rate_ms) >= 50U) {
            last_rate_ms = now_ms;
            app.updatePeriodicMetrics(now_ms, hal.ttl_count);
        }

        /* 3. Process incoming framed UART bus requests from ESP32-S3 */
        uint8_t b = 0U;
        DWORD n = 0;
        while (ReadFile(hCom, &b, 1, &n, nullptr) && n == 1) {
            if (sync_state == 0U) {
                if (b == 0xAAU) { sync_state = 1U; }
            } else if (sync_state == 1U) {
                if (b == 0x55U) { sync_state = 2U; }
                else if (b != 0xAAU) { sync_state = 0U; }
            } else {
                sync_state = 0U;
                if (b == static_cast<uint8_t>('W')) {
                    uint8_t lb[2];
                    if (readExact(hCom, lb, 2, 100)) {
                        const uint16_t tx_len = static_cast<uint16_t>(lb[0] | (static_cast<uint16_t>(lb[1]) << 8));
                        if ((tx_len <= sizeof(rx_buf)) && readExact(hCom, rx_buf, tx_len, 150)) {
                            for (uint16_t i = 0; i < tx_len; ++i) {
                                app.onI2cRxByte(i, rx_buf[i]);
                            }
                            app.onI2cCommit();
                            tx_writes++;
                            const uint8_t ack[3] = {0xAAU, 0x55U, static_cast<uint8_t>('K')};
                            writeAll(hCom, ack, sizeof(ack));
                        }
                    }
                } else if (b == static_cast<uint8_t>('R')) {
                    uint8_t lb[4];
                    if (readExact(hCom, lb, 4, 100)) {
                        const uint16_t tx_len = static_cast<uint16_t>(lb[0] | (static_cast<uint16_t>(lb[1]) << 8));
                        const uint16_t rx_len = static_cast<uint16_t>(lb[2] | (static_cast<uint16_t>(lb[3]) << 8));
                        if ((tx_len <= sizeof(rx_buf)) && (rx_len + 5U <= sizeof(tx_buf)) &&
                            readExact(hCom, rx_buf, tx_len, 150)) {
                            for (uint16_t i = 0; i < tx_len; ++i) {
                                app.onI2cRxByte(i, rx_buf[i]);
                            }
                            const uint32_t before_fifo = app.fifoCount();
                            const uint8_t *resp = nullptr;
                            (void)app.prepareI2cRead(resp);
                            const uint32_t after_fifo = app.fifoCount();
                            if (before_fifo > after_fifo) {
                                fifo_popped += (before_fifo - after_fifo);
                            }
                            tx_reads++;
                            tx_buf[0] = 0xAAU;
                            tx_buf[1] = 0x55U;
                            tx_buf[2] = static_cast<uint8_t>('D');
                            tx_buf[3] = static_cast<uint8_t>(rx_len & 0xFFU);
                            tx_buf[4] = static_cast<uint8_t>(rx_len >> 8);
                            std::memcpy(&tx_buf[5], resp, rx_len);
                            writeAll(hCom, tx_buf, 5U + rx_len);
                        }
                    }
                }
            }
        }

        /* 4. Live status log every 1 second */
        if ((now_ms - last_log_ms) >= 1000U) {
            last_log_ms = now_ms;
            const auto t = app.cordicTelem();
            const bool is_ttl = (app.workMode() & LOWER_MODE_TTL) != 0U;
            const int8_t dir = is_ttl ? t.dir_ttl : t.dir_1vpp;
            const char *dir_str = (dir > 0) ? "FWD(+)" : (dir < 0) ? "REV(-)" : "STOP  ";
            const char *qual_str = (t.signal_quality & LOWER_SIG_LOST) ? "LOST"
                                 : (t.signal_quality & LOWER_SIG_CLIP) ? "CLIP"
                                 : (t.signal_quality & LOWER_SIG_WEAK) ? "WEAK" : "OK  ";
            const bool running = (app.status() & LOWER_STATUS_RUNNING) != 0U;
            std::printf("[%4lus] %s mode=%-4s calOut=%u N=%-4u dir=%s qual=%s pos=%+9lldnm cnt=%+7d "
                        "Vpp=%4umV ph=%5.1fdeg rate=%5uHz | hello=%u W=%u R=%u stc=%u fifo=%u pop=%u ovf=%u authErr=%u\n",
                        static_cast<unsigned long>(elapsed_ms / 1000U),
                        running ? "RUN " : "IDLE",
                        is_ttl ? "TTL" : "1Vpp",
                        (app.workMode() & LOWER_MODE_CAL_OUT_EN) ? 1U : 0U,
                        is_ttl ? static_cast<unsigned>(app.interpTtl())
                               : static_cast<unsigned>(app.interp1vpp()),
                        dir_str,
                        qual_str,
                        static_cast<long long>(t.pos_nm),
                        static_cast<int>(t.pos_active),
                        static_cast<unsigned>(t.vpp_avg_mv),
                        static_cast<double>(t.phase_u16) * 360.0 / 65536.0,
                        static_cast<unsigned>(t.ttl_edge_rate_hz),
                        static_cast<unsigned>(hal.handshakes),
                        static_cast<unsigned>(tx_writes),
                        static_cast<unsigned>(tx_reads),
                        static_cast<unsigned>(hal.stc_frames),
                        static_cast<unsigned>(app.fifoCount()),
                        static_cast<unsigned>(fifo_popped),
                        (app.status() & LOWER_STATUS_FIFO_OVERFLOW) ? 1U : 0U,
                        static_cast<unsigned>(app.secAuthErrors()));
            std::fflush(stdout);
        }
    }

    CloseHandle(hCom);
    std::printf("=== HIL Session Summary: handshakes=%u writes=%u reads=%u stc=%u zero=%u authErr=%u replayErr=%u ===\n",
                static_cast<unsigned>(hal.handshakes),
                static_cast<unsigned>(tx_writes),
                static_cast<unsigned>(tx_reads),
                static_cast<unsigned>(hal.stc_frames),
                static_cast<unsigned>(hal.zero_events),
                static_cast<unsigned>(app.secAuthErrors()),
                static_cast<unsigned>(app.secReplayErrors()));
    return 0;
}
