/*
 * Object-Oriented STM32G431CBT6 Firmware Entry Point (C++17, zero heap).
 */
#include <cstring>

#include "lower_board_app.hpp"
#include "stm32_board_hal.hpp"
#include "usb_cdc.h"

#if defined(__ARMCC_VERSION)
__asm(".global __use_no_semihosting");
extern "C" {
void _sys_exit(int) {
    grating::lower::Stm32BoardHal::instance().enterSafeFaultState();
}
void _ttywrch(int) {}
}
#endif

namespace {

/** RAII critical section guard masking interrupts for ~2 us state handoffs. */
class IrqGuard {
public:
    IrqGuard() { __disable_irq(); }
    ~IrqGuard() { __enable_irq(); }
    IrqGuard(const IrqGuard &) = delete;
    IrqGuard &operator=(const IrqGuard &) = delete;
};

constexpr char kCsvHeader[] =
    "# STM32G431 1Vpp 4-Ch Raw Differential Monitor "
    "(VREF=2500mV, 14b_SE=0..16380, AFE_GAIN=3.0x, Cmds: H/S/P/R/1/2/5)\r\n"
    "seq,ms,sin_p_cnt,sin_n_cnt,cos_p_cnt,cos_n_cnt,"
    "sin_p_mv,sin_n_mv,cos_p_mv,cos_n_mv,"
    "sin_diff_adc_mv,cos_diff_adc_mv,sin_j1_mv,cos_j1_mv,"
    "sin_cm_mv,cos_cm_mv,r_adc_mv,r_pwm21_mv\r\n";

void appendChar(char *dst, size_t &pos, size_t cap, char c) {
    if (pos < cap) {
        dst[pos++] = c;
    }
}

void appendU32(char *dst, size_t &pos, size_t cap, uint32_t v) {
    char tmp[10];
    size_t n = 0U;
    do {
        tmp[n++] = static_cast<char>('0' + (v % 10U));
        v /= 10U;
    } while (v != 0U);
    while (n > 0U) {
        appendChar(dst, pos, cap, tmp[--n]);
    }
}

void appendTenths(char *dst, size_t &pos, size_t cap, int32_t tenths, bool force_sign) {
    uint32_t mag = 0U;
    if (tenths < 0) {
        appendChar(dst, pos, cap, '-');
        mag = static_cast<uint32_t>(-tenths);
    } else {
        if (force_sign) {
            appendChar(dst, pos, cap, '+');
        }
        mag = static_cast<uint32_t>(tenths);
    }
    appendU32(dst, pos, cap, mag / 10U);
    appendChar(dst, pos, cap, '.');
    appendChar(dst, pos, cap, static_cast<char>('0' + (mag % 10U)));
}

int32_t cntToPinTenthsMv(uint16_t cnt) {
    return static_cast<int32_t>((static_cast<uint32_t>(cnt) * 25000U + 8190U) / 16380U);
}

int32_t diffTenthsToJ1Tenths(int32_t diff_dmv) {
    return (diff_dmv >= 0) ? ((diff_dmv + 1) / 3) : ((diff_dmv - 1) / 3);
}

bool usbTrySend(const char *buf, size_t len) {
    if (!usb_cdc_is_configured() || (usb_cdc_tx_free() < len)) {
        return false;
    }
    return usb_cdc_write(reinterpret_cast<const uint8_t *>(buf),
                         static_cast<uint32_t>(len)) == len;
}

size_t formatRaw1VppCsvRow(char *line, size_t cap, uint32_t now_ms,
                           const grating::lower::Stm32BoardHal::Raw1VppSnapshot &snap,
                           uint16_t r_adc_mv, uint16_t r_pwm21_mv) {
    const int32_t sp_dmv = cntToPinTenthsMv(snap.sin_p);
    const int32_t sn_dmv = cntToPinTenthsMv(snap.sin_n);
    const int32_t cp_dmv = cntToPinTenthsMv(snap.cos_p);
    const int32_t cn_dmv = cntToPinTenthsMv(snap.cos_n);

    const int32_t s_diff_dmv = sp_dmv - sn_dmv;
    const int32_t c_diff_dmv = cp_dmv - cn_dmv;
    const int32_t s_j1_dmv   = diffTenthsToJ1Tenths(s_diff_dmv);
    const int32_t c_j1_dmv   = diffTenthsToJ1Tenths(c_diff_dmv);
    const int32_t s_cm_dmv   = (sp_dmv + sn_dmv + 1) / 2;
    const int32_t c_cm_dmv   = (cp_dmv + cn_dmv + 1) / 2;

    size_t pos = 0U;
    appendU32(line, pos, cap, snap.seq);              appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, now_ms);                appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, snap.sin_p);            appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, snap.sin_n);            appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, snap.cos_p);            appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, snap.cos_n);            appendChar(line, pos, cap, ',');
    appendTenths(line, pos, cap, sp_dmv, false);      appendChar(line, pos, cap, ',');
    appendTenths(line, pos, cap, sn_dmv, false);      appendChar(line, pos, cap, ',');
    appendTenths(line, pos, cap, cp_dmv, false);      appendChar(line, pos, cap, ',');
    appendTenths(line, pos, cap, cn_dmv, false);      appendChar(line, pos, cap, ',');
    appendTenths(line, pos, cap, s_diff_dmv, true);   appendChar(line, pos, cap, ',');
    appendTenths(line, pos, cap, c_diff_dmv, true);   appendChar(line, pos, cap, ',');
    appendTenths(line, pos, cap, s_j1_dmv, true);     appendChar(line, pos, cap, ',');
    appendTenths(line, pos, cap, c_j1_dmv, true);     appendChar(line, pos, cap, ',');
    appendTenths(line, pos, cap, s_cm_dmv, false);    appendChar(line, pos, cap, ',');
    appendTenths(line, pos, cap, c_cm_dmv, false);    appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, r_adc_mv);              appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, r_pwm21_mv);
    appendChar(line, pos, cap, '\r');
    appendChar(line, pos, cap, '\n');
    return pos;
}

}  // namespace

int main() {
    using grating::lower::LowerBoardApp;
    using grating::lower::StcSerialHost;
    using grating::lower::Stm32BoardHal;

    Stm32BoardHal &hal = Stm32BoardHal::instance();
    static LowerBoardApp app(hal);

    hal.initCorePeripherals();
    app.init();
    hal.attachAndStartComm(app);

    uint32_t last_tick_ms    = hal.nowMs() - 1U;
    uint32_t next_pwr_ms     = 0U;
    uint32_t usb_period_ms   = 5U; /* 200 Hz default */
    uint32_t next_usb_ms     = 0U;
    bool usb_stream_en       = true;
    bool usb_force_stream    = false;
    bool prev_dtr            = false;
    bool send_header         = false;
    bool send_one            = false;

    while (true) {
        hal.pollUsb();

        const uint32_t now = hal.nowMs();
        if (now == last_tick_ms) {
            hal.sleepUntilEvent();
            continue;
        }
        last_tick_ms = now;

        const uint8_t io_now = hal.sampleIoStatus();
        const int32_t j2_cnt_tick = hal.readTtlEncoderCount();
        bool ttl_a = false, ttl_b = false, j1_z = false, j2_z = false;
        hal.readTtlAndZeroPins(ttl_a, ttl_b, j1_z, j2_z);
        StcSerialHost::TxFrame tx_frame{};
        bool has_tx = false;
        bool ttl_active = false;
        uint32_t ttl_rate_hz = 0U;
        int32_t ttl_vel = 0;

        {
            IrqGuard lock;
            app.updateIoStatus(io_now);
            app.updateZeroLevels(j1_z, j2_z);
            app.onTtlPinSample(now, ttl_a, ttl_b);
            app.onMillisTick(now, j2_cnt_tick);
            has_tx = app.prepareStcTx(now, tx_frame);
            ttl_active = (app.workMode() & LOWER_MODE_TTL) != 0U;
            ttl_rate_hz = app.ttlEdgeRateHz();
            ttl_vel = app.ttlVelocityEdgesS();
        }

        /* Non-blocking interrupt-driven UART TX outside IrqGuard */
        if (has_tx && (tx_frame.len > 0U)) {
            hal.uartSend(tx_frame.port_j1, tx_frame.data, tx_frame.len);
        }

        /* Zero-CPU TIM3+DMA raw TTL A/B/Z waveform capture & Hilbert phase measurement */
        lower_ttl_wave_t ttl_wave{};
        if (hal.pollTtlWaveCapture(now, ttl_active, ttl_rate_hz, ttl_vel,
                                   app.hilbertEstimator(), ttl_wave)) {
            IrqGuard lock;
            app.updateTtlWave(now, ttl_wave);
        }

        /* Non-blocking 1Vpp Hilbert quadrature phase-error update (FFT runs outside IrqGuard) */
        if (!ttl_active) {
            bool run_h1 = false;
            {
                IrqGuard lock;
                run_h1 = app.popHilbert1VppIntoEstimator();
            }
            if (run_h1) {
                grating::lower::HilbertPhaseEstimator::Result hres{};
                (void)app.hilbertEstimator().computeLoaded1Vpp(hres);
                IrqGuard lock;
                app.commitHilbert1VppResult(hres);
            }
        }

        /* Sample 5V supply rail every 100 ms (4x 12-bit injected sum -> 14-bit). */
        if (static_cast<int32_t>(now - next_pwr_ms) >= 0) {
            int32_t code14 = 0;
            next_pwr_ms = now + 100U;
            if (hal.sample5vRail14Bit(code14)) {
                IrqGuard lock;
                app.updatePowerRailCode14(code14, VREF_MV, RAIL_DIV_RATIO_MILLI);
            }
        }

        /* Non-blocking USB 2.0 FS CDC 4-channel 1Vpp raw data streamer */
        uint8_t rx_buf[16];
        const uint32_t rx_n = usb_cdc_read(rx_buf, sizeof(rx_buf));
        for (uint32_t i = 0U; i < rx_n; ++i) {
            switch (static_cast<char>(rx_buf[i])) {
            case 'H': case 'h': case '?':
                send_header = true;
                break;
            case 'S': case 's':
                usb_stream_en    = true;
                usb_force_stream = true;
                send_header      = true;
                next_usb_ms      = now;
                break;
            case 'P': case 'p': case '0':
                usb_stream_en    = false;
                usb_force_stream = false;
                break;
            case 'R': case 'r':
                send_one = true;
                break;
            case '1':
                usb_period_ms = 10U; /* 100 Hz */
                next_usb_ms   = now;
                break;
            case '2':
                usb_period_ms = 5U;  /* 200 Hz */
                next_usb_ms   = now;
                break;
            case '5':
                usb_period_ms = 2U;  /* 500 Hz */
                next_usb_ms   = now;
                break;
            default:
                break;
            }
        }

        const bool dtr_now = (g_usb_stats.dtr != 0U);
        if (dtr_now && !prev_dtr) {
            usb_stream_en = true;
            send_header   = true;
            next_usb_ms   = now;
        } else if (!dtr_now && prev_dtr) {
            usb_force_stream = false;
        }
        prev_dtr = dtr_now;

        if (usb_cdc_is_configured()) {
            if (send_header) {
                if (usbTrySend(kCsvHeader, sizeof(kCsvHeader) - 1U)) {
                    send_header = false;
                }
            }
            const bool due = (static_cast<int32_t>(now - next_usb_ms) >= 0);
            const bool want_row = send_one || (usb_stream_en && (dtr_now || usb_force_stream) && due);
            if (want_row && !send_header) {
                Stm32BoardHal::Raw1VppSnapshot snap{};
                uint16_t r_adc_mv = 0U;
                uint16_t r_pwm21_mv = 0U;
                {
                    IrqGuard lock;
                    snap = hal.raw1VppSnapshot();
                    const lower_cordic_telem_t telem = app.cordicTelem();
                    r_adc_mv = static_cast<uint16_t>(
                        (static_cast<uint64_t>(telem.radius_counts) * 305176ULL + 500000ULL) /
                        1000000ULL);
                    r_pwm21_mv = telem.vpp_avg_mv;
                }
                char line[192];
                const size_t len = formatRaw1VppCsvRow(line, sizeof(line), now, snap,
                                                       r_adc_mv, r_pwm21_mv);
                if (usbTrySend(line, len)) {
                    send_one = false;
                    next_usb_ms = now + usb_period_ms;
                }
            }
        }

        hal.pollI2cWatchdog(now);
        hal.feedWatchdog();
    }
}
