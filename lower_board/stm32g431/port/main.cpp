/*
 * Object-Oriented STM32G431CBT6 Firmware Entry Point (C++17, zero heap).
 */
#include <cstring>

#include "ks_ota_protocol.h"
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
    "(VREF=2500mV, 14b_SE=0..16380, AFE_GAIN=3.0x, Cmds: H/S/P/R/1/2/5/T/A/M)\r\n"
    "seq,ms,sin_p_cnt,sin_n_cnt,cos_p_cnt,cos_n_cnt,"
    "sin_p_mv,sin_n_mv,cos_p_mv,cos_n_mv,"
    "sin_diff_adc_mv,cos_diff_adc_mv,sin_j1_mv,cos_j1_mv,"
    "sin_cm_mv,cos_cm_mv,r_adc_mv,r_pwm21_mv\r\n";

constexpr char kTtlCsvHeader[] =
    "# STM32G431 TTL & Zero Comparator Monitor "
    "(PB9=U7_Ch3 TIM4_CH4_Fall IC4F=1, Cmds: H/S/P/R/1/2/5/T/A/M)\r\n"
    "ms,en_j2,tim2_cnt,vel_hz,pa15_a,pb3_b,pb9_raw,j2_z_lvl,pb0_j1z,"
    "tim4_fall,tim4_ccr4,j2_z_cnt,j2_z_pos,enc_flags,io_stat\r\n";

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

void appendI32(char *dst, size_t &pos, size_t cap, int32_t v) {
    uint32_t mag = 0U;
    if (v < 0) {
        appendChar(dst, pos, cap, '-');
        mag = 0U - static_cast<uint32_t>(v);
    } else {
        mag = static_cast<uint32_t>(v);
    }
    appendU32(dst, pos, cap, mag);
}

void appendHexDigit(char *dst, size_t &pos, size_t cap, uint8_t nibble) {
    nibble &= 0x0FU;
    appendChar(dst, pos, cap, static_cast<char>((nibble < 10U) ? ('0' + nibble) : ('A' + nibble - 10U)));
}

void appendHex8(char *dst, size_t &pos, size_t cap, uint8_t v) {
    appendChar(dst, pos, cap, '0');
    appendChar(dst, pos, cap, 'x');
    appendHexDigit(dst, pos, cap, static_cast<uint8_t>(v >> 4));
    appendHexDigit(dst, pos, cap, v);
}

void appendHex16(char *dst, size_t &pos, size_t cap, uint16_t v) {
    appendChar(dst, pos, cap, '0');
    appendChar(dst, pos, cap, 'x');
    appendHexDigit(dst, pos, cap, static_cast<uint8_t>(v >> 12));
    appendHexDigit(dst, pos, cap, static_cast<uint8_t>(v >> 8));
    appendHexDigit(dst, pos, cap, static_cast<uint8_t>(v >> 4));
    appendHexDigit(dst, pos, cap, static_cast<uint8_t>(v));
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

size_t formatTtlDiagCsvRow(char *line, size_t cap, uint32_t now_ms,
                           int32_t tim2_cnt, int32_t vel_hz, uint8_t io_stat,
                           const grating::lower::Stm32BoardHal::TtlZeroDiagSnapshot &zdiag,
                           const lower_encoder_t &enc) {
    const uint32_t en_j2    = ((zdiag.head_pwr & LOWER_HEAD_PWR_J2) != 0U) ? 1U : 0U;
    const uint32_t j2_z_lvl = ((enc.flags & LOWER_ENC_FLAG_J2_Z_LEVEL) != 0U) ? 1U : 0U;
    size_t pos = 0U;
    appendU32(line, pos, cap, now_ms);                appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, en_j2);                 appendChar(line, pos, cap, ',');
    appendI32(line, pos, cap, tim2_cnt);              appendChar(line, pos, cap, ',');
    appendI32(line, pos, cap, vel_hz);                appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, zdiag.pa15_raw);        appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, zdiag.pb3_raw);         appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, zdiag.pb9_raw);         appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, j2_z_lvl);              appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, zdiag.pb0_raw);         appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, zdiag.tim4_fall_cnt);   appendChar(line, pos, cap, ',');
    appendHex16(line, pos, cap, zdiag.tim4_ccr4);     appendChar(line, pos, cap, ',');
    appendU32(line, pos, cap, enc.j2_index_count);    appendChar(line, pos, cap, ',');
    appendI32(line, pos, cap, enc.j2_index_pos);      appendChar(line, pos, cap, ',');
    appendHex8(line, pos, cap, enc.flags);            appendChar(line, pos, cap, ',');
    appendHex8(line, pos, cap, io_stat);
    appendChar(line, pos, cap, '\r');
    appendChar(line, pos, cap, '\n');
    return pos;
}

void usbSendOtaResp(uint8_t cmd, uint16_t seq, const uint8_t *payload, uint16_t len) {
    uint8_t tx[32];
    if (static_cast<size_t>(len) + 11U > sizeof(tx)) {
        return;
    }
    tx[0] = KS_OTA_SYNC0;
    tx[1] = KS_OTA_SYNC1;
    tx[2] = static_cast<uint8_t>(cmd | KS_OTA_RESP_FLAG);
    ks_wr_u16_le(&tx[3], seq);
    ks_wr_u16_le(&tx[5], len);
    if (len > 0U) {
        std::memcpy(&tx[7], payload, len);
    }
    const uint32_t crc = ks_crc32(&tx[2], static_cast<size_t>(len) + 5U);
    ks_wr_u32_le(&tx[7U + len], crc);

    const uint32_t total = static_cast<uint32_t>(len) + 11U;
    uint32_t sent = 0U;
    const uint32_t start = HAL_GetTick();
    while ((sent < total) && (static_cast<uint32_t>(HAL_GetTick() - start) < 120U)) {
        sent += usb_cdc_write(&tx[sent], total - sent);
        usb_cdc_poll();
    }
}

void appWriteBkpBootMagic(uint32_t magic) {
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;
    PWR->CR1 |= PWR_CR1_DBP;
    while ((PWR->CR1 & PWR_CR1_DBP) == 0U) {
    }
    RCC->APB1ENR1 |= RCC_APB1ENR1_RTCAPBEN;
    (void)RCC->APB1ENR1;
    TAMP->BKP0R = magic;
}

void appUsbReboot(void) {
    const uint32_t t0 = HAL_GetTick();
    while (static_cast<uint32_t>(HAL_GetTick() - t0) < 60U) {
        usb_cdc_poll();
    }
    USB->BCDR &= ~USB_BCDR_DPPU;
    const uint32_t t1 = HAL_GetTick();
    while (static_cast<uint32_t>(HAL_GetTick() - t1) < 25U) {
    }
    NVIC_SystemReset();
}

}  // namespace

int main() {
    using grating::lower::LowerBoardApp;
    using grating::lower::StcSerialHost;
    using grating::lower::Stm32BoardHal;

    SCB->VTOR = KS_APP_BASE;
    __DSB();
    __ISB();
    __enable_irq();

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
    uint8_t usb_csv_mode     = 0U; /* 0=AUTO, 1=FORCE_1VPP, 2=FORCE_TTL */
    bool last_usb_is_ttl     = false;
    uint32_t last_usb_tim4   = 0U;
    uint16_t last_usb_zcnt   = 0U;

    /* Compact binary OTA frame parser coexisting with ASCII CSV commands */
    enum OtaParseState : uint8_t {
        OTA_SYNC0 = 0U,
        OTA_SYNC1,
        OTA_HDR,
        OTA_PAYLOAD,
        OTA_CRC
    };
    OtaParseState ota_st     = OTA_SYNC0;
    uint8_t ota_hdr[5]{};
    uint8_t ota_pl[48]{};
    uint8_t ota_crc_buf[4]{};
    uint16_t ota_idx         = 0U;
    uint8_t ota_cmd          = 0U;
    uint16_t ota_seq         = 0U;
    uint16_t ota_plen        = 0U;
    uint32_t ota_last_rx_ms  = 0U;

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
        static lower_ttl_wave_t ttl_wave{};
        static char usb_line[192];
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
        if (static_cast<int32_t>(next_pwr_ms - now) > 500) {
            next_pwr_ms = now;
        }
        if (static_cast<int32_t>(now - next_pwr_ms) >= 0) {
            int32_t code14 = 0;
            next_pwr_ms = now + 100U;
            if (hal.sample5vRail14Bit(code14)) {
                IrqGuard lock;
                app.updatePowerRailCode14(code14, VREF_MV, RAIL_DIV_RATIO_MILLI);
            }
        }

        /* Non-blocking USB 2.0 FS CDC parser: binary KS OTA frames + ASCII CSV commands */
        if ((ota_st != OTA_SYNC0) && (static_cast<uint32_t>(now - ota_last_rx_ms) > 500U)) {
            ota_st = OTA_SYNC0;
        }
        uint8_t rx_buf[16];
        const uint32_t rx_n = usb_cdc_read(rx_buf, sizeof(rx_buf));
        for (uint32_t i = 0U; i < rx_n; ++i) {
            const uint8_t b = rx_buf[i];
            if (ota_st != OTA_SYNC0) {
                ota_last_rx_ms = now;
                switch (ota_st) {
                case OTA_SYNC1:
                    if (b == KS_OTA_SYNC1) {
                        usb_stream_en    = false;
                        usb_force_stream = false;
                        send_header      = false;
                        send_one         = false;
                        ota_st           = OTA_HDR;
                        ota_idx          = 0U;
                    } else if (b != KS_OTA_SYNC0) {
                        ota_st = OTA_SYNC0;
                    }
                    break;
                case OTA_HDR:
                    ota_hdr[ota_idx++] = b;
                    if (ota_idx >= sizeof(ota_hdr)) {
                        ota_cmd  = ota_hdr[0];
                        ota_seq  = ks_rd_u16_le(&ota_hdr[1]);
                        ota_plen = ks_rd_u16_le(&ota_hdr[3]);
                        if (ota_plen > sizeof(ota_pl)) {
                            ota_st = OTA_SYNC0;
                        } else if (ota_plen == 0U) {
                            ota_st  = OTA_CRC;
                            ota_idx = 0U;
                        } else {
                            ota_st  = OTA_PAYLOAD;
                            ota_idx = 0U;
                        }
                    }
                    break;
                case OTA_PAYLOAD:
                    ota_pl[ota_idx++] = b;
                    if (ota_idx >= ota_plen) {
                        ota_st  = OTA_CRC;
                        ota_idx = 0U;
                    }
                    break;
                case OTA_CRC:
                    ota_crc_buf[ota_idx++] = b;
                    if (ota_idx >= sizeof(ota_crc_buf)) {
                        uint32_t crc = ks_crc32_update(0xFFFFFFFFU, ota_hdr, sizeof(ota_hdr));
                        if (ota_plen > 0U) {
                            crc = ks_crc32_update(crc, ota_pl, ota_plen);
                        }
                        crc = ~crc;
                        const uint32_t got = ks_rd_u32_le(ota_crc_buf);
                        ota_st = OTA_SYNC0;
                        if (crc != got) {
                            const uint8_t st = KS_ST_ERR_CRC;
                            usbSendOtaResp(ota_cmd, ota_seq, &st, 1U);
                        } else if (ota_cmd == KS_CMD_PING) {
                            uint8_t resp[9];
                            resp[0] = KS_ST_OK;
                            resp[1] = KS_MODE_APP;
                            resp[2] = LowerBoardApp::kFwVersion;
                            resp[3] = 0U;
                            resp[4] = 0U;
                            ks_wr_u16_le(&resp[5], KS_OTA_MAX_CHUNK);
                            ks_wr_u16_le(&resp[7], static_cast<uint16_t>(KS_APP_MAX_SIZE / 1024U));
                            usbSendOtaResp(ota_cmd, ota_seq, resp, sizeof(resp));
                        } else if (ota_cmd == KS_CMD_STM_ENTER_BL) {
                            {
                                IrqGuard lock;
                                hal.setHeadPower(0U);
                                hal.setAcquisition(false, 19U);
                            }
                            appWriteBkpBootMagic(KS_BKP_BOOT_MAGIC);
                            const uint8_t st = KS_ST_OK;
                            usbSendOtaResp(ota_cmd, ota_seq, &st, 1U);
                            appUsbReboot();
                        } else if (ota_cmd == KS_CMD_STM_REBOOT) {
                            {
                                IrqGuard lock;
                                hal.setHeadPower(0U);
                                hal.setAcquisition(false, 19U);
                            }
                            appWriteBkpBootMagic(0U);
                            const uint8_t st = KS_ST_OK;
                            usbSendOtaResp(ota_cmd, ota_seq, &st, 1U);
                            appUsbReboot();
                        } else {
                            const uint8_t st = KS_ST_ERR_UNSUP;
                            usbSendOtaResp(ota_cmd, ota_seq, &st, 1U);
                        }
                    }
                    break;
                default:
                    ota_st = OTA_SYNC0;
                    break;
                }
                continue;
            }
            if (b == KS_OTA_SYNC0) {
                ota_st         = OTA_SYNC1;
                ota_last_rx_ms = now;
                continue;
            }
            switch (static_cast<char>(b)) {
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
            case 'T': case 't':
                usb_csv_mode     = 2U;
                usb_stream_en    = true;
                usb_force_stream = true;
                send_header      = true;
                next_usb_ms      = now;
                break;
            case 'A': case 'a':
                usb_csv_mode     = 1U;
                usb_stream_en    = true;
                usb_force_stream = true;
                send_header      = true;
                next_usb_ms      = now;
                break;
            case 'M': case 'm':
                usb_csv_mode = 0U;
                send_header  = true;
                next_usb_ms  = now;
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

        const bool use_ttl = (usb_csv_mode == 2U) ? true
                                                  : ((usb_csv_mode == 1U) ? false : ttl_active);
        if (use_ttl != last_usb_is_ttl) {
            last_usb_is_ttl = use_ttl;
            send_header     = true;
        }

        if (usb_cdc_is_configured()) {
            if (send_header) {
                const char *hdr = use_ttl ? kTtlCsvHeader : kCsvHeader;
                const size_t hlen = use_ttl ? (sizeof(kTtlCsvHeader) - 1U)
                                            : (sizeof(kCsvHeader) - 1U);
                if (usbTrySend(hdr, hlen)) {
                    send_header = false;
                }
            }
            const bool due = (static_cast<int32_t>(now - next_usb_ms) >= 0);
            if (use_ttl) {
                Stm32BoardHal::TtlZeroDiagSnapshot zdiag{};
                lower_encoder_t enc{};
                {
                    IrqGuard lock;
                    zdiag = hal.ttlZeroDiagSnapshot();
                    enc   = app.encoder();
                }
                const bool z_edge_changed = (zdiag.tim4_fall_cnt != last_usb_tim4) ||
                                            (enc.j2_index_count != last_usb_zcnt);
                const bool want_row = send_one ||
                                      (usb_stream_en && (dtr_now || usb_force_stream) &&
                                       (due || z_edge_changed));
                if (want_row && !send_header) {
                    const size_t len = formatTtlDiagCsvRow(usb_line, sizeof(usb_line), now,
                                                           j2_cnt_tick, ttl_vel, io_now,
                                                           zdiag, enc);
                    if (usbTrySend(usb_line, len)) {
                        send_one       = false;
                        last_usb_tim4  = zdiag.tim4_fall_cnt;
                        last_usb_zcnt  = enc.j2_index_count;
                        if (due || !z_edge_changed) {
                            next_usb_ms = now + usb_period_ms;
                        }
                    }
                }
            } else {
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
                    const size_t len = formatRaw1VppCsvRow(usb_line, sizeof(usb_line), now, snap,
                                                           r_adc_mv, r_pwm21_mv);
                    if (usbTrySend(usb_line, len)) {
                        send_one = false;
                        next_usb_ms = now + usb_period_ms;
                    }
                }
            }
        }

        hal.pollI2cWatchdog(now);
        hal.feedWatchdog();
    }
}
