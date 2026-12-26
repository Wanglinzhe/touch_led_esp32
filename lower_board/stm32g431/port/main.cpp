/*
 * Object-Oriented STM32G431CBT6 Firmware Entry Point (C++17, zero heap).
 */
#include <cstring>

#include "ks_fw_verify.h"
#include "ks_ota_protocol.h"
#include "ks_sign_pubkey.h"
#include "lower_board_app.hpp"
#include "lower_link_crypto.h"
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

constexpr uint8_t kUsbMasterKey[LOWER_SEC_KEY_LEN] = KS_USB_MASTER_KEY_INIT;
uint32_t g_app_rng_state = 0U;

void appRngInit(void) {
    RCC->AHB2ENR |= RCC_AHB2ENR_RNGEN;
    (void)RCC->AHB2ENR;
    RNG->CR |= RNG_CR_RNGEN;
}

uint32_t appRngNextSalt(uint32_t now_ms) {
    for (uint32_t i = 0U; i < 40000U; ++i) {
        const uint32_t sr = RNG->SR;
        if ((sr & (RNG_SR_SECS | RNG_SR_CECS)) != 0U) {
            RNG->SR &= ~(RNG_SR_SEIS | RNG_SR_CEIS);
            RNG->CR &= ~RNG_CR_RNGEN;
            RNG->CR |= RNG_CR_RNGEN;
            continue;
        }
        if ((sr & RNG_SR_DRDY) != 0U) {
            const uint32_t v = RNG->DR;
            if (v != 0U) {
                return v;
            }
        }
    }
    if (g_app_rng_state == 0U) {
        const uint32_t *uid = reinterpret_cast<const uint32_t *>(0x1FFF7590U);
        g_app_rng_state = uid[0] ^ uid[1] ^ uid[2] ^ 0x5A5AA5A5U;
    }
    uint32_t x = g_app_rng_state ^ now_ms ^ (SysTick->VAL << 11U);
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    g_app_rng_state = (x != 0U) ? x : 1U;
    return g_app_rng_state;
}

void usbSendOtaResp(uint8_t cmd, uint16_t seq, const uint8_t *payload, uint16_t len) {
    uint8_t tx[64];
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

void usbSendSecResp(const lower_sec_session_t &sess, uint16_t frame_seq, uint32_t sec_seq,
                    uint8_t inner_cmd, const uint8_t *payload, uint16_t len) {
    uint8_t tx[448];
    if (!sess.established ||
        (static_cast<size_t>(len) + 1U + KS_USB_ENV_OVERHEAD + 11U > sizeof(tx))) {
        return;
    }
    const uint16_t inner_len = static_cast<uint16_t>(len + 1U);
    const uint16_t outer_len = static_cast<uint16_t>(inner_len + KS_USB_ENV_OVERHEAD);
    const uint8_t outer_cmd = static_cast<uint8_t>(KS_CMD_SEC_ENVELOPE | KS_OTA_RESP_FLAG);

    tx[11] = static_cast<uint8_t>(inner_cmd | KS_OTA_RESP_FLAG);
    if (len > 0U) {
        std::memcpy(&tx[12], payload, len);
    }

    uint8_t aad[9];
    aad[0] = outer_cmd;
    ks_wr_u16_le(&aad[1], frame_seq);
    ks_wr_u16_le(&aad[3], inner_len);
    ks_wr_u32_le(&aad[5], sec_seq);

    uint8_t nonce[LOWER_SEC_NONCE_LEN];
    ks_wr_u32_le(&nonce[0], KS_USB_DIR_DEV_TO_PC);
    ks_wr_u32_le(&nonce[4], sess.session_salt);
    ks_wr_u32_le(&nonce[8], sec_seq);

    tx[0] = KS_OTA_SYNC0;
    tx[1] = KS_OTA_SYNC1;
    tx[2] = outer_cmd;
    ks_wr_u16_le(&tx[3], frame_seq);
    ks_wr_u16_le(&tx[5], outer_len);
    ks_wr_u32_le(&tx[7], sec_seq);

    lower_chacha20_poly1305_encrypt(sess.session_key, nonce,
                                    aad, sizeof(aad),
                                    &tx[11], inner_len,
                                    &tx[11],
                                    &tx[11U + inner_len]);

    const uint32_t crc = ks_crc32(&tx[2], static_cast<size_t>(outer_len) + 5U);
    ks_wr_u32_le(&tx[7U + outer_len], crc);

    const uint32_t total = static_cast<uint32_t>(outer_len) + 11U;
    uint32_t sent = 0U;
    const uint32_t start = HAL_GetTick();
    while ((sent < total) && (static_cast<uint32_t>(HAL_GetTick() - start) < 120U)) {
        sent += usb_cdc_write(&tx[sent], total - sent);
        usb_cdc_poll();
    }
}

void usbSendSecStatus(const lower_sec_session_t &sess, uint16_t frame_seq, uint32_t sec_seq,
                      uint8_t inner_cmd, uint8_t st) {
    usbSendSecResp(sess, frame_seq, sec_seq, inner_cmd, &st, 1U);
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

bool appVerifyBootIntegrity(uint32_t &out_size, uint32_t &out_crc) {
    out_size = 0U;
    out_crc  = 0U;
    const auto *m = reinterpret_cast<const ks_app_meta_t *>(KS_META_BASE);
    if ((m->magic != KS_META_MAGIC) || (m->app_size == 0U) || (m->app_size > KS_APP_MAX_SIZE)) {
        return false;
    }
    if (ks_crc32(reinterpret_cast<const uint8_t *>(m), 28U) != m->meta_crc32) {
        return false;
    }
    out_size = m->app_size;
    out_crc  = m->app_crc32;
    return ks_verify_kssg_image(reinterpret_cast<const uint8_t *>(KS_APP_BASE),
                                m->app_size,
                                KS_KSSG_TARGET_STM32,
                                k_ks_sign_pubkey_xy,
                                nullptr);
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
    hal.feedWatchdog();
    uint32_t sweep_total = 0U;
    uint32_t sweep_expected_crc = 0U;
    bool app_integrity_ok = appVerifyBootIntegrity(sweep_total, sweep_expected_crc);
    hal.feedWatchdog();
    uint32_t sweep_off = 0U;
    uint32_t sweep_crc = 0xFFFFFFFFU;
    appRngInit();
    app.init();
    if (!app_integrity_ok) {
        hal.setHeadPower(0U);
        hal.setAcquisition(false, 19U);
    }
    hal.attachAndStartComm(app);

    uint32_t last_tick_ms    = hal.nowMs() - 1U;
    uint32_t next_pwr_ms     = 0U;
    uint32_t usb_period_ms   = 5U; /* 200 Hz default */
    uint32_t next_usb_ms     = 0U;
    /* Strictly encrypted USB host link: disable plaintext CSV streaming */
    bool usb_stream_en       = false;
    bool usb_force_stream    = false;
    bool prev_dtr            = false;
    bool send_header         = false;
    bool send_one            = false;
    uint8_t usb_csv_mode     = 0U; /* 0=AUTO, 1=FORCE_1VPP, 2=FORCE_TTL */
    bool last_usb_is_ttl     = false;
    uint32_t last_usb_tim4   = 0U;
    uint16_t last_usb_zcnt   = 0U;

    /* Compact binary encrypted OTA frame parser */
    enum OtaParseState : uint8_t {
        OTA_SYNC0 = 0U,
        OTA_SYNC1,
        OTA_HDR,
        OTA_PAYLOAD,
        OTA_CRC
    };
    OtaParseState ota_st     = OTA_SYNC0;
    uint8_t ota_hdr[5]{};
    static uint8_t ota_pl[KS_OTA_MAX_PAYLOAD];
    uint8_t ota_crc_buf[4]{};
    uint16_t ota_idx         = 0U;
    uint8_t ota_cmd          = 0U;
    uint16_t ota_seq         = 0U;
    uint16_t ota_plen        = 0U;
    uint32_t ota_last_rx_ms  = 0U;

    static lower_sec_session_t usb_sec_sess{};
    uint32_t usb_sec_rx_seq  = 0U;
    uint32_t pc_fifo_cursor  = 0U;

    /* Non-blocking waiter for ESP32 OTA commands bridged over I2C */
    uint8_t  esp_wait_cmd     = 0U;
    uint16_t esp_wait_seq     = 0U;
    uint32_t esp_wait_sec_seq = 0U;
    uint16_t esp_wait_chk     = 0U;
    uint32_t esp_wait_dl_ms   = 0U;

    while (true) {
        hal.pollUsb();

        const uint32_t now = hal.nowMs();

        /* Drain USB 2.0 CDC RX & service pending ESP32 OTA waiters with sub-ms latency */
        if ((ota_st != OTA_SYNC0) && (static_cast<uint32_t>(now - ota_last_rx_ms) > 500U)) {
            ota_st = OTA_SYNC0;
        }
        static uint8_t usb_rx_chunk[64];
        uint32_t fast_rx_n = 0U;
        while ((fast_rx_n = usb_cdc_read(usb_rx_chunk, sizeof(usb_rx_chunk))) > 0U) {
            for (uint32_t i = 0U; i < fast_rx_n; ++i) {
                const uint8_t b = usb_rx_chunk[i];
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
                            } else if (ota_cmd == KS_CMD_SEC_HELLO) {
                                const uint32_t salt = appRngNextSalt(now);
                                lower_sec_derive_session(&usb_sec_sess, kUsbMasterKey, salt);
                                usb_sec_rx_seq = 0U;
                                esp_wait_cmd = 0U;
                                {
                                    IrqGuard lock;
                                    pc_fifo_cursor = app.fifoHeadIndex();
                                }

                                uint8_t resp[KS_USB_HELLO_RESP_LEN];
                                resp[0] = KS_ST_OK;
                                resp[1] = KS_MODE_APP;
                                resp[2] = LowerBoardApp::kFwVersion;
                                resp[3] = KS_USB_SEC_VER;
                                ks_wr_u32_le(&resp[4], salt);

                                uint8_t nonce[LOWER_SEC_NONCE_LEN];
                                ks_wr_u32_le(&nonce[0], KS_USB_DIR_HELLO);
                                ks_wr_u32_le(&nonce[4], salt);
                                ks_wr_u32_le(&nonce[8],
                                             (static_cast<uint32_t>(KS_MODE_APP) << 8U) |
                                                 LowerBoardApp::kFwVersion);
                                lower_chacha20_poly1305_encrypt(kUsbMasterKey, nonce,
                                                                resp, 8U, nullptr, 0U,
                                                                nullptr, &resp[8]);
                                usbSendOtaResp(ota_cmd, ota_seq, resp, sizeof(resp));
                            } else if (ota_cmd == KS_CMD_SEC_ENVELOPE) {
                                if (!usb_sec_sess.established ||
                                    (ota_plen < (KS_USB_ENV_OVERHEAD + 1U))) {
                                    const uint8_t st = KS_ST_ERR_AUTH;
                                    usbSendOtaResp(ota_cmd, ota_seq, &st, 1U);
                                } else {
                                    const uint32_t sec_seq = ks_rd_u32_le(&ota_pl[0]);
                                    const uint16_t inner_len =
                                        static_cast<uint16_t>(ota_plen - KS_USB_ENV_OVERHEAD);
                                    uint8_t aad[9];
                                    aad[0] = KS_CMD_SEC_ENVELOPE;
                                    ks_wr_u16_le(&aad[1], ota_seq);
                                    ks_wr_u16_le(&aad[3], inner_len);
                                    ks_wr_u32_le(&aad[5], sec_seq);

                                    uint8_t nonce[LOWER_SEC_NONCE_LEN];
                                    ks_wr_u32_le(&nonce[0], KS_USB_DIR_PC_TO_DEV);
                                    ks_wr_u32_le(&nonce[4], usb_sec_sess.session_salt);
                                    ks_wr_u32_le(&nonce[8], sec_seq);

                                    if ((sec_seq <= usb_sec_rx_seq) ||
                                        !lower_chacha20_poly1305_decrypt(
                                            usb_sec_sess.session_key, nonce,
                                            aad, sizeof(aad),
                                            &ota_pl[4], inner_len,
                                            &ota_pl[4U + inner_len],
                                            &ota_pl[4])) {
                                        const uint8_t st = KS_ST_ERR_AUTH;
                                        usbSendOtaResp(ota_cmd, ota_seq, &st, 1U);
                                    } else {
                                        usb_sec_rx_seq = sec_seq;
                                        const uint8_t icmd = ota_pl[4];
                                        const uint8_t *ipl = &ota_pl[5];
                                        const uint16_t iplen = static_cast<uint16_t>(inner_len - 1U);

                                        if (icmd == KS_CMD_PING) {
                                            uint8_t stm_st = 0U, esp_st = 0U, esp_err = 0U,
                                                    esp_ver = 0U, part_idx = 0U;
                                            uint16_t ack_seq = 0U;
                                            bool esp_online = false;
                                            {
                                                IrqGuard lock;
                                                app.getEspOtaStatus(stm_st, esp_st, esp_err, ack_seq,
                                                                    esp_ver, part_idx, esp_online, now);
                                            }
                                            uint8_t resp[9];
                                            resp[0] = KS_ST_OK;
                                            resp[1] = KS_MODE_APP;
                                            resp[2] = LowerBoardApp::kFwVersion;
                                            resp[3] = esp_online ? 1U : 0U;
                                            resp[4] = esp_ver;
                                            ks_wr_u16_le(&resp[5], KS_OTA_MAX_CHUNK);
                                            ks_wr_u16_le(&resp[7],
                                                         static_cast<uint16_t>(KS_APP_MAX_SIZE / 1024U));
                                            usbSendSecResp(usb_sec_sess, ota_seq, sec_seq,
                                                           icmd, resp, sizeof(resp));
                                        } else if (icmd == KS_CMD_STM_ENTER_BL) {
                                            {
                                                IrqGuard lock;
                                                hal.setHeadPower(0U);
                                                hal.setAcquisition(false, 19U);
                                            }
                                            appWriteBkpBootMagic(KS_BKP_BOOT_MAGIC);
                                            usbSendSecStatus(usb_sec_sess, ota_seq, sec_seq,
                                                             icmd, KS_ST_OK);
                                            appUsbReboot();
                                        } else if (icmd == KS_CMD_STM_REBOOT) {
                                            {
                                                IrqGuard lock;
                                                hal.setHeadPower(0U);
                                                hal.setAcquisition(false, 19U);
                                            }
                                            appWriteBkpBootMagic(0U);
                                            usbSendSecStatus(usb_sec_sess, ota_seq, sec_seq,
                                                             icmd, KS_ST_OK);
                                            appUsbReboot();
                                        } else if (!app_integrity_ok) {
                                            usbSendSecStatus(usb_sec_sess, ota_seq, sec_seq,
                                                             icmd, KS_ST_ERR_AUTH);
                                        } else if (icmd == KS_CMD_ESP_BEGIN) {
                                            if (iplen != 37U) {
                                                usbSendSecStatus(usb_sec_sess, ota_seq, sec_seq,
                                                                 icmd, KS_ST_ERR_PARAM);
                                            } else {
                                                const uint32_t total_sz = ks_rd_u32_le(&ipl[0]);
                                                const uint8_t flags = ipl[4];
                                                bool ok = false;
                                                {
                                                    IrqGuard lock;
                                                    ok = app.espOtaBegin(total_sz, flags, &ipl[5]);
                                                }
                                                if (!ok) {
                                                    usbSendSecStatus(usb_sec_sess, ota_seq, sec_seq,
                                                                     icmd, KS_ST_ERR_PARAM);
                                                } else {
                                                    esp_wait_cmd     = KS_CMD_ESP_BEGIN;
                                                    esp_wait_seq     = ota_seq;
                                                    esp_wait_sec_seq = sec_seq;
                                                    esp_wait_chk     = 0U;
                                                    esp_wait_dl_ms   = now + 8000U;
                                                }
                                            }
                                        } else if (icmd == KS_CMD_ESP_CHUNK) {
                                            if ((iplen <= 2U) ||
                                                (iplen > (2U + LOWER_ESP_OTA_CHUNK_MAX))) {
                                                usbSendSecStatus(usb_sec_sess, ota_seq, sec_seq,
                                                                 icmd, KS_ST_ERR_PARAM);
                                            } else {
                                                const uint16_t cseq = ks_rd_u16_le(&ipl[0]);
                                                const uint16_t clen = static_cast<uint16_t>(iplen - 2U);
                                                const uint32_t ccrc = ks_crc32(&ipl[2], clen);
                                                bool ok = false;
                                                {
                                                    IrqGuard lock;
                                                    ok = app.espOtaStageChunk(cseq, &ipl[2], clen, ccrc);
                                                }
                                                if (!ok) {
                                                    usbSendSecStatus(usb_sec_sess, ota_seq, sec_seq,
                                                                     icmd, KS_ST_ERR_STATE);
                                                } else {
                                                    esp_wait_cmd     = KS_CMD_ESP_CHUNK;
                                                    esp_wait_seq     = ota_seq;
                                                    esp_wait_sec_seq = sec_seq;
                                                    esp_wait_chk     = cseq;
                                                    esp_wait_dl_ms   = now + 4000U;
                                                }
                                            }
                                        } else if (icmd == KS_CMD_ESP_COMMIT) {
                                            bool ok = false;
                                            {
                                                IrqGuard lock;
                                                ok = app.espOtaFinish();
                                            }
                                            if (!ok) {
                                                usbSendSecStatus(usb_sec_sess, ota_seq, sec_seq,
                                                                 icmd, KS_ST_ERR_STATE);
                                            } else {
                                                esp_wait_cmd     = KS_CMD_ESP_COMMIT;
                                                esp_wait_seq     = ota_seq;
                                                esp_wait_sec_seq = sec_seq;
                                                esp_wait_chk     = 0U;
                                                esp_wait_dl_ms   = now + 8000U;
                                            }
                                        } else if (icmd == KS_CMD_ESP_ABORT) {
                                            {
                                                IrqGuard lock;
                                                app.espOtaAbort();
                                            }
                                            esp_wait_cmd = 0U;
                                            usbSendSecStatus(usb_sec_sess, ota_seq, sec_seq,
                                                             icmd, KS_ST_OK);
                                        } else if (icmd == KS_CMD_ESP_STATUS) {
                                            uint8_t stm_st = 0U, esp_st = 0U, esp_err = 0U,
                                                    esp_ver = 0U, part_idx = 0U;
                                            uint16_t ack_seq = 0U;
                                            bool esp_online = false;
                                            {
                                                IrqGuard lock;
                                                app.getEspOtaStatus(stm_st, esp_st, esp_err, ack_seq,
                                                                    esp_ver, part_idx, esp_online, now);
                                            }
                                            uint8_t resp[8];
                                            resp[0] = KS_ST_OK;
                                            resp[1] = stm_st;
                                            resp[2] = esp_st;
                                            resp[3] = esp_err;
                                            ks_wr_u16_le(&resp[4], ack_seq);
                                            resp[6] = esp_ver;
                                            resp[7] = part_idx;
                                            usbSendSecResp(usb_sec_sess, ota_seq, sec_seq,
                                                           icmd, resp, sizeof(resp));
                                        } else if (icmd == KS_CMD_LIVE_SNAPSHOT) {
                                            uint8_t snap[160];
                                            size_t slen = 0U;
                                            {
                                                IrqGuard lock;
                                                slen = app.pcBuildLiveSnapshot(snap, sizeof(snap), now);
                                            }
                                            usbSendSecResp(usb_sec_sess, ota_seq, sec_seq,
                                                           icmd, snap, static_cast<uint16_t>(slen));
                                        } else if (icmd == KS_CMD_LIVE_POINTS) {
                                            uint8_t pts[392];
                                            size_t plen_out = 0U;
                                            {
                                                IrqGuard lock;
                                                plen_out = app.pcPeekPoints(pc_fifo_cursor, pts, sizeof(pts), 48U);
                                            }
                                            usbSendSecResp(usb_sec_sess, ota_seq, sec_seq,
                                                           icmd, pts, static_cast<uint16_t>(plen_out));
                                        } else if (icmd == KS_CMD_UI_CONTROL) {
                                            if (iplen < 8U) {
                                                usbSendSecStatus(usb_sec_sess, ota_seq, sec_seq,
                                                                 icmd, KS_ST_ERR_PARAM);
                                            } else {
                                                const uint8_t ckind = ipl[0];
                                                const uint8_t wm = ipl[1];
                                                const uint16_t n1 = ks_rd_u16_le(&ipl[2]);
                                                const uint16_t nt = ks_rd_u16_le(&ipl[4]);
                                                const uint16_t pm = ks_rd_u16_le(&ipl[6]);
                                                const uint8_t lang_opt = (iplen >= 9U) ? ipl[8] : 0U;
                                                uint16_t out_seq = 0U;
                                                uint8_t out_flags = 0U, out_pwr = 0U, out_ctrl = 0U;
                                                bool ok = false;
                                                {
                                                    IrqGuard lock;
                                                    ok = app.pcApplyUiControl(ckind, wm, n1, nt, pm,
                                                                              lang_opt,
                                                                              out_seq, out_flags,
                                                                              out_pwr, out_ctrl);
                                                    if (ok && (ckind == KS_UI_CMD_START_ACQ)) {
                                                        pc_fifo_cursor = app.fifoHeadIndex();
                                                    }
                                                }
                                                if (!ok) {
                                                    usbSendSecStatus(usb_sec_sess, ota_seq, sec_seq,
                                                                     icmd, KS_ST_ERR_STATE);
                                                } else {
                                                    uint8_t resp[6];
                                                    resp[0] = KS_ST_OK;
                                                    ks_wr_u16_le(&resp[1], out_seq);
                                                    resp[3] = out_flags;
                                                    resp[4] = out_pwr;
                                                    resp[5] = out_ctrl;
                                                    usbSendSecResp(usb_sec_sess, ota_seq, sec_seq,
                                                                   icmd, resp, sizeof(resp));
                                                }
                                            }
                                        } else if (icmd == KS_CMD_STC_P2) {
                                            if (iplen < 2U) {
                                                usbSendSecStatus(usb_sec_sess, ota_seq, sec_seq,
                                                                 icmd, KS_ST_ERR_PARAM);
                                            } else {
                                                uint8_t resp[7];
                                                {
                                                    IrqGuard lock;
                                                    app.pcHandleStcP2(ipl[0], ipl[1], resp);
                                                }
                                                usbSendSecResp(usb_sec_sess, ota_seq, sec_seq,
                                                               icmd, resp, sizeof(resp));
                                            }
                                        } else {
                                            usbSendSecStatus(usb_sec_sess, ota_seq, sec_seq,
                                                             icmd, KS_ST_ERR_UNSUP);
                                        }
                                    }
                                }
                            } else {
                                const uint8_t st = KS_ST_ERR_AUTH;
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
                /* Plaintext ASCII CSV commands disabled to enforce encrypted USB link */
                (void)b;
            }
        }

        if (esp_wait_cmd != 0U) {
            uint8_t stm_st = 0U, esp_st = 0U, esp_err = 0U, esp_ver = 0U, part_idx = 0U;
            uint16_t ack_seq = 0U;
            bool esp_online = false;
            {
                IrqGuard lock;
                app.getEspOtaStatus(stm_st, esp_st, esp_err, ack_seq,
                                    esp_ver, part_idx, esp_online, now);
            }
            if (esp_st == LOWER_ESP_OTA_ESP_ERROR) {
                uint8_t resp[2] = { KS_ST_ERR_VERIFY, esp_err };
                usbSendSecResp(usb_sec_sess, esp_wait_seq, esp_wait_sec_seq,
                               esp_wait_cmd, resp, sizeof(resp));
                {
                    IrqGuard lock;
                    app.espOtaAbort();
                }
                esp_wait_cmd = 0U;
            } else if ((esp_wait_cmd == KS_CMD_ESP_BEGIN) &&
                       (esp_st == LOWER_ESP_OTA_ESP_READY)) {
                uint8_t resp[2] = { KS_ST_OK, esp_err };
                usbSendSecResp(usb_sec_sess, esp_wait_seq, esp_wait_sec_seq,
                               esp_wait_cmd, resp, sizeof(resp));
                esp_wait_cmd = 0U;
            } else if ((esp_wait_cmd == KS_CMD_ESP_CHUNK) &&
                       (esp_st == LOWER_ESP_OTA_ESP_CHUNK_OK) &&
                       (ack_seq == esp_wait_chk)) {
                uint8_t resp[3];
                resp[0] = KS_ST_OK;
                ks_wr_u16_le(&resp[1], ack_seq);
                usbSendSecResp(usb_sec_sess, esp_wait_seq, esp_wait_sec_seq,
                               esp_wait_cmd, resp, sizeof(resp));
                esp_wait_cmd = 0U;
            } else if ((esp_wait_cmd == KS_CMD_ESP_COMMIT) &&
                       (esp_st == LOWER_ESP_OTA_ESP_DONE_OK)) {
                uint8_t resp[2] = { KS_ST_OK, esp_err };
                usbSendSecResp(usb_sec_sess, esp_wait_seq, esp_wait_sec_seq,
                               esp_wait_cmd, resp, sizeof(resp));
                {
                    IrqGuard lock;
                    app.espOtaAbort();
                }
                esp_wait_cmd = 0U;
            } else if (static_cast<int32_t>(now - esp_wait_dl_ms) >= 0) {
                uint8_t resp[2] = { KS_ST_ERR_TIMEOUT, esp_st };
                usbSendSecResp(usb_sec_sess, esp_wait_seq, esp_wait_sec_seq,
                               esp_wait_cmd, resp, sizeof(resp));
                {
                    IrqGuard lock;
                    app.espOtaAbort();
                }
                esp_wait_cmd = 0U;
            }
        }

        if (now == last_tick_ms) {
            hal.sleepUntilEvent();
            continue;
        }
        last_tick_ms = now;

        const uint8_t io_now = hal.sampleIoStatus();
        if (app_integrity_ok && (sweep_total > 0U)) {
            const uint32_t rem = sweep_total - sweep_off;
            const uint32_t take = (rem < 256U) ? rem : 256U;
            sweep_crc = ks_crc32_update(
                sweep_crc,
                reinterpret_cast<const uint8_t *>(KS_APP_BASE + sweep_off),
                take);
            sweep_off += take;
            if (sweep_off >= sweep_total) {
                if ((~sweep_crc) != sweep_expected_crc) {
                    app_integrity_ok = false;
                    IrqGuard lock;
                    hal.setHeadPower(0U);
                    hal.setAcquisition(false, 19U);
                }
                sweep_crc = 0xFFFFFFFFU;
                sweep_off = 0U;
            }
        }
        const int32_t j2_cnt_tick = hal.readTtlEncoderCount();
        bool ttl_a = false, ttl_b = false, j1_z = false, j2_z = false;
        hal.readTtlAndZeroPins(ttl_a, ttl_b, j1_z, j2_z);
        StcSerialHost::TxFrame tx_frame{};
        bool has_tx = false;
        bool ttl_active = false;
        bool ttl_running = false;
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
            ttl_running = ttl_active && ((app.status() & LOWER_STATUS_RUNNING) != 0U);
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
        if (hal.pollTtlWaveCapture(now, ttl_running, ttl_rate_hz, ttl_vel,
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

        const bool dtr_now = (g_usb_stats.dtr != 0U);
        if (!dtr_now && prev_dtr) {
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
