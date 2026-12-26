#ifndef KS_OTA_PROTOCOL_H
#define KS_OTA_PROTOCOL_H

/*
 * Unified binary USB CDC firmware-update protocol for the KS Photonics
 * Debug Box (PC <-> STM32G431 USB 2.0 FS CDC <-> I2C <-> ESP32-S3).
 *
 * Flash map (STM32G431CBT6, 128 KB = 64 x 2 KB pages):
 *   0x08000000 - 0x08003FFF ( 16 KB, pages  0.. 7): Custom USB CDC Bootloader
 *   0x08004000 - 0x0801F7FF (110 KB, pages  8..62): Relocated Main App
 *   0x0801F800 - 0x0801FFFF (  2 KB, page  63    ): App Metadata Page
 *
 * Wire frame format (little-endian):
 *   [0xAA][0x55][cmd_u8][seq_u16][len_u16][payload(len)][crc32_u32]
 *   crc32 = IEEE 802.3 CRC32 over [cmd, seq_lo, seq_hi, len_lo, len_hi, payload...]
 *   Responses use cmd | 0x80U with payload[0] = status code.
 */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* STM32G431 Flash layout */
#define KS_BL_BASE              0x08000000U
#define KS_BL_SIZE              0x00004000U  /* 16 KB (pages 0..7) */
#define KS_APP_BASE             0x08004000U
#define KS_APP_MAX_SIZE         0x0001B800U  /* 110 KB (112,640 B, pages 8..62) */
#define KS_META_BASE            0x0801F800U
#define KS_FLASH_END            0x08020000U
#define KS_FLASH_PAGE_SIZE      0x00000800U  /* 2 KB */
#define KS_APP_FIRST_PAGE       8U
#define KS_APP_LAST_PAGE        62U
#define KS_META_PAGE            63U

#define KS_META_MAGIC           0x4B534150U  /* "KSAP" */
#define KS_BKP_BOOT_MAGIC       0xB007C0DEU  /* Stored in TAMP->BKP0R */

/* Binary framing */
#define KS_OTA_SYNC0            0xAAU
#define KS_OTA_SYNC1            0x55U
#define KS_OTA_MAX_CHUNK        512U
#define KS_OTA_MAX_PAYLOAD      544U  /* 4B sec_seq + 1B cmd + 2B cseq + 512B data + 16B tag = 535B */
#define KS_OTA_RESP_FLAG        0x80U

/* Device mode values returned by KS_CMD_PING / KS_CMD_SEC_HELLO */
#define KS_MODE_BOOTLOADER      0U
#define KS_MODE_APP             1U

/* Commands */
#define KS_CMD_PING             0x01U
#define KS_CMD_SEC_HELLO        0x02U

#define KS_CMD_STM_ENTER_BL     0x10U
#define KS_CMD_STM_BEGIN        0x11U
#define KS_CMD_STM_WRITE        0x12U
#define KS_CMD_STM_COMMIT       0x13U
#define KS_CMD_STM_REBOOT       0x14U

/* ESP32 Dual OTA over STM32 USB -> encrypted I2C bridge */
#define KS_CMD_ESP_BEGIN        0x20U
#define KS_CMD_ESP_CHUNK        0x21U
#define KS_CMD_ESP_COMMIT       0x22U
#define KS_CMD_ESP_ABORT        0x23U
#define KS_CMD_ESP_STATUS       0x24U

/* Live PC Studio telemetry, UI sync & STC32 P2 commands (FW >= 0x2B, encrypted) */
#define KS_CMD_LIVE_SNAPSHOT    0x30U
#define KS_CMD_LIVE_POINTS      0x31U
#define KS_CMD_UI_CONTROL       0x32U
#define KS_CMD_STC_P2           0x33U

#define KS_UI_CMD_APPLY_CONFIG  1U  /* Enter/update Debug mode & power on selected readhead */
#define KS_UI_CMD_START_ACQ     2U  /* Apply config, enter Debug & start acquisition */
#define KS_UI_CMD_STOP_ACQ      3U  /* Stop acquisition (stay in Debug) */
#define KS_UI_CMD_ZERO_POS      4U  /* Zero active/1Vpp/TTL position */
#define KS_UI_CMD_RST_AMP       5U  /* Reset Lissajous amp stats */
#define KS_UI_CMD_EXIT_DEBUG    6U  /* Return to Setup, stop acq & cut DB15 head power */
#define KS_UI_CMD_SELECT_SETUP  7U  /* Sync Setup mode/subdivision/CalOut without entering Debug */
#define KS_UI_CMD_SET_LANG      8U  /* Sync UI language without changing mode/power/acq */

#define KS_CMD_SEC_ENVELOPE     0x7FU

/* USB ChaCha20-Poly1305 AEAD parameters (distinct from I2C link key & domains) */
#define KS_USB_SEC_VER          1U
#define KS_USB_HELLO_RESP_LEN   24U   /* [status, mode, fw_ver, sec_ver, salt_le32, tag(16B)] */
#define KS_USB_ENV_OVERHEAD     20U   /* 4B sec_seq + 16B Poly1305 tag */

#define KS_USB_DIR_PC_TO_DEV    0x50324431U  /* "P2D1" */
#define KS_USB_DIR_DEV_TO_PC    0x44325031U  /* "D2P1" */
#define KS_USB_DIR_HELLO        0x5548454CU  /* "UHEL" */

#ifndef KS_USB_MASTER_KEY_INIT
#define KS_USB_MASTER_KEY_INIT                                           \
    {                                                                    \
        0x4BU, 0x53U, 0xA9U, 0x17U, 0xD2U, 0x6EU, 0x04U, 0x8CU,          \
        0xF1U, 0x3AU, 0x75U, 0xC8U, 0x29U, 0xB4U, 0x60U, 0xE3U,          \
        0x12U, 0x9DU, 0x57U, 0xAAU, 0x38U, 0xC1U, 0x4FU, 0x86U,          \
        0xE9U, 0x0BU, 0x73U, 0xD6U, 0x52U, 0xA4U, 0x1EU, 0x99U           \
    }
#endif

/* Status codes */
#define KS_ST_OK                0U
#define KS_ST_ERR_CRC           1U
#define KS_ST_ERR_PARAM         2U
#define KS_ST_ERR_STATE         3U
#define KS_ST_ERR_FLASH         4U
#define KS_ST_ERR_VERIFY        5U
#define KS_ST_ERR_BUSY          6U
#define KS_ST_ERR_TIMEOUT       7U
#define KS_ST_ERR_UNSUP         8U
#define KS_ST_ERR_AUTH          9U

/* App metadata stored at KS_META_BASE (32 bytes, 8-byte aligned) */
typedef struct {
    uint32_t magic;       /* KS_META_MAGIC */
    uint32_t app_size;    /* 1..KS_APP_MAX_SIZE */
    uint32_t app_crc32;   /* IEEE 802.3 CRC32 over [KS_APP_BASE, KS_APP_BASE + app_size) */
    uint32_t fw_ver;      /* lower 8 bits = firmware version */
    uint32_t build_tag;   /* optional build tag / 0 */
    uint32_t reserved0;   /* 0xFFFFFFFF */
    uint32_t reserved1;   /* 0xFFFFFFFF */
    uint32_t meta_crc32;  /* IEEE 802.3 CRC32 over first 28 bytes */
} ks_app_meta_t;

static inline uint32_t ks_crc32_update(uint32_t crc, const uint8_t *data, size_t len)
{
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint32_t)data[i];
        for (uint32_t b = 0U; b < 8U; ++b) {
            const uint32_t mask = (uint32_t)(-(int32_t)(crc & 1U));
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return crc;
}

static inline uint32_t ks_crc32(const uint8_t *data, size_t len)
{
    return ~ks_crc32_update(0xFFFFFFFFU, data, len);
}

static inline uint16_t ks_rd_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static inline uint32_t ks_rd_u32_le(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) |
           ((uint32_t)p[3] << 24U);
}

static inline void ks_wr_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static inline void ks_wr_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
    p[2] = (uint8_t)((v >> 16U) & 0xFFU);
    p[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

#ifdef __cplusplus
}
#endif

#endif /* KS_OTA_PROTOCOL_H */
