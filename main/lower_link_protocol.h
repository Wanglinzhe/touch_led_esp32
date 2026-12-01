#ifndef LOWER_LINK_PROTOCOL_H
#define LOWER_LINK_PROTOCOL_H

/*
 * Register-level protocol between the ESP32-S3 host (I2C master) and the
 * LTC2324-12 + HME-H7P20 lower board (I2C slave). This file has no ESP-IDF
 * dependency so it can be unit-tested on a PC and shared with simulators.
 *
 * Bus rules
 *   - 7-bit slave address LOWER_I2C_ADDR, 100 kHz or 400 kHz.
 *   - Register access: write [reg], then repeated-start read N bytes. The
 *     register pointer auto-increments, except inside FIFO_DATA and TUNNEL_RX.
 *   - Register write: write [reg, data0, data1, ...].
 *   - Multi-byte values are little-endian. CRC16 fields are CRC16-CCITT-FALSE
 *     (poly 0x1021, init 0xFFFF), transmitted high byte first, identical to the
 *     legacy STC UART frame CRC.
 *
 * FIFO burst
 *   Write [LOWER_REG_FIFO_DATA, N] (1 <= N <= LOWER_FIFO_MAX_BURST), then
 *   repeated-start read LOWER_FIFO_BURST_LEN(N) bytes:
 *     [n] [n records] [(N - n) zero records] [crc16 over all preceding bytes]
 *   n is the number of valid records (n <= N). Every record is
 *     seq16, ch1, ch2, ch3, ch4   (5 x 16-bit little-endian, channels signed)
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LOWER_I2C_ADDR              0x42U
#define LOWER_WHO_AM_I_VALUE        0xA7U

#define LOWER_REG_WHO_AM_I          0x00U
#define LOWER_REG_FW_VER            0x01U
#define LOWER_REG_STATUS            0x02U
#define LOWER_REG_CTRL              0x03U
#define LOWER_REG_RATE_DIV          0x04U  /* u16, output rate = fs / (RATE_DIV + 1) */
#define LOWER_REG_AVG_LOG2          0x06U  /* u8 0..8, average 2^n conversions      */
#define LOWER_REG_DRDY_TH           0x07U  /* u8, DRDY low when FIFO_COUNT >= TH    */
#define LOWER_REG_FIFO_COUNT        0x08U  /* u16                                   */
#define LOWER_REG_LATEST            0x10U  /* LOWER_LATEST_LEN bytes                */
#define LOWER_REG_FIFO_DATA         0x20U
#define LOWER_REG_POWER             0x30U  /* LOWER_POWER_LEN bytes                 */
#define LOWER_REG_TUNNEL_TX         0x70U  /* write one legacy STC request frame    */
#define LOWER_REG_TUNNEL_RX         0x71U  /* read [len] + legacy response frame    */

#define LOWER_STATUS_FIFO_NONEMPTY  (1U << 0)
#define LOWER_STATUS_FIFO_OVERFLOW  (1U << 1)  /* sticky, cleared by CTRL_FIFO_CLEAR */
#define LOWER_STATUS_RUNNING        (1U << 2)
#define LOWER_STATUS_CHARGING       (1U << 3)
#define LOWER_STATUS_LOW_BATTERY    (1U << 4)
#define LOWER_STATUS_ADC_FAULT      (1U << 5)

#define LOWER_CTRL_RUN              (1U << 0)
#define LOWER_CTRL_FIFO_CLEAR       (1U << 1)  /* self-clearing */
#define LOWER_CTRL_TUNNEL           (1U << 2)
#define LOWER_CTRL_SOFT_RESET       (1U << 7)  /* self-clearing */

#define LOWER_CHANNEL_COUNT         4U
#define LOWER_RECORD_LEN            10U
#define LOWER_FIFO_MAX_BURST        64U
#define LOWER_FIFO_BURST_LEN(n)     (1U + ((size_t)(n) * LOWER_RECORD_LEN) + 2U)
#define LOWER_LATEST_LEN            14U  /* seq32, ch1..ch4, crc16 */
#define LOWER_POWER_LEN             8U   /* vbat_mv u16, soc, chg, temp, flags, crc16 */
#define LOWER_TUNNEL_RX_MAX_LEN     25U  /* [len] + 24-byte legacy response frame */

typedef enum
{
    LOWER_CHG_DISCHARGING = 0,
    LOWER_CHG_CHARGING = 1,
    LOWER_CHG_FULL = 2,
    LOWER_CHG_FAULT = 3,
} lower_charge_state_t;

typedef struct
{
    uint32_t seq;
    int16_t ch[LOWER_CHANNEL_COUNT];
} lower_sample_t;

typedef struct
{
    uint16_t vbat_mv;
    uint8_t soc_percent;
    uint8_t charge_state;  /* lower_charge_state_t */
    int8_t temperature_c;
    uint8_t flags;
} lower_power_t;

typedef enum
{
    LOWER_PARSE_OK = 0,
    LOWER_PARSE_BAD_LENGTH,
    LOWER_PARSE_BAD_CRC,
    LOWER_PARSE_BAD_COUNT,
} lower_parse_result_t;

uint16_t lower_crc16(const uint8_t *data, size_t length);

/* Sign-extend a raw LTC2324-12 two's-complement code to int16_t. */
int16_t lower_sign_extend(uint16_t raw, unsigned bits);

lower_parse_result_t lower_parse_latest(const uint8_t *buffer, size_t length,
                                        lower_sample_t *sample);

/*
 * Parse a FIFO burst read for a request of `requested` records. 16-bit record
 * sequence numbers are widened to 32 bits using *seq_state (pass 0 initially).
 */
lower_parse_result_t lower_parse_fifo_burst(const uint8_t *buffer, size_t length,
                                            unsigned requested,
                                            lower_sample_t *samples,
                                            unsigned *sample_count,
                                            uint32_t *seq_state);

lower_parse_result_t lower_parse_power(const uint8_t *buffer, size_t length,
                                       lower_power_t *power);

/* Encoders used by slave simulators and unit tests. */
size_t lower_encode_fifo_burst(const lower_sample_t *samples, unsigned count,
                               unsigned requested, uint8_t *buffer, size_t capacity);
size_t lower_encode_latest(const lower_sample_t *sample, uint8_t *buffer, size_t capacity);
size_t lower_encode_power(const lower_power_t *power, uint8_t *buffer, size_t capacity);

/*
 * Convert a signed ADC code to input-referred microvolts.
 * lsb_nv: ADC LSB in nanovolts. afe_gain_milli: AFE gain x1000.
 */
int32_t lower_code_to_uv(int32_t code, uint32_t lsb_nv, uint32_t afe_gain_milli);

#endif
