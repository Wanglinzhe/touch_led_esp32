#ifndef LOWER_LINK_PROTOCOL_H
#define LOWER_LINK_PROTOCOL_H

/*
 * Register-level protocol between the ESP32-S3 host (I2C master) and the
 * lower board (I2C slave): STM32G431 internal-ADC board (primary) or the
 * LTC2324-12 + HME-H7P20 FPGA board (alternative). This file has no ESP-IDF
 * dependency so it is shared with the STM32 firmware and unit-tested on a PC.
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
#define LOWER_REG_FW_VER            0x01U  /* 0x1x = FPGA board, 0x2x = STM32G431 */
#define LOWER_REG_STATUS            0x02U
#define LOWER_REG_CTRL              0x03U
#define LOWER_REG_RATE_DIV          0x04U  /* u16; STM32: trigger period (N+1) us, FPGA: 2 Msps/(N+1) */
#define LOWER_REG_AVG_LOG2          0x06U  /* u8 0..8, average 2^n conversions      */
#define LOWER_REG_DRDY_TH           0x07U  /* u8, DRDY low when FIFO_COUNT >= TH    */
#define LOWER_REG_FIFO_COUNT        0x08U  /* u16                                   */
#define LOWER_REG_ENC_CTRL          0x0AU  /* u8: J2 encoder control                */
#define LOWER_REG_IO_STATUS         0x0BU  /* u8 RO: P/Q limits, overcurrent, mode  */
#define LOWER_REG_HEAD_PWR          0x0CU  /* u8: J1/J2/J3 5V switch enable         */
#define LOWER_REG_SRC_SEL           0x0DU  /* u8: FIFO data source (lower_src_t)    */
#define LOWER_REG_STC_POLL_MS       0x0EU  /* u8: STC32 poll period in ms (0=off)   */
#define LOWER_REG_OUT_CFG           0x0FU  /* u8: J3 DAC/Z/PQ forwarding config     */
#define LOWER_REG_LATEST            0x10U  /* LOWER_LATEST_LEN bytes                */
#define LOWER_REG_FIFO_DATA         0x20U
#define LOWER_REG_POWER             0x30U  /* LOWER_POWER_LEN bytes                 */
#define LOWER_REG_ENCODER           0x40U  /* LOWER_ENCODER_LEN bytes               */
#define LOWER_REG_SER_STATS         0x48U  /* LOWER_SER_STATS_LEN bytes             */
#define LOWER_REG_SER_CFG           0x50U  /* u8: baud index + tunnel port          */
#define LOWER_REG_CAL_PARAMS        0x60U  /* LOWER_CAL_PARAMS_LEN bytes (RW)       */
#define LOWER_REG_TUNNEL_TX         0x70U  /* write one legacy STC request frame    */
#define LOWER_REG_TUNNEL_RX         0x71U  /* read [len] + legacy response frame    */

#define LOWER_STATUS_FIFO_NONEMPTY  (1U << 0)
#define LOWER_STATUS_FIFO_OVERFLOW  (1U << 1)  /* sticky, cleared by CTRL_FIFO_CLEAR */
#define LOWER_STATUS_RUNNING        (1U << 2)
#define LOWER_STATUS_CHARGING       (1U << 3)
#define LOWER_STATUS_LOW_BATTERY    (1U << 4)
#define LOWER_STATUS_ADC_FAULT      (1U << 5)
#define LOWER_STATUS_LIMIT_ACTIVE   (1U << 6)  /* any J1/J2 P or Q limit triggered   */
#define LOWER_STATUS_ZERO_EVENT     (1U << 7)  /* J1 or J2 zero captured             */

#define LOWER_CTRL_RUN              (1U << 0)
#define LOWER_CTRL_FIFO_CLEAR       (1U << 1)  /* self-clearing */
#define LOWER_CTRL_TUNNEL           (1U << 2)
#define LOWER_CTRL_SOFT_RESET       (1U << 7)  /* self-clearing */

#define LOWER_ENC_CTRL_ENABLE       (1U << 0)
#define LOWER_ENC_CTRL_Z_CLEAR      (1U << 1)
#define LOWER_ENC_CTRL_INVERT       (1U << 2)
#define LOWER_ENC_CTRL_CLEAR_CNT    (1U << 3)  /* self-clearing */

#define LOWER_IO_J1_P               (1U << 0)
#define LOWER_IO_J1_Q               (1U << 1)
#define LOWER_IO_J2_P               (1U << 2)
#define LOWER_IO_J2_Q               (1U << 3)
#define LOWER_IO_PWR_FAULT          (1U << 4)
#define LOWER_IO_J2_TTL_MODE        (1U << 5)

#define LOWER_HEAD_PWR_J1           (1U << 0)
#define LOWER_HEAD_PWR_J2           (1U << 1)
#define LOWER_HEAD_PWR_J3           (1U << 2)
#define LOWER_HEAD_PWR_ALL          (LOWER_HEAD_PWR_J1 | LOWER_HEAD_PWR_J2 | LOWER_HEAD_PWR_J3)

#define LOWER_OUT_CFG_DAC_EN        (1U << 0)
#define LOWER_OUT_CFG_Z_FROM_J2     (1U << 1)  /* 0 = J1 COMP4, 1 = J2 Z             */
#define LOWER_OUT_CFG_PQ_SHIFT      2U         /* 0 = J1, 1 = J2, 2 = J1|J2, 3 = off */
#define LOWER_OUT_CFG_PQ_MASK       (0x03U << LOWER_OUT_CFG_PQ_SHIFT)

#define LOWER_SER_CFG_BAUD_MASK     0x0FU
#define LOWER_SER_CFG_TUNNEL_J1     (1U << 4)  /* 0 = J2 USART3, 1 = J1 USART1       */

typedef enum
{
    LOWER_SRC_J1_ADC_RAW = 0,  /* ch1=SIN, ch2=COS, ch3/ch4=J2 count lo/hi   */
    LOWER_SRC_J2_STC     = 1,  /* ch1..ch4 = A+, A-, B+, B- from J2 STC32    */
    LOWER_SRC_J1_STC     = 2,  /* ch1..ch4 = A+, A-, B+, B- from J1 STC32    */
    LOWER_SRC_J1_ADC_CAL = 3,  /* ch1=cal SIN, ch2=cal COS, ch3/4=J2 count   */
} lower_src_t;

#define LOWER_CHANNEL_COUNT         4U
#define LOWER_RECORD_LEN            10U
#define LOWER_FIFO_MAX_BURST        64U
#define LOWER_FIFO_BURST_LEN(n)     (1U + ((size_t)(n) * LOWER_RECORD_LEN) + 2U)
#define LOWER_LATEST_LEN            14U  /* seq32, ch1..ch4, crc16 */
#define LOWER_POWER_LEN             8U   /* vbat_mv u16, soc, chg, temp, flags, crc16 */
#define LOWER_ENCODER_LEN           18U  /* j2_cnt32, j2_idx32, j2_idx_cnt16, j1_z_seq32, j1_z_cnt8, flags8, crc16 */
#define LOWER_SER_STATS_LEN         18U  /* ok32, timeout32, crc32, fmt32, crc16 */
#define LOWER_CAL_PARAMS_LEN        12U  /* o_s, o_c, g_s, g_c, k_phi (i16), dac_scale (u16) */
#define LOWER_CAL_Q14_ONE           16384
#define LOWER_TUNNEL_RX_MAX_LEN     25U  /* [len] + 24-byte legacy response frame */

typedef enum
{
    LOWER_CHG_DISCHARGING = 0,
    LOWER_CHG_CHARGING = 1,
    LOWER_CHG_FULL = 2,
    LOWER_CHG_FAULT = 3,
} lower_charge_state_t;

/* lower_power_t.flags */
#define LOWER_POWER_FLAG_INPUT_GOOD (1U << 0)  /* supply rail within range        */
#define LOWER_POWER_FLAG_GAUGE_OK   (1U << 1)  /* fuel gauge present and readable */
#define LOWER_POWER_FLAG_LOW_BATT   (1U << 2)
#define LOWER_POWER_FLAG_SHUTDOWN   (1U << 3)

/*
 * soc_percent value when no fuel gauge exists (sealed 5 V battery pack).
 * vbat_mv then carries the measured 5 V supply rail instead of the cell.
 */
#define LOWER_SOC_UNKNOWN           0xFFU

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

typedef struct
{
    int32_t j2_count;
    int32_t j2_index_pos;
    uint16_t j2_index_count;
    uint32_t j1_z_seq;
    uint8_t j1_z_count;
    uint8_t flags;
} lower_encoder_t;

typedef struct
{
    uint32_t ok_count;
    uint32_t timeout_count;
    uint32_t crc_error_count;
    uint32_t format_error_count;
} lower_ser_stats_t;

/*
 * Heydemann 5-parameter linear calibration (Q14 fixed point: 16384 = 1.0):
 *   s_cal = g_s * (s - o_s) / 16384
 *   c_cal = (g_c * (c - o_c) + k_phi * s_cal) / 16384
 *   dac   = 2048 + (val * dac_scale) / 16384   (clamped 0..4095)
 */
typedef struct
{
    int16_t offset_sin;
    int16_t offset_cos;
    int16_t gain_sin_q14;
    int16_t gain_cos_q14;
    int16_t phase_k_q14;
    uint16_t dac_scale_q14;
} lower_cal_params_t;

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
lower_parse_result_t lower_parse_encoder(const uint8_t *buffer, size_t length,
                                         lower_encoder_t *encoder);
lower_parse_result_t lower_parse_ser_stats(const uint8_t *buffer, size_t length,
                                           lower_ser_stats_t *stats);
lower_parse_result_t lower_parse_cal_params(const uint8_t *buffer, size_t length,
                                            lower_cal_params_t *params);

/* Encoders used by lower board firmware, simulators and unit tests. */
size_t lower_encode_fifo_burst(const lower_sample_t *samples, unsigned count,
                               unsigned requested, uint8_t *buffer, size_t capacity);
size_t lower_encode_latest(const lower_sample_t *sample, uint8_t *buffer, size_t capacity);
size_t lower_encode_power(const lower_power_t *power, uint8_t *buffer, size_t capacity);
size_t lower_encode_encoder(const lower_encoder_t *encoder, uint8_t *buffer, size_t capacity);
size_t lower_encode_ser_stats(const lower_ser_stats_t *stats, uint8_t *buffer, size_t capacity);
size_t lower_encode_cal_params(const lower_cal_params_t *params, uint8_t *buffer, size_t capacity);

/*
 * Convert a signed ADC code to input-referred microvolts.
 * lsb_nv: ADC LSB in nanovolts. afe_gain_milli: AFE gain x1000.
 */
int32_t lower_code_to_uv(int32_t code, uint32_t lsb_nv, uint32_t afe_gain_milli);

#endif
