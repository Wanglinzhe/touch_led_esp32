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
 *   For fw_version >= 0x25, each FIFO record packs 2 polar Lissajous points
 *   in both 1Vpp and TTL modes:
 *     ch[0] = r0_mv (u16), ch[1] = phase0_u16 (u16),
 *     ch[2] = r1_mv (u16), ch[3] = phase1_u16 (u16).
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
#define LOWER_REG_WORK_MODE         0x51U  /* u8: 1Vpp/TTL, cal out, zero, reset    */
#define LOWER_REG_INTERP_1VPP       0x52U  /* u16 LE: 1Vpp CORDIC interp (res=pitch/N)  */
#define LOWER_REG_INTERP_TTL        0x54U  /* u16 LE: TTL interp N (res=pitch/4/N)      */
#define LOWER_REG_PITCH_NM          0x56U  /* u16 LE: grating pitch in nm (20000)       */
#define LOWER_REG_CORDIC_TELEM      0x58U  /* LOWER_CORDIC_TELEM_LEN bytes (RO)     */
#define LOWER_REG_TTL_WAVE          0x5AU  /* LOWER_TTL_WAVE_LEN bytes (RO)         */
#define LOWER_REG_STC_P2            0x5CU  /* W:[cmd_flags,mask] R:LOWER_STC_P2_LEN */
#define LOWER_REG_CAL_PARAMS        0x60U  /* LOWER_CAL_PARAMS_LEN bytes (RW)       */
#define LOWER_REG_TUNNEL_TX         0x70U  /* write one legacy STC request frame    */
#define LOWER_REG_TUNNEL_RX         0x71U  /* read [len] + legacy response frame    */
#define LOWER_REG_ESP_OTA_CTRL      0x80U  /* R:16B STM->ESP ctrl, W:8B ESP->STM ack */
#define LOWER_REG_ESP_OTA_DATA      0x81U  /* R:32B sha256 (BEGIN) or 516B chunk     */
#define LOWER_REG_UI_SYNC           0x82U  /* R:16B UI sync state, W:10B ESP->STM    */
#define LOWER_REG_PROV_I2C_KEY      0x84U  /* R:48B [KSPR(4),uid(12),key(32)]        */
#define LOWER_REG_PROV_I2C_ACK      0x85U  /* W/R:4B [state, err, flags, crc8]       */

#define LOWER_PROV_I2C_MAGIC        0x5250534BU /* "KSPR" LE */
#define LOWER_PROV_I2C_READ_LEN     48U
#define LOWER_PROV_I2C_ACK_LEN      4U
#define LOWER_PROV_STM_IDLE         0U
#define LOWER_PROV_STM_PENDING      1U
#define LOWER_PROV_ESP_IDLE         0U
#define LOWER_PROV_ESP_OK           1U
#define LOWER_PROV_ESP_ERR          2U

#define LOWER_UI_SYNC_LEN           16U    /* sync_seq16, origin8, flags8, mode8, act8, act_seq16, N1_16, Nttl16, pitch16, crc16 */
#define LOWER_UI_SYNC_WRITE_LEN     10U    /* flags8, mode8, N1_16, Nttl16, pitch16, act8, rsv8 */

#define LOWER_UI_ORIGIN_NONE        0U
#define LOWER_UI_ORIGIN_ESP32       1U
#define LOWER_UI_ORIGIN_PC          2U

#define LOWER_UI_FLAG_DEBUG_ENTERED (1U << 0)
#define LOWER_UI_FLAG_ACQUIRING     (1U << 1)
#define LOWER_UI_FLAG_LANG_ZH       (1U << 2)

#define LOWER_UI_ACT_NONE           0U
#define LOWER_UI_ACT_ZERO_POS       1U
#define LOWER_UI_ACT_RST_AMP        2U

/* ESP32-S3 OTA bridge over STM32 USB 2.0 -> encrypted I2C (FW >= 0x2A) */
#define LOWER_ESP_OTA_CTRL_LEN      16U
#define LOWER_ESP_OTA_ACK_LEN       8U
#define LOWER_ESP_OTA_SHA_LEN       32U
#define LOWER_ESP_OTA_CHUNK_MAX     512U
#define LOWER_ESP_OTA_DATA_LEN      (4U + LOWER_ESP_OTA_CHUNK_MAX) /* 516 B */

#define LOWER_ESP_OTA_STM_IDLE      0U
#define LOWER_ESP_OTA_STM_BEGIN_REQ 1U
#define LOWER_ESP_OTA_STM_CHUNK_RDY 2U
#define LOWER_ESP_OTA_STM_FINISH    3U
#define LOWER_ESP_OTA_STM_ABORT     4U

#define LOWER_ESP_OTA_ESP_IDLE      0U
#define LOWER_ESP_OTA_ESP_READY     1U
#define LOWER_ESP_OTA_ESP_CHUNK_OK  2U
#define LOWER_ESP_OTA_ESP_DONE_OK   3U
#define LOWER_ESP_OTA_ESP_ERROR     4U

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
#define LOWER_SER_CFG_SWAP_TXRX     (1U << 5)  /* Swap USART TX/RX pins (CR2.SWAP)   */

/* LOWER_REG_WORK_MODE (0x51) */
#define LOWER_MODE_1VPP             0U         /* bit0=0: J1 1Vpp analog sine/cosine */
#define LOWER_MODE_TTL              (1U << 0)  /* bit0=1: J2 TTL quadrature encoder  */
#define LOWER_MODE_CAL_OUT_EN       (1U << 1)  /* bit1=1: enable Heydemann J3 DAC    */
#define LOWER_MODE_CORDIC_USE_CAL   (1U << 2)  /* bit2=1: feed calibrated S/C to CORDIC */
#define LOWER_MODE_ZERO_ALL         (1U << 3)  /* self-clearing: zero current pos=0  */
#define LOWER_MODE_RESET_AMP_STATS  (1U << 4)  /* self-clearing: reset Lissajous min/max */
#define LOWER_MODE_PERSIST_MASK     (LOWER_MODE_TTL | LOWER_MODE_CAL_OUT_EN | LOWER_MODE_CORDIC_USE_CAL)

#define LOWER_INTERP_1VPP_MIN       1U
#define LOWER_INTERP_1VPP_MAX       4096U
#define LOWER_INTERP_1VPP_DEFAULT   256U
#define LOWER_INTERP_TTL_MIN        1U
#define LOWER_INTERP_TTL_MAX        20000U /* KS20-N T80KD: 20 um / 4 / 20000 = 0.25 nm */
#define LOWER_TTL_QUAD_FACTOR       4U     /* TTL A/B quadrature built-in 4x edges  */
#define LOWER_INTERP_TTL_DEFAULT    5U     /* KS20-N T0020: 20 um / 4 / 5 = 1 um    */
#define LOWER_PITCH_NM_MIN          100U
#define LOWER_PITCH_NM_DEFAULT      20000U /* 20.0 um grating pitch (1Vpp & TTL)    */

/* Direction codes reported in lower_cordic_telem_t */
#define LOWER_DIR_STOPPED           0
#define LOWER_DIR_FORWARD           1          /* 正相运行 (phase/count increasing)  */
#define LOWER_DIR_REVERSE          (-1)        /* 反相运行 (phase/count decreasing)  */

/* Signal quality & installation alignment flags (lower_cordic_telem_t.signal_quality) */
#define LOWER_SIG_OK                (1U << 0)  /* Optimal green band (1Vpp: 850..1150 mV)   */
#define LOWER_SIG_WEAK              (1U << 1)  /* Weak amber band (1Vpp: 100..699 mV)       */
#define LOWER_SIG_CLIP              (1U << 2)  /* Clip red band (1Vpp: >1300 mV or ADC sat) */
#define LOWER_SIG_LOST              (1U << 3)  /* <100 mV (no signal / open input)          */
#define LOWER_SIG_MOVING            (1U << 4)  /* active phase motion detected              */
#define LOWER_SIG_CORDIC_LOCKED     (1U << 5)  /* CORDIC phase tracking locked              */
#define LOWER_SIG_USABLE            (1U << 6)  /* Usable blue band (0.70-0.85V / 1.15-1.30V)*/
#define LOWER_SIG_PHASE_VALID       (1U << 7)  /* Hilbert quadrature phase error valid     */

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
#define LOWER_CORDIC_TELEM_LEN      54U  /* i64 + 4*i32 + u32 + 9*u16 + 2*i8 + 2*u8 + i16 + crc16 */
#define LOWER_CORDIC_TELEM_V28_LEN  50U  /* Legacy FW <= 0x28 telemetry frame length (no TV A/B) */
#define LOWER_TV_INVALID            0xFFFFU /* TV A/B duty ratio unavailable until 1 full cycle/pitch */
#define LOWER_TTL_WAVE_SAMPLES      128U
#define LOWER_TTL_WAVE_BYTES        (LOWER_TTL_WAVE_SAMPLES / 8U)
#define LOWER_TTL_WAVE_LEN          66U  /* u32 + i32 + 3*u16 + u8 + u8 + 16B A + 16B B + 16B Z + crc16 */
#define LOWER_TTL_WAVE_TRIGGERED    (1U << 0)
#define LOWER_TTL_WAVE_PHASE_VALID  (1U << 1)
#define LOWER_TTL_WAVE_A_LEVEL      (1U << 2)
#define LOWER_TTL_WAVE_B_LEVEL      (1U << 3)
#define LOWER_TTL_WAVE_Z_LEVEL      (1U << 4)
#define LOWER_TTL_WAVE_Z_SEEN       (1U << 5)
#define LOWER_TTL_WAVE_A_ACTIVE     (1U << 6)  /* Channel A toggling (>=2 transitions) */
#define LOWER_TTL_WAVE_B_ACTIVE     (1U << 7)  /* Channel B toggling (>=2 transitions) */
#define LOWER_STC_P2_LEN            8U   /* cur, ee, state, stc_st, ack_seq, port, crc16 */
#define LOWER_STC_P2_CMD_MASK       0x0FU
#define LOWER_STC_P2_CMD_QUERY      0x01U
#define LOWER_STC_P2_CMD_APPLY      0x02U
#define LOWER_STC_P2_CMD_SAVE       0x03U
#define LOWER_STC_P2_CMD_RESET      0x04U
#define LOWER_STC_P2_PORT_J1        (1U << 4)
#define LOWER_STC_P2_PORT_AUTO      (1U << 5)
#define LOWER_STC_P2_ST_VALID       (1U << 0)
#define LOWER_STC_P2_ST_BUSY        (1U << 1)
#define LOWER_STC_P2_ST_TIMEOUT     (1U << 2)
#define LOWER_STC_P2_ST_EEPROM_OK   (1U << 3)
#define LOWER_STC_P2_ST_EEPROM_SYNC (1U << 4)
#define LOWER_STC_P2_ST_ERROR       (1U << 5)
#define LOWER_STC_P2_ST_UNSUPPORTED (1U << 6)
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

/* lower_encoder_t.flags */
#define LOWER_ENC_FLAG_J1_Z_LEVEL   (1U << 0)  /* Live PB0 (J1 1Vpp Z) level (1=HIGH)     */
#define LOWER_ENC_FLAG_J2_Z_LEVEL   (1U << 1)  /* Live PB9 (J2 TTL Z) level (1=HIGH)      */
#define LOWER_ENC_FLAG_J1_Z_LATCH   (1U << 2)  /* J1 Z rising pulse seen since last read  */
#define LOWER_ENC_FLAG_J2_Z_LATCH   (1U << 3)  /* J2 Z rising pulse seen since last read  */
#define LOWER_ENC_FLAG_J1_Z_VALID   (1U << 4)  /* At least one J1 Z pulse since zero      */
#define LOWER_ENC_FLAG_J2_Z_VALID   (1U << 5)  /* At least one J2 Z pulse since zero      */

typedef struct
{
    int32_t j2_count;
    int32_t j2_index_pos;
    uint16_t j2_index_count;
    uint32_t j1_z_seq;     /* For fw_version >= 0x26: (r_pwm21_mv << 16) | phase_u16 on latest J1 Z rise */
    uint8_t j1_z_count;
    uint8_t flags;         /* LOWER_ENC_FLAG_* bitmask */
} lower_encoder_t;

typedef struct
{
    uint32_t ok_count;
    uint32_t timeout_count;
    uint32_t crc_error_count;
    uint32_t format_error_count;
} lower_ser_stats_t;

typedef struct
{
    int64_t  pos_nm;           /* Physical displacement in nm (pitch_nm / interp)      */
    int32_t  pos_active;       /* Active encoder count (1Vpp or TTL); 0 after zeroing  */
    int32_t  pos_1vpp;         /* 1Vpp CORDIC interpolated count; 0 after zeroing      */
    int32_t  pos_ttl;          /* TTL TIM2 quadrature count; 0 after zeroing           */
    int32_t  cycles_1vpp;      /* 1Vpp signed relative full electrical cycles          */
    uint32_t ttl_edge_rate_hz; /* Real-time TTL edge rate (Hz = edges/s, pulse density)*/
    uint16_t phase_u16;        /* Active Lissajous angle (0..65535 = 0..360 deg)       */
    uint16_t radius_counts;    /* Active Lissajous radius (ADC counts: J1 or STC32)    */
    uint16_t vpp_avg_mv;       /* Active smoothed Lissajous equivalent Vpp (mVpp)      */
    uint16_t sin_vpp_mv;       /* Active windowed SIN peak-to-peak amplitude (mVpp)    */
    uint16_t cos_vpp_mv;       /* Active windowed COS peak-to-peak amplitude (mVpp)    */
    uint16_t radius_min_mv;    /* Active windowed min equivalent Vpp (mVpp)            */
    uint16_t radius_max_mv;    /* Active windowed max equivalent Vpp (mVpp)            */
    int8_t   dir_1vpp;         /* LOWER_DIR_FORWARD(+1), REVERSE(-1), STOPPED(0)       */
    int8_t   dir_ttl;          /* LOWER_DIR_FORWARD(+1), REVERSE(-1), STOPPED(0)       */
    uint8_t  signal_quality;   /* Active LOWER_SIG_* bitmask (J1 1Vpp or J2 STC32)     */
    uint8_t  mode_echo;        /* Persistent LOWER_REG_WORK_MODE bits                  */
    int16_t  phase_err_ddeg;   /* Hilbert quadrature error vs 90 deg (0.1 deg, +-900)  */
    uint16_t tv_a_permille;    /* Full-cycle/pitch TV A duty ratio (0..1000, 0xFFFF=NA)*/
    uint16_t tv_b_permille;    /* Full-cycle/pitch TV B duty ratio (0..1000, 0xFFFF=NA)*/
} lower_cordic_telem_t;

typedef struct
{
    uint32_t sample_rate_hz;           /* Actual TIM3+DMA capture rate (Hz)                 */
    int32_t  vel_edges_s;              /* Smoothed signed TTL velocity (edges/s)            */
    int16_t  phase_diff_ddeg;          /* Signed A->B phase difference in 0.1 deg (-1800..+1800) */
    uint16_t duty_a_permille;          /* Channel A duty cycle in 0.1% (0..1000)            */
    uint16_t duty_b_permille;          /* Channel B duty cycle in 0.1% (0..1000)            */
    uint8_t  sample_count;             /* Valid waveform bits (0..128)                      */
    uint8_t  flags;                    /* LOWER_TTL_WAVE_* bitmask                          */
    uint8_t  a_bits[LOWER_TTL_WAVE_BYTES]; /* LSB-first bit-packed raw Channel A waveform   */
    uint8_t  b_bits[LOWER_TTL_WAVE_BYTES]; /* LSB-first bit-packed raw Channel B waveform   */
    uint8_t  z_bits[LOWER_TTL_WAVE_BYTES]; /* LSB-first bit-packed raw Channel Z waveform   */
} lower_ttl_wave_t;

typedef struct
{
    uint8_t current_mask;  /* bit0=P24(SWL1), bit1=P25(SWL2), bit2=P26(Q), bit3=P27(P) */
    uint8_t eeprom_mask;   /* Last saved EEPROM P2 mask                                 */
    uint8_t state;         /* LOWER_STC_P2_ST_* bitmask                                 */
    uint8_t stc_status;    /* Last ADC_DEBUG_STATUS_* from STC32                        */
    uint8_t ack_seq;       /* Incremented on completion or timeout                      */
    uint8_t active_port;   /* 0 = J2 (USART3), 1 = J1 (USART1)                          */
} lower_stc_p2_t;

typedef struct
{
    uint16_t sync_seq;
    uint8_t  origin;       /* LOWER_UI_ORIGIN_* */
    uint8_t  ui_flags;     /* LOWER_UI_FLAG_*   */
    uint8_t  work_mode;
    uint8_t  action_cmd;   /* LOWER_UI_ACT_*    */
    uint16_t action_seq;
    uint16_t interp_1vpp;
    uint16_t interp_ttl;
    uint16_t pitch_nm;
} lower_ui_sync_t;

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
lower_parse_result_t lower_parse_cordic_telem(const uint8_t *buffer, size_t length,
                                              lower_cordic_telem_t *telem);
lower_parse_result_t lower_parse_cordic_telem_v28(const uint8_t *buffer, size_t length,
                                                  lower_cordic_telem_t *telem);
lower_parse_result_t lower_parse_ttl_wave(const uint8_t *buffer, size_t length,
                                          lower_ttl_wave_t *wave);
lower_parse_result_t lower_parse_stc_p2(const uint8_t *buffer, size_t length,
                                        lower_stc_p2_t *state);
lower_parse_result_t lower_parse_cal_params(const uint8_t *buffer, size_t length,
                                            lower_cal_params_t *params);

/* Encoders used by lower board firmware, simulators and unit tests. */
size_t lower_encode_fifo_burst(const lower_sample_t *samples, unsigned count,
                               unsigned requested, uint8_t *buffer, size_t capacity);
size_t lower_encode_latest(const lower_sample_t *sample, uint8_t *buffer, size_t capacity);
size_t lower_encode_power(const lower_power_t *power, uint8_t *buffer, size_t capacity);
size_t lower_encode_encoder(const lower_encoder_t *encoder, uint8_t *buffer, size_t capacity);
size_t lower_encode_ser_stats(const lower_ser_stats_t *stats, uint8_t *buffer, size_t capacity);
size_t lower_encode_cordic_telem(const lower_cordic_telem_t *telem, uint8_t *buffer, size_t capacity);
size_t lower_encode_ttl_wave(const lower_ttl_wave_t *wave, uint8_t *buffer, size_t capacity);
size_t lower_encode_stc_p2(const lower_stc_p2_t *state, uint8_t *buffer, size_t capacity);
size_t lower_encode_cal_params(const lower_cal_params_t *params, uint8_t *buffer, size_t capacity);

/*
 * Convert a signed ADC code to input-referred microvolts.
 * lsb_nv: ADC LSB in nanovolts. afe_gain_milli: AFE gain x1000.
 */
int32_t lower_code_to_uv(int32_t code, uint32_t lsb_nv, uint32_t afe_gain_milli);

#endif
