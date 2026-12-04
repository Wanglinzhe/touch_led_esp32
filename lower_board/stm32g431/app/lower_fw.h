#ifndef LOWER_FW_H
#define LOWER_FW_H

/*
 * Platform-independent core of the STM32G431 lower-board firmware (v6).
 *
 * Features:
 *   - I2C slave register file (0x42), shared wire format & CRC with ESP32 host
 *   - 1024-record FIFO, software averaging, DRDY line
 *   - Real-time Heydemann 5-parameter Q14 calibration for J1 1Vpp -> J3 DAC1
 *   - J2 quadrature encoder count/index + J1 COMP4 zero capture
 *   - J1/J2 open-collector P/Q limit inputs + J3 P/Q and Z forwarding
 *   - J1/J2/J3 5V current-limited power switch control
 *   - STC32 serial host poller (reusing main/adc_debug_protocol.c) + I2C tunnel
 *   - Sealed 5V battery pack rail monitoring
 *
 * Concurrency: lower_fw_push_adc(), lower_fw_i2c_*() and lower_fw_stc_rx_byte()
 * run in interrupts that must share the same NVIC preemption priority (or be
 * serialized via critical sections) so they never preempt each other.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "adc_debug_protocol.h"
#include "lower_link_protocol.h"

#define LOWER_FW_VERSION            0x21U  /* v2.1: STM32G431 3x DB15 + cal DAC + STC */
#define LOWER_FW_FIFO_DEPTH         1024U  /* records, power of two */
#define LOWER_FW_RATE_DIV_MIN       19U    /* 50 kHz max trigger (20 us period) */
#define LOWER_FW_RATE_DIV_DEFAULT   19U    /* 50 kHz trigger for smooth J3 DAC */
#define LOWER_FW_AVG_LOG2_MAX       8U
#define LOWER_FW_AVG_LOG2_DEFAULT   5U     /* 50 kHz / 32 = 1562.5 S/s to ESP32 */
#define LOWER_FW_DRDY_TH_DEFAULT    32U
#define LOWER_FW_STC_POLL_DEFAULT   2U     /* ms between STC32 GET_ADC_ONCE polls */
#define LOWER_FW_STC_TIMEOUT_MS     20U
#define LOWER_FW_PLAIN_READ_LEN     16U
#define LOWER_FW_READ_PAD           16U
#define LOWER_FW_TX_CAPACITY        (LOWER_FIFO_BURST_LEN(LOWER_FIFO_MAX_BURST) + LOWER_FW_READ_PAD)

/* Default DAC scale: 14-bit signed (-8192..+8191) -> 12-bit DAC (0..4095) is 1/4 = 4096 in Q14. */
#define LOWER_CAL_DAC_SCALE_DEFAULT 4096U

typedef struct
{
    void (*apply_acquisition)(void *ctx, bool run, uint16_t rate_div);
    void (*set_drdy)(void *ctx, bool asserted);
    void (*write_dac)(void *ctx, uint16_t dac_sin, uint16_t dac_cos);
    void (*set_head_pwr)(void *ctx, uint8_t mask);
    void (*set_j3_pq)(void *ctx, bool p_triggered, bool q_triggered);
    void (*set_j3_z)(void *ctx, bool asserted);
    void (*apply_enc_ctrl)(void *ctx, uint8_t enc_ctrl, bool clear_cnt);
    void (*uart_send)(void *ctx, bool port_j1, const uint8_t *data, size_t len);
    void *ctx;
} lower_fw_hooks_t;

typedef struct
{
    /* Basic registers */
    uint8_t ctrl;
    uint16_t rate_div;
    uint8_t avg_log2;
    uint8_t drdy_th;
    uint8_t enc_ctrl;
    uint8_t io_status;
    uint8_t head_pwr;
    uint8_t src_sel;
    uint8_t stc_poll_ms;
    uint8_t out_cfg;
    uint8_t ser_cfg;
    bool overflow;
    bool adc_fault;
    bool zero_event;
    lower_power_t power;
    lower_encoder_t encoder;
    lower_ser_stats_t ser_stats;
    lower_cal_params_t cal;

    /* Acquisition state */
    int32_t acc[2];          /* SIN / COS accumulator */
    int32_t last_enc_count;  /* latched on last conversion in averaging group */
    uint16_t acc_count;
    uint32_t seq;
    lower_sample_t latest;

    /* FIFO */
    lower_sample_t fifo[LOWER_FW_FIFO_DEPTH];
    uint32_t fifo_head;
    uint32_t fifo_tail;

    /* STC32 serial host & tunnel */
    adc_debug_parser_t stc_parser;
    uint8_t stc_seq;
    uint8_t stc_pending_seq;
    bool stc_pending;
    uint32_t stc_deadline_ms;
    uint32_t stc_next_poll_ms;

    uint8_t tunnel_tx[ADC_DEBUG_MAX_FRAME_LEN];
    uint8_t tunnel_tx_len;
    bool tunnel_tx_ready;
    uint8_t tunnel_rx[ADC_DEBUG_MAX_FRAME_LEN];
    uint8_t tunnel_rx_len;

    /* Calibration write staging */
    uint8_t cal_buf[LOWER_CAL_PARAMS_LEN];
    bool cal_dirty;

    /* I2C transaction state */
    uint8_t reg_ptr;
    uint8_t burst_request;
    bool acq_dirty;
    bool enc_dirty;
    bool enc_clear_req;
    bool pwr_dirty;
    bool out_dirty;
    bool drdy_asserted;
    uint8_t tx[LOWER_FW_TX_CAPACITY];

    lower_fw_hooks_t hooks;
} lower_fw_t;

void lower_fw_init(lower_fw_t *fw, const lower_fw_hooks_t *hooks);

/*
 * Heydemann 5-parameter real-time calibration.
 * Computes calibrated SIN/COS and 12-bit DAC codes (0..4095, mid=2048).
 */
void lower_cal_apply(const lower_cal_params_t *cal,
                     int16_t raw_sin, int16_t raw_cos,
                     int16_t *cal_sin, int16_t *cal_cos,
                     uint16_t *dac_sin, uint16_t *dac_cos);

/* Called on every TIM6/ADC conversion with signed 14-bit SIN/COS and latched J2 count. */
void lower_fw_push_adc(lower_fw_t *fw, int16_t raw_sin, int16_t raw_cos, int32_t j2_count);

/* Zero/index & IO status events */
void lower_fw_on_j1_zero(lower_fw_t *fw, bool level);
void lower_fw_on_j2_zero(lower_fw_t *fw, int32_t count, bool level);
void lower_fw_set_io_status(lower_fw_t *fw, uint8_t io_status);

/* STC32 serial host: call stc_tick every ~1 ms; feed received bytes per port. */
void lower_fw_stc_tick(lower_fw_t *fw, uint32_t now_ms);
void lower_fw_stc_rx_byte(lower_fw_t *fw, bool port_j1, uint8_t byte);

/* I2C slave events */
void lower_fw_i2c_rx_byte(lower_fw_t *fw, unsigned index, uint8_t value);
void lower_fw_i2c_commit(lower_fw_t *fw);
size_t lower_fw_i2c_prepare_read(lower_fw_t *fw, const uint8_t **data);

void lower_fw_set_power(lower_fw_t *fw, const lower_power_t *power);
void lower_fw_set_adc_fault(lower_fw_t *fw, bool fault);

uint8_t lower_fw_status(const lower_fw_t *fw);
uint32_t lower_fw_fifo_count(const lower_fw_t *fw);

/* Power policy (sealed 5V battery pack) ---------------------------------- */

typedef struct
{
    uint16_t good_mv;
    uint16_t low_mv;
} lower_power_policy_t;

#define LOWER_POWER_POLICY_DEFAULT { .good_mv = 4500U, .low_mv = 4600U }

void lower_power_evaluate(const lower_power_policy_t *policy, uint16_t rail_mv,
                          lower_power_t *out);
uint16_t lower_rail_code_to_mv(int32_t code, uint32_t vref_mv, uint32_t ratio_milli);

#endif
