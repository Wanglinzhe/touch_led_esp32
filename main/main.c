#include "adc_debug_protocol.h"

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/uart_ll.h"
#include "sdkconfig.h"

#include "lissajous_ui.h"
#include "lower_i2c_link.h"
#include "lower_link_crypto.h"
#include "lower_link_protocol.h"
#include "waveshare_rgb_lcd_port.h"

#define STC_UART_PORT             UART_NUM_0
#define STC_UART_TX_GPIO          43
#define STC_UART_RX_GPIO          44
#define STC_UART_BAUD_RATE        460800
#define STC_UART_RX_BUFFER_SIZE   2048
#define STC_UART_TX_BUFFER_SIZE   512

#define ADC_REQUEST_PERIOD_MS     40U
#define ADC_RESPONSE_TIMEOUT_MS   500U
#define ADC_UART_READ_TIMEOUT_MS  20U
#define ADC_TASK_STACK_SIZE       6144U
#define ADC_TASK_PRIORITY         10U

/* STC32 ADC: 12-bit single-ended, 3300 mV reference. */
#define STC_ADC_FULL_SCALE_COUNTS 4095
#define STC_ADC_REF_UV            3300000

/* Lower board register-mode polling. */
#define LOWER_POLL_PERIOD_MS      20U
#define LOWER_TELEM_PERIOD_MS     50U
#define LOWER_POWER_PERIOD_MS     1000U
#define LOWER_RETRY_PERIOD_MS     1000U
#define LOWER_TUNNEL_POLL_MS      2U

static const char *TAG = "adc_host";

static lissajous_ui_counters_t make_counters(uint32_t responses, uint32_t timeouts,
                                             uint32_t crc_errors, uint32_t format_errors,
                                             bool pending)
{
    lissajous_ui_counters_t counters = {
        .response_count = responses,
        .timeout_count = timeouts,
        .crc_error_count = crc_errors,
        .format_error_count = format_errors,
        .request_pending = pending,
    };
    return counters;
}

/* ---------------------------------------------------------------------------
 * Legacy STC frame handling, used by the UART link and by the I2C tunnel.
 * ------------------------------------------------------------------------ */

#if CONFIG_ADC_LINK_STC_UART || CONFIG_ADC_LINK_LOWER_I2C_TUNNEL

static lissajous_sample_t stc_response_to_sample(const adc_debug_response_t *response)
{
    const int32_t x_counts = (int32_t)response->adc11 - (int32_t)response->adc10;
    const int32_t y_counts = (int32_t)response->adc9 - (int32_t)response->adc8;
    lissajous_sample_t sample = {
        .sample_id = response->sample_id,
        .status = response->status,
        .x_uv = (int32_t)(((int64_t)x_counts * STC_ADC_REF_UV) / STC_ADC_FULL_SCALE_COUNTS),
        .y_uv = (int32_t)(((int64_t)y_counts * STC_ADC_REF_UV) / STC_ADC_FULL_SCALE_COUNTS),
        .raw = {response->adc11, response->adc10, response->adc9, response->adc8},
    };
    return sample;
}

static void log_stc_response(const adc_debug_response_t *response)
{
    if (response->status == ADC_DEBUG_STATUS_OK)
    {
        ESP_LOGD(TAG,
                 "ADC sample=%" PRIu16 " seq=%u ADC11=%" PRIu16
                 " ADC10=%" PRIu16 " ADC9=%" PRIu16 " ADC8=%" PRIu16,
                 response->sample_id, (unsigned)response->sequence,
                 response->adc11, response->adc10, response->adc9, response->adc8);
    }
    else
    {
        ESP_LOGW(TAG, "STC command status=%u command=0x%02X sample=%" PRIu16,
                 (unsigned)response->status, (unsigned)response->command,
                 response->sample_id);
    }
}

#endif

#if CONFIG_ADC_LINK_STC_UART

static void stc_uart_init(void)
{
    const uart_config_t config =
    {
        .baud_rate = STC_UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    ESP_ERROR_CHECK(uart_driver_install(STC_UART_PORT,
                                         STC_UART_RX_BUFFER_SIZE,
                                         STC_UART_TX_BUFFER_SIZE,
                                         0,
                                         NULL,
                                         0));
    ESP_ERROR_CHECK(uart_param_config(STC_UART_PORT, &config));
    ESP_ERROR_CHECK(uart_set_pin(STC_UART_PORT,
                                 STC_UART_TX_GPIO,
                                 STC_UART_RX_GPIO,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_flush_input(STC_UART_PORT));
}

static bool send_frame(const uint8_t *frame, size_t length)
{
    const int written = uart_write_bytes(STC_UART_PORT, (const char *)frame, length);
    if (written != (int)length)
    {
        ESP_LOGE(TAG, "UART write failed, expected=%u written=%d", (unsigned)length, written);
        return false;
    }
    return true;
}

static int receive_bytes(uint8_t *buffer, size_t capacity)
{
    return uart_read_bytes(STC_UART_PORT, buffer, capacity,
                           pdMS_TO_TICKS(ADC_UART_READ_TIMEOUT_MS));
}

#elif CONFIG_ADC_LINK_LOWER_I2C_TUNNEL

static bool send_frame(const uint8_t *frame, size_t length)
{
    const esp_err_t ret = lower_i2c_link_tunnel_send(frame, length);
    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG, "tunnel send failed: %s", esp_err_to_name(ret));
        return false;
    }
    return true;
}

static int receive_bytes(uint8_t *buffer, size_t capacity)
{
    size_t length = 0;

    vTaskDelay(pdMS_TO_TICKS(LOWER_TUNNEL_POLL_MS));
    if (lower_i2c_link_tunnel_receive(buffer, capacity, &length) != ESP_OK)
    {
        return 0;
    }
    return (int)length;
}

#endif

#if CONFIG_ADC_LINK_STC_UART || CONFIG_ADC_LINK_LOWER_I2C_TUNNEL

static void stc_frame_task(void *arg)
{
    adc_debug_parser_t parser;
    adc_debug_response_t response;
    uint8_t read_buffer[128];
    uint8_t next_sequence = 0;
    uint8_t pending_sequence = 0;
    bool request_pending = false;
    uint32_t timeout_count = 0;
    uint32_t response_count = 0;
    uint32_t reported_crc_errors = 0;
    TickType_t next_request_tick = xTaskGetTickCount();
    TickType_t response_deadline_tick = 0;

    (void)arg;
    adc_debug_parser_init(&parser);

    while (true)
    {
        TickType_t now = xTaskGetTickCount();
        bool submitted = false;
        int length;
        int index;

        if (!request_pending && !lissajous_ui_is_paused() && (now >= next_request_tick))
        {
            uint8_t frame[ADC_DEBUG_MAX_FRAME_LEN];
            size_t frame_length = 0;

            pending_sequence = next_sequence++;
            if (adc_debug_encode_get_adc(pending_sequence, frame, sizeof(frame), &frame_length) &&
                send_frame(frame, frame_length))
            {
                request_pending = true;
                response_deadline_tick = now + pdMS_TO_TICKS(ADC_RESPONSE_TIMEOUT_MS);
            }
            next_request_tick = now + pdMS_TO_TICKS(ADC_REQUEST_PERIOD_MS);
        }

        length = request_pending ? receive_bytes(read_buffer, sizeof(read_buffer)) : 0;
        if (!request_pending)
        {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        for (index = 0; index < length; index++)
        {
            if (!adc_debug_parser_feed(&parser, read_buffer[index], &response))
            {
                continue;
            }
            if (!request_pending || (response.sequence != pending_sequence))
            {
                ESP_LOGW(TAG, "discarding out-of-sequence response seq=%u pending=%u",
                         (unsigned)response.sequence, (unsigned)pending_sequence);
                continue;
            }
            request_pending = false;
            response_count++;
            {
                const lissajous_sample_t sample = stc_response_to_sample(&response);
                const lissajous_ui_counters_t counters =
                    make_counters(response_count, timeout_count, parser.crc_error_count,
                                  parser.format_error_count, false);
                lissajous_ui_submit_sample(&sample, &counters);
                submitted = true;
            }
            log_stc_response(&response);
        }

        now = xTaskGetTickCount();
        if (request_pending && (now >= response_deadline_tick))
        {
            const lissajous_ui_counters_t counters =
                make_counters(response_count, ++timeout_count, parser.crc_error_count,
                              parser.format_error_count, false);
            request_pending = false;
            ESP_LOGW(TAG, "ADC response timeout seq=%u timeouts=%" PRIu32,
                     (unsigned)pending_sequence, timeout_count);
            lissajous_ui_submit_gap(&counters);
            submitted = true;
        }

        if (parser.crc_error_count >= (reported_crc_errors + 10U))
        {
            reported_crc_errors = parser.crc_error_count;
            ESP_LOGW(TAG, "protocol CRC errors=%" PRIu32 " format errors=%" PRIu32
                     " frames=%" PRIu32 " responses=%" PRIu32,
                     parser.crc_error_count, parser.format_error_count,
                     parser.frame_count, response_count);
        }

        if (!submitted)
        {
            const lissajous_ui_counters_t counters =
                make_counters(response_count, timeout_count, parser.crc_error_count,
                              parser.format_error_count, request_pending);
            lissajous_ui_submit_counters(&counters);
        }
    }
}

#endif

/* ---------------------------------------------------------------------------
 * Lower board register mode: FIFO burst reads over the shared I2C bus.
 * ------------------------------------------------------------------------ */

#if CONFIG_ADC_LINK_LOWER_I2C

/* Fast 256-entry Q15 sine table (0..360 deg) for zero-float polar Lissajous plotting */
static const int16_t k_sin_q15[256] = {
         0,    804,   1608,   2410,   3212,   4011,   4808,   5602,
      6393,   7179,   7962,   8739,   9512,  10278,  11039,  11793,
     12539,  13279,  14010,  14732,  15446,  16151,  16846,  17530,
     18204,  18868,  19519,  20159,  20787,  21403,  22005,  22594,
     23170,  23731,  24279,  24811,  25329,  25832,  26319,  26790,
     27245,  27683,  28105,  28510,  28898,  29268,  29621,  29956,
     30273,  30571,  30852,  31113,  31356,  31580,  31785,  31971,
     32137,  32285,  32412,  32521,  32609,  32678,  32728,  32757,
     32767,  32757,  32728,  32678,  32609,  32521,  32412,  32285,
     32137,  31971,  31785,  31580,  31356,  31113,  30852,  30571,
     30273,  29956,  29621,  29268,  28898,  28510,  28105,  27683,
     27245,  26790,  26319,  25832,  25329,  24811,  24279,  23731,
     23170,  22594,  22005,  21403,  20787,  20159,  19519,  18868,
     18204,  17530,  16846,  16151,  15446,  14732,  14010,  13279,
     12539,  11793,  11039,  10278,   9512,   8739,   7962,   7179,
      6393,   5602,   4808,   4011,   3212,   2410,   1608,    804,
         0,   -804,  -1608,  -2410,  -3212,  -4011,  -4808,  -5602,
     -6393,  -7179,  -7962,  -8739,  -9512, -10278, -11039, -11793,
    -12539, -13279, -14010, -14732, -15446, -16151, -16846, -17530,
    -18204, -18868, -19519, -20159, -20787, -21403, -22005, -22594,
    -23170, -23731, -24279, -24811, -25329, -25832, -26319, -26790,
    -27245, -27683, -28105, -28510, -28898, -29268, -29621, -29956,
    -30273, -30571, -30852, -31113, -31356, -31580, -31785, -31971,
    -32137, -32285, -32412, -32521, -32609, -32678, -32728, -32757,
    -32767, -32757, -32728, -32678, -32609, -32521, -32412, -32285,
    -32137, -31971, -31785, -31580, -31356, -31113, -30852, -30571,
    -30273, -29956, -29621, -29268,  -28898, -28510, -28105, -27683,
    -27245, -26790, -26319, -25832, -25329, -24811, -24279, -23731,
    -23170, -22594, -22005, -21403, -20787, -20159, -19519, -18868,
    -18204, -17530, -16846, -16151, -15446, -14732, -14010, -13279,
    -12539, -11793, -11039, -10278,  -9512,  -8739,  -7962,  -7179,
     -6393,  -5602,  -4808,  -4011,  -3212,  -2410,  -1608,   -804
};

static int32_t sin_q15_interp(uint16_t phase_u16)
{
    const uint8_t idx = (uint8_t)(phase_u16 >> 8);
    const uint8_t frac = (uint8_t)(phase_u16 & 0xFFU);
    const int32_t s0 = k_sin_q15[idx];
    const int32_t s1 = k_sin_q15[(uint8_t)(idx + 1U)];
    return s0 + (((s1 - s0) * (int32_t)frac + 128) >> 8);
}

static lissajous_sample_t polar_to_ui_sample(uint32_t sample_id, uint16_t r_mv, uint16_t phase_u16)
{
    const int32_t s = sin_q15_interp(phase_u16);
    const int32_t c = sin_q15_interp((uint16_t)(phase_u16 + 16384U));
    const int64_t r_uv = (int64_t)r_mv * 1000LL;
    lissajous_sample_t ui_sample = {
        .sample_id = sample_id,
        .status = 0,
        .x_uv = (int32_t)((r_uv * s) >> 15),
        .y_uv = (int32_t)((r_uv * c) >> 15),
        .raw = {r_mv, phase_u16, 0, 0},
    };
    return ui_sample;
}

static lissajous_sample_t lower_to_ui_sample(const lower_sample_t *sample, bool ttl_stc_mode)
{
    if (ttl_stc_mode)
    {
        /* TTL mode: STM32 polls J2 STC32 -> ch0..3 = unsigned 12-bit A+, A-, B+, B- (3.3 V ref). */
        const int32_t x_counts = (int32_t)(uint16_t)sample->ch[0] - (int32_t)(uint16_t)sample->ch[1];
        const int32_t y_counts = (int32_t)(uint16_t)sample->ch[2] - (int32_t)(uint16_t)sample->ch[3];
        lissajous_sample_t ui_sample = {
            .sample_id = sample->seq,
            .status = 0,
            .x_uv = (int32_t)(((int64_t)x_counts * STC_ADC_REF_UV) / STC_ADC_FULL_SCALE_COUNTS),
            .y_uv = (int32_t)(((int64_t)y_counts * STC_ADC_REF_UV) / STC_ADC_FULL_SCALE_COUNTS),
            .raw = {(uint16_t)sample->ch[0], (uint16_t)sample->ch[1],
                    (uint16_t)sample->ch[2], (uint16_t)sample->ch[3]},
        };
        return ui_sample;
    }

    /* 1Vpp mode: J1 differential ADC -> ch0 = SIN, ch1 = COS, ch2/ch3 = J2 count lo/hi.
     * Scale by 2x to match Heidenhain PWM21 Vpp-normalized vector radius (2 * V_J1 = 2/3 * V_ADC_diff). */
    lissajous_sample_t ui_sample = {
        .sample_id = sample->seq,
        .status = 0,
        .x_uv = 2 * lower_code_to_uv(sample->ch[0], CONFIG_LOWER_ADC_LSB_NV,
                                     CONFIG_LOWER_AFE_GAIN_MILLI),
        .y_uv = 2 * lower_code_to_uv(sample->ch[1], CONFIG_LOWER_ADC_LSB_NV,
                                     CONFIG_LOWER_AFE_GAIN_MILLI),
        .raw = {sample->ch[0], sample->ch[1], sample->ch[2], sample->ch[3]},
    };
    return ui_sample;
}

static uint8_t lower_head_pwr_for_mode(uint8_t work_mode, bool debug_entered)
{
    if (!debug_entered)
    {
        return 0U;
    }
    return ((work_mode & LOWER_MODE_TTL) != 0U) ? LOWER_HEAD_PWR_J2 : LOWER_HEAD_PWR_J1;
}

static esp_err_t lower_apply_ui_settings(const lissajous_ui_cmd_t *cfg)
{
    esp_err_t ret;

    ret = lower_i2c_link_set_interp(cfg->interp_1vpp, cfg->interp_ttl);
    if (ret != ESP_OK)
    {
        return ret;
    }
    ret = lower_i2c_link_set_pitch_nm(cfg->pitch_nm);
    if (ret != ESP_OK)
    {
        return ret;
    }
    return lower_i2c_link_set_work_mode(cfg->work_mode);
}

static bool lower_link_connect(uint8_t *out_fw_version,
                               uint8_t *out_work_mode,
                               bool *out_acquiring)
{
    const lower_i2c_link_config_t config = {
        .drdy_gpio = CONFIG_LOWER_DRDY_GPIO,
        .rate_div = CONFIG_LOWER_RATE_DIV,
        .avg_log2 = CONFIG_LOWER_AVG_LOG2,
        .drdy_threshold = CONFIG_LOWER_FIFO_BURST,
        .src_sel = CONFIG_LOWER_SRC_SEL,
    };
    static bool drdy_installed = false;
    lower_i2c_link_config_t effective = config;
    lissajous_ui_cmd_t ui_cfg;
    const bool debug_entered = lissajous_ui_is_debug_entered();
    const bool should_run = debug_entered && lissajous_ui_is_acquiring();
    uint8_t target_head_pwr = 0U;
    uint8_t fw_ver = 0;
    esp_err_t ret;

    if (drdy_installed)
    {
        effective.drdy_gpio = -1;  /* ISR already installed on a previous attempt */
    }
    ret = lower_i2c_link_init(&effective);
    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG, "lower board not ready at 0x%02X: %s",
                 LOWER_I2C_ADDR, esp_err_to_name(ret));
        return false;
    }
    drdy_installed = drdy_installed || (config.drdy_gpio >= 0);

    (void)lower_i2c_link_probe(&fw_ver);
    /* Ensure lower board is stopped before writing locked mode/subdivision registers */
    ret = lower_i2c_link_start(false);
    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG, "lower board stop before config failed: %s", esp_err_to_name(ret));
        return false;
    }

    lissajous_ui_get_settings(&ui_cfg);
    if (fw_ver >= 0x22U)
    {
        ret = lower_apply_ui_settings(&ui_cfg);
        if (ret != ESP_OK)
        {
            ESP_LOGW(TAG, "lower board apply settings failed: %s", esp_err_to_name(ret));
            return false;
        }
    }
    target_head_pwr = lower_head_pwr_for_mode(ui_cfg.work_mode, debug_entered);
    ret = lower_i2c_link_set_head_power(target_head_pwr);
    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG, "lower board set head power failed: %s", esp_err_to_name(ret));
        return false;
    }
    if (should_run)
    {
        ret = lower_i2c_link_start(true);
        if (ret != ESP_OK)
        {
            ESP_LOGW(TAG, "lower board start failed: %s", esp_err_to_name(ret));
            return false;
        }
    }
    if (out_fw_version != NULL)
    {
        *out_fw_version = fw_ver;
    }
    if (out_work_mode != NULL)
    {
        *out_work_mode = ui_cfg.work_mode;
    }
    if (out_acquiring != NULL)
    {
        *out_acquiring = should_run;
    }
    ESP_LOGI(TAG, "lower board online fw=0x%02X state=%s mode=0x%02X hpwr=0x%02X N1=%u Nttl=%u pitch=%unm",
             (unsigned)fw_ver, should_run ? "RUN" : "IDLE", (unsigned)ui_cfg.work_mode,
             (unsigned)target_head_pwr, (unsigned)ui_cfg.interp_1vpp,
             (unsigned)ui_cfg.interp_ttl, (unsigned)ui_cfg.pitch_nm);
    return true;
}

static void lower_log_status_line(bool acquiring, uint8_t fw_version,
                                  const lower_power_t *power, bool power_valid,
                                  const lower_cordic_telem_t *telem, bool telem_valid,
                                  const lower_encoder_t *enc, bool enc_valid,
                                  const lower_sample_t *last_sample, bool sample_valid,
                                  uint32_t rx_cnt, uint32_t bus_err,
                                  uint32_t crc_err, uint32_t gap_cnt)
{
    const bool is_ttl = telem_valid && ((telem->mode_echo & LOWER_MODE_TTL) != 0U);
    const unsigned r_disp_mv = telem_valid
        ? (is_ttl ? (unsigned)((telem->vpp_avg_mv + 1U) / 2U) : (unsigned)telem->vpp_avg_mv)
        : 0U;
    const unsigned z_lvl = enc_valid
        ? (is_ttl ? ((enc->flags & LOWER_ENC_FLAG_J2_Z_LEVEL) ? 1U : 0U)
                  : ((enc->flags & LOWER_ENC_FLAG_J1_Z_LEVEL) ? 1U : 0U))
        : 0U;
    const unsigned z_cnt = enc_valid
        ? (is_ttl ? (unsigned)enc->j2_index_count : (unsigned)enc->j1_z_count)
        : 0U;
    char ph_err_buf[16];
    if (telem_valid && ((telem->signal_quality & LOWER_SIG_PHASE_VALID) != 0U))
    {
        const int e = (int)telem->phase_err_ddeg;
        const int e_abs = (e < 0) ? -e : e;
        (void)snprintf(ph_err_buf, sizeof(ph_err_buf), "%c%d.%ddeg",
                       (e < 0) ? '-' : '+', e_abs / 10, e_abs % 10);
    }
    else
    {
        (void)snprintf(ph_err_buf, sizeof(ph_err_buf), "N/A");
    }
    ESP_LOGI(TAG,
             "STAT state=%s fw=0x%02X vbat=%umV pwr_fl=0x%02X "
             "R=%umV(sinpp=%u,cospp=%u) r_cnt=%u ph_err=%s pos=%" PRId64 "nm cyc=%" PRId32 " "
             "dir=%d q=0x%02X z=(%u,#%u) raw=(%d,%d,%d,%d) rx=%" PRIu32 " bus_err=%" PRIu32 " "
             "crc_err=%" PRIu32 " gap=%" PRIu32,
             acquiring ? "RUN" : "IDLE",
             (unsigned)fw_version,
             power_valid ? (unsigned)power->vbat_mv : 0U,
             power_valid ? (unsigned)power->flags : 0U,
             r_disp_mv,
             telem_valid ? (unsigned)telem->sin_vpp_mv : 0U,
             telem_valid ? (unsigned)telem->cos_vpp_mv : 0U,
             telem_valid ? (unsigned)telem->radius_counts : 0U,
             ph_err_buf,
             telem_valid ? telem->pos_nm : 0LL,
             telem_valid ? telem->cycles_1vpp : 0,
             telem_valid ? (int)(is_ttl ? telem->dir_ttl : telem->dir_1vpp) : 0,
             telem_valid ? (unsigned)telem->signal_quality : 0U,
             z_lvl, z_cnt,
             sample_valid ? (int)last_sample->ch[0] : 0,
             sample_valid ? (int)last_sample->ch[1] : 0,
             sample_valid ? (int)last_sample->ch[2] : 0,
             sample_valid ? (int)last_sample->ch[3] : 0,
             rx_cnt, bus_err, crc_err, gap_cnt);
}

#if !CONFIG_LOWER_LINK_UART_SIM
static char poll_diag_console_cmd(void)
{
    uart_dev_t *const hw = UART_LL_GET_HW(UART_NUM_0);
    if (uart_ll_get_rxfifo_len(hw) == 0U)
    {
        return '\0';
    }
    uint8_t ch = 0U;
    uart_ll_read_rxfifo(hw, &ch, 1U);
    return (char)ch;
}
#endif

static void lower_register_task(void *arg)
{
    static lower_sample_t samples[LOWER_FIFO_MAX_BURST];
    lower_power_t last_power = {0};
    lower_cordic_telem_t last_telem = {0};
    lower_encoder_t last_enc = {0};
    lower_ttl_wave_t last_ttl_wave = {0};
    lower_sample_t last_sample = {0};
    bool power_valid = false;
    bool telem_valid = false;
    bool enc_valid = false;
    bool ttl_wave_valid = false;
    bool sample_valid = false;
    uint32_t response_count = 0;
    uint32_t bus_error_count = 0;
    uint32_t crc_error_count = 0;
    uint32_t gap_count = 0;
    uint32_t expected_seq = 0;
    bool have_expected = false;
    bool online = false;
    bool acquiring = false;
    uint8_t fw_version = 0;
    uint8_t active_work_mode = LOWER_MODE_1VPP | LOWER_MODE_CAL_OUT_EN;
    TickType_t next_power_tick = 0;
    TickType_t next_telem_tick = 0;
    TickType_t next_stat_tick = 0;

    (void)arg;

    while (true)
    {
        lissajous_ui_counters_t counters;
        lissajous_ui_cmd_t cmd;
        uint8_t status = 0;
        uint16_t fifo_count = 0;
        unsigned sample_count = 0;
        unsigned requested;
        unsigned index;
        esp_err_t ret;

        if (!online)
        {
            online = lower_link_connect(&fw_version, &active_work_mode, &acquiring);
            have_expected = false;
            lissajous_ui_submit_link_state(online, fw_version);
            if (!online)
            {
                lissajous_ui_submit_power(NULL, false);
                lissajous_ui_submit_telem(NULL, false);
                lissajous_ui_submit_encoder(NULL, false);
                lissajous_ui_submit_ttl_wave(NULL, false);
                lissajous_ui_submit_stc_p2(NULL, false);
                enc_valid = false;
                ttl_wave_valid = false;
                vTaskDelay(pdMS_TO_TICKS(LOWER_RETRY_PERIOD_MS));
                continue;
            }
            next_power_tick = xTaskGetTickCount();
            next_telem_tick = xTaskGetTickCount();
            next_stat_tick = xTaskGetTickCount() + pdMS_TO_TICKS(500U);
        }

#if !CONFIG_LOWER_LINK_UART_SIM
        {
            const char diag_ch = poll_diag_console_cmd();
            if ((diag_ch == 's') || (diag_ch == 'S'))
            {
                ESP_LOGI(TAG, "CMD: START acquisition");
                (void)lissajous_ui_request_start();
            }
            else if ((diag_ch == 'p') || (diag_ch == 'P'))
            {
                ESP_LOGI(TAG, "CMD: STOP acquisition");
                (void)lissajous_ui_request_stop();
            }
            else if ((diag_ch == 'z') || (diag_ch == 'Z'))
            {
                ESP_LOGI(TAG, "CMD: ZERO position");
                (void)lissajous_ui_request_zero();
            }
            else if ((diag_ch == 'r') || (diag_ch == 'R'))
            {
                ESP_LOGI(TAG, "CMD: RESET amp stats");
                (void)lissajous_ui_request_reset_amp();
            }
            else if (diag_ch == '1')
            {
                ESP_LOGI(TAG, "CMD: SELECT mode 1Vpp");
                (void)lissajous_ui_request_select_mode(false);
            }
            else if (diag_ch == '2')
            {
                ESP_LOGI(TAG, "CMD: SELECT mode TTL");
                (void)lissajous_ui_request_select_mode(true);
            }
            else if ((diag_ch == 'e') || (diag_ch == 'E'))
            {
                ESP_LOGI(TAG, "CMD: ENTER DEBUG (confirm)");
                (void)lissajous_ui_request_enter_debug();
            }
            else if ((diag_ch == 'b') || (diag_ch == 'B'))
            {
                ESP_LOGI(TAG, "CMD: EXIT DEBUG -> Setup");
                (void)lissajous_ui_request_exit_debug();
            }
            else if ((diag_ch == 'x') || (diag_ch == 'X'))
            {
                uint8_t ser_cfg = 0U;
                if (lower_i2c_link_read_ser_cfg(&ser_cfg) == ESP_OK)
                {
                    const uint8_t next_cfg = (uint8_t)(ser_cfg ^ LOWER_SER_CFG_SWAP_TXRX);
                    if (lower_i2c_link_set_ser_cfg(next_cfg) == ESP_OK)
                    {
                        ESP_LOGI(TAG, "CMD: TOGGLE UART TX/RX SWAP ser_cfg=0x%02X -> 0x%02X",
                                 (unsigned)ser_cfg, (unsigned)next_cfg);
                    }
                    else
                    {
                        ESP_LOGW(TAG, "CMD: set ser_cfg failed");
                    }
                }
                else
                {
                    ESP_LOGW(TAG, "CMD: read ser_cfg failed");
                }
            }
            else if ((diag_ch == 'g') || (diag_ch == 'G'))
            {
                if (fw_version < 0x27U)
                {
                    ESP_LOGW(TAG, "CMD: STC_P2 requires FW >= 0x27 (got 0x%02X)", (unsigned)fw_version);
                }
                else
                {
                    lower_stc_p2_t p2 = {0};
                    esp_err_t p2_ret = lower_i2c_link_write_stc_p2(
                        LOWER_STC_P2_CMD_QUERY | LOWER_STC_P2_PORT_AUTO, STC_P2_DEFAULT_MASK);
                    if (p2_ret == ESP_OK)
                    {
                        for (int attempt = 0; attempt < 15; ++attempt)
                        {
                            vTaskDelay(pdMS_TO_TICKS(15U));
                            p2_ret = lower_i2c_link_read_stc_p2(&p2);
                            if ((p2_ret != ESP_OK) || ((p2.state & LOWER_STC_P2_ST_BUSY) == 0U))
                            {
                                break;
                            }
                        }
                    }
                    if (p2_ret == ESP_OK)
                    {
                        ESP_LOGI(TAG, "STC_P2 cur=0x%02X ee=0x%02X st=0x%02X stc_st=0x%02X seq=%u port=J%u",
                                 (unsigned)p2.current_mask, (unsigned)p2.eeprom_mask,
                                 (unsigned)p2.state, (unsigned)p2.stc_status,
                                 (unsigned)p2.ack_seq, p2.active_port ? 1U : 2U);
                        lissajous_ui_submit_stc_p2(&p2, true);
                    }
                    else
                    {
                        ESP_LOGW(TAG, "STC_P2 query failed: %s", esp_err_to_name(p2_ret));
                    }
                }
            }
            else if ((diag_ch == 't') || (diag_ch == 'T'))
            {
                static const uint8_t k_addrs[] = { 0x14U, 0x24U, 0x38U, 0x42U, 0x5DU };
                bool ack_5d = false, ack_14 = false;
                ESP_LOGI(TAG, "I2C0 probe:");
                for (size_t k = 0U; k < (sizeof(k_addrs) / sizeof(k_addrs[0])); ++k)
                {
                    const uint8_t a = k_addrs[k];
                    const esp_err_t pr = waveshare_i2c_probe_addr(a);
                    ESP_LOGI(TAG, "  0x%02X: %s", (unsigned)a, (pr == ESP_OK) ? "ACK" : esp_err_to_name(pr));
                    if (a == 0x5DU && pr == ESP_OK) { ack_5d = true; }
                    if (a == 0x14U && pr == ESP_OK) { ack_14 = true; }
                }
                if (!ack_5d && !ack_14)
                {
                    ESP_LOGW(TAG, "GT911 missing (0x5D/0x14 NACK), issuing HW reset...");
                    (void)waveshare_touch_hw_reset(0x5DU);
                    ESP_LOGI(TAG, "  re-probe 0x5D: %s, 0x14: %s",
                             (waveshare_i2c_probe_addr(0x5DU) == ESP_OK) ? "ACK" : "NACK",
                             (waveshare_i2c_probe_addr(0x14U) == ESP_OK) ? "ACK" : "NACK");
                }
            }
            else if ((diag_ch == 'i') || (diag_ch == 'I'))
            {
                uint8_t io_st = 0U;
                uint8_t hpwr = 0U;
                uint8_t wm = 0U;
                uint8_t ser_cfg = 0U;
                lower_ser_stats_t ser_st = {0};
                uint16_t n1 = 0U, nttl = 0U, pitch = 0U;
                if (lower_i2c_link_read_power(&last_power) == ESP_OK)
                {
                    power_valid = true;
                }
                if (fw_version >= 0x22U &&
                    lower_i2c_link_read_cordic_telem(&last_telem) == ESP_OK)
                {
                    telem_valid = true;
                }
                if (fw_version >= 0x22U &&
                    lower_i2c_link_read_encoder(&last_enc) == ESP_OK)
                {
                    enc_valid = true;
                }
                (void)lower_i2c_link_read_io_status(&io_st);
                (void)lower_i2c_link_read_head_power(&hpwr);
                (void)lower_i2c_link_read_work_mode(&wm, &n1, &nttl, &pitch);
                if (fw_version >= 0x25U &&
                    ((wm & LOWER_MODE_TTL) != 0U) &&
                    lower_i2c_link_read_ttl_wave(&last_ttl_wave) == ESP_OK)
                {
                    ttl_wave_valid = true;
                }
                (void)lower_i2c_link_read_ser_stats(&ser_st);
                (void)lower_i2c_link_read_ser_cfg(&ser_cfg);
                ESP_LOGI(TAG, "INFO io=0x%02X hpwr=0x%02X mode=0x%02X N1=%u Nttl=%u pitch=%unm",
                         (unsigned)io_st, (unsigned)hpwr, (unsigned)wm, (unsigned)n1,
                         (unsigned)nttl, (unsigned)pitch);
                ESP_LOGI(TAG, "SER ok=%" PRIu32 " to=%" PRIu32 " crc=%" PRIu32 " fmt=%" PRIu32 " cfg=0x%02X",
                         ser_st.ok_count, ser_st.timeout_count,
                         ser_st.crc_error_count, ser_st.format_error_count,
                         (unsigned)ser_cfg);
                if (enc_valid)
                {
                    ESP_LOGI(TAG, "ENC j2_cnt=%" PRId32 " j2_z_pos=%" PRId32 " j2_z_cnt=%u "
                                  "j1_z_cnt=%u j1_z_r=%umV j1_z_ph=%u flags=0x%02X",
                             last_enc.j2_count, last_enc.j2_index_pos,
                             (unsigned)last_enc.j2_index_count,
                             (unsigned)last_enc.j1_z_count,
                             (unsigned)(last_enc.j1_z_seq >> 16),
                             (unsigned)(last_enc.j1_z_seq & 0xFFFFU),
                             (unsigned)last_enc.flags);
                }
                if (ttl_wave_valid)
                {
                    const int dph = (int)last_ttl_wave.phase_diff_ddeg;
                    const int dph_frac = (dph < 0) ? -(dph % 10) : (dph % 10);
                    ESP_LOGI(TAG, "TTL_WAVE dPh=%d.%ddeg DA=%u.%u%% DB=%u.%u%% vel=%" PRId32 "Hz Fs=%" PRIu32 "Hz flags=0x%02X",
                             dph / 10, dph_frac,
                             (unsigned)(last_ttl_wave.duty_a_permille / 10U),
                             (unsigned)(last_ttl_wave.duty_a_permille % 10U),
                             (unsigned)(last_ttl_wave.duty_b_permille / 10U),
                             (unsigned)(last_ttl_wave.duty_b_permille % 10U),
                             last_ttl_wave.vel_edges_s,
                             last_ttl_wave.sample_rate_hz,
                             (unsigned)last_ttl_wave.flags);
                }
                lower_log_status_line(acquiring, fw_version, &last_power, power_valid,
                                      &last_telem, telem_valid, &last_enc, enc_valid,
                                      &last_sample, sample_valid,
                                      response_count, bus_error_count, crc_error_count, gap_count);
                {
                    lissajous_touch_diag_t td;
                    lissajous_ui_get_touch_diag(&td);
                    ESP_LOGI(TAG, "TOUCH reg=%u addr=0x%02X ok=%" PRIu32 " err=%" PRIu32 " rec=%" PRIu32
                             " press=%" PRIu32 " last=(%d,%d) p=%u ui_ticks=%" PRIu32,
                             td.registered ? 1U : 0U, (unsigned)td.i2c_addr,
                             td.read_ok, td.read_err, td.recover_cnt,
                             td.press_cnt, (int)td.last_x, (int)td.last_y,
                             td.pressed ? 1U : 0U, td.ui_timer_ticks);
                }
            }
        }
#endif

        /* Handle touchscreen control commands immediately */
        while (lissajous_ui_pop_command(&cmd))
        {
            if (fw_version < 0x22U)
            {
                continue;
            }
            switch (cmd.kind)
            {
            case UI_CMD_APPLY_CONFIG:
                /* Type (1Vpp/TTL), CalOut & Subdivision N can ONLY be changed while stopped */
                if (!acquiring)
                {
                    ret = lower_apply_ui_settings(&cmd);
                    if (ret == ESP_OK)
                    {
                        const uint8_t pwr = lower_head_pwr_for_mode(cmd.work_mode,
                                                                    lissajous_ui_is_debug_entered());
                        ret = lower_i2c_link_set_head_power(pwr);
                        if (ret == ESP_OK)
                        {
                            active_work_mode = cmd.work_mode;
                            next_telem_tick = 0;
                            ESP_LOGI(TAG, "ENTER DEBUG mode=0x%02X hpwr=0x%02X",
                                     (unsigned)cmd.work_mode, (unsigned)pwr);
                        }
                    }
                    if (ret == ESP_ERR_INVALID_CRC)
                    {
                        online = false;
                        lissajous_ui_submit_link_state(false, 0);
                    }
                }
                break;
            case UI_CMD_EXIT_DEBUG:
            {
                const esp_err_t ret_stop = lower_i2c_link_start(false);
                const esp_err_t ret_pwr = lower_i2c_link_set_head_power(0U);
                acquiring = false;
                have_expected = false;
                next_telem_tick = 0;
                ESP_LOGI(TAG, "EXIT DEBUG -> Setup hpwr=0x00");
                if ((ret_stop == ESP_ERR_INVALID_CRC) || (ret_pwr == ESP_ERR_INVALID_CRC))
                {
                    online = false;
                    lissajous_ui_submit_link_state(false, 0);
                }
                break;
            }
            case UI_CMD_START_ACQ:
                (void)lower_i2c_link_start(false);
                ret = lower_apply_ui_settings(&cmd);
                if (ret == ESP_OK)
                {
                    const uint8_t pwr = lower_head_pwr_for_mode(cmd.work_mode,
                                                                lissajous_ui_is_debug_entered());
                    ret = lower_i2c_link_set_head_power(pwr);
                }
                if (ret == ESP_OK)
                {
                    active_work_mode = cmd.work_mode;
                    ret = lower_i2c_link_start(true);
                }
                if (ret == ESP_OK)
                {
                    acquiring = true;
                    have_expected = false;
                    next_telem_tick = 0;
                }
                else
                {
                    online = false;
                    lissajous_ui_submit_link_state(false, 0);
                }
                break;
            case UI_CMD_STOP_ACQ:
                ret = lower_i2c_link_start(false);
                acquiring = false;
                have_expected = false;
                next_telem_tick = 0;
                if (ret == ESP_ERR_INVALID_CRC)
                {
                    online = false;
                    lissajous_ui_submit_link_state(false, 0);
                }
                break;
            case UI_CMD_ZERO_POSITION:
                ret = lower_i2c_link_zero_position(active_work_mode);
                if (ret == ESP_OK)
                {
                    next_telem_tick = 0;
                }
                break;
            case UI_CMD_RESET_AMP_STATS:
                ret = lower_i2c_link_reset_amp_stats(active_work_mode);
                if (ret == ESP_OK)
                {
                    next_telem_tick = 0;
                }
                break;
            case UI_CMD_STC_P2_QUERY:
            case UI_CMD_STC_P2_APPLY:
            case UI_CMD_STC_P2_SAVE:
            case UI_CMD_STC_P2_RESET:
                if (fw_version >= 0x27U)
                {
                    const uint8_t p2_cmd =
                        (cmd.kind == UI_CMD_STC_P2_QUERY) ? LOWER_STC_P2_CMD_QUERY :
                        (cmd.kind == UI_CMD_STC_P2_APPLY) ? LOWER_STC_P2_CMD_APPLY :
                        (cmd.kind == UI_CMD_STC_P2_SAVE)  ? LOWER_STC_P2_CMD_SAVE  :
                                                            LOWER_STC_P2_CMD_RESET;
                    lower_stc_p2_t p2 = {0};
                    ret = lower_i2c_link_write_stc_p2(
                        (uint8_t)(p2_cmd | LOWER_STC_P2_PORT_AUTO), cmd.stc_p2_mask);
                    if (ret == ESP_OK)
                    {
                        for (int attempt = 0; attempt < 15; ++attempt)
                        {
                            vTaskDelay(pdMS_TO_TICKS(15U));
                            ret = lower_i2c_link_read_stc_p2(&p2);
                            if ((ret != ESP_OK) || ((p2.state & LOWER_STC_P2_ST_BUSY) == 0U))
                            {
                                break;
                            }
                        }
                    }
                    if (ret == ESP_OK)
                    {
                        lissajous_ui_submit_stc_p2(&p2, true);
                        ESP_LOGI(TAG, "STC_P2 cmd=%u cur=0x%02X ee=0x%02X st=0x%02X stc_st=0x%02X port=J%u",
                                 (unsigned)p2_cmd, (unsigned)p2.current_mask,
                                 (unsigned)p2.eeprom_mask, (unsigned)p2.state,
                                 (unsigned)p2.stc_status, p2.active_port ? 1U : 2U);
                    }
                    else if (ret == ESP_ERR_INVALID_CRC)
                    {
                        online = false;
                        lissajous_ui_submit_link_state(false, 0);
                    }
                    else
                    {
                        p2.state = LOWER_STC_P2_ST_ERROR;
                        lissajous_ui_submit_stc_p2(&p2, true);
                    }
                }
                else
                {
                    lower_stc_p2_t p2 = { .state = LOWER_STC_P2_ST_UNSUPPORTED };
                    lissajous_ui_submit_stc_p2(&p2, true);
                }
                break;
            default:
                break;
            }
        }
        if (!online)
        {
            continue;
        }

        /* Poll telemetry & encoder every 50 ms on Debug view (RUN/IDLE), 250 ms on Setup */
        if ((fw_version >= 0x22U) && (xTaskGetTickCount() >= next_telem_tick))
        {
            lower_cordic_telem_t telem;
            const uint32_t period_ms = (acquiring || lissajous_ui_is_debug_entered()) ? LOWER_TELEM_PERIOD_MS : 250U;
            next_telem_tick = xTaskGetTickCount() + pdMS_TO_TICKS(period_ms);
            ret = lower_i2c_link_read_cordic_telem(&telem);
            if (ret == ESP_OK)
            {
                lower_encoder_t enc;
                esp_err_t enc_ret;
                last_telem = telem;
                telem_valid = true;
                lissajous_ui_submit_telem(&telem, true);
                enc_ret = lower_i2c_link_read_encoder(&enc);
                if (enc_ret == ESP_OK)
                {
                    last_enc = enc;
                    enc_valid = true;
                    lissajous_ui_submit_encoder(&enc, true);
                }
                else if (enc_ret == ESP_ERR_INVALID_CRC)
                {
                    crc_error_count++;
                    online = false;
                    lissajous_ui_submit_link_state(false, 0);
                    continue;
                }
                if ((fw_version >= 0x25U) && ((active_work_mode & LOWER_MODE_TTL) != 0U))
                {
                    lower_ttl_wave_t tw;
                    if (lower_i2c_link_read_ttl_wave(&tw) == ESP_OK)
                    {
                        last_ttl_wave = tw;
                        ttl_wave_valid = true;
                        lissajous_ui_submit_ttl_wave(&tw, true);
                    }
                }
            }
            else if (ret == ESP_ERR_INVALID_CRC)
            {
                crc_error_count++;
                online = false;  /* Session reset (e.g. lower board rebooted): re-handshake & re-apply UI config */
                lissajous_ui_submit_link_state(false, 0);
                continue;
            }
            else
            {
                bus_error_count++;
                if ((bus_error_count % 10U) == 0U)
                {
                    online = false;
                    lissajous_ui_submit_link_state(false, 0);
                    continue;
                }
            }
        }

        if (!acquiring)
        {
            if (xTaskGetTickCount() >= next_power_tick)
            {
                lower_power_t power;
                next_power_tick = xTaskGetTickCount() + pdMS_TO_TICKS(LOWER_POWER_PERIOD_MS);
                ret = lower_i2c_link_read_power(&power);
                if (ret == ESP_OK)
                {
                    last_power = power;
                    power_valid = true;
                }
                lissajous_ui_submit_power(&power, ret == ESP_OK);
            }
            if (xTaskGetTickCount() >= next_stat_tick)
            {
                next_stat_tick = xTaskGetTickCount() + pdMS_TO_TICKS(2000U);
                lower_log_status_line(acquiring, fw_version, &last_power, power_valid,
                                      &last_telem, telem_valid, &last_enc, enc_valid,
                                      &last_sample, sample_valid,
                                      response_count, bus_error_count, crc_error_count, gap_count);
                {
                    lissajous_touch_diag_t td;
                    lissajous_ui_get_touch_diag(&td);
                    ESP_LOGI(TAG, "TOUCH reg=%u addr=0x%02X ok=%" PRIu32 " err=%" PRIu32 " rec=%" PRIu32
                             " press=%" PRIu32 " last=(%d,%d) p=%u ui_ticks=%" PRIu32,
                             td.registered ? 1U : 0U, (unsigned)td.i2c_addr,
                             td.read_ok, td.read_err, td.recover_cnt,
                             td.press_cnt, (int)td.last_x, (int)td.last_y,
                             td.pressed ? 1U : 0U, td.ui_timer_ticks);
                }
            }
            vTaskDelay(pdMS_TO_TICKS(LOWER_POLL_PERIOD_MS));
            continue;
        }

        (void)lower_i2c_link_wait_drdy(LOWER_POLL_PERIOD_MS);

        ret = lower_i2c_link_read_status(&status, &fifo_count);
        if (ret != ESP_OK)
        {
            if (ret == ESP_ERR_INVALID_CRC)
            {
                crc_error_count++;
                online = false;  /* Encrypted session invalidated: force full reconnect & config resync */
                lissajous_ui_submit_link_state(false, 0);
            }
            else
            {
                bus_error_count++;
                if ((bus_error_count % 10U) == 0U)
                {
                    online = false;  /* re-probe and re-configure */
                    lissajous_ui_submit_link_state(false, 0);
                }
            }
            counters = make_counters(response_count, bus_error_count, crc_error_count,
                                     gap_count, false);
            lissajous_ui_submit_gap(&counters);
            continue;
        }

        if ((status & LOWER_STATUS_RUNNING) == 0U)
        {
            ESP_LOGW(TAG, "lower board stopped unexpectedly (status=0x%02X), re-syncing", status);
            online = false;
            lissajous_ui_submit_link_state(false, 0);
            continue;
        }

        if (status & LOWER_STATUS_FIFO_OVERFLOW)
        {
            gap_count++;
            have_expected = false;
            ESP_LOGW(TAG, "lower FIFO overflow, clearing");
            (void)lower_i2c_link_start(true);
            counters = make_counters(response_count, bus_error_count, crc_error_count,
                                     gap_count, false);
            lissajous_ui_submit_gap(&counters);
            continue;
        }

        while (fifo_count > 0U)
        {
            const bool is_ttl_stc = ((active_work_mode & LOWER_MODE_TTL) != 0U) ||
                                    ((fw_version < 0x22U) &&
                                     ((CONFIG_LOWER_SRC_SEL == 1) || (CONFIG_LOWER_SRC_SEL == 2)));
            requested = (fifo_count > CONFIG_LOWER_FIFO_BURST) ?
                        CONFIG_LOWER_FIFO_BURST : fifo_count;
            ret = lower_i2c_link_read_fifo(requested, samples, &sample_count);
            if (ret == ESP_ERR_INVALID_CRC)
            {
                crc_error_count++;
                have_expected = false;
                counters = make_counters(response_count, bus_error_count, crc_error_count,
                                         gap_count, false);
                lissajous_ui_submit_gap(&counters);
                break;
            }
            if (ret != ESP_OK)
            {
                bus_error_count++;
                have_expected = false;
                break;
            }
            for (index = 0; index < sample_count; index++)
            {
                if (have_expected && (samples[index].seq != expected_seq))
                {
                    gap_count++;
                    counters = make_counters(response_count, bus_error_count,
                                             crc_error_count, gap_count, false);
                    lissajous_ui_submit_gap(&counters);
                }
                expected_seq = samples[index].seq + 1U;
                have_expected = true;
                last_sample = samples[index];
                sample_valid = true;
                response_count++;
                counters = make_counters(response_count, bus_error_count, crc_error_count,
                                         gap_count, false);

                if (fw_version >= 0x25U)
                {
                    const lissajous_sample_t pt0 = polar_to_ui_sample(
                        samples[index].seq * 2U,
                        (uint16_t)samples[index].ch[0],
                        (uint16_t)samples[index].ch[1]);
                    const lissajous_sample_t pt1 = polar_to_ui_sample(
                        samples[index].seq * 2U + 1U,
                        (uint16_t)samples[index].ch[2],
                        (uint16_t)samples[index].ch[3]);
                    lissajous_ui_submit_sample(&pt0, &counters);
                    lissajous_ui_submit_sample(&pt1, &counters);
                }
                else
                {
                    const lissajous_sample_t ui_sample = lower_to_ui_sample(&samples[index], is_ttl_stc);
                    lissajous_ui_submit_sample(&ui_sample, &counters);
                }
            }
            if (sample_count < requested)
            {
                break;
            }
            fifo_count = (uint16_t)(fifo_count - sample_count);
        }

        if (xTaskGetTickCount() >= next_power_tick)
        {
            lower_power_t power;

            next_power_tick = xTaskGetTickCount() + pdMS_TO_TICKS(LOWER_POWER_PERIOD_MS);
            ret = lower_i2c_link_read_power(&power);
            if (ret == ESP_OK)
            {
                last_power = power;
                power_valid = true;
            }
            lissajous_ui_submit_power(&power, ret == ESP_OK);
        }

        if (xTaskGetTickCount() >= next_stat_tick)
        {
            next_stat_tick = xTaskGetTickCount() + pdMS_TO_TICKS(2000U);
            lower_log_status_line(acquiring, fw_version, &last_power, power_valid,
                                  &last_telem, telem_valid, &last_enc, enc_valid,
                                  &last_sample, sample_valid,
                                  response_count, bus_error_count, crc_error_count, gap_count);
        }

        counters = make_counters(response_count, bus_error_count, crc_error_count,
                                 gap_count, false);
        lissajous_ui_submit_counters(&counters);
    }
}

#endif

void app_main(void)
{
#if CONFIG_ADC_LINK_STC_UART
    static const lissajous_ui_config_t ui_config = {
        .title = "STC ADC  Lissajous 1:1",
        .raw_names = {"ADC11", "ADC10", "ADC9", "ADC8"},
        .show_power = false,
        .enable_lower_controls = false,
        .initial_work_mode = LOWER_MODE_TTL,
        .initial_interp_1vpp = LOWER_INTERP_1VPP_DEFAULT,
        .initial_interp_ttl = LOWER_INTERP_TTL_DEFAULT,
        .pitch_nm = LOWER_PITCH_NM_DEFAULT,
    };
#elif CONFIG_ADC_LINK_LOWER_I2C && ((CONFIG_LOWER_SRC_SEL == 1) || (CONFIG_LOWER_SRC_SEL == 2))
    static const lissajous_ui_config_t ui_config = {
        .title = "GRATING TESTER  [TTL]",
        .raw_names = {"A+", "A-", "B+", "B-"},
        .show_power = true,
        .enable_lower_controls = true,
        .initial_work_mode = LOWER_MODE_TTL,
        .initial_interp_1vpp = LOWER_INTERP_1VPP_DEFAULT,
        .initial_interp_ttl = LOWER_INTERP_TTL_DEFAULT,
        .pitch_nm = LOWER_PITCH_NM_DEFAULT,
    };
#else
    static const lissajous_ui_config_t ui_config = {
        .title = "GRATING TESTER  [1Vpp]",
        .raw_names = {"SIN", "COS", "ENCL", "ENCH"},
        .show_power = true,
        .enable_lower_controls = true,
        .initial_work_mode = LOWER_MODE_1VPP | LOWER_MODE_CAL_OUT_EN,
        .initial_interp_1vpp = LOWER_INTERP_1VPP_DEFAULT,
        .initial_interp_ttl = LOWER_INTERP_TTL_DEFAULT,
        .pitch_nm = LOWER_PITCH_NM_DEFAULT,
    };
#endif

    if (!adc_debug_protocol_self_test() || !lower_link_crypto_self_test())
    {
        ESP_LOGE(TAG, "protocol/crypto self-test failed");
        return;
    }

    esp_lcd_panel_handle_t panel_handle = NULL;
    esp_lcd_touch_handle_t touch_handle = NULL;
    esp_err_t lcd_ret = waveshare_esp32_s3_rgb_lcd_init(
        ESP_LV_ADAPTER_TEAR_AVOID_MODE_TRIPLE_PARTIAL,
        ESP_LV_ADAPTER_ROTATE_0,
        &panel_handle,
        &touch_handle);
    if (lcd_ret != ESP_OK) {
        ESP_LOGE(TAG, "LCD init failed: %s", esp_err_to_name(lcd_ret));
    } else {
        lcd_ret = lissajous_ui_init(panel_handle, touch_handle, &ui_config);
        if (lcd_ret != ESP_OK) {
            ESP_LOGE(TAG, "UI init failed: %s", esp_err_to_name(lcd_ret));
        }
        /* Wait >1 VSYNC (~40 ms at ~38 Hz) so the RGB glass has latched frame 1
         * of the dark #081020 boot splash before turning on the backlight. */
        vTaskDelay(pdMS_TO_TICKS(50));
        lcd_ret = waveshare_rgb_lcd_backlight_on();
        if (lcd_ret != ESP_OK) {
            ESP_LOGW(TAG, "backlight failed: %s", esp_err_to_name(lcd_ret));
        }
    }

#if CONFIG_STC_DIAGNOSTIC_UART
    ESP_LOGW(TAG,
             "diagnostic UART mode: binary ADC task disabled, "
             "RGB/LVGL logs are routed to UART0");
#elif CONFIG_ADC_LINK_STC_UART
    stc_uart_init();
    ESP_LOGI(TAG, "STC ADC host ready UART%u TX=GPIO%d RX=GPIO%d baud=%d",
             (unsigned)STC_UART_PORT, STC_UART_TX_GPIO, STC_UART_RX_GPIO,
             STC_UART_BAUD_RATE);
    ESP_LOGI(TAG, "STC wiring: ESP TX GPIO%d -> STC RX P3.0, "
             "ESP RX GPIO%d <- STC TX P3.1, common GND",
             STC_UART_TX_GPIO, STC_UART_RX_GPIO);
    xTaskCreate(stc_frame_task, "stc_adc_uart", ADC_TASK_STACK_SIZE, NULL,
                ADC_TASK_PRIORITY, NULL);
#elif CONFIG_ADC_LINK_LOWER_I2C_TUNNEL
    ESP_ERROR_CHECK(waveshare_i2c_bus_init());
    ESP_LOGI(TAG, "lower board I2C tunnel mode, addr 0x%02X on SDA=GPIO%d SCL=GPIO%d",
             LOWER_I2C_ADDR, I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO);
    xTaskCreate(stc_frame_task, "lower_tunnel", ADC_TASK_STACK_SIZE, NULL,
                ADC_TASK_PRIORITY, NULL);
#else
    ESP_LOGI(TAG, "lower board I2C register mode, addr 0x%02X on SDA=GPIO%d SCL=GPIO%d, "
             "DRDY=GPIO%d", LOWER_I2C_ADDR, I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO,
             CONFIG_LOWER_DRDY_GPIO);
    xTaskCreate(lower_register_task, "lower_i2c", ADC_TASK_STACK_SIZE, NULL,
                ADC_TASK_PRIORITY, NULL);
#endif
}
