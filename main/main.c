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
#include "sdkconfig.h"

#include "lissajous_ui.h"
#include "lower_i2c_link.h"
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

static lissajous_sample_t lower_to_ui_sample(const lower_sample_t *sample)
{
#if (CONFIG_LOWER_SRC_SEL == 1) || (CONFIG_LOWER_SRC_SEL == 2)
    /* STC32 serial source: ch0..3 = unsigned 12-bit A+, A-, B+, B- (3.3 V ref). */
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
#else
    /* J1 differential ADC: ch0 = SIN, ch1 = COS, ch2/ch3 = J2 count lo/hi. */
    lissajous_sample_t ui_sample = {
        .sample_id = sample->seq,
        .status = 0,
        .x_uv = lower_code_to_uv(sample->ch[0], CONFIG_LOWER_ADC_LSB_NV,
                                 CONFIG_LOWER_AFE_GAIN_MILLI),
        .y_uv = lower_code_to_uv(sample->ch[1], CONFIG_LOWER_ADC_LSB_NV,
                                 CONFIG_LOWER_AFE_GAIN_MILLI),
        .raw = {sample->ch[0], sample->ch[1], sample->ch[2], sample->ch[3]},
    };
#endif
    return ui_sample;
}

static bool lower_link_connect(void)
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
    ret = lower_i2c_link_start(true);
    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG, "lower board start failed: %s", esp_err_to_name(ret));
        return false;
    }
    ESP_LOGI(TAG, "lower board online, src=%d rate_div=%d avg=2^%d burst=%d",
             CONFIG_LOWER_SRC_SEL, CONFIG_LOWER_RATE_DIV, CONFIG_LOWER_AVG_LOG2,
             CONFIG_LOWER_FIFO_BURST);
    return true;
}

static void lower_register_task(void *arg)
{
    static lower_sample_t samples[LOWER_FIFO_MAX_BURST];
    uint32_t response_count = 0;
    uint32_t bus_error_count = 0;
    uint32_t crc_error_count = 0;
    uint32_t gap_count = 0;
    uint32_t expected_seq = 0;
    bool have_expected = false;
    bool online = false;
    bool was_paused = false;
    TickType_t next_power_tick = 0;

    (void)arg;

    while (true)
    {
        lissajous_ui_counters_t counters;
        uint8_t status = 0;
        uint16_t fifo_count = 0;
        unsigned sample_count = 0;
        unsigned requested;
        unsigned index;
        esp_err_t ret;

        if (!online)
        {
            online = lower_link_connect();
            have_expected = false;
            if (!online)
            {
                lissajous_ui_submit_power(NULL, false);
                vTaskDelay(pdMS_TO_TICKS(LOWER_RETRY_PERIOD_MS));
                continue;
            }
            next_power_tick = xTaskGetTickCount();
        }

        if (lissajous_ui_is_paused())
        {
            was_paused = true;
            vTaskDelay(pdMS_TO_TICKS(LOWER_POLL_PERIOD_MS));
            continue;
        }
        if (was_paused)
        {
            /* Discard samples captured while paused so the trace restarts cleanly. */
            was_paused = false;
            have_expected = false;
            (void)lower_i2c_link_start(true);
        }

        (void)lower_i2c_link_wait_drdy(LOWER_POLL_PERIOD_MS);

        ret = lower_i2c_link_read_status(&status, &fifo_count);
        if (ret != ESP_OK)
        {
            bus_error_count++;
            counters = make_counters(response_count, bus_error_count, crc_error_count,
                                     gap_count, false);
            lissajous_ui_submit_gap(&counters);
            if ((bus_error_count % 10U) == 0U)
            {
                online = false;  /* re-probe and re-configure */
            }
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
                const lissajous_sample_t ui_sample = lower_to_ui_sample(&samples[index]);

                if (have_expected && (samples[index].seq != expected_seq))
                {
                    gap_count++;
                    counters = make_counters(response_count, bus_error_count,
                                             crc_error_count, gap_count, false);
                    lissajous_ui_submit_gap(&counters);
                }
                expected_seq = samples[index].seq + 1U;
                have_expected = true;
                response_count++;
                counters = make_counters(response_count, bus_error_count, crc_error_count,
                                         gap_count, false);
                lissajous_ui_submit_sample(&ui_sample, &counters);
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
            lissajous_ui_submit_power(&power, ret == ESP_OK);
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
    };
#elif CONFIG_ADC_LINK_LOWER_I2C && ((CONFIG_LOWER_SRC_SEL == 1) || (CONFIG_LOWER_SRC_SEL == 2))
    static const lissajous_ui_config_t ui_config = {
        .title = "G431 STC  Lissajous 1:1",
        .raw_names = {"A+", "A-", "B+", "B-"},
        .show_power = true,
    };
#else
    static const lissajous_ui_config_t ui_config = {
        .title = "G431 ADC  Lissajous 1:1",
        .raw_names = {"SIN", "COS", "ENCL", "ENCH"},
        .show_power = true,
    };
#endif

    if (!adc_debug_protocol_self_test())
    {
        ESP_LOGE(TAG, "protocol self-test failed");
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
        lcd_ret = waveshare_rgb_lcd_backlight_on();
        if (lcd_ret != ESP_OK) {
            ESP_LOGW(TAG, "backlight failed: %s", esp_err_to_name(lcd_ret));
        }
        lcd_ret = lissajous_ui_init(panel_handle, touch_handle, &ui_config);
        if (lcd_ret != ESP_OK) {
            ESP_LOGE(TAG, "UI init failed: %s", esp_err_to_name(lcd_ret));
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
