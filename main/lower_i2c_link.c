#include "lower_i2c_link.h"
#include "lower_link_crypto.h"

#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/uart.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"

#include "waveshare_rgb_lcd_port.h"

#define LOWER_I2C_TIMEOUT_MS    50U

#if CONFIG_LOWER_LINK_UART_SIM
#define LOWER_SIM_UART_PORT     UART_NUM_0
#define LOWER_SIM_UART_TX_GPIO  43
#define LOWER_SIM_UART_RX_GPIO  44
#define LOWER_SIM_UART_BAUD     460800
#define LOWER_SIM_SYNC0         0xAAU
#define LOWER_SIM_SYNC1         0x55U
#define LOWER_SIM_TIMEOUT_MS    200U
static bool s_uart_sim_ready;
#endif

static const char *TAG = "lower_i2c";
static SemaphoreHandle_t s_drdy_semaphore;
static int s_drdy_gpio = -1;
static uint32_t s_seq_state;
static uint8_t s_fw_version;
static uint8_t s_master_key[LOWER_SEC_KEY_LEN];
static bool s_master_key_loaded;
static lower_sec_session_t s_sec_session;

static void ensure_master_key(void)
{
    if (!s_master_key_loaded)
    {
        lower_sec_get_master_key(s_master_key);
        s_master_key_loaded = true;
    }
}

#if CONFIG_LOWER_LINK_UART_SIM
static esp_err_t lower_sim_uart_init(void)
{
    if (s_uart_sim_ready)
    {
        return ESP_OK;
    }
    const uart_config_t cfg = {
        .baud_rate = LOWER_SIM_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(uart_driver_install(LOWER_SIM_UART_PORT, 2048, 1024, 0, NULL, 0),
                        TAG, "sim uart install");
    ESP_RETURN_ON_ERROR(uart_param_config(LOWER_SIM_UART_PORT, &cfg), TAG, "sim uart cfg");
    ESP_RETURN_ON_ERROR(uart_set_pin(LOWER_SIM_UART_PORT,
                                     LOWER_SIM_UART_TX_GPIO,
                                     LOWER_SIM_UART_RX_GPIO,
                                     UART_PIN_NO_CHANGE,
                                     UART_PIN_NO_CHANGE),
                        TAG, "sim uart pins");
    s_uart_sim_ready = true;
    ESP_LOGI(TAG, "UART0 HIL simulator transport ready (%d bps)", LOWER_SIM_UART_BAUD);
    return ESP_OK;
}

static bool lower_sim_read_exact(uint8_t *dst, size_t len, uint32_t timeout_ms)
{
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    size_t got = 0U;

    while (got < len)
    {
        const TickType_t now = xTaskGetTickCount();
        if (now >= deadline)
        {
            return false;
        }
        const TickType_t rem = deadline - now;
        const int n = uart_read_bytes(LOWER_SIM_UART_PORT, dst + got, len - got, rem);
        if (n > 0)
        {
            got += (size_t)n;
        }
    }
    return true;
}

static bool lower_sim_wait_sync(uint8_t expected_cmd, uint32_t timeout_ms)
{
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    uint8_t state = 0U;
    uint8_t b = 0U;

    while (xTaskGetTickCount() < deadline)
    {
        const TickType_t rem = deadline - xTaskGetTickCount();
        if (uart_read_bytes(LOWER_SIM_UART_PORT, &b, 1, rem) != 1)
        {
            return false;
        }
        if (state == 0U)
        {
            state = (b == LOWER_SIM_SYNC0) ? 1U : 0U;
        }
        else if (state == 1U)
        {
            if (b == LOWER_SIM_SYNC1) { state = 2U; }
            else if (b != LOWER_SIM_SYNC0) { state = 0U; }
        }
        else
        {
            if (b == expected_cmd)
            {
                return true;
            }
            state = (b == LOWER_SIM_SYNC0) ? 1U : 0U;
        }
    }
    return false;
}

static esp_err_t lower_bus_write(const uint8_t *tx, size_t tx_len)
{
    const uint8_t hdr[5] = {
        LOWER_SIM_SYNC0, LOWER_SIM_SYNC1, (uint8_t)'W',
        (uint8_t)(tx_len & 0xFFU), (uint8_t)(tx_len >> 8),
    };
    ESP_RETURN_ON_ERROR(lower_sim_uart_init(), TAG, "sim uart");
    (void)uart_flush_input(LOWER_SIM_UART_PORT);
    if ((uart_write_bytes(LOWER_SIM_UART_PORT, hdr, sizeof(hdr)) != (int)sizeof(hdr)) ||
        (uart_write_bytes(LOWER_SIM_UART_PORT, tx, tx_len) != (int)tx_len))
    {
        return ESP_FAIL;
    }
    return lower_sim_wait_sync((uint8_t)'K', LOWER_SIM_TIMEOUT_MS) ? ESP_OK : ESP_ERR_TIMEOUT;
}

static esp_err_t lower_bus_write_read(const uint8_t *tx, size_t tx_len,
                                      uint8_t *rx, size_t rx_len)
{
    const uint8_t hdr[7] = {
        LOWER_SIM_SYNC0, LOWER_SIM_SYNC1, (uint8_t)'R',
        (uint8_t)(tx_len & 0xFFU), (uint8_t)(tx_len >> 8),
        (uint8_t)(rx_len & 0xFFU), (uint8_t)(rx_len >> 8),
    };
    uint8_t len_bytes[2];
    uint16_t got_len;

    ESP_RETURN_ON_ERROR(lower_sim_uart_init(), TAG, "sim uart");
    (void)uart_flush_input(LOWER_SIM_UART_PORT);
    if ((uart_write_bytes(LOWER_SIM_UART_PORT, hdr, sizeof(hdr)) != (int)sizeof(hdr)) ||
        (uart_write_bytes(LOWER_SIM_UART_PORT, tx, tx_len) != (int)tx_len))
    {
        return ESP_FAIL;
    }
    if (!lower_sim_wait_sync((uint8_t)'D', LOWER_SIM_TIMEOUT_MS))
    {
        return ESP_ERR_TIMEOUT;
    }
    if (!lower_sim_read_exact(len_bytes, sizeof(len_bytes), LOWER_SIM_TIMEOUT_MS))
    {
        return ESP_ERR_TIMEOUT;
    }
    got_len = (uint16_t)((uint16_t)len_bytes[0] | ((uint16_t)len_bytes[1] << 8));
    if (got_len != rx_len)
    {
        return ESP_ERR_INVALID_SIZE;
    }
    return lower_sim_read_exact(rx, rx_len, LOWER_SIM_TIMEOUT_MS) ? ESP_OK : ESP_ERR_TIMEOUT;
}
#else
static esp_err_t lower_bus_write(const uint8_t *tx, size_t tx_len)
{
    return i2c_master_write_to_device(I2C_MASTER_NUM, LOWER_I2C_ADDR,
                                      tx, tx_len,
                                      pdMS_TO_TICKS(LOWER_I2C_TIMEOUT_MS));
}

static esp_err_t lower_bus_write_read(const uint8_t *tx, size_t tx_len,
                                      uint8_t *rx, size_t rx_len)
{
    return i2c_master_write_read_device(I2C_MASTER_NUM, LOWER_I2C_ADDR,
                                        tx, tx_len, rx, rx_len,
                                        pdMS_TO_TICKS(LOWER_I2C_TIMEOUT_MS));
}
#endif

static esp_err_t lower_i2c_sec_handshake(uint8_t *out_fw_version)
{
    const uint8_t reg = LOWER_REG_SEC_HELLO;
    uint8_t hello[LOWER_SEC_HELLO_LEN];
    uint8_t fw_ver = 0;
    uint32_t salt = 0;
    esp_err_t ret;

    ensure_master_key();
    ret = lower_bus_write_read(&reg, 1, hello, sizeof(hello));
    if (ret != ESP_OK)
    {
        return ret;
    }
    if (!lower_sec_verify_hello(s_master_key, hello, &fw_ver, &salt))
    {
        ESP_LOGE(TAG, "SEC_HELLO authentication failed");
        s_sec_session.established = false;
        return ESP_ERR_INVALID_CRC;
    }
    lower_sec_derive_session(&s_sec_session, s_master_key, salt);
    if (out_fw_version != NULL)
    {
        *out_fw_version = fw_ver;
    }
    return ESP_OK;
}

#if !CONFIG_LOWER_LINK_UART_SIM
static void IRAM_ATTR drdy_isr(void *arg)
{
    BaseType_t higher_priority_woken = pdFALSE;

    (void)arg;
    xSemaphoreGiveFromISR(s_drdy_semaphore, &higher_priority_woken);
    if (higher_priority_woken == pdTRUE)
    {
        portYIELD_FROM_ISR();
    }
}

static esp_err_t drdy_init(int gpio)
{
    const gpio_config_t io_config = {
        .pin_bit_mask = 1ULL << gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    esp_err_t ret;

    s_drdy_semaphore = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_drdy_semaphore != NULL, ESP_ERR_NO_MEM, TAG, "no DRDY semaphore");
    ESP_RETURN_ON_ERROR(gpio_config(&io_config), TAG, "DRDY gpio config");
    ret = gpio_install_isr_service(0);
    if ((ret != ESP_OK) && (ret != ESP_ERR_INVALID_STATE))
    {
        return ret;
    }
    ESP_RETURN_ON_ERROR(gpio_isr_handler_add(gpio, drdy_isr, NULL), TAG, "DRDY isr");
    s_drdy_gpio = gpio;
    return ESP_OK;
}
#endif

esp_err_t lower_i2c_link_read_reg(uint8_t reg, uint8_t *data, size_t length)
{
    static uint8_t resp_frame[LOWER_SEC_OVERHEAD + LOWER_FIFO_BURST_LEN(LOWER_FIFO_MAX_BURST)];
    uint8_t req_plain[3];
    uint8_t req_frame[LOWER_SEC_OVERHEAD + sizeof(req_plain)];
    size_t req_len;
    size_t resp_len;
    uint8_t resp_flags = 0;
    uint32_t resp_seq = 0;
    size_t plain_len = 0;
    uint32_t seq;
    esp_err_t ret;

    if ((data == NULL) || (length == 0U) ||
        (length > LOWER_FIFO_BURST_LEN(LOWER_FIFO_MAX_BURST)))
    {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_sec_session.established)
    {
        ESP_RETURN_ON_ERROR(lower_i2c_sec_handshake(NULL), TAG, "sec handshake");
    }

    req_plain[0] = reg;
    req_plain[1] = (uint8_t)(length & 0xFFU);
    req_plain[2] = (uint8_t)(length >> 8);
    seq = ++s_sec_session.seq;
    req_len = lower_sec_seal_frame(&s_sec_session, LOWER_SEC_FLAG_READ_REQ,
                                   LOWER_SEC_DIR_HOST_TO_LOWER, seq,
                                   req_plain, sizeof(req_plain),
                                   req_frame, sizeof(req_frame));
    if (req_len == 0U)
    {
        return ESP_FAIL;
    }

    resp_len = LOWER_SEC_OVERHEAD + length;
    ret = lower_bus_write_read(req_frame, req_len, resp_frame, resp_len);
    if (ret != ESP_OK)
    {
        return ret;
    }
    if (!lower_sec_open_frame(&s_sec_session, LOWER_SEC_FLAG_READ_RESP,
                              LOWER_SEC_DIR_LOWER_TO_HOST,
                              resp_frame, resp_len,
                              &resp_flags, &resp_seq,
                              data, length, &plain_len) ||
        (resp_seq != seq) || (plain_len != length))
    {
        s_sec_session.established = false;
        return ESP_ERR_INVALID_CRC;
    }
    return ESP_OK;
}

esp_err_t lower_i2c_link_write_reg(uint8_t reg, const uint8_t *data, size_t length)
{
    uint8_t plain[1U + 32U];
    uint8_t frame[LOWER_SEC_OVERHEAD + sizeof(plain)];
    size_t frame_len;
    uint32_t seq;

    if (length > (sizeof(plain) - 1U))
    {
        return ESP_ERR_INVALID_SIZE;
    }
    if (!s_sec_session.established)
    {
        ESP_RETURN_ON_ERROR(lower_i2c_sec_handshake(NULL), TAG, "sec handshake");
    }

    plain[0] = reg;
    if (length > 0U)
    {
        memcpy(&plain[1], data, length);
    }
    seq = ++s_sec_session.seq;
    frame_len = lower_sec_seal_frame(&s_sec_session, LOWER_SEC_FLAG_WRITE,
                                     LOWER_SEC_DIR_HOST_TO_LOWER, seq,
                                     plain, length + 1U,
                                     frame, sizeof(frame));
    if (frame_len == 0U)
    {
        return ESP_FAIL;
    }
    return lower_bus_write(frame, frame_len);
}

esp_err_t lower_i2c_link_probe(uint8_t *fw_version)
{
    uint8_t id[2] = {0};
    uint8_t hello_fw = 0;

    /* Establish fresh authenticated ChaCha20-Poly1305 session first */
    ESP_RETURN_ON_ERROR(lower_i2c_sec_handshake(&hello_fw),
                        TAG, "SEC_HELLO failed at 0x%02X", LOWER_I2C_ADDR);
    ESP_RETURN_ON_ERROR(lower_i2c_link_read_reg(LOWER_REG_WHO_AM_I, id, sizeof(id)),
                        TAG, "encrypted WHO_AM_I failed at 0x%02X", LOWER_I2C_ADDR);
    if ((id[0] != LOWER_WHO_AM_I_VALUE) || (id[1] != hello_fw))
    {
        ESP_LOGE(TAG, "WHO_AM_I=0x%02X fw=0x%02X (hello=0x%02X)",
                 id[0], id[1], hello_fw);
        return ESP_ERR_NOT_FOUND;
    }
    s_fw_version = id[1];
    if (fw_version != NULL)
    {
        *fw_version = id[1];
    }
    return ESP_OK;
}

esp_err_t lower_i2c_link_start(bool run)
{
    const uint8_t ctrl = (uint8_t)(LOWER_CTRL_FIFO_CLEAR | (run ? LOWER_CTRL_RUN : 0U));

    s_seq_state = 0;
    return lower_i2c_link_write_reg(LOWER_REG_CTRL, &ctrl, 1);
}

esp_err_t lower_i2c_link_init(const lower_i2c_link_config_t *config)
{
    uint8_t settings[4];
    uint8_t fw_version = 0;

    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "config");
#if CONFIG_LOWER_LINK_UART_SIM
    ESP_RETURN_ON_ERROR(lower_sim_uart_init(), TAG, "UART0 sim init");
#else
    ESP_RETURN_ON_ERROR(waveshare_i2c_bus_init(), TAG, "I2C bus init");
#endif
    ESP_RETURN_ON_ERROR(lower_i2c_link_probe(&fw_version), TAG, "probe");

    /* RATE_DIV (u16), AVG_LOG2, DRDY_TH are consecutive registers 0x04..0x07. */
    settings[0] = (uint8_t)config->rate_div;
    settings[1] = (uint8_t)(config->rate_div >> 8);
    settings[2] = config->avg_log2;
    settings[3] = config->drdy_threshold;
    ESP_RETURN_ON_ERROR(lower_i2c_link_write_reg(LOWER_REG_RATE_DIV, settings, sizeof(settings)),
                        TAG, "write settings");

    if (fw_version >= 0x20U)
    {
        ESP_RETURN_ON_ERROR(lower_i2c_link_write_reg(LOWER_REG_SRC_SEL, &config->src_sel, 1),
                            TAG, "write src_sel");
    }

#if !CONFIG_LOWER_LINK_UART_SIM
    if (config->drdy_gpio >= 0)
    {
        ESP_RETURN_ON_ERROR(drdy_init(config->drdy_gpio), TAG, "DRDY init");
    }
#endif
    return ESP_OK;
}

esp_err_t lower_i2c_link_read_status(uint8_t *status, uint16_t *fifo_count)
{
    uint8_t buffer[8];

    /* One burst from STATUS(0x02) to FIFO_COUNT high byte(0x09). */
    ESP_RETURN_ON_ERROR(lower_i2c_link_read_reg(LOWER_REG_STATUS, buffer, sizeof(buffer)),
                        TAG, "status");
    if (status != NULL)
    {
        *status = buffer[0];
    }
    if (fifo_count != NULL)
    {
        *fifo_count = (uint16_t)(buffer[LOWER_REG_FIFO_COUNT - LOWER_REG_STATUS] |
                                 ((uint16_t)buffer[LOWER_REG_FIFO_COUNT - LOWER_REG_STATUS + 1U] << 8));
    }
    return ESP_OK;
}

esp_err_t lower_i2c_link_read_fifo(unsigned requested,
                                   lower_sample_t *samples,
                                   unsigned *sample_count)
{
    static uint8_t resp_frame[LOWER_SEC_OVERHEAD + LOWER_FIFO_BURST_LEN(LOWER_FIFO_MAX_BURST)];
    static uint8_t plain_buf[LOWER_FIFO_BURST_LEN(LOWER_FIFO_MAX_BURST)];
    const size_t length = LOWER_FIFO_BURST_LEN(requested);
    const size_t resp_len = LOWER_SEC_OVERHEAD + length;
    uint8_t req_plain[4];
    uint8_t req_frame[LOWER_SEC_OVERHEAD + sizeof(req_plain)];
    size_t req_len;
    uint8_t resp_flags = 0;
    uint32_t resp_seq = 0;
    size_t plain_len = 0;
    uint32_t seq;
    lower_parse_result_t result;
    esp_err_t ret;

    if ((requested == 0U) || (requested > LOWER_FIFO_MAX_BURST) ||
        (samples == NULL) || (sample_count == NULL))
    {
        return ESP_ERR_INVALID_ARG;
    }
    *sample_count = 0;
    if (!s_sec_session.established)
    {
        ESP_RETURN_ON_ERROR(lower_i2c_sec_handshake(NULL), TAG, "sec handshake");
    }

    req_plain[0] = LOWER_REG_FIFO_DATA;
    req_plain[1] = (uint8_t)(length & 0xFFU);
    req_plain[2] = (uint8_t)(length >> 8);
    req_plain[3] = (uint8_t)requested;
    seq = ++s_sec_session.seq;
    req_len = lower_sec_seal_frame(&s_sec_session, LOWER_SEC_FLAG_READ_REQ,
                                   LOWER_SEC_DIR_HOST_TO_LOWER, seq,
                                   req_plain, sizeof(req_plain),
                                   req_frame, sizeof(req_frame));
    if (req_len == 0U)
    {
        return ESP_FAIL;
    }

    ret = lower_bus_write_read(req_frame, req_len, resp_frame, resp_len);
    if (ret != ESP_OK)
    {
        return ret;
    }
    if (!lower_sec_open_frame(&s_sec_session, LOWER_SEC_FLAG_READ_RESP,
                              LOWER_SEC_DIR_LOWER_TO_HOST,
                              resp_frame, resp_len,
                              &resp_flags, &resp_seq,
                              plain_buf, sizeof(plain_buf), &plain_len) ||
        (resp_seq != seq) || (plain_len != length))
    {
        s_sec_session.established = false;
        return ESP_ERR_INVALID_CRC;
    }

    result = lower_parse_fifo_burst(plain_buf, length, requested, samples,
                                    sample_count, &s_seq_state);
    if (result == LOWER_PARSE_BAD_CRC)
    {
        return ESP_ERR_INVALID_CRC;
    }
    return (result == LOWER_PARSE_OK) ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

esp_err_t lower_i2c_link_read_power(lower_power_t *power)
{
    uint8_t buffer[LOWER_POWER_LEN];
    lower_parse_result_t result;

    ESP_RETURN_ON_ERROR(lower_i2c_link_read_reg(LOWER_REG_POWER, buffer, sizeof(buffer)),
                        TAG, "power");
    result = lower_parse_power(buffer, sizeof(buffer), power);
    if (result == LOWER_PARSE_BAD_CRC)
    {
        return ESP_ERR_INVALID_CRC;
    }
    return (result == LOWER_PARSE_OK) ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

esp_err_t lower_i2c_link_read_encoder(lower_encoder_t *encoder)
{
    uint8_t buffer[LOWER_ENCODER_LEN];
    lower_parse_result_t result;

    ESP_RETURN_ON_ERROR(lower_i2c_link_read_reg(LOWER_REG_ENCODER, buffer, sizeof(buffer)),
                        TAG, "encoder");
    result = lower_parse_encoder(buffer, sizeof(buffer), encoder);
    if (result == LOWER_PARSE_BAD_CRC)
    {
        return ESP_ERR_INVALID_CRC;
    }
    return (result == LOWER_PARSE_OK) ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

esp_err_t lower_i2c_link_read_ser_stats(lower_ser_stats_t *stats)
{
    uint8_t buffer[LOWER_SER_STATS_LEN];
    lower_parse_result_t result;

    ESP_RETURN_ON_FALSE(stats != NULL, ESP_ERR_INVALID_ARG, TAG, "stats");
    ESP_RETURN_ON_ERROR(lower_i2c_link_read_reg(LOWER_REG_SER_STATS, buffer, sizeof(buffer)),
                        TAG, "ser_stats");
    result = lower_parse_ser_stats(buffer, sizeof(buffer), stats);
    if (result == LOWER_PARSE_BAD_CRC)
    {
        return ESP_ERR_INVALID_CRC;
    }
    return (result == LOWER_PARSE_OK) ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

esp_err_t lower_i2c_link_read_ser_cfg(uint8_t *ser_cfg)
{
    ESP_RETURN_ON_FALSE(ser_cfg != NULL, ESP_ERR_INVALID_ARG, TAG, "ser_cfg");
    return lower_i2c_link_read_reg(LOWER_REG_SER_CFG, ser_cfg, 1);
}

esp_err_t lower_i2c_link_set_ser_cfg(uint8_t ser_cfg)
{
    return lower_i2c_link_write_reg(LOWER_REG_SER_CFG, &ser_cfg, 1);
}

esp_err_t lower_i2c_link_read_io_status(uint8_t *io_status)
{
    ESP_RETURN_ON_FALSE(io_status != NULL, ESP_ERR_INVALID_ARG, TAG, "io_status");
    return lower_i2c_link_read_reg(LOWER_REG_IO_STATUS, io_status, 1);
}

esp_err_t lower_i2c_link_set_head_power(uint8_t head_pwr_mask)
{
    const uint8_t mask = (uint8_t)(head_pwr_mask & LOWER_HEAD_PWR_ALL);
    return lower_i2c_link_write_reg(LOWER_REG_HEAD_PWR, &mask, 1);
}

esp_err_t lower_i2c_link_read_head_power(uint8_t *head_pwr_mask)
{
    ESP_RETURN_ON_FALSE(head_pwr_mask != NULL, ESP_ERR_INVALID_ARG, TAG, "head_pwr_mask");
    return lower_i2c_link_read_reg(LOWER_REG_HEAD_PWR, head_pwr_mask, 1);
}

esp_err_t lower_i2c_link_write_cal(const lower_cal_params_t *params)
{
    uint8_t buffer[LOWER_CAL_PARAMS_LEN];

    if (lower_encode_cal_params(params, buffer, sizeof(buffer)) != sizeof(buffer))
    {
        return ESP_ERR_INVALID_ARG;
    }
    return lower_i2c_link_write_reg(LOWER_REG_CAL_PARAMS, buffer, sizeof(buffer));
}

esp_err_t lower_i2c_link_set_work_mode(uint8_t work_mode)
{
    return lower_i2c_link_write_reg(LOWER_REG_WORK_MODE, &work_mode, 1);
}

esp_err_t lower_i2c_link_read_work_mode(uint8_t *work_mode, uint16_t *interp_1vpp,
                                        uint16_t *interp_ttl, uint16_t *pitch_nm)
{
    uint8_t buffer[7];

    ESP_RETURN_ON_ERROR(lower_i2c_link_read_reg(LOWER_REG_WORK_MODE, buffer, sizeof(buffer)),
                        TAG, "work_mode");
    if (work_mode != NULL)
    {
        *work_mode = buffer[0];
    }
    if (interp_1vpp != NULL)
    {
        *interp_1vpp = (uint16_t)(buffer[1] | ((uint16_t)buffer[2] << 8));
    }
    if (interp_ttl != NULL)
    {
        *interp_ttl = (uint16_t)(buffer[3] | ((uint16_t)buffer[4] << 8));
    }
    if (pitch_nm != NULL)
    {
        *pitch_nm = (uint16_t)(buffer[5] | ((uint16_t)buffer[6] << 8));
    }
    return ESP_OK;
}

esp_err_t lower_i2c_link_set_interp(uint16_t interp_1vpp, uint16_t interp_ttl)
{
    uint8_t buffer[4];

    buffer[0] = (uint8_t)(interp_1vpp & 0xFFU);
    buffer[1] = (uint8_t)(interp_1vpp >> 8);
    buffer[2] = (uint8_t)(interp_ttl & 0xFFU);
    buffer[3] = (uint8_t)(interp_ttl >> 8);
    return lower_i2c_link_write_reg(LOWER_REG_INTERP_1VPP, buffer, sizeof(buffer));
}

esp_err_t lower_i2c_link_set_pitch_nm(uint16_t pitch_nm)
{
    uint8_t buffer[2];

    buffer[0] = (uint8_t)(pitch_nm & 0xFFU);
    buffer[1] = (uint8_t)(pitch_nm >> 8);
    return lower_i2c_link_write_reg(LOWER_REG_PITCH_NM, buffer, sizeof(buffer));
}

esp_err_t lower_i2c_link_zero_position(uint8_t current_work_mode)
{
    const uint8_t cmd = (uint8_t)((current_work_mode & LOWER_MODE_PERSIST_MASK) | LOWER_MODE_ZERO_ALL);
    return lower_i2c_link_write_reg(LOWER_REG_WORK_MODE, &cmd, 1);
}

esp_err_t lower_i2c_link_reset_amp_stats(uint8_t current_work_mode)
{
    const uint8_t cmd = (uint8_t)((current_work_mode & LOWER_MODE_PERSIST_MASK) | LOWER_MODE_RESET_AMP_STATS);
    return lower_i2c_link_write_reg(LOWER_REG_WORK_MODE, &cmd, 1);
}

esp_err_t lower_i2c_link_read_cordic_telem(lower_cordic_telem_t *telem)
{
    uint8_t buffer[LOWER_CORDIC_TELEM_LEN];
    const bool is_v29 = (s_fw_version >= 0x29U);
    const size_t read_len = is_v29 ? LOWER_CORDIC_TELEM_LEN : LOWER_CORDIC_TELEM_V28_LEN;
    lower_parse_result_t result;

    ESP_RETURN_ON_FALSE(telem != NULL, ESP_ERR_INVALID_ARG, TAG, "telem");
    ESP_RETURN_ON_ERROR(lower_i2c_link_read_reg(LOWER_REG_CORDIC_TELEM, buffer, read_len),
                        TAG, "cordic_telem");
    result = is_v29 ? lower_parse_cordic_telem(buffer, read_len, telem)
                    : lower_parse_cordic_telem_v28(buffer, read_len, telem);
    if (result == LOWER_PARSE_BAD_CRC)
    {
        return ESP_ERR_INVALID_CRC;
    }
    return (result == LOWER_PARSE_OK) ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

esp_err_t lower_i2c_link_read_ttl_wave(lower_ttl_wave_t *wave)
{
    uint8_t buffer[LOWER_TTL_WAVE_LEN];
    lower_parse_result_t result;

    ESP_RETURN_ON_FALSE(wave != NULL, ESP_ERR_INVALID_ARG, TAG, "ttl_wave");
    ESP_RETURN_ON_ERROR(lower_i2c_link_read_reg(LOWER_REG_TTL_WAVE, buffer, sizeof(buffer)),
                        TAG, "ttl_wave");
    result = lower_parse_ttl_wave(buffer, sizeof(buffer), wave);
    if (result == LOWER_PARSE_BAD_CRC)
    {
        return ESP_ERR_INVALID_CRC;
    }
    return (result == LOWER_PARSE_OK) ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

esp_err_t lower_i2c_link_write_stc_p2(uint8_t cmd_flags, uint8_t mask)
{
    const uint8_t payload[2] = { cmd_flags, (uint8_t)(mask & 0x0FU) };
    return lower_i2c_link_write_reg(LOWER_REG_STC_P2, payload, sizeof(payload));
}

esp_err_t lower_i2c_link_read_stc_p2(lower_stc_p2_t *state)
{
    uint8_t buffer[LOWER_STC_P2_LEN];
    lower_parse_result_t result;

    ESP_RETURN_ON_FALSE(state != NULL, ESP_ERR_INVALID_ARG, TAG, "stc_p2");
    ESP_RETURN_ON_ERROR(lower_i2c_link_read_reg(LOWER_REG_STC_P2, buffer, sizeof(buffer)),
                        TAG, "stc_p2");
    result = lower_parse_stc_p2(buffer, sizeof(buffer), state);
    if (result == LOWER_PARSE_BAD_CRC)
    {
        return ESP_ERR_INVALID_CRC;
    }
    return (result == LOWER_PARSE_OK) ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

esp_err_t lower_i2c_link_tunnel_send(const uint8_t *frame, size_t length)
{
    return lower_i2c_link_write_reg(LOWER_REG_TUNNEL_TX, frame, length);
}

esp_err_t lower_i2c_link_tunnel_receive(uint8_t *frame, size_t capacity, size_t *length)
{
    uint8_t buffer[LOWER_TUNNEL_RX_MAX_LEN];
    size_t frame_length;

    ESP_RETURN_ON_FALSE((frame != NULL) && (length != NULL), ESP_ERR_INVALID_ARG, TAG, "args");
    *length = 0;
    ESP_RETURN_ON_ERROR(lower_i2c_link_read_reg(LOWER_REG_TUNNEL_RX, buffer, sizeof(buffer)),
                        TAG, "tunnel rx");
    frame_length = buffer[0];
    if ((frame_length > (sizeof(buffer) - 1U)) || (frame_length > capacity))
    {
        return ESP_ERR_INVALID_RESPONSE;
    }
    memcpy(frame, &buffer[1], frame_length);
    *length = frame_length;
    return ESP_OK;
}

bool lower_i2c_link_wait_drdy(uint32_t timeout_ms)
{
    if (s_drdy_semaphore == NULL)
    {
        vTaskDelay(pdMS_TO_TICKS(timeout_ms));
        return false;
    }
    /* Level check catches a DRDY that was already low before we started waiting. */
    if (gpio_get_level(s_drdy_gpio) == 0)
    {
        (void)xSemaphoreTake(s_drdy_semaphore, 0);
        return true;
    }
    return xSemaphoreTake(s_drdy_semaphore, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}
