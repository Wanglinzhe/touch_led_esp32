#include "lower_i2c_link.h"

#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "waveshare_rgb_lcd_port.h"

#define LOWER_I2C_TIMEOUT_MS    50U

static const char *TAG = "lower_i2c";
static SemaphoreHandle_t s_drdy_semaphore;
static int s_drdy_gpio = -1;
static uint32_t s_seq_state;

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

esp_err_t lower_i2c_link_read_reg(uint8_t reg, uint8_t *data, size_t length)
{
    return i2c_master_write_read_device(I2C_MASTER_NUM, LOWER_I2C_ADDR,
                                        &reg, 1, data, length,
                                        pdMS_TO_TICKS(LOWER_I2C_TIMEOUT_MS));
}

esp_err_t lower_i2c_link_write_reg(uint8_t reg, const uint8_t *data, size_t length)
{
    uint8_t buffer[1U + 32U];

    if (length > (sizeof(buffer) - 1U))
    {
        return ESP_ERR_INVALID_SIZE;
    }
    buffer[0] = reg;
    if (length > 0U)
    {
        memcpy(&buffer[1], data, length);
    }
    return i2c_master_write_to_device(I2C_MASTER_NUM, LOWER_I2C_ADDR,
                                      buffer, length + 1U,
                                      pdMS_TO_TICKS(LOWER_I2C_TIMEOUT_MS));
}

esp_err_t lower_i2c_link_probe(uint8_t *fw_version)
{
    uint8_t id[2] = {0};

    ESP_RETURN_ON_ERROR(lower_i2c_link_read_reg(LOWER_REG_WHO_AM_I, id, sizeof(id)),
                        TAG, "no ACK at 0x%02X", LOWER_I2C_ADDR);
    if (id[0] != LOWER_WHO_AM_I_VALUE)
    {
        ESP_LOGE(TAG, "WHO_AM_I=0x%02X, expected 0x%02X", id[0], LOWER_WHO_AM_I_VALUE);
        return ESP_ERR_NOT_FOUND;
    }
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
    ESP_RETURN_ON_ERROR(waveshare_i2c_bus_init(), TAG, "I2C bus init");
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

    if (config->drdy_gpio >= 0)
    {
        ESP_RETURN_ON_ERROR(drdy_init(config->drdy_gpio), TAG, "DRDY init");
    }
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
    static uint8_t buffer[LOWER_FIFO_BURST_LEN(LOWER_FIFO_MAX_BURST)];
    const uint8_t command[2] = {LOWER_REG_FIFO_DATA, (uint8_t)requested};
    const size_t length = LOWER_FIFO_BURST_LEN(requested);
    lower_parse_result_t result;
    esp_err_t ret;

    if ((requested == 0U) || (requested > LOWER_FIFO_MAX_BURST) ||
        (samples == NULL) || (sample_count == NULL))
    {
        return ESP_ERR_INVALID_ARG;
    }
    *sample_count = 0;
    ret = i2c_master_write_read_device(I2C_MASTER_NUM, LOWER_I2C_ADDR,
                                       command, sizeof(command), buffer, length,
                                       pdMS_TO_TICKS(LOWER_I2C_TIMEOUT_MS));
    if (ret != ESP_OK)
    {
        return ret;
    }
    result = lower_parse_fifo_burst(buffer, length, requested, samples,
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

esp_err_t lower_i2c_link_read_io_status(uint8_t *io_status)
{
    ESP_RETURN_ON_FALSE(io_status != NULL, ESP_ERR_INVALID_ARG, TAG, "io_status");
    return lower_i2c_link_read_reg(LOWER_REG_IO_STATUS, io_status, 1);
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
