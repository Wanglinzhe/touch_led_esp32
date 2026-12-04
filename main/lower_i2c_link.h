#ifndef LOWER_I2C_LINK_H
#define LOWER_I2C_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#include "lower_link_protocol.h"

typedef struct
{
    int drdy_gpio;          /* < 0 disables the DRDY interrupt and uses polling */
    uint16_t rate_div;
    uint8_t avg_log2;
    uint8_t drdy_threshold;
    uint8_t src_sel;        /* lower_src_t (STM32G431 fw_version >= 0x20) */
} lower_i2c_link_config_t;

/* Shares the touch I2C bus (I2C0, GPIO8/9) that the LCD port already owns. */
esp_err_t lower_i2c_link_init(const lower_i2c_link_config_t *config);

esp_err_t lower_i2c_link_read_reg(uint8_t reg, uint8_t *data, size_t length);
esp_err_t lower_i2c_link_write_reg(uint8_t reg, const uint8_t *data, size_t length);

esp_err_t lower_i2c_link_probe(uint8_t *fw_version);
esp_err_t lower_i2c_link_start(bool run);
esp_err_t lower_i2c_link_read_status(uint8_t *status, uint16_t *fifo_count);

/*
 * Burst-read up to `requested` FIFO records. Returns ESP_ERR_INVALID_CRC on a
 * CRC failure and ESP_ERR_INVALID_RESPONSE on a malformed count.
 */
esp_err_t lower_i2c_link_read_fifo(unsigned requested,
                                   lower_sample_t *samples,
                                   unsigned *sample_count);

esp_err_t lower_i2c_link_read_power(lower_power_t *power);
esp_err_t lower_i2c_link_read_encoder(lower_encoder_t *encoder);
esp_err_t lower_i2c_link_read_io_status(uint8_t *io_status);
esp_err_t lower_i2c_link_write_cal(const lower_cal_params_t *params);

/* Legacy STC frame tunnel: send one request frame, read one response frame. */
esp_err_t lower_i2c_link_tunnel_send(const uint8_t *frame, size_t length);
esp_err_t lower_i2c_link_tunnel_receive(uint8_t *frame, size_t capacity, size_t *length);

/* Blocks until DRDY falls or timeout_ms passes. Returns true on DRDY. */
bool lower_i2c_link_wait_drdy(uint32_t timeout_ms);

#endif
