#ifndef LISSAJOUS_UI_H
#define LISSAJOUS_UI_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_touch.h"

#include "lower_link_protocol.h"

#define LISSAJOUS_RAW_CHANNELS  4U

typedef struct
{
    uint32_t response_count;
    uint32_t timeout_count;
    uint32_t crc_error_count;
    uint32_t format_error_count;
    bool request_pending;
} lissajous_ui_counters_t;

/*
 * One decoded sample. x_uv / y_uv are the input-referred differential grating
 * signals in microvolts, so the plot scale is independent of the ADC used.
 */
typedef struct
{
    uint32_t sample_id;
    uint8_t status;             /* 0 = OK */
    int32_t x_uv;
    int32_t y_uv;
    int32_t raw[LISSAJOUS_RAW_CHANNELS];
} lissajous_sample_t;

typedef struct
{
    const char *title;
    const char *raw_names[LISSAJOUS_RAW_CHANNELS];
    bool show_power;
} lissajous_ui_config_t;

esp_err_t lissajous_ui_init(esp_lcd_panel_handle_t panel_handle,
                            esp_lcd_touch_handle_t touch_handle,
                            const lissajous_ui_config_t *config);
void lissajous_ui_submit_sample(const lissajous_sample_t *sample,
                                const lissajous_ui_counters_t *counters);
void lissajous_ui_submit_counters(const lissajous_ui_counters_t *counters);
void lissajous_ui_submit_gap(const lissajous_ui_counters_t *counters);
void lissajous_ui_submit_power(const lower_power_t *power, bool valid);
bool lissajous_ui_is_paused(void);

#endif
