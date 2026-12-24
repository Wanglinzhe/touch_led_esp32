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

typedef enum
{
    UI_CMD_NONE = 0,
    UI_CMD_APPLY_CONFIG,        /* apply work_mode, interp_1vpp, interp_ttl (idle only) */
    UI_CMD_START_ACQ,           /* apply config & start acquisition (locks type & N) */
    UI_CMD_STOP_ACQ,            /* stop acquisition (unlocks type & N) */
    UI_CMD_ZERO_POSITION,       /* zero current active/1Vpp/TTL position to 0 */
    UI_CMD_RESET_AMP_STATS,     /* reset Lissajous min/max amplitude window */
    UI_CMD_EXIT_DEBUG,          /* return to Setup page: stop acquisition & power off DB15 rails */
    UI_CMD_STC_P2_QUERY,        /* query STC32 P2.4-P2.7 current/EEPROM state */
    UI_CMD_STC_P2_APPLY,        /* apply STC32 P2.4-P2.7 pins immediately (RAM) */
    UI_CMD_STC_P2_SAVE,         /* apply & save STC32 P2.4-P2.7 to EEPROM */
    UI_CMD_STC_P2_RESET,        /* restore default P24=H/P25=L/P26=H/P27=H & save */
} lissajous_ui_cmd_kind_t;

typedef struct
{
    lissajous_ui_cmd_kind_t kind;
    uint8_t  work_mode;         /* LOWER_MODE_1VPP / LOWER_MODE_TTL | LOWER_MODE_CAL_OUT_EN */
    uint16_t interp_1vpp;       /* 1Vpp CORDIC subdivision N (res = pitch / N) */
    uint16_t interp_ttl;        /* TTL subdivision N (res = pitch / 4 / N) */
    uint16_t pitch_nm;          /* grating pitch in nm (default 20000 = 20 um) */
    uint8_t  stc_p2_mask;       /* bit0=P24, bit1=P25, bit2=P26(Q), bit3=P27(P) */
} lissajous_ui_cmd_t;

typedef struct
{
    const char *title;
    const char *raw_names[LISSAJOUS_RAW_CHANNELS];
    bool show_power;
    bool enable_lower_controls; /* true when talking to STM32G431 over I2C */
    uint8_t  initial_work_mode;
    uint16_t initial_interp_1vpp;
    uint16_t initial_interp_ttl;
    uint16_t pitch_nm;
} lissajous_ui_config_t;

esp_err_t lissajous_ui_init(esp_lcd_panel_handle_t panel_handle,
                            esp_lcd_touch_handle_t touch_handle,
                            const lissajous_ui_config_t *config);
void lissajous_ui_submit_sample(const lissajous_sample_t *sample,
                                const lissajous_ui_counters_t *counters);
void lissajous_ui_submit_counters(const lissajous_ui_counters_t *counters);
void lissajous_ui_submit_gap(const lissajous_ui_counters_t *counters);
void lissajous_ui_submit_power(const lower_power_t *power, bool valid);
void lissajous_ui_submit_telem(const lower_cordic_telem_t *telem, bool valid);
void lissajous_ui_submit_encoder(const lower_encoder_t *encoder, bool valid);
void lissajous_ui_submit_ttl_wave(const lower_ttl_wave_t *wave, bool valid);
void lissajous_ui_submit_stc_p2(const lower_stc_p2_t *state, bool valid);
void lissajous_ui_submit_link_state(bool online, uint8_t fw_version);

/* Non-blocking dequeue of user touchscreen commands for the I2C host task. */
bool lissajous_ui_pop_command(lissajous_ui_cmd_t *cmd);
void lissajous_ui_get_settings(lissajous_ui_cmd_t *out);
bool lissajous_ui_is_acquiring(void);
bool lissajous_ui_is_debug_entered(void);
bool lissajous_ui_is_paused(void);

/* Thread-safe programmatic triggers (e.g. diagnostic UART console commands). */
bool lissajous_ui_request_start(void);
bool lissajous_ui_request_stop(void);
bool lissajous_ui_request_zero(void);
bool lissajous_ui_request_reset_amp(void);
bool lissajous_ui_request_select_mode(bool ttl_mode);
bool lissajous_ui_request_enter_debug(void);
bool lissajous_ui_request_exit_debug(void);

typedef struct
{
    bool     registered;
    uint8_t  i2c_addr;
    uint32_t read_ok;
    uint32_t read_err;
    uint32_t press_cnt;
    uint32_t recover_cnt;
    int16_t  last_x;
    int16_t  last_y;
    bool     pressed;
    uint32_t ui_timer_ticks;
} lissajous_touch_diag_t;

void lissajous_ui_get_touch_diag(lissajous_touch_diag_t *out);

#endif
