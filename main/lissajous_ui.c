#include "lissajous_ui.h"
#include "boot_splash.h"
#include "adc_debug_protocol.h"

#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_lv_adapter.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "lvgl.h"

#include "waveshare_rgb_lcd_port.h"

#define UI_WIDTH                     800
#define UI_HEIGHT                    480

/* Left column: 1:1 Lissajous canvas (360x360) + bottom 64px TTL scope / 1Vpp gauge strip */
#define PLOT_X                       22
#define PLOT_Y                       42
#define PLOT_WIDTH                   360
#define PLOT_HEIGHT                  360
#define PLOT_CENTER_X                (PLOT_WIDTH / 2)
#define PLOT_CENTER_Y                (PLOT_HEIGHT / 2)
#define PLOT_DRAW_RADIUS             166

#define STRIP_X                      12
#define STRIP_Y                      408
#define STRIP_WIDTH                  380
#define STRIP_HEIGHT                 64

/* Right column cards (x = 404..788, width = 384) */
#define RIGHT_X                      404
#define RIGHT_W                      384

/* Full-scale edge radius (+/-1.5V) — unified for both 1Vpp and TTL */
#define LISSAJOUS_EDGE_UV            1500000

/* Unified dot-mode sliding persistence (0.5 s) for both 1Vpp and TTL */
#define PLOT_PERSIST_MS              500U
#define PLOT_FADE_MID_MS             175U
#define PLOT_FADE_OLD_MS             375U
#define PLOT_SWEEP_ROWS_PER_TICK     72U
#define PLOT_CAPTURE_MS              5000U
#define PLOT_TS_LOCKED               0xFFFFFFFFU
#define PLOT_COLOR_CAPTURED_HEX      0xFFD24DU
#define Z_FLASH_HOLD_MS              500U

#define UI_REFRESH_PERIOD_MS         20U
#define UI_EVENT_QUEUE_LENGTH        512U
#define UI_COUNTER_QUEUE_RESERVE     8U
#define UI_CMD_QUEUE_LENGTH          16U

static const char *TAG = "lissajous_ui";

/* Presets for 1Vpp (res = pitch / N) and KS20-N TTL (res = 20um / 4 / N) */
static const uint16_t k_interp_1vpp_presets[] = {
    4U, 10U, 20U, 40U, 100U, 200U, 256U, 400U, 1000U, 1024U, 2000U, 4096U
};
static const uint16_t k_interp_ttl_presets[] = {
    5U, 10U, 25U, 50U, 100U, 250U, 500U, 1000U, 2500U, 5000U, 20000U
};
static const char *const k_ttl_model_codes[] = {
    "T0020", "T0040", "T0100", "T0200", "T0400",
    "T1000", "T2000", "T4000", "T10KD", "T20KD", "T80KD"
};

#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))

typedef enum
{
    UI_EVENT_COUNTERS = 0,
    UI_EVENT_SAMPLE,
    UI_EVENT_POWER,
    UI_EVENT_TELEM,
    UI_EVENT_ENCODER,
    UI_EVENT_TTL_WAVE,
    UI_EVENT_STC_P2,
    UI_EVENT_LINK,
} ui_event_kind_t;

typedef struct
{
    ui_event_kind_t kind;
    bool break_trace;
    bool valid;
    union
    {
        struct
        {
            lissajous_sample_t sample;
            lissajous_ui_counters_t counters;
        } sc;
        lissajous_ui_counters_t counters;
        lower_power_t power;
        lower_cordic_telem_t telem;
        lower_encoder_t encoder;
        lower_ttl_wave_t ttl_wave;
        lower_stc_p2_t stc_p2;
        struct
        {
            bool online;
            uint8_t fw_version;
        } link;
    } u;
} ui_event_t;

typedef enum
{
    ACT_CLEAR = 1U,
    ACT_CAPTURE_5S,
    ACT_START,
    ACT_STOP,
    ACT_ZERO,
    ACT_RST_AMP,
    ACT_OPEN_SETUP,
    ACT_SETUP_MODE_1VPP,
    ACT_SETUP_MODE_TTL,
    ACT_SETUP_CAL_OUT,
    ACT_SETUP_ENTER,
    ACT_OPEN_P2_LOCK,
    ACT_PWD_CANCEL,
    ACT_PWD_CLR,
    ACT_PWD_OK,
    ACT_P2_EXIT,
    ACT_P2_REFRESH,
    ACT_P2_SWL_X1_0,
    ACT_P2_SWL_X1_8,
    ACT_P2_SWL_APC,
    ACT_P2_Q_HIGH,
    ACT_P2_Q_LOW,
    ACT_P2_P_HIGH,
    ACT_P2_P_LOW,
    ACT_P2_SAVE_EE,
    ACT_P2_RESTORE_DEF,
    ACT_PWD_DIGIT_BASE = 50U,
    ACT_SETUP_PRESET_BASE = 100U,
} ui_button_action_t;

#define FACTORY_DEBUG_PIN            "8848"
#define FACTORY_DEBUG_PIN_LEN        4U

#define SETUP_PRESET_BTN_COUNT       12U

static QueueHandle_t s_event_queue;
static QueueHandle_t s_cmd_queue;
static volatile bool s_acquiring = false;
static volatile bool s_debug_entered = false;
static bool s_trace_gap_pending = false;
static lissajous_ui_config_t s_config;

/* Active user-selected control settings (synchronized with STM32G431) */
static uint8_t  s_work_mode    = LOWER_MODE_1VPP | LOWER_MODE_CAL_OUT_EN;
static size_t   s_1vpp_idx     = 6U; /* 256 */
static size_t   s_ttl_idx      = 0U; /* 5 -> T0020: 20um / 4 / 5 = 1 um */
static uint16_t s_pitch_nm     = LOWER_PITCH_NM_DEFAULT;
static bool     s_telem_valid  = false;
static lower_cordic_telem_t s_last_telem;
static bool     s_enc_valid    = false;
static lower_encoder_t s_last_enc;
static uint32_t s_z_flash_until_ms = 0U;
static uint8_t  s_prev_j1_z_cnt = 0U;
static uint16_t s_prev_j2_z_cnt = 0U;
static bool     s_enc_cnt_primed = false;
static bool     s_prev_z_lvl = false;
static bool     s_ttl_wave_valid = false;
static lower_ttl_wave_t s_last_ttl_wave;

/* LVGL widgets */
static lv_display_t *s_display;
static lv_obj_t *s_title_label;
static lv_obj_t *s_link_label;
static lv_obj_t *s_power_label;

static lv_obj_t *s_canvas;
static uint8_t  *s_canvas_buffer;
static lv_color_t *s_plot_bg_buf;
static uint32_t   *s_plot_ts_ms;
static uint32_t    s_sweep_row;
static bool        s_has_live_cursor;
static lv_point_t  s_live_cursor_pt;
static uint32_t    s_last_sample_ms;
static lv_obj_t   *s_z_plot_marker;
static lv_obj_t   *s_z_plot_label;
static bool        s_capture_active;
static bool        s_capture_has_data;
static uint32_t    s_capture_end_ms;
static uint32_t    s_capture_last_tenths;
static lv_obj_t *s_strip_canvas;
static uint8_t  *s_strip_buffer;
static lv_obj_t *s_strip_label;

static lv_obj_t *s_pos_title_label;
static lv_obj_t *s_z_badge;
static lv_obj_t *s_z_led;
static lv_obj_t *s_z_badge_label;
static lv_obj_t *s_dir_badge;
static lv_obj_t *s_dir_badge_label;
static lv_obj_t *s_pos_val_label;
static lv_obj_t *s_z_info_label;
static lv_obj_t *s_pos_sub_label;

static lv_obj_t *s_amp_title_label;
static lv_obj_t *s_qual_badge;
static lv_obj_t *s_qual_badge_label;
static lv_obj_t *s_amp_main_label;
static lv_obj_t *s_amp_sub1_label;
static lv_obj_t *s_amp_sub2_label;

static lv_obj_t *s_cfg_readonly_label;
static lv_obj_t *s_btn_start;
static lv_obj_t *s_btn_stop;
static lv_obj_t *s_btn_capture;
static lv_obj_t *s_btn_capture_lbl;

static void set_btn_enabled(lv_obj_t *btn, bool enabled);
static void refresh_capture_button(uint32_t now_ms);

static lv_obj_t *s_footer_raw_label;
static lv_obj_t *s_footer_cnt_label;

/* Startup readhead configuration page (shown after splash, re-openable via '< Setup') */
static lv_obj_t *s_setup_page;
static lv_obj_t *s_setup_link_lbl;
static lv_obj_t *s_setup_card_1vpp;
static lv_obj_t *s_setup_badge_1vpp;
static lv_obj_t *s_setup_badge_1vpp_lbl;
static lv_obj_t *s_setup_card_ttl;
static lv_obj_t *s_setup_badge_ttl;
static lv_obj_t *s_setup_badge_ttl_lbl;
static lv_obj_t *s_setup_param_title;
static lv_obj_t *s_setup_cal_btn;
static lv_obj_t *s_setup_cal_lbl;
static lv_obj_t *s_setup_preset_btns[SETUP_PRESET_BTN_COUNT];
static lv_obj_t *s_setup_preset_lbls[SETUP_PRESET_BTN_COUNT];
static lv_obj_t *s_setup_summary_lbl;
static lv_obj_t *s_setup_enter_btn;

/* Factory P2.4-P2.7 Debug Mode (PIN locked) */
static lv_obj_t *s_pwd_overlay;
static lv_obj_t *s_pwd_dots_lbl;
static lv_obj_t *s_pwd_err_lbl;
static char      s_pwd_buf[FACTORY_DEBUG_PIN_LEN + 1U];
static uint8_t   s_pwd_len = 0U;

static lv_obj_t *s_p2_page;
static lv_obj_t *s_p2_status_pill;
static lv_obj_t *s_p2_status_lbl;
static lv_obj_t *s_p2_swl_pins_lbl;
static lv_obj_t *s_p2_btn_x1_0;
static lv_obj_t *s_p2_btn_x1_8;
static lv_obj_t *s_p2_btn_apc;
static lv_obj_t *s_p2_btn_q_hi;
static lv_obj_t *s_p2_btn_q_lo;
static lv_obj_t *s_p2_btn_p_hi;
static lv_obj_t *s_p2_btn_p_lo;
static lv_obj_t *s_p2_summary_lbl;
static uint8_t   s_p2_edit_mask = STC_P2_DEFAULT_MASK;
static bool      s_p2_state_valid = false;
static lower_stc_p2_t s_p2_state;

static void refresh_setup_page(void);
static void refresh_pwd_display(void);
static void refresh_p2_page(void);

static bool       s_has_previous_point;
static lv_point_t s_previous_point;

typedef struct
{
    bool valid;
    int32_t min_x;
    int32_t max_x;
    int32_t min_y;
    int32_t max_y;
} shape_metrics_t;

static shape_metrics_t s_shape_metrics;

static uint16_t current_interp_1vpp(void)
{
    return k_interp_1vpp_presets[s_1vpp_idx];
}

static uint16_t current_interp_ttl(void)
{
    return k_interp_ttl_presets[s_ttl_idx];
}

/* Compute resolution in 0.01 nm units (exact for 20um / 4 / 20000 = 0.25 nm). */
static uint32_t compute_res_centi_nm(uint16_t pitch_nm, uint32_t eff_div)
{
    if (eff_div == 0U) {
        return 0U;
    }
    return (uint32_t)((((uint64_t)pitch_nm * 100ULL) + (eff_div / 2U)) / eff_div);
}

static void format_resolution(uint32_t res_centi_nm, char *buf, size_t buf_len)
{
    if (res_centi_nm >= 10000U) {
        const uint32_t nm = (res_centi_nm + 50U) / 100U;
        if ((nm % 1000U) == 0U) {
            snprintf(buf, buf_len, "%u um", (unsigned)(nm / 1000U));
        } else if ((nm % 100U) == 0U) {
            snprintf(buf, buf_len, "%u.%u um", (unsigned)(nm / 1000U), (unsigned)((nm % 1000U) / 100U));
        } else {
            snprintf(buf, buf_len, "%u.%03u um", (unsigned)(nm / 1000U), (unsigned)(nm % 1000U));
        }
        return;
    }
    if ((res_centi_nm % 100U) == 0U) {
        snprintf(buf, buf_len, "%u nm", (unsigned)(res_centi_nm / 100U));
    } else if ((res_centi_nm % 10U) == 0U) {
        snprintf(buf, buf_len, "%u.%u nm", (unsigned)(res_centi_nm / 100U), (unsigned)((res_centi_nm % 100U) / 10U));
    } else {
        snprintf(buf, buf_len, "%u.%02u nm", (unsigned)(res_centi_nm / 100U), (unsigned)(res_centi_nm % 100U));
    }
}

static bool is_ttl_mode(void)
{
    return (s_work_mode & LOWER_MODE_TTL) != 0U;
}

static size_t find_nearest_preset(const uint16_t *table, size_t count, uint16_t target)
{
    size_t best = 0U;
    uint32_t best_diff = 0xFFFFFFFFU;
    size_t i;

    for (i = 0U; i < count; ++i) {
        const uint32_t diff = (table[i] >= target)
            ? (uint32_t)(table[i] - target)
            : (uint32_t)(target - table[i]);
        if (diff < best_diff) {
            best_diff = diff;
            best = i;
        }
    }
    return best;
}

static void reset_shape_metrics(void)
{
    s_shape_metrics.valid = false;
    s_shape_metrics.min_x = 0;
    s_shape_metrics.max_x = 0;
    s_shape_metrics.min_y = 0;
    s_shape_metrics.max_y = 0;
}

static void update_shape_metrics(const lissajous_sample_t *sample)
{
    const int32_t x = sample->x_uv;
    const int32_t y = sample->y_uv;

    if (!s_shape_metrics.valid) {
        s_shape_metrics.min_x = x;
        s_shape_metrics.max_x = x;
        s_shape_metrics.min_y = y;
        s_shape_metrics.max_y = y;
        s_shape_metrics.valid = true;
        return;
    }
    if (x < s_shape_metrics.min_x) { s_shape_metrics.min_x = x; }
    if (x > s_shape_metrics.max_x) { s_shape_metrics.max_x = x; }
    if (y < s_shape_metrics.min_y) { s_shape_metrics.min_y = y; }
    if (y > s_shape_metrics.max_y) { s_shape_metrics.max_y = y; }
}

static void draw_canvas_line(lv_obj_t *canvas, lv_color_t color, uint8_t width,
                             const lv_point_t *points, uint32_t count)
{
    lv_draw_line_dsc_t dsc;
    lv_draw_line_dsc_init(&dsc);
    dsc.color = color;
    dsc.width = width;
    dsc.round_start = 1;
    dsc.round_end = 1;
    lv_canvas_draw_line(canvas, points, count, &dsc);
}

/* Compact quarter-wave Q15 sine table (0..90 deg, 65 entries) for 1Vpp Z-phase canvas marker */
static int32_t ui_sin_q15(uint16_t phase_u16)
{
    static const int16_t k_qsin[65] = {
            0,   804,  1608,  2410,  3212,  4011,  4808,  5602,
         6393,  7179,  7962,  8739,  9512, 10278, 11039, 11793,
        12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530,
        18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
        23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790,
        27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956,
        30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971,
        32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757,
        32767
    };
    const uint16_t q = phase_u16 >> 14;
    const uint16_t sub = phase_u16 & 0x3FFFU;
    const uint16_t a = ((q & 1U) != 0U) ? (uint16_t)(16384U - sub) : sub;
    const uint8_t idx = (uint8_t)(a >> 8);
    const uint8_t frac = (uint8_t)(a & 0xFFU);
    int32_t v = (idx >= 64U) ? (int32_t)k_qsin[64]
                             : ((int32_t)k_qsin[idx] + ((((int32_t)k_qsin[idx + 1U] - (int32_t)k_qsin[idx]) * (int32_t)frac + 128) >> 8));
    return (q >= 2U) ? -v : v;
}

static uint32_t plot_now_ms(void)
{
    const uint32_t ms = lv_tick_get();
    return ((ms == 0U) || (ms == PLOT_TS_LOCKED)) ? 1U : ms;
}

static lv_color_t dot_color_for_age(uint32_t age_ms)
{
    if (age_ms < PLOT_FADE_MID_MS) { return lv_color_hex(0x28D7FE); }
    if (age_ms < PLOT_FADE_OLD_MS) { return lv_color_hex(0x1687A8); }
    return lv_color_hex(0x0B485E);
}

static void draw_plot_background(void)
{
    lv_canvas_fill_bg(s_canvas, lv_color_hex(0x08111F), LV_OPA_COVER);

    /* Unified shaded PWM21 annular zones (green 0.85-1.15V, blue 0.70-0.85V & 1.15-1.30V) for both 1Vpp and TTL */
    {
        const int32_t r_blue_lo = (int32_t)((700000LL * PLOT_DRAW_RADIUS + 750000LL) / LISSAJOUS_EDGE_UV);
        const int32_t r_ok_lo   = (int32_t)((850000LL * PLOT_DRAW_RADIUS + 750000LL) / LISSAJOUS_EDGE_UV);
        const int32_t r_ok_hi   = (int32_t)((1150000LL * PLOT_DRAW_RADIUS + 750000LL) / LISSAJOUS_EDGE_UV);
        const int32_t r_blue_hi = (int32_t)((1300000LL * PLOT_DRAW_RADIUS + 750000LL) / LISSAJOUS_EDGE_UV);
        const int32_t r_blue_lo2 = r_blue_lo * r_blue_lo;
        const int32_t r_ok_lo2   = r_ok_lo * r_ok_lo;
        const int32_t r_ok_hi2   = r_ok_hi * r_ok_hi;
        const int32_t r_blue_hi2 = r_blue_hi * r_blue_hi;
        lv_color_t *const fb = (lv_color_t *)s_canvas_buffer;
        const lv_color_t col_ok_fill   = lv_color_hex(0x0D291E);
        const lv_color_t col_blue_fill = lv_color_hex(0x0B203B);
        for (int32_t y = 0; y < PLOT_HEIGHT; ++y) {
            const int32_t dy = y - PLOT_CENTER_Y;
            const int32_t dy2 = dy * dy;
            if (dy2 > r_blue_hi2) { continue; }
            const size_t row = (size_t)y * PLOT_WIDTH;
            for (int32_t x = 0; x < PLOT_WIDTH; ++x) {
                const int32_t dx = x - PLOT_CENTER_X;
                const int32_t d2 = dx * dx + dy2;
                if ((d2 >= r_ok_lo2) && (d2 <= r_ok_hi2)) {
                    fb[row + (size_t)x] = col_ok_fill;
                } else if ((d2 >= r_blue_lo2) && (d2 <= r_blue_hi2)) {
                    fb[row + (size_t)x] = col_blue_fill;
                }
            }
        }
    }

    /* Crosshair axes */
    lv_point_t h_axis[] = {{0, PLOT_CENTER_Y}, {PLOT_WIDTH - 1, PLOT_CENTER_Y}};
    lv_point_t v_axis[] = {{PLOT_CENTER_X, 0}, {PLOT_CENTER_X, PLOT_HEIGHT - 1}};
    draw_canvas_line(s_canvas, lv_color_hex(0x364B63), 1, h_axis, 2);
    draw_canvas_line(s_canvas, lv_color_hex(0x364B63), 1, v_axis, 2);

    /* Unified 5 alignment rings (0.70 / 0.85 / 1.00 / 1.15 / 1.30 V) for both 1Vpp and TTL */
    {
        lv_draw_arc_dsc_t arc;
        lv_draw_arc_dsc_init(&arc);
        arc.width = 1;
        arc.opa = LV_OPA_COVER;
        const lv_coord_t r_blue_lo = (lv_coord_t)((700000LL * PLOT_DRAW_RADIUS + 750000LL) / LISSAJOUS_EDGE_UV);
        const lv_coord_t r_ok_lo   = (lv_coord_t)((850000LL * PLOT_DRAW_RADIUS + 750000LL) / LISSAJOUS_EDGE_UV);
        const lv_coord_t r_ideal   = (lv_coord_t)((1000000LL * PLOT_DRAW_RADIUS + 750000LL) / LISSAJOUS_EDGE_UV);
        const lv_coord_t r_ok_hi   = (lv_coord_t)((1150000LL * PLOT_DRAW_RADIUS + 750000LL) / LISSAJOUS_EDGE_UV);
        const lv_coord_t r_blue_hi = (lv_coord_t)((1300000LL * PLOT_DRAW_RADIUS + 750000LL) / LISSAJOUS_EDGE_UV);
        arc.color = lv_color_hex(0x2A78D4);
        lv_canvas_draw_arc(s_canvas, PLOT_CENTER_X, PLOT_CENTER_Y, r_blue_lo, 0, 360, &arc);
        lv_canvas_draw_arc(s_canvas, PLOT_CENTER_X, PLOT_CENTER_Y, r_blue_hi, 0, 360, &arc);
        arc.color = lv_color_hex(0x289958);
        lv_canvas_draw_arc(s_canvas, PLOT_CENTER_X, PLOT_CENTER_Y, r_ok_lo, 0, 360, &arc);
        lv_canvas_draw_arc(s_canvas, PLOT_CENTER_X, PLOT_CENTER_Y, r_ok_hi, 0, 360, &arc);
        arc.color = lv_color_hex(0x4AD482);
        lv_canvas_draw_arc(s_canvas, PLOT_CENTER_X, PLOT_CENTER_Y, r_ideal, 0, 360, &arc);
    }

    /* Border frame */
    lv_point_t b_top[]   = {{0, 0}, {PLOT_WIDTH - 1, 0}};
    lv_point_t b_bot[]   = {{0, PLOT_HEIGHT - 1}, {PLOT_WIDTH - 1, PLOT_HEIGHT - 1}};
    lv_point_t b_left[]  = {{0, 0}, {0, PLOT_HEIGHT - 1}};
    lv_point_t b_right[] = {{PLOT_WIDTH - 1, 0}, {PLOT_WIDTH - 1, PLOT_HEIGHT - 1}};
    draw_canvas_line(s_canvas, lv_color_hex(0x203854), 2, b_top, 2);
    draw_canvas_line(s_canvas, lv_color_hex(0x203854), 2, b_bot, 2);
    draw_canvas_line(s_canvas, lv_color_hex(0x203854), 2, b_left, 2);
    draw_canvas_line(s_canvas, lv_color_hex(0x203854), 2, b_right, 2);

    /* Snapshot clean background so expired (0.5 s) dots restore axes & rings cleanly */
    if (s_plot_bg_buf != NULL) {
        memcpy(s_plot_bg_buf, s_canvas_buffer, PLOT_WIDTH * PLOT_HEIGHT * sizeof(lv_color_t));
    }
    if (s_plot_ts_ms != NULL) {
        memset(s_plot_ts_ms, 0, PLOT_WIDTH * PLOT_HEIGHT * sizeof(uint32_t));
    }
    s_sweep_row = 0U;
    s_has_live_cursor = false;
    s_has_previous_point = false;
    lv_obj_invalidate(s_canvas);
}

static void refresh_capture_button(uint32_t now_ms)
{
    if ((s_btn_capture == NULL) || (s_btn_capture_lbl == NULL)) {
        return;
    }
    set_btn_enabled(s_btn_capture, true);
    if (s_capture_active) {
        const uint32_t rem_ms = ((int32_t)(s_capture_end_ms - now_ms) > 0)
                                    ? (s_capture_end_ms - now_ms)
                                    : 0U;
        const uint32_t rem_tenths = (rem_ms + 99U) / 100U;
        lv_label_set_text_fmt(s_btn_capture_lbl, "Cap %u.%us",
                              (unsigned)(rem_tenths / 10U),
                              (unsigned)(rem_tenths % 10U));
        lv_obj_set_style_bg_color(s_btn_capture, lv_color_hex(0xD97706), LV_PART_MAIN);
    } else if (s_capture_has_data) {
        lv_label_set_text(s_btn_capture_lbl, "Held 5s");
        lv_obj_set_style_bg_color(s_btn_capture, lv_color_hex(0x8A5A10), LV_PART_MAIN);
    } else {
        lv_label_set_text(s_btn_capture_lbl, "Cap 5s");
        lv_obj_set_style_bg_color(s_btn_capture, lv_color_hex(0x1F5F99), LV_PART_MAIN);
    }
}

static void hide_z_plot_marker(void)
{
    if (s_z_plot_marker != NULL) {
        lv_obj_add_flag(s_z_plot_marker, LV_OBJ_FLAG_HIDDEN);
    }
    if (s_z_plot_label != NULL) {
        lv_obj_add_flag(s_z_plot_label, LV_OBJ_FLAG_HIDDEN);
    }
}

static void clear_plot(void)
{
    s_capture_active = false;
    s_capture_has_data = false;
    s_capture_last_tenths = 0U;
    hide_z_plot_marker();
    draw_plot_background();
    reset_shape_metrics();
    refresh_capture_button(plot_now_ms());
}

static lv_point_t map_sample(const lissajous_sample_t *sample)
{
    int64_t x = PLOT_CENTER_X + ((int64_t)sample->x_uv * PLOT_DRAW_RADIUS) / LISSAJOUS_EDGE_UV;
    int64_t y = PLOT_CENTER_Y - ((int64_t)sample->y_uv * PLOT_DRAW_RADIUS) / LISSAJOUS_EDGE_UV;
    lv_point_t pt;

    if (x < 3) { x = 3; }
    else if (x >= PLOT_WIDTH - 3) { x = PLOT_WIDTH - 4; }
    if (y < 3) { y = 3; }
    else if (y >= PLOT_HEIGHT - 3) { y = PLOT_HEIGHT - 4; }

    pt.x = (lv_coord_t)x;
    pt.y = (lv_coord_t)y;
    return pt;
}

static void restore_pixel(int x, int y, uint32_t now_ms)
{
    if ((x < 0) || (x >= PLOT_WIDTH) || (y < 0) || (y >= PLOT_HEIGHT)) {
        return;
    }
    const size_t idx = (size_t)y * PLOT_WIDTH + (size_t)x;
    lv_color_t *const fb = (lv_color_t *)s_canvas_buffer;
    const uint32_t ts = (s_plot_ts_ms != NULL) ? s_plot_ts_ms[idx] : 0U;
    if (ts == PLOT_TS_LOCKED) {
        fb[idx] = lv_color_hex(PLOT_COLOR_CAPTURED_HEX);
        return;
    }
    if (ts != 0U) {
        const uint32_t age = now_ms - ts;
        if (age < PLOT_PERSIST_MS) {
            fb[idx] = dot_color_for_age(age);
            return;
        }
        s_plot_ts_ms[idx] = 0U;
    }
    if (s_plot_bg_buf != NULL) {
        fb[idx] = s_plot_bg_buf[idx];
    }
}

static void erase_live_cursor(uint32_t now_ms)
{
    if (!s_has_live_cursor) {
        return;
    }
    const int cx = (int)s_live_cursor_pt.x;
    const int cy = (int)s_live_cursor_pt.y;
    int dy, dx;
    for (dy = -2; dy <= 2; ++dy) {
        for (dx = -2; dx <= 2; ++dx) {
            restore_pixel(cx + dx, cy + dy, now_ms);
        }
    }
}

static void draw_live_cursor(lv_point_t pt)
{
    static const int8_t k_offsets[9][2] = {
        {0, 0}, {-1, 0}, {1, 0}, {0, -1}, {0, 1},
        {-2, 0}, {2, 0}, {0, -2}, {0, 2}
    };
    lv_color_t *const fb = (lv_color_t *)s_canvas_buffer;
    const lv_color_t core = lv_color_hex(0xFFFFFF);
    const lv_color_t rim  = lv_color_hex(0xFFE066);
    size_t i;

    for (i = 0U; i < 9U; ++i) {
        const int px = (int)pt.x + k_offsets[i][0];
        const int py = (int)pt.y + k_offsets[i][1];
        if ((px >= 0) && (px < PLOT_WIDTH) && (py >= 0) && (py < PLOT_HEIGHT)) {
            fb[(size_t)py * PLOT_WIDTH + (size_t)px] = (i < 5U) ? core : rim;
        }
    }
    s_live_cursor_pt = pt;
    s_has_live_cursor = true;
}

/* Dot-mode Lissajous plotting: unified 5-pixel cyan dot with 0.5 s expiry (or gold locked in Cap 5s). */
static void draw_sample(const lissajous_sample_t *sample, uint32_t now_ms)
{
    static const int8_t k_dot[5][2] = {
        {0, 0}, {-1, 0}, {1, 0}, {0, -1}, {0, 1}
    };
    const lv_point_t point = map_sample(sample);
    const bool capturing = s_capture_active;
    const lv_color_t fresh = capturing ? lv_color_hex(PLOT_COLOR_CAPTURED_HEX)
                                       : dot_color_for_age(0U);
    lv_color_t *const fb = (lv_color_t *)s_canvas_buffer;
    size_t i;

    erase_live_cursor(now_ms);
    for (i = 0U; i < 5U; ++i) {
        const int px = (int)point.x + k_dot[i][0];
        const int py = (int)point.y + k_dot[i][1];
        if ((px >= 0) && (px < PLOT_WIDTH) && (py >= 0) && (py < PLOT_HEIGHT)) {
            const size_t idx = (size_t)py * PLOT_WIDTH + (size_t)px;
            if (s_plot_ts_ms != NULL) {
                if (capturing) {
                    s_plot_ts_ms[idx] = PLOT_TS_LOCKED;
                    fb[idx] = fresh;
                } else if (s_plot_ts_ms[idx] != PLOT_TS_LOCKED) {
                    s_plot_ts_ms[idx] = now_ms;
                    fb[idx] = fresh;
                }
            } else {
                fb[idx] = fresh;
            }
        }
    }
    draw_live_cursor(point);
    s_last_sample_ms = now_ms;
    s_previous_point = point;
    s_has_previous_point = true;
}

/* Incremental background sweep: expires dots after 0.5 s and hides live cursor on idle/fault TTL. */
static bool sweep_expired_dots(uint32_t now_ms)
{
    if ((s_plot_ts_ms == NULL) || (s_plot_bg_buf == NULL)) {
        return false;
    }
    lv_color_t *const fb = (lv_color_t *)s_canvas_buffer;
    bool dirty = false;
    uint32_t r;

    for (r = 0U; r < PLOT_SWEEP_ROWS_PER_TICK; ++r) {
        const uint32_t y = s_sweep_row;
        const size_t row_off = (size_t)y * PLOT_WIDTH;
        uint32_t x;

        s_sweep_row = (y + 1U >= PLOT_HEIGHT) ? 0U : (y + 1U);
        for (x = 0U; x < PLOT_WIDTH; ++x) {
            const size_t idx = row_off + x;
            const uint32_t ts = s_plot_ts_ms[idx];
            if ((ts == 0U) || (ts == PLOT_TS_LOCKED)) {
                continue;
            }
            const uint32_t age = now_ms - ts;
            if (age >= PLOT_PERSIST_MS) {
                s_plot_ts_ms[idx] = 0U;
                fb[idx] = s_plot_bg_buf[idx];
                dirty = true;
            } else {
                const lv_color_t target = dot_color_for_age(age);
                if (fb[idx].full != target.full) {
                    fb[idx] = target;
                    dirty = true;
                }
            }
        }
    }

    if (is_ttl_mode() && s_has_live_cursor && ((now_ms - s_last_sample_ms) >= PLOT_PERSIST_MS)) {
        erase_live_cursor(now_ms);
        s_has_live_cursor = false;
        dirty = true;
    } else if (dirty && s_has_live_cursor) {
        draw_live_cursor(s_live_cursor_pt);
    }
    return dirty;
}

static uint16_t telem_radius_mv(uint16_t vpp_mv, bool ttl)
{
    return ttl ? (uint16_t)((vpp_mv + 1U) / 2U) : vpp_mv;
}

static void get_active_z_state(bool ttl, uint32_t now_ms,
                               bool *out_lvl, uint32_t *out_cnt,
                               bool *out_valid, bool *out_flashing)
{
    bool lvl = false;
    uint32_t cnt = 0U;
    bool valid = false;

    if (s_enc_valid) {
        if (ttl) {
            lvl = (s_last_enc.flags & LOWER_ENC_FLAG_J2_Z_LEVEL) != 0U;
            cnt = (uint32_t)s_last_enc.j2_index_count;
            valid = (s_last_enc.flags & LOWER_ENC_FLAG_J2_Z_VALID) != 0U;
        } else {
            lvl = (s_last_enc.flags & LOWER_ENC_FLAG_J1_Z_LEVEL) != 0U;
            cnt = (uint32_t)s_last_enc.j1_z_count;
            valid = (s_last_enc.flags & LOWER_ENC_FLAG_J1_Z_VALID) != 0U;
        }
    } else if (ttl && s_ttl_wave_valid) {
        lvl = (s_last_ttl_wave.flags & LOWER_TTL_WAVE_Z_LEVEL) != 0U;
    }

    *out_lvl = lvl;
    *out_cnt = cnt;
    *out_valid = valid;
    *out_flashing = (s_z_flash_until_ms != 0U) &&
                    ((int32_t)(now_ms - s_z_flash_until_ms) < 0);
}

static bool is_ttl_single_ch_fault(bool *out_a_act, bool *out_b_act)
{
    const bool a_act = s_ttl_wave_valid && ((s_last_ttl_wave.flags & LOWER_TTL_WAVE_A_ACTIVE) != 0U);
    const bool b_act = s_ttl_wave_valid && ((s_last_ttl_wave.flags & LOWER_TTL_WAVE_B_ACTIVE) != 0U);
    if (out_a_act != NULL) { *out_a_act = a_act; }
    if (out_b_act != NULL) { *out_b_act = b_act; }
    return is_ttl_mode() && s_ttl_wave_valid && (a_act != b_act);
}

/*
 * Bottom 380x64 visual strip:
 *   - 1Vpp mode: PWM21 radius R gauge (0..1500 mV) + bottom Z pulse bar (y=54..60)
 *   - TTL  mode: 3-channel hardware-captured A/B/Z oscilloscope strip + phase-gap bar
 */
static void redraw_bottom_strip(void)
{
    lv_draw_rect_dsc_t rect;
    const uint32_t now_ms = plot_now_ms();
    bool z_lvl = false, z_valid = false, z_flashing = false;
    uint32_t z_cnt = 0U;

    lv_canvas_fill_bg(s_strip_canvas, lv_color_hex(0x0B1626), LV_OPA_COVER);
    lv_draw_rect_dsc_init(&rect);
    rect.bg_opa = LV_OPA_COVER;
    rect.border_width = 0;

    get_active_z_state(is_ttl_mode(), now_ms, &z_lvl, &z_cnt, &z_valid, &z_flashing);

    if (!is_ttl_mode()) {
        /* 1Vpp PWM21 Radius Alignment Gauge (0..1500 mV) + bottom Z pulse bar */
        const uint16_t r_mv = s_telem_valid ? telem_radius_mv(s_last_telem.vpp_avg_mv, false) : 0U;
        const lv_coord_t x_blue_lo = (lv_coord_t)((700U * (STRIP_WIDTH - 4U)) / 1500U + 2U);
        const lv_coord_t x_ok_lo   = (lv_coord_t)((850U * (STRIP_WIDTH - 4U)) / 1500U + 2U);
        const lv_coord_t x_nom     = (lv_coord_t)((1000U * (STRIP_WIDTH - 4U)) / 1500U + 2U);
        const lv_coord_t x_ok_hi   = (lv_coord_t)((1150U * (STRIP_WIDTH - 4U)) / 1500U + 2U);
        const lv_coord_t x_blue_hi = (lv_coord_t)((1300U * (STRIP_WIDTH - 4U)) / 1500U + 2U);
        uint32_t clamped = (r_mv > 1500U) ? 1500U : r_mv;
        lv_coord_t fill_w = (lv_coord_t)((clamped * (STRIP_WIDTH - 4U)) / 1500U);

        /* Highlight blue usable zones (700..850, 1150..1300) and green OK zone (850..1150) */
        rect.bg_color = lv_color_hex(0x102A4C);
        lv_canvas_draw_rect(s_strip_canvas, x_blue_lo, 2, (lv_coord_t)(x_ok_lo - x_blue_lo), 48, &rect);
        lv_canvas_draw_rect(s_strip_canvas, x_ok_hi, 2, (lv_coord_t)(x_blue_hi - x_ok_hi), 48, &rect);
        rect.bg_color = lv_color_hex(0x112E20);
        lv_canvas_draw_rect(s_strip_canvas, x_ok_lo, 2, (lv_coord_t)(x_ok_hi - x_ok_lo), 48, &rect);

        /* Live amplitude fill bar (y=24..48) */
        if (fill_w > 0) {
            if (s_telem_valid && (s_last_telem.signal_quality & LOWER_SIG_CLIP)) {
                rect.bg_color = lv_color_hex(0xB83232);
            } else if (s_telem_valid && (s_last_telem.signal_quality & LOWER_SIG_OK)) {
                rect.bg_color = lv_color_hex(0x1E8E5A);
            } else if (s_telem_valid && (s_last_telem.signal_quality & LOWER_SIG_USABLE)) {
                rect.bg_color = lv_color_hex(0x2074D4);
            } else {
                rect.bg_color = lv_color_hex(0xA67518);
            }
            lv_canvas_draw_rect(s_strip_canvas, 2, 24, fill_w, 24, &rect);
        }

        /* 1000 mV ideal radius centerline tick */
        lv_point_t tick[] = {{x_nom, 2}, {x_nom, 50}};
        draw_canvas_line(s_strip_canvas, lv_color_hex(0x7CF5B5), 1, tick, 2);

        /* Bottom Z pulse indicator bar (y=54..60) */
        rect.bg_color = z_flashing ? lv_color_hex(0x22C55E) : lv_color_hex(0x262E38);
        lv_canvas_draw_rect(s_strip_canvas, 2, 54, STRIP_WIDTH - 4, 6, &rect);

        lv_obj_set_style_text_color(s_strip_label, lv_color_hex(0xE0F2FF), LV_PART_MAIN);
        if (s_telem_valid) {
            const uint32_t deg_x10 = (uint32_t)s_last_telem.phase_u16 * 3600U / 65536U;
            lv_label_set_text_fmt(s_strip_label,
                                  "1Vpp R:%umV  Ph:%u.%udeg  Z:%u(#%" PRIu32 ")",
                                  (unsigned)r_mv,
                                  (unsigned)(deg_x10 / 10U),
                                  (unsigned)(deg_x10 % 10U),
                                  z_lvl ? 1U : 0U, z_cnt);
        } else {
            lv_label_set_text_fmt(s_strip_label,
                                  "1Vpp R: ---- mV  Z:%u(#%" PRIu32 ")",
                                  z_lvl ? 1U : 0U, z_cnt);
        }
    } else {
        /* 3-Channel Hardware-Captured Raw TTL A/B/Z Oscilloscope Strip (380x64) */
        const uint32_t rate_hz = s_telem_valid ? s_last_telem.ttl_edge_rate_hz : 0U;
        bool a_act = false, b_act = false;
        const bool single_fault = is_ttl_single_ch_fault(&a_act, &b_act);
        const lv_coord_t x0_wave = 16;
        const lv_coord_t wave_w  = STRIP_WIDTH - 20;
        const lv_coord_t y_a_hi = 21, y_a_lo = 31;
        const lv_coord_t y_b_hi = 36, y_b_lo = 46;
        const lv_coord_t y_z_hi = 51, y_z_lo = 60;
        lv_color_t wave_a_col = lv_color_hex(0x3CF29C);
        lv_color_t wave_b_col = lv_color_hex(0x28D7FE);
        const lv_color_t wave_z_col = lv_color_hex(0xE879F9);

        if (s_telem_valid && (s_last_telem.signal_quality & LOWER_SIG_LOST)) {
            wave_a_col = lv_color_hex(0x556475);
            wave_b_col = lv_color_hex(0x445261);
        } else if (s_telem_valid && (s_last_telem.signal_quality & LOWER_SIG_CLIP)) {
            wave_a_col = lv_color_hex(0xFF5A5A);
            wave_b_col = lv_color_hex(0xFF9C40);
        } else if (s_telem_valid && (s_last_telem.signal_quality & LOWER_SIG_WEAK)) {
            wave_a_col = lv_color_hex(0xF5C242);
            wave_b_col = lv_color_hex(0xD69E2E);
        }
        if (single_fault) {
            if (!a_act) { wave_a_col = lv_color_hex(0x445261); }
            if (!b_act) { wave_b_col = lv_color_hex(0x445261); }
        }

        if (s_ttl_wave_valid && (s_last_ttl_wave.sample_count > 1U)) {
            const uint32_t n = (s_last_ttl_wave.sample_count > LOWER_TTL_WAVE_SAMPLES)
                                   ? LOWER_TTL_WAVE_SAMPLES : s_last_ttl_wave.sample_count;
            int first_a_rise = -1;
            int first_b_rise = -1;

            /* Find rising edges for alignment ticks and A->B phase-gap bar */
            for (uint32_t i = 1U; i < n; ++i) {
                const uint8_t pa = (s_last_ttl_wave.a_bits[(i - 1U) >> 3] >> ((i - 1U) & 7U)) & 1U;
                const uint8_t ca = (s_last_ttl_wave.a_bits[i >> 3] >> (i & 7U)) & 1U;
                const uint8_t pz = (s_last_ttl_wave.z_bits[(i - 1U) >> 3] >> ((i - 1U) & 7U)) & 1U;
                const uint8_t cz = (s_last_ttl_wave.z_bits[i >> 3] >> (i & 7U)) & 1U;
                const lv_coord_t rx = (lv_coord_t)(x0_wave + (int32_t)((i * (uint32_t)wave_w) / (n - 1U)));
                if (!pa && ca) {
                    lv_point_t guide[] = {{rx, 20}, {rx, 47}};
                    draw_canvas_line(s_strip_canvas, lv_color_hex(0x284664), 1, guide, 2);
                    if (first_a_rise < 0) { first_a_rise = (int)rx; }
                }
                if (!pz && cz) {
                    lv_point_t zguide[] = {{rx, 20}, {rx, 61}};
                    draw_canvas_line(s_strip_canvas, lv_color_hex(0x5A2468), 1, zguide, 2);
                }
                const uint8_t pb = (s_last_ttl_wave.b_bits[(i - 1U) >> 3] >> ((i - 1U) & 7U)) & 1U;
                const uint8_t cb = (s_last_ttl_wave.b_bits[i >> 3] >> (i & 7U)) & 1U;
                if (!pb && cb && (first_a_rise >= 0) && (first_b_rise < 0)) {
                    first_b_rise = (int)rx;
                }
            }

            /* Highlight measured A->B phase difference gap in amber (only when both channels valid) */
            if (!single_fault && (s_last_ttl_wave.flags & LOWER_TTL_WAVE_PHASE_VALID) &&
                (first_a_rise >= 0) && (first_b_rise > first_a_rise)) {
                rect.bg_color = lv_color_hex(0xF59E0B);
                lv_canvas_draw_rect(s_strip_canvas, (lv_coord_t)first_a_rise, 33,
                                    (lv_coord_t)(first_b_rise - first_a_rise), 2, &rect);
            }

            /* Render raw hardware-captured A, B & Z square waveforms */
            lv_coord_t prev_x = x0_wave;
            lv_coord_t prev_ya = ((s_last_ttl_wave.a_bits[0] & 1U) != 0U) ? y_a_hi : y_a_lo;
            lv_coord_t prev_yb = ((s_last_ttl_wave.b_bits[0] & 1U) != 0U) ? y_b_hi : y_b_lo;
            lv_coord_t prev_yz = ((s_last_ttl_wave.z_bits[0] & 1U) != 0U) ? y_z_hi : y_z_lo;
            for (uint32_t i = 1U; i < n; ++i) {
                const lv_coord_t x = (lv_coord_t)(x0_wave + (int32_t)((i * (uint32_t)wave_w) / (n - 1U)));
                const lv_coord_t ya = ((s_last_ttl_wave.a_bits[i >> 3] >> (i & 7U)) & 1U) ? y_a_hi : y_a_lo;
                const lv_coord_t yb = ((s_last_ttl_wave.b_bits[i >> 3] >> (i & 7U)) & 1U) ? y_b_hi : y_b_lo;
                const lv_coord_t yz = ((s_last_ttl_wave.z_bits[i >> 3] >> (i & 7U)) & 1U) ? y_z_hi : y_z_lo;
                lv_point_t sa_h[] = {{prev_x, prev_ya}, {x, prev_ya}};
                lv_point_t sb_h[] = {{prev_x, prev_yb}, {x, prev_yb}};
                lv_point_t sz_h[] = {{prev_x, prev_yz}, {x, prev_yz}};
                draw_canvas_line(s_strip_canvas, wave_a_col, 1, sa_h, 2);
                draw_canvas_line(s_strip_canvas, wave_b_col, 1, sb_h, 2);
                draw_canvas_line(s_strip_canvas, wave_z_col, 1, sz_h, 2);
                if (ya != prev_ya) {
                    lv_point_t sa_v[] = {{x, prev_ya}, {x, ya}};
                    draw_canvas_line(s_strip_canvas, wave_a_col, 1, sa_v, 2);
                }
                if (yb != prev_yb) {
                    lv_point_t sb_v[] = {{x, prev_yb}, {x, yb}};
                    draw_canvas_line(s_strip_canvas, wave_b_col, 1, sb_v, 2);
                }
                if (yz != prev_yz) {
                    lv_point_t sz_v[] = {{x, prev_yz}, {x, yz}};
                    draw_canvas_line(s_strip_canvas, wave_z_col, 1, sz_v, 2);
                }
                prev_x = x;
                prev_ya = ya;
                prev_yb = yb;
                prev_yz = yz;
            }

            /* Crisp tiny A / B / Z swatch indicators on left margin */
            rect.bg_color = wave_a_col;
            lv_canvas_draw_rect(s_strip_canvas, 4, 22, 7, 9, &rect);
            rect.bg_color = wave_b_col;
            lv_canvas_draw_rect(s_strip_canvas, 4, 37, 7, 9, &rect);
            rect.bg_color = wave_z_col;
            lv_canvas_draw_rect(s_strip_canvas, 4, 52, 7, 9, &rect);

            if (single_fault) {
                const unsigned la = (s_last_ttl_wave.flags & LOWER_TTL_WAVE_A_LEVEL) ? 1U : 0U;
                const unsigned lb = (s_last_ttl_wave.flags & LOWER_TTL_WAVE_B_LEVEL) ? 1U : 0U;
                lv_obj_set_style_text_color(s_strip_label, lv_color_hex(0xFF6B6B), LV_PART_MAIN);
                lv_label_set_text_fmt(s_strip_label,
                                      "1-CH FAULT: %s LOST!  A:%u B:%u Z:%u",
                                      a_act ? "B" : "A", la, lb, z_lvl ? 1U : 0U);
            } else if (s_last_ttl_wave.flags & LOWER_TTL_WAVE_PHASE_VALID) {
                const int dph = (int)s_last_ttl_wave.phase_diff_ddeg;
                const int dph_abs = (dph < 0) ? -dph : dph;
                const char dph_sgn = (dph < 0) ? '-' : '+';
                char rate_buf[16];
                if (rate_hz >= 1000U) {
                    snprintf(rate_buf, sizeof(rate_buf), "%u.%uk",
                             (unsigned)(rate_hz / 1000U), (unsigned)((rate_hz % 1000U) / 100U));
                } else {
                    snprintf(rate_buf, sizeof(rate_buf), "%" PRIu32 "Hz", rate_hz);
                }
                lv_obj_set_style_text_color(s_strip_label, lv_color_hex(0xE0F2FF), LV_PART_MAIN);
                lv_label_set_text_fmt(s_strip_label,
                                      "TTL dPh:%c%d.%d DA:%u%% DB:%u%% Z:%u %s",
                                      dph_sgn, dph_abs / 10, dph_abs % 10,
                                      (unsigned)(s_last_ttl_wave.duty_a_permille / 10U),
                                      (unsigned)(s_last_ttl_wave.duty_b_permille / 10U),
                                      z_lvl ? 1U : 0U, rate_buf);
            } else {
                const unsigned la = (s_last_ttl_wave.flags & LOWER_TTL_WAVE_A_LEVEL) ? 1U : 0U;
                const unsigned lb = (s_last_ttl_wave.flags & LOWER_TTL_WAVE_B_LEVEL) ? 1U : 0U;
                lv_obj_set_style_text_color(s_strip_label, lv_color_hex(0xE0F2FF), LV_PART_MAIN);
                lv_label_set_text_fmt(s_strip_label,
                                      "TTL STATIC  A:%u B:%u Z:%u(#%" PRIu32 ")  Vel:0",
                                      la, lb, z_lvl ? 1U : 0U, z_cnt);
            }
        } else {
            lv_obj_set_style_text_color(s_strip_label, lv_color_hex(0xE0F2FF), LV_PART_MAIN);
            lv_label_set_text(s_strip_label, "TTL Scope: waiting TIM3 capture...");
        }
    }

    /* Strip border */
    lv_point_t s_top[] = {{0, 0}, {STRIP_WIDTH - 1, 0}};
    lv_point_t s_bot[] = {{0, STRIP_HEIGHT - 1}, {STRIP_WIDTH - 1, STRIP_HEIGHT - 1}};
    draw_canvas_line(s_strip_canvas, lv_color_hex(0x203854), 1, s_top, 2);
    draw_canvas_line(s_strip_canvas, lv_color_hex(0x203854), 1, s_bot, 2);
}

static void enqueue_command(lissajous_ui_cmd_kind_t kind)
{
    if (s_cmd_queue == NULL) {
        return;
    }
    lissajous_ui_cmd_t cmd = {
        .kind        = kind,
        .work_mode   = s_work_mode,
        .interp_1vpp = current_interp_1vpp(),
        .interp_ttl  = current_interp_ttl(),
        .pitch_nm    = s_pitch_nm,
        .stc_p2_mask = s_p2_edit_mask,
    };
    if (xQueueSend(s_cmd_queue, &cmd, 0) != pdTRUE) {
        lissajous_ui_cmd_t dropped;
        (void)xQueueReceive(s_cmd_queue, &dropped, 0);
        (void)xQueueSend(s_cmd_queue, &cmd, 0);
    }
}

static void refresh_pwd_display(void)
{
    char disp[16];
    size_t pos = 0U;
    if (s_pwd_dots_lbl == NULL) {
        return;
    }
    for (uint8_t i = 0U; i < FACTORY_DEBUG_PIN_LEN; ++i) {
        if (i > 0U) { disp[pos++] = ' '; disp[pos++] = ' '; }
        disp[pos++] = (i < s_pwd_len) ? '*' : '_';
    }
    disp[pos] = '\0';
    lv_label_set_text(s_pwd_dots_lbl, disp);
}

static void style_p2_toggle_btn(lv_obj_t *btn, bool selected, uint32_t sel_bg, uint32_t sel_border)
{
    if (btn == NULL) { return; }
    if (selected) {
        lv_obj_set_style_bg_color(btn, lv_color_hex(sel_bg), LV_PART_MAIN);
        lv_obj_set_style_border_color(btn, lv_color_hex(sel_border), LV_PART_MAIN);
        lv_obj_set_style_border_width(btn, 2, LV_PART_MAIN);
    } else {
        lv_obj_set_style_bg_color(btn, lv_color_hex(0x15273A), LV_PART_MAIN);
        lv_obj_set_style_border_color(btn, lv_color_hex(0x284360), LV_PART_MAIN);
        lv_obj_set_style_border_width(btn, 1, LV_PART_MAIN);
    }
}

static void refresh_p2_page(void)
{
    if (s_p2_page == NULL) {
        return;
    }
    const uint8_t m = s_p2_edit_mask;
    const uint8_t swl = (uint8_t)(m & STC_P2_SWL_MASK);
    const bool q_hi = (m & STC_P2_BIT_Q_POL) != 0U;
    const bool p_hi = (m & STC_P2_BIT_P_POL) != 0U;
    const char *swl_name = (swl == STC_P2_SWL_X1_0) ? "x1.0" :
                           (swl == STC_P2_SWL_X1_8) ? "x1.8" :
                           (swl == STC_P2_SWL_APC)  ? "APC"  : "OFF";

    style_p2_toggle_btn(s_p2_btn_x1_0, swl == STC_P2_SWL_X1_0, 0x0B84C6, 0x4EE6FF);
    style_p2_toggle_btn(s_p2_btn_x1_8, swl == STC_P2_SWL_X1_8, 0x168A4E, 0x52E5A0);
    style_p2_toggle_btn(s_p2_btn_apc,  swl == STC_P2_SWL_APC,  0x9333EA, 0xE879F9);
    style_p2_toggle_btn(s_p2_btn_q_hi, q_hi,  0x168A4E, 0x52E5A0);
    style_p2_toggle_btn(s_p2_btn_q_lo, !q_hi, 0xB45309, 0xFBBF24);
    style_p2_toggle_btn(s_p2_btn_p_hi, p_hi,  0x168A4E, 0x52E5A0);
    style_p2_toggle_btn(s_p2_btn_p_lo, !p_hi, 0xB45309, 0xFBBF24);

    if (s_p2_swl_pins_lbl != NULL) {
        lv_label_set_text_fmt(s_p2_swl_pins_lbl, "P24(SWL1)=%c  P25(SWL2)=%c",
                              (m & STC_P2_BIT_SWL1) ? 'H' : 'L',
                              (m & STC_P2_BIT_SWL2) ? 'H' : 'L');
    }

    if (s_p2_summary_lbl != NULL) {
        const char *ee_tag = "EE:UNKNOWN";
        if (s_p2_state_valid) {
            if (s_p2_state.state & LOWER_STC_P2_ST_EEPROM_SYNC) {
                ee_tag = "EE:SYNC";
            } else if (s_p2_state.state & LOWER_STC_P2_ST_EEPROM_OK) {
                ee_tag = "EE:DIFF";
            } else {
                ee_tag = "EE:EMPTY";
            }
        }
        lv_label_set_text_fmt(s_p2_summary_lbl,
                              "P24=%u P25=%u (%s)  |  Q(P26)=%s  |  P(P27)=%s  [%s]",
                              (m & STC_P2_BIT_SWL1) ? 1U : 0U,
                              (m & STC_P2_BIT_SWL2) ? 1U : 0U,
                              swl_name,
                              q_hi ? "HIGH" : "LOW",
                              p_hi ? "HIGH" : "LOW",
                              ee_tag);
    }

    if ((s_p2_status_pill != NULL) && (s_p2_status_lbl != NULL)) {
        if (!s_p2_state_valid) {
            lv_obj_set_style_bg_color(s_p2_status_pill, lv_color_hex(0x364556), LV_PART_MAIN);
            lv_label_set_text(s_p2_status_lbl, "STC32: QUERYING...");
        } else if (s_p2_state.state & LOWER_STC_P2_ST_BUSY) {
            lv_obj_set_style_bg_color(s_p2_status_pill, lv_color_hex(0xB45309), LV_PART_MAIN);
            lv_label_set_text(s_p2_status_lbl, "STC32 BUSY...");
        } else if (s_p2_state.state & LOWER_STC_P2_ST_UNSUPPORTED) {
            lv_obj_set_style_bg_color(s_p2_status_pill, lv_color_hex(0xB45309), LV_PART_MAIN);
            lv_label_set_text(s_p2_status_lbl, "OLD STC FW (REFLASH)");
        } else if (s_p2_state.state & LOWER_STC_P2_ST_TIMEOUT) {
            lv_obj_set_style_bg_color(s_p2_status_pill, lv_color_hex(0xB91C1C), LV_PART_MAIN);
            lv_label_set_text(s_p2_status_lbl, "NO STC32 RESP (TIMEOUT)");
        } else if (s_p2_state.state & LOWER_STC_P2_ST_ERROR) {
            lv_obj_set_style_bg_color(s_p2_status_pill, lv_color_hex(0xB91C1C), LV_PART_MAIN);
            lv_label_set_text(s_p2_status_lbl, (s_p2_state.stc_status == ADC_DEBUG_STATUS_EEPROM_ERR)
                                               ? "EEPROM ERR (ISP SIZE)"
                                               : "STC32 CMD ERROR");
        } else if ((s_p2_state.state & LOWER_STC_P2_ST_VALID) &&
                   (s_p2_state.state & LOWER_STC_P2_ST_EEPROM_SYNC)) {
            lv_obj_set_style_bg_color(s_p2_status_pill, lv_color_hex(0x168A4E), LV_PART_MAIN);
            lv_label_set_text_fmt(s_p2_status_lbl, "J%u OK | EEPROM SAVED",
                                  s_p2_state.active_port ? 1U : 2U);
        } else if (s_p2_state.state & LOWER_STC_P2_ST_VALID) {
            lv_obj_set_style_bg_color(s_p2_status_pill, lv_color_hex(0x0B84C6), LV_PART_MAIN);
            lv_label_set_text_fmt(s_p2_status_lbl, "J%u LIVE (UNSAVED)",
                                  s_p2_state.active_port ? 1U : 2U);
        }
    }
}

static void submit_pin_check(void)
{
    s_pwd_buf[s_pwd_len] = '\0';
    if ((s_pwd_len == FACTORY_DEBUG_PIN_LEN) &&
        (strcmp(s_pwd_buf, FACTORY_DEBUG_PIN) == 0)) {
        s_pwd_len = 0U;
        s_pwd_buf[0] = '\0';
        refresh_pwd_display();
        if (s_pwd_err_lbl != NULL) { lv_label_set_text(s_pwd_err_lbl, ""); }
        if (s_pwd_overlay != NULL) { lv_obj_add_flag(s_pwd_overlay, LV_OBJ_FLAG_HIDDEN); }
        s_p2_state_valid = false;
        refresh_p2_page();
        if (s_p2_page != NULL) {
            lv_obj_clear_flag(s_p2_page, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(s_p2_page);
        }
        enqueue_command(UI_CMD_STC_P2_QUERY);
    } else {
        s_pwd_len = 0U;
        s_pwd_buf[0] = '\0';
        refresh_pwd_display();
        if (s_pwd_err_lbl != NULL) {
            lv_label_set_text(s_pwd_err_lbl, "Wrong PIN! Try again");
        }
    }
}

static void set_btn_enabled(lv_obj_t *btn, bool enabled)
{
    if (btn == NULL) {
        return;
    }
    if (enabled) {
        lv_obj_clear_state(btn, LV_STATE_DISABLED);
        lv_obj_set_style_opa(btn, LV_OPA_COVER, LV_PART_MAIN);
    } else {
        lv_obj_add_state(btn, LV_STATE_DISABLED);
        lv_obj_set_style_opa(btn, LV_OPA_40, LV_PART_MAIN);
    }
}

static void refresh_control_styles(void)
{
    const bool ttl = is_ttl_mode();
    const bool acq = s_acquiring;
    const bool cal_on = (s_work_mode & LOWER_MODE_CAL_OUT_EN) != 0U;
    const uint16_t n = ttl ? current_interp_ttl() : current_interp_1vpp();
    const uint32_t eff_div = ttl ? ((uint32_t)n * LOWER_TTL_QUAD_FACTOR) : (uint32_t)n;
    const uint32_t res_centi_nm = compute_res_centi_nm(s_pitch_nm, eff_div);
    char res_buf[24];
    format_resolution(res_centi_nm, res_buf, sizeof(res_buf));

    if (ttl) {
        lv_label_set_text(s_title_label, acq ? "GRATING [TTL] RUN" : "GRATING [TTL] IDLE");
    } else {
        lv_label_set_text(s_title_label, acq ? "GRATING [1Vpp] RUN" : "GRATING [1Vpp] IDLE");
    }
    lv_label_set_text(s_pos_title_label, ttl ? "TTL POS (20um/4/N)" : "1Vpp POS (20um/N)");
    lv_label_set_text(s_amp_title_label, ttl ? "LISSAJOUS (J2 STC32)" : "LISSAJOUS (J1 ADC)");

    /* Read-only active config banner (changes are only allowed on Level-1 Setup page) */
    if (ttl) {
        lv_obj_set_style_text_color(s_cfg_readonly_label, lv_color_hex(0x52E5A0), LV_PART_MAIN);
        lv_label_set_text_fmt(s_cfg_readonly_label, "TTL %s | N=%ux (%s) | Locked",
                              k_ttl_model_codes[s_ttl_idx], (unsigned)n, res_buf);
    } else {
        lv_obj_set_style_text_color(s_cfg_readonly_label, lv_color_hex(0x8DE8FF), LV_PART_MAIN);
        lv_label_set_text_fmt(s_cfg_readonly_label, "1Vpp | N=%ux (%s) | Cal:%s",
                              (unsigned)n, res_buf,
                              cal_on ? "ON" : "OFF");
    }

    set_btn_enabled(s_btn_start, !acq);
    set_btn_enabled(s_btn_stop, acq);
    refresh_capture_button(plot_now_ms());

    redraw_bottom_strip();
    refresh_setup_page();
}

static void refresh_setup_page(void)
{
    if (s_setup_page == NULL) {
        return;
    }

    const bool ttl = is_ttl_mode();
    const bool cal_on = (s_work_mode & LOWER_MODE_CAL_OUT_EN) != 0U;
    const uint16_t *table = ttl ? k_interp_ttl_presets : k_interp_1vpp_presets;
    const size_t count = ttl ? ARRAY_LEN(k_interp_ttl_presets) : ARRAY_LEN(k_interp_1vpp_presets);
    const size_t active_idx = ttl ? s_ttl_idx : s_1vpp_idx;
    const uint16_t n = ttl ? current_interp_ttl() : current_interp_1vpp();
    const uint32_t eff_div = ttl ? ((uint32_t)n * LOWER_TTL_QUAD_FACTOR) : (uint32_t)n;
    /* Compute resolution in 0.01 nm units (exact for 0.25 nm on KS20-N T80KD) */
    const uint32_t res_centi_nm = compute_res_centi_nm(s_pitch_nm, eff_div);
    char res_buf[24];
    format_resolution(res_centi_nm, res_buf, sizeof(res_buf));

    /* Highlight active readhead card */
    if (!ttl) {
        lv_obj_set_style_bg_color(s_setup_card_1vpp, lv_color_hex(0x0E3558), LV_PART_MAIN);
        lv_obj_set_style_border_color(s_setup_card_1vpp, lv_color_hex(0x28D7FE), LV_PART_MAIN);
        lv_obj_set_style_border_width(s_setup_card_1vpp, 2, LV_PART_MAIN);
        lv_obj_set_style_bg_color(s_setup_badge_1vpp, lv_color_hex(0x0B84C6), LV_PART_MAIN);
        lv_label_set_text(s_setup_badge_1vpp_lbl, "ACTIVE");

        lv_obj_set_style_bg_color(s_setup_card_ttl, lv_color_hex(0x0D1B2A), LV_PART_MAIN);
        lv_obj_set_style_border_color(s_setup_card_ttl, lv_color_hex(0x1E3A5F), LV_PART_MAIN);
        lv_obj_set_style_border_width(s_setup_card_ttl, 1, LV_PART_MAIN);
        lv_obj_set_style_bg_color(s_setup_badge_ttl, lv_color_hex(0x223244), LV_PART_MAIN);
        lv_label_set_text(s_setup_badge_ttl_lbl, "SELECT");

        lv_label_set_text(s_setup_param_title, "1Vpp CORDIC Subdivision (N) - Select Factor");
        lv_obj_set_style_text_color(s_setup_param_title, lv_color_hex(0x28D7FE), LV_PART_MAIN);

        lv_obj_clear_flag(s_setup_cal_btn, LV_OBJ_FLAG_HIDDEN);
        if (cal_on) {
            lv_obj_set_style_bg_color(s_setup_cal_btn, lv_color_hex(0x1E7E4E), LV_PART_MAIN);
            lv_label_set_text(s_setup_cal_lbl, "CalOut: ON");
        } else {
            lv_obj_set_style_bg_color(s_setup_cal_btn, lv_color_hex(0x3B4654), LV_PART_MAIN);
            lv_label_set_text(s_setup_cal_lbl, "CalOut: OFF");
        }
        lv_obj_set_style_bg_color(s_setup_enter_btn, lv_color_hex(0x0B84C6), LV_PART_MAIN);
        lv_obj_set_style_border_color(s_setup_enter_btn, lv_color_hex(0x4EE6FF), LV_PART_MAIN);
    } else {
        lv_obj_set_style_bg_color(s_setup_card_1vpp, lv_color_hex(0x0D1B2A), LV_PART_MAIN);
        lv_obj_set_style_border_color(s_setup_card_1vpp, lv_color_hex(0x1E3A5F), LV_PART_MAIN);
        lv_obj_set_style_border_width(s_setup_card_1vpp, 1, LV_PART_MAIN);
        lv_obj_set_style_bg_color(s_setup_badge_1vpp, lv_color_hex(0x223244), LV_PART_MAIN);
        lv_label_set_text(s_setup_badge_1vpp_lbl, "SELECT");

        lv_obj_set_style_bg_color(s_setup_card_ttl, lv_color_hex(0x0F3A2E), LV_PART_MAIN);
        lv_obj_set_style_border_color(s_setup_card_ttl, lv_color_hex(0x3CF29C), LV_PART_MAIN);
        lv_obj_set_style_border_width(s_setup_card_ttl, 2, LV_PART_MAIN);
        lv_obj_set_style_bg_color(s_setup_badge_ttl, lv_color_hex(0x188C57), LV_PART_MAIN);
        lv_label_set_text(s_setup_badge_ttl_lbl, "ACTIVE");

        lv_label_set_text(s_setup_param_title, "TTL Interpolation (N) - KS20-N (Res = 20um / 4 / N)");
        lv_obj_set_style_text_color(s_setup_param_title, lv_color_hex(0x3CF29C), LV_PART_MAIN);

        lv_obj_add_flag(s_setup_cal_btn, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_style_bg_color(s_setup_enter_btn, lv_color_hex(0x168A4E), LV_PART_MAIN);
        lv_obj_set_style_border_color(s_setup_enter_btn, lv_color_hex(0x52E5A0), LV_PART_MAIN);
    }

    /* Update 12 quick-select multiplier buttons */
    for (size_t i = 0U; i < SETUP_PRESET_BTN_COUNT; ++i) {
        if (i < count) {
            lv_obj_clear_flag(s_setup_preset_btns[i], LV_OBJ_FLAG_HIDDEN);
            if (ttl) {
                const uint32_t b_res = compute_res_centi_nm(
                    s_pitch_nm, (uint32_t)table[i] * LOWER_TTL_QUAD_FACTOR);
                char b_res_str[20];
                format_resolution(b_res, b_res_str, sizeof(b_res_str));
                lv_obj_set_style_text_font(s_setup_preset_lbls[i], &lv_font_montserrat_14, LV_PART_MAIN);
                lv_label_set_text_fmt(s_setup_preset_lbls[i], "%ux\n%s", (unsigned)table[i], b_res_str);
            } else {
                lv_obj_set_style_text_font(s_setup_preset_lbls[i], &lv_font_montserrat_16, LV_PART_MAIN);
                lv_label_set_text_fmt(s_setup_preset_lbls[i], "%ux", (unsigned)table[i]);
            }
            if (i == active_idx) {
                lv_obj_set_style_bg_color(s_setup_preset_btns[i],
                                          ttl ? lv_color_hex(0x188C57) : lv_color_hex(0x0B84C6),
                                          LV_PART_MAIN);
                lv_obj_set_style_border_color(s_setup_preset_btns[i],
                                              ttl ? lv_color_hex(0x52E5A0) : lv_color_hex(0x4EE6FF),
                                              LV_PART_MAIN);
                lv_obj_set_style_border_width(s_setup_preset_btns[i], 2, LV_PART_MAIN);
                lv_obj_set_style_text_color(s_setup_preset_lbls[i], lv_color_hex(0xFFFFFF), LV_PART_MAIN);
            } else {
                lv_obj_set_style_bg_color(s_setup_preset_btns[i], lv_color_hex(0x15273A), LV_PART_MAIN);
                lv_obj_set_style_border_color(s_setup_preset_btns[i], lv_color_hex(0x284360), LV_PART_MAIN);
                lv_obj_set_style_border_width(s_setup_preset_btns[i], 1, LV_PART_MAIN);
                lv_obj_set_style_text_color(s_setup_preset_lbls[i], lv_color_hex(0xB8D0E6), LV_PART_MAIN);
            }
        } else {
            lv_obj_add_flag(s_setup_preset_btns[i], LV_OBJ_FLAG_HIDDEN);
        }
    }

    /* Update live computed resolution summary bar */
    if (ttl) {
        lv_label_set_text_fmt(s_setup_summary_lbl,
                              "TTL %s | N=%ux | Res = 20um / 4 / %u = %s",
                              k_ttl_model_codes[s_ttl_idx], (unsigned)n, (unsigned)n, res_buf);
    } else {
        lv_label_set_text_fmt(s_setup_summary_lbl,
                              "1Vpp  N=%ux   |   Res = %s   |   CalOut: %s",
                              (unsigned)n, res_buf, cal_on ? "ON" : "OFF");
    }
}

static void update_z_widgets(bool ttl, uint32_t now_ms)
{
    bool z_lvl = false, z_valid = false, z_flashing = false;
    uint32_t z_cnt = 0U;
    get_active_z_state(ttl, now_ms, &z_lvl, &z_cnt, &z_valid, &z_flashing);

    if (z_flashing) {
        lv_obj_set_style_bg_color(s_z_badge, lv_color_hex(0x14532D), LV_PART_MAIN);
        lv_obj_set_style_border_color(s_z_badge, lv_color_hex(0x22C55E), LV_PART_MAIN);
        if (s_z_led != NULL) {
            lv_obj_set_style_bg_color(s_z_led, lv_color_hex(0x22C55E), LV_PART_MAIN);
            lv_obj_set_style_border_color(s_z_led, lv_color_hex(0xBBF7D0), LV_PART_MAIN);
        }
        lv_label_set_text(s_z_badge_label, "ZERO");
        lv_obj_set_style_text_color(s_z_badge_label, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
        if (s_z_info_label != NULL) {
            lv_obj_set_style_text_color(s_z_info_label, lv_color_hex(0x4ADE80), LV_PART_MAIN);
        }
    } else {
        lv_obj_set_style_bg_color(s_z_badge, lv_color_hex(0x262E38), LV_PART_MAIN);
        lv_obj_set_style_border_color(s_z_badge, lv_color_hex(0x4B5563), LV_PART_MAIN);
        if (s_z_led != NULL) {
            lv_obj_set_style_bg_color(s_z_led, lv_color_hex(0x6B7280), LV_PART_MAIN);
            lv_obj_set_style_border_color(s_z_led, lv_color_hex(0x9CA3AF), LV_PART_MAIN);
        }
        lv_label_set_text(s_z_badge_label, "ZERO");
        lv_obj_set_style_text_color(s_z_badge_label, lv_color_hex(0x9CA3AF), LV_PART_MAIN);
        if (s_z_info_label != NULL) {
            lv_obj_set_style_text_color(s_z_info_label, lv_color_hex(0x98B0C6), LV_PART_MAIN);
        }
    }

    if (s_z_info_label != NULL) {
        if (!ttl && s_enc_valid && z_valid) {
            const uint16_t z_ph_u16 = (uint16_t)(s_last_enc.j1_z_seq & 0xFFFFU);
            const uint32_t z_deg_x10 = ((uint32_t)z_ph_u16 * 3600U) / 65536U;
            lv_label_set_text_fmt(s_z_info_label, "Z#%" PRIu32 " Ph:%u.%udeg",
                                  z_cnt, (unsigned)(z_deg_x10 / 10U), (unsigned)(z_deg_x10 % 10U));
        } else if (ttl && s_enc_valid && z_valid) {
            lv_label_set_text_fmt(s_z_info_label, "Z#%" PRIu32 " @%+" PRId32,
                                  z_cnt, s_last_enc.j2_index_pos);
        } else {
            lv_label_set_text_fmt(s_z_info_label, "Z: L=%u  Cnt:%" PRIu32,
                                  z_lvl ? 1U : 0U, z_cnt);
        }
    }

    /* 1Vpp Z-phase canvas marker */
    if (!ttl && s_enc_valid && z_valid && (s_z_plot_marker != NULL) && (s_z_plot_label != NULL)) {
        const uint16_t z_r_mv = (uint16_t)(s_last_enc.j1_z_seq >> 16);
        const uint16_t z_ph_u16 = (uint16_t)(s_last_enc.j1_z_seq & 0xFFFFU);
        const int64_t r_uv = (int64_t)z_r_mv * 1000LL;
        const int32_t x_uv = (int32_t)((r_uv * ui_sin_q15(z_ph_u16)) >> 15);
        const int32_t y_uv = (int32_t)((r_uv * ui_sin_q15((uint16_t)(z_ph_u16 + 16384U))) >> 15);
        const lissajous_sample_t z_pt = { .x_uv = x_uv, .y_uv = y_uv };
        const lv_point_t pt = map_sample(&z_pt);
        lv_obj_set_pos(s_z_plot_marker, (lv_coord_t)(pt.x - 5), (lv_coord_t)(pt.y - 5));
        lv_coord_t lx = (lv_coord_t)(pt.x + 8);
        lv_coord_t ly = (lv_coord_t)(pt.y - 8);
        if (lx > PLOT_WIDTH - 16) { lx = (lv_coord_t)(pt.x - 16); }
        if (ly < 2) { ly = 2; }
        lv_obj_set_pos(s_z_plot_label, lx, ly);
        lv_obj_clear_flag(s_z_plot_marker, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_z_plot_label, LV_OBJ_FLAG_HIDDEN);
    } else {
        hide_z_plot_marker();
    }
}

static void update_telem_widgets(void)
{
    const uint32_t now_ms = plot_now_ms();
    const bool ttl = is_ttl_mode();

    update_z_widgets(ttl, now_ms);

    if (!s_telem_valid) {
        lv_label_set_text(s_pos_val_label, "----.--- um");
        lv_label_set_text(s_pos_sub_label, "Cnt: ----   Rate: ----");
        lv_label_set_text(s_dir_badge_label, "WAIT");
        lv_obj_set_style_bg_color(s_dir_badge, lv_color_hex(0x364556), LV_PART_MAIN);
        lv_label_set_text(s_amp_main_label, "R: ---- mV   Ph: ---.- deg");
        lv_obj_set_style_text_color(s_amp_sub1_label, lv_color_hex(0xB6C8D8), LV_PART_MAIN);
        lv_label_set_text(s_amp_sub1_label, "SINpp: ---- mV   COSpp: ---- mV");
        lv_label_set_text(s_amp_sub2_label, "Rmin..max: ----..---- mV");
        lv_label_set_text(s_qual_badge_label, "---");
        lv_obj_set_style_bg_color(s_qual_badge, lv_color_hex(0x364556), LV_PART_MAIN);
        redraw_bottom_strip();
        return;
    }

    const lower_cordic_telem_t *t = &s_last_telem;
    bool a_act = false, b_act = false;
    const bool single_fault = is_ttl_single_ch_fault(&a_act, &b_act);

    /* Format exact physical displacement from pos_nm */
    const bool neg = (t->pos_nm < 0);
    const uint64_t abs_nm = neg ? (uint64_t)(-t->pos_nm) : (uint64_t)t->pos_nm;
    const char sign_ch = neg ? '-' : '+';

    if (abs_nm >= 1000000ULL) {
        /* >= 1.000 mm -> show mm with 0.1 um precision (4 decimals) */
        const uint64_t mm_int = abs_nm / 1000000ULL;
        const uint32_t mm_dec4 = (uint32_t)((abs_nm % 1000000ULL) / 100ULL);
        lv_label_set_text_fmt(s_pos_val_label, "%c%" PRIu64 ".%04" PRIu32 " mm",
                              sign_ch, mm_int, mm_dec4);
    } else {
        /* < 1 mm -> show um with 1 nm precision (3 decimals) */
        const uint32_t um_int = (uint32_t)(abs_nm / 1000ULL);
        const uint32_t um_dec3 = (uint32_t)(abs_nm % 1000ULL);
        lv_label_set_text_fmt(s_pos_val_label, "%c%" PRIu32 ".%03" PRIu32 " um",
                              sign_ch, um_int, um_dec3);
    }

    if (!ttl) {
        lv_label_set_text_fmt(s_pos_sub_label, "Cnt:%+" PRId32 "  Cyc:%+" PRId32 "  N=%u",
                              t->pos_1vpp, t->cycles_1vpp, (unsigned)current_interp_1vpp());
    } else {
        const uint32_t eff_div = (uint32_t)current_interp_ttl() * LOWER_TTL_QUAD_FACTOR;
        const uint32_t speed_um_s = (eff_div > 0U)
            ? (uint32_t)(((uint64_t)t->ttl_edge_rate_hz * s_pitch_nm) / ((uint64_t)eff_div * 1000ULL))
            : 0U;
        lv_label_set_text_fmt(s_pos_sub_label, "Cnt:%+" PRId32 "  %" PRIu32 "Hz  %u.%02umm/s",
                              t->pos_ttl, t->ttl_edge_rate_hz,
                              (unsigned)(speed_um_s / 1000U),
                              (unsigned)((speed_um_s % 1000U) / 10U));
    }

    /* Direction badge: 1-CH fault override in TTL mode, else +1=FWD, -1=REV, 0=STOP */
    if (single_fault) {
        lv_label_set_text(s_dir_badge_label, "1-CH");
        lv_obj_set_style_bg_color(s_dir_badge, lv_color_hex(0xB91C1C), LV_PART_MAIN);
    } else {
        const int8_t dir = ttl ? t->dir_ttl : t->dir_1vpp;
        if (dir > 0) {
            lv_label_set_text(s_dir_badge_label, "FWD (+)");
            lv_obj_set_style_bg_color(s_dir_badge, lv_color_hex(0x168A4E), LV_PART_MAIN);
        } else if (dir < 0) {
            lv_label_set_text(s_dir_badge_label, "REV (-)");
            lv_obj_set_style_bg_color(s_dir_badge, lv_color_hex(0xC6452B), LV_PART_MAIN);
        } else {
            lv_label_set_text(s_dir_badge_label, "STOP");
            lv_obj_set_style_bg_color(s_dir_badge, lv_color_hex(0x364556), LV_PART_MAIN);
        }
    }

    /* Lissajous circle radius & phase card (from STM32 hardware CORDIC) */
    const uint32_t deg_x10 = ((uint32_t)t->phase_u16 * 3600U) / 65536U;
    const uint16_t r_avg_mv = telem_radius_mv(t->vpp_avg_mv, ttl);
    const uint16_t r_min_mv = telem_radius_mv(t->radius_min_mv, ttl);
    const uint16_t r_max_mv = telem_radius_mv(t->radius_max_mv, ttl);
    lv_label_set_text_fmt(s_amp_main_label, "R:%4u mV   Ph:%3u.%u deg",
                          (unsigned)r_avg_mv,
                          (unsigned)(deg_x10 / 10U),
                          (unsigned)(deg_x10 % 10U));
    if (ttl) {
        if (single_fault) {
            lv_obj_set_style_text_color(s_amp_sub1_label, lv_color_hex(0xFF6B6B), LV_PART_MAIN);
            lv_label_set_text_fmt(s_amp_sub1_label, "1-CH FAULT: %s LOST (No Vel/Plot)",
                                  a_act ? "B" : "A");
        } else if (s_ttl_wave_valid && (s_last_ttl_wave.flags & LOWER_TTL_WAVE_PHASE_VALID)) {
            const int dph = (int)s_last_ttl_wave.phase_diff_ddeg;
            const int dph_abs = (dph < 0) ? -dph : dph;
            const char dph_sgn = (dph < 0) ? '-' : '+';
            lv_obj_set_style_text_color(s_amp_sub1_label, lv_color_hex(0xB6C8D8), LV_PART_MAIN);
            lv_label_set_text_fmt(s_amp_sub1_label, "dPh:%c%d.%d deg  DA:%u.%u%% DB:%u.%u%%",
                                  dph_sgn, dph_abs / 10, dph_abs % 10,
                                  (unsigned)(s_last_ttl_wave.duty_a_permille / 10U),
                                  (unsigned)(s_last_ttl_wave.duty_a_permille % 10U),
                                  (unsigned)(s_last_ttl_wave.duty_b_permille / 10U),
                                  (unsigned)(s_last_ttl_wave.duty_b_permille % 10U));
        } else if (s_ttl_wave_valid) {
            lv_obj_set_style_text_color(s_amp_sub1_label, lv_color_hex(0xB6C8D8), LV_PART_MAIN);
            lv_label_set_text_fmt(s_amp_sub1_label, "dPh: ---.- deg  A:%u B:%u Z:%u",
                                  (unsigned)((s_last_ttl_wave.flags & LOWER_TTL_WAVE_A_LEVEL) ? 1U : 0U),
                                  (unsigned)((s_last_ttl_wave.flags & LOWER_TTL_WAVE_B_LEVEL) ? 1U : 0U),
                                  (unsigned)((s_last_ttl_wave.flags & LOWER_TTL_WAVE_Z_LEVEL) ? 1U : 0U));
        } else {
            lv_obj_set_style_text_color(s_amp_sub1_label, lv_color_hex(0xB6C8D8), LV_PART_MAIN);
            lv_label_set_text(s_amp_sub1_label, "dPh: ---.- deg  (waiting TTL wave)");
        }
        const int64_t vel_nm_s = (s_ttl_wave_valid ? (int64_t)s_last_ttl_wave.vel_edges_s : 0LL) *
                                 (int64_t)s_pitch_nm /
                                 (int64_t)((uint32_t)current_interp_ttl() * LOWER_TTL_QUAD_FACTOR);
        const int64_t vel_abs = (vel_nm_s < 0) ? -vel_nm_s : vel_nm_s;
        const char vel_sgn = (vel_nm_s < 0) ? '-' : '+';
        const uint32_t vel_um_s = (uint32_t)(vel_abs / 1000LL);
        lv_label_set_text_fmt(s_amp_sub2_label, "Vel:%c%" PRIu32 ".%02" PRIu32 "mm/s  R:%u..%u mV",
                              vel_sgn, vel_um_s / 1000U, (vel_um_s % 1000U) / 10U,
                              (unsigned)r_min_mv, (unsigned)r_max_mv);

        /* Keep TTL footer fresh even when no FIFO points are emitted (static / 1-CH fault) */
        {
            bool z_lvl = false, z_valid = false, z_flash = false;
            uint32_t z_cnt = 0U;
            get_active_z_state(true, now_ms, &z_lvl, &z_cnt, &z_valid, &z_flash);
            if (s_ttl_wave_valid) {
                lv_label_set_text_fmt(s_footer_raw_label,
                                      "TTL A:%u B:%u Z:%u(#%" PRIu32 ") Fs:%ukHz V:%+" PRId32,
                                      (unsigned)((s_last_ttl_wave.flags & LOWER_TTL_WAVE_A_LEVEL) ? 1U : 0U),
                                      (unsigned)((s_last_ttl_wave.flags & LOWER_TTL_WAVE_B_LEVEL) ? 1U : 0U),
                                      z_lvl ? 1U : 0U, z_cnt,
                                      (unsigned)(s_last_ttl_wave.sample_rate_hz / 1000U),
                                      s_last_ttl_wave.vel_edges_s);
            } else {
                lv_label_set_text_fmt(s_footer_raw_label,
                                      "TTL A:- B:- Z:%u(#%" PRIu32 ") Fs:--kHz V:--",
                                      z_lvl ? 1U : 0U, z_cnt);
            }
        }
    } else {
        lv_obj_set_style_text_color(s_amp_sub1_label, lv_color_hex(0xB6C8D8), LV_PART_MAIN);
        lv_label_set_text_fmt(s_amp_sub1_label, "SINpp:%4u mV  COSpp:%4u mV",
                              (unsigned)t->sin_vpp_mv, (unsigned)t->cos_vpp_mv);

        /* Include X/Y balance ratio if plot has samples */
        if (s_shape_metrics.valid &&
            (s_shape_metrics.max_y > s_shape_metrics.min_y) &&
            (s_shape_metrics.max_x > s_shape_metrics.min_x)) {
            const uint32_t xpp = (uint32_t)(s_shape_metrics.max_x - s_shape_metrics.min_x);
            const uint32_t ypp = (uint32_t)(s_shape_metrics.max_y - s_shape_metrics.min_y);
            const uint32_t ratio = (uint32_t)(((uint64_t)xpp * 1000U + (ypp / 2U)) / ypp);
            lv_label_set_text_fmt(s_amp_sub2_label, "R:%u..%u mV  X/Y:%u.%02u",
                                  (unsigned)r_min_mv, (unsigned)r_max_mv,
                                  (unsigned)(ratio / 1000U), (unsigned)((ratio % 1000U) / 10U));
        } else {
            lv_label_set_text_fmt(s_amp_sub2_label, "Rmin..max: %u..%u mV  Rad:%u",
                                  (unsigned)r_min_mv, (unsigned)r_max_mv,
                                  (unsigned)t->radius_counts);
        }
    }

    /* Signal quality badge */
    if (t->signal_quality & LOWER_SIG_LOST) {
        lv_label_set_text(s_qual_badge_label, "LOST");
        lv_obj_set_style_bg_color(s_qual_badge, lv_color_hex(0x4E5966), LV_PART_MAIN);
    } else if (t->signal_quality & LOWER_SIG_CLIP) {
        lv_label_set_text(s_qual_badge_label, "CLIP");
        lv_obj_set_style_bg_color(s_qual_badge, lv_color_hex(0xC93636), LV_PART_MAIN);
    } else if (t->signal_quality & LOWER_SIG_WEAK) {
        lv_label_set_text(s_qual_badge_label, "WEAK");
        lv_obj_set_style_bg_color(s_qual_badge, lv_color_hex(0xB88214), LV_PART_MAIN);
    } else if (t->signal_quality & LOWER_SIG_USABLE) {
        lv_label_set_text(s_qual_badge_label, "USE");
        lv_obj_set_style_bg_color(s_qual_badge, lv_color_hex(0x2074D4), LV_PART_MAIN);
    } else {
        lv_label_set_text(s_qual_badge_label, "OK");
        lv_obj_set_style_bg_color(s_qual_badge, lv_color_hex(0x168A4E), LV_PART_MAIN);
    }

    redraw_bottom_strip();
}

static void update_sample_footer(const ui_event_t *event)
{
    const lissajous_sample_t *s = &event->u.sc.sample;
    const lissajous_ui_counters_t *c = &event->u.sc.counters;
    const bool ttl = is_ttl_mode();
    bool z_lvl = false, z_valid = false, z_flash = false;
    uint32_t z_cnt = 0U;
    get_active_z_state(ttl, plot_now_ms(), &z_lvl, &z_cnt, &z_valid, &z_flash);

    if (ttl) {
        if (s_ttl_wave_valid) {
            lv_label_set_text_fmt(s_footer_raw_label,
                                  "TTL A:%u B:%u Z:%u(#%" PRIu32 ") Fs:%ukHz V:%+" PRId32,
                                  (unsigned)((s_last_ttl_wave.flags & LOWER_TTL_WAVE_A_LEVEL) ? 1U : 0U),
                                  (unsigned)((s_last_ttl_wave.flags & LOWER_TTL_WAVE_B_LEVEL) ? 1U : 0U),
                                  z_lvl ? 1U : 0U, z_cnt,
                                  (unsigned)(s_last_ttl_wave.sample_rate_hz / 1000U),
                                  s_last_ttl_wave.vel_edges_s);
        } else {
            lv_label_set_text_fmt(s_footer_raw_label,
                                  "TTL A:- B:- Z:%u(#%" PRIu32 ") Fs:--kHz V:--",
                                  z_lvl ? 1U : 0U, z_cnt);
        }
    } else {
        const uint32_t deg_x10 = ((uint32_t)(uint16_t)s->raw[1] * 3600U) / 65536U;
        lv_label_set_text_fmt(s_footer_raw_label,
                              "R:%4u mV  Ph:%3u.%u deg  Z:%u(#%" PRIu32 ")",
                              (unsigned)(uint16_t)s->raw[0],
                              (unsigned)(deg_x10 / 10U),
                              (unsigned)(deg_x10 % 10U),
                              z_lvl ? 1U : 0U, z_cnt);
    }
    lv_label_set_text_fmt(s_footer_cnt_label,
                          "pkt:%" PRIu32 " err:%" PRIu32 " crc:%" PRIu32 " gap:%" PRIu32,
                          c->response_count, c->timeout_count,
                          c->crc_error_count, c->format_error_count);
}

static void update_counter_footer(const lissajous_ui_counters_t *c)
{
    lv_label_set_text_fmt(s_footer_cnt_label,
                          "pkt:%" PRIu32 " err:%" PRIu32 " crc:%" PRIu32 " gap:%" PRIu32,
                          c->response_count, c->timeout_count,
                          c->crc_error_count, c->format_error_count);
}

static void update_power_label(const ui_event_t *event)
{
    if (s_power_label == NULL) {
        return;
    }
    if (!event->valid) {
        lv_label_set_text(s_power_label, "5V ----");
        return;
    }
    if (event->u.power.soc_percent == LOWER_SOC_UNKNOWN) {
        lv_label_set_text_fmt(s_power_label, "5V %u.%02uV %s",
                              (unsigned)(event->u.power.vbat_mv / 1000U),
                              (unsigned)((event->u.power.vbat_mv % 1000U) / 10U),
                              (event->u.power.flags & LOWER_POWER_FLAG_LOW_BATT) ? "LOW" : "OK");
        return;
    }
    lv_label_set_text_fmt(s_power_label, "BAT %u.%02uV %u%%",
                          (unsigned)(event->u.power.vbat_mv / 1000U),
                          (unsigned)((event->u.power.vbat_mv % 1000U) / 10U),
                          (unsigned)event->u.power.soc_percent);
}

static void button_event_cb(lv_event_t *event)
{
    const uintptr_t action = (uintptr_t)lv_event_get_user_data(event);
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) {
        return;
    }

    switch (action) {
    case ACT_CLEAR:
        clear_plot();
        break;
    case ACT_CAPTURE_5S:
        {
            const uint32_t now_ms = plot_now_ms();
            if (s_capture_active) {
                /* Tapping again while capturing locks the points captured so far */
                s_capture_active = false;
                refresh_capture_button(now_ms);
            } else {
                clear_plot();
                s_capture_active = true;
                s_capture_has_data = true;
                s_capture_end_ms = now_ms + PLOT_CAPTURE_MS;
                s_capture_last_tenths = 50U;
                if (!s_acquiring) {
                    s_acquiring = true;
                    refresh_control_styles();
                    enqueue_command(UI_CMD_START_ACQ);
                }
                refresh_capture_button(now_ms);
            }
        }
        break;
    case ACT_START:
        if (!s_acquiring) {
            s_acquiring = true;
            clear_plot();
            refresh_control_styles();
            enqueue_command(UI_CMD_START_ACQ);
        }
        break;
    case ACT_STOP:
        if (s_acquiring) {
            s_acquiring = false;
            s_capture_active = false;
            s_has_previous_point = false;
            refresh_control_styles();
            enqueue_command(UI_CMD_STOP_ACQ);
        }
        break;
    case ACT_ZERO:
        s_last_enc.j2_count = 0;
        s_last_enc.j2_index_pos = 0;
        s_last_enc.j2_index_count = 0U;
        s_last_enc.j1_z_seq = 0U;
        s_last_enc.j1_z_count = 0U;
        s_last_enc.flags &= (uint8_t)(LOWER_ENC_FLAG_J1_Z_LEVEL | LOWER_ENC_FLAG_J2_Z_LEVEL);
        s_prev_j1_z_cnt = 0U;
        s_prev_j2_z_cnt = 0U;
        s_z_flash_until_ms = 0U;
        hide_z_plot_marker();
        if (s_telem_valid) {
            s_last_telem.pos_nm = 0;
            s_last_telem.pos_active = 0;
            s_last_telem.pos_1vpp = 0;
            s_last_telem.pos_ttl = 0;
            s_last_telem.cycles_1vpp = 0;
            s_last_telem.ttl_edge_rate_hz = 0U;
            s_last_telem.dir_1vpp = LOWER_DIR_STOPPED;
            s_last_telem.dir_ttl = LOWER_DIR_STOPPED;
            update_telem_widgets();
        } else {
            update_z_widgets(is_ttl_mode(), plot_now_ms());
        }
        enqueue_command(UI_CMD_ZERO_POSITION);
        break;
    case ACT_RST_AMP:
        clear_plot();
        enqueue_command(UI_CMD_RESET_AMP_STATS);
        break;
    case ACT_OPEN_SETUP:
        /* Stop active acquisition & power off DB15 rails when returning to setup page */
        s_debug_entered = false;
        s_acquiring = false;
        s_capture_active = false;
        s_capture_has_data = false;
        s_has_previous_point = false;
        s_enc_cnt_primed = false;
        s_z_flash_until_ms = 0U;
        if (s_pwd_overlay != NULL) { lv_obj_add_flag(s_pwd_overlay, LV_OBJ_FLAG_HIDDEN); }
        if (s_p2_page != NULL)     { lv_obj_add_flag(s_p2_page, LV_OBJ_FLAG_HIDDEN); }
        enqueue_command(UI_CMD_EXIT_DEBUG);
        refresh_control_styles();
        if (s_setup_page != NULL) {
            lv_obj_clear_flag(s_setup_page, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(s_setup_page);
        }
        break;
    case ACT_OPEN_P2_LOCK:
        s_pwd_len = 0U;
        s_pwd_buf[0] = '\0';
        refresh_pwd_display();
        if (s_pwd_err_lbl != NULL) { lv_label_set_text(s_pwd_err_lbl, ""); }
        if (s_pwd_overlay != NULL) {
            lv_obj_clear_flag(s_pwd_overlay, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(s_pwd_overlay);
        }
        break;
    case ACT_PWD_CANCEL:
        s_pwd_len = 0U;
        s_pwd_buf[0] = '\0';
        if (s_pwd_overlay != NULL) { lv_obj_add_flag(s_pwd_overlay, LV_OBJ_FLAG_HIDDEN); }
        break;
    case ACT_PWD_CLR:
        s_pwd_len = 0U;
        s_pwd_buf[0] = '\0';
        refresh_pwd_display();
        if (s_pwd_err_lbl != NULL) { lv_label_set_text(s_pwd_err_lbl, ""); }
        break;
    case ACT_PWD_OK:
        submit_pin_check();
        break;
    case ACT_P2_EXIT:
        if (s_p2_page != NULL) { lv_obj_add_flag(s_p2_page, LV_OBJ_FLAG_HIDDEN); }
        break;
    case ACT_P2_REFRESH:
        s_p2_state_valid = false;
        refresh_p2_page();
        enqueue_command(UI_CMD_STC_P2_QUERY);
        break;
    case ACT_P2_SWL_X1_0:
        s_p2_edit_mask = (uint8_t)((s_p2_edit_mask & ~STC_P2_SWL_MASK) | STC_P2_SWL_X1_0);
        refresh_p2_page();
        enqueue_command(UI_CMD_STC_P2_APPLY);
        break;
    case ACT_P2_SWL_X1_8:
        s_p2_edit_mask = (uint8_t)((s_p2_edit_mask & ~STC_P2_SWL_MASK) | STC_P2_SWL_X1_8);
        refresh_p2_page();
        enqueue_command(UI_CMD_STC_P2_APPLY);
        break;
    case ACT_P2_SWL_APC:
        s_p2_edit_mask = (uint8_t)((s_p2_edit_mask & ~STC_P2_SWL_MASK) | STC_P2_SWL_APC);
        refresh_p2_page();
        enqueue_command(UI_CMD_STC_P2_APPLY);
        break;
    case ACT_P2_Q_HIGH:
        s_p2_edit_mask |= STC_P2_BIT_Q_POL;
        refresh_p2_page();
        enqueue_command(UI_CMD_STC_P2_APPLY);
        break;
    case ACT_P2_Q_LOW:
        s_p2_edit_mask &= (uint8_t)~STC_P2_BIT_Q_POL;
        refresh_p2_page();
        enqueue_command(UI_CMD_STC_P2_APPLY);
        break;
    case ACT_P2_P_HIGH:
        s_p2_edit_mask |= STC_P2_BIT_P_POL;
        refresh_p2_page();
        enqueue_command(UI_CMD_STC_P2_APPLY);
        break;
    case ACT_P2_P_LOW:
        s_p2_edit_mask &= (uint8_t)~STC_P2_BIT_P_POL;
        refresh_p2_page();
        enqueue_command(UI_CMD_STC_P2_APPLY);
        break;
    case ACT_P2_SAVE_EE:
        enqueue_command(UI_CMD_STC_P2_SAVE);
        break;
    case ACT_P2_RESTORE_DEF:
        s_p2_edit_mask = STC_P2_DEFAULT_MASK;
        refresh_p2_page();
        enqueue_command(UI_CMD_STC_P2_RESET);
        break;
    case ACT_SETUP_MODE_1VPP:
        if (is_ttl_mode()) {
            s_work_mode &= (uint8_t)~LOWER_MODE_TTL;
            refresh_setup_page();
        }
        break;
    case ACT_SETUP_MODE_TTL:
        if (!is_ttl_mode()) {
            s_work_mode |= LOWER_MODE_TTL;
            refresh_setup_page();
        }
        break;
    case ACT_SETUP_CAL_OUT:
        if (!is_ttl_mode()) {
            if ((s_work_mode & LOWER_MODE_CAL_OUT_EN) != 0U) {
                s_work_mode &= (uint8_t)~(LOWER_MODE_CAL_OUT_EN | LOWER_MODE_CORDIC_USE_CAL);
            } else {
                s_work_mode |= LOWER_MODE_CAL_OUT_EN;
            }
            refresh_setup_page();
        }
        break;
    case ACT_SETUP_ENTER:
        s_debug_entered = true;
        s_enc_cnt_primed = false;
        s_z_flash_until_ms = 0U;
        clear_plot();
        refresh_control_styles();
        update_telem_widgets();
        enqueue_command(UI_CMD_APPLY_CONFIG);
        if (s_setup_page != NULL) {
            lv_obj_add_flag(s_setup_page, LV_OBJ_FLAG_HIDDEN);
        }
        break;
    default:
        if ((action >= ACT_PWD_DIGIT_BASE) && (action < (ACT_PWD_DIGIT_BASE + 10U))) {
            const char d = (char)('0' + (action - ACT_PWD_DIGIT_BASE));
            if (s_pwd_len < FACTORY_DEBUG_PIN_LEN) {
                s_pwd_buf[s_pwd_len++] = d;
                s_pwd_buf[s_pwd_len] = '\0';
                refresh_pwd_display();
                if (s_pwd_err_lbl != NULL) { lv_label_set_text(s_pwd_err_lbl, ""); }
                if (s_pwd_len == FACTORY_DEBUG_PIN_LEN) {
                    submit_pin_check();
                }
            }
            break;
        }
        if ((action >= ACT_SETUP_PRESET_BASE) &&
            (action < (ACT_SETUP_PRESET_BASE + SETUP_PRESET_BTN_COUNT))) {
            const size_t idx = (size_t)(action - ACT_SETUP_PRESET_BASE);
            if (is_ttl_mode()) {
                if (idx < ARRAY_LEN(k_interp_ttl_presets)) {
                    s_ttl_idx = idx;
                }
            } else {
                if (idx < ARRAY_LEN(k_interp_1vpp_presets)) {
                    s_1vpp_idx = idx;
                }
            }
            refresh_setup_page();
        }
        break;
    }
}

static lv_obj_t *create_card(lv_obj_t *parent, lv_coord_t x, lv_coord_t y,
                             lv_coord_t w, lv_coord_t h)
{
    lv_obj_t *card = lv_obj_create(parent);
    lv_obj_set_pos(card, x, y);
    lv_obj_set_size(card, w, h);
    lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(card, lv_color_hex(0x0D1B2A), LV_PART_MAIN);
    lv_obj_set_style_border_color(card, lv_color_hex(0x1E3A5F), LV_PART_MAIN);
    lv_obj_set_style_border_width(card, 1, LV_PART_MAIN);
    lv_obj_set_style_radius(card, 8, LV_PART_MAIN);
    lv_obj_set_style_pad_all(card, 0, LV_PART_MAIN);
    return card;
}

static lv_obj_t *create_ctrl_button(lv_obj_t *parent, const char *text,
                                    lv_coord_t x, lv_coord_t y,
                                    lv_coord_t w, lv_coord_t h,
                                    uint32_t bg_hex, uintptr_t action,
                                    lv_obj_t **out_label)
{
    lv_obj_t *btn = lv_btn_create(parent);
    lv_obj_set_pos(btn, x, y);
    lv_obj_set_size(btn, w, h);
    lv_obj_set_style_bg_color(btn, lv_color_hex(bg_hex), LV_PART_MAIN);
    lv_obj_set_style_radius(btn, 6, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(btn, 0, LV_PART_MAIN);
    lv_obj_add_event_cb(btn, button_event_cb, LV_EVENT_CLICKED, (void *)action);

    lv_obj_t *lbl = lv_label_create(btn);
    lv_label_set_text(lbl, text);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_style_text_color(lbl, lv_color_hex(0xF0F7FF), LV_PART_MAIN);
    lv_obj_center(lbl);
    if (out_label != NULL) {
        *out_label = lbl;
    }
    return btn;
}

static lv_obj_t *create_badge(lv_obj_t *parent, const char *text,
                              lv_coord_t x, lv_coord_t y,
                              lv_coord_t w, lv_coord_t h,
                              lv_obj_t **out_label)
{
    lv_obj_t *pill = lv_obj_create(parent);
    lv_obj_set_pos(pill, x, y);
    lv_obj_set_size(pill, w, h);
    lv_obj_clear_flag(pill, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(pill, lv_color_hex(0x364556), LV_PART_MAIN);
    lv_obj_set_style_border_width(pill, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(pill, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_all(pill, 0, LV_PART_MAIN);

    lv_obj_t *lbl = lv_label_create(pill);
    lv_label_set_text(lbl, text);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
    lv_obj_center(lbl);
    if (out_label != NULL) {
        *out_label = lbl;
    }
    return pill;
}

static void create_ui(void)
{
    lv_obj_t *screen = lv_scr_act();
    lv_obj_set_style_bg_color(screen, lv_color_hex(0x040A12), LV_PART_MAIN);
    lv_obj_clear_flag(screen, LV_OBJ_FLAG_SCROLLABLE);

    /* --- Header bar (with '< Setup' back navigation button) --- */
    {
        lv_obj_t *back_btn = create_ctrl_button(screen, "< Setup", 12, 5, 88, 30,
                                                0x1B3654, ACT_OPEN_SETUP, NULL);
        lv_obj_set_style_border_color(back_btn, lv_color_hex(0x2E5D8C), LV_PART_MAIN);
        lv_obj_set_style_border_width(back_btn, 1, LV_PART_MAIN);
    }

    s_title_label = lv_label_create(screen);
    lv_label_set_text(s_title_label, s_config.title);
    lv_obj_set_style_text_color(s_title_label, lv_color_hex(0xE9F5FF), LV_PART_MAIN);
    lv_obj_set_style_text_font(s_title_label, &lv_font_montserrat_20, LV_PART_MAIN);
    lv_obj_set_pos(s_title_label, 108, 8);

    s_link_label = lv_label_create(screen);
    lv_label_set_text(s_link_label, "LINK: WAITING");
    lv_obj_set_style_text_color(s_link_label, lv_color_hex(0xFFC857), LV_PART_MAIN);
    lv_obj_set_style_text_font(s_link_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(s_link_label, 404, 12);

    if (s_config.show_power) {
        s_power_label = lv_label_create(screen);
        lv_label_set_text(s_power_label, "5V ----");
        lv_obj_set_style_text_color(s_power_label, lv_color_hex(0x9BE59B), LV_PART_MAIN);
        lv_obj_set_style_text_font(s_power_label, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_pos(s_power_label, 576, 12);
    }

    {
        lv_obj_t *p2_btn = create_ctrl_button(screen, "P2 Dbg", 696, 5, 92, 30,
                                              0x2A2450, ACT_OPEN_P2_LOCK, NULL);
        lv_obj_set_style_border_color(p2_btn, lv_color_hex(0x7C6AE6), LV_PART_MAIN);
        lv_obj_set_style_border_width(p2_btn, 1, LV_PART_MAIN);
    }

    /* --- Left Column: 1:1 Lissajous Canvas (380x380) --- */
    s_canvas = lv_canvas_create(screen);
    s_canvas_buffer = heap_caps_calloc(1, PLOT_WIDTH * PLOT_HEIGHT * sizeof(lv_color_t),
                                       MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_canvas_buffer == NULL) {
        s_canvas_buffer = heap_caps_calloc(1, PLOT_WIDTH * PLOT_HEIGHT * sizeof(lv_color_t),
                                           MALLOC_CAP_8BIT);
    }
    assert(s_canvas_buffer != NULL);
    s_plot_bg_buf = heap_caps_calloc(PLOT_WIDTH * PLOT_HEIGHT, sizeof(lv_color_t),
                                     MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_plot_ts_ms  = heap_caps_calloc(PLOT_WIDTH * PLOT_HEIGHT, sizeof(uint32_t),
                                     MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    lv_canvas_set_buffer(s_canvas, s_canvas_buffer, PLOT_WIDTH, PLOT_HEIGHT, LV_IMG_CF_TRUE_COLOR);
    lv_obj_set_pos(s_canvas, PLOT_X, PLOT_Y);

    /* 1Vpp reference zero (Z) phase marker on Lissajous canvas */
    s_z_plot_marker = lv_obj_create(s_canvas);
    lv_obj_remove_style_all(s_z_plot_marker);
    lv_obj_set_size(s_z_plot_marker, 10, 10);
    lv_obj_set_style_radius(s_z_plot_marker, 5, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_z_plot_marker, lv_color_hex(0xE879F9), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_z_plot_marker, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_color(s_z_plot_marker, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
    lv_obj_set_style_border_width(s_z_plot_marker, 2, LV_PART_MAIN);
    lv_obj_clear_flag(s_z_plot_marker, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_z_plot_marker, LV_OBJ_FLAG_HIDDEN);

    s_z_plot_label = lv_label_create(s_canvas);
    lv_label_set_text(s_z_plot_label, "Z");
    lv_obj_set_style_text_font(s_z_plot_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_z_plot_label, lv_color_hex(0xF0ABFC), LV_PART_MAIN);
    lv_obj_add_flag(s_z_plot_label, LV_OBJ_FLAG_HIDDEN);

    /* --- Left Bottom Strip: 1Vpp Amp Bar / TTL Density Oscilloscope (380x44) --- */
    s_strip_canvas = lv_canvas_create(screen);
    s_strip_buffer = heap_caps_calloc(1, STRIP_WIDTH * STRIP_HEIGHT * sizeof(lv_color_t),
                                      MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_strip_buffer == NULL) {
        s_strip_buffer = heap_caps_calloc(1, STRIP_WIDTH * STRIP_HEIGHT * sizeof(lv_color_t),
                                          MALLOC_CAP_8BIT);
    }
    assert(s_strip_buffer != NULL);
    lv_canvas_set_buffer(s_strip_canvas, s_strip_buffer, STRIP_WIDTH, STRIP_HEIGHT, LV_IMG_CF_TRUE_COLOR);
    lv_obj_set_pos(s_strip_canvas, STRIP_X, STRIP_Y);

    s_strip_label = lv_label_create(screen);
    lv_label_set_text(s_strip_label, "Amp / TTL Density");
    lv_obj_set_style_text_color(s_strip_label, lv_color_hex(0xE0F2FF), LV_PART_MAIN);
    lv_obj_set_style_text_font(s_strip_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(s_strip_label, STRIP_X + 6, STRIP_Y + 3);

    /* --- Right Card 1: Position, Subdivision Count & Direction (y=42, h=106) --- */
    lv_obj_t *pos_card = create_card(screen, RIGHT_X, 42, RIGHT_W, 106);

    s_pos_title_label = lv_label_create(pos_card);
    lv_label_set_text(s_pos_title_label, "1Vpp POS (20um/N)");
    lv_obj_set_style_text_color(s_pos_title_label, lv_color_hex(0x8DE8FF), LV_PART_MAIN);
    lv_obj_set_style_text_font(s_pos_title_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(s_pos_title_label, 12, 8);

    /* Zero (Z) signal lamp indicator: gray when idle, bright green for 500 ms on Z pulse */
    s_z_badge = lv_obj_create(pos_card);
    lv_obj_set_pos(s_z_badge, RIGHT_W - 188, 5);
    lv_obj_set_size(s_z_badge, 86, 24);
    lv_obj_clear_flag(s_z_badge, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(s_z_badge, lv_color_hex(0x262E38), LV_PART_MAIN);
    lv_obj_set_style_border_color(s_z_badge, lv_color_hex(0x4B5563), LV_PART_MAIN);
    lv_obj_set_style_border_width(s_z_badge, 1, LV_PART_MAIN);
    lv_obj_set_style_radius(s_z_badge, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_z_badge, 0, LV_PART_MAIN);

    s_z_led = lv_obj_create(s_z_badge);
    lv_obj_remove_style_all(s_z_led);
    lv_obj_set_size(s_z_led, 14, 14);
    lv_obj_align(s_z_led, LV_ALIGN_LEFT_MID, 8, 0);
    lv_obj_set_style_radius(s_z_led, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_z_led, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_z_led, lv_color_hex(0x6B7280), LV_PART_MAIN);
    lv_obj_set_style_border_color(s_z_led, lv_color_hex(0x9CA3AF), LV_PART_MAIN);
    lv_obj_set_style_border_width(s_z_led, 1, LV_PART_MAIN);
    lv_obj_clear_flag(s_z_led, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    s_z_badge_label = lv_label_create(s_z_badge);
    lv_label_set_text(s_z_badge_label, "ZERO");
    lv_obj_set_style_text_font(s_z_badge_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_z_badge_label, lv_color_hex(0x9CA3AF), LV_PART_MAIN);
    lv_obj_align(s_z_badge_label, LV_ALIGN_LEFT_MID, 28, 0);
    s_dir_badge = create_badge(pos_card, "STOP", RIGHT_W - 96,  5, 86, 24, &s_dir_badge_label);

    s_pos_val_label = lv_label_create(pos_card);
    lv_label_set_text(s_pos_val_label, "+0.000 um");
    lv_obj_set_style_text_color(s_pos_val_label, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
    lv_obj_set_style_text_font(s_pos_val_label, &lv_font_montserrat_20, LV_PART_MAIN);
    lv_obj_set_pos(s_pos_val_label, 12, 36);

    s_z_info_label = lv_label_create(pos_card);
    lv_label_set_text(s_z_info_label, "Z: L=0  Cnt:0");
    lv_obj_set_style_text_color(s_z_info_label, lv_color_hex(0x98B0C6), LV_PART_MAIN);
    lv_obj_set_style_text_font(s_z_info_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(s_z_info_label, 196, 40);

    s_pos_sub_label = lv_label_create(pos_card);
    lv_label_set_text(s_pos_sub_label, "Cnt: 0   Cyc: 0   N=256");
    lv_obj_set_style_text_color(s_pos_sub_label, lv_color_hex(0xB6C8D8), LV_PART_MAIN);
    lv_obj_set_style_text_font(s_pos_sub_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(s_pos_sub_label, 12, 76);

    /* --- Right Card 2: Lissajous Amplitude & Phase Card (y=154, h=96) --- */
    lv_obj_t *amp_card = create_card(screen, RIGHT_X, 154, RIGHT_W, 96);

    s_amp_title_label = lv_label_create(amp_card);
    lv_label_set_text(s_amp_title_label, "LISSAJOUS (J1 ADC)");
    lv_obj_set_style_text_color(s_amp_title_label, lv_color_hex(0x8DE8FF), LV_PART_MAIN);
    lv_obj_set_style_text_font(s_amp_title_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(s_amp_title_label, 12, 6);

    s_qual_badge = create_badge(amp_card, "---", RIGHT_W - 76, 4, 66, 22, &s_qual_badge_label);

    s_amp_main_label = lv_label_create(amp_card);
    lv_label_set_text(s_amp_main_label, "R: ---- mV   Ph: ---.- deg");
    lv_obj_set_style_text_color(s_amp_main_label, lv_color_hex(0xF5FAFF), LV_PART_MAIN);
    lv_obj_set_style_text_font(s_amp_main_label, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_set_pos(s_amp_main_label, 12, 29);

    s_amp_sub1_label = lv_label_create(amp_card);
    lv_label_set_text(s_amp_sub1_label, "SINpp: ---- mV  COSpp: ---- mV");
    lv_obj_set_style_text_color(s_amp_sub1_label, lv_color_hex(0xB6C8D8), LV_PART_MAIN);
    lv_obj_set_style_text_font(s_amp_sub1_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(s_amp_sub1_label, 12, 52);

    s_amp_sub2_label = lv_label_create(amp_card);
    lv_label_set_text(s_amp_sub2_label, "Rmin..max: ----..---- mV");
    lv_obj_set_style_text_color(s_amp_sub2_label, lv_color_hex(0x98B0C6), LV_PART_MAIN);
    lv_obj_set_style_text_font(s_amp_sub2_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(s_amp_sub2_label, 12, 72);

    /* --- Right Card 3: Read-Only Config Summary + Debug Controls (y=256, h=164) --- */
    lv_obj_t *ctrl_card = create_card(screen, RIGHT_X, 256, RIGHT_W, 164);

    /* Row 3A: Read-only active readhead configuration banner (editable ONLY on Level-1 Setup page) */
    {
        lv_obj_t *cfg_bar = lv_obj_create(ctrl_card);
        lv_obj_set_pos(cfg_bar, 10, 10);
        lv_obj_set_size(cfg_bar, 364, 34);
        lv_obj_clear_flag(cfg_bar, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_bg_color(cfg_bar, lv_color_hex(0x08111F), LV_PART_MAIN);
        lv_obj_set_style_border_color(cfg_bar, lv_color_hex(0x1C3552), LV_PART_MAIN);
        lv_obj_set_style_border_width(cfg_bar, 1, LV_PART_MAIN);
        lv_obj_set_style_radius(cfg_bar, 6, LV_PART_MAIN);
        lv_obj_set_style_pad_all(cfg_bar, 0, LV_PART_MAIN);

        s_cfg_readonly_label = lv_label_create(cfg_bar);
        lv_label_set_text(s_cfg_readonly_label, "1Vpp | N=256x (78nm) | Cal:ON");
        lv_obj_set_style_text_font(s_cfg_readonly_label, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(s_cfg_readonly_label, lv_color_hex(0x8DE8FF), LV_PART_MAIN);
        lv_obj_center(s_cfg_readonly_label);
    }

    /* Row 3B: Explicit Start Acquisition / Stop Acquisition (large touch buttons) */
    {
        lv_obj_t *lbl_start = NULL;
        lv_obj_t *lbl_stop  = NULL;
        s_btn_start = create_ctrl_button(ctrl_card, "Start Acq", 10,  54, 178, 46, 0x168A4E, ACT_START, &lbl_start);
        s_btn_stop  = create_ctrl_button(ctrl_card, "Stop Acq",  196, 54, 178, 46, 0xC6362B, ACT_STOP,  &lbl_stop);
        lv_obj_set_style_text_font(lbl_start, &lv_font_montserrat_16, LV_PART_MAIN);
        lv_obj_set_style_text_font(lbl_stop,  &lv_font_montserrat_16, LV_PART_MAIN);
    }

    /* Row 3C: Cap 5s (1Vpp window capture) / Clear / ZERO / RstAmp */
    s_btn_capture = create_ctrl_button(ctrl_card, "Cap 5s", 10,  110, 88, 44, 0x1F5F99, ACT_CAPTURE_5S, &s_btn_capture_lbl);
    create_ctrl_button(ctrl_card, "Clear",  104, 110, 86, 44, 0x1B6B8A, ACT_CLEAR, NULL);
    create_ctrl_button(ctrl_card, "ZERO",   196, 110, 86, 44, 0xC96A00, ACT_ZERO, NULL);
    create_ctrl_button(ctrl_card, "RstAmp", 288, 110, 86, 44, 0x2F5266, ACT_RST_AMP, NULL);

    /* --- Right Card 4: Raw Channels & Link Stats Footer (y=426, h=46) --- */
    lv_obj_t *foot_card = create_card(screen, RIGHT_X, 426, RIGHT_W, 46);

    s_footer_raw_label = lv_label_create(foot_card);
    lv_label_set_text(s_footer_raw_label, "SIN: ----  COS: ----  J2: ----");
    lv_obj_set_style_text_color(s_footer_raw_label, lv_color_hex(0xD8E8F5), LV_PART_MAIN);
    lv_obj_set_style_text_font(s_footer_raw_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(s_footer_raw_label, 10, 4);

    s_footer_cnt_label = lv_label_create(foot_card);
    lv_label_set_text(s_footer_cnt_label, "pkt:0 err:0 crc:0 gap:0");
    lv_obj_set_style_text_color(s_footer_cnt_label, lv_color_hex(0x8FA6BC), LV_PART_MAIN);
    lv_obj_set_style_text_font(s_footer_cnt_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(s_footer_cnt_label, 10, 24);

    clear_plot();
    refresh_control_styles();
    update_telem_widgets();

    /* --- Page 1: Startup Readhead Configuration Page (800x480 overlay) --- */
    s_setup_page = lv_obj_create(screen);
    lv_obj_remove_style_all(s_setup_page);
    lv_obj_set_pos(s_setup_page, 0, 0);
    lv_obj_set_size(s_setup_page, UI_WIDTH, UI_HEIGHT);
    lv_obj_set_style_bg_color(s_setup_page, lv_color_hex(0x081020), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_setup_page, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_clear_flag(s_setup_page, LV_OBJ_FLAG_SCROLLABLE);

    /* Setup Header */
    {
        lv_obj_t *hdr = lv_label_create(s_setup_page);
        lv_label_set_text(hdr, "READHEAD CONFIGURATION");
        lv_obj_set_style_text_font(hdr, &lv_font_montserrat_20, LV_PART_MAIN);
        lv_obj_set_style_text_color(hdr, lv_color_hex(0xE9F5FF), LV_PART_MAIN);
        lv_obj_set_pos(hdr, 28, 10);

        lv_obj_t *sub = lv_label_create(s_setup_page);
        lv_label_set_text(sub, "Step 1: Choose 1Vpp or TTL head   |   Step 2: Select interpolation factor");
        lv_obj_set_style_text_font(sub, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(sub, lv_color_hex(0x7FA6CC), LV_PART_MAIN);
        lv_obj_set_pos(sub, 28, 35);

        lv_obj_t *link_pill = lv_obj_create(s_setup_page);
        lv_obj_set_pos(link_pill, 588, 14);
        lv_obj_set_size(link_pill, 184, 28);
        lv_obj_clear_flag(link_pill, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_bg_color(link_pill, lv_color_hex(0x102238), LV_PART_MAIN);
        lv_obj_set_style_border_color(link_pill, lv_color_hex(0x24486B), LV_PART_MAIN);
        lv_obj_set_style_border_width(link_pill, 1, LV_PART_MAIN);
        lv_obj_set_style_radius(link_pill, 6, LV_PART_MAIN);
        lv_obj_set_style_pad_all(link_pill, 0, LV_PART_MAIN);

        s_setup_link_lbl = lv_label_create(link_pill);
        lv_label_set_text(s_setup_link_lbl, "LINK: WAITING");
        lv_obj_set_style_text_font(s_setup_link_lbl, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(s_setup_link_lbl, lv_color_hex(0xFFC857), LV_PART_MAIN);
        lv_obj_center(s_setup_link_lbl);

        lv_obj_t *div_line = lv_obj_create(s_setup_page);
        lv_obj_remove_style_all(div_line);
        lv_obj_set_pos(div_line, 28, 56);
        lv_obj_set_size(div_line, 744, 1);
        lv_obj_set_style_bg_color(div_line, lv_color_hex(0x1E3A5F), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(div_line, LV_OPA_COVER, LV_PART_MAIN);
    }

    /* Step 1: 1Vpp Readhead Selection Card */
    s_setup_card_1vpp = lv_btn_create(s_setup_page);
    lv_obj_set_pos(s_setup_card_1vpp, 28, 68);
    lv_obj_set_size(s_setup_card_1vpp, 360, 120);
    lv_obj_set_style_radius(s_setup_card_1vpp, 10, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(s_setup_card_1vpp, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_setup_card_1vpp, 0, LV_PART_MAIN);
    lv_obj_add_event_cb(s_setup_card_1vpp, button_event_cb, LV_EVENT_CLICKED,
                        (void *)(uintptr_t)ACT_SETUP_MODE_1VPP);
    {
        lv_obj_t *t = lv_label_create(s_setup_card_1vpp);
        lv_label_set_text(t, "1Vpp Readhead");
        lv_obj_set_style_text_font(t, &lv_font_montserrat_20, LV_PART_MAIN);
        lv_obj_set_style_text_color(t, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
        lv_obj_set_pos(t, 18, 16);

        s_setup_badge_1vpp = create_badge(s_setup_card_1vpp, "ACTIVE", 258, 14, 86, 24,
                                          &s_setup_badge_1vpp_lbl);

        lv_obj_t *d1 = lv_label_create(s_setup_card_1vpp);
        lv_label_set_text(d1, "Analog Sin / Cos 1Vpp Diff (J1)");
        lv_obj_set_style_text_font(d1, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(d1, lv_color_hex(0xB6D4F0), LV_PART_MAIN);
        lv_obj_set_pos(d1, 18, 54);

        lv_obj_t *d2 = lv_label_create(s_setup_card_1vpp);
        lv_label_set_text(d2, "CORDIC Subdiv (20um / N) + CalOut");
        lv_obj_set_style_text_font(d2, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(d2, lv_color_hex(0x7FA6CC), LV_PART_MAIN);
        lv_obj_set_pos(d2, 18, 80);
    }

    /* Step 1: TTL Readhead Selection Card */
    s_setup_card_ttl = lv_btn_create(s_setup_page);
    lv_obj_set_pos(s_setup_card_ttl, 412, 68);
    lv_obj_set_size(s_setup_card_ttl, 360, 120);
    lv_obj_set_style_radius(s_setup_card_ttl, 10, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(s_setup_card_ttl, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_setup_card_ttl, 0, LV_PART_MAIN);
    lv_obj_add_event_cb(s_setup_card_ttl, button_event_cb, LV_EVENT_CLICKED,
                        (void *)(uintptr_t)ACT_SETUP_MODE_TTL);
    {
        lv_obj_t *t = lv_label_create(s_setup_card_ttl);
        lv_label_set_text(t, "TTL Readhead");
        lv_obj_set_style_text_font(t, &lv_font_montserrat_20, LV_PART_MAIN);
        lv_obj_set_style_text_color(t, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
        lv_obj_set_pos(t, 18, 16);

        s_setup_badge_ttl = create_badge(s_setup_card_ttl, "SELECT", 258, 14, 86, 24,
                                         &s_setup_badge_ttl_lbl);

        lv_obj_t *d1 = lv_label_create(s_setup_card_ttl);
        lv_label_set_text(d1, "Digital RS422 + STC32 ADC (J2)");
        lv_obj_set_style_text_font(d1, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(d1, lv_color_hex(0xB6EBD4), LV_PART_MAIN);
        lv_obj_set_pos(d1, 18, 54);

        lv_obj_t *d2 = lv_label_create(s_setup_card_ttl);
        lv_label_set_text(d2, "Quadrature x4 (Res = 20um / 4 / N)");
        lv_obj_set_style_text_font(d2, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(d2, lv_color_hex(0x7FC4A6), LV_PART_MAIN);
        lv_obj_set_pos(d2, 18, 80);
    }

    /* Step 2: Interpolation / Subdivision Quick-Select Card */
    {
        lv_obj_t *param_card = create_card(s_setup_page, 28, 200, 744, 192);
        lv_obj_set_style_radius(param_card, 10, LV_PART_MAIN);

        s_setup_param_title = lv_label_create(param_card);
        lv_label_set_text(s_setup_param_title, "TTL Interpolation Factor (N)");
        lv_obj_set_style_text_font(s_setup_param_title, &lv_font_montserrat_16, LV_PART_MAIN);
        lv_obj_set_pos(s_setup_param_title, 18, 13);

        s_setup_cal_btn = create_ctrl_button(param_card, "CalOut: ON", 576, 8, 150, 32,
                                             0x1E7E4E, ACT_SETUP_CAL_OUT, &s_setup_cal_lbl);

        /* 2 rows x 6 columns of tactile multiplier buttons */
        for (size_t i = 0U; i < SETUP_PRESET_BTN_COUNT; ++i) {
            const lv_coord_t col = (lv_coord_t)(i % 6U);
            const lv_coord_t row = (lv_coord_t)(i / 6U);
            const lv_coord_t bx = (lv_coord_t)(18 + col * 119);
            const lv_coord_t by = (lv_coord_t)(48 + row * 49);
            lv_obj_t *b = create_ctrl_button(param_card, "1x", bx, by, 110, 41,
                                             0x15273A,
                                             (uintptr_t)(ACT_SETUP_PRESET_BASE + i),
                                             &s_setup_preset_lbls[i]);
            lv_obj_set_style_pad_all(b, 2, LV_PART_MAIN);
            lv_obj_set_style_text_align(s_setup_preset_lbls[i], LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
            lv_obj_set_style_text_font(s_setup_preset_lbls[i], &lv_font_montserrat_16, LV_PART_MAIN);
            s_setup_preset_btns[i] = b;
        }

        /* Live resolution summary bar */
        lv_obj_t *sum_bar = lv_obj_create(param_card);
        lv_obj_set_pos(sum_bar, 18, 148);
        lv_obj_set_size(sum_bar, 708, 32);
        lv_obj_clear_flag(sum_bar, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_bg_color(sum_bar, lv_color_hex(0x08111F), LV_PART_MAIN);
        lv_obj_set_style_border_color(sum_bar, lv_color_hex(0x1C3552), LV_PART_MAIN);
        lv_obj_set_style_border_width(sum_bar, 1, LV_PART_MAIN);
        lv_obj_set_style_radius(sum_bar, 6, LV_PART_MAIN);
        lv_obj_set_style_pad_all(sum_bar, 0, LV_PART_MAIN);

        s_setup_summary_lbl = lv_label_create(sum_bar);
        lv_label_set_text(s_setup_summary_lbl, "");
        lv_obj_set_style_text_font(s_setup_summary_lbl, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(s_setup_summary_lbl, lv_color_hex(0xE9F5FF), LV_PART_MAIN);
        lv_obj_center(s_setup_summary_lbl);
    }

    /* Bottom Action Bar */
    {
        lv_obj_t *hint = lv_label_create(s_setup_page);
        lv_label_set_text(hint, "Tap '< Setup' in Debug View anytime to return here");
        lv_obj_set_style_text_font(hint, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(hint, lv_color_hex(0x7FA6CC), LV_PART_MAIN);
        lv_obj_set_pos(hint, 28, 424);

        lv_obj_t *enter_lbl = NULL;
        s_setup_enter_btn = create_ctrl_button(s_setup_page, "Confirm & Enter Debug  >",
                                               492, 406, 280, 56,
                                               0x0B84C6, ACT_SETUP_ENTER, &enter_lbl);
        lv_obj_set_style_radius(s_setup_enter_btn, 10, LV_PART_MAIN);
        lv_obj_set_style_border_width(s_setup_enter_btn, 1, LV_PART_MAIN);
        lv_obj_set_style_text_font(enter_lbl, &lv_font_montserrat_16, LV_PART_MAIN);
    }

    refresh_setup_page();

    /* --- Factory Debug PIN Lock Overlay (PIN: 8848) --- */
    s_pwd_overlay = lv_obj_create(screen);
    lv_obj_remove_style_all(s_pwd_overlay);
    lv_obj_set_pos(s_pwd_overlay, 0, 0);
    lv_obj_set_size(s_pwd_overlay, UI_WIDTH, UI_HEIGHT);
    lv_obj_set_style_bg_color(s_pwd_overlay, lv_color_hex(0x040A12), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_pwd_overlay, LV_OPA_80, LV_PART_MAIN);
    lv_obj_add_flag(s_pwd_overlay, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(s_pwd_overlay, LV_OBJ_FLAG_SCROLLABLE);
    {
        lv_obj_t *box = create_card(s_pwd_overlay, 230, 44, 340, 392);
        lv_obj_set_style_border_color(box, lv_color_hex(0x38BDF8), LV_PART_MAIN);
        lv_obj_set_style_border_width(box, 2, LV_PART_MAIN);
        lv_obj_set_style_radius(box, 12, LV_PART_MAIN);

        lv_obj_t *t = lv_label_create(box);
        lv_label_set_text(t, "FACTORY DEBUG LOCK");
        lv_obj_set_style_text_font(t, &lv_font_montserrat_20, LV_PART_MAIN);
        lv_obj_set_style_text_color(t, lv_color_hex(0xE9F5FF), LV_PART_MAIN);
        lv_obj_align(t, LV_ALIGN_TOP_MID, 0, 14);

        lv_obj_t *sub = lv_label_create(box);
        lv_label_set_text(sub, "Enter PIN for STC P2.4-P2.7");
        lv_obj_set_style_text_font(sub, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(sub, lv_color_hex(0x7FA6CC), LV_PART_MAIN);
        lv_obj_align(sub, LV_ALIGN_TOP_MID, 0, 40);

        lv_obj_t *pin_bar = create_card(box, 40, 66, 260, 42);
        lv_obj_set_style_bg_color(pin_bar, lv_color_hex(0x08111F), LV_PART_MAIN);
        s_pwd_dots_lbl = lv_label_create(pin_bar);
        lv_label_set_text(s_pwd_dots_lbl, "_  _  _  _");
        lv_obj_set_style_text_font(s_pwd_dots_lbl, &lv_font_montserrat_20, LV_PART_MAIN);
        lv_obj_set_style_text_color(s_pwd_dots_lbl, lv_color_hex(0x38BDF8), LV_PART_MAIN);
        lv_obj_center(s_pwd_dots_lbl);

        s_pwd_err_lbl = lv_label_create(box);
        lv_label_set_text(s_pwd_err_lbl, "");
        lv_obj_set_style_text_font(s_pwd_err_lbl, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(s_pwd_err_lbl, lv_color_hex(0xFF6B6B), LV_PART_MAIN);
        lv_obj_align(s_pwd_err_lbl, LV_ALIGN_TOP_MID, 0, 114);

        static const char *const k_keys[12] = {
            "1", "2", "3", "4", "5", "6", "7", "8", "9", "CLR", "0", "OK"
        };
        static const uintptr_t k_acts[12] = {
            ACT_PWD_DIGIT_BASE + 1U, ACT_PWD_DIGIT_BASE + 2U, ACT_PWD_DIGIT_BASE + 3U,
            ACT_PWD_DIGIT_BASE + 4U, ACT_PWD_DIGIT_BASE + 5U, ACT_PWD_DIGIT_BASE + 6U,
            ACT_PWD_DIGIT_BASE + 7U, ACT_PWD_DIGIT_BASE + 8U, ACT_PWD_DIGIT_BASE + 9U,
            ACT_PWD_CLR, ACT_PWD_DIGIT_BASE + 0U, ACT_PWD_OK
        };
        for (size_t i = 0U; i < 12U; ++i) {
            const lv_coord_t col = (lv_coord_t)(i % 3U);
            const lv_coord_t row = (lv_coord_t)(i / 3U);
            const uint32_t bg = (i == 9U) ? 0x4A2E2E : (i == 11U) ? 0x168A4E : 0x1B3654;
            lv_obj_t *klbl = NULL;
            create_ctrl_button(box, k_keys[i],
                               (lv_coord_t)(40 + col * 90),
                               (lv_coord_t)(138 + row * 49),
                               80, 42, bg, k_acts[i], &klbl);
            if (klbl != NULL) {
                lv_obj_set_style_text_font(klbl, &lv_font_montserrat_16, LV_PART_MAIN);
            }
        }
        create_ctrl_button(box, "Cancel", 40, 340, 260, 38, 0x2F3F52, ACT_PWD_CANCEL, NULL);
    }

    /* --- STC32 P2.4-P2.7 Factory Debug Page (800x480 overlay) --- */
    s_p2_page = lv_obj_create(screen);
    lv_obj_remove_style_all(s_p2_page);
    lv_obj_set_pos(s_p2_page, 0, 0);
    lv_obj_set_size(s_p2_page, UI_WIDTH, UI_HEIGHT);
    lv_obj_set_style_bg_color(s_p2_page, lv_color_hex(0x081020), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_p2_page, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_add_flag(s_p2_page, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(s_p2_page, LV_OBJ_FLAG_SCROLLABLE);
    {
        create_ctrl_button(s_p2_page, "< Exit & Lock", 24, 11, 124, 34, 0x1B3654, ACT_P2_EXIT, NULL);

        lv_obj_t *hdr = lv_label_create(s_p2_page);
        lv_label_set_text(hdr, "STC32 P2.4-P2.7 DEBUG");
        lv_obj_set_style_text_font(hdr, &lv_font_montserrat_20, LV_PART_MAIN);
        lv_obj_set_style_text_color(hdr, lv_color_hex(0xE9F5FF), LV_PART_MAIN);
        lv_obj_set_pos(hdr, 162, 16);

        s_p2_status_pill = create_badge(s_p2_page, "STC32: QUERYING...", 504, 13, 272, 30, &s_p2_status_lbl);

        /* Card A: SWL1 (P2.4) / SWL2 (P2.5) Analog Signal Amplitude */
        lv_obj_t *card_a = create_card(s_p2_page, 24, 64, 752, 134);
        lv_obj_t *ta = lv_label_create(card_a);
        lv_label_set_text(ta, "A/B Analog Amplitude  (P2.4=SWL1, P2.5=SWL2)");
        lv_obj_set_style_text_font(ta, &lv_font_montserrat_16, LV_PART_MAIN);
        lv_obj_set_style_text_color(ta, lv_color_hex(0x8DE8FF), LV_PART_MAIN);
        lv_obj_set_pos(ta, 18, 12);

        s_p2_swl_pins_lbl = lv_label_create(card_a);
        lv_label_set_text(s_p2_swl_pins_lbl, "P24(SWL1)=H  P25(SWL2)=L");
        lv_obj_set_style_text_font(s_p2_swl_pins_lbl, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(s_p2_swl_pins_lbl, lv_color_hex(0xF5C242), LV_PART_MAIN);
        lv_obj_set_pos(s_p2_swl_pins_lbl, 520, 14);

        lv_obj_t *l0 = NULL, *l1 = NULL, *l2 = NULL;
        s_p2_btn_x1_0 = create_ctrl_button(card_a, "x1.0\nSWL1=H   SWL2=H", 18,  46, 226, 72, 0x15273A, ACT_P2_SWL_X1_0, &l0);
        s_p2_btn_x1_8 = create_ctrl_button(card_a, "x1.8  (Default)\nSWL1=H   SWL2=L", 262, 46, 226, 72, 0x168A4E, ACT_P2_SWL_X1_8, &l1);
        s_p2_btn_apc  = create_ctrl_button(card_a, "APC\nSWL1=L   SWL2=H", 506, 46, 226, 72, 0x15273A, ACT_P2_SWL_APC,  &l2);
        lv_obj_set_style_text_align(l0, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
        lv_obj_set_style_text_align(l1, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
        lv_obj_set_style_text_align(l2, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
        lv_obj_set_style_text_font(l0, &lv_font_montserrat_16, LV_PART_MAIN);
        lv_obj_set_style_text_font(l1, &lv_font_montserrat_16, LV_PART_MAIN);
        lv_obj_set_style_text_font(l2, &lv_font_montserrat_16, LV_PART_MAIN);

        /* Card B: Q (P2.6) & P (P2.7) Limit Polarity */
        lv_obj_t *card_b = create_card(s_p2_page, 24, 210, 752, 134);
        lv_obj_t *tb = lv_label_create(card_b);
        lv_label_set_text(tb, "Limit Signal Polarity  (Default: High Active)");
        lv_obj_set_style_text_font(tb, &lv_font_montserrat_16, LV_PART_MAIN);
        lv_obj_set_style_text_color(tb, lv_color_hex(0x8DE8FF), LV_PART_MAIN);
        lv_obj_set_pos(tb, 18, 12);

        lv_obj_t *tq = lv_label_create(card_b);
        lv_label_set_text(tq, "Q Signal  (P2.6)");
        lv_obj_set_style_text_font(tq, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(tq, lv_color_hex(0xD8E8F5), LV_PART_MAIN);
        lv_obj_set_pos(tq, 18, 46);
        s_p2_btn_q_hi = create_ctrl_button(card_b, "High Active (1)", 18,  70, 160, 48, 0x168A4E, ACT_P2_Q_HIGH, NULL);
        s_p2_btn_q_lo = create_ctrl_button(card_b, "Low Active (0)",  190, 70, 160, 48, 0x15273A, ACT_P2_Q_LOW,  NULL);

        lv_obj_t *tp = lv_label_create(card_b);
        lv_label_set_text(tp, "P Signal  (P2.7)");
        lv_obj_set_style_text_font(tp, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(tp, lv_color_hex(0xD8E8F5), LV_PART_MAIN);
        lv_obj_set_pos(tp, 398, 46);
        s_p2_btn_p_hi = create_ctrl_button(card_b, "High Active (1)", 398, 70, 160, 48, 0x168A4E, ACT_P2_P_HIGH, NULL);
        s_p2_btn_p_lo = create_ctrl_button(card_b, "Low Active (0)",  570, 70, 160, 48, 0x15273A, ACT_P2_P_LOW,  NULL);

        /* Card C: Live Summary & Actions */
        lv_obj_t *card_c = create_card(s_p2_page, 24, 356, 752, 110);
        lv_obj_t *sum_bar = create_card(card_c, 18, 12, 716, 34);
        lv_obj_set_style_bg_color(sum_bar, lv_color_hex(0x08111F), LV_PART_MAIN);
        s_p2_summary_lbl = lv_label_create(sum_bar);
        lv_label_set_text(s_p2_summary_lbl, "");
        lv_obj_set_style_text_font(s_p2_summary_lbl, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_set_style_text_color(s_p2_summary_lbl, lv_color_hex(0xE9F5FF), LV_PART_MAIN);
        lv_obj_center(s_p2_summary_lbl);

        create_ctrl_button(card_c, "Refresh",         18,  56, 136, 42, 0x1B6B8A, ACT_P2_REFRESH,     NULL);
        create_ctrl_button(card_c, "Restore Default", 168, 56, 188, 42, 0xC96A00, ACT_P2_RESTORE_DEF, NULL);
        create_ctrl_button(card_c, "Save to EEPROM",  370, 56, 208, 42, 0x168A4E, ACT_P2_SAVE_EE,     NULL);
        create_ctrl_button(card_c, "Exit & Lock",     592, 56, 142, 42, 0x364556, ACT_P2_EXIT,        NULL);
    }
    refresh_p2_page();
}

static void ui_timer_cb(lv_timer_t *timer)
{
    ui_event_t event;
    ui_event_t last_sample_event;
    const uint32_t now_ms = plot_now_ms();
    bool have_sample = false;
    bool canvas_dirty = false;
    bool telem_dirty = false;

    (void)timer;
    while (xQueueReceive(s_event_queue, &event, 0) == pdTRUE) {
        if (event.break_trace) {
            s_has_previous_point = false;
        }
        switch (event.kind) {
        case UI_EVENT_SAMPLE:
            if (event.u.sc.sample.status == 0U) {
                draw_sample(&event.u.sc.sample, now_ms);
                update_shape_metrics(&event.u.sc.sample);
                canvas_dirty = true;
            } else {
                s_has_previous_point = false;
            }
            last_sample_event = event;
            have_sample = true;
            break;
        case UI_EVENT_POWER:
            update_power_label(&event);
            break;
        case UI_EVENT_TELEM:
            s_telem_valid = event.valid;
            if (event.valid) {
                s_last_telem = event.u.telem;
            }
            telem_dirty = true;
            break;
        case UI_EVENT_ENCODER:
            s_enc_valid = event.valid;
            if (!event.valid) {
                s_enc_cnt_primed = false;
                s_prev_z_lvl = false;
                s_z_flash_until_ms = 0U;
            } else {
                const bool ttl = is_ttl_mode();
                const bool latch_hit = ttl
                    ? ((event.u.encoder.flags & LOWER_ENC_FLAG_J2_Z_LATCH) != 0U)
                    : ((event.u.encoder.flags & LOWER_ENC_FLAG_J1_Z_LATCH) != 0U);
                bool cnt_inc = false;
                if (s_enc_cnt_primed) {
                    if (ttl) {
                        const uint16_t d = (uint16_t)(event.u.encoder.j2_index_count - s_prev_j2_z_cnt);
                        cnt_inc = (d > 0U) && (d < 0x8000U);
                    } else {
                        const uint8_t d = (uint8_t)(event.u.encoder.j1_z_count - s_prev_j1_z_cnt);
                        cnt_inc = (d > 0U) && (d < 0x80U);
                    }
                }
                const bool cur_z_lvl = ttl
                    ? ((event.u.encoder.flags & LOWER_ENC_FLAG_J2_Z_LEVEL) != 0U)
                    : ((event.u.encoder.flags & LOWER_ENC_FLAG_J1_Z_LEVEL) != 0U);
                const bool rise_hit = s_enc_cnt_primed && cur_z_lvl && !s_prev_z_lvl;
                s_prev_j1_z_cnt = event.u.encoder.j1_z_count;
                s_prev_j2_z_cnt = event.u.encoder.j2_index_count;
                s_prev_z_lvl = cur_z_lvl;
                s_enc_cnt_primed = true;
                s_last_enc = event.u.encoder;
                if (latch_hit || cnt_inc || rise_hit) {
                    s_z_flash_until_ms = now_ms + Z_FLASH_HOLD_MS;
                    if (s_z_flash_until_ms == 0U) {
                        s_z_flash_until_ms = 1U;
                    }
                }
            }
            telem_dirty = true;
            break;
        case UI_EVENT_TTL_WAVE:
            s_ttl_wave_valid = event.valid;
            if (event.valid) {
                s_last_ttl_wave = event.u.ttl_wave;
            }
            telem_dirty = true;
            break;
        case UI_EVENT_STC_P2:
            s_p2_state_valid = event.valid;
            if (event.valid) {
                s_p2_state = event.u.stc_p2;
                if ((event.u.stc_p2.state & LOWER_STC_P2_ST_VALID) != 0U) {
                    s_p2_edit_mask = (uint8_t)(event.u.stc_p2.current_mask & STC_P2_MASK_ALL);
                }
            }
            refresh_p2_page();
            break;
        case UI_EVENT_LINK:
            if (event.u.link.online) {
                if (event.u.link.fw_version >= 0x23U) {
                    lv_label_set_text_fmt(s_link_label, "SEC ONLINE  FW 0x%02X", (unsigned)event.u.link.fw_version);
                    if (s_setup_link_lbl != NULL) {
                        lv_label_set_text_fmt(s_setup_link_lbl, "SEC ONLINE FW 0x%02X", (unsigned)event.u.link.fw_version);
                    }
                } else {
                    lv_label_set_text_fmt(s_link_label, "ONLINE  FW 0x%02X", (unsigned)event.u.link.fw_version);
                    if (s_setup_link_lbl != NULL) {
                        lv_label_set_text_fmt(s_setup_link_lbl, "ONLINE FW 0x%02X", (unsigned)event.u.link.fw_version);
                    }
                }
                lv_obj_set_style_text_color(s_link_label, lv_color_hex(0x52E5A0), LV_PART_MAIN);
                if (s_setup_link_lbl != NULL) {
                    lv_obj_set_style_text_color(s_setup_link_lbl, lv_color_hex(0x52E5A0), LV_PART_MAIN);
                }
            } else {
                lv_label_set_text(s_link_label, "LINK: OFFLINE");
                lv_obj_set_style_text_color(s_link_label, lv_color_hex(0xFF7070), LV_PART_MAIN);
                if (s_setup_link_lbl != NULL) {
                    lv_label_set_text(s_setup_link_lbl, "LINK: OFFLINE");
                    lv_obj_set_style_text_color(s_setup_link_lbl, lv_color_hex(0xFF7070), LV_PART_MAIN);
                }
            }
            break;
        default:
            update_counter_footer(&event.u.counters);
            break;
        }
    }

    if ((s_z_flash_until_ms != 0U) && ((int32_t)(now_ms - s_z_flash_until_ms) >= 0)) {
        s_z_flash_until_ms = 0U;
        telem_dirty = true;
    }

    if (s_capture_active) {
        if ((int32_t)(now_ms - s_capture_end_ms) >= 0) {
            s_capture_active = false;
            refresh_capture_button(now_ms);
        } else {
            const uint32_t rem_tenths = ((s_capture_end_ms - now_ms) + 99U) / 100U;
            if (rem_tenths != s_capture_last_tenths) {
                s_capture_last_tenths = rem_tenths;
                refresh_capture_button(now_ms);
            }
        }
    }

    if (s_acquiring && sweep_expired_dots(now_ms)) {
        canvas_dirty = true;
    }
    if (canvas_dirty) {
        lv_obj_invalidate(s_canvas);
    }
    if (have_sample) {
        update_sample_footer(&last_sample_event);
    }
    if (telem_dirty) {
        update_telem_widgets();
    }
}

esp_err_t lissajous_ui_init(esp_lcd_panel_handle_t panel_handle,
                            esp_lcd_touch_handle_t touch_handle,
                            const lissajous_ui_config_t *config)
{
    static const lissajous_ui_config_t default_config = {
        .title = "GRATING TESTER  [1Vpp]",
        .raw_names = {"SIN", "COS", "ENCL", "ENCH"},
        .show_power = true,
        .enable_lower_controls = true,
        .initial_work_mode = LOWER_MODE_1VPP | LOWER_MODE_CAL_OUT_EN,
        .initial_interp_1vpp = LOWER_INTERP_1VPP_DEFAULT,
        .initial_interp_ttl = LOWER_INTERP_TTL_DEFAULT,
        .pitch_nm = LOWER_PITCH_NM_DEFAULT,
    };

    if (panel_handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_config = (config != NULL) ? *config : default_config;
    s_work_mode = s_config.initial_work_mode & LOWER_MODE_PERSIST_MASK;
    s_1vpp_idx  = find_nearest_preset(k_interp_1vpp_presets, ARRAY_LEN(k_interp_1vpp_presets),
                                      (s_config.initial_interp_1vpp > 0U)
                                          ? s_config.initial_interp_1vpp
                                          : LOWER_INTERP_1VPP_DEFAULT);
    s_ttl_idx   = find_nearest_preset(k_interp_ttl_presets, ARRAY_LEN(k_interp_ttl_presets),
                                      (s_config.initial_interp_ttl > 0U)
                                          ? s_config.initial_interp_ttl
                                          : LOWER_INTERP_TTL_DEFAULT);
    s_pitch_nm  = (s_config.pitch_nm >= LOWER_PITCH_NM_MIN)
                      ? s_config.pitch_nm
                      : LOWER_PITCH_NM_DEFAULT;

    s_event_queue = xQueueCreate(UI_EVENT_QUEUE_LENGTH, sizeof(ui_event_t));
    s_cmd_queue   = xQueueCreate(UI_CMD_QUEUE_LENGTH, sizeof(lissajous_ui_cmd_t));
    if ((s_event_queue == NULL) || (s_cmd_queue == NULL)) {
        return ESP_ERR_NO_MEM;
    }

    esp_lv_adapter_config_t adapter_config = ESP_LV_ADAPTER_DEFAULT_CONFIG();
    adapter_config.task_stack_size = 12 * 1024;
    adapter_config.stack_in_psram = true;
    ESP_RETURN_ON_ERROR(esp_lv_adapter_init(&adapter_config), TAG, "adapter init failed");

    esp_lv_adapter_display_config_t display_config =
        ESP_LV_ADAPTER_DISPLAY_RGB_DEFAULT_CONFIG(panel_handle, NULL,
                                                  UI_WIDTH, UI_HEIGHT,
                                                  ESP_LV_ADAPTER_ROTATE_0);
    display_config.tear_avoid_mode = ESP_LV_ADAPTER_TEAR_AVOID_MODE_TRIPLE_PARTIAL;
    display_config.profile.use_psram = true;
    s_display = esp_lv_adapter_register_display(&display_config);
    if (s_display == NULL) {
        return ESP_FAIL;
    }

    if (touch_handle != NULL) {
        esp_lv_adapter_touch_config_t touch_config =
            ESP_LV_ADAPTER_TOUCH_DEFAULT_CONFIG(s_display, touch_handle);
        if (esp_lv_adapter_register_touch(&touch_config) == NULL) {
            return ESP_FAIL;
        }
    }

    /* Build the dark UI and opaque #081020 boot splash BEFORE starting the LVGL
     * worker task so LVGL never flushes a default white screen first. Then
     * synchronously flush frame 1 to the RGB framebuffer before backlight on. */
    ESP_RETURN_ON_ERROR(esp_lv_adapter_lock(-1), TAG, "adapter lock failed");
    create_ui();
    boot_splash_show(lv_scr_act());
    lv_timer_create(ui_timer_cb, UI_REFRESH_PERIOD_MS, NULL);
    lv_refr_now(s_display);
    esp_lv_adapter_unlock();

    ESP_RETURN_ON_ERROR(esp_lv_adapter_start(), TAG, "adapter start failed");
    return ESP_OK;
}

static void enqueue_event(ui_event_t event)
{
    if (s_trace_gap_pending) {
        event.break_trace = true;
        s_trace_gap_pending = false;
    }

    if (xQueueSend(s_event_queue, &event, 0) == pdTRUE) {
        return;
    }

    ui_event_t discarded;
    (void)xQueueReceive(s_event_queue, &discarded, 0);
    event.break_trace = true;
    if (xQueueSend(s_event_queue, &event, 0) != pdTRUE) {
        s_trace_gap_pending = true;
        ESP_LOGW(TAG, "UI sample queue full");
    }
}

static void submit_event(ui_event_kind_t kind,
                         bool break_trace,
                         const lissajous_sample_t *sample,
                         const lissajous_ui_counters_t *counters)
{
    if (s_event_queue == NULL || counters == NULL) {
        return;
    }
    ui_event_t event = {
        .kind = kind,
        .break_trace = break_trace,
    };
    if (kind == UI_EVENT_SAMPLE) {
        if (sample != NULL) {
            event.u.sc.sample = *sample;
        }
        event.u.sc.counters = *counters;
    } else {
        event.u.counters = *counters;
    }
    enqueue_event(event);
}

static bool counters_equal(const lissajous_ui_counters_t *left,
                           const lissajous_ui_counters_t *right)
{
    return left->response_count == right->response_count &&
           left->timeout_count == right->timeout_count &&
           left->crc_error_count == right->crc_error_count &&
           left->format_error_count == right->format_error_count &&
           left->request_pending == right->request_pending;
}

static lissajous_ui_counters_t s_last_counters;
static bool s_have_counters;

void lissajous_ui_submit_sample(const lissajous_sample_t *sample,
                                const lissajous_ui_counters_t *counters)
{
    if (counters != NULL) {
        s_last_counters = *counters;
        s_have_counters = true;
    }
    submit_event(UI_EVENT_SAMPLE, false, sample, counters);
}

void lissajous_ui_submit_counters(const lissajous_ui_counters_t *counters)
{
    if (counters == NULL || s_event_queue == NULL ||
        (s_have_counters && counters_equal(counters, &s_last_counters))) {
        return;
    }
    if (uxQueueSpacesAvailable(s_event_queue) < UI_COUNTER_QUEUE_RESERVE) {
        return;
    }
    s_last_counters = *counters;
    s_have_counters = true;
    submit_event(UI_EVENT_COUNTERS, false, NULL, counters);
}

void lissajous_ui_submit_gap(const lissajous_ui_counters_t *counters)
{
    if (counters == NULL) {
        return;
    }
    s_last_counters = *counters;
    s_have_counters = true;
    submit_event(UI_EVENT_COUNTERS, true, NULL, counters);
}

void lissajous_ui_submit_power(const lower_power_t *power, bool valid)
{
    if (s_event_queue == NULL) {
        return;
    }
    if (uxQueueSpacesAvailable(s_event_queue) < UI_COUNTER_QUEUE_RESERVE) {
        return;
    }
    ui_event_t event = {
        .kind = UI_EVENT_POWER,
        .valid = valid && (power != NULL),
    };
    if (power != NULL) {
        event.u.power = *power;
    }
    (void)xQueueSend(s_event_queue, &event, 0);
}

void lissajous_ui_submit_telem(const lower_cordic_telem_t *telem, bool valid)
{
    if (s_event_queue == NULL) {
        return;
    }
    if (uxQueueSpacesAvailable(s_event_queue) < UI_COUNTER_QUEUE_RESERVE) {
        return;
    }
    ui_event_t event = {
        .kind = UI_EVENT_TELEM,
        .valid = valid && (telem != NULL),
    };
    if (telem != NULL) {
        event.u.telem = *telem;
    }
    (void)xQueueSend(s_event_queue, &event, 0);
}

void lissajous_ui_submit_encoder(const lower_encoder_t *encoder, bool valid)
{
    if (s_event_queue == NULL) {
        return;
    }
    if (uxQueueSpacesAvailable(s_event_queue) < UI_COUNTER_QUEUE_RESERVE) {
        return;
    }
    ui_event_t event = {
        .kind = UI_EVENT_ENCODER,
        .valid = valid && (encoder != NULL),
    };
    if (encoder != NULL) {
        event.u.encoder = *encoder;
    }
    (void)xQueueSend(s_event_queue, &event, 0);
}

void lissajous_ui_submit_ttl_wave(const lower_ttl_wave_t *wave, bool valid)
{
    if (s_event_queue == NULL) {
        return;
    }
    if (uxQueueSpacesAvailable(s_event_queue) < UI_COUNTER_QUEUE_RESERVE) {
        return;
    }
    ui_event_t event = {
        .kind = UI_EVENT_TTL_WAVE,
        .valid = valid && (wave != NULL),
    };
    if (wave != NULL) {
        event.u.ttl_wave = *wave;
    }
    (void)xQueueSend(s_event_queue, &event, 0);
}

void lissajous_ui_submit_stc_p2(const lower_stc_p2_t *state, bool valid)
{
    if (s_event_queue == NULL) {
        return;
    }
    ui_event_t event = {
        .kind = UI_EVENT_STC_P2,
        .valid = valid && (state != NULL),
    };
    if (state != NULL) {
        event.u.stc_p2 = *state;
    }
    (void)xQueueSend(s_event_queue, &event, 0);
}

void lissajous_ui_submit_link_state(bool online, uint8_t fw_version)
{
    if (s_event_queue == NULL) {
        return;
    }
    ui_event_t event = {
        .kind = UI_EVENT_LINK,
    };
    event.u.link.online = online;
    event.u.link.fw_version = fw_version;
    (void)xQueueSend(s_event_queue, &event, 0);
}

bool lissajous_ui_pop_command(lissajous_ui_cmd_t *cmd)
{
    if ((s_cmd_queue == NULL) || (cmd == NULL)) {
        return false;
    }
    return xQueueReceive(s_cmd_queue, cmd, 0) == pdTRUE;
}

void lissajous_ui_get_settings(lissajous_ui_cmd_t *out)
{
    if (out == NULL) {
        return;
    }
    out->kind        = UI_CMD_APPLY_CONFIG;
    out->work_mode   = s_work_mode;
    out->interp_1vpp = current_interp_1vpp();
    out->interp_ttl  = current_interp_ttl();
    out->pitch_nm    = s_pitch_nm;
}

bool lissajous_ui_is_acquiring(void)
{
    return s_acquiring;
}

bool lissajous_ui_is_debug_entered(void)
{
    return s_debug_entered;
}

bool lissajous_ui_is_paused(void)
{
    return !s_acquiring;
}

bool lissajous_ui_request_start(void)
{
    if (s_cmd_queue == NULL) {
        return false;
    }
    if (esp_lv_adapter_lock(-1) != ESP_OK) {
        return false;
    }
    if (!s_debug_entered) {
        esp_lv_adapter_unlock();
        return false;
    }
    if (!s_acquiring) {
        s_acquiring = true;
        clear_plot();
        refresh_control_styles();
        enqueue_command(UI_CMD_START_ACQ);
    }
    esp_lv_adapter_unlock();
    return true;
}

bool lissajous_ui_request_stop(void)
{
    if (s_cmd_queue == NULL) {
        return false;
    }
    if (esp_lv_adapter_lock(-1) != ESP_OK) {
        return false;
    }
    if (s_acquiring) {
        s_acquiring = false;
        s_capture_active = false;
        s_has_previous_point = false;
        refresh_control_styles();
        enqueue_command(UI_CMD_STOP_ACQ);
    }
    esp_lv_adapter_unlock();
    return true;
}

bool lissajous_ui_request_zero(void)
{
    if (s_cmd_queue == NULL) {
        return false;
    }
    if (esp_lv_adapter_lock(-1) != ESP_OK) {
        return false;
    }
    s_last_enc.j2_count = 0;
    s_last_enc.j2_index_pos = 0;
    s_last_enc.j2_index_count = 0U;
    s_last_enc.j1_z_seq = 0U;
    s_last_enc.j1_z_count = 0U;
    s_last_enc.flags &= (uint8_t)(LOWER_ENC_FLAG_J1_Z_LEVEL | LOWER_ENC_FLAG_J2_Z_LEVEL);
    s_prev_j1_z_cnt = 0U;
    s_prev_j2_z_cnt = 0U;
    s_z_flash_until_ms = 0U;
    hide_z_plot_marker();
    if (s_telem_valid) {
        s_last_telem.pos_nm = 0;
        s_last_telem.pos_active = 0;
        s_last_telem.pos_1vpp = 0;
        s_last_telem.pos_ttl = 0;
        s_last_telem.cycles_1vpp = 0;
        s_last_telem.ttl_edge_rate_hz = 0U;
        s_last_telem.dir_1vpp = LOWER_DIR_STOPPED;
        s_last_telem.dir_ttl = LOWER_DIR_STOPPED;
        update_telem_widgets();
    } else {
        update_z_widgets(is_ttl_mode(), plot_now_ms());
    }
    enqueue_command(UI_CMD_ZERO_POSITION);
    esp_lv_adapter_unlock();
    return true;
}

bool lissajous_ui_request_reset_amp(void)
{
    if (s_cmd_queue == NULL) {
        return false;
    }
    if (esp_lv_adapter_lock(-1) != ESP_OK) {
        return false;
    }
    clear_plot();
    enqueue_command(UI_CMD_RESET_AMP_STATS);
    esp_lv_adapter_unlock();
    return true;
}

bool lissajous_ui_request_select_mode(bool ttl_mode)
{
    if (s_cmd_queue == NULL) {
        return false;
    }
    if (esp_lv_adapter_lock(-1) != ESP_OK) {
        return false;
    }
    if (!s_debug_entered && !s_acquiring) {
        if (ttl_mode) {
            s_work_mode |= LOWER_MODE_TTL;
        } else {
            s_work_mode &= (uint8_t)~LOWER_MODE_TTL;
        }
        refresh_setup_page();
    }
    esp_lv_adapter_unlock();
    return true;
}

bool lissajous_ui_request_enter_debug(void)
{
    if (s_cmd_queue == NULL) {
        return false;
    }
    if (esp_lv_adapter_lock(-1) != ESP_OK) {
        return false;
    }
    if (!s_debug_entered) {
        s_debug_entered = true;
        clear_plot();
        refresh_control_styles();
        update_telem_widgets();
        enqueue_command(UI_CMD_APPLY_CONFIG);
        if (s_setup_page != NULL) {
            lv_obj_add_flag(s_setup_page, LV_OBJ_FLAG_HIDDEN);
        }
    }
    esp_lv_adapter_unlock();
    return true;
}

bool lissajous_ui_request_exit_debug(void)
{
    if (s_cmd_queue == NULL) {
        return false;
    }
    if (esp_lv_adapter_lock(-1) != ESP_OK) {
        return false;
    }
    s_debug_entered = false;
    s_acquiring = false;
    s_capture_active = false;
    s_capture_has_data = false;
    s_has_previous_point = false;
    enqueue_command(UI_CMD_EXIT_DEBUG);
    refresh_control_styles();
    if (s_setup_page != NULL) {
        lv_obj_clear_flag(s_setup_page, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(s_setup_page);
    }
    esp_lv_adapter_unlock();
    return true;
}
