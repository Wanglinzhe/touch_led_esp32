#include "boot_splash.h"

#include <stdbool.h>
#include <stdint.h>

#include "ks_logo_assets.h"

#define SPLASH_W                  800
#define SPLASH_H                  480

/* Vertical layout on 800x480 landscape screen */
#define MARK_TARGET_Y             94
#define MARK_START_OFFSET_Y       22
#define WORDMARK_TARGET_Y         289
#define WORDMARK_START_OFFSET_Y   16
#define ACCENT_RULE_Y             336
#define ACCENT_RULE_W             280
#define SUBTITLE_Y                350
#define PROG_BAR_Y                388
#define PROG_BAR_W                280
#define STATUS_LABEL_Y            404

/* Animation choreography (ms) */
#define T_MARK_DELAY_MS           80U
#define T_MARK_DUR_MS             620U
#define T_SCAN_DELAY_MS           220U
#define T_SCAN_DUR_MS             680U
#define T_WORD_DELAY_MS           480U
#define T_WORD_DUR_MS             520U
#define T_RULE_DELAY_MS           560U
#define T_RULE_DUR_MS             560U
#define T_SUB_DELAY_MS            780U
#define T_SUB_DUR_MS              420U
#define T_BAR_DELAY_MS            720U
#define T_BAR_DUR_MS              1320U
#define T_EXIT_DELAY_MS           2250U
#define T_EXIT_DUR_MS             420U
#define T_SKIP_GUARD_MS           450U

typedef struct {
    lv_obj_t *overlay;
    lv_obj_t *mark_img;
    lv_obj_t *scan_beam;
    lv_obj_t *word_img;
    lv_obj_t *accent_rule;
    lv_obj_t *subtitle_lbl;
    lv_obj_t *prog_bar;
    lv_obj_t *status_lbl;
    lv_obj_t *corners[4];
    lv_timer_t *exit_timer;
    uint32_t start_tick_ms;
    bool exiting;
} boot_splash_ctx_t;

static boot_splash_ctx_t s_splash;

static void anim_set_y_cb(void *var, int32_t v)
{
    lv_obj_set_y((lv_obj_t *)var, (lv_coord_t)v);
}

static void anim_set_w_cb(void *var, int32_t v)
{
    lv_obj_set_width((lv_obj_t *)var, (lv_coord_t)v);
}

static void anim_set_img_opa_cb(void *var, int32_t v)
{
    lv_obj_set_style_img_opa((lv_obj_t *)var, (lv_opa_t)v, 0);
}

static void anim_set_bg_opa_cb(void *var, int32_t v)
{
    lv_obj_set_style_bg_opa((lv_obj_t *)var, (lv_opa_t)v, 0);
}

static void anim_set_text_opa_cb(void *var, int32_t v)
{
    lv_obj_set_style_text_opa((lv_obj_t *)var, (lv_opa_t)v, 0);
}

static void anim_set_border_opa_cb(void *var, int32_t v)
{
    lv_obj_set_style_border_opa((lv_obj_t *)var, (lv_opa_t)v, 0);
}

static void anim_set_scan_y_cb(void *var, int32_t v)
{
    lv_obj_t *beam = (lv_obj_t *)var;
    lv_obj_set_y(beam, (lv_coord_t)v);

    /* Bell-curve optical glow intensity across the KS grating stripes */
    const int32_t top = MARK_TARGET_Y;
    const int32_t span = (int32_t)KS_LOGO_MARK_HEIGHT;
    int32_t pos = v - top;
    if (pos < 0) { pos = 0; }
    if (pos > span) { pos = span; }
    const int32_t dist_mid = (pos < (span / 2)) ? pos : (span - pos);
    int32_t opa = (dist_mid * 210) / (span / 2);
    if (opa > 210) { opa = 210; }
    if (opa < 0) { opa = 0; }
    lv_obj_set_style_bg_opa(beam, (lv_opa_t)opa, 0);
}

static void anim_set_bar_cb(void *var, int32_t v)
{
    lv_bar_set_value((lv_obj_t *)var, v, LV_ANIM_OFF);
    if (s_splash.status_lbl == NULL) {
        return;
    }
    if (v >= 92) {
        lv_label_set_text(s_splash.status_lbl, "SYSTEM READY");
    } else if (v >= 55) {
        lv_label_set_text(s_splash.status_lbl, "AEAD ENCRYPTED LINK READY");
    } else if (v >= 20) {
        lv_label_set_text(s_splash.status_lbl, "INITIALIZING OPTICAL ENGINE...");
    }
}

static void splash_fade_all_cb(void *var, int32_t opa)
{
    (void)var;
    if (s_splash.overlay == NULL) {
        return;
    }
    const lv_opa_t o = (lv_opa_t)opa;
    lv_obj_set_style_bg_opa(s_splash.overlay, o, 0);
    if (s_splash.mark_img != NULL) {
        lv_obj_set_style_img_opa(s_splash.mark_img, o, 0);
    }
    if (s_splash.word_img != NULL) {
        lv_obj_set_style_img_opa(s_splash.word_img, o, 0);
    }
    if (s_splash.accent_rule != NULL) {
        lv_obj_set_style_bg_opa(s_splash.accent_rule, o, 0);
    }
    if (s_splash.subtitle_lbl != NULL) {
        lv_obj_set_style_text_opa(s_splash.subtitle_lbl, o, 0);
    }
    if (s_splash.status_lbl != NULL) {
        lv_obj_set_style_text_opa(s_splash.status_lbl, o, 0);
    }
    if (s_splash.prog_bar != NULL) {
        lv_obj_set_style_bg_opa(s_splash.prog_bar, o, LV_PART_MAIN);
        lv_obj_set_style_bg_opa(s_splash.prog_bar, o, LV_PART_INDICATOR);
    }
    for (int i = 0; i < 4; ++i) {
        if (s_splash.corners[i] != NULL) {
            lv_obj_set_style_border_opa(s_splash.corners[i], o, 0);
        }
    }
}

static void splash_cleanup_ready_cb(lv_anim_t *a)
{
    (void)a;
    if (s_splash.exit_timer != NULL) {
        lv_timer_del(s_splash.exit_timer);
        s_splash.exit_timer = NULL;
    }
    if (s_splash.overlay != NULL) {
        lv_obj_del(s_splash.overlay);
        s_splash.overlay = NULL;
    }
    s_splash.mark_img     = NULL;
    s_splash.scan_beam    = NULL;
    s_splash.word_img     = NULL;
    s_splash.accent_rule  = NULL;
    s_splash.subtitle_lbl = NULL;
    s_splash.prog_bar     = NULL;
    s_splash.status_lbl   = NULL;
    for (int i = 0; i < 4; ++i) {
        s_splash.corners[i] = NULL;
    }
    s_splash.exiting = false;
}

static void start_splash_exit(uint32_t dur_ms)
{
    if ((s_splash.overlay == NULL) || s_splash.exiting) {
        return;
    }
    s_splash.exiting = true;
    if (s_splash.exit_timer != NULL) {
        lv_timer_del(s_splash.exit_timer);
        s_splash.exit_timer = NULL;
    }
    if (s_splash.scan_beam != NULL) {
        lv_anim_del(s_splash.scan_beam, NULL);
        lv_obj_set_style_bg_opa(s_splash.scan_beam, LV_OPA_TRANSP, 0);
    }

    lv_anim_t fade;
    lv_anim_init(&fade);
    lv_anim_set_var(&fade, s_splash.overlay);
    lv_anim_set_exec_cb(&fade, splash_fade_all_cb);
    lv_anim_set_values(&fade, LV_OPA_COVER, LV_OPA_TRANSP);
    lv_anim_set_time(&fade, dur_ms);
    lv_anim_set_path_cb(&fade, lv_anim_path_ease_in_out);
    lv_anim_set_ready_cb(&fade, splash_cleanup_ready_cb);
    lv_anim_start(&fade);
}

static void splash_exit_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    start_splash_exit(T_EXIT_DUR_MS);
}

static void splash_click_cb(lv_event_t *e)
{
    (void)e;
    if ((lv_tick_get() - s_splash.start_tick_ms) >= T_SKIP_GUARD_MS) {
        start_splash_exit(240U);
    }
}

static lv_obj_t *create_corner_bracket(lv_obj_t *parent, lv_align_t align,
                                       lv_coord_t x_ofs, lv_coord_t y_ofs,
                                       lv_border_side_t sides)
{
    lv_obj_t *c = lv_obj_create(parent);
    lv_obj_remove_style_all(c);
    lv_obj_set_size(c, 22, 22);
    lv_obj_align(c, align, x_ofs, y_ofs);
    lv_obj_set_style_border_color(c, lv_color_hex(0x1D4E78), 0);
    lv_obj_set_style_border_width(c, 2, 0);
    lv_obj_set_style_border_side(c, sides, 0);
    lv_obj_set_style_border_opa(c, LV_OPA_TRANSP, 0);
    lv_obj_clear_flag(c, LV_OBJ_FLAG_CLICKABLE);
    return c;
}

static void start_anim(void *var, lv_anim_exec_xcb_t exec_cb,
                       int32_t start, int32_t end,
                       uint32_t delay_ms, uint32_t dur_ms,
                       lv_anim_path_cb_t path_cb)
{
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, var);
    lv_anim_set_exec_cb(&a, exec_cb);
    lv_anim_set_values(&a, start, end);
    lv_anim_set_delay(&a, delay_ms);
    lv_anim_set_time(&a, dur_ms);
    lv_anim_set_path_cb(&a, path_cb);
    lv_anim_start(&a);
}

void boot_splash_show(lv_obj_t *parent)
{
    if (parent == NULL) {
        parent = lv_scr_act();
    }
    if (s_splash.overlay != NULL) {
        return;
    }

    s_splash.exiting       = false;
    s_splash.start_tick_ms = lv_tick_get();

    /* Full-screen opaque deep-optical-navy overlay (#081020 exact RGB565) */
    lv_obj_t *ov = lv_obj_create(parent);
    lv_obj_remove_style_all(ov);
    lv_obj_set_pos(ov, 0, 0);
    lv_obj_set_size(ov, SPLASH_W, SPLASH_H);
    lv_obj_set_style_bg_color(ov, lv_color_hex(KS_SPLASH_BG_HEX), 0);
    lv_obj_set_style_bg_opa(ov, LV_OPA_COVER, 0);
    lv_obj_clear_flag(ov, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(ov, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(ov, splash_click_cb, LV_EVENT_CLICKED, NULL);
    s_splash.overlay = ov;

    /* Subtle optical reticle corner brackets */
    s_splash.corners[0] = create_corner_bracket(ov, LV_ALIGN_TOP_LEFT, 28, 24,
                                                (lv_border_side_t)(LV_BORDER_SIDE_TOP | LV_BORDER_SIDE_LEFT));
    s_splash.corners[1] = create_corner_bracket(ov, LV_ALIGN_TOP_RIGHT, -28, 24,
                                                (lv_border_side_t)(LV_BORDER_SIDE_TOP | LV_BORDER_SIDE_RIGHT));
    s_splash.corners[2] = create_corner_bracket(ov, LV_ALIGN_BOTTOM_LEFT, 28, -24,
                                                (lv_border_side_t)(LV_BORDER_SIDE_BOTTOM | LV_BORDER_SIDE_LEFT));
    s_splash.corners[3] = create_corner_bracket(ov, LV_ALIGN_BOTTOM_RIGHT, -28, -24,
                                                (lv_border_side_t)(LV_BORDER_SIDE_BOTTOM | LV_BORDER_SIDE_RIGHT));
    for (int i = 0; i < 4; ++i) {
        start_anim(s_splash.corners[i], anim_set_border_opa_cb,
                   LV_OPA_TRANSP, LV_OPA_80, 120U, 500U, lv_anim_path_ease_out);
    }

    /* Stage 1: KS striped blue gradient emblem (Chinese text removed) */
    lv_obj_t *mark = lv_img_create(ov);
    lv_img_set_src(mark, &ks_logo_mark);
    lv_obj_set_pos(mark, (SPLASH_W - (int32_t)KS_LOGO_MARK_WIDTH) / 2,
                   MARK_TARGET_Y + MARK_START_OFFSET_Y);
    lv_obj_set_style_img_opa(mark, LV_OPA_TRANSP, 0);
    lv_obj_clear_flag(mark, LV_OBJ_FLAG_CLICKABLE);
    s_splash.mark_img = mark;

    start_anim(mark, anim_set_img_opa_cb, LV_OPA_TRANSP, LV_OPA_COVER,
               T_MARK_DELAY_MS, T_MARK_DUR_MS, lv_anim_path_ease_out);
    start_anim(mark, anim_set_y_cb, MARK_TARGET_Y + MARK_START_OFFSET_Y, MARK_TARGET_Y,
               T_MARK_DELAY_MS, T_MARK_DUR_MS, lv_anim_path_ease_out);

    /* Optical grating scanline sweeping across the KS mark */
    lv_obj_t *beam = lv_obj_create(ov);
    lv_obj_remove_style_all(beam);
    lv_obj_set_size(beam, KS_LOGO_MARK_WIDTH, 3);
    lv_obj_set_pos(beam, (SPLASH_W - (int32_t)KS_LOGO_MARK_WIDTH) / 2, MARK_TARGET_Y);
    lv_obj_set_style_bg_color(beam, lv_color_hex(0x4EE6FF), 0);
    lv_obj_set_style_bg_opa(beam, LV_OPA_TRANSP, 0);
    lv_obj_set_style_radius(beam, 2, 0);
    lv_obj_clear_flag(beam, LV_OBJ_FLAG_CLICKABLE);
    s_splash.scan_beam = beam;

    start_anim(beam, anim_set_scan_y_cb, MARK_TARGET_Y,
               MARK_TARGET_Y + (int32_t)KS_LOGO_MARK_HEIGHT,
               T_SCAN_DELAY_MS, T_SCAN_DUR_MS, lv_anim_path_ease_in_out);

    /* Stage 2: PHOTONICS vector wordmark */
    lv_obj_t *word = lv_img_create(ov);
    lv_img_set_src(word, &ks_logo_wordmark);
    lv_obj_set_pos(word, (SPLASH_W - (int32_t)KS_LOGO_WORDMARK_WIDTH) / 2,
                   WORDMARK_TARGET_Y + WORDMARK_START_OFFSET_Y);
    lv_obj_set_style_img_opa(word, LV_OPA_TRANSP, 0);
    lv_obj_clear_flag(word, LV_OBJ_FLAG_CLICKABLE);
    s_splash.word_img = word;

    start_anim(word, anim_set_img_opa_cb, LV_OPA_TRANSP, LV_OPA_COVER,
               T_WORD_DELAY_MS, T_WORD_DUR_MS, lv_anim_path_ease_out);
    start_anim(word, anim_set_y_cb, WORDMARK_TARGET_Y + WORDMARK_START_OFFSET_Y,
               WORDMARK_TARGET_Y, T_WORD_DELAY_MS, T_WORD_DUR_MS, lv_anim_path_ease_out);

    /* Expanding glowing cyan divider rule */
    lv_obj_t *rule = lv_obj_create(ov);
    lv_obj_remove_style_all(rule);
    lv_obj_set_size(rule, 0, 2);
    lv_obj_align(rule, LV_ALIGN_TOP_MID, 0, ACCENT_RULE_Y);
    lv_obj_set_style_bg_color(rule, lv_color_hex(0x28D7FE), 0);
    lv_obj_set_style_bg_grad_color(rule, lv_color_hex(0x0D6EFD), 0);
    lv_obj_set_style_bg_grad_dir(rule, LV_GRAD_DIR_HOR, 0);
    lv_obj_set_style_bg_opa(rule, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(rule, 1, 0);
    lv_obj_clear_flag(rule, LV_OBJ_FLAG_CLICKABLE);
    s_splash.accent_rule = rule;

    start_anim(rule, anim_set_w_cb, 0, ACCENT_RULE_W,
               T_RULE_DELAY_MS, T_RULE_DUR_MS, lv_anim_path_ease_out);

    /* Stage 3: Instrument subtitle + slim progress bar + live boot status */
    lv_obj_t *sub = lv_label_create(ov);
    lv_label_set_text(sub, "OPTICAL GRATING ANALYZER");
    lv_obj_set_style_text_font(sub, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(sub, lv_color_hex(0x8BB4DA), 0);
    lv_obj_set_style_text_letter_space(sub, 3, 0);
    lv_obj_set_style_text_opa(sub, LV_OPA_TRANSP, 0);
    lv_obj_align(sub, LV_ALIGN_TOP_MID, 0, SUBTITLE_Y);
    lv_obj_clear_flag(sub, LV_OBJ_FLAG_CLICKABLE);
    s_splash.subtitle_lbl = sub;

    start_anim(sub, anim_set_text_opa_cb, LV_OPA_TRANSP, LV_OPA_COVER,
               T_SUB_DELAY_MS, T_SUB_DUR_MS, lv_anim_path_ease_out);

    lv_obj_t *bar = lv_bar_create(ov);
    lv_obj_set_size(bar, PROG_BAR_W, 5);
    lv_obj_align(bar, LV_ALIGN_TOP_MID, 0, PROG_BAR_Y);
    lv_bar_set_range(bar, 0, 100);
    lv_bar_set_value(bar, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(bar, lv_color_hex(0x132640), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(bar, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_radius(bar, 3, LV_PART_MAIN);
    lv_obj_set_style_bg_color(bar, lv_color_hex(0x0D6EFD), LV_PART_INDICATOR);
    lv_obj_set_style_bg_grad_color(bar, lv_color_hex(0x28D7FE), LV_PART_INDICATOR);
    lv_obj_set_style_bg_grad_dir(bar, LV_GRAD_DIR_HOR, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_radius(bar, 3, LV_PART_INDICATOR);
    lv_obj_clear_flag(bar, LV_OBJ_FLAG_CLICKABLE);
    s_splash.prog_bar = bar;

    start_anim(bar, anim_set_bg_opa_cb, LV_OPA_TRANSP, LV_OPA_COVER,
               T_BAR_DELAY_MS, 250U, lv_anim_path_ease_out);
    start_anim(bar, anim_set_bar_cb, 0, 100,
               T_BAR_DELAY_MS, T_BAR_DUR_MS, lv_anim_path_ease_in_out);

    lv_obj_t *st = lv_label_create(ov);
    lv_label_set_text(st, "STARTING...");
    lv_obj_set_style_text_font(st, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(st, lv_color_hex(0x5A7B9C), 0);
    lv_obj_set_style_text_opa(st, LV_OPA_TRANSP, 0);
    lv_obj_align(st, LV_ALIGN_TOP_MID, 0, STATUS_LABEL_Y);
    lv_obj_clear_flag(st, LV_OBJ_FLAG_CLICKABLE);
    s_splash.status_lbl = st;

    start_anim(st, anim_set_text_opa_cb, LV_OPA_TRANSP, LV_OPA_COVER,
               T_BAR_DELAY_MS, 300U, lv_anim_path_ease_out);

    /* Stage 4: Auto-dissolve cleanly into live Lissajous dashboard */
    s_splash.exit_timer = lv_timer_create(splash_exit_timer_cb, T_EXIT_DELAY_MS, NULL);
    lv_timer_set_repeat_count(s_splash.exit_timer, 1);
}
