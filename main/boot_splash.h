#ifndef BOOT_SPLASH_H
#define BOOT_SPLASH_H

#include "lvgl.h"

/**
 * Show the animated KS PHOTONICS boot splash overlay on top of the active screen.
 * Must be called while holding the LVGL adapter lock, right after the main UI is
 * created so the first flushed frame is the splash screen and the exit animation
 * dissolves seamlessly into the ready Lissajous dashboard.
 */
void boot_splash_show(lv_obj_t *parent);

#endif
