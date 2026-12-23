idf_component_register(
    SRCS
        "main.c"
        "adc_debug_protocol.c"
        "boot_splash.c"
        "ks_logo_assets.c"
        "lissajous_ui.c"
        "lower_link_protocol.c"
        "lower_link_crypto.c"
        "lower_i2c_link.c"
        "../components/waveshare_rgb_lcd_port.c"
    INCLUDE_DIRS
        "."
        "../components"
    REQUIRES driver esp_lvgl_adapter esp_mm
)
