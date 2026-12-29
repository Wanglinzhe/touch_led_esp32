#ifndef USB_CDC_H
#define USB_CDC_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    volatile uint32_t reset_cnt;
    volatile uint32_t sof_cnt;
    volatile uint32_t suspend_cnt;
    volatile uint32_t wakeup_cnt;
    volatile uint32_t err_cnt;
    volatile uint32_t pmaovr_cnt;
    volatile uint32_t setup_cnt;
    volatile uint32_t configured;
    volatile uint32_t rx_bytes;
    volatile uint32_t tx_bytes;
    volatile uint32_t rx_drop;
    volatile uint32_t tx_drop;
    volatile uint32_t dtr;
    volatile uint32_t rts;
    volatile uint32_t dev_addr;
    volatile uint32_t istr_last;
    volatile uint32_t line_baud;
} usb_stats_t;

extern usb_stats_t g_usb_stats;

void usb_cdc_init(void);
void usb_cdc_poll(void);
int  usb_cdc_is_configured(void);

uint32_t usb_cdc_rx_available(void);
uint32_t usb_cdc_read(uint8_t *buf, uint32_t max_len);

uint32_t usb_cdc_tx_free(void);
uint32_t usb_cdc_write(const uint8_t *buf, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* USB_CDC_H */
