#include "usb_cdc.h"
#include "stm32g431xx.h"
#include <string.h>

/*
 * Bare-metal STM32G431 USB 2.0 FS Device CDC-ACM driver.
 *
 * CRITICAL STM32G4 PMA hardware note:
 * On STM32G4, the 1024-byte Packet Memory Area (PMA) at 0x40006000 is
 * contiguous 16-bit half-word SRAM (access stride = 1 uint16_t per 2 bytes).
 * BTABLE offsets and descriptor addresses are byte offsets inside PMA.
 */

#define PMA_BASE_U16      ((volatile uint16_t *)USB_PMAADDR)

/* Buffer Descriptor Table at PMA offset 0x0000 (3 endpoints * 8 bytes = 24 bytes) */
#define EP0_RX_ADDR       0x0040U
#define EP0_TX_ADDR       0x0080U
#define EP1_OUT_ADDR      0x00C0U
#define EP1_IN_ADDR       0x0100U
#define EP2_IN_ADDR       0x0140U

#define EP0_MPS           64U
#define EP1_MPS           64U
#define EP2_MPS           16U

/* COUNT_RX for 64-byte buffer: BLSIZE=1 (32-byte blocks), NUM_BLOCK=1 => (1+1)*32 = 64 */
#define RX_COUNT_64B      ((uint16_t)((1U << 15) | (1U << 10)))

/* USB Endpoint register pointers */
static inline volatile uint16_t *ep_reg(uint8_t ep)
{
    return &(((volatile uint16_t *)USB_BASE)[ep * 2U]);
}

/* PMA BTABLE entry helpers (byte offset = ep * 8 => uint16 index = ep * 4) */
static inline volatile uint16_t *btable_entry(uint8_t ep)
{
    return &PMA_BASE_U16[ep * 4U];
}

static inline void pma_set_tx(uint8_t ep, uint16_t addr, uint16_t count)
{
    volatile uint16_t *b = btable_entry(ep);
    b[0] = addr;
    b[1] = count;
}

static inline void pma_set_rx(uint8_t ep, uint16_t addr, uint16_t count_reg)
{
    volatile uint16_t *b = btable_entry(ep);
    b[2] = addr;
    b[3] = count_reg;
}

static inline uint16_t pma_get_rx_count(uint8_t ep)
{
    return (uint16_t)(btable_entry(ep)[3] & 0x03FFU);
}

static void pma_write(uint16_t offset, const uint8_t *src, uint16_t len)
{
    uint16_t nwords = (uint16_t)((len + 1U) >> 1);
    volatile uint16_t *dst = &PMA_BASE_U16[offset >> 1];
    for (uint16_t i = 0; i < nwords; i++) {
        uint16_t lo = src[i * 2U];
        uint16_t hi = (uint16_t)((i * 2U + 1U < len) ? src[i * 2U + 1U] : 0U);
        dst[i] = (uint16_t)(lo | (hi << 8));
    }
}

static void pma_read(uint16_t offset, uint8_t *dst, uint16_t len)
{
    uint16_t nwords = (uint16_t)((len + 1U) >> 1);
    volatile uint16_t *src = &PMA_BASE_U16[offset >> 1];
    for (uint16_t i = 0; i < nwords; i++) {
        uint16_t w = src[i];
        dst[i * 2U] = (uint8_t)(w & 0xFFU);
        if (i * 2U + 1U < len) {
            dst[i * 2U + 1U] = (uint8_t)(w >> 8);
        }
    }
}

/* Safely set endpoint TX/RX status bits without corrupting toggle or rc_w0 bits */
static void ep_set_tx_status(uint8_t ep, uint16_t status)
{
    volatile uint16_t *r = ep_reg(ep);
    uint16_t w = (uint16_t)((*r) & (USB_EPREG_MASK | USB_EPTX_STAT));
    w ^= status;
    w |= (uint16_t)(USB_EP_CTR_RX | USB_EP_CTR_TX);
    *r = w;
}

static void ep_set_rx_status(uint8_t ep, uint16_t status)
{
    volatile uint16_t *r = ep_reg(ep);
    uint16_t w = (uint16_t)((*r) & (USB_EPREG_MASK | USB_EPRX_STAT));
    w ^= status;
    w |= (uint16_t)(USB_EP_CTR_RX | USB_EP_CTR_TX);
    *r = w;
}

static void ep_clear_ctr_rx(uint8_t ep)
{
    volatile uint16_t *r = ep_reg(ep);
    uint16_t w = (uint16_t)((*r) & USB_EPREG_MASK);
    w &= (uint16_t)(~USB_EP_CTR_RX);
    w |= USB_EP_CTR_TX;
    *r = w;
}

static void ep_clear_ctr_tx(uint8_t ep)
{
    volatile uint16_t *r = ep_reg(ep);
    uint16_t w = (uint16_t)((*r) & USB_EPREG_MASK);
    w &= (uint16_t)(~USB_EP_CTR_TX);
    w |= USB_EP_CTR_RX;
    *r = w;
}

/* Status codes */
#define STAT_TX_DIS    0x0000U
#define STAT_TX_STALL  0x0010U
#define STAT_TX_NAK    0x0020U
#define STAT_TX_VALID  0x0030U

#define STAT_RX_DIS    0x0000U
#define STAT_RX_STALL  0x1000U
#define STAT_RX_NAK    0x2000U
#define STAT_RX_VALID  0x3000U

/* Ring buffers (power-of-two size) */
#define RX_BUF_SIZE    2048U
#define RX_BUF_MASK    (RX_BUF_SIZE - 1U)
#define TX_BUF_SIZE    4096U
#define TX_BUF_MASK    (TX_BUF_SIZE - 1U)

static volatile uint8_t  s_rx_buf[RX_BUF_SIZE];
static volatile uint32_t s_rx_head = 0U;
static volatile uint32_t s_rx_tail = 0U;

static volatile uint8_t  s_tx_buf[TX_BUF_SIZE];
static volatile uint32_t s_tx_head = 0U;
static volatile uint32_t s_tx_tail = 0U;

static volatile uint8_t  s_tx_busy = 0U;
static volatile uint8_t  s_tx_need_zlp = 0U;
static volatile uint8_t  s_rx_nak_backpressure = 0U;

usb_stats_t g_usb_stats;

/* Control transfer state */
static uint8_t  s_pending_addr = 0U;
static uint8_t  s_set_addr_pending = 0U;
static uint8_t  s_config_val = 0U;
static uint8_t  s_ep0_out_stage = 0U; /* 1 when expecting SET_LINE_CODING 7-byte payload */

static const uint8_t *s_ep0_tx_ptr = NULL;
static uint16_t s_ep0_tx_rem = 0U;
static uint8_t  s_ep0_tx_zlp = 0U;

static uint8_t  s_line_coding[7] = {
    0x00U, 0xC2U, 0x01U, 0x00U, /* 115200 baud */
    0x00U,                      /* 1 stop bit */
    0x00U,                      /* No parity */
    0x08U                       /* 8 data bits */
};

/* USB Descriptors */
static const uint8_t k_dev_desc[18] = {
    18,         /* bLength */
    0x01,       /* bDescriptorType: Device */
    0x00, 0x02, /* bcdUSB: 2.00 */
    0x02,       /* bDeviceClass: CDC */
    0x02,       /* bDeviceSubClass: ACM */
    0x00,       /* bDeviceProtocol */
    EP0_MPS,    /* bMaxPacketSize0: 64 */
    0x83, 0x04, /* idVendor: 0x0483 */
    0x40, 0x57, /* idProduct: 0x5740 */
    0x00, 0x02, /* bcdDevice: 2.00 */
    1,          /* iManufacturer */
    2,          /* iProduct */
    3,          /* iSerialNumber */
    1           /* bNumConfigurations */
};

static const uint8_t k_cfg_desc[67] = {
    /* Configuration Descriptor */
    9, 0x02, 67, 0x00, 2, 1, 0, 0x80, 50, /* bus-powered, 100 mA */

    /* Interface 0: CDC Communication Class (ACM) */
    9, 0x04, 0, 0, 1, 0x02, 0x02, 0x01, 0,

    /* CDC Header Functional Descriptor */
    5, 0x24, 0x00, 0x10, 0x01,
    /* CDC Call Management Functional Descriptor */
    5, 0x24, 0x01, 0x00, 1,
    /* CDC ACM Functional Descriptor */
    4, 0x24, 0x02, 0x02,
    /* CDC Union Functional Descriptor */
    5, 0x24, 0x06, 0, 1,

    /* Endpoint 2 IN: Interrupt notification (16B) */
    7, 0x05, 0x82, 0x03, EP2_MPS, 0x00, 16,

    /* Interface 1: CDC Data Class */
    9, 0x04, 1, 0, 2, 0x0A, 0x00, 0x00, 0,

    /* Endpoint 1 OUT: Bulk (64B) */
    7, 0x05, 0x01, 0x02, EP1_MPS, 0x00, 0,

    /* Endpoint 1 IN: Bulk (64B) */
    7, 0x05, 0x81, 0x02, EP1_MPS, 0x00, 0
};

static const uint8_t k_str_lang[4] = { 4, 0x03, 0x09, 0x04 };
static uint8_t s_str_buf[64];

static const uint8_t *make_str_desc(const char *ascii, uint16_t *out_len)
{
    uint16_t n = 0U;
    while (ascii[n] != '\0' && n < 30U) {
        s_str_buf[2U + n * 2U] = (uint8_t)ascii[n];
        s_str_buf[3U + n * 2U] = 0x00U;
        n++;
    }
    uint16_t total = (uint16_t)(2U + n * 2U);
    s_str_buf[0] = (uint8_t)total;
    s_str_buf[1] = 0x03U;
    *out_len = total;
    return s_str_buf;
}

static const uint8_t *make_serial_desc(uint16_t *out_len)
{
    static const char hex[] = "0123456789ABCDEF";
    char ser[25];
    uint32_t uid[3] = {
        *(volatile const uint32_t *)0x1FFF7590U,
        *(volatile const uint32_t *)0x1FFF7594U,
        *(volatile const uint32_t *)0x1FFF7598U
    };
    int pos = 0;
    for (int w = 0; w < 3; w++) {
        for (int b = 28; b >= 0; b -= 4) {
            ser[pos++] = hex[(uid[w] >> b) & 0x0FU];
        }
    }
    ser[pos] = '\0';
    return make_str_desc(ser, out_len);
}

static void ep0_send_chunk(void)
{
    uint16_t n = (s_ep0_tx_rem > EP0_MPS) ? EP0_MPS : s_ep0_tx_rem;
    if (n > 0U && s_ep0_tx_ptr != NULL) {
        pma_write(EP0_TX_ADDR, s_ep0_tx_ptr, n);
        s_ep0_tx_ptr += n;
        s_ep0_tx_rem = (uint16_t)(s_ep0_tx_rem - n);
    }
    pma_set_tx(0U, EP0_TX_ADDR, n);
    ep_set_tx_status(0U, STAT_TX_VALID);
    if (s_ep0_tx_rem == 0U && n == EP0_MPS && s_ep0_tx_zlp) {
        s_ep0_tx_zlp = 0U; /* keep one ZLP queued */
    } else if (s_ep0_tx_rem == 0U && n < EP0_MPS) {
        s_ep0_tx_zlp = 0U;
    }
}

static void ep0_start_in(const uint8_t *data, uint16_t len, uint16_t wLength)
{
    uint16_t send_len = (len < wLength) ? len : wLength;
    s_ep0_tx_ptr = data;
    s_ep0_tx_rem = send_len;
    s_ep0_tx_zlp = (uint8_t)((send_len > 0U) && (send_len < wLength) && ((send_len % EP0_MPS) == 0U));
    ep0_send_chunk();
}

static void ep0_send_zlp(void)
{
    s_ep0_tx_ptr = NULL;
    s_ep0_tx_rem = 0U;
    s_ep0_tx_zlp = 0U;
    pma_set_tx(0U, EP0_TX_ADDR, 0U);
    ep_set_tx_status(0U, STAT_TX_VALID);
}

static void ep0_stall(void)
{
    s_ep0_tx_ptr = NULL;
    s_ep0_tx_rem = 0U;
    s_ep0_tx_zlp = 0U;
    ep_set_tx_status(0U, STAT_TX_STALL);
    ep_set_rx_status(0U, STAT_RX_STALL);
}

static void usb_reset_endpoints(void)
{
    s_config_val = 0U;
    s_pending_addr = 0U;
    s_set_addr_pending = 0U;
    s_ep0_out_stage = 0U;
    s_ep0_tx_ptr = NULL;
    s_ep0_tx_rem = 0U;
    s_ep0_tx_zlp = 0U;
    s_tx_busy = 0U;
    s_tx_need_zlp = 0U;
    s_tx_head = 0U;
    s_tx_tail = 0U;
    s_rx_nak_backpressure = 0U;
    g_usb_stats.configured = 0U;
    g_usb_stats.dev_addr = 0U;
    g_usb_stats.dtr = 0U;
    g_usb_stats.rts = 0U;

    USB->BTABLE = 0x0000U;

    /* EP0 Control */
    pma_set_tx(0U, EP0_TX_ADDR, 0U);
    pma_set_rx(0U, EP0_RX_ADDR, RX_COUNT_64B);
    *ep_reg(0U) = (uint16_t)(USB_EP_CONTROL | STAT_RX_VALID | STAT_TX_NAK | 0U);

    /* EP1 Bulk OUT (0x01) + Bulk IN (0x81) */
    pma_set_tx(1U, EP1_IN_ADDR, 0U);
    pma_set_rx(1U, EP1_OUT_ADDR, RX_COUNT_64B);
    *ep_reg(1U) = (uint16_t)(USB_EP_BULK | STAT_RX_VALID | STAT_TX_NAK | 1U);

    /* EP2 Interrupt IN (0x82) */
    pma_set_tx(2U, EP2_IN_ADDR, 0U);
    pma_set_rx(2U, 0U, 0U);
    *ep_reg(2U) = (uint16_t)(USB_EP_INTERRUPT | STAT_RX_DIS | STAT_TX_NAK | 2U);

    USB->DADDR = USB_DADDR_EF;
}

static void handle_setup(void)
{
    uint8_t s[8];
    pma_read(EP0_RX_ADDR, s, 8U);
    g_usb_stats.setup_cnt++;

    uint8_t  bmReqType = s[0];
    uint8_t  bRequest  = s[1];
    uint16_t wValue    = (uint16_t)(s[2] | ((uint16_t)s[3] << 8));
    uint16_t wIndex    = (uint16_t)(s[4] | ((uint16_t)s[5] << 8));
    uint16_t wLength   = (uint16_t)(s[6] | ((uint16_t)s[7] << 8));
    (void)wIndex;

    uint8_t type = (uint8_t)(bmReqType & 0x60U);
    s_ep0_out_stage = 0U;

    if (type == 0x00U) {
        /* Standard Request */
        switch (bRequest) {
        case 0x06: /* GET_DESCRIPTOR */
        {
            uint8_t desc_type = (uint8_t)(wValue >> 8);
            uint8_t desc_idx  = (uint8_t)(wValue & 0xFFU);
            if (desc_type == 0x01U) {
                ep0_start_in(k_dev_desc, (uint16_t)sizeof(k_dev_desc), wLength);
            } else if (desc_type == 0x02U) {
                ep0_start_in(k_cfg_desc, (uint16_t)sizeof(k_cfg_desc), wLength);
            } else if (desc_type == 0x03U) {
                uint16_t slen = 0U;
                const uint8_t *sp = NULL;
                if (desc_idx == 0U) {
                    sp = k_str_lang;
                    slen = (uint16_t)sizeof(k_str_lang);
                } else if (desc_idx == 1U) {
                    sp = make_str_desc("ShowLCD", &slen);
                } else if (desc_idx == 2U) {
                    sp = make_str_desc("STM32G431 1Vpp Raw USB", &slen);
                } else if (desc_idx == 3U) {
                    sp = make_serial_desc(&slen);
                }
                if (sp != NULL) {
                    ep0_start_in(sp, slen, wLength);
                } else {
                    ep0_stall();
                }
            } else {
                ep0_stall();
            }
            ep_set_rx_status(0U, STAT_RX_VALID);
            return;
        }
        case 0x05: /* SET_ADDRESS */
            s_pending_addr = (uint8_t)(wValue & 0x7FU);
            s_set_addr_pending = 1U;
            ep0_send_zlp();
            ep_set_rx_status(0U, STAT_RX_VALID);
            return;

        case 0x09: /* SET_CONFIGURATION */
            s_config_val = (uint8_t)(wValue & 0xFFU);
            g_usb_stats.configured = (s_config_val != 0U) ? 1U : 0U;
            if (s_config_val != 0U) {
                s_tx_busy = 0U;
                s_tx_need_zlp = 0U;
                s_rx_nak_backpressure = 0U;
                pma_set_rx(1U, EP1_OUT_ADDR, RX_COUNT_64B);
                ep_set_rx_status(1U, STAT_RX_VALID);
                ep_set_tx_status(1U, STAT_TX_NAK);
            }
            ep0_send_zlp();
            ep_set_rx_status(0U, STAT_RX_VALID);
            return;

        case 0x08: /* GET_CONFIGURATION */
            ep0_start_in(&s_config_val, 1U, wLength);
            ep_set_rx_status(0U, STAT_RX_VALID);
            return;

        case 0x00: /* GET_STATUS */
        {
            static const uint8_t z[2] = { 0, 0 };
            ep0_start_in(z, 2U, wLength);
            ep_set_rx_status(0U, STAT_RX_VALID);
            return;
        }
        case 0x01: /* CLEAR_FEATURE */
        case 0x03: /* SET_FEATURE */
            ep0_send_zlp();
            ep_set_rx_status(0U, STAT_RX_VALID);
            return;

        case 0x0A: /* GET_INTERFACE */
        {
            static const uint8_t z[1] = { 0 };
            ep0_start_in(z, 1U, wLength);
            ep_set_rx_status(0U, STAT_RX_VALID);
            return;
        }
        case 0x0B: /* SET_INTERFACE */
            ep0_send_zlp();
            ep_set_rx_status(0U, STAT_RX_VALID);
            return;

        default:
            ep0_stall();
            return;
        }
    } else if (type == 0x20U) {
        /* CDC Class Request */
        switch (bRequest) {
        case 0x20: /* SET_LINE_CODING (7-byte OUT data stage) */
            s_ep0_out_stage = 1U;
            ep_set_rx_status(0U, STAT_RX_VALID);
            return;

        case 0x21: /* GET_LINE_CODING */
            ep0_start_in(s_line_coding, 7U, wLength);
            ep_set_rx_status(0U, STAT_RX_VALID);
            return;

        case 0x22: /* SET_CONTROL_LINE_STATE */
            g_usb_stats.dtr = (wValue & 0x01U) ? 1U : 0U;
            g_usb_stats.rts = (wValue & 0x02U) ? 1U : 0U;
            ep0_send_zlp();
            ep_set_rx_status(0U, STAT_RX_VALID);
            return;

        case 0x23: /* SEND_BREAK */
            ep0_send_zlp();
            ep_set_rx_status(0U, STAT_RX_VALID);
            return;

        default:
            ep0_stall();
            return;
        }
    }

    ep0_stall();
}

static void ep1_try_kick_tx(void)
{
    if (!g_usb_stats.configured || s_tx_busy) {
        return;
    }
    uint32_t head = s_tx_head;
    uint32_t tail = s_tx_tail;
    uint32_t avail = (head - tail) & TX_BUF_MASK;
    if (avail == 0U) {
        if (s_tx_need_zlp) {
            s_tx_need_zlp = 0U;
            s_tx_busy = 1U;
            pma_set_tx(1U, EP1_IN_ADDR, 0U);
            ep_set_tx_status(1U, STAT_TX_VALID);
        }
        return;
    }

    uint16_t chunk = (avail > EP1_MPS) ? EP1_MPS : (uint16_t)avail;
    uint8_t tmp[EP1_MPS];
    for (uint16_t i = 0; i < chunk; i++) {
        tmp[i] = s_tx_buf[(tail + i) & TX_BUF_MASK];
    }
    s_tx_tail = (tail + chunk) & TX_BUF_MASK;
    g_usb_stats.tx_bytes += chunk;
    s_tx_need_zlp = (uint8_t)((chunk == EP1_MPS) && (s_tx_tail == s_tx_head));
    s_tx_busy = 1U;

    pma_write(EP1_IN_ADDR, tmp, chunk);
    pma_set_tx(1U, EP1_IN_ADDR, chunk);
    ep_set_tx_status(1U, STAT_TX_VALID);
}

static void ep1_read_rx_pma(void)
{
    uint16_t count = pma_get_rx_count(1U);
    if (count > EP1_MPS) {
        count = EP1_MPS;
    }
    uint32_t used = (s_rx_head - s_rx_tail) & RX_BUF_MASK;
    uint32_t free_space = (RX_BUF_SIZE - 1U) - used;
    if (free_space < count) {
        /* Keep EP1 OUT in NAK until main loop drains RX ring */
        s_rx_nak_backpressure = 1U;
        return;
    }

    uint8_t tmp[EP1_MPS];
    pma_read(EP1_OUT_ADDR, tmp, count);
    uint32_t head = s_rx_head;
    for (uint16_t i = 0; i < count; i++) {
        s_rx_buf[(head + i) & RX_BUF_MASK] = tmp[i];
    }
    s_rx_head = (head + count) & RX_BUF_MASK;
    g_usb_stats.rx_bytes += count;

    pma_set_rx(1U, EP1_OUT_ADDR, RX_COUNT_64B);
    ep_set_rx_status(1U, STAT_RX_VALID);
}

void USB_LP_IRQHandler(void)
{
    uint16_t istr = USB->ISTR;
    g_usb_stats.istr_last = istr;

    if (istr & USB_ISTR_RESET) {
        USB->ISTR = (uint16_t)USB_CLR_RESET;
        g_usb_stats.reset_cnt++;
        usb_reset_endpoints();
        return;
    }

    if (istr & USB_ISTR_SOF) {
        USB->ISTR = (uint16_t)USB_CLR_SOF;
        g_usb_stats.sof_cnt++;
    }

    if (istr & USB_ISTR_SUSP) {
        USB->ISTR = (uint16_t)USB_CLR_SUSP;
        g_usb_stats.suspend_cnt++;
        USB->CNTR |= USB_CNTR_FSUSP;
    }

    if (istr & USB_ISTR_WKUP) {
        USB->ISTR = (uint16_t)USB_CLR_WKUP;
        g_usb_stats.wakeup_cnt++;
        USB->CNTR &= (uint16_t)(~USB_CNTR_FSUSP);
    }

    if (istr & USB_ISTR_ERR) {
        USB->ISTR = (uint16_t)USB_CLR_ERR;
        g_usb_stats.err_cnt++;
    }

    if (istr & USB_ISTR_PMAOVR) {
        USB->ISTR = (uint16_t)USB_CLR_PMAOVR;
        g_usb_stats.pmaovr_cnt++;
    }

    while ((USB->ISTR & USB_ISTR_CTR) != 0U) {
        uint16_t c = USB->ISTR;
        uint8_t ep = (uint8_t)(c & USB_ISTR_EP_ID);
        uint16_t epr = *ep_reg(ep);

        if (ep == 0U) {
            if (epr & USB_EP_CTR_RX) {
                ep_clear_ctr_rx(0U);
                if (epr & USB_EP_SETUP) {
                    handle_setup();
                } else if (s_ep0_out_stage) {
                    uint16_t cnt = pma_get_rx_count(0U);
                    if (cnt >= 7U) {
                        pma_read(EP0_RX_ADDR, s_line_coding, 7U);
                        g_usb_stats.line_baud = (uint32_t)s_line_coding[0] |
                                                ((uint32_t)s_line_coding[1] << 8) |
                                                ((uint32_t)s_line_coding[2] << 16) |
                                                ((uint32_t)s_line_coding[3] << 24);
                    }
                    s_ep0_out_stage = 0U;
                    ep0_send_zlp();
                    ep_set_rx_status(0U, STAT_RX_VALID);
                } else {
                    /* Status OUT stage */
                    ep_set_rx_status(0U, STAT_RX_VALID);
                }
            }
            if (*ep_reg(0U) & USB_EP_CTR_TX) {
                ep_clear_ctr_tx(0U);
                if (s_set_addr_pending) {
                    s_set_addr_pending = 0U;
                    USB->DADDR = (uint16_t)(USB_DADDR_EF | s_pending_addr);
                    g_usb_stats.dev_addr = s_pending_addr;
                } else if (s_ep0_tx_rem > 0U || s_ep0_tx_zlp) {
                    ep0_send_chunk();
                }
            }
        } else if (ep == 1U) {
            if (epr & USB_EP_CTR_RX) {
                ep_clear_ctr_rx(1U);
                ep1_read_rx_pma();
            }
            if (*ep_reg(1U) & USB_EP_CTR_TX) {
                ep_clear_ctr_tx(1U);
                s_tx_busy = 0U;
                ep1_try_kick_tx();
            }
        } else {
            if (epr & USB_EP_CTR_RX) ep_clear_ctr_rx(ep);
            if (epr & USB_EP_CTR_TX) ep_clear_ctr_tx(ep);
        }
    }
}

void usb_cdc_init(void)
{
    memset(&g_usb_stats, 0, sizeof(g_usb_stats));
    g_usb_stats.line_baud = 115200U;

    /* Enable USB peripheral clock */
    RCC->APB1ENR1 |= RCC_APB1ENR1_USBEN;
    (void)RCC->APB1ENR1;

    /* Power up USB transceiver: clear PDWN while holding FRES */
    USB->CNTR = USB_CNTR_FRES;
    for (volatile uint32_t i = 0; i < 5000U; i++) {
        __NOP();
    }

    /* Release force reset and clear pending interrupts */
    USB->CNTR = 0U;
    USB->ISTR = 0U;

    /* Reset descriptors/endpoints */
    usb_reset_endpoints();

    /* Enable interrupts: CTR, RESET, SOF, SUSP, WKUP, ERR, PMAOVR */
    USB->CNTR = (uint16_t)(USB_CNTR_CTRM | USB_CNTR_RESETM | USB_CNTR_SOFM |
                           USB_CNTR_SUSPM | USB_CNTR_WKUPM | USB_CNTR_ERRM |
                           USB_CNTR_PMAOVRM);

    /* Priority 3: strictly lower than Priority-2 DMA1_Ch1, I2C2, USART1/3, EXTI */
    NVIC_SetPriority(USB_LP_IRQn, 3U);
    NVIC_EnableIRQ(USB_LP_IRQn);

    /* Attach internal 1.5 kOhm pull-up on D+ (PA12) */
    USB->BCDR |= USB_BCDR_DPPU;
}

void usb_cdc_poll(void)
{
    if (!g_usb_stats.configured) {
        return;
    }

    /* If EP1 OUT was held in NAK due to full RX ring, drain once space opens */
    if (s_rx_nak_backpressure) {
        uint32_t used = (s_rx_head - s_rx_tail) & RX_BUF_MASK;
        uint32_t free_space = (RX_BUF_SIZE - 1U) - used;
        if (free_space >= EP1_MPS) {
            uint32_t primask = __get_PRIMASK();
            __disable_irq();
            s_rx_nak_backpressure = 0U;
            ep1_read_rx_pma();
            if (primask == 0U) {
                __enable_irq();
            }
        }
    }

    if (!s_tx_busy) {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        ep1_try_kick_tx();
        if (primask == 0U) {
            __enable_irq();
        }
    }
}

int usb_cdc_is_configured(void)
{
    return (int)g_usb_stats.configured;
}

uint32_t usb_cdc_rx_available(void)
{
    return (s_rx_head - s_rx_tail) & RX_BUF_MASK;
}

uint32_t usb_cdc_read(uint8_t *buf, uint32_t max_len)
{
    uint32_t n = 0U;
    uint32_t tail = s_rx_tail;
    uint32_t head = s_rx_head;
    while (tail != head && n < max_len) {
        buf[n++] = s_rx_buf[tail];
        tail = (tail + 1U) & RX_BUF_MASK;
    }
    s_rx_tail = tail;
    return n;
}

uint32_t usb_cdc_tx_free(void)
{
    uint32_t used = (s_tx_head - s_tx_tail) & TX_BUF_MASK;
    return (TX_BUF_SIZE - 1U) - used;
}

uint32_t usb_cdc_write(const uint8_t *buf, uint32_t len)
{
    uint32_t free_space = usb_cdc_tx_free();
    uint32_t to_copy = (len < free_space) ? len : free_space;
    uint32_t head = s_tx_head;
    for (uint32_t i = 0; i < to_copy; i++) {
        s_tx_buf[(head + i) & TX_BUF_MASK] = buf[i];
    }
    s_tx_head = (head + to_copy) & TX_BUF_MASK;
    if (to_copy < len) {
        g_usb_stats.tx_drop += (len - to_copy);
    }
    usb_cdc_poll();
    return to_copy;
}
