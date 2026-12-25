/*
 * STM32G431CBT6 Driverless USB 2.0 FS CDC Bootloader (16 KB: 0x08000000-0x08003FFF).
 *
 * Pure bare-metal C99 (zero HAL dependency) reusing port/usb_cdc.c and
 * app/ks_ota_protocol.h. Strictly forbids erasing/programming pages 0..7.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "stm32g431xx.h"
#include "ks_ota_protocol.h"
#include "usb_cdc.h"

#if defined(__ARMCC_VERSION)
__asm(".global __use_no_semihosting");
void _sys_exit(int x)
{
    (void)x;
    __disable_irq();
    while (1) {
    }
}
void _ttywrch(int ch)
{
    (void)ch;
}
#endif

#define BL_FW_VERSION       0x01U
#define FLASH_KEY1_VAL      0x45670123U
#define FLASH_KEY2_VAL      0xCDEF89ABU
#define FLASH_SR_ERR_MASK   (FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | \
                             FLASH_SR_PGAERR | FLASH_SR_SIZERR | FLASH_SR_PGSERR | \
                             FLASH_SR_MISERR | FLASH_SR_FASTERR | FLASH_SR_RDERR | \
                             FLASH_SR_OPTVERR)

volatile uint32_t g_bl_ms = 0U;

void SysTick_Handler(void)
{
    g_bl_ms++;
}

void NMI_Handler(void)        { __disable_irq(); while (1) {} }
void HardFault_Handler(void)  { __disable_irq(); while (1) {} }
void MemManage_Handler(void)  { __disable_irq(); while (1) {} }
void BusFault_Handler(void)   { __disable_irq(); while (1) {} }
void UsageFault_Handler(void) { __disable_irq(); while (1) {} }

static void delay_ms(uint32_t ms)
{
    const uint32_t start = g_bl_ms;
    while ((uint32_t)(g_bl_ms - start) < ms) {
        usb_cdc_poll();
    }
}

static void force_head_power_off(void)
{
    /* Drive DB15 5V switch enables LOW immediately: PB4=J1, PB5=J2, PA2=J3 */
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
    (void)RCC->AHB2ENR;

    GPIOB->BSRR = (1U << (4U + 16U)) | (1U << (5U + 16U));
    GPIOA->BSRR = (1U << (2U + 16U));

    GPIOB->MODER = (GPIOB->MODER & ~((3U << (4U * 2U)) | (3U << (5U * 2U)))) |
                   ((1U << (4U * 2U)) | (1U << (5U * 2U)));
    GPIOA->MODER = (GPIOA->MODER & ~(3U << (2U * 2U))) | (1U << (2U * 2U));
}

static void bkp_enable(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;
    PWR->CR1 |= PWR_CR1_DBP;
    while ((PWR->CR1 & PWR_CR1_DBP) == 0U) {
    }
    RCC->APB1ENR1 |= RCC_APB1ENR1_RTCAPBEN;
    (void)RCC->APB1ENR1;
}

static bool bl_is_app_valid(void)
{
    const ks_app_meta_t *m = (const ks_app_meta_t *)KS_META_BASE;
    if (m->magic != KS_META_MAGIC) {
        return false;
    }
    if ((m->app_size == 0U) || (m->app_size > KS_APP_MAX_SIZE)) {
        return false;
    }
    if (ks_crc32((const uint8_t *)m, 28U) != m->meta_crc32) {
        return false;
    }
    const uint32_t sp = *(const uint32_t *)KS_APP_BASE;
    const uint32_t reset = *(const uint32_t *)(KS_APP_BASE + 4U);
    if ((sp < 0x20000200U) || (sp > 0x20008000U)) {
        return false;
    }
    if ((reset & 1U) == 0U) {
        return false;
    }
    const uint32_t reset_addr = reset & ~1U;
    if ((reset_addr < KS_APP_BASE) || (reset_addr >= (KS_APP_BASE + KS_APP_MAX_SIZE))) {
        return false;
    }
    return ks_crc32((const uint8_t *)KS_APP_BASE, m->app_size) == m->app_crc32;
}

static void bl_jump_to_app(void)
{
    const uint32_t app_sp = *(const uint32_t *)KS_APP_BASE;
    const uint32_t app_reset = *(const uint32_t *)(KS_APP_BASE + 4U);
    typedef void (*app_entry_t)(void);

    __disable_irq();
    SysTick->CTRL = 0U;
    SysTick->LOAD = 0U;
    SysTick->VAL = 0U;
    SCB->VTOR = KS_APP_BASE;
    __DSB();
    __ISB();
    __set_MSP(app_sp);
    ((app_entry_t)app_reset)();
    while (1) {
    }
}

/* ---------------------------------------------------------------------------
 * Bare-metal STM32G431 Flash driver (strictly restricted to pages 8..63)
 * ------------------------------------------------------------------------ */
static void flash_clear_errors(void)
{
    FLASH->SR = FLASH_SR_ERR_MASK | FLASH_SR_EOP;
}

static bool flash_wait_idle(void)
{
    uint32_t guard = 2000000U;
    while (((FLASH->SR & FLASH_SR_BSY) != 0U) && (guard > 0U)) {
        guard--;
    }
    return guard > 0U;
}

static bool flash_unlock(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) == 0U) {
        return true;
    }
    FLASH->KEYR = FLASH_KEY1_VAL;
    FLASH->KEYR = FLASH_KEY2_VAL;
    return (FLASH->CR & FLASH_CR_LOCK) == 0U;
}

static void flash_lock(void)
{
    FLASH->CR |= FLASH_CR_LOCK;
}

static void flash_flush_cache(void)
{
    const uint32_t acr = FLASH->ACR;
    FLASH->ACR = acr & ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN);
    FLASH->ACR = (acr & ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN)) | FLASH_ACR_ICRST | FLASH_ACR_DCRST;
    FLASH->ACR = (acr & ~(FLASH_ACR_ICRST | FLASH_ACR_DCRST)) | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    __DSB();
    __ISB();
}

static bool flash_erase_page(uint32_t page)
{
    if ((page < KS_APP_FIRST_PAGE) || (page > KS_META_PAGE)) {
        return false;
    }
    if (!flash_wait_idle()) {
        return false;
    }
    flash_clear_errors();
    uint32_t cr = FLASH->CR & ~(FLASH_CR_PNB_Msk | FLASH_CR_PG | FLASH_CR_MER1 | FLASH_CR_STRT);
    cr |= FLASH_CR_PER | (page << FLASH_CR_PNB_Pos);
    FLASH->CR = cr;
    FLASH->CR = cr | FLASH_CR_STRT;
    const bool ok = flash_wait_idle() && ((FLASH->SR & FLASH_SR_ERR_MASK) == 0U);
    FLASH->CR &= ~(FLASH_CR_PER | FLASH_CR_PNB_Msk);
    flash_clear_errors();
    return ok;
}

static bool flash_program_dw(uint32_t addr, uint64_t dw)
{
    if ((addr < KS_APP_BASE) || (addr > (KS_FLASH_END - 8U)) || ((addr & 7U) != 0U)) {
        return false;
    }
    if (!flash_wait_idle()) {
        return false;
    }
    flash_clear_errors();
    FLASH->CR |= FLASH_CR_PG;
    *(volatile uint32_t *)addr = (uint32_t)(dw & 0xFFFFFFFFULL);
    *(volatile uint32_t *)(addr + 4U) = (uint32_t)(dw >> 32U);
    __DSB();
    const bool ok = flash_wait_idle() && ((FLASH->SR & FLASH_SR_ERR_MASK) == 0U);
    FLASH->CR &= ~FLASH_CR_PG;
    flash_clear_errors();
    if (!ok) {
        return false;
    }
    return (*(volatile uint64_t *)addr) == dw;
}

/* ---------------------------------------------------------------------------
 * USB 2.0 FS CDC init (uses default 16 MHz HSI SYSCLK + HSI48/CRS for USB)
 * ------------------------------------------------------------------------ */
static void bl_usb_init(void)
{
    RCC->CRRCR |= RCC_CRRCR_HSI48ON;
    uint32_t wait = 100000U;
    while (((RCC->CRRCR & RCC_CRRCR_HSI48RDY) == 0U) && (wait > 0U)) {
        wait--;
    }
    if ((RCC->CRRCR & RCC_CRRCR_HSI48RDY) == 0U) {
        return;
    }
    /* CLK48SEL = 00 -> HSI48 */
    RCC->CCIPR &= ~RCC_CCIPR_CLK48SEL_Msk;
    /* Enable CRS auto-trim locked to USB SOF */
    RCC->APB1ENR1 |= RCC_APB1ENR1_CRSEN;
    (void)RCC->APB1ENR1;
    CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;
    usb_cdc_init();
}

static void bl_reboot_usb(void)
{
    delay_ms(80U);
    USB->BCDR &= ~USB_BCDR_DPPU;
    delay_ms(25U);
    NVIC_SystemReset();
}

/* ---------------------------------------------------------------------------
 * Binary protocol parser & Flash update state machine
 * ------------------------------------------------------------------------ */
static uint8_t  s_rx_payload[KS_OTA_MAX_PAYLOAD];
static uint8_t  s_tx_buf[64];

static bool     s_ota_active = false;
static uint32_t s_ota_size = 0U;
static uint32_t s_ota_expected_crc = 0U;
static uint32_t s_ota_fw_ver = 0U;
static uint32_t s_ota_next_off = 0U;

static void send_resp(uint8_t cmd, uint16_t seq, const uint8_t *payload, uint16_t len)
{
    if ((uint32_t)len + 11U > sizeof(s_tx_buf)) {
        return;
    }
    s_tx_buf[0] = KS_OTA_SYNC0;
    s_tx_buf[1] = KS_OTA_SYNC1;
    s_tx_buf[2] = (uint8_t)(cmd | KS_OTA_RESP_FLAG);
    ks_wr_u16_le(&s_tx_buf[3], seq);
    ks_wr_u16_le(&s_tx_buf[5], len);
    if (len > 0U) {
        memcpy(&s_tx_buf[7], payload, len);
    }
    const uint32_t crc = ks_crc32(&s_tx_buf[2], (size_t)len + 5U);
    ks_wr_u32_le(&s_tx_buf[7U + len], crc);

    const uint32_t total = (uint32_t)len + 11U;
    uint32_t sent = 0U;
    const uint32_t deadline = g_bl_ms + 250U;
    while ((sent < total) && ((int32_t)(g_bl_ms - deadline) < 0)) {
        sent += usb_cdc_write(&s_tx_buf[sent], total - sent);
        usb_cdc_poll();
    }
}

static void send_status(uint8_t cmd, uint16_t seq, uint8_t st)
{
    send_resp(cmd, seq, &st, 1U);
}

static void handle_frame(uint8_t cmd, uint16_t seq, const uint8_t *payload, uint16_t len)
{
    switch (cmd) {
    case KS_CMD_PING: {
        uint8_t resp[9];
        resp[0] = KS_ST_OK;
        resp[1] = KS_MODE_BOOTLOADER;
        resp[2] = BL_FW_VERSION;
        resp[3] = 0U; /* esp_online N/A in BL */
        resp[4] = 0U; /* esp_fw_ver N/A in BL */
        ks_wr_u16_le(&resp[5], KS_OTA_MAX_CHUNK);
        ks_wr_u16_le(&resp[7], (uint16_t)(KS_APP_MAX_SIZE / 1024U));
        send_resp(cmd, seq, resp, sizeof(resp));
        break;
    }

    case KS_CMD_STM_ENTER_BL:
        send_status(cmd, seq, KS_ST_OK);
        break;

    case KS_CMD_STM_BEGIN: {
        if (len != 12U) {
            send_status(cmd, seq, KS_ST_ERR_PARAM);
            break;
        }
        const uint32_t app_size = ks_rd_u32_le(&payload[0]);
        const uint32_t app_crc = ks_rd_u32_le(&payload[4]);
        const uint32_t fw_ver = ks_rd_u32_le(&payload[8]);
        if ((app_size == 0U) || (app_size > KS_APP_MAX_SIZE)) {
            send_status(cmd, seq, KS_ST_ERR_PARAM);
            break;
        }
        if (!flash_unlock()) {
            send_status(cmd, seq, KS_ST_ERR_FLASH);
            break;
        }
        /* Invalidate metadata page FIRST so power loss always stays in BL */
        bool ok = flash_erase_page(KS_META_PAGE);
        const uint32_t npages = (app_size + KS_FLASH_PAGE_SIZE - 1U) / KS_FLASH_PAGE_SIZE;
        for (uint32_t p = 0U; ok && (p < npages); ++p) {
            ok = flash_erase_page(KS_APP_FIRST_PAGE + p);
        }
        flash_flush_cache();
        flash_lock();

        if (!ok) {
            s_ota_active = false;
            send_status(cmd, seq, KS_ST_ERR_FLASH);
            break;
        }
        s_ota_active = true;
        s_ota_size = app_size;
        s_ota_expected_crc = app_crc;
        s_ota_fw_ver = fw_ver;
        s_ota_next_off = 0U;
        send_status(cmd, seq, KS_ST_OK);
        break;
    }

    case KS_CMD_STM_WRITE: {
        if (!s_ota_active) {
            send_status(cmd, seq, KS_ST_ERR_STATE);
            break;
        }
        if (len <= 4U) {
            send_status(cmd, seq, KS_ST_ERR_PARAM);
            break;
        }
        const uint32_t off = ks_rd_u32_le(&payload[0]);
        const uint32_t data_len = (uint32_t)(len - 4U);
        if ((data_len > KS_OTA_MAX_CHUNK) || ((off & 7U) != 0U) ||
            (off != s_ota_next_off) || ((off + data_len) > s_ota_size)) {
            send_status(cmd, seq, KS_ST_ERR_PARAM);
            break;
        }
        if (((off + data_len) < s_ota_size) && ((data_len & 7U) != 0U)) {
            send_status(cmd, seq, KS_ST_ERR_PARAM);
            break;
        }
        if (!flash_unlock()) {
            send_status(cmd, seq, KS_ST_ERR_FLASH);
            break;
        }
        bool ok = true;
        const uint8_t *src = &payload[4];
        for (uint32_t i = 0U; ok && (i < data_len); i += 8U) {
            uint8_t chunk[8];
            memset(chunk, 0xFF, sizeof(chunk));
            const uint32_t rem = data_len - i;
            const uint32_t cp = (rem < 8U) ? rem : 8U;
            memcpy(chunk, &src[i], cp);
            uint64_t dw = 0ULL;
            memcpy(&dw, chunk, sizeof(dw));
            ok = flash_program_dw(KS_APP_BASE + off + i, dw);
        }
        flash_lock();

        if (!ok) {
            send_status(cmd, seq, KS_ST_ERR_FLASH);
            break;
        }
        s_ota_next_off = off + data_len;
        uint8_t resp[5];
        resp[0] = KS_ST_OK;
        ks_wr_u32_le(&resp[1], s_ota_next_off);
        send_resp(cmd, seq, resp, sizeof(resp));
        break;
    }

    case KS_CMD_STM_COMMIT: {
        if (!s_ota_active || (s_ota_next_off != s_ota_size)) {
            send_status(cmd, seq, KS_ST_ERR_STATE);
            break;
        }
        flash_flush_cache();
        const uint32_t calc_crc = ks_crc32((const uint8_t *)KS_APP_BASE, s_ota_size);
        if (calc_crc != s_ota_expected_crc) {
            uint8_t resp[5];
            resp[0] = KS_ST_ERR_VERIFY;
            ks_wr_u32_le(&resp[1], calc_crc);
            send_resp(cmd, seq, resp, sizeof(resp));
            break;
        }
        ks_app_meta_t meta;
        meta.magic = KS_META_MAGIC;
        meta.app_size = s_ota_size;
        meta.app_crc32 = calc_crc;
        meta.fw_ver = s_ota_fw_ver;
        meta.build_tag = 0U;
        meta.reserved0 = 0xFFFFFFFFU;
        meta.reserved1 = 0xFFFFFFFFU;
        meta.meta_crc32 = ks_crc32((const uint8_t *)&meta, 28U);

        bool ok = flash_unlock();
        if (ok) {
            ok = flash_erase_page(KS_META_PAGE);
            const uint8_t *mp = (const uint8_t *)&meta;
            for (uint32_t i = 0U; ok && (i < sizeof(meta)); i += 8U) {
                uint64_t dw = 0ULL;
                memcpy(&dw, &mp[i], sizeof(dw));
                ok = flash_program_dw(KS_META_BASE + i, dw);
            }
            flash_flush_cache();
            flash_lock();
        }
        s_ota_active = false;
        if (!ok) {
            send_status(cmd, seq, KS_ST_ERR_FLASH);
            break;
        }
        uint8_t resp[5];
        resp[0] = KS_ST_OK;
        ks_wr_u32_le(&resp[1], calc_crc);
        send_resp(cmd, seq, resp, sizeof(resp));
        bl_reboot_usb();
        break;
    }

    case KS_CMD_STM_REBOOT:
        send_status(cmd, seq, KS_ST_OK);
        bl_reboot_usb();
        break;

    default:
        send_status(cmd, seq, KS_ST_ERR_UNSUP);
        break;
    }
}

typedef enum {
    PST_SYNC0 = 0,
    PST_SYNC1,
    PST_HDR,
    PST_PAYLOAD,
    PST_CRC
} parse_state_t;

int main(void)
{
    force_head_power_off();
    bkp_enable();

    if ((TAMP->BKP0R != KS_BKP_BOOT_MAGIC) && bl_is_app_valid()) {
        bl_jump_to_app();
    }
    TAMP->BKP0R = 0U;

    /* Default 16 MHz HSI clock: 1 ms SysTick */
    SysTick_Config(16000U);
    bl_usb_init();

    parse_state_t pst = PST_SYNC0;
    uint8_t hdr[5];
    uint8_t crc_buf[4];
    uint16_t idx = 0U;
    uint8_t cmd = 0U;
    uint16_t seq = 0U;
    uint16_t plen = 0U;
    uint32_t last_rx_ms = 0U;

    while (1) {
        usb_cdc_poll();

        if ((pst != PST_SYNC0) && ((uint32_t)(g_bl_ms - last_rx_ms) > 1000U)) {
            pst = PST_SYNC0;
        }

        uint8_t rx[64];
        const uint32_t n = usb_cdc_read(rx, sizeof(rx));
        for (uint32_t i = 0U; i < n; ++i) {
            const uint8_t b = rx[i];
            last_rx_ms = g_bl_ms;
            switch (pst) {
            case PST_SYNC0:
                if (b == KS_OTA_SYNC0) {
                    pst = PST_SYNC1;
                }
                break;
            case PST_SYNC1:
                if (b == KS_OTA_SYNC1) {
                    pst = PST_HDR;
                    idx = 0U;
                } else if (b != KS_OTA_SYNC0) {
                    pst = PST_SYNC0;
                }
                break;
            case PST_HDR:
                hdr[idx++] = b;
                if (idx >= sizeof(hdr)) {
                    cmd = hdr[0];
                    seq = ks_rd_u16_le(&hdr[1]);
                    plen = ks_rd_u16_le(&hdr[3]);
                    if (plen > KS_OTA_MAX_PAYLOAD) {
                        pst = PST_SYNC0;
                    } else if (plen == 0U) {
                        pst = PST_CRC;
                        idx = 0U;
                    } else {
                        pst = PST_PAYLOAD;
                        idx = 0U;
                    }
                }
                break;
            case PST_PAYLOAD:
                s_rx_payload[idx++] = b;
                if (idx >= plen) {
                    pst = PST_CRC;
                    idx = 0U;
                }
                break;
            case PST_CRC:
                crc_buf[idx++] = b;
                if (idx >= sizeof(crc_buf)) {
                    uint32_t crc = ks_crc32_update(0xFFFFFFFFU, hdr, sizeof(hdr));
                    if (plen > 0U) {
                        crc = ks_crc32_update(crc, s_rx_payload, plen);
                    }
                    crc = ~crc;
                    const uint32_t got = ks_rd_u32_le(crc_buf);
                    pst = PST_SYNC0;
                    if (crc == got) {
                        handle_frame(cmd, seq, s_rx_payload, plen);
                    } else {
                        send_status(cmd, seq, KS_ST_ERR_CRC);
                    }
                }
                break;
            }
        }
    }
}
