/* PC unit tests for the STM32G431 v6 lower-board core. */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "lower_fw.h"

/* Hook spy state */
static bool s_run;
static uint16_t s_rate;
static bool s_drdy;
static uint16_t s_dac_sin, s_dac_cos;
static int s_dac_writes;
static uint8_t s_head_pwr;
static bool s_j3_p, s_j3_q, s_j3_z;
static uint8_t s_enc_ctrl;
static bool s_enc_cleared;
static bool s_uart_port_j1;
static uint8_t s_uart_tx[64];
static size_t s_uart_tx_len;
static int s_uart_tx_calls;

static void hook_apply(void *ctx, bool run, uint16_t rate_div)
{
    (void)ctx;
    s_run = run;
    s_rate = rate_div;
}
static void hook_drdy(void *ctx, bool asserted) { (void)ctx; s_drdy = asserted; }
static void hook_dac(void *ctx, uint16_t ds, uint16_t dc)
{
    (void)ctx;
    s_dac_sin = ds;
    s_dac_cos = dc;
    s_dac_writes++;
}
static void hook_head_pwr(void *ctx, uint8_t mask) { (void)ctx; s_head_pwr = mask; }
static void hook_j3_pq(void *ctx, bool p, bool q) { (void)ctx; s_j3_p = p; s_j3_q = q; }
static void hook_j3_z(void *ctx, bool z) { (void)ctx; s_j3_z = z; }
static void hook_enc(void *ctx, uint8_t ctrl, bool clr)
{
    (void)ctx;
    s_enc_ctrl = ctrl;
    s_enc_cleared = clr;
}
static void hook_uart(void *ctx, bool port_j1, const uint8_t *data, size_t len)
{
    (void)ctx;
    s_uart_port_j1 = port_j1;
    s_uart_tx_len = len < sizeof(s_uart_tx) ? len : sizeof(s_uart_tx);
    memcpy(s_uart_tx, data, s_uart_tx_len);
    s_uart_tx_calls++;
}

static lower_fw_t s_fw;

static void i2c_write(const uint8_t *bytes, unsigned n)
{
    for (unsigned i = 0; i < n; ++i)
    {
        lower_fw_i2c_rx_byte(&s_fw, i, bytes[i]);
    }
    lower_fw_i2c_commit(&s_fw);
}

static size_t i2c_read(uint8_t reg, const uint8_t **data)
{
    lower_fw_i2c_rx_byte(&s_fw, 0, reg);
    return lower_fw_i2c_prepare_read(&s_fw, data);
}

/* Minimal XTEA encoder matching main/adc_debug_protocol.c to craft real STC responses */
static void xtea_enc(uint32_t v[2])
{
    static const uint32_t key[4] = {0x13579BDFU, 0x2468ACE0U, 0x0F1E2D3CU, 0x4B5A6978U};
    uint32_t v0 = v[0], v1 = v[1], sum = 0;
    for (unsigned i = 0; i < 32U; ++i)
    {
        v0 += (((v1 << 4) ^ (v1 >> 5)) + v1) ^ (sum + key[sum & 3U]);
        sum += 0x9E3779B9U;
        v1 += (((v0 << 4) ^ (v0 >> 5)) + v0) ^ (sum + key[(sum >> 11) & 3U]);
    }
    v[0] = v0;
    v[1] = v1;
}

static size_t build_stc_response(uint8_t seq, uint16_t sample_id,
                                 uint16_t a11, uint16_t a10, uint16_t a9, uint16_t a8,
                                 uint8_t out[24])
{
    uint8_t plain[16] = {
        ADC_DEBUG_STATUS_OK, ADC_DEBUG_CMD_GET_ADC_ONCE,
        (uint8_t)(sample_id >> 8), (uint8_t)sample_id,
        (uint8_t)(a11 >> 8), (uint8_t)a11,
        (uint8_t)(a10 >> 8), (uint8_t)a10,
        (uint8_t)(a9 >> 8),  (uint8_t)a9,
        (uint8_t)(a8 >> 8),  (uint8_t)a8,
        0, 0, 0, 0
    };
    out[0] = ADC_DEBUG_SYNC0;
    out[1] = ADC_DEBUG_SYNC1;
    out[2] = ADC_DEBUG_VERSION;
    out[3] = ADC_DEBUG_TYPE_RESPONSE;
    out[4] = seq;
    out[5] = 16;
    for (unsigned b = 0; b < 2; ++b)
    {
        uint32_t w[2];
        memcpy(w, &plain[b * 8], 8);
        xtea_enc(w);
        memcpy(&out[6 + b * 8], w, 8);
    }
    {
        const uint16_t crc = lower_crc16(&out[2], 20);
        out[22] = (uint8_t)(crc >> 8);
        out[23] = (uint8_t)crc;
    }
    return 24;
}

static void test_heydemann_cal(void)
{
    lower_cal_params_t cal = {
        .offset_sin = 100,
        .offset_cos = -50,
        .gain_sin_q14 = 16384,       /* 1.0 */
        .gain_cos_q14 = 32768 - 1,   /* ~2.0 */
        .phase_k_q14 = 1638,         /* ~0.1 */
        .dac_scale_q14 = 4096,       /* 1/4: 8192 -> 2048 */
    };
    int16_t cs = 0, cc = 0;
    uint16_t ds = 0, dc = 0;

    lower_cal_apply(&cal, 1100, 450, &cs, &cc, &ds, &dc);
    /* ds = 1000 -> cs = 1000; dc = 500 -> 1000 + 0.1*1000 = 1100 */
    assert(cs == 1000);
    assert(cc >= 1099 && cc <= 1101);
    assert(ds == 2048 + 250);
    assert(dc == 2048 + 275);

    /* Saturation check */
    lower_cal_apply(&cal, 20000, -20000, &cs, &cc, &ds, &dc);
    assert(ds == 4095);
    assert(dc == 0);
}

static void test_adc_cal_dac_and_encoder(void)
{
    const lower_fw_hooks_t hooks = {
        hook_apply, hook_drdy, hook_dac, hook_head_pwr,
        hook_j3_pq, hook_j3_z, hook_enc, hook_uart, NULL
    };
    const uint8_t *d;

    lower_fw_init(&s_fw, &hooks);
    assert(s_head_pwr == LOWER_HEAD_PWR_ALL);
    assert(s_rate == LOWER_FW_RATE_DIV_DEFAULT);

    /* Write custom cal params over I2C */
    {
        lower_cal_params_t cal = {10, -20, 16384, 16384, 0, 4096};
        lower_cal_params_t rb;
        uint8_t msg[1 + LOWER_CAL_PARAMS_LEN];
        msg[0] = LOWER_REG_CAL_PARAMS;
        assert(lower_encode_cal_params(&cal, &msg[1], LOWER_CAL_PARAMS_LEN) == LOWER_CAL_PARAMS_LEN);
        i2c_write(msg, sizeof(msg));
        (void)i2c_read(LOWER_REG_CAL_PARAMS, &d);
        assert(lower_parse_cal_params(d, LOWER_CAL_PARAMS_LEN, &rb) == LOWER_PARSE_OK);
        assert(rb.offset_sin == 10 && rb.offset_cos == -20);
    }

    /* Switch FIFO source to calibrated ADC, avg=2 (4 samples), DRDY_TH=1, RUN=1 */
    {
        const uint8_t cfg1[] = {LOWER_REG_AVG_LOG2, 2, 1};
        const uint8_t src[] = {LOWER_REG_SRC_SEL, LOWER_SRC_J1_ADC_CAL};
        const uint8_t run[] = {LOWER_REG_CTRL, LOWER_CTRL_RUN};
        i2c_write(cfg1, sizeof(cfg1));
        i2c_write(src, sizeof(src));
        i2c_write(run, sizeof(run));
    }

    s_dac_writes = 0;
    for (int i = 0; i < 4; ++i)
    {
        lower_fw_push_adc(&s_fw, 410, -420, 0x00123456 + i);
    }
    /* DAC written on every conversion (4 times), calibrated: sin=400, cos=-400 */
    assert(s_dac_writes == 4);
    assert(s_dac_sin == 2048 + 100);
    assert(s_dac_cos == 2048 - 100);
    assert(s_drdy);

    /* Check FIFO record carries calibrated SIN/COS and latched 32-bit J2 count */
    {
        const uint8_t req[] = {LOWER_REG_FIFO_DATA, 2};
        lower_sample_t rec[2];
        unsigned cnt = 0;
        uint32_t seq_s = 0;
        lower_fw_i2c_rx_byte(&s_fw, 0, req[0]);
        lower_fw_i2c_rx_byte(&s_fw, 1, req[1]);
        (void)lower_fw_i2c_prepare_read(&s_fw, &d);
        assert(lower_parse_fifo_burst(d, LOWER_FIFO_BURST_LEN(2), 2, rec, &cnt, &seq_s) == LOWER_PARSE_OK);
        assert(cnt == 1);
        assert(rec[0].ch[0] == 400 && rec[0].ch[1] == -400);
        assert((uint16_t)rec[0].ch[2] == 0x3459U && (uint16_t)rec[0].ch[3] == 0x0012U);
    }
}

static void test_zero_and_limits_forwarding(void)
{
    const uint8_t *d;
    lower_encoder_t enc;

    /* Default OUT_CFG: Z from J1, P/Q from J1 */
    lower_fw_on_j1_zero(&s_fw, true);
    assert(s_j3_z);
    assert(lower_fw_status(&s_fw) & LOWER_STATUS_ZERO_EVENT);
    lower_fw_on_j1_zero(&s_fw, false);
    assert(!s_j3_z);

    /* Reading ENCODER clears ZERO_EVENT flag */
    (void)i2c_read(LOWER_REG_ENCODER, &d);
    assert(lower_parse_encoder(d, LOWER_ENCODER_LEN, &enc) == LOWER_PARSE_OK);
    assert(enc.j1_z_count == 1);
    assert(!(lower_fw_status(&s_fw) & LOWER_STATUS_ZERO_EVENT));

    /* Switch Z source to J2 and P/Q source to J1|J2 */
    {
        const uint8_t out_cfg[] = {
            LOWER_REG_OUT_CFG,
            LOWER_OUT_CFG_DAC_EN | LOWER_OUT_CFG_Z_FROM_J2 | (2U << LOWER_OUT_CFG_PQ_SHIFT)
        };
        i2c_write(out_cfg, sizeof(out_cfg));
    }
    lower_fw_on_j2_zero(&s_fw, -777, true);
    assert(s_j3_z);
    (void)i2c_read(LOWER_REG_ENCODER, &d);
    assert(lower_parse_encoder(d, LOWER_ENCODER_LEN, &enc) == LOWER_PARSE_OK);
    assert(enc.j2_index_pos == -777 && enc.j2_index_count == 1);

    lower_fw_set_io_status(&s_fw, LOWER_IO_J2_P | LOWER_IO_J1_Q);
    assert(s_j3_p && s_j3_q);
    assert(lower_fw_status(&s_fw) & LOWER_STATUS_LIMIT_ACTIVE);
    lower_fw_set_io_status(&s_fw, 0);
    assert(!s_j3_p && !s_j3_q);
}

static void test_stc_host_and_tunnel(void)
{
    const uint8_t *d;
    uint8_t resp[24];

    /* Switch to J2 STC polling */
    {
        const uint8_t src[] = {LOWER_REG_SRC_SEL, LOWER_SRC_J2_STC};
        const uint8_t clr[] = {LOWER_REG_CTRL, LOWER_CTRL_RUN | LOWER_CTRL_FIFO_CLEAR};
        i2c_write(src, sizeof(src));
        i2c_write(clr, sizeof(clr));
    }

    s_uart_tx_calls = 0;
    lower_fw_stc_tick(&s_fw, 10);
    assert(s_uart_tx_calls == 1 && !s_uart_port_j1);
    assert(s_uart_tx_len == 16 && s_uart_tx[0] == ADC_DEBUG_SYNC0);

    /* Feed encrypted STC response with matching sequence */
    build_stc_response(s_uart_tx[4], 55, 2500, 1500, 2200, 1800, resp);
    for (unsigned i = 0; i < sizeof(resp); ++i)
    {
        lower_fw_stc_rx_byte(&s_fw, false, resp[i]);
    }
    assert(lower_fw_fifo_count(&s_fw) == 1);
    {
        lower_sample_t latest;
        (void)i2c_read(LOWER_REG_LATEST, &d);
        assert(lower_parse_latest(d, LOWER_LATEST_LEN, &latest) == LOWER_PARSE_OK);
        assert(latest.ch[0] == 2500 && latest.ch[1] == 1500 &&
               latest.ch[2] == 2200 && latest.ch[3] == 1800);
    }
    {
        lower_ser_stats_t st;
        (void)i2c_read(LOWER_REG_SER_STATS, &d);
        assert(lower_parse_ser_stats(d, LOWER_SER_STATS_LEN, &st) == LOWER_PARSE_OK);
        assert(st.ok_count == 1 && st.timeout_count == 0);
    }

    /* Tunnel mode: forward arbitrary request to J1 and read response back */
    {
        const uint8_t scfg[] = {LOWER_REG_SER_CFG, LOWER_SER_CFG_TUNNEL_J1};
        const uint8_t tmode[] = {LOWER_REG_CTRL, LOWER_CTRL_TUNNEL};
        const uint8_t ttx[] = {LOWER_REG_TUNNEL_TX, 0xA5, 0x5A, 0x01, 0x10};
        i2c_write(scfg, sizeof(scfg));
        i2c_write(tmode, sizeof(tmode));
        s_uart_tx_calls = 0;
        i2c_write(ttx, sizeof(ttx));
        lower_fw_stc_tick(&s_fw, 20);
        assert(s_uart_tx_calls == 1 && s_uart_port_j1 && s_uart_tx_len == 4);
        lower_fw_stc_rx_byte(&s_fw, true, 0xDE);
        lower_fw_stc_rx_byte(&s_fw, true, 0xAD);
        (void)i2c_read(LOWER_REG_TUNNEL_RX, &d);
        assert(d[0] == 2 && d[1] == 0xDE && d[2] == 0xAD);
    }
}

static void test_power_rail(void)
{
    const lower_power_policy_t policy = LOWER_POWER_POLICY_DEFAULT;
    lower_power_t p, parsed;
    const uint8_t *d;

    assert(lower_rail_code_to_mv(10477, 2500, 3128) >= 4995 &&
           lower_rail_code_to_mv(10477, 2500, 3128) <= 5005);
    lower_power_evaluate(&policy, 4550, &p);
    assert(p.soc_percent == LOWER_SOC_UNKNOWN);
    assert(p.flags & LOWER_POWER_FLAG_LOW_BATT);
    lower_fw_set_power(&s_fw, &p);
    (void)i2c_read(LOWER_REG_POWER, &d);
    assert(lower_parse_power(d, LOWER_POWER_LEN, &parsed) == LOWER_PARSE_OK);
    assert(parsed.vbat_mv == 4550 && parsed.soc_percent == LOWER_SOC_UNKNOWN);
}

int main(void)
{
    assert(adc_debug_protocol_self_test());
    test_heydemann_cal();
    test_adc_cal_dac_and_encoder();
    test_zero_and_limits_forwarding();
    test_stc_host_and_tunnel();
    test_power_rail();
    printf("lower_fw v6: all tests passed\n");
    return 0;
}
