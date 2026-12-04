#include "lower_fw.h"

#include <string.h>

#define FIFO_MASK (LOWER_FW_FIFO_DEPTH - 1U)

_Static_assert((LOWER_FW_FIFO_DEPTH & FIFO_MASK) == 0U, "FIFO depth must be a power of two");

static void put_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)(v >> 8);
}

static int16_t clamp_i16(int32_t v)
{
    if (v > 32767)
    {
        return 32767;
    }
    if (v < -32768)
    {
        return -32768;
    }
    return (int16_t)v;
}

static uint16_t clamp_dac12(int32_t v)
{
    if (v < 0)
    {
        return 0U;
    }
    if (v > 4095)
    {
        return 4095U;
    }
    return (uint16_t)v;
}

static int32_t div_q14_round(int32_t v)
{
    return (v >= 0) ? ((v + 8192) >> 14) : -(((-v) + 8192) >> 14);
}

void lower_cal_apply(const lower_cal_params_t *cal,
                     int16_t raw_sin, int16_t raw_cos,
                     int16_t *cal_sin, int16_t *cal_cos,
                     uint16_t *dac_sin, uint16_t *dac_cos)
{
    const int32_t ds = (int32_t)raw_sin - (int32_t)cal->offset_sin;
    const int32_t dc = (int32_t)raw_cos - (int32_t)cal->offset_cos;
    const int32_t s_cal = div_q14_round(ds * (int32_t)cal->gain_sin_q14);
    const int32_t c_cal = div_q14_round(dc * (int32_t)cal->gain_cos_q14 +
                                        s_cal * (int32_t)cal->phase_k_q14);
    const int32_t scale = (int32_t)cal->dac_scale_q14;

    if (cal_sin != NULL)
    {
        *cal_sin = clamp_i16(s_cal);
    }
    if (cal_cos != NULL)
    {
        *cal_cos = clamp_i16(c_cal);
    }
    if (dac_sin != NULL)
    {
        *dac_sin = clamp_dac12(2048 + div_q14_round(s_cal * scale));
    }
    if (dac_cos != NULL)
    {
        *dac_cos = clamp_dac12(2048 + div_q14_round(c_cal * scale));
    }
}

static void reset_accumulator(lower_fw_t *fw)
{
    fw->acc[0] = 0;
    fw->acc[1] = 0;
    fw->acc_count = 0;
}

static void fifo_clear(lower_fw_t *fw)
{
    fw->fifo_head = 0;
    fw->fifo_tail = 0;
    fw->overflow = false;
}

static void update_drdy(lower_fw_t *fw)
{
    const uint32_t threshold = (fw->drdy_th == 0U) ? 1U : fw->drdy_th;
    const bool assert = lower_fw_fifo_count(fw) >= threshold;

    if (assert != fw->drdy_asserted)
    {
        fw->drdy_asserted = assert;
        if (fw->hooks.set_drdy != NULL)
        {
            fw->hooks.set_drdy(fw->hooks.ctx, assert);
        }
    }
}

static void update_j3_pq(lower_fw_t *fw)
{
    const unsigned mode = (fw->out_cfg & LOWER_OUT_CFG_PQ_MASK) >> LOWER_OUT_CFG_PQ_SHIFT;
    bool p = false;
    bool q = false;

    switch (mode)
    {
    case 0U: /* J1 */
        p = (fw->io_status & LOWER_IO_J1_P) != 0U;
        q = (fw->io_status & LOWER_IO_J1_Q) != 0U;
        break;
    case 1U: /* J2 */
        p = (fw->io_status & LOWER_IO_J2_P) != 0U;
        q = (fw->io_status & LOWER_IO_J2_Q) != 0U;
        break;
    case 2U: /* J1 | J2 */
        p = (fw->io_status & (LOWER_IO_J1_P | LOWER_IO_J2_P)) != 0U;
        q = (fw->io_status & (LOWER_IO_J1_Q | LOWER_IO_J2_Q)) != 0U;
        break;
    default:
        break;
    }
    if (fw->hooks.set_j3_pq != NULL)
    {
        fw->hooks.set_j3_pq(fw->hooks.ctx, p, q);
    }
}

static void push_sample_record(lower_fw_t *fw, const int16_t ch[LOWER_CHANNEL_COUNT])
{
    lower_sample_t sample;

    sample.seq = fw->seq++;
    memcpy(sample.ch, ch, sizeof(sample.ch));
    fw->latest = sample;
    if (lower_fw_fifo_count(fw) >= LOWER_FW_FIFO_DEPTH)
    {
        fw->overflow = true;
    }
    else
    {
        fw->fifo[fw->fifo_head & FIFO_MASK] = sample;
        fw->fifo_head++;
    }
    update_drdy(fw);
}

static void apply_acquisition(lower_fw_t *fw)
{
    if (fw->hooks.apply_acquisition != NULL)
    {
        fw->hooks.apply_acquisition(fw->hooks.ctx, (fw->ctrl & LOWER_CTRL_RUN) != 0U,
                                    fw->rate_div);
    }
}

static void set_defaults(lower_fw_t *fw)
{
    fw->ctrl = 0;
    fw->rate_div = LOWER_FW_RATE_DIV_DEFAULT;
    fw->avg_log2 = LOWER_FW_AVG_LOG2_DEFAULT;
    fw->drdy_th = LOWER_FW_DRDY_TH_DEFAULT;
    fw->enc_ctrl = LOWER_ENC_CTRL_ENABLE;
    fw->head_pwr = LOWER_HEAD_PWR_ALL;
    fw->src_sel = LOWER_SRC_J1_ADC_RAW;
    fw->stc_poll_ms = LOWER_FW_STC_POLL_DEFAULT;
    fw->out_cfg = LOWER_OUT_CFG_DAC_EN; /* DAC on, Z from J1, P/Q from J1 */
    fw->ser_cfg = 0;
    fw->zero_event = false;

    fw->cal.offset_sin = 0;
    fw->cal.offset_cos = 0;
    fw->cal.gain_sin_q14 = LOWER_CAL_Q14_ONE;
    fw->cal.gain_cos_q14 = LOWER_CAL_Q14_ONE;
    fw->cal.phase_k_q14 = 0;
    fw->cal.dac_scale_q14 = LOWER_CAL_DAC_SCALE_DEFAULT;
    (void)lower_encode_cal_params(&fw->cal, fw->cal_buf, sizeof(fw->cal_buf));

    fw->seq = 0;
    memset(&fw->latest, 0, sizeof(fw->latest));
    memset(&fw->encoder, 0, sizeof(fw->encoder));
    memset(&fw->ser_stats, 0, sizeof(fw->ser_stats));
    adc_debug_parser_init(&fw->stc_parser);
    fw->stc_seq = 0;
    fw->stc_pending = false;
    fw->tunnel_tx_len = 0;
    fw->tunnel_tx_ready = false;
    fw->tunnel_rx_len = 0;

    reset_accumulator(fw);
    fifo_clear(fw);
    fw->reg_ptr = 0;
    fw->burst_request = 1;
}

void lower_fw_init(lower_fw_t *fw, const lower_fw_hooks_t *hooks)
{
    memset(fw, 0, sizeof(*fw));
    if (hooks != NULL)
    {
        fw->hooks = *hooks;
    }
    set_defaults(fw);
    apply_acquisition(fw);
    if (fw->hooks.set_head_pwr != NULL)
    {
        fw->hooks.set_head_pwr(fw->hooks.ctx, fw->head_pwr);
    }
    if (fw->hooks.apply_enc_ctrl != NULL)
    {
        fw->hooks.apply_enc_ctrl(fw->hooks.ctx, fw->enc_ctrl, true);
    }
    update_j3_pq(fw);
    fw->drdy_asserted = true;
    update_drdy(fw);
}

uint32_t lower_fw_fifo_count(const lower_fw_t *fw)
{
    return fw->fifo_head - fw->fifo_tail;
}

uint8_t lower_fw_status(const lower_fw_t *fw)
{
    uint8_t status = 0;

    if (lower_fw_fifo_count(fw) != 0U)
    {
        status |= LOWER_STATUS_FIFO_NONEMPTY;
    }
    if (fw->overflow)
    {
        status |= LOWER_STATUS_FIFO_OVERFLOW;
    }
    if ((fw->ctrl & LOWER_CTRL_RUN) != 0U)
    {
        status |= LOWER_STATUS_RUNNING;
    }
    if (fw->power.charge_state == LOWER_CHG_CHARGING)
    {
        status |= LOWER_STATUS_CHARGING;
    }
    if ((fw->power.flags & LOWER_POWER_FLAG_LOW_BATT) != 0U)
    {
        status |= LOWER_STATUS_LOW_BATTERY;
    }
    if (fw->adc_fault)
    {
        status |= LOWER_STATUS_ADC_FAULT;
    }
    if ((fw->io_status & (LOWER_IO_J1_P | LOWER_IO_J1_Q | LOWER_IO_J2_P | LOWER_IO_J2_Q)) != 0U)
    {
        status |= LOWER_STATUS_LIMIT_ACTIVE;
    }
    if (fw->zero_event)
    {
        status |= LOWER_STATUS_ZERO_EVENT;
    }
    return status;
}

void lower_fw_push_adc(lower_fw_t *fw, int16_t raw_sin, int16_t raw_cos, int32_t j2_count)
{
    int16_t cal_sin;
    int16_t cal_cos;
    uint16_t dac_sin;
    uint16_t dac_cos;

    fw->encoder.j2_count = j2_count;

    if ((fw->ctrl & LOWER_CTRL_RUN) == 0U)
    {
        return;
    }

    /* Real-time Heydemann calibration + J3 DAC output at full trigger rate. */
    lower_cal_apply(&fw->cal, raw_sin, raw_cos, &cal_sin, &cal_cos, &dac_sin, &dac_cos);
    if (((fw->out_cfg & LOWER_OUT_CFG_DAC_EN) != 0U) && (fw->hooks.write_dac != NULL))
    {
        fw->hooks.write_dac(fw->hooks.ctx, dac_sin, dac_cos);
    }

    if ((fw->src_sel != LOWER_SRC_J1_ADC_RAW) && (fw->src_sel != LOWER_SRC_J1_ADC_CAL))
    {
        return;
    }

    {
        const uint16_t needed = (uint16_t)(1U << fw->avg_log2);
        const int16_t s = (fw->src_sel == LOWER_SRC_J1_ADC_CAL) ? cal_sin : raw_sin;
        const int16_t c = (fw->src_sel == LOWER_SRC_J1_ADC_CAL) ? cal_cos : raw_cos;

        fw->acc[0] += s;
        fw->acc[1] += c;
        fw->last_enc_count = j2_count;
        fw->acc_count++;
        if (fw->acc_count < needed)
        {
            return;
        }
        {
            const int32_t rounding = (fw->avg_log2 == 0U) ? 0 : (int32_t)(1L << (fw->avg_log2 - 1U));
            const uint32_t ucnt = (uint32_t)fw->last_enc_count;
            const int16_t ch[LOWER_CHANNEL_COUNT] = {
                (int16_t)((fw->acc[0] + rounding) >> fw->avg_log2),
                (int16_t)((fw->acc[1] + rounding) >> fw->avg_log2),
                (int16_t)(uint16_t)(ucnt & 0xFFFFU),
                (int16_t)(uint16_t)(ucnt >> 16),
            };
            reset_accumulator(fw);
            push_sample_record(fw, ch);
        }
    }
}

void lower_fw_on_j1_zero(lower_fw_t *fw, bool level)
{
    if (level)
    {
        fw->encoder.j1_z_seq = fw->seq;
        fw->encoder.j1_z_count++;
        fw->zero_event = true;
    }
    if (((fw->out_cfg & LOWER_OUT_CFG_Z_FROM_J2) == 0U) && (fw->hooks.set_j3_z != NULL))
    {
        fw->hooks.set_j3_z(fw->hooks.ctx, level);
    }
}

void lower_fw_on_j2_zero(lower_fw_t *fw, int32_t count, bool level)
{
    if (level)
    {
        fw->encoder.j2_index_pos = count;
        fw->encoder.j2_index_count++;
        fw->zero_event = true;
    }
    if (((fw->out_cfg & LOWER_OUT_CFG_Z_FROM_J2) != 0U) && (fw->hooks.set_j3_z != NULL))
    {
        fw->hooks.set_j3_z(fw->hooks.ctx, level);
    }
}

void lower_fw_set_io_status(lower_fw_t *fw, uint8_t io_status)
{
    if (fw->io_status != io_status)
    {
        fw->io_status = io_status;
        update_j3_pq(fw);
    }
}

static bool stc_active_port_is_j1(const lower_fw_t *fw)
{
    if ((fw->ctrl & LOWER_CTRL_TUNNEL) != 0U)
    {
        return (fw->ser_cfg & LOWER_SER_CFG_TUNNEL_J1) != 0U;
    }
    return fw->src_sel == LOWER_SRC_J1_STC;
}

static bool stc_polling_enabled(const lower_fw_t *fw)
{
    return ((fw->ctrl & LOWER_CTRL_RUN) != 0U) &&
           ((fw->ctrl & LOWER_CTRL_TUNNEL) == 0U) &&
           (fw->stc_poll_ms > 0U) &&
           ((fw->src_sel == LOWER_SRC_J2_STC) || (fw->src_sel == LOWER_SRC_J1_STC));
}

void lower_fw_stc_tick(lower_fw_t *fw, uint32_t now_ms)
{
    if (fw->tunnel_tx_ready)
    {
        fw->tunnel_tx_ready = false;
        fw->tunnel_rx_len = 0;
        if (fw->hooks.uart_send != NULL)
        {
            fw->hooks.uart_send(fw->hooks.ctx, stc_active_port_is_j1(fw),
                                fw->tunnel_tx, fw->tunnel_tx_len);
        }
        return;
    }

    if (!stc_polling_enabled(fw))
    {
        fw->stc_pending = false;
        return;
    }

    if (fw->stc_pending && ((int32_t)(now_ms - fw->stc_deadline_ms) >= 0))
    {
        fw->stc_pending = false;
        fw->ser_stats.timeout_count++;
    }

    if (!fw->stc_pending && ((int32_t)(now_ms - fw->stc_next_poll_ms) >= 0))
    {
        uint8_t frame[ADC_DEBUG_MAX_FRAME_LEN];
        size_t len = 0;

        fw->stc_pending_seq = fw->stc_seq++;
        if (adc_debug_encode_get_adc(fw->stc_pending_seq, frame, sizeof(frame), &len) &&
            (fw->hooks.uart_send != NULL))
        {
            fw->hooks.uart_send(fw->hooks.ctx, stc_active_port_is_j1(fw), frame, len);
            fw->stc_pending = true;
            fw->stc_deadline_ms = now_ms + LOWER_FW_STC_TIMEOUT_MS;
        }
        fw->stc_next_poll_ms = now_ms + fw->stc_poll_ms;
    }
}

void lower_fw_stc_rx_byte(lower_fw_t *fw, bool port_j1, uint8_t byte)
{
    if (port_j1 != stc_active_port_is_j1(fw))
    {
        return;
    }

    if ((fw->ctrl & LOWER_CTRL_TUNNEL) != 0U)
    {
        if (fw->tunnel_rx_len < sizeof(fw->tunnel_rx))
        {
            fw->tunnel_rx[fw->tunnel_rx_len++] = byte;
        }
        return;
    }

    {
        adc_debug_response_t resp;
        const bool got = adc_debug_parser_feed(&fw->stc_parser, byte, &resp);

        fw->ser_stats.crc_error_count = fw->stc_parser.crc_error_count;
        fw->ser_stats.format_error_count = fw->stc_parser.format_error_count;
        if (!got)
        {
            return;
        }
        if (!fw->stc_pending || (resp.sequence != fw->stc_pending_seq))
        {
            return;
        }
        fw->stc_pending = false;
        if (resp.status == ADC_DEBUG_STATUS_OK)
        {
            const int16_t ch[LOWER_CHANNEL_COUNT] = {
                (int16_t)resp.adc11, (int16_t)resp.adc10,
                (int16_t)resp.adc9, (int16_t)resp.adc8,
            };
            fw->ser_stats.ok_count++;
            push_sample_record(fw, ch);
        }
    }
}

static void write_ctrl(lower_fw_t *fw, uint8_t value)
{
    const uint8_t old_run = fw->ctrl & LOWER_CTRL_RUN;

    if ((value & LOWER_CTRL_SOFT_RESET) != 0U)
    {
        set_defaults(fw);
        fw->acq_dirty = true;
        fw->enc_dirty = true;
        fw->enc_clear_req = true;
        fw->pwr_dirty = true;
        fw->out_dirty = true;
        update_drdy(fw);
        return;
    }
    if ((value & LOWER_CTRL_FIFO_CLEAR) != 0U)
    {
        fifo_clear(fw);
        reset_accumulator(fw);
        update_drdy(fw);
    }
    fw->ctrl = value & (uint8_t)(LOWER_CTRL_RUN | LOWER_CTRL_TUNNEL);
    if ((fw->ctrl & LOWER_CTRL_RUN) != old_run)
    {
        reset_accumulator(fw);
        fw->acq_dirty = true;
    }
}

void lower_fw_i2c_rx_byte(lower_fw_t *fw, unsigned index, uint8_t value)
{
    if (index == 0U)
    {
        fw->reg_ptr = value;
        if (value == LOWER_REG_TUNNEL_TX)
        {
            fw->tunnel_tx_len = 0;
        }
        return;
    }

    if (fw->reg_ptr == LOWER_REG_TUNNEL_TX)
    {
        if (fw->tunnel_tx_len < sizeof(fw->tunnel_tx))
        {
            fw->tunnel_tx[fw->tunnel_tx_len++] = value;
        }
        return;
    }

    if ((fw->reg_ptr >= LOWER_REG_CAL_PARAMS) &&
        (fw->reg_ptr < (LOWER_REG_CAL_PARAMS + LOWER_CAL_PARAMS_LEN)))
    {
        fw->cal_buf[fw->reg_ptr - LOWER_REG_CAL_PARAMS] = value;
        fw->cal_dirty = true;
        fw->reg_ptr++;
        return;
    }

    switch (fw->reg_ptr)
    {
    case LOWER_REG_CTRL:
        write_ctrl(fw, value);
        break;
    case LOWER_REG_RATE_DIV:
        fw->rate_div = (uint16_t)((fw->rate_div & 0xFF00U) | value);
        fw->acq_dirty = true;
        break;
    case LOWER_REG_RATE_DIV + 1U:
        fw->rate_div = (uint16_t)((fw->rate_div & 0x00FFU) | ((uint16_t)value << 8));
        fw->acq_dirty = true;
        break;
    case LOWER_REG_AVG_LOG2:
        fw->avg_log2 = (value > LOWER_FW_AVG_LOG2_MAX) ? LOWER_FW_AVG_LOG2_MAX : value;
        reset_accumulator(fw);
        break;
    case LOWER_REG_DRDY_TH:
        fw->drdy_th = value;
        update_drdy(fw);
        break;
    case LOWER_REG_ENC_CTRL:
        if ((value & LOWER_ENC_CTRL_CLEAR_CNT) != 0U)
        {
            fw->enc_clear_req = true;
            fw->encoder.j2_count = 0;
        }
        fw->enc_ctrl = value & (uint8_t)(LOWER_ENC_CTRL_ENABLE | LOWER_ENC_CTRL_Z_CLEAR |
                                         LOWER_ENC_CTRL_INVERT);
        fw->enc_dirty = true;
        break;
    case LOWER_REG_HEAD_PWR:
        fw->head_pwr = value & LOWER_HEAD_PWR_ALL;
        fw->pwr_dirty = true;
        break;
    case LOWER_REG_SRC_SEL:
        if (value <= LOWER_SRC_J1_ADC_CAL)
        {
            fw->src_sel = value;
            reset_accumulator(fw);
            fw->stc_pending = false;
        }
        break;
    case LOWER_REG_STC_POLL_MS:
        fw->stc_poll_ms = value;
        break;
    case LOWER_REG_OUT_CFG:
        fw->out_cfg = value;
        fw->out_dirty = true;
        break;
    case LOWER_REG_SER_CFG:
        fw->ser_cfg = value;
        break;
    case LOWER_REG_FIFO_DATA:
        fw->burst_request = (value == 0U) ? 1U
                          : (value > LOWER_FIFO_MAX_BURST) ? (uint8_t)LOWER_FIFO_MAX_BURST
                          : value;
        return;
    default:
        break;
    }
    fw->reg_ptr++;
}

void lower_fw_i2c_commit(lower_fw_t *fw)
{
    if ((fw->reg_ptr == LOWER_REG_TUNNEL_TX) && (fw->tunnel_tx_len > 0U))
    {
        fw->tunnel_tx_ready = true;
    }
    if (fw->cal_dirty)
    {
        fw->cal_dirty = false;
        (void)lower_parse_cal_params(fw->cal_buf, sizeof(fw->cal_buf), &fw->cal);
    }
    if (fw->acq_dirty)
    {
        fw->acq_dirty = false;
        if (fw->rate_div < LOWER_FW_RATE_DIV_MIN)
        {
            fw->rate_div = LOWER_FW_RATE_DIV_MIN;
        }
        apply_acquisition(fw);
    }
    if (fw->enc_dirty)
    {
        const bool clear = fw->enc_clear_req;
        fw->enc_dirty = false;
        fw->enc_clear_req = false;
        if (fw->hooks.apply_enc_ctrl != NULL)
        {
            fw->hooks.apply_enc_ctrl(fw->hooks.ctx, fw->enc_ctrl, clear);
        }
    }
    if (fw->pwr_dirty)
    {
        fw->pwr_dirty = false;
        if (fw->hooks.set_head_pwr != NULL)
        {
            fw->hooks.set_head_pwr(fw->hooks.ctx, fw->head_pwr);
        }
    }
    if (fw->out_dirty)
    {
        fw->out_dirty = false;
        update_j3_pq(fw);
    }
}

static size_t prepare_plain(lower_fw_t *fw)
{
    uint8_t image[LOWER_REG_LATEST];
    const uint32_t count = lower_fw_fifo_count(fw);

    memset(image, 0, sizeof(image));
    image[LOWER_REG_WHO_AM_I] = LOWER_WHO_AM_I_VALUE;
    image[LOWER_REG_FW_VER] = LOWER_FW_VERSION;
    image[LOWER_REG_STATUS] = lower_fw_status(fw);
    image[LOWER_REG_CTRL] = fw->ctrl;
    put_u16_le(&image[LOWER_REG_RATE_DIV], fw->rate_div);
    image[LOWER_REG_AVG_LOG2] = fw->avg_log2;
    image[LOWER_REG_DRDY_TH] = fw->drdy_th;
    put_u16_le(&image[LOWER_REG_FIFO_COUNT], (uint16_t)(count > 0xFFFFU ? 0xFFFFU : count));
    image[LOWER_REG_ENC_CTRL] = fw->enc_ctrl;
    image[LOWER_REG_IO_STATUS] = fw->io_status;
    image[LOWER_REG_HEAD_PWR] = fw->head_pwr;
    image[LOWER_REG_SRC_SEL] = fw->src_sel;
    image[LOWER_REG_STC_POLL_MS] = fw->stc_poll_ms;
    image[LOWER_REG_OUT_CFG] = fw->out_cfg;

    for (unsigned i = 0; i < LOWER_FW_PLAIN_READ_LEN; ++i)
    {
        const unsigned reg = (unsigned)fw->reg_ptr + i;
        fw->tx[i] = (reg < sizeof(image)) ? image[reg] : 0U;
    }
    return LOWER_FW_PLAIN_READ_LEN;
}

static size_t prepare_fifo(lower_fw_t *fw)
{
    lower_sample_t records[LOWER_FIFO_MAX_BURST];
    const unsigned requested = fw->burst_request;
    unsigned n = 0;

    while ((n < requested) && (lower_fw_fifo_count(fw) != 0U))
    {
        records[n++] = fw->fifo[fw->fifo_tail & FIFO_MASK];
        fw->fifo_tail++;
    }
    update_drdy(fw);
    return lower_encode_fifo_burst(records, n, requested, fw->tx, sizeof(fw->tx));
}

size_t lower_fw_i2c_prepare_read(lower_fw_t *fw, const uint8_t **data)
{
    size_t length;

    lower_fw_i2c_commit(fw);
    memset(fw->tx, 0, sizeof(fw->tx));
    switch (fw->reg_ptr)
    {
    case LOWER_REG_LATEST:
        length = lower_encode_latest(&fw->latest, fw->tx, sizeof(fw->tx));
        break;
    case LOWER_REG_FIFO_DATA:
        length = prepare_fifo(fw);
        break;
    case LOWER_REG_POWER:
        length = lower_encode_power(&fw->power, fw->tx, sizeof(fw->tx));
        break;
    case LOWER_REG_ENCODER:
        fw->zero_event = false;
        length = lower_encode_encoder(&fw->encoder, fw->tx, sizeof(fw->tx));
        break;
    case LOWER_REG_SER_STATS:
        length = lower_encode_ser_stats(&fw->ser_stats, fw->tx, sizeof(fw->tx));
        break;
    case LOWER_REG_SER_CFG:
        fw->tx[0] = fw->ser_cfg;
        length = 1;
        break;
    case LOWER_REG_CAL_PARAMS:
        length = lower_encode_cal_params(&fw->cal, fw->tx, sizeof(fw->tx));
        break;
    case LOWER_REG_TUNNEL_RX:
        fw->tx[0] = fw->tunnel_rx_len;
        if (fw->tunnel_rx_len > 0U)
        {
            memcpy(&fw->tx[1], fw->tunnel_rx, fw->tunnel_rx_len);
            fw->tunnel_rx_len = 0;
        }
        length = 1U + (size_t)fw->tx[0];
        break;
    default:
        length = (fw->reg_ptr < LOWER_REG_LATEST) ? prepare_plain(fw) : 1U;
        break;
    }
    *data = fw->tx;
    return length + LOWER_FW_READ_PAD;
}

void lower_fw_set_power(lower_fw_t *fw, const lower_power_t *power)
{
    fw->power = *power;
}

void lower_fw_set_adc_fault(lower_fw_t *fw, bool fault)
{
    fw->adc_fault = fault;
}

/* Power policy ----------------------------------------------------------- */

void lower_power_evaluate(const lower_power_policy_t *policy, uint16_t rail_mv,
                          lower_power_t *out)
{
    memset(out, 0, sizeof(*out));
    out->vbat_mv = rail_mv;
    out->soc_percent = LOWER_SOC_UNKNOWN;
    out->charge_state = LOWER_CHG_DISCHARGING;
    out->temperature_c = 0;
    if (rail_mv >= policy->good_mv)
    {
        out->flags |= LOWER_POWER_FLAG_INPUT_GOOD;
    }
    if (rail_mv < policy->low_mv)
    {
        out->flags |= LOWER_POWER_FLAG_LOW_BATT;
    }
}

uint16_t lower_rail_code_to_mv(int32_t code, uint32_t vref_mv, uint32_t ratio_milli)
{
    uint64_t mv;

    if (code <= 0)
    {
        return 0;
    }
    mv = ((uint64_t)(uint32_t)code * vref_mv * ratio_milli + (16384ULL * 1000ULL / 2ULL))
         / (16384ULL * 1000ULL);
    return (uint16_t)(mv > 0xFFFFU ? 0xFFFFU : mv);
}
