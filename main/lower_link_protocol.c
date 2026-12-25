#include "lower_link_protocol.h"

#include <string.h>

static uint16_t load_le16(const uint8_t *data)
{
    return (uint16_t)(data[0] | ((uint16_t)data[1] << 8));
}

static void store_le16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static uint32_t load_le32(const uint8_t *data)
{
    return (uint32_t)load_le16(data) | ((uint32_t)load_le16(data + 2) << 16);
}

static void store_le32(uint8_t *data, uint32_t value)
{
    store_le16(data, (uint16_t)value);
    store_le16(data + 2, (uint16_t)(value >> 16));
}

static bool crc_matches(const uint8_t *buffer, size_t body_length)
{
    const uint16_t expected = lower_crc16(buffer, body_length);
    const uint16_t received = (uint16_t)(((uint16_t)buffer[body_length] << 8) |
                                         buffer[body_length + 1U]);
    return expected == received;
}

static void append_crc(uint8_t *buffer, size_t body_length)
{
    const uint16_t crc = lower_crc16(buffer, body_length);
    buffer[body_length] = (uint8_t)(crc >> 8);
    buffer[body_length + 1U] = (uint8_t)crc;
}

uint16_t lower_crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;
    size_t index;

    for (index = 0; index < length; index++)
    {
        unsigned bit;

        crc ^= (uint16_t)data[index] << 8;
        for (bit = 0; bit < 8U; bit++)
        {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                                  : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

int16_t lower_sign_extend(uint16_t raw, unsigned bits)
{
    const uint16_t mask = (uint16_t)((1U << bits) - 1U);
    const uint16_t sign = (uint16_t)(1U << (bits - 1U));

    raw &= mask;
    return (int16_t)((raw ^ sign) - sign);
}

static void decode_record(const uint8_t *record, lower_sample_t *sample)
{
    unsigned channel;

    sample->seq = load_le16(record);
    for (channel = 0; channel < LOWER_CHANNEL_COUNT; channel++)
    {
        sample->ch[channel] = (int16_t)load_le16(record + 2U + (channel * 2U));
    }
}

lower_parse_result_t lower_parse_latest(const uint8_t *buffer, size_t length,
                                        lower_sample_t *sample)
{
    unsigned channel;

    if ((buffer == NULL) || (sample == NULL) || (length != LOWER_LATEST_LEN))
    {
        return LOWER_PARSE_BAD_LENGTH;
    }
    if (!crc_matches(buffer, LOWER_LATEST_LEN - 2U))
    {
        return LOWER_PARSE_BAD_CRC;
    }
    sample->seq = (uint32_t)load_le16(buffer) | ((uint32_t)load_le16(buffer + 2) << 16);
    for (channel = 0; channel < LOWER_CHANNEL_COUNT; channel++)
    {
        sample->ch[channel] = (int16_t)load_le16(buffer + 4U + (channel * 2U));
    }
    return LOWER_PARSE_OK;
}

lower_parse_result_t lower_parse_fifo_burst(const uint8_t *buffer, size_t length,
                                            unsigned requested,
                                            lower_sample_t *samples,
                                            unsigned *sample_count,
                                            uint32_t *seq_state)
{
    unsigned count;
    unsigned index;

    if ((buffer == NULL) || (samples == NULL) || (sample_count == NULL) ||
        (seq_state == NULL) || (requested == 0U) ||
        (requested > LOWER_FIFO_MAX_BURST) ||
        (length != LOWER_FIFO_BURST_LEN(requested)))
    {
        return LOWER_PARSE_BAD_LENGTH;
    }
    *sample_count = 0;
    if (!crc_matches(buffer, length - 2U))
    {
        return LOWER_PARSE_BAD_CRC;
    }
    count = buffer[0];
    if (count > requested)
    {
        return LOWER_PARSE_BAD_COUNT;
    }

    for (index = 0; index < count; index++)
    {
        uint32_t widened;
        uint16_t low;

        decode_record(buffer + 1U + (index * LOWER_RECORD_LEN), &samples[index]);
        low = (uint16_t)samples[index].seq;
        /* Extend to 32 bits: pick the value nearest to the previous sequence. */
        widened = (*seq_state & 0xFFFF0000U) | low;
        if ((int32_t)(widened - *seq_state) < -32768)
        {
            widened += 0x10000U;
        }
        else if ((int32_t)(widened - *seq_state) > 32768)
        {
            widened -= 0x10000U;
        }
        samples[index].seq = widened;
        *seq_state = widened;
    }
    *sample_count = count;
    return LOWER_PARSE_OK;
}

lower_parse_result_t lower_parse_power(const uint8_t *buffer, size_t length,
                                       lower_power_t *power)
{
    if ((buffer == NULL) || (power == NULL) || (length != LOWER_POWER_LEN))
    {
        return LOWER_PARSE_BAD_LENGTH;
    }
    if (!crc_matches(buffer, LOWER_POWER_LEN - 2U))
    {
        return LOWER_PARSE_BAD_CRC;
    }
    power->vbat_mv = load_le16(buffer);
    power->soc_percent = buffer[2];
    power->charge_state = buffer[3];
    power->temperature_c = (int8_t)buffer[4];
    power->flags = buffer[5];
    return LOWER_PARSE_OK;
}

size_t lower_encode_fifo_burst(const lower_sample_t *samples, unsigned count,
                               unsigned requested, uint8_t *buffer, size_t capacity)
{
    const size_t length = LOWER_FIFO_BURST_LEN(requested);
    unsigned index;

    if ((buffer == NULL) || (requested == 0U) || (requested > LOWER_FIFO_MAX_BURST) ||
        (count > requested) || (capacity < length) || ((count > 0U) && (samples == NULL)))
    {
        return 0;
    }
    memset(buffer, 0, length);
    buffer[0] = (uint8_t)count;
    for (index = 0; index < count; index++)
    {
        uint8_t *record = buffer + 1U + (index * LOWER_RECORD_LEN);
        unsigned channel;

        store_le16(record, (uint16_t)samples[index].seq);
        for (channel = 0; channel < LOWER_CHANNEL_COUNT; channel++)
        {
            store_le16(record + 2U + (channel * 2U), (uint16_t)samples[index].ch[channel]);
        }
    }
    append_crc(buffer, length - 2U);
    return length;
}

size_t lower_encode_latest(const lower_sample_t *sample, uint8_t *buffer, size_t capacity)
{
    unsigned channel;

    if ((sample == NULL) || (buffer == NULL) || (capacity < LOWER_LATEST_LEN))
    {
        return 0;
    }
    store_le16(buffer, (uint16_t)sample->seq);
    store_le16(buffer + 2, (uint16_t)(sample->seq >> 16));
    for (channel = 0; channel < LOWER_CHANNEL_COUNT; channel++)
    {
        store_le16(buffer + 4U + (channel * 2U), (uint16_t)sample->ch[channel]);
    }
    append_crc(buffer, LOWER_LATEST_LEN - 2U);
    return LOWER_LATEST_LEN;
}

size_t lower_encode_power(const lower_power_t *power, uint8_t *buffer, size_t capacity)
{
    if ((power == NULL) || (buffer == NULL) || (capacity < LOWER_POWER_LEN))
    {
        return 0;
    }
    store_le16(buffer, power->vbat_mv);
    buffer[2] = power->soc_percent;
    buffer[3] = power->charge_state;
    buffer[4] = (uint8_t)power->temperature_c;
    buffer[5] = power->flags;
    append_crc(buffer, LOWER_POWER_LEN - 2U);
    return LOWER_POWER_LEN;
}

lower_parse_result_t lower_parse_encoder(const uint8_t *buffer, size_t length,
                                         lower_encoder_t *encoder)
{
    if ((buffer == NULL) || (encoder == NULL) || (length != LOWER_ENCODER_LEN))
    {
        return LOWER_PARSE_BAD_LENGTH;
    }
    if (!crc_matches(buffer, LOWER_ENCODER_LEN - 2U))
    {
        return LOWER_PARSE_BAD_CRC;
    }
    encoder->j2_count = (int32_t)load_le32(buffer);
    encoder->j2_index_pos = (int32_t)load_le32(buffer + 4);
    encoder->j2_index_count = load_le16(buffer + 8);
    encoder->j1_z_seq = load_le32(buffer + 10);
    encoder->j1_z_count = buffer[14];
    encoder->flags = buffer[15];
    return LOWER_PARSE_OK;
}

size_t lower_encode_encoder(const lower_encoder_t *encoder, uint8_t *buffer, size_t capacity)
{
    if ((encoder == NULL) || (buffer == NULL) || (capacity < LOWER_ENCODER_LEN))
    {
        return 0;
    }
    store_le32(buffer, (uint32_t)encoder->j2_count);
    store_le32(buffer + 4, (uint32_t)encoder->j2_index_pos);
    store_le16(buffer + 8, encoder->j2_index_count);
    store_le32(buffer + 10, encoder->j1_z_seq);
    buffer[14] = encoder->j1_z_count;
    buffer[15] = encoder->flags;
    append_crc(buffer, LOWER_ENCODER_LEN - 2U);
    return LOWER_ENCODER_LEN;
}

lower_parse_result_t lower_parse_ser_stats(const uint8_t *buffer, size_t length,
                                           lower_ser_stats_t *stats)
{
    if ((buffer == NULL) || (stats == NULL) || (length != LOWER_SER_STATS_LEN))
    {
        return LOWER_PARSE_BAD_LENGTH;
    }
    if (!crc_matches(buffer, LOWER_SER_STATS_LEN - 2U))
    {
        return LOWER_PARSE_BAD_CRC;
    }
    stats->ok_count = load_le32(buffer);
    stats->timeout_count = load_le32(buffer + 4);
    stats->crc_error_count = load_le32(buffer + 8);
    stats->format_error_count = load_le32(buffer + 12);
    return LOWER_PARSE_OK;
}

size_t lower_encode_ser_stats(const lower_ser_stats_t *stats, uint8_t *buffer, size_t capacity)
{
    if ((stats == NULL) || (buffer == NULL) || (capacity < LOWER_SER_STATS_LEN))
    {
        return 0;
    }
    store_le32(buffer, stats->ok_count);
    store_le32(buffer + 4, stats->timeout_count);
    store_le32(buffer + 8, stats->crc_error_count);
    store_le32(buffer + 12, stats->format_error_count);
    append_crc(buffer, LOWER_SER_STATS_LEN - 2U);
    return LOWER_SER_STATS_LEN;
}

lower_parse_result_t lower_parse_cordic_telem(const uint8_t *buffer, size_t length,
                                              lower_cordic_telem_t *telem)
{
    uint64_t pos_u64;

    if ((buffer == NULL) || (telem == NULL) || (length != LOWER_CORDIC_TELEM_LEN))
    {
        return LOWER_PARSE_BAD_LENGTH;
    }
    if (!crc_matches(buffer, LOWER_CORDIC_TELEM_LEN - 2U))
    {
        return LOWER_PARSE_BAD_CRC;
    }
    pos_u64 = (uint64_t)load_le32(buffer + 0) |
              ((uint64_t)load_le32(buffer + 4) << 32);
    telem->pos_nm           = (int64_t)pos_u64;
    telem->pos_active       = (int32_t)load_le32(buffer + 8);
    telem->pos_1vpp         = (int32_t)load_le32(buffer + 12);
    telem->pos_ttl          = (int32_t)load_le32(buffer + 16);
    telem->cycles_1vpp      = (int32_t)load_le32(buffer + 20);
    telem->ttl_edge_rate_hz = load_le32(buffer + 24);
    telem->phase_u16        = load_le16(buffer + 28);
    telem->radius_counts    = load_le16(buffer + 30);
    telem->vpp_avg_mv       = load_le16(buffer + 32);
    telem->sin_vpp_mv       = load_le16(buffer + 34);
    telem->cos_vpp_mv       = load_le16(buffer + 36);
    telem->radius_min_mv    = load_le16(buffer + 38);
    telem->radius_max_mv    = load_le16(buffer + 40);
    telem->dir_1vpp         = (int8_t)buffer[42];
    telem->dir_ttl          = (int8_t)buffer[43];
    telem->signal_quality   = buffer[44];
    telem->mode_echo        = buffer[45];
    telem->phase_err_ddeg   = (int16_t)load_le16(buffer + 46);
    telem->tv_a_permille    = load_le16(buffer + 48);
    telem->tv_b_permille    = load_le16(buffer + 50);
    return LOWER_PARSE_OK;
}

lower_parse_result_t lower_parse_cordic_telem_v28(const uint8_t *buffer, size_t length,
                                                  lower_cordic_telem_t *telem)
{
    uint64_t pos_u64;

    if ((buffer == NULL) || (telem == NULL) || (length != LOWER_CORDIC_TELEM_V28_LEN))
    {
        return LOWER_PARSE_BAD_LENGTH;
    }
    if (!crc_matches(buffer, LOWER_CORDIC_TELEM_V28_LEN - 2U))
    {
        return LOWER_PARSE_BAD_CRC;
    }
    pos_u64 = (uint64_t)load_le32(buffer + 0) |
              ((uint64_t)load_le32(buffer + 4) << 32);
    telem->pos_nm           = (int64_t)pos_u64;
    telem->pos_active       = (int32_t)load_le32(buffer + 8);
    telem->pos_1vpp         = (int32_t)load_le32(buffer + 12);
    telem->pos_ttl          = (int32_t)load_le32(buffer + 16);
    telem->cycles_1vpp      = (int32_t)load_le32(buffer + 20);
    telem->ttl_edge_rate_hz = load_le32(buffer + 24);
    telem->phase_u16        = load_le16(buffer + 28);
    telem->radius_counts    = load_le16(buffer + 30);
    telem->vpp_avg_mv       = load_le16(buffer + 32);
    telem->sin_vpp_mv       = load_le16(buffer + 34);
    telem->cos_vpp_mv       = load_le16(buffer + 36);
    telem->radius_min_mv    = load_le16(buffer + 38);
    telem->radius_max_mv    = load_le16(buffer + 40);
    telem->dir_1vpp         = (int8_t)buffer[42];
    telem->dir_ttl          = (int8_t)buffer[43];
    telem->signal_quality   = buffer[44];
    telem->mode_echo        = buffer[45];
    telem->phase_err_ddeg   = (int16_t)load_le16(buffer + 46);
    telem->tv_a_permille    = LOWER_TV_INVALID;
    telem->tv_b_permille    = LOWER_TV_INVALID;
    return LOWER_PARSE_OK;
}

size_t lower_encode_cordic_telem(const lower_cordic_telem_t *telem, uint8_t *buffer, size_t capacity)
{
    uint64_t pos_u64;

    if ((telem == NULL) || (buffer == NULL) || (capacity < LOWER_CORDIC_TELEM_LEN))
    {
        return 0;
    }
    pos_u64 = (uint64_t)telem->pos_nm;
    store_le32(buffer + 0,  (uint32_t)(pos_u64 & 0xFFFFFFFFULL));
    store_le32(buffer + 4,  (uint32_t)(pos_u64 >> 32));
    store_le32(buffer + 8,  (uint32_t)telem->pos_active);
    store_le32(buffer + 12, (uint32_t)telem->pos_1vpp);
    store_le32(buffer + 16, (uint32_t)telem->pos_ttl);
    store_le32(buffer + 20, (uint32_t)telem->cycles_1vpp);
    store_le32(buffer + 24, telem->ttl_edge_rate_hz);
    store_le16(buffer + 28, telem->phase_u16);
    store_le16(buffer + 30, telem->radius_counts);
    store_le16(buffer + 32, telem->vpp_avg_mv);
    store_le16(buffer + 34, telem->sin_vpp_mv);
    store_le16(buffer + 36, telem->cos_vpp_mv);
    store_le16(buffer + 38, telem->radius_min_mv);
    store_le16(buffer + 40, telem->radius_max_mv);
    buffer[42] = (uint8_t)telem->dir_1vpp;
    buffer[43] = (uint8_t)telem->dir_ttl;
    buffer[44] = telem->signal_quality;
    buffer[45] = telem->mode_echo;
    store_le16(buffer + 46, (uint16_t)telem->phase_err_ddeg);
    store_le16(buffer + 48, telem->tv_a_permille);
    store_le16(buffer + 50, telem->tv_b_permille);
    append_crc(buffer, LOWER_CORDIC_TELEM_LEN - 2U);
    return LOWER_CORDIC_TELEM_LEN;
}

lower_parse_result_t lower_parse_ttl_wave(const uint8_t *buffer, size_t length,
                                          lower_ttl_wave_t *wave)
{
    if ((buffer == NULL) || (wave == NULL) || (length != LOWER_TTL_WAVE_LEN))
    {
        return LOWER_PARSE_BAD_LENGTH;
    }
    if (!crc_matches(buffer, LOWER_TTL_WAVE_LEN - 2U))
    {
        return LOWER_PARSE_BAD_CRC;
    }
    wave->sample_rate_hz  = load_le32(buffer + 0);
    wave->vel_edges_s     = (int32_t)load_le32(buffer + 4);
    wave->phase_diff_ddeg = (int16_t)load_le16(buffer + 8);
    wave->duty_a_permille = load_le16(buffer + 10);
    wave->duty_b_permille = load_le16(buffer + 12);
    wave->sample_count    = buffer[14];
    wave->flags           = buffer[15];
    memcpy(wave->a_bits, buffer + 16, LOWER_TTL_WAVE_BYTES);
    memcpy(wave->b_bits, buffer + 32, LOWER_TTL_WAVE_BYTES);
    memcpy(wave->z_bits, buffer + 48, LOWER_TTL_WAVE_BYTES);
    return LOWER_PARSE_OK;
}

size_t lower_encode_ttl_wave(const lower_ttl_wave_t *wave, uint8_t *buffer, size_t capacity)
{
    if ((wave == NULL) || (buffer == NULL) || (capacity < LOWER_TTL_WAVE_LEN))
    {
        return 0;
    }
    store_le32(buffer + 0,  wave->sample_rate_hz);
    store_le32(buffer + 4,  (uint32_t)wave->vel_edges_s);
    store_le16(buffer + 8,  (uint16_t)wave->phase_diff_ddeg);
    store_le16(buffer + 10, wave->duty_a_permille);
    store_le16(buffer + 12, wave->duty_b_permille);
    buffer[14] = wave->sample_count;
    buffer[15] = wave->flags;
    memcpy(buffer + 16, wave->a_bits, LOWER_TTL_WAVE_BYTES);
    memcpy(buffer + 32, wave->b_bits, LOWER_TTL_WAVE_BYTES);
    memcpy(buffer + 48, wave->z_bits, LOWER_TTL_WAVE_BYTES);
    append_crc(buffer, LOWER_TTL_WAVE_LEN - 2U);
    return LOWER_TTL_WAVE_LEN;
}

lower_parse_result_t lower_parse_stc_p2(const uint8_t *buffer, size_t length,
                                        lower_stc_p2_t *state)
{
    if ((buffer == NULL) || (state == NULL) || (length != LOWER_STC_P2_LEN))
    {
        return LOWER_PARSE_BAD_LENGTH;
    }
    if (!crc_matches(buffer, LOWER_STC_P2_LEN - 2U))
    {
        return LOWER_PARSE_BAD_CRC;
    }
    state->current_mask = buffer[0];
    state->eeprom_mask  = buffer[1];
    state->state        = buffer[2];
    state->stc_status   = buffer[3];
    state->ack_seq      = buffer[4];
    state->active_port  = buffer[5];
    return LOWER_PARSE_OK;
}

size_t lower_encode_stc_p2(const lower_stc_p2_t *state, uint8_t *buffer, size_t capacity)
{
    if ((state == NULL) || (buffer == NULL) || (capacity < LOWER_STC_P2_LEN))
    {
        return 0;
    }
    buffer[0] = state->current_mask;
    buffer[1] = state->eeprom_mask;
    buffer[2] = state->state;
    buffer[3] = state->stc_status;
    buffer[4] = state->ack_seq;
    buffer[5] = state->active_port;
    append_crc(buffer, LOWER_STC_P2_LEN - 2U);
    return LOWER_STC_P2_LEN;
}

lower_parse_result_t lower_parse_cal_params(const uint8_t *buffer, size_t length,
                                            lower_cal_params_t *params)
{
    if ((buffer == NULL) || (params == NULL) || (length != LOWER_CAL_PARAMS_LEN))
    {
        return LOWER_PARSE_BAD_LENGTH;
    }
    params->offset_sin = (int16_t)load_le16(buffer);
    params->offset_cos = (int16_t)load_le16(buffer + 2);
    params->gain_sin_q14 = (int16_t)load_le16(buffer + 4);
    params->gain_cos_q14 = (int16_t)load_le16(buffer + 6);
    params->phase_k_q14 = (int16_t)load_le16(buffer + 8);
    params->dac_scale_q14 = load_le16(buffer + 10);
    return LOWER_PARSE_OK;
}

size_t lower_encode_cal_params(const lower_cal_params_t *params, uint8_t *buffer, size_t capacity)
{
    if ((params == NULL) || (buffer == NULL) || (capacity < LOWER_CAL_PARAMS_LEN))
    {
        return 0;
    }
    store_le16(buffer, (uint16_t)params->offset_sin);
    store_le16(buffer + 2, (uint16_t)params->offset_cos);
    store_le16(buffer + 4, (uint16_t)params->gain_sin_q14);
    store_le16(buffer + 6, (uint16_t)params->gain_cos_q14);
    store_le16(buffer + 8, (uint16_t)params->phase_k_q14);
    store_le16(buffer + 10, params->dac_scale_q14);
    return LOWER_CAL_PARAMS_LEN;
}

int32_t lower_code_to_uv(int32_t code, uint32_t lsb_nv, uint32_t afe_gain_milli)
{
    int64_t numerator;

    if (afe_gain_milli == 0U)
    {
        return 0;
    }
    /* uV = code * lsb_nv / 1000 / (gain_milli / 1000) = code * lsb_nv / gain_milli */
    numerator = (int64_t)code * (int64_t)lsb_nv;
    if (numerator >= 0)
    {
        return (int32_t)((numerator + (afe_gain_milli / 2U)) / afe_gain_milli);
    }
    return (int32_t)((numerator - (int64_t)(afe_gain_milli / 2U)) / afe_gain_milli);
}
