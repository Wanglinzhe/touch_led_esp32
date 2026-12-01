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
