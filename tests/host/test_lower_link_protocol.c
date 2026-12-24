/*
 * PC unit test for main/lower_link_protocol.c.
 *   gcc -std=c11 -Wall -Wextra -Werror -I../../main test_lower_link_protocol.c \
 *       ../../main/lower_link_protocol.c -o test_lower && ./test_lower
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lower_link_protocol.h"

static int s_failures;

#define CHECK(cond)                                                         \
    do {                                                                    \
        if (!(cond)) {                                                      \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
            s_failures++;                                                   \
        }                                                                   \
    } while (0)

static void test_crc(void)
{
    /* CRC16-CCITT-FALSE check value for "123456789" is 0x29B1. */
    CHECK(lower_crc16((const uint8_t *)"123456789", 9) == 0x29B1U);
}

static void test_sign_extend(void)
{
    CHECK(lower_sign_extend(0x7FF, 12) == 2047);
    CHECK(lower_sign_extend(0x800, 12) == -2048);
    CHECK(lower_sign_extend(0xFFF, 12) == -1);
    CHECK(lower_sign_extend(0x000, 12) == 0);
}

static void test_fifo_roundtrip(void)
{
    lower_sample_t in[5];
    lower_sample_t out[LOWER_FIFO_MAX_BURST];
    uint8_t buffer[LOWER_FIFO_BURST_LEN(LOWER_FIFO_MAX_BURST)];
    unsigned count = 0;
    uint32_t seq_state = 0;
    size_t length;
    unsigned i;

    for (i = 0; i < 5; i++) {
        in[i].seq = 100U + i;
        in[i].ch[0] = (int16_t)(-2048 + (int)i);
        in[i].ch[1] = (int16_t)(2047 - (int)i);
        in[i].ch[2] = (int16_t)i;
        in[i].ch[3] = (int16_t)-1;
    }
    length = lower_encode_fifo_burst(in, 5, 8, buffer, sizeof(buffer));
    CHECK(length == LOWER_FIFO_BURST_LEN(8));
    CHECK(lower_parse_fifo_burst(buffer, length, 8, out, &count, &seq_state) == LOWER_PARSE_OK);
    CHECK(count == 5);
    for (i = 0; i < 5 && i < count; i++) {
        CHECK(out[i].seq == in[i].seq);
        CHECK(memcmp(out[i].ch, in[i].ch, sizeof(in[i].ch)) == 0);
    }
    CHECK(seq_state == 104U);

    buffer[3] ^= 0x01U;
    CHECK(lower_parse_fifo_burst(buffer, length, 8, out, &count, &seq_state) == LOWER_PARSE_BAD_CRC);
    CHECK(count == 0);

    CHECK(lower_parse_fifo_burst(buffer, length - 1U, 8, out, &count, &seq_state) ==
          LOWER_PARSE_BAD_LENGTH);
}

static void test_fifo_empty(void)
{
    lower_sample_t out[4];
    uint8_t buffer[LOWER_FIFO_BURST_LEN(4)];
    unsigned count = 99;
    uint32_t seq_state = 0;
    const size_t length = lower_encode_fifo_burst(NULL, 0, 4, buffer, sizeof(buffer));

    CHECK(length == LOWER_FIFO_BURST_LEN(4));
    CHECK(lower_parse_fifo_burst(buffer, length, 4, out, &count, &seq_state) == LOWER_PARSE_OK);
    CHECK(count == 0);
}

static void test_bad_count(void)
{
    lower_sample_t out[4];
    uint8_t buffer[LOWER_FIFO_BURST_LEN(4)];
    unsigned count = 0;
    uint32_t seq_state = 0;
    size_t length = lower_encode_fifo_burst(NULL, 0, 4, buffer, sizeof(buffer));
    uint16_t crc;

    buffer[0] = 5;  /* more than requested */
    crc = lower_crc16(buffer, length - 2U);
    buffer[length - 2U] = (uint8_t)(crc >> 8);
    buffer[length - 1U] = (uint8_t)crc;
    CHECK(lower_parse_fifo_burst(buffer, length, 4, out, &count, &seq_state) ==
          LOWER_PARSE_BAD_COUNT);
}

static void test_seq_wrap(void)
{
    lower_sample_t in[3];
    lower_sample_t out[3];
    uint8_t buffer[LOWER_FIFO_BURST_LEN(3)];
    unsigned count = 0;
    uint32_t seq_state = 0x0001FFFEU;
    size_t length;

    memset(in, 0, sizeof(in));
    in[0].seq = 0xFFFF;
    in[1].seq = 0x0000;
    in[2].seq = 0x0001;
    length = lower_encode_fifo_burst(in, 3, 3, buffer, sizeof(buffer));
    CHECK(lower_parse_fifo_burst(buffer, length, 3, out, &count, &seq_state) == LOWER_PARSE_OK);
    CHECK(count == 3);
    CHECK(out[0].seq == 0x0001FFFFU);
    CHECK(out[1].seq == 0x00020000U);
    CHECK(out[2].seq == 0x00020001U);
}

static void test_latest_and_power(void)
{
    lower_sample_t sample = {.seq = 0x12345678U, .ch = {-5, 6, -7, 8}};
    lower_sample_t decoded;
    lower_power_t power = {.vbat_mv = 3912, .soc_percent = 77, .charge_state = LOWER_CHG_CHARGING,
                           .temperature_c = -3, .flags = 0x5A};
    lower_power_t power_out;
    uint8_t buffer[32];

    CHECK(lower_encode_latest(&sample, buffer, sizeof(buffer)) == LOWER_LATEST_LEN);
    CHECK(lower_parse_latest(buffer, LOWER_LATEST_LEN, &decoded) == LOWER_PARSE_OK);
    CHECK(decoded.seq == sample.seq);
    CHECK(memcmp(decoded.ch, sample.ch, sizeof(sample.ch)) == 0);

    CHECK(lower_encode_power(&power, buffer, sizeof(buffer)) == LOWER_POWER_LEN);
    CHECK(lower_parse_power(buffer, LOWER_POWER_LEN, &power_out) == LOWER_PARSE_OK);
    CHECK(power_out.vbat_mv == 3912 && power_out.soc_percent == 77 &&
          power_out.charge_state == LOWER_CHG_CHARGING && power_out.temperature_c == -3 &&
          power_out.flags == 0x5A);
    buffer[0] ^= 0xFF;
    CHECK(lower_parse_power(buffer, LOWER_POWER_LEN, &power_out) == LOWER_PARSE_BAD_CRC);
}

static void test_code_to_uv(void)
{
    /* 2 mV LSB, AFE gain 3: 1500 codes = 3.000 V at ADC = 1.000 V at input. */
    CHECK(lower_code_to_uv(1500, 2000000U, 3000U) == 1000000);
    CHECK(lower_code_to_uv(-1500, 2000000U, 3000U) == -1000000);
    CHECK(lower_code_to_uv(2047, 2000000U, 1000U) == 4094000);
    CHECK(lower_code_to_uv(1, 2000000U, 0U) == 0);
}

static void test_encoder_and_ttl_wave(void)
{
    lower_encoder_t enc_in = {
        .j2_count = -12345,
        .j2_index_pos = 4096,
        .j2_index_count = 3U,
        .j1_z_seq = (985U << 16) | 0x4000U,
        .j1_z_count = 7U,
        .flags = LOWER_ENC_FLAG_J1_Z_LEVEL | LOWER_ENC_FLAG_J2_Z_LATCH |
                 LOWER_ENC_FLAG_J1_Z_VALID | LOWER_ENC_FLAG_J2_Z_VALID,
    };
    lower_encoder_t enc_out;
    uint8_t buf[LOWER_TTL_WAVE_LEN];

    CHECK(LOWER_ENCODER_LEN == 18U);
    CHECK(lower_encode_encoder(&enc_in, buf, sizeof(buf)) == LOWER_ENCODER_LEN);
    CHECK(lower_parse_encoder(buf, LOWER_ENCODER_LEN, &enc_out) == LOWER_PARSE_OK);
    CHECK(enc_out.j2_count == enc_in.j2_count);
    CHECK(enc_out.j2_index_pos == enc_in.j2_index_pos);
    CHECK(enc_out.j2_index_count == enc_in.j2_index_count);
    CHECK(enc_out.j1_z_seq == enc_in.j1_z_seq);
    CHECK(enc_out.j1_z_count == enc_in.j1_z_count);
    CHECK(enc_out.flags == enc_in.flags);

    lower_ttl_wave_t tw_in;
    lower_ttl_wave_t tw_out;
    memset(&tw_in, 0, sizeof(tw_in));
    tw_in.sample_rate_hz = 16000U;
    tw_in.vel_edges_s = -4000;
    tw_in.phase_diff_ddeg = -905;
    tw_in.duty_a_permille = 500U;
    tw_in.duty_b_permille = 498U;
    tw_in.sample_count = LOWER_TTL_WAVE_SAMPLES;
    tw_in.flags = LOWER_TTL_WAVE_TRIGGERED | LOWER_TTL_WAVE_PHASE_VALID |
                  LOWER_TTL_WAVE_Z_SEEN | LOWER_TTL_WAVE_A_ACTIVE |
                  LOWER_TTL_WAVE_B_ACTIVE;
    for (size_t i = 0; i < LOWER_TTL_WAVE_BYTES; i++) {
        tw_in.a_bits[i] = (uint8_t)(0xAAU ^ i);
        tw_in.b_bits[i] = (uint8_t)(0x55U + i);
        tw_in.z_bits[i] = (i == 4U) ? 0x0FU : 0x00U;
    }

    CHECK(LOWER_TTL_WAVE_LEN == 66U);
    CHECK(lower_encode_ttl_wave(&tw_in, buf, sizeof(buf)) == LOWER_TTL_WAVE_LEN);
    CHECK(lower_parse_ttl_wave(buf, LOWER_TTL_WAVE_LEN, &tw_out) == LOWER_PARSE_OK);
    CHECK(tw_out.sample_rate_hz == tw_in.sample_rate_hz);
    CHECK(tw_out.vel_edges_s == tw_in.vel_edges_s);
    CHECK(tw_out.phase_diff_ddeg == tw_in.phase_diff_ddeg);
    CHECK(tw_out.duty_a_permille == tw_in.duty_a_permille);
    CHECK(tw_out.duty_b_permille == tw_in.duty_b_permille);
    CHECK(tw_out.sample_count == tw_in.sample_count);
    CHECK(tw_out.flags == tw_in.flags);
    CHECK(memcmp(tw_out.a_bits, tw_in.a_bits, LOWER_TTL_WAVE_BYTES) == 0);
    CHECK(memcmp(tw_out.b_bits, tw_in.b_bits, LOWER_TTL_WAVE_BYTES) == 0);
    CHECK(memcmp(tw_out.z_bits, tw_in.z_bits, LOWER_TTL_WAVE_BYTES) == 0);

    buf[50] ^= 0x01U;
    CHECK(lower_parse_ttl_wave(buf, LOWER_TTL_WAVE_LEN, &tw_out) == LOWER_PARSE_BAD_CRC);

    lower_stc_p2_t p2_in = {
        .current_mask = 0x0DU,
        .eeprom_mask  = 0x09U,
        .state        = LOWER_STC_P2_ST_VALID | LOWER_STC_P2_ST_EEPROM_OK,
        .stc_status   = 0x00U,
        .ack_seq      = 5U,
        .active_port  = 0U,
    };
    lower_stc_p2_t p2_out;
    CHECK(LOWER_STC_P2_LEN == 8U);
    CHECK(lower_encode_stc_p2(&p2_in, buf, sizeof(buf)) == LOWER_STC_P2_LEN);
    CHECK(lower_parse_stc_p2(buf, LOWER_STC_P2_LEN, &p2_out) == LOWER_PARSE_OK);
    CHECK(p2_out.current_mask == 0x0DU && p2_out.eeprom_mask == 0x09U &&
          p2_out.state == p2_in.state && p2_out.ack_seq == 5U &&
          p2_out.active_port == 0U);
    buf[2] ^= 0x04U;
    CHECK(lower_parse_stc_p2(buf, LOWER_STC_P2_LEN, &p2_out) == LOWER_PARSE_BAD_CRC);

    lower_cordic_telem_t ct_in;
    lower_cordic_telem_t ct_out;
    memset(&ct_in, 0, sizeof(ct_in));
    ct_in.pos_nm = -123456789LL;
    ct_in.pos_active = -42;
    ct_in.pos_1vpp = -42;
    ct_in.pos_ttl = 99;
    ct_in.cycles_1vpp = -3;
    ct_in.ttl_edge_rate_hz = 12345U;
    ct_in.phase_u16 = 0x4000U;
    ct_in.radius_counts = 1024U;
    ct_in.vpp_avg_mv = 995U;
    ct_in.sin_vpp_mv = 1000U;
    ct_in.cos_vpp_mv = 990U;
    ct_in.radius_min_mv = 980U;
    ct_in.radius_max_mv = 1010U;
    ct_in.dir_1vpp = LOWER_DIR_FORWARD;
    ct_in.dir_ttl = LOWER_DIR_REVERSE;
    ct_in.signal_quality = LOWER_SIG_OK | LOWER_SIG_PHASE_VALID;
    ct_in.mode_echo = LOWER_MODE_1VPP | LOWER_MODE_CAL_OUT_EN;
    ct_in.phase_err_ddeg = -123;

    CHECK(LOWER_CORDIC_TELEM_LEN == 50U);
    CHECK(lower_encode_cordic_telem(&ct_in, buf, sizeof(buf)) == LOWER_CORDIC_TELEM_LEN);
    CHECK(lower_parse_cordic_telem(buf, LOWER_CORDIC_TELEM_LEN, &ct_out) == LOWER_PARSE_OK);
    CHECK(ct_out.pos_nm == ct_in.pos_nm);
    CHECK(ct_out.phase_err_ddeg == -123);
    CHECK((ct_out.signal_quality & LOWER_SIG_PHASE_VALID) != 0U);
    ct_in.phase_err_ddeg = 45;
    CHECK(lower_encode_cordic_telem(&ct_in, buf, sizeof(buf)) == LOWER_CORDIC_TELEM_LEN);
    CHECK(lower_parse_cordic_telem(buf, LOWER_CORDIC_TELEM_LEN, &ct_out) == LOWER_PARSE_OK);
    CHECK(ct_out.phase_err_ddeg == 45);
    buf[46] ^= 0x01U;
    CHECK(lower_parse_cordic_telem(buf, LOWER_CORDIC_TELEM_LEN, &ct_out) == LOWER_PARSE_BAD_CRC);
}

int main(void)
{
    test_crc();
    test_sign_extend();
    test_fifo_roundtrip();
    test_fifo_empty();
    test_bad_count();
    test_seq_wrap();
    test_latest_and_power();
    test_code_to_uv();
    test_encoder_and_ttl_wave();
    if (s_failures != 0) {
        fprintf(stderr, "%d check(s) failed\n", s_failures);
        return EXIT_FAILURE;
    }
    printf("lower_link_protocol: all tests passed\n");
    return EXIT_SUCCESS;
}
