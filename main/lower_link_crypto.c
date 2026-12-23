#include "lower_link_crypto.h"

#include <string.h>

/* ---------------------------------------------------------------------------
 * Little-endian load / store & constant-time helpers
 * ------------------------------------------------------------------------ */

static uint32_t load_le32(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void store_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void store_le64(uint8_t *p, uint64_t v)
{
    store_le32(p, (uint32_t)(v & 0xFFFFFFFFULL));
    store_le32(p + 4, (uint32_t)(v >> 32));
}

static uint32_t rotl32(uint32_t v, unsigned n)
{
    return (v << n) | (v >> (32U - n));
}

static bool ct_equal_16(const uint8_t a[16], const uint8_t b[16])
{
    uint8_t diff = 0U;
    unsigned i;
    for (i = 0U; i < 16U; ++i)
    {
        diff |= (uint8_t)(a[i] ^ b[i]);
    }
    return diff == 0U;
}

/* ---------------------------------------------------------------------------
 * RFC 8439 ChaCha20
 * ------------------------------------------------------------------------ */

#define CHACHA_QR(s, a, b, c, d)                     \
    do {                                             \
        (s)[a] += (s)[b]; (s)[d] ^= (s)[a]; (s)[d] = rotl32((s)[d], 16U); \
        (s)[c] += (s)[d]; (s)[b] ^= (s)[c]; (s)[b] = rotl32((s)[b], 12U); \
        (s)[a] += (s)[b]; (s)[d] ^= (s)[a]; (s)[d] = rotl32((s)[d], 8U);  \
        (s)[c] += (s)[d]; (s)[b] ^= (s)[c]; (s)[b] = rotl32((s)[b], 7U);  \
    } while (0)

static void chacha20_block(const uint8_t key[32],
                           uint32_t counter,
                           const uint8_t nonce[12],
                           uint8_t out[64])
{
    uint32_t state[16];
    uint32_t work[16];
    unsigned i;

    state[0]  = 0x61707865U; /* "expa" */
    state[1]  = 0x3320646EU; /* "nd 3" */
    state[2]  = 0x79622D32U; /* "2-by" */
    state[3]  = 0x6B206574U; /* "te k" */
    for (i = 0U; i < 8U; ++i)
    {
        state[4U + i] = load_le32(key + (i * 4U));
    }
    state[12] = counter;
    state[13] = load_le32(nonce + 0U);
    state[14] = load_le32(nonce + 4U);
    state[15] = load_le32(nonce + 8U);

    memcpy(work, state, sizeof(state));
    for (i = 0U; i < 10U; ++i)
    {
        /* Column rounds */
        CHACHA_QR(work, 0, 4, 8,  12);
        CHACHA_QR(work, 1, 5, 9,  13);
        CHACHA_QR(work, 2, 6, 10, 14);
        CHACHA_QR(work, 3, 7, 11, 15);
        /* Diagonal rounds */
        CHACHA_QR(work, 0, 5, 10, 15);
        CHACHA_QR(work, 1, 6, 11, 12);
        CHACHA_QR(work, 2, 7, 8,  13);
        CHACHA_QR(work, 3, 4, 9,  14);
    }

    for (i = 0U; i < 16U; ++i)
    {
        store_le32(out + (i * 4U), work[i] + state[i]);
    }
}

static void chacha20_xor(const uint8_t key[32],
                         uint32_t initial_counter,
                         const uint8_t nonce[12],
                         const uint8_t *in,
                         uint8_t *out,
                         size_t len)
{
    uint8_t ks[64];
    uint32_t counter = initial_counter;
    size_t offset = 0U;

    while (offset < len)
    {
        size_t chunk = len - offset;
        size_t i;
        if (chunk > 64U)
        {
            chunk = 64U;
        }
        chacha20_block(key, counter++, nonce, ks);
        for (i = 0U; i < chunk; ++i)
        {
            out[offset + i] = (uint8_t)(in[offset + i] ^ ks[i]);
        }
        offset += chunk;
    }
}

/* ---------------------------------------------------------------------------
 * RFC 8439 Poly1305 (32-bit 5x26-bit limb arithmetic, constant-time)
 * ------------------------------------------------------------------------ */

typedef struct
{
    uint32_t r[5];
    uint32_t h[5];
    uint32_t pad[4];
    uint8_t  buf[16];
    size_t   leftover;
} poly1305_ctx_t;

static void poly1305_init(poly1305_ctx_t *st, const uint8_t key[32])
{
    /* r &= 0x0ffffffc0ffffffc0ffffffc0fffffff split into 5 x 26-bit limbs */
    st->r[0] = (load_le32(key + 0U)) & 0x03FFFFFFU;
    st->r[1] = (load_le32(key + 3U) >> 2) & 0x03FFFF03U;
    st->r[2] = (load_le32(key + 6U) >> 4) & 0x03FFC0FFU;
    st->r[3] = (load_le32(key + 9U) >> 6) & 0x03F03FFFU;
    st->r[4] = (load_le32(key + 12U) >> 8) & 0x000FFFFFU;

    st->h[0] = 0U;
    st->h[1] = 0U;
    st->h[2] = 0U;
    st->h[3] = 0U;
    st->h[4] = 0U;

    st->pad[0] = load_le32(key + 16U);
    st->pad[1] = load_le32(key + 20U);
    st->pad[2] = load_le32(key + 24U);
    st->pad[3] = load_le32(key + 28U);
    st->leftover = 0U;
}

static void poly1305_blocks(poly1305_ctx_t *st, const uint8_t *m, size_t bytes, bool final_block)
{
    const uint32_t hibit = final_block ? 0U : (1U << 24);
    const uint32_t r0 = st->r[0], r1 = st->r[1], r2 = st->r[2], r3 = st->r[3], r4 = st->r[4];
    const uint32_t s1 = r1 * 5U, s2 = r2 * 5U, s3 = r3 * 5U, s4 = r4 * 5U;
    uint32_t h0 = st->h[0], h1 = st->h[1], h2 = st->h[2], h3 = st->h[3], h4 = st->h[4];

    while (bytes >= 16U)
    {
        uint64_t d0, d1, d2, d3, d4;
        uint32_t c;

        h0 += (load_le32(m + 0U)) & 0x03FFFFFFU;
        h1 += (load_le32(m + 3U) >> 2) & 0x03FFFFFFU;
        h2 += (load_le32(m + 6U) >> 4) & 0x03FFFFFFU;
        h3 += (load_le32(m + 9U) >> 6) & 0x03FFFFFFU;
        h4 += (load_le32(m + 12U) >> 8) | hibit;

        d0 = ((uint64_t)h0 * r0) + ((uint64_t)h1 * s4) + ((uint64_t)h2 * s3) + ((uint64_t)h3 * s2) + ((uint64_t)h4 * s1);
        d1 = ((uint64_t)h0 * r1) + ((uint64_t)h1 * r0) + ((uint64_t)h2 * s4) + ((uint64_t)h3 * s3) + ((uint64_t)h4 * s2);
        d2 = ((uint64_t)h0 * r2) + ((uint64_t)h1 * r1) + ((uint64_t)h2 * r0) + ((uint64_t)h3 * s4) + ((uint64_t)h4 * s3);
        d3 = ((uint64_t)h0 * r3) + ((uint64_t)h1 * r2) + ((uint64_t)h2 * r1) + ((uint64_t)h3 * r0) + ((uint64_t)h4 * s4);
        d4 = ((uint64_t)h0 * r4) + ((uint64_t)h1 * r3) + ((uint64_t)h2 * r2) + ((uint64_t)h3 * r1) + ((uint64_t)h4 * r0);

        c = (uint32_t)(d0 >> 26); h0 = (uint32_t)d0 & 0x03FFFFFFU;
        d1 += c; c = (uint32_t)(d1 >> 26); h1 = (uint32_t)d1 & 0x03FFFFFFU;
        d2 += c; c = (uint32_t)(d2 >> 26); h2 = (uint32_t)d2 & 0x03FFFFFFU;
        d3 += c; c = (uint32_t)(d3 >> 26); h3 = (uint32_t)d3 & 0x03FFFFFFU;
        d4 += c; c = (uint32_t)(d4 >> 26); h4 = (uint32_t)d4 & 0x03FFFFFFU;
        h0 += c * 5U; c = h0 >> 26; h0 &= 0x03FFFFFFU;
        h1 += c;

        m += 16U;
        bytes -= 16U;
    }

    st->h[0] = h0;
    st->h[1] = h1;
    st->h[2] = h2;
    st->h[3] = h3;
    st->h[4] = h4;
}

static void poly1305_update(poly1305_ctx_t *st, const uint8_t *m, size_t bytes)
{
    if (bytes == 0U)
    {
        return;
    }
    if (st->leftover > 0U)
    {
        size_t want = 16U - st->leftover;
        if (want > bytes)
        {
            want = bytes;
        }
        memcpy(st->buf + st->leftover, m, want);
        bytes -= want;
        m += want;
        st->leftover += want;
        if (st->leftover < 16U)
        {
            return;
        }
        poly1305_blocks(st, st->buf, 16U, false);
        st->leftover = 0U;
    }

    if (bytes >= 16U)
    {
        const size_t full = bytes & ~(size_t)15U;
        poly1305_blocks(st, m, full, false);
        m += full;
        bytes -= full;
    }

    if (bytes > 0U)
    {
        memcpy(st->buf, m, bytes);
        st->leftover = bytes;
    }
}

static void poly1305_update_zero_pad16(poly1305_ctx_t *st, size_t len)
{
    static const uint8_t zeros[16] = {0};
    const size_t rem = len & 15U;
    if (rem != 0U)
    {
        poly1305_update(st, zeros, 16U - rem);
    }
}

static void poly1305_finish(poly1305_ctx_t *st, uint8_t mac[16])
{
    uint32_t h0, h1, h2, h3, h4, c;
    uint32_t g0, g1, g2, g3, g4, mask;
    uint64_t f;

    if (st->leftover > 0U)
    {
        size_t i = st->leftover;
        st->buf[i++] = 1U;
        while (i < 16U)
        {
            st->buf[i++] = 0U;
        }
        poly1305_blocks(st, st->buf, 16U, true);
    }

    h0 = st->h[0]; h1 = st->h[1]; h2 = st->h[2]; h3 = st->h[3]; h4 = st->h[4];
    c = h1 >> 26; h1 &= 0x03FFFFFFU;
    h2 += c; c = h2 >> 26; h2 &= 0x03FFFFFFU;
    h3 += c; c = h3 >> 26; h3 &= 0x03FFFFFFU;
    h4 += c; c = h4 >> 26; h4 &= 0x03FFFFFFU;
    h0 += c * 5U; c = h0 >> 26; h0 &= 0x03FFFFFFU;
    h1 += c;

    /* Compute h + -p */
    g0 = h0 + 5U; c = g0 >> 26; g0 &= 0x03FFFFFFU;
    g1 = h1 + c;  c = g1 >> 26; g1 &= 0x03FFFFFFU;
    g2 = h2 + c;  c = g2 >> 26; g2 &= 0x03FFFFFFU;
    g3 = h3 + c;  c = g3 >> 26; g3 &= 0x03FFFFFFU;
    g4 = h4 + c - (1U << 26);

    /* Select h if h < p, else g = h - p */
    mask = (g4 >> 31) - 1U;
    g0 &= mask; g1 &= mask; g2 &= mask; g3 &= mask; g4 &= mask;
    mask = ~mask;
    h0 = (h0 & mask) | g0;
    h1 = (h1 & mask) | g1;
    h2 = (h2 & mask) | g2;
    h3 = (h3 & mask) | g3;
    h4 = (h4 & mask) | g4;

    /* Pack limbs into 4 x 32-bit words and add pad (mod 2^128) */
    h0 = (h0)       | (h1 << 26);
    h1 = (h1 >> 6)  | (h2 << 20);
    h2 = (h2 >> 12) | (h3 << 14);
    h3 = (h3 >> 18) | (h4 << 8);

    f = (uint64_t)h0 + st->pad[0];                h0 = (uint32_t)f;
    f = (uint64_t)h1 + st->pad[1] + (f >> 32);    h1 = (uint32_t)f;
    f = (uint64_t)h2 + st->pad[2] + (f >> 32);    h2 = (uint32_t)f;
    f = (uint64_t)h3 + st->pad[3] + (f >> 32);    h3 = (uint32_t)f;

    store_le32(mac + 0U, h0);
    store_le32(mac + 4U, h1);
    store_le32(mac + 8U, h2);
    store_le32(mac + 12U, h3);
}

/* ---------------------------------------------------------------------------
 * RFC 8439 ChaCha20-Poly1305 AEAD
 * ------------------------------------------------------------------------ */

static void compute_aead_tag(const uint8_t key[32],
                             const uint8_t nonce[12],
                             const uint8_t *aad, size_t aad_len,
                             const uint8_t *cipher, size_t len,
                             uint8_t tag[16])
{
    uint8_t otk_block[64];
    uint8_t lens[16];
    poly1305_ctx_t poly;

    chacha20_block(key, 0U, nonce, otk_block);
    poly1305_init(&poly, otk_block);

    if ((aad != NULL) && (aad_len > 0U))
    {
        poly1305_update(&poly, aad, aad_len);
        poly1305_update_zero_pad16(&poly, aad_len);
    }
    if ((cipher != NULL) && (len > 0U))
    {
        poly1305_update(&poly, cipher, len);
        poly1305_update_zero_pad16(&poly, len);
    }
    store_le64(lens, (uint64_t)aad_len);
    store_le64(lens + 8U, (uint64_t)len);
    poly1305_update(&poly, lens, sizeof(lens));
    poly1305_finish(&poly, tag);
}

void lower_chacha20_poly1305_encrypt(const uint8_t key[LOWER_SEC_KEY_LEN],
                                     const uint8_t nonce[LOWER_SEC_NONCE_LEN],
                                     const uint8_t *aad, size_t aad_len,
                                     const uint8_t *plain, size_t len,
                                     uint8_t *cipher,
                                     uint8_t tag[LOWER_SEC_TAG_LEN])
{
    if (len > 0U)
    {
        chacha20_xor(key, 1U, nonce, plain, cipher, len);
    }
    compute_aead_tag(key, nonce, aad, aad_len, cipher, len, tag);
}

bool lower_chacha20_poly1305_decrypt(const uint8_t key[LOWER_SEC_KEY_LEN],
                                     const uint8_t nonce[LOWER_SEC_NONCE_LEN],
                                     const uint8_t *aad, size_t aad_len,
                                     const uint8_t *cipher, size_t len,
                                     const uint8_t tag[LOWER_SEC_TAG_LEN],
                                     uint8_t *plain)
{
    uint8_t expected[LOWER_SEC_TAG_LEN];

    compute_aead_tag(key, nonce, aad, aad_len, cipher, len, expected);
    if (!ct_equal_16(expected, tag))
    {
        return false;
    }
    if (len > 0U)
    {
        chacha20_xor(key, 1U, nonce, cipher, plain, len);
    }
    return true;
}

/* ---------------------------------------------------------------------------
 * Session KDF, HELLO handshake & Encrypted I2C Envelope
 * ------------------------------------------------------------------------ */

static void build_nonce(uint32_t dir_domain, uint32_t salt, uint32_t seq, uint8_t nonce[12])
{
    store_le32(nonce + 0U, dir_domain);
    store_le32(nonce + 4U, salt);
    store_le32(nonce + 8U, seq);
}

void lower_sec_get_master_key(uint8_t out_key[LOWER_SEC_KEY_LEN])
{
    static const uint8_t k_master[LOWER_SEC_KEY_LEN] = LOWER_SEC_MASTER_KEY_INIT;
    memcpy(out_key, k_master, LOWER_SEC_KEY_LEN);
}

void lower_sec_derive_session(lower_sec_session_t *session,
                              const uint8_t master_key[LOWER_SEC_KEY_LEN],
                              uint32_t session_salt)
{
    uint8_t nonce[LOWER_SEC_NONCE_LEN];
    uint8_t block[64];

    if (session == NULL)
    {
        return;
    }
    build_nonce(LOWER_SEC_DIR_KDF, session_salt, 0U, nonce);
    chacha20_block(master_key, 1U, nonce, block);
    memcpy(session->session_key, block, LOWER_SEC_KEY_LEN);
    session->session_salt = session_salt;
    session->seq = 0U;
    session->established = true;
}

size_t lower_sec_encode_hello(const uint8_t master_key[LOWER_SEC_KEY_LEN],
                              uint8_t fw_version,
                              uint32_t session_salt,
                              uint8_t out[LOWER_SEC_HELLO_LEN])
{
    uint8_t nonce[LOWER_SEC_NONCE_LEN];

    if ((master_key == NULL) || (out == NULL))
    {
        return 0U;
    }
    out[0] = LOWER_SEC_HELLO_MAGIC;
    out[1] = LOWER_SEC_HELLO_VER;
    out[2] = fw_version;
    out[3] = 0U;
    store_le32(out + 4U, session_salt);
    build_nonce(LOWER_SEC_DIR_HELLO, session_salt, (uint32_t)fw_version, nonce);
    compute_aead_tag(master_key, nonce, out, LOWER_SEC_HELLO_BODY_LEN,
                     NULL, 0U, out + LOWER_SEC_HELLO_BODY_LEN);
    return LOWER_SEC_HELLO_LEN;
}

bool lower_sec_verify_hello(const uint8_t master_key[LOWER_SEC_KEY_LEN],
                            const uint8_t in[LOWER_SEC_HELLO_LEN],
                            uint8_t *out_fw_version,
                            uint32_t *out_session_salt)
{
    uint8_t nonce[LOWER_SEC_NONCE_LEN];
    uint8_t expected[LOWER_SEC_TAG_LEN];
    uint32_t salt;

    if ((master_key == NULL) || (in == NULL))
    {
        return false;
    }
    if ((in[0] != LOWER_SEC_HELLO_MAGIC) || (in[1] != LOWER_SEC_HELLO_VER))
    {
        return false;
    }
    salt = load_le32(in + 4U);
    build_nonce(LOWER_SEC_DIR_HELLO, salt, (uint32_t)in[2], nonce);
    compute_aead_tag(master_key, nonce, in, LOWER_SEC_HELLO_BODY_LEN,
                     NULL, 0U, expected);
    if (!ct_equal_16(expected, in + LOWER_SEC_HELLO_BODY_LEN))
    {
        return false;
    }
    if (out_fw_version != NULL)
    {
        *out_fw_version = in[2];
    }
    if (out_session_salt != NULL)
    {
        *out_session_salt = salt;
    }
    return true;
}

size_t lower_sec_seal_frame(const lower_sec_session_t *session,
                            uint8_t flags,
                            uint32_t dir_domain,
                            uint32_t seq,
                            const uint8_t *plain,
                            size_t plain_len,
                            uint8_t *frame,
                            size_t frame_capacity)
{
    const size_t total = LOWER_SEC_OVERHEAD + plain_len;
    uint8_t nonce[LOWER_SEC_NONCE_LEN];

    if ((session == NULL) || !session->established || (frame == NULL) ||
        (plain_len > 0xFFFFU) || (frame_capacity < total) ||
        ((plain_len > 0U) && (plain == NULL)))
    {
        return 0U;
    }

    frame[0] = LOWER_REG_SEC_FRAME;
    frame[1] = flags;
    frame[2] = (uint8_t)(plain_len & 0xFFU);
    frame[3] = (uint8_t)(plain_len >> 8);
    store_le32(frame + 4U, seq);

    build_nonce(dir_domain, session->session_salt, seq, nonce);
    lower_chacha20_poly1305_encrypt(session->session_key, nonce,
                                    frame, LOWER_SEC_HDR_LEN,
                                    plain, plain_len,
                                    frame + LOWER_SEC_HDR_LEN,
                                    frame + LOWER_SEC_HDR_LEN + plain_len);
    return total;
}

bool lower_sec_open_frame(const lower_sec_session_t *session,
                          uint8_t expected_flags,
                          uint32_t dir_domain,
                          const uint8_t *frame,
                          size_t frame_len,
                          uint8_t *out_flags,
                          uint32_t *out_seq,
                          uint8_t *out_plain,
                          size_t out_capacity,
                          size_t *out_plain_len)
{
    uint16_t plain_len;
    uint32_t seq;
    uint8_t nonce[LOWER_SEC_NONCE_LEN];

    if ((session == NULL) || !session->established || (frame == NULL) ||
        (frame_len < LOWER_SEC_OVERHEAD))
    {
        return false;
    }
    if (frame[0] != LOWER_REG_SEC_FRAME)
    {
        return false;
    }
    if ((expected_flags != 0xFFU) && (frame[1] != expected_flags))
    {
        return false;
    }

    plain_len = (uint16_t)((uint16_t)frame[2] | ((uint16_t)frame[3] << 8));
    if ((frame_len < (size_t)(LOWER_SEC_OVERHEAD + plain_len)) ||
        (plain_len > out_capacity) ||
        ((plain_len > 0U) && (out_plain == NULL)))
    {
        return false;
    }

    seq = load_le32(frame + 4U);
    build_nonce(dir_domain, session->session_salt, seq, nonce);
    if (!lower_chacha20_poly1305_decrypt(session->session_key, nonce,
                                         frame, LOWER_SEC_HDR_LEN,
                                         frame + LOWER_SEC_HDR_LEN, plain_len,
                                         frame + LOWER_SEC_HDR_LEN + plain_len,
                                         out_plain))
    {
        return false;
    }

    if (out_flags != NULL)
    {
        *out_flags = frame[1];
    }
    if (out_seq != NULL)
    {
        *out_seq = seq;
    }
    if (out_plain_len != NULL)
    {
        *out_plain_len = plain_len;
    }
    return true;
}

/* ---------------------------------------------------------------------------
 * Official RFC 8439 Section 2.8.2 ChaCha20-Poly1305 KAT self-test
 * ------------------------------------------------------------------------ */

bool lower_link_crypto_self_test(void)
{
    static const uint8_t k_key[32] = {
        0x80U, 0x81U, 0x82U, 0x83U, 0x84U, 0x85U, 0x86U, 0x87U,
        0x88U, 0x89U, 0x8AU, 0x8BU, 0x8CU, 0x8DU, 0x8EU, 0x8FU,
        0x90U, 0x91U, 0x92U, 0x93U, 0x94U, 0x95U, 0x96U, 0x97U,
        0x98U, 0x99U, 0x9AU, 0x9BU, 0x9CU, 0x9DU, 0x9EU, 0x9FU,
    };
    static const uint8_t k_nonce[12] = {
        0x07U, 0x00U, 0x00U, 0x00U, 0x40U, 0x41U, 0x42U, 0x43U,
        0x44U, 0x45U, 0x46U, 0x47U,
    };
    static const uint8_t k_aad[12] = {
        0x50U, 0x51U, 0x52U, 0x53U, 0xC0U, 0xC1U, 0xC2U, 0xC3U,
        0xC4U, 0xC5U, 0xC6U, 0xC7U,
    };
    static const char k_plain_str[] =
        "Ladies and Gentlemen of the class of '99: If I could offer you only "
        "one tip for the future, sunscreen would be it.";
    const uint8_t *const k_plain = (const uint8_t *)k_plain_str;
    enum { k_plain_len = sizeof(k_plain_str) - 1U };
    static const uint8_t k_expected_cipher[114] = {
        0xD3U, 0x1AU, 0x8DU, 0x34U, 0x64U, 0x8EU, 0x60U, 0xDBU,
        0x7BU, 0x86U, 0xAFU, 0xBCU, 0x53U, 0xEFU, 0x7EU, 0xC2U,
        0xA4U, 0xADU, 0xEDU, 0x51U, 0x29U, 0x6EU, 0x08U, 0xFEU,
        0xA9U, 0xE2U, 0xB5U, 0xA7U, 0x36U, 0xEEU, 0x62U, 0xD6U,
        0x3DU, 0xBEU, 0xA4U, 0x5EU, 0x8CU, 0xA9U, 0x67U, 0x12U,
        0x82U, 0xFAU, 0xFBU, 0x69U, 0xDAU, 0x92U, 0x72U, 0x8BU,
        0x1AU, 0x71U, 0xDEU, 0x0AU, 0x9EU, 0x06U, 0x0BU, 0x29U,
        0x05U, 0xD6U, 0xA5U, 0xB6U, 0x7EU, 0xCDU, 0x3BU, 0x36U,
        0x92U, 0xDDU, 0xBDU, 0x7FU, 0x2DU, 0x77U, 0x8BU, 0x8CU,
        0x98U, 0x03U, 0xAEU, 0xE3U, 0x28U, 0x09U, 0x1BU, 0x58U,
        0xFAU, 0xB3U, 0x24U, 0xE4U, 0xFAU, 0xD6U, 0x75U, 0x94U,
        0x55U, 0x85U, 0x80U, 0x8BU, 0x48U, 0x31U, 0xD7U, 0xBCU,
        0x3FU, 0xF4U, 0xDEU, 0xF0U, 0x8EU, 0x4BU, 0x7AU, 0x9DU,
        0xE5U, 0x76U, 0xD2U, 0x65U, 0x86U, 0xCEU, 0xC6U, 0x4BU,
        0x61U, 0x16U,
    };
    static const uint8_t k_expected_tag[16] = {
        0x1AU, 0xE1U, 0x0BU, 0x59U, 0x4FU, 0x09U, 0xE2U, 0x6AU,
        0x7EU, 0x90U, 0x2EU, 0xCBU, 0xD0U, 0x60U, 0x06U, 0x91U,
    };

    uint8_t cipher[k_plain_len];
    uint8_t decrypted[k_plain_len];
    uint8_t tag[16];

    lower_chacha20_poly1305_encrypt(k_key, k_nonce, k_aad, sizeof(k_aad),
                                    k_plain, k_plain_len, cipher, tag);
    if (memcmp(cipher, k_expected_cipher, k_plain_len) != 0)
    {
        return false;
    }
    if (!ct_equal_16(tag, k_expected_tag))
    {
        return false;
    }
    if (!lower_chacha20_poly1305_decrypt(k_key, k_nonce, k_aad, sizeof(k_aad),
                                         cipher, k_plain_len, tag, decrypted))
    {
        return false;
    }
    if (memcmp(decrypted, k_plain, k_plain_len) != 0)
    {
        return false;
    }
    /* Flipping 1 bit of ciphertext MUST fail authentication */
    cipher[0] ^= 0x01U;
    if (lower_chacha20_poly1305_decrypt(k_key, k_nonce, k_aad, sizeof(k_aad),
                                        cipher, k_plain_len, tag, decrypted))
    {
        return false;
    }
    return true;
}
