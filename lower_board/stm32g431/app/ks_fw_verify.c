/*
 * Compact pure-C99 SHA-256 + NIST P-256 ECDSA verifier (0 B static mutable RAM).
 *
 * Optimized for minimal Flash footprint so it fits cleanly inside the 16 KB
 * STM32G431 USB CDC Bootloader while verifying signatures in well under 0.5 s.
 */
#include "ks_fw_verify.h"

#include <string.h>

/* ---------------------------------------------------------------------------
 * Little-endian & big-endian helpers
 * ------------------------------------------------------------------------ */
static uint16_t rd_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static uint32_t rd_u32_le(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) |
           ((uint32_t)p[3] << 24U);
}

static uint32_t rd_u32_be(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24U) |
           ((uint32_t)p[1] << 16U) |
           ((uint32_t)p[2] << 8U) |
           ((uint32_t)p[3]);
}

static void wr_u32_be(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24U);
    p[1] = (uint8_t)(v >> 16U);
    p[2] = (uint8_t)(v >> 8U);
    p[3] = (uint8_t)(v);
}

static uint32_t rotr32(uint32_t x, unsigned n)
{
    return (x >> n) | (x << (32U - n));
}

static bool ct_eq(const uint8_t *a, const uint8_t *b, size_t n)
{
    uint8_t d = 0U;
    for (size_t i = 0U; i < n; ++i) {
        d |= (uint8_t)(a[i] ^ b[i]);
    }
    return d == 0U;
}

/* ---------------------------------------------------------------------------
 * Compact SHA-256 (FIPS 180-4)
 * ------------------------------------------------------------------------ */
static const uint32_t K_SHA256[64] = {
    0x428A2F98U, 0x71374491U, 0xB5C0FBCFU, 0xE9B5DBA5U,
    0x3956C25BU, 0x59F111F1U, 0x923F82A4U, 0xAB1C5ED5U,
    0xD807AA98U, 0x12835B01U, 0x243185BEU, 0x550C7DC3U,
    0x72BE5D74U, 0x80DEB1FEU, 0x9BDC06A7U, 0xC19BF174U,
    0xE49B69C1U, 0xEFBE4786U, 0x0FC19DC6U, 0x240CA1CCU,
    0x2DE92C6FU, 0x4A7484AAU, 0x5CB0A9DCU, 0x76F988DAU,
    0x983E5152U, 0xA831C66DU, 0xB00327C8U, 0xBF597FC7U,
    0xC6E00BF3U, 0xD5A79147U, 0x06CA6351U, 0x14292967U,
    0x27B70A85U, 0x2E1B2138U, 0x4D2C6DFCU, 0x53380D13U,
    0x650A7354U, 0x766A0ABBU, 0x81C2C92EU, 0x92722C85U,
    0xA2BFE8A1U, 0xA81A664BU, 0xC24B8B70U, 0xC76C51A3U,
    0xD192E819U, 0xD6990624U, 0xF40E3585U, 0x106AA070U,
    0x19A4C116U, 0x1E376C08U, 0x2748774CU, 0x34B0BCB5U,
    0x391C0CB3U, 0x4ED8AA4AU, 0x5B9CCA4FU, 0x682E6FF3U,
    0x748F82EEU, 0x78A5636FU, 0x84C87814U, 0x8CC70208U,
    0x90BEFFFAU, 0xA4506CEBU, 0xBEF9A3F7U, 0xC67178F2U
};

static void sha256_transform(uint32_t state[8], const uint8_t block[64])
{
    uint32_t w[16];
    uint32_t s[8];
    for (unsigned i = 0U; i < 16U; ++i) {
        w[i] = rd_u32_be(&block[i * 4U]);
    }
    memcpy(s, state, sizeof(s));
    for (unsigned i = 0U; i < 64U; ++i) {
        uint32_t wi;
        if (i < 16U) {
            wi = w[i];
        } else {
            const uint32_t a = w[(i + 1U) & 15U];
            const uint32_t b = w[(i + 14U) & 15U];
            const uint32_t s0 = rotr32(a, 7U) ^ rotr32(a, 18U) ^ (a >> 3U);
            const uint32_t s1 = rotr32(b, 17U) ^ rotr32(b, 19U) ^ (b >> 10U);
            wi = w[i & 15U] = w[i & 15U] + s0 + w[(i + 9U) & 15U] + s1;
        }
        const uint32_t S1 = rotr32(s[4], 6U) ^ rotr32(s[4], 11U) ^ rotr32(s[4], 25U);
        const uint32_t ch = (s[4] & s[5]) ^ ((~s[4]) & s[6]);
        const uint32_t t1 = s[7] + S1 + ch + K_SHA256[i] + wi;
        const uint32_t S0 = rotr32(s[0], 2U) ^ rotr32(s[0], 13U) ^ rotr32(s[0], 22U);
        const uint32_t mj = (s[0] & s[1]) ^ (s[0] & s[2]) ^ (s[1] & s[2]);
        const uint32_t t2 = S0 + mj;

        s[7] = s[6];
        s[6] = s[5];
        s[5] = s[4];
        s[4] = s[3] + t1;
        s[3] = s[2];
        s[2] = s[1];
        s[1] = s[0];
        s[0] = t1 + t2;
    }
    for (unsigned i = 0U; i < 8U; ++i) {
        state[i] += s[i];
    }
}

void ks_sha256_init(ks_sha256_ctx_t *ctx)
{
    static const uint32_t k_iv[8] = {
        0x6A09E667U, 0xBB67AE85U, 0x3C6EF372U, 0xA54FF53AU,
        0x510E527FU, 0x9B05688CU, 0x1F83D9ABU, 0x5BE0CD19U
    };
    memcpy(ctx->state, k_iv, sizeof(k_iv));
    ctx->bitlen = 0ULL;
    ctx->buflen = 0U;
}

void ks_sha256_update(ks_sha256_ctx_t *ctx, const uint8_t *data, size_t len)
{
    ctx->bitlen += ((uint64_t)len) << 3U;
    while (len > 0U) {
        size_t take = 64U - ctx->buflen;
        if (take > len) {
            take = len;
        }
        memcpy(&ctx->buf[ctx->buflen], data, take);
        ctx->buflen += (uint32_t)take;
        data += take;
        len -= take;
        if (ctx->buflen == 64U) {
            sha256_transform(ctx->state, ctx->buf);
            ctx->buflen = 0U;
        }
    }
}

void ks_sha256_final(ks_sha256_ctx_t *ctx, uint8_t out[32])
{
    ctx->buf[ctx->buflen++] = 0x80U;
    if (ctx->buflen > 56U) {
        while (ctx->buflen < 64U) {
            ctx->buf[ctx->buflen++] = 0U;
        }
        sha256_transform(ctx->state, ctx->buf);
        ctx->buflen = 0U;
    }
    while (ctx->buflen < 56U) {
        ctx->buf[ctx->buflen++] = 0U;
    }
    wr_u32_be(&ctx->buf[56], (uint32_t)(ctx->bitlen >> 32U));
    wr_u32_be(&ctx->buf[60], (uint32_t)(ctx->bitlen));
    sha256_transform(ctx->state, ctx->buf);
    for (unsigned i = 0U; i < 8U; ++i) {
        wr_u32_be(&out[i * 4U], ctx->state[i]);
    }
}

void ks_sha256(const uint8_t *data, size_t len, uint8_t out[32])
{
    ks_sha256_ctx_t ctx;
    ks_sha256_init(&ctx);
    ks_sha256_update(&ctx, data, len);
    ks_sha256_final(&ctx, out);
}

/* ---------------------------------------------------------------------------
 * NIST P-256 ECDSA verification (8 x uint32_t little-endian limbs)
 * ------------------------------------------------------------------------ */
typedef uint32_t u256[8];

static const u256 P256_P = {
    0xFFFFFFFFU, 0xFFFFFFFFU, 0xFFFFFFFFU, 0x00000000U,
    0x00000000U, 0x00000000U, 0x00000001U, 0xFFFFFFFFU
};

static const u256 P256_N = {
    0xFC632551U, 0xF3B9CAC2U, 0xA7179E84U, 0xBCE6FAADU,
    0xFFFFFFFFU, 0xFFFFFFFFU, 0x00000000U, 0xFFFFFFFFU
};

static const u256 P256_GX = {
    0xD898C296U, 0xF4A13945U, 0x2DEB33A0U, 0x77037D81U,
    0x63A440F2U, 0xF8BCE6E5U, 0xE12C4247U, 0x6B17D1F2U
};

static const u256 P256_GY = {
    0x37BF51F5U, 0xCBB64068U, 0x6B315ECEU, 0x2BCE3357U,
    0x7C0F9E16U, 0x8EE7EB4AU, 0xFE1A7F9BU, 0x4FE342E2U
};

static const u256 P256_B = {
    0x27D2604BU, 0x3BCE3C3EU, 0xCC53B0F6U, 0x651D06B0U,
    0x769886BCU, 0xB3EBBD55U, 0xAA3A93E7U, 0x5AC635D8U
};

static void bn_copy(u256 r, const u256 a)
{
    memcpy(r, a, sizeof(u256));
}

static void bn_zero(u256 r)
{
    memset(r, 0, sizeof(u256));
}

static bool bn_is_zero(const u256 a)
{
    uint32_t v = 0U;
    for (unsigned i = 0U; i < 8U; ++i) {
        v |= a[i];
    }
    return v == 0U;
}

static void bn_from_be(u256 r, const uint8_t b[32])
{
    for (unsigned i = 0U; i < 8U; ++i) {
        r[7U - i] = rd_u32_be(&b[i * 4U]);
    }
}

static void bn_to_be(uint8_t b[32], const u256 a)
{
    for (unsigned i = 0U; i < 8U; ++i) {
        wr_u32_be(&b[i * 4U], a[7U - i]);
    }
}

static int bn_cmp(const u256 a, const u256 b)
{
    for (int i = 7; i >= 0; --i) {
        if (a[i] != b[i]) {
            return (a[i] > b[i]) ? 1 : -1;
        }
    }
    return 0;
}

static uint32_t bn_add_raw(u256 r, const u256 a, const u256 b)
{
    uint64_t carry = 0ULL;
    for (unsigned i = 0U; i < 8U; ++i) {
        const uint64_t s = (uint64_t)a[i] + b[i] + carry;
        r[i] = (uint32_t)s;
        carry = s >> 32U;
    }
    return (uint32_t)carry;
}

static uint32_t bn_sub_raw(u256 r, const u256 a, const u256 b)
{
    int64_t borrow = 0;
    for (unsigned i = 0U; i < 8U; ++i) {
        const int64_t d = (int64_t)a[i] - b[i] - borrow;
        r[i] = (uint32_t)d;
        borrow = (d < 0) ? 1 : 0;
    }
    return (uint32_t)borrow;
}

static void mod_add(u256 r, const u256 a, const u256 b, const u256 m)
{
    if (bn_add_raw(r, a, b) || (bn_cmp(r, m) >= 0)) {
        (void)bn_sub_raw(r, r, m);
    }
}

static void mod_sub(u256 r, const u256 a, const u256 b, const u256 m)
{
    if (bn_sub_raw(r, a, b)) {
        (void)bn_add_raw(r, r, m);
    }
}

/* Generic double-and-add mul mod n (only invoked a few times per verify). */
static void n_mul(u256 r, const u256 a, const u256 b)
{
    u256 acc, dbl;
    bn_zero(acc);
    bn_copy(dbl, a);
    for (unsigned i = 0U; i < 256U; ++i) {
        if ((b[i >> 5U] >> (i & 31U)) & 1U) {
            mod_add(acc, acc, dbl, P256_N);
        }
        mod_add(dbl, dbl, dbl, P256_N);
    }
    bn_copy(r, acc);
}

/* Fast schoolbook 8x8 -> 512-bit + iterative 2^256 ≡ 2^224-2^192-2^96+1 fold mod P. */
static void fe_mul(u256 r, const u256 a, const u256 b)
{
    int64_t t[18];
    memset(t, 0, sizeof(t));
    for (unsigned i = 0U; i < 8U; ++i) {
        uint64_t carry = 0ULL;
        for (unsigned j = 0U; j < 8U; ++j) {
            const uint64_t p = (uint64_t)a[i] * b[j] + (uint64_t)t[i + j] + carry;
            t[i + j] = (int64_t)(uint32_t)p;
            carry = p >> 32U;
        }
        t[i + 8U] += (int64_t)carry;
    }

    for (unsigned pass = 0U; pass < 8U; ++pass) {
        bool any_hi = false;
        for (int i = 16; i >= 8; --i) {
            const int64_t c = t[i];
            if (c != 0) {
                any_hi = true;
                const int k = i - 8;
                t[i] = 0;
                t[k + 0] += c;
                t[k + 3] -= c;
                t[k + 6] -= c;
                t[k + 7] += c;
            }
        }
        /* Propagate signed carries in 32-bit limbs (floor division by 2^32) */
        int64_t carry = 0;
        for (int i = 0; i < 16; ++i) {
            const int64_t v = t[i] + carry;
            const int64_t lo = (int64_t)((uint64_t)v & 0xFFFFFFFFULL);
            t[i] = lo;
            carry = (v - lo) / 4294967296LL;
        }
        t[16] += carry;
        if (!any_hi && (t[16] == 0)) {
            break;
        }
    }

    /* Extract 8 limbs and normalize into [0, P) */
    for (unsigned i = 0U; i < 8U; ++i) {
        r[i] = (uint32_t)t[i];
    }
    int64_t top = t[8];
    /* Note: carry propagation left t[0..7] >= 0; top can be -1..+2 */
    while (top < 0) {
        top += (int64_t)bn_add_raw(r, r, P256_P);
    }
    while ((top > 0) || (bn_cmp(r, P256_P) >= 0)) {
        top -= (int64_t)bn_sub_raw(r, r, P256_P);
    }
}

static void fe_sqr(u256 r, const u256 a)
{
    fe_mul(r, a, a);
}

static void fe_add(u256 r, const u256 a, const u256 b)
{
    mod_add(r, a, b, P256_P);
}

static void fe_sub(u256 r, const u256 a, const u256 b)
{
    mod_sub(r, a, b, P256_P);
}

/* Modular inverse via Fermat's little theorem: a^(m-2) mod m. */
static void mod_inv(u256 r, const u256 a, const u256 m, bool is_p)
{
    u256 exp, res, base;
    u256 two;
    bn_zero(two);
    two[0] = 2U;
    bn_sub_raw(exp, m, two);
    bn_zero(res);
    res[0] = 1U;
    bn_copy(base, a);
    for (unsigned i = 0U; i < 256U; ++i) {
        if ((exp[i >> 5U] >> (i & 31U)) & 1U) {
            if (is_p) {
                fe_mul(res, res, base);
            } else {
                n_mul(res, res, base);
            }
        }
        if (i < 255U) {
            if (is_p) {
                fe_sqr(base, base);
            } else {
                n_mul(base, base, base);
            }
        }
    }
    bn_copy(r, res);
}

typedef struct {
    u256 x;
    u256 y;
    u256 z;
    bool inf;
} ec_jac_t;

static void ec_double(ec_jac_t *p)
{
    if (p->inf || bn_is_zero(p->y)) {
        p->inf = true;
        return;
    }
    u256 s, m, t, u, y2;
    fe_sqr(y2, p->y);
    fe_mul(s, p->x, y2);
    fe_add(s, s, s);
    fe_add(s, s, s);         /* S = 4*X*Y^2 */

    fe_sqr(t, p->z);
    fe_sub(m, p->x, t);
    fe_add(u, p->x, t);
    fe_mul(m, m, u);
    fe_add(u, m, m);
    fe_add(m, m, u);         /* M = 3*(X - Z^2)*(X + Z^2) since a = -3 */

    fe_sqr(p->x, m);
    fe_add(u, s, s);
    fe_sub(p->x, p->x, u);   /* X3 = M^2 - 2*S */

    fe_mul(p->z, p->y, p->z);
    fe_add(p->z, p->z, p->z);/* Z3 = 2*Y*Z */

    fe_sub(u, s, p->x);
    fe_mul(p->y, m, u);
    fe_sqr(t, y2);
    fe_add(t, t, t);
    fe_add(t, t, t);
    fe_add(t, t, t);         /* 8*Y^4 */
    fe_sub(p->y, p->y, t);   /* Y3 = M*(S - X3) - 8*Y^4 */
}

static void ec_add_affine(ec_jac_t *p, const u256 qx, const u256 qy)
{
    if (p->inf) {
        bn_copy(p->x, qx);
        bn_copy(p->y, qy);
        bn_zero(p->z);
        p->z[0] = 1U;
        p->inf = false;
        return;
    }
    u256 z2, u2, s2, h, r, h2, h3, u1h2;
    fe_sqr(z2, p->z);
    fe_mul(u2, qx, z2);
    fe_mul(s2, qy, z2);
    fe_mul(s2, s2, p->z);
    fe_sub(h, u2, p->x);
    fe_sub(r, s2, p->y);
    if (bn_is_zero(h)) {
        if (bn_is_zero(r)) {
            ec_double(p);
        } else {
            p->inf = true;
        }
        return;
    }
    fe_sqr(h2, h);
    fe_mul(h3, h2, h);
    fe_mul(u1h2, p->x, h2);

    fe_sqr(p->x, r);
    fe_sub(p->x, p->x, h3);
    fe_sub(p->x, p->x, u1h2);
    fe_sub(p->x, p->x, u1h2);

    fe_sub(u2, u1h2, p->x);
    fe_mul(u2, r, u2);
    fe_mul(s2, p->y, h3);
    fe_sub(p->y, u2, s2);

    fe_mul(p->z, p->z, h);
}

static bool ec_on_curve(const u256 x, const u256 y)
{
    if ((bn_cmp(x, P256_P) >= 0) || (bn_cmp(y, P256_P) >= 0)) {
        return false;
    }
    u256 lhs, rhs, t;
    fe_sqr(lhs, y);
    fe_sqr(rhs, x);
    fe_mul(rhs, rhs, x);
    fe_add(t, x, x);
    fe_add(t, t, x);
    fe_sub(rhs, rhs, t);
    fe_add(rhs, rhs, P256_B);
    return bn_cmp(lhs, rhs) == 0;
}

static void ec_mul_affine(ec_jac_t *out, const u256 k, const u256 px, const u256 py)
{
    out->inf = true;
    for (int i = 255; i >= 0; --i) {
        if (!out->inf) {
            ec_double(out);
        }
        if ((k[i >> 5] >> (i & 31)) & 1U) {
            ec_add_affine(out, px, py);
        }
    }
}

static bool ec_to_affine(const ec_jac_t *p, u256 ax, u256 ay)
{
    if (p->inf || bn_is_zero(p->z)) {
        return false;
    }
    u256 zi, zi2;
    mod_inv(zi, p->z, P256_P, true);
    fe_sqr(zi2, zi);
    fe_mul(ax, p->x, zi2);
    if (ay != NULL) {
        u256 zi3;
        fe_mul(zi3, zi2, zi);
        fe_mul(ay, p->y, zi3);
    }
    return true;
}

bool ks_ecdh_p256_public(const uint8_t priv_be[32], uint8_t pub_xy[64])
{
    if ((priv_be == NULL) || (pub_xy == NULL)) {
        return false;
    }
    u256 d, ax, ay;
    bn_from_be(d, priv_be);
    if (bn_is_zero(d) || (bn_cmp(d, P256_N) >= 0)) {
        return false;
    }
    ec_jac_t pt;
    ec_mul_affine(&pt, d, P256_GX, P256_GY);
    if (!ec_to_affine(&pt, ax, ay)) {
        return false;
    }
    bn_to_be(&pub_xy[0], ax);
    bn_to_be(&pub_xy[32], ay);
    return true;
}

bool ks_ecdh_p256_shared(const uint8_t priv_be[32],
                         const uint8_t peer_pub_xy[64],
                         uint8_t shared_x[32])
{
    if ((priv_be == NULL) || (peer_pub_xy == NULL) || (shared_x == NULL)) {
        return false;
    }
    u256 d, qx, qy, sx;
    bn_from_be(d, priv_be);
    bn_from_be(qx, &peer_pub_xy[0]);
    bn_from_be(qy, &peer_pub_xy[32]);
    if (bn_is_zero(d) || (bn_cmp(d, P256_N) >= 0) || !ec_on_curve(qx, qy)) {
        return false;
    }
    ec_jac_t pt;
    ec_mul_affine(&pt, d, qx, qy);
    if (!ec_to_affine(&pt, sx, NULL)) {
        return false;
    }
    bn_to_be(shared_x, sx);
    return true;
}

bool ks_ecdsa_p256_verify_hash(const uint8_t pubkey_xy[64],
                               const uint8_t hash[32],
                               const uint8_t sig_rs[64])
{
    u256 qx, qy, r, s, e, w, u1, u2;
    bn_from_be(qx, &pubkey_xy[0]);
    bn_from_be(qy, &pubkey_xy[32]);
    bn_from_be(r, &sig_rs[0]);
    bn_from_be(s, &sig_rs[32]);
    bn_from_be(e, hash);

    if (!ec_on_curve(qx, qy)) {
        return false;
    }
    if (bn_is_zero(r) || (bn_cmp(r, P256_N) >= 0) ||
        bn_is_zero(s) || (bn_cmp(s, P256_N) >= 0)) {
        return false;
    }
    if (bn_cmp(e, P256_N) >= 0) {
        (void)bn_sub_raw(e, e, P256_N);
    }

    mod_inv(w, s, P256_N, false);
    n_mul(u1, e, w);
    n_mul(u2, r, w);

    ec_jac_t res, p2;
    ec_mul_affine(&res, u1, P256_GX, P256_GY);
    ec_mul_affine(&p2, u2, qx, qy);

    if (res.inf && p2.inf) {
        return false;
    }
    if (!p2.inf) {
        u256 px, py;
        if (!ec_to_affine(&p2, px, py)) {
            return false;
        }
        ec_add_affine(&res, px, py);
    }
    u256 vx;
    if (!ec_to_affine(&res, vx, NULL)) {
        return false;
    }
    if (bn_cmp(vx, P256_N) >= 0) {
        (void)bn_sub_raw(vx, vx, P256_N);
    }
    return bn_cmp(vx, r) == 0;
}

bool ks_ecdsa_p256_verify_msg(const uint8_t pubkey_xy[64],
                              const uint8_t *msg,
                              size_t msg_len,
                              const uint8_t sig_rs[64])
{
    uint8_t digest[32];
    ks_sha256(msg, msg_len, digest);
    return ks_ecdsa_p256_verify_hash(pubkey_xy, digest, sig_rs);
}

bool ks_verify_kssg_image_uid(const uint8_t *image,
                              size_t total_len,
                              uint16_t expected_target,
                              const uint8_t pubkey_xy[64],
                              const uint8_t *device_uid_12,
                              uint32_t *out_fw_ver)
{
    if ((image == NULL) || (pubkey_xy == NULL)) {
        return false;
    }

    /* Try KSSG v2 (128 B trailer, supports optional 96-bit device UID binding) */
    if (total_len > KS_KSSG_TRAILER_LEN_V2) {
        const size_t plen2 = total_len - KS_KSSG_TRAILER_LEN_V2;
        const uint8_t *tr = image + plen2;
        if ((rd_u32_le(&tr[0]) == KS_KSSG_MAGIC) &&
            (rd_u16_le(&tr[4]) == KS_KSSG_VERSION_V2)) {
            const uint16_t tgt  = rd_u16_le(&tr[6]);
            const uint32_t fw_v = rd_u32_le(&tr[8]);
            const uint32_t plen = rd_u32_le(&tr[12]);
            if ((tgt != expected_target) || (plen != (uint32_t)plen2)) {
                return false;
            }
            uint8_t uid_or = 0U;
            for (unsigned i = 0U; i < 12U; ++i) {
                uid_or |= tr[16U + i];
            }
            if (uid_or != 0U) {
                if ((device_uid_12 == NULL) || !ct_eq(&tr[16], device_uid_12, 12U)) {
                    return false;
                }
            }
            uint8_t calc_sha[32];
            ks_sha256(image, plen2, calc_sha);
            if (!ct_eq(calc_sha, &tr[32], 32U)) {
                return false;
            }
            if (!ks_ecdsa_p256_verify_msg(pubkey_xy, tr, KS_KSSG_SIGNED_HDR_LEN_V2, &tr[64])) {
                return false;
            }
            if (out_fw_ver != NULL) {
                *out_fw_ver = fw_v;
            }
            return true;
        }
    }

    /* Fall back to legacy KSSG v1 (112 B trailer, universal) */
#ifdef KS_FW_VERIFY_NO_V1
    return false;
#else
    if (total_len <= KS_KSSG_TRAILER_LEN_V1) {
        return false;
    }
    const size_t payload_len = total_len - KS_KSSG_TRAILER_LEN_V1;
    const uint8_t *tr = image + payload_len;

    const uint32_t magic = rd_u32_le(&tr[0]);
    const uint16_t ver   = rd_u16_le(&tr[4]);
    const uint16_t tgt   = rd_u16_le(&tr[6]);
    const uint32_t fw_v  = rd_u32_le(&tr[8]);
    const uint32_t plen  = rd_u32_le(&tr[12]);

    if ((magic != KS_KSSG_MAGIC) || (ver != KS_KSSG_VERSION_V1) ||
        (tgt != expected_target) || (plen != (uint32_t)payload_len)) {
        return false;
    }

    uint8_t calc_sha[32];
    ks_sha256(image, payload_len, calc_sha);
    if (!ct_eq(calc_sha, &tr[16], 32U)) {
        return false;
    }

    if (!ks_ecdsa_p256_verify_msg(pubkey_xy, tr, KS_KSSG_SIGNED_HDR_LEN_V1, &tr[48])) {
        return false;
    }

    if (out_fw_ver != NULL) {
        *out_fw_ver = fw_v;
    }
    return true;
#endif
}

bool ks_verify_kssg_image(const uint8_t *image,
                          size_t total_len,
                          uint16_t expected_target,
                          const uint8_t pubkey_xy[64],
                          uint32_t *out_fw_ver)
{
    return ks_verify_kssg_image_uid(image, total_len, expected_target, pubkey_xy, NULL, out_fw_ver);
}

bool ks_verify_device_license(const uint8_t *lic,
                              size_t lic_len,
                              const uint8_t device_uid[12],
                              const uint8_t pubkey_xy[64],
                              uint32_t *out_perms)
{
    if ((lic == NULL) || (device_uid == NULL) || (pubkey_xy == NULL) || (lic_len != KS_LIC_LEN)) {
        return false;
    }
    if ((rd_u32_le(&lic[0]) != KS_LIC_MAGIC) || (rd_u16_le(&lic[4]) != KS_LIC_VERSION)) {
        return false;
    }
    if (!ct_eq(&lic[8], device_uid, 12U)) {
        return false;
    }
    if (!ks_ecdsa_p256_verify_msg(pubkey_xy, lic, KS_LIC_SIGNED_LEN, &lic[36])) {
        return false;
    }
    if (out_perms != NULL) {
        *out_perms = rd_u32_le(&lic[20]);
    }
    return true;
}
