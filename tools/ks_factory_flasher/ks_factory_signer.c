/*
 * KS Factory Flasher — Native Anti-Tamper Guard, Vault Signer & Single-Unit Gate.
 *
 * Exports:
 *   ks_factory_verify_dir(app_dir)
 *     Verifies ECDSA-P256 signed ks_factory_integrity.json + SHA-256 of every file.
 *   ks_factory_decrypt_ksc(enc, enc_len, out_plain, out_cap, out_len)
 *     Decrypts encrypted bytecode container ks_factory_app.ksc ("KSC1") in RAM.
 *   ks_factory_decrypt_vault(enc, enc_len, out_plain, out_cap, out_len)
 *     Decrypts encrypted signing key vault ks_factory_vault.ksv ("KSV1") in RAM.
 *   ks_factory_gate_check_and_latch(uid12, is_rma)
 *     Native single-unit gate: forbids issuing twice for the latched UID without
 *     a physical unplug event (or explicit supervisor RMA override is_rma == 1).
 *   ks_factory_gate_reset_on_unplug()
 *     Clears the physical unplug latch when the previous board is removed.
 *   ks_guard_verify_sig / ks_guard_ecdh_public / ks_guard_ecdh_shared / ks_guard_verify_license
 *     Compatible aliases so ks_updater.py reuses this DLL directly via sys._ks_guard_dll.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define KS_API __declspec(dllexport)
#else
#define KS_API
#endif

#include "ks_factory_key.h"
#include "ks_fw_verify.h"
#include "ks_sign_pubkey.h"
#include "lower_link_crypto.h"

#define KSC_HDR_LEN 24U  /* "KSC1"(4) + ver(2) + nmods(2) + nonce(12) + plain_len(4) */
#define KSV_HDR_LEN 24U  /* "KSV1"(4) + ver(2) + flags(2) + nonce(12) + plain_len(4) */
#define KS_TAG_LEN  16U

/* Native single-unit issuance latch state */
static int     g_latch_active = 0;
static uint8_t g_latch_uid[12];

static uint16_t f_rd_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static uint32_t f_rd_u32_le(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) |
           ((uint32_t)p[3] << 24U);
}

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static bool hex_to_bytes32(const char *hex, uint8_t out[32])
{
    for (int i = 0; i < 32; ++i) {
        int hi = hex_nibble(hex[i * 2]);
        int lo = hex_nibble(hex[i * 2 + 1]);
        if (hi < 0 || lo < 0) return false;
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    return true;
}

static bool ct_eq32(const uint8_t a[32], const uint8_t b[32])
{
    uint8_t d = 0U;
    for (int i = 0; i < 32; ++i) d |= (uint8_t)(a[i] ^ b[i]);
    return d == 0U;
}

static void zero_mem(volatile uint8_t *p, size_t n)
{
    for (size_t i = 0U; i < n; ++i) p[i] = 0U;
}

static uint8_t *read_entire_file(const char *path, size_t *out_len, size_t max_len)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) return NULL;
    if (fseek(fp, 0, SEEK_END) != 0) { fclose(fp); return NULL; }
    long sz = ftell(fp);
    if (sz < 0 || (size_t)sz > max_len) { fclose(fp); return NULL; }
    if (fseek(fp, 0, SEEK_SET) != 0) { fclose(fp); return NULL; }
    uint8_t *buf = (uint8_t *)malloc((size_t)sz + 1U);
    if (!buf) { fclose(fp); return NULL; }
    size_t got = (sz > 0) ? fread(buf, 1, (size_t)sz, fp) : 0U;
    fclose(fp);
    if (got != (size_t)sz) { free(buf); return NULL; }
    buf[sz] = '\0';
    *out_len = (size_t)sz;
    return buf;
}

static bool hash_file_sha256(const char *path, uint8_t out[32])
{
    FILE *fp = fopen(path, "rb");
    if (!fp) return false;
    ks_sha256_ctx_t ctx;
    ks_sha256_init(&ctx);
    uint8_t buf[8192];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), fp)) > 0U) {
        ks_sha256_update(&ctx, buf, n);
    }
    bool io_err = (ferror(fp) != 0);
    fclose(fp);
    if (io_err) return false;
    ks_sha256_final(&ctx, out);
    return true;
}

static void derive_ksc_key(uint8_t out[32])
{
    const uint8_t m = KS_FACTORY_KSC_SEED;
    for (int i = 0; i < 32; ++i) {
        const uint8_t s0 = (uint8_t)(k_ks_fac_ksc_share0[i] ^ (uint8_t)(m + (uint8_t)(i * 19U)));
        const uint8_t s1 = (uint8_t)(k_ks_fac_ksc_share1[i] ^ (uint8_t)(m ^ (uint8_t)(i * 29U)));
        out[i] = (uint8_t)(s0 ^ s1);
    }
}

static void derive_vault_key(uint8_t out[32])
{
    const uint8_t m = KS_FACTORY_VLT_SEED;
    for (int i = 0; i < 32; ++i) {
        const uint8_t v0 = (uint8_t)(k_ks_fac_vlt_share0[i] ^ (uint8_t)(m + (uint8_t)(i * 13U)));
        const uint8_t v1 = (uint8_t)(k_ks_fac_vlt_share1[i] ^ (uint8_t)(m ^ (uint8_t)(i * 37U)));
        out[i] = (uint8_t)(v0 ^ v1);
    }
}

static int decrypt_container(const char magic4[4],
                             void (*derive_fn)(uint8_t[32]),
                             const uint8_t *enc,
                             size_t enc_len,
                             uint8_t *out_plain,
                             size_t out_cap,
                             size_t *out_len)
{
    if (!enc || !out_plain || !out_len || enc_len < (KSC_HDR_LEN + KS_TAG_LEN)) {
        return 0;
    }
    if (memcmp(enc, magic4, 4) != 0 || f_rd_u16_le(&enc[4]) != 1U) {
        return 0;
    }
    const uint32_t plain_len = f_rd_u32_le(&enc[20]);
    if (enc_len != (size_t)KSC_HDR_LEN + (size_t)plain_len + KS_TAG_LEN) {
        return 0;
    }
    if ((size_t)plain_len > out_cap) {
        return 0;
    }
    uint8_t key[32];
    derive_fn(key);
    const bool ok = lower_chacha20_poly1305_decrypt(
        key,
        &enc[8],
        enc, KSC_HDR_LEN,
        &enc[KSC_HDR_LEN],
        plain_len,
        &enc[KSC_HDR_LEN + plain_len],
        out_plain);
    zero_mem(key, sizeof(key));
    if (!ok) {
        zero_mem(out_plain, out_cap);
        return 0;
    }
    *out_len = plain_len;
    return 1;
}

/* Compatible aliases for ks_updater.py */
KS_API int ks_guard_verify_sig(const uint8_t *msg, size_t msg_len, const uint8_t *sig_rs)
{
    if (!msg || !sig_rs) return 0;
    return ks_ecdsa_p256_verify_msg(k_ks_sign_pubkey_xy, msg, msg_len, sig_rs) ? 1 : 0;
}

KS_API int ks_guard_ecdh_public(const uint8_t *priv_be, uint8_t *pub_xy)
{
    if (!priv_be || !pub_xy) return 0;
    return ks_ecdh_p256_public(priv_be, pub_xy) ? 1 : 0;
}

KS_API int ks_guard_ecdh_shared(const uint8_t *priv_be, const uint8_t *peer_pub_xy, uint8_t *shared_x)
{
    if (!priv_be || !peer_pub_xy || !shared_x) return 0;
    return ks_ecdh_p256_shared(priv_be, peer_pub_xy, shared_x) ? 1 : 0;
}

KS_API int ks_guard_verify_license(const uint8_t *lic, size_t lic_len, const uint8_t *uid12, uint32_t *out_perms)
{
    if (!lic || !uid12) return 0;
    return ks_verify_device_license(lic, lic_len, uid12, k_ks_sign_pubkey_xy, out_perms) ? 1 : 0;
}

KS_API int ks_factory_decrypt_ksc(const uint8_t *enc,
                                  size_t enc_len,
                                  uint8_t *out_plain,
                                  size_t out_cap,
                                  size_t *out_len)
{
    return decrypt_container("KSC1", derive_ksc_key, enc, enc_len, out_plain, out_cap, out_len);
}

KS_API int ks_factory_decrypt_vault(const uint8_t *enc,
                                    size_t enc_len,
                                    uint8_t *out_plain,
                                    size_t out_cap,
                                    size_t *out_len)
{
    return decrypt_container("KSV1", derive_vault_key, enc, enc_len, out_plain, out_cap, out_len);
}

KS_API int ks_factory_gate_check_and_latch(const uint8_t *uid12, int is_rma)
{
    if (!uid12) return 0;
    uint8_t any = 0U;
    for (int i = 0; i < 12; ++i) any |= uid12[i];
    if (any == 0U) return 0;

    if (g_latch_active && !is_rma) {
        return 0; /* Must physically unplug before issuing next unit */
    }
    memcpy(g_latch_uid, uid12, 12);
    g_latch_active = 1;
    return 1;
}

KS_API void ks_factory_gate_reset_on_unplug(void)
{
    g_latch_active = 0;
    zero_mem(g_latch_uid, sizeof(g_latch_uid));
}

KS_API int ks_factory_gate_is_latched(void)
{
    return g_latch_active;
}

KS_API int ks_factory_verify_dir(const char *app_dir)
{
    if (!app_dir || !app_dir[0]) return 0;

    char man_path[1024];
    char sig_path[1024];
    int n1 = snprintf(man_path, sizeof(man_path), "%s/ks_factory_integrity.json", app_dir);
    int n2 = snprintf(sig_path, sizeof(sig_path), "%s/ks_factory_integrity.sig", app_dir);
    if (n1 <= 0 || (size_t)n1 >= sizeof(man_path) || n2 <= 0 || (size_t)n2 >= sizeof(sig_path)) {
        return 0;
    }

    size_t man_len = 0U, sig_len = 0U;
    uint8_t *man = read_entire_file(man_path, &man_len, 1024U * 1024U);
    uint8_t *sig = read_entire_file(sig_path, &sig_len, 128U);
    if (!man || !sig || sig_len != 64U) {
        free(man);
        free(sig);
        return 0;
    }

    if (!ks_ecdsa_p256_verify_msg(k_ks_sign_pubkey_xy, man, man_len, sig)) {
        free(man);
        free(sig);
        return 0;
    }
    free(sig);

    int verified_count = 0;
    bool ok = true;
    const char *files_pos = strstr((const char *)man, "\"files\"");
    if (!files_pos) { free(man); return 0; }
    const char *cur = strchr(files_pos, '{');
    if (!cur) { free(man); return 0; }
    cur++;

    while (*cur) {
        const char *q1 = strchr(cur, '"');
        if (!q1) break;
        const char *end_brace = strchr(cur, '}');
        if (end_brace && end_brace < q1) break;

        const char *q2 = strchr(q1 + 1, '"');
        if (!q2) { ok = false; break; }
        size_t rlen = (size_t)(q2 - (q1 + 1));
        if (rlen == 0U || rlen > 512U) { ok = false; break; }
        char rel[520];
        memcpy(rel, q1 + 1, rlen);
        rel[rlen] = '\0';

        if (strstr(rel, "..") != NULL || rel[0] == '/' || rel[0] == '\\') {
            ok = false;
            break;
        }

        const char *colon = strchr(q2 + 1, ':');
        if (!colon) { ok = false; break; }
        const char *v1 = strchr(colon + 1, '"');
        if (!v1) { ok = false; break; }
        const char *v2 = strchr(v1 + 1, '"');
        if (!v2 || (v2 - (v1 + 1)) != 64) { ok = false; break; }

        uint8_t want_sha[32], got_sha[32];
        if (!hex_to_bytes32(v1 + 1, want_sha)) { ok = false; break; }

        char fpath[1600];
        int fn = snprintf(fpath, sizeof(fpath), "%s/%s", app_dir, rel);
        if (fn <= 0 || (size_t)fn >= sizeof(fpath)) { ok = false; break; }
        if (!hash_file_sha256(fpath, got_sha) || !ct_eq32(want_sha, got_sha)) {
            ok = false;
            break;
        }
        verified_count++;
        cur = v2 + 1;
    }

    free(man);
    /* Must verify at least exe, signer dll, ksc, and vault */
    return (ok && verified_count >= 4) ? 1 : 0;
}
