#ifndef KS_FW_VERIFY_H
#define KS_FW_VERIFY_H

/*
 * Compact pure-C99 SHA-256 + NIST P-256 ECDSA verifier + KSSG trailer checker.
 *
 * Design guarantees:
 *   - 0 bytes of static/global mutable RAM (all state lives on stack)
 *   - Zero heap allocation
 *   - Zero external library dependencies (shared by STM32 BL, STM32 App, PC Guard DLL)
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define KS_KSSG_MAGIC           0x4753534BU  /* "KSSG" LE */
#define KS_KSSG_VERSION         1U
#define KS_KSSG_TRAILER_LEN     112U
#define KS_KSSG_SIGNED_HDR_LEN  48U

#define KS_KSSG_TARGET_STM32    1U
#define KS_KSSG_TARGET_ESP32    2U
#define KS_KSSG_TARGET_PC_MAN   3U

/* Streaming SHA-256 context (stack-only, 108 bytes). */
typedef struct {
    uint32_t state[8];
    uint64_t bitlen;
    uint8_t  buf[64];
    uint32_t buflen;
} ks_sha256_ctx_t;

void ks_sha256_init(ks_sha256_ctx_t *ctx);
void ks_sha256_update(ks_sha256_ctx_t *ctx, const uint8_t *data, size_t len);
void ks_sha256_final(ks_sha256_ctx_t *ctx, uint8_t out[32]);
void ks_sha256(const uint8_t *data, size_t len, uint8_t out[32]);

/*
 * Verify an ECDSA-P256 raw signature (R||S big-endian, 64 B) over a 32-byte
 * SHA-256 digest using uncompressed public key coordinates (X||Y BE, 64 B).
 */
bool ks_ecdsa_p256_verify_hash(const uint8_t pubkey_xy[64],
                               const uint8_t hash[32],
                               const uint8_t sig_rs[64]);

/* Convenience wrapper: computes SHA-256(msg, msg_len) then verifies ECDSA-P256. */
bool ks_ecdsa_p256_verify_msg(const uint8_t pubkey_xy[64],
                              const uint8_t *msg,
                              size_t msg_len,
                              const uint8_t sig_rs[64]);

/*
 * Verify a complete image ending with the 112-byte KSSG trailer:
 *   1. Check magic == KS_KSSG_MAGIC, version == 1, target == expected_target.
 *   2. Check payload_len == total_len - 112.
 *   3. Check SHA-256(image[0..payload_len]) == trailer[16..48].
 *   4. Check ECDSA-P256(pubkey_xy, SHA-256(trailer[0..48]), trailer[48..112]).
 * Optionally writes trailer fw_ver into *out_fw_ver.
 */
bool ks_verify_kssg_image(const uint8_t *image,
                          size_t total_len,
                          uint16_t expected_target,
                          const uint8_t pubkey_xy[64],
                          uint32_t *out_fw_ver);

#ifdef __cplusplus
}
#endif

#endif /* KS_FW_VERIFY_H */
