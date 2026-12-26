#ifndef KS_FW_VERIFY_H
#define KS_FW_VERIFY_H

/*
 * Compact pure-C99 SHA-256 + NIST P-256 ECDSA/ECDH + KSSG v1/v2 + KSL1 license verifier.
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

#define KS_KSSG_MAGIC              0x4753534BU  /* "KSSG" LE */
#define KS_KSSG_VERSION_V1         1U
#define KS_KSSG_VERSION_V2         2U
#define KS_KSSG_VERSION            KS_KSSG_VERSION_V1
#define KS_KSSG_TRAILER_LEN_V1     112U
#define KS_KSSG_SIGNED_HDR_LEN_V1  48U
#define KS_KSSG_TRAILER_LEN_V2     128U
#define KS_KSSG_SIGNED_HDR_LEN_V2  64U
#define KS_KSSG_TRAILER_LEN        KS_KSSG_TRAILER_LEN_V1
#define KS_KSSG_SIGNED_HDR_LEN     KS_KSSG_SIGNED_HDR_LEN_V1

#define KS_KSSG_TARGET_STM32       1U
#define KS_KSSG_TARGET_ESP32       2U
#define KS_KSSG_TARGET_PC_MAN      3U

#define KS_LIC_MAGIC               0x314C534BU  /* "KSL1" LE */
#define KS_LIC_VERSION             1U
#define KS_LIC_LEN                 100U
#define KS_LIC_SIGNED_LEN          36U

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
 * Ephemeral ECDH-P256 key exchange (0 B static mutable RAM):
 *   - ks_ecdh_p256_public: computes Q = d * G (BE X||Y). Returns false if d invalid.
 *   - ks_ecdh_p256_shared: validates Q_peer on curve and computes (d * Q_peer).x (BE).
 */
bool ks_ecdh_p256_public(const uint8_t priv_be[32], uint8_t pub_xy[64]);
bool ks_ecdh_p256_shared(const uint8_t priv_be[32],
                         const uint8_t peer_pub_xy[64],
                         uint8_t shared_x[32]);

/*
 * Verify a complete image ending with either KSSG v2 (128 B, optional 96-bit
 * device UID binding) or KSSG v1 (112 B, legacy universal).
 * For v2: if target_uid[12] is non-zero, device_uid_12 MUST be non-NULL and match.
 */
bool ks_verify_kssg_image_uid(const uint8_t *image,
                              size_t total_len,
                              uint16_t expected_target,
                              const uint8_t pubkey_xy[64],
                              const uint8_t *device_uid_12,
                              uint32_t *out_fw_ver);

/* Backward-compatible wrapper (accepts universal v1/v2 images only). */
bool ks_verify_kssg_image(const uint8_t *image,
                          size_t total_len,
                          uint16_t expected_target,
                          const uint8_t pubkey_xy[64],
                          uint32_t *out_fw_ver);

/*
 * Verify a 100-byte KSL1 offline device license (.kslic) strictly bound to
 * the device's 96-bit factory hardware UID.
 */
bool ks_verify_device_license(const uint8_t *lic,
                              size_t lic_len,
                              const uint8_t device_uid[12],
                              const uint8_t pubkey_xy[64],
                              uint32_t *out_perms);

#ifdef __cplusplus
}
#endif

#endif /* KS_FW_VERIFY_H */
