#ifndef LOWER_LINK_CRYPTO_H
#define LOWER_LINK_CRYPTO_H

/*
 * Authenticated encryption layer for the ESP32-S3 <-> STM32G431 I2C link.
 *
 * Cipher suite: RFC 8439 ChaCha20-Poly1305 (256-bit key, 96-bit nonce, 128-bit tag).
 *   - Session handshake (LOWER_REG_SEC_HELLO = 0xE1):
 *       STM32 issues a fresh 32-bit session_salt authenticated with master_key.
 *       Both peers derive a per-session 256-bit key via ChaCha20-KDF.
 *   - Encrypted envelope (LOWER_REG_SEC_FRAME = 0xE0):
 *       [0xE0][flags][plain_len_le16][seq_le32][ciphertext(plain_len)][tag(16B)]
 *       Nonce (96-bit) = [dir_domain(4B) | session_salt(4B) | seq(4B)]
 *       AAD            = [0xE0, flags, plain_len_lo, plain_len_hi, seq0..3]
 *   - Replay protection:
 *       STM32 strictly requires seq > last_rx_seq for every incoming frame.
 *       ESP32 strictly requires response seq == request seq and dir == RESP.
 *   - Zero heap allocation, constant-time tag comparison, pure C99 so it is
 *     shared identically across ESP-IDF, Keil AC6 (STM32G431), and PC tests.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LOWER_REG_SEC_FRAME         0xE0U  /* Encrypted command / read-request / read-response */
#define LOWER_REG_SEC_HELLO         0xE1U  /* Authenticated session salt handshake (24 B RO)   */

#define LOWER_SEC_KEY_LEN           32U    /* 256-bit key */
#define LOWER_SEC_NONCE_LEN         12U    /* 96-bit RFC 8439 nonce */
#define LOWER_SEC_TAG_LEN           16U    /* 128-bit Poly1305 authentication tag */
#define LOWER_SEC_HDR_LEN           8U     /* [magic, flags, len_lo, len_hi, seq0..3] */
#define LOWER_SEC_OVERHEAD          (LOWER_SEC_HDR_LEN + LOWER_SEC_TAG_LEN) /* 24 bytes */

#define LOWER_SEC_HELLO_MAGIC       0x53U  /* 'S' */
#define LOWER_SEC_HELLO_VER         0x01U
#define LOWER_SEC_HELLO_BODY_LEN    8U     /* [magic, ver, fw_ver, rsv, salt_le32] */
#define LOWER_SEC_HELLO_LEN         (LOWER_SEC_HELLO_BODY_LEN + LOWER_SEC_TAG_LEN) /* 24 bytes */

/* LOWER_REG_SEC_FRAME flags */
#define LOWER_SEC_FLAG_WRITE        0x00U  /* Host -> Lower encrypted register write */
#define LOWER_SEC_FLAG_READ_REQ     0x01U  /* Host -> Lower encrypted read request   */
#define LOWER_SEC_FLAG_READ_RESP    0x81U  /* Lower -> Host encrypted read response  */
#define LOWER_SEC_FLAG_ERR_AUTH     0x8EU  /* Lower -> Host auth / replay error      */

/* Domain separators embedded in 96-bit nonce */
#define LOWER_SEC_DIR_HOST_TO_LOWER 0x48324C31U  /* "H2L1" */
#define LOWER_SEC_DIR_LOWER_TO_HOST 0x4C324831U  /* "L2H1" */
#define LOWER_SEC_DIR_HELLO         0x48454C4FU  /* "HELO" */
#define LOWER_SEC_DIR_KDF           0x4B444631U  /* "KDF1" */

/*
 * Default 256-bit Pre-Shared Master Key. Override via compiler macro
 * LOWER_SEC_MASTER_KEY_INIT in production builds to provision unique keys.
 */
#ifndef LOWER_SEC_MASTER_KEY_INIT
#define LOWER_SEC_MASTER_KEY_INIT                                            \
    {                                                                        \
        0x7AU, 0x31U, 0xC9U, 0x4DU, 0x82U, 0xE5U, 0x10U, 0x6BU,              \
        0xF4U, 0x09U, 0x5CU, 0xA3U, 0x2EU, 0xD7U, 0x88U, 0x1FU,              \
        0x63U, 0xB8U, 0x41U, 0x9AU, 0x0DU, 0x76U, 0xE2U, 0x55U,              \
        0xC0U, 0x19U, 0xA7U, 0x3EU, 0x84U, 0xF1U, 0x26U, 0xD9U               \
    }
#endif

typedef struct
{
    uint8_t  session_key[LOWER_SEC_KEY_LEN];
    uint32_t session_salt;
    uint32_t seq;
    bool     established;
} lower_sec_session_t;

/* Low-level RFC 8439 ChaCha20-Poly1305 AEAD primitives (in-place safe). */
void lower_chacha20_poly1305_encrypt(const uint8_t key[LOWER_SEC_KEY_LEN],
                                     const uint8_t nonce[LOWER_SEC_NONCE_LEN],
                                     const uint8_t *aad, size_t aad_len,
                                     const uint8_t *plain, size_t len,
                                     uint8_t *cipher,
                                     uint8_t tag[LOWER_SEC_TAG_LEN]);

bool lower_chacha20_poly1305_decrypt(const uint8_t key[LOWER_SEC_KEY_LEN],
                                     const uint8_t nonce[LOWER_SEC_NONCE_LEN],
                                     const uint8_t *aad, size_t aad_len,
                                     const uint8_t *cipher, size_t len,
                                     const uint8_t tag[LOWER_SEC_TAG_LEN],
                                     uint8_t *plain);

/* Master key helper & per-session key derivation */
void lower_sec_get_master_key(uint8_t out_key[LOWER_SEC_KEY_LEN]);
void lower_sec_derive_session(lower_sec_session_t *session,
                              const uint8_t master_key[LOWER_SEC_KEY_LEN],
                              uint32_t session_salt);

/* Authenticated HELLO packet (24 bytes) */
size_t lower_sec_encode_hello(const uint8_t master_key[LOWER_SEC_KEY_LEN],
                              uint8_t fw_version,
                              uint32_t session_salt,
                              uint8_t out[LOWER_SEC_HELLO_LEN]);

bool lower_sec_verify_hello(const uint8_t master_key[LOWER_SEC_KEY_LEN],
                            const uint8_t in[LOWER_SEC_HELLO_LEN],
                            uint8_t *out_fw_version,
                            uint32_t *out_session_salt);

/*
 * Seal an encrypted I2C frame in-place or from separate buffer:
 *   frame layout: [0xE0][flags][len_le16][seq_le32][cipher(plain_len)][tag(16B)]
 *   If plain == frame + LOWER_SEC_HDR_LEN, encryption runs cleanly in-place!
 */
size_t lower_sec_seal_frame(const lower_sec_session_t *session,
                            uint8_t flags,
                            uint32_t dir_domain,
                            uint32_t seq,
                            const uint8_t *plain,
                            size_t plain_len,
                            uint8_t *frame,
                            size_t frame_capacity);

/*
 * Open & authenticate an encrypted I2C frame.
 * Verifies magic, header length, expected_flags (if != 0xFF), and Poly1305 tag.
 */
bool lower_sec_open_frame(const lower_sec_session_t *session,
                          uint8_t expected_flags,
                          uint32_t dir_domain,
                          const uint8_t *frame,
                          size_t frame_len,
                          uint8_t *out_flags,
                          uint32_t *out_seq,
                          uint8_t *out_plain,
                          size_t out_capacity,
                          size_t *out_plain_len);

/* Runs official RFC 8439 Poly1305 & ChaCha20-Poly1305 AEAD KAT self-tests. */
bool lower_link_crypto_self_test(void);

#ifdef __cplusplus
}
#endif

#endif
