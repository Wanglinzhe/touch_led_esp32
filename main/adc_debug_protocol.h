#ifndef ADC_DEBUG_PROTOCOL_H
#define ADC_DEBUG_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ADC_DEBUG_SYNC0                 0xA5U
#define ADC_DEBUG_SYNC1                 0x5AU
#define ADC_DEBUG_VERSION              0x01U
#define ADC_DEBUG_TYPE_REQUEST         0x10U
#define ADC_DEBUG_TYPE_RESPONSE        0x90U

#define ADC_DEBUG_CMD_GET_ADC_ONCE      0x01U
#define ADC_DEBUG_CMD_GET_DIFF_BATCH    0x02U
#define ADC_DEBUG_CMD_GET_P2_CFG        0x03U
#define ADC_DEBUG_CMD_SET_P2_CFG        0x04U
#define ADC_DEBUG_MAX_DIFF_BATCH        3U

#define ADC_DEBUG_STATUS_OK             0x00U
#define ADC_DEBUG_STATUS_UNKNOWN_CMD    0x01U
#define ADC_DEBUG_STATUS_NO_SAMPLE      0x02U
#define ADC_DEBUG_STATUS_INVALID_ARG    0x03U
#define ADC_DEBUG_STATUS_EEPROM_ERR     0x04U

#define ADC_DEBUG_P2_ACT_SAVE_EEPROM    0x01U
#define ADC_DEBUG_P2_ACT_RESTORE_DEF    0x02U
#define ADC_DEBUG_P2_FLAG_EEPROM_VALID  0x01U
#define ADC_DEBUG_P2_FLAG_EEPROM_SYNC   0x02U

#define STC_P2_BIT_SWL1                 0x01U  /* bit0 -> P2.4 (SWL1) */
#define STC_P2_BIT_SWL2                 0x02U  /* bit1 -> P2.5 (SWL2) */
#define STC_P2_BIT_Q_POL                0x04U  /* bit2 -> P2.6 (Q: 1=High, 0=Low) */
#define STC_P2_BIT_P_POL                0x08U  /* bit3 -> P2.7 (P: 1=High, 0=Low) */
#define STC_P2_MASK_ALL                 0x0FU
#define STC_P2_SWL_MASK                 0x03U
#define STC_P2_SWL_X1_0                 0x03U  /* P24=H, P25=H */
#define STC_P2_SWL_X1_8                 0x01U  /* P24=H, P25=L (default) */
#define STC_P2_SWL_APC                  0x02U  /* P24=L, P25=H */
#define STC_P2_DEFAULT_MASK             0x0DU  /* P24=1, P25=0, P26=1, P27=1 */

#define ADC_DEBUG_REQUEST_PAYLOAD_LEN   8U
#define ADC_DEBUG_RESPONSE_PAYLOAD_LEN 16U
#define ADC_DEBUG_MAX_PAYLOAD_LEN       ADC_DEBUG_RESPONSE_PAYLOAD_LEN
#define ADC_DEBUG_MAX_FRAME_LEN         (2U + 4U + ADC_DEBUG_MAX_PAYLOAD_LEN + 2U)

typedef struct
{
    uint8_t sequence;
    uint8_t status;
    uint8_t command;
    uint16_t sample_id;
    uint16_t adc11;
    uint16_t adc10;
    uint16_t adc9;
    uint16_t adc8;
    uint8_t diff_count;
    int16_t sin_diff[ADC_DEBUG_MAX_DIFF_BATCH];
    int16_t cos_diff[ADC_DEBUG_MAX_DIFF_BATCH];
    uint8_t p2_mask;
    uint8_t p2_flags;
    uint8_t p2_eeprom_mask;
} adc_debug_response_t;

typedef struct
{
    uint8_t state;
    uint8_t header[4];
    uint8_t header_index;
    uint8_t payload[ADC_DEBUG_RESPONSE_PAYLOAD_LEN];
    uint8_t payload_length;
    uint8_t payload_index;
    uint8_t crc_high;
    uint32_t frame_count;
    uint32_t crc_error_count;
    uint32_t format_error_count;
} adc_debug_parser_t;

void adc_debug_parser_init(adc_debug_parser_t *parser);
bool adc_debug_encode_get_adc(uint8_t sequence,
                              uint8_t *frame,
                              size_t capacity,
                              size_t *frame_length);
bool adc_debug_encode_get_diff_batch(uint8_t sequence,
                                     uint8_t *frame,
                                     size_t capacity,
                                     size_t *frame_length);
bool adc_debug_encode_get_p2_cfg(uint8_t sequence,
                                 uint8_t *frame,
                                 size_t capacity,
                                 size_t *frame_length);
bool adc_debug_encode_set_p2_cfg(uint8_t sequence,
                                 uint8_t p2_mask,
                                 uint8_t action_flags,
                                 uint8_t *frame,
                                 size_t capacity,
                                 size_t *frame_length);
bool adc_debug_parser_feed(adc_debug_parser_t *parser,
                           uint8_t byte,
                           adc_debug_response_t *response);
bool adc_debug_protocol_self_test(void);

#endif
