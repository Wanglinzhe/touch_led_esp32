#ifndef GRATING_LOWER_STC_SERIAL_HOST_HPP
#define GRATING_LOWER_STC_SERIAL_HOST_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

extern "C" {
#include "adc_debug_protocol.h"
#include "lower_link_protocol.h"
}

namespace grating::lower {

/**
 * Manages the STC32 serial encoder host poller (USART1 on J1 / USART3 on J2)
 * and transparent I2C <-> UART tunnel mode.
 *
 * Thread/ISR safety: prepareTxFrame() extracts a ready TX packet in < 2 us
 * inside a critical section so the caller can invoke UART TX with IRQs enabled.
 */
class StcSerialHost {
public:
    static constexpr uint8_t  kDefaultPollMs     = 1U;
    static constexpr uint32_t kResponseTimeoutMs = 20U;
    static constexpr uint32_t kP2TimeoutMs       = 60U;
    static constexpr uint8_t  kP2MaxRetries      = 2U;
    static constexpr uint8_t  kSerCfgSwapTxRx    = LOWER_SER_CFG_SWAP_TXRX; /* Optional USART_CR2.SWAP */

    struct TxFrame {
        bool port_j1 = false;
        uint8_t data[ADC_DEBUG_MAX_FRAME_LEN]{};
        size_t len = 0U;
    };

    StcSerialHost() { reset(); }

    void reset() {
        adc_debug_parser_init(&parser_);
        std::memset(&stats_, 0, sizeof(stats_));
        poll_ms_       = kDefaultPollMs;
        ser_cfg_       = 0U;
        seq_           = 0U;
        pending_seq_   = 0U;
        pending_       = false;
        deadline_ms_   = 0U;
        next_poll_ms_  = 0U;
        poll_time_primed_ = false;
        tunnel_tx_len_ = 0U;
        tunnel_tx_rdy_ = false;
        tunnel_rx_len_ = 0U;
        cfg_dirty_     = false;
        use_diff_batch_ = true;
        diff_batch_unk_cnt_ = 0U;
        std::memset(&p2_state_, 0, sizeof(p2_state_));
        p2_state_.current_mask = STC_P2_DEFAULT_MASK;
        p2_state_.eeprom_mask  = STC_P2_DEFAULT_MASK;
        p2_req_queued_  = false;
        p2_in_flight_   = false;
        p2_port_j1_     = false;
        p2_req_cmd_     = 0U;
        p2_req_mask_    = STC_P2_DEFAULT_MASK;
        p2_seq_         = 0U;
        p2_retries_     = 0U;
        p2_deadline_ms_ = 0U;
    }

    static uint32_t baudFromIndex(uint8_t ser_cfg) {
        switch (ser_cfg & LOWER_SER_CFG_BAUD_MASK) {
        case 1U: return 115200U;
        case 2U: return 230400U;
        case 3U: return 921600U;
        case 4U: return 1000000U;
        default: return 460800U;
        }
    }

    static bool swapFromCfg(uint8_t ser_cfg) {
        return (ser_cfg & kSerCfgSwapTxRx) != 0U;
    }

    void setPollMs(uint8_t ms) { poll_ms_ = ms; }
    uint8_t pollMs() const { return poll_ms_; }

    void setSerCfg(uint8_t cfg) {
        if (ser_cfg_ != cfg) {
            ser_cfg_ = cfg;
            cfg_dirty_ = true;
        }
    }
    uint8_t serCfg() const { return ser_cfg_; }

    bool consumeCfgDirty(uint32_t &baudrate, bool &swap_txrx) {
        if (!cfg_dirty_) {
            return false;
        }
        cfg_dirty_ = false;
        baudrate = baudFromIndex(ser_cfg_);
        swap_txrx = swapFromCfg(ser_cfg_);
        return true;
    }

    void markCfgDirty() { cfg_dirty_ = true; }
    void cancelPending() {
        pending_ = false;
        poll_time_primed_ = false;
    }

    void requestP2Cmd(uint8_t cmd_code, uint8_t mask, bool port_j1) {
        if ((cmd_code < LOWER_STC_P2_CMD_QUERY) || (cmd_code > LOWER_STC_P2_CMD_RESET)) {
            return;
        }
        p2_req_cmd_  = cmd_code;
        p2_req_mask_ = static_cast<uint8_t>(mask & STC_P2_MASK_ALL);
        p2_port_j1_  = port_j1;
        p2_retries_  = kP2MaxRetries;
        p2_req_queued_ = true;
        p2_in_flight_  = false;
        p2_state_.active_port = port_j1 ? 1U : 0U;
        p2_state_.state = static_cast<uint8_t>(
            (p2_state_.state & static_cast<uint8_t>(~(LOWER_STC_P2_ST_TIMEOUT |
                                                      LOWER_STC_P2_ST_ERROR |
                                                      LOWER_STC_P2_ST_UNSUPPORTED))) |
            LOWER_STC_P2_ST_BUSY);
    }

    const lower_stc_p2_t &p2State() const { return p2_state_; }

    size_t encodeP2State(uint8_t *buf, size_t capacity) const {
        return lower_encode_stc_p2(&p2_state_, buf, capacity);
    }

    bool activePortIsJ1(uint8_t ctrl, uint8_t src_sel) const {
        if ((ctrl & LOWER_CTRL_TUNNEL) != 0U) {
            return (ser_cfg_ & LOWER_SER_CFG_TUNNEL_J1) != 0U;
        }
        return src_sel == LOWER_SRC_J1_STC;
    }

    bool pollingEnabled(uint8_t ctrl, uint8_t src_sel) const {
        return ((ctrl & LOWER_CTRL_RUN) != 0U) &&
               ((ctrl & LOWER_CTRL_TUNNEL) == 0U) &&
               (poll_ms_ > 0U) &&
               ((src_sel == LOWER_SRC_J2_STC) || (src_sel == LOWER_SRC_J1_STC));
    }

    /* Tunnel TX staging from I2C writes */
    void beginTunnelTx() { tunnel_tx_len_ = 0U; }
    void pushTunnelTxByte(uint8_t value) {
        if (tunnel_tx_len_ < sizeof(tunnel_tx_)) {
            tunnel_tx_[tunnel_tx_len_++] = value;
        }
    }
    void commitTunnelTx() {
        if (tunnel_tx_len_ > 0U) {
            tunnel_tx_rdy_ = true;
        }
    }

    /* Read & clear tunnel RX response into I2C TX buffer: [len, data...] */
    size_t readTunnelRx(uint8_t *dst, size_t capacity) {
        if ((dst == nullptr) || (capacity == 0U)) {
            return 0U;
        }
        const size_t n = (tunnel_rx_len_ < (capacity - 1U)) ? tunnel_rx_len_ : (capacity - 1U);
        dst[0] = static_cast<uint8_t>(n);
        if (n > 0U) {
            std::memcpy(&dst[1], tunnel_rx_, n);
            tunnel_rx_len_ = 0U;
        }
        return 1U + n;
    }

    /** Extract pending tunnel or poll TX frame for transmission outside IRQ-disable. */
    bool prepareTxFrame(uint32_t now_ms, uint8_t ctrl, uint8_t src_sel, TxFrame &out) {
        out.len = 0U;
        if (tunnel_tx_rdy_) {
            tunnel_tx_rdy_ = false;
            tunnel_rx_len_ = 0U;
            if (tunnel_tx_len_ > 0U) {
                out.port_j1 = activePortIsJ1(ctrl, src_sel);
                std::memcpy(out.data, tunnel_tx_, tunnel_tx_len_);
                out.len = tunnel_tx_len_;
                return true;
            }
            return false;
        }

        /* Check P2 command timeout & retry */
        if (p2_in_flight_ && (static_cast<int32_t>(now_ms - p2_deadline_ms_) >= 0)) {
            p2_in_flight_ = false;
            if (p2_retries_ > 0U) {
                p2_retries_--;
                p2_req_queued_ = true;
            } else {
                p2_state_.state = static_cast<uint8_t>(
                    (p2_state_.state & static_cast<uint8_t>(~LOWER_STC_P2_ST_BUSY)) |
                    LOWER_STC_P2_ST_TIMEOUT);
                p2_state_.ack_seq++;
            }
        }

        if (pending_ && (static_cast<int32_t>(now_ms - deadline_ms_) >= 0)) {
            pending_ = false;
            stats_.timeout_count++;
        }

        /* High-priority P2.4-P2.7 control command (works in BOTH IDLE and RUN, J1 or J2) */
        if (p2_req_queued_ && !p2_in_flight_ && ((ctrl & LOWER_CTRL_TUNNEL) == 0U) &&
            (!pending_ || !pollingEnabled(ctrl, src_sel))) {
            size_t len = 0U;
            bool ok = false;
            p2_seq_ = seq_++;
            if (p2_req_cmd_ == LOWER_STC_P2_CMD_QUERY) {
                ok = adc_debug_encode_get_p2_cfg(p2_seq_, out.data, sizeof(out.data), &len);
            } else {
                uint8_t act = 0U;
                if (p2_req_cmd_ == LOWER_STC_P2_CMD_SAVE) {
                    act = ADC_DEBUG_P2_ACT_SAVE_EEPROM;
                } else if (p2_req_cmd_ == LOWER_STC_P2_CMD_RESET) {
                    act = ADC_DEBUG_P2_ACT_SAVE_EEPROM | ADC_DEBUG_P2_ACT_RESTORE_DEF;
                }
                ok = adc_debug_encode_set_p2_cfg(p2_seq_, p2_req_mask_, act,
                                                 out.data, sizeof(out.data), &len);
            }
            if (ok) {
                out.port_j1 = p2_port_j1_;
                out.len = len;
                p2_req_queued_ = false;
                p2_in_flight_ = true;
                p2_deadline_ms_ = now_ms + kP2TimeoutMs;
                return true;
            }
            p2_req_queued_ = false;
            p2_state_.state = static_cast<uint8_t>(
                (p2_state_.state & static_cast<uint8_t>(~LOWER_STC_P2_ST_BUSY)) |
                LOWER_STC_P2_ST_ERROR);
            p2_state_.ack_seq++;
        }

        if (!pollingEnabled(ctrl, src_sel)) {
            pending_ = false;
            return false;
        }

        if (p2_in_flight_ || p2_req_queued_) {
            return false;
        }

        if (!poll_time_primed_ ||
            (static_cast<int32_t>(now_ms - next_poll_ms_) <
             -static_cast<int32_t>(static_cast<uint32_t>(poll_ms_) + 100U))) {
            next_poll_ms_ = now_ms;
            poll_time_primed_ = true;
        }
        if (!pending_ && (static_cast<int32_t>(now_ms - next_poll_ms_) >= 0)) {
            size_t len = 0U;
            pending_seq_ = seq_++;
            next_poll_ms_ = now_ms + poll_ms_;
            const bool ok = use_diff_batch_
                ? adc_debug_encode_get_diff_batch(pending_seq_, out.data, sizeof(out.data), &len)
                : adc_debug_encode_get_adc(pending_seq_, out.data, sizeof(out.data), &len);
            if (ok) {
                out.port_j1 = activePortIsJ1(ctrl, src_sel);
                out.len = len;
                pending_ = true;
                deadline_ms_ = now_ms + kResponseTimeoutMs;
                return true;
            }
        }
        return false;
    }

    /**
     * Feed one received UART byte. Returns true and fills out_ch[4] if a valid
     * matching STC32 ADC response frame completed.
     */
    bool onRxByte(bool port_j1, uint8_t byte, uint8_t ctrl, uint8_t src_sel,
                  int16_t out_ch[LOWER_CHANNEL_COUNT]) {
        if (port_j1 != activePortIsJ1(ctrl, src_sel)) {
            return false;
        }

        if ((ctrl & LOWER_CTRL_TUNNEL) != 0U) {
            if (tunnel_rx_len_ < sizeof(tunnel_rx_)) {
                tunnel_rx_[tunnel_rx_len_++] = byte;
            }
            return false;
        }

        adc_debug_response_t resp{};
        const bool got = adc_debug_parser_feed(&parser_, byte, &resp);
        stats_.crc_error_count    = parser_.crc_error_count;
        stats_.format_error_count = parser_.format_error_count;
        if (!got || !pending_ || (resp.sequence != pending_seq_)) {
            return false;
        }

        pending_ = false;
        if (resp.status == ADC_DEBUG_STATUS_OK) {
            out_ch[0] = static_cast<int16_t>(resp.adc11);
            out_ch[1] = static_cast<int16_t>(resp.adc10);
            out_ch[2] = static_cast<int16_t>(resp.adc9);
            out_ch[3] = static_cast<int16_t>(resp.adc8);
            stats_.ok_count++;
            return true;
        }
        return false;
    }

    bool onRxByteDiff(bool port_j1, uint8_t byte, uint8_t ctrl, uint8_t src_sel,
                      int16_t out_sin[ADC_DEBUG_MAX_DIFF_BATCH],
                      int16_t out_cos[ADC_DEBUG_MAX_DIFF_BATCH],
                      uint8_t &out_count) {
        out_count = 0U;
        if ((ctrl & LOWER_CTRL_TUNNEL) != 0U) {
            if (port_j1 != activePortIsJ1(ctrl, src_sel)) {
                return false;
            }
            if (tunnel_rx_len_ < sizeof(tunnel_rx_)) {
                tunnel_rx_[tunnel_rx_len_++] = byte;
            }
            return false;
        }

        if (p2_in_flight_) {
            if (port_j1 != p2_port_j1_) {
                return false;
            }
            adc_debug_response_t resp{};
            const bool got = adc_debug_parser_feed(&parser_, byte, &resp);
            stats_.crc_error_count    = parser_.crc_error_count;
            stats_.format_error_count = parser_.format_error_count;
            if (!got || (resp.sequence != p2_seq_)) {
                return false;
            }
            p2_in_flight_ = false;
            p2_state_.stc_status = resp.status;
            p2_state_.ack_seq++;
            uint8_t st = static_cast<uint8_t>(
                p2_state_.state & static_cast<uint8_t>(~(LOWER_STC_P2_ST_BUSY |
                                                         LOWER_STC_P2_ST_TIMEOUT |
                                                         LOWER_STC_P2_ST_ERROR |
                                                         LOWER_STC_P2_ST_UNSUPPORTED)));
            if (resp.status == ADC_DEBUG_STATUS_UNKNOWN_CMD) {
                st |= LOWER_STC_P2_ST_UNSUPPORTED;
            } else if (resp.status == ADC_DEBUG_STATUS_OK) {
                p2_state_.current_mask = static_cast<uint8_t>(resp.p2_mask & STC_P2_MASK_ALL);
                p2_state_.eeprom_mask  = static_cast<uint8_t>(resp.p2_eeprom_mask & STC_P2_MASK_ALL);
                st |= LOWER_STC_P2_ST_VALID;
                st &= static_cast<uint8_t>(~(LOWER_STC_P2_ST_EEPROM_OK | LOWER_STC_P2_ST_EEPROM_SYNC));
                if ((resp.p2_flags & ADC_DEBUG_P2_FLAG_EEPROM_VALID) != 0U) {
                    st |= LOWER_STC_P2_ST_EEPROM_OK;
                }
                if ((resp.p2_flags & ADC_DEBUG_P2_FLAG_EEPROM_SYNC) != 0U) {
                    st |= LOWER_STC_P2_ST_EEPROM_SYNC;
                }
            } else {
                p2_state_.current_mask = static_cast<uint8_t>(resp.p2_mask & STC_P2_MASK_ALL);
                p2_state_.eeprom_mask  = static_cast<uint8_t>(resp.p2_eeprom_mask & STC_P2_MASK_ALL);
                st |= LOWER_STC_P2_ST_ERROR;
                if (resp.status == ADC_DEBUG_STATUS_EEPROM_ERR) {
                    st |= LOWER_STC_P2_ST_VALID;
                }
            }
            p2_state_.state = st;
            return false;
        }

        if (port_j1 != activePortIsJ1(ctrl, src_sel)) {
            return false;
        }

        adc_debug_response_t resp{};
        const bool got = adc_debug_parser_feed(&parser_, byte, &resp);
        stats_.crc_error_count    = parser_.crc_error_count;
        stats_.format_error_count = parser_.format_error_count;
        if (!got || !pending_ || (resp.sequence != pending_seq_)) {
            return false;
        }

        pending_ = false;
        if ((resp.status == ADC_DEBUG_STATUS_UNKNOWN_CMD) && use_diff_batch_) {
            /* Seamless fallback only after 3 consecutive UNKNOWN_CMD responses */
            if (++diff_batch_unk_cnt_ >= 3U) {
                use_diff_batch_ = false;
            }
            return false;
        }
        if ((resp.status == ADC_DEBUG_STATUS_OK) && (resp.diff_count > 0U)) {
            diff_batch_unk_cnt_ = 0U;
            uint8_t n = resp.diff_count;
            if (n > ADC_DEBUG_MAX_DIFF_BATCH) {
                n = ADC_DEBUG_MAX_DIFF_BATCH;
            }
            for (uint8_t k = 0U; k < n; ++k) {
                out_sin[k] = resp.sin_diff[k];
                out_cos[k] = resp.cos_diff[k];
            }
            out_count = n;
            stats_.ok_count++;
            return true;
        }
        return false;
    }

    const lower_ser_stats_t &stats() const { return stats_; }

    size_t encodeStats(uint8_t *buf, size_t capacity) const {
        return lower_encode_ser_stats(&stats_, buf, capacity);
    }

private:
    adc_debug_parser_t parser_{};
    lower_ser_stats_t stats_{};
    uint8_t poll_ms_       = kDefaultPollMs;
    uint8_t ser_cfg_       = 0U;
    uint8_t seq_           = 0U;
    uint8_t pending_seq_   = 0U;
    bool pending_          = false;
    uint32_t deadline_ms_  = 0U;
    uint32_t next_poll_ms_ = 0U;
    bool poll_time_primed_ = false;

    uint8_t tunnel_tx_[ADC_DEBUG_MAX_FRAME_LEN]{};
    uint8_t tunnel_tx_len_ = 0U;
    bool tunnel_tx_rdy_    = false;
    uint8_t tunnel_rx_[ADC_DEBUG_MAX_FRAME_LEN]{};
    uint8_t tunnel_rx_len_ = 0U;
    bool cfg_dirty_        = false;
    bool use_diff_batch_   = true;
    uint8_t diff_batch_unk_cnt_ = 0U;

    lower_stc_p2_t p2_state_{};
    bool     p2_req_queued_  = false;
    bool     p2_in_flight_   = false;
    bool     p2_port_j1_     = false;
    uint8_t  p2_req_cmd_     = 0U;
    uint8_t  p2_req_mask_    = STC_P2_DEFAULT_MASK;
    uint8_t  p2_seq_         = 0U;
    uint8_t  p2_retries_     = 0U;
    uint32_t p2_deadline_ms_ = 0U;
};

}  // namespace grating::lower

#endif
