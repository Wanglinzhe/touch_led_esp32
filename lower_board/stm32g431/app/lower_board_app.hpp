#ifndef GRATING_LOWER_BOARD_APP_HPP
#define GRATING_LOWER_BOARD_APP_HPP

#include <cstddef>
#include <cstdint>

#include "board_hal.hpp"
#include "cordic_decoder.hpp"
#include "heydemann_calibrator.hpp"
#include "hilbert_phase.hpp"
#include "power_monitor.hpp"
#include "sample_fifo.hpp"
#include "stc_serial_host.hpp"

extern "C" {
#include "lower_link_crypto.h"
#include "lower_link_protocol.h"
}

namespace grating::lower {

/**
 * Top-level object-oriented controller for the STM32G431 lower board (v6).
 *
 * Composes:
 *   - HeydemannCalibrator (real-time Q14 5-parameter calibration -> J3 DAC1)
 *   - SampleFifo<lower_sample_t, 1024> (power-of-two ring buffer -> I2C burst)
 *   - PowerMonitor (sealed 5V rail evaluation)
 *   - StcSerialHost (J1/J2 STC32 polling & I2C tunnel)
 *   - IBoardHal& (injected hardware abstraction for STM32 HAL or PC MockHal)
 *
 * Concurrency: ISR entry points (onAdcSample, onJ1Zero, onJ2Zero, onStcRxByte,
 * onI2cRxByte, onI2cCommit, prepareI2cRead) must share the same NVIC preemption
 * priority so they never preempt each other; main-loop calls use a short
 * critical section (~2 us) and never invoke blocking UART TX with IRQs masked.
 */
class LowerBoardApp {
public:
    static constexpr uint8_t  kFwVersion       = 0x31U; /* v3.1: ECDH-P256 + .kslic unlock + per-device I2C key */
    static constexpr size_t   kHilbert1VppLen  = HilbertPhaseEstimator::k1VppN;
    static constexpr size_t   kStcWinMs        = 20U;
    static constexpr size_t   kTtlVelWinMs     = 20U;
    static constexpr uint32_t kTtlActiveWinMs  = 350U;
    static constexpr uint32_t kTtlDmaValidHoldMs = 220U;
    static constexpr uint32_t kTtlFaultHoldMs  = 250U;
    static constexpr size_t   kFifoDepth       = 1024U;
    static constexpr uint16_t kRateDivMin      = 19U;   /* 50 kHz max trigger (20 us period) */
    static constexpr uint16_t kRateDivDefault  = 19U;
    static constexpr uint8_t  kAvgLog2Max      = 8U;
    static constexpr uint8_t  kAvgLog2Default  = 5U;    /* 50 kHz / 32 = 1562.5 S/s */
    static constexpr uint8_t  kDrdyThDefault   = 32U;
    static constexpr uint16_t kOcpDebounceCnt  = 200U;  /* ~200 ms continuous TPS2051B FLT -> auto cut */
    static constexpr size_t   kPlainReadLen   = 16U;
    static constexpr size_t   kReadPad        = 16U;
    static constexpr size_t   kMaxInnerRead   = LOWER_FIFO_BURST_LEN(LOWER_FIFO_MAX_BURST);
    static constexpr size_t   kTxCapacity     =
        LOWER_SEC_OVERHEAD + kMaxInnerRead + kReadPad;
    static constexpr size_t   kSecRxCapacity  = 80U;
    static constexpr size_t   kSecPlainMax    = 56U;

    explicit LowerBoardApp(IBoardHal &hal)
        : hal_(hal), cordic_(CordicDecoder::defaultConfig()),
          stc_cordic_(CordicDecoder::stc32Config()), power_() {}
    LowerBoardApp(IBoardHal &hal, PowerMonitor::Policy pwr_policy);

    /** Initialize defaults and push initial safe hardware state via IBoardHal. */
    void init();

    /* Real-time acquisition & sensor events (ISR priority 2) */
    void onAdcSample(int16_t raw_sin, int16_t raw_cos, int32_t j2_count);
    void onTtlPinSample(uint32_t now_ms, bool a_level, bool b_level);
    void onJ1Zero(bool level);
    void onJ2Zero(int32_t count, bool level);
    void onStcRxByte(bool port_j1, uint8_t byte);

    /* Main-loop periodic updates */
    void updateIoStatus(uint8_t io_status);
    void updateZeroLevels(bool j1_z_level, bool j2_z_level);
    void updatePeriodicMetrics(uint32_t now_ms, int32_t j2_count);
    void onMillisTick(uint32_t now_ms, int32_t j2_count);
    void updateTtlWave(uint32_t now_ms, const lower_ttl_wave_t &wave);
    bool popHilbert1VppIntoEstimator();
    void commitHilbert1VppResult(const HilbertPhaseEstimator::Result &res);
    bool processHilbert1Vpp();
    HilbertPhaseEstimator &hilbertEstimator() { return hilbert_; }
    bool isTtlDualValid(uint32_t now_ms) const;
    int32_t ttlVelocityEdgesS() const { return vel_edges_s_; }
    uint32_t ttlEdgeRateHz() const { return ttl_edge_rate_hz_; }
    bool prepareStcTx(uint32_t now_ms, StcSerialHost::TxFrame &out);
    void tickStc(uint32_t now_ms); /* Convenience for PC tests: prepare + hal_.uartSend */
    void updatePowerRailCode14(int32_t code14, uint32_t vref_mv, uint32_t ratio_milli);
    void setPower(const lower_power_t &power);
    void setAdcFault(bool fault);
    void setI2cMasterKey(const uint8_t key[LOWER_SEC_KEY_LEN]);
    void provBegin(const uint8_t uid[12], const uint8_t key[LOWER_SEC_KEY_LEN]);
    void provReset();
    uint8_t provEspState() const { return prov_esp_state_; }
    uint8_t provEspErr() const { return prov_esp_err_; }

    /* I2C2 slave register-file protocol events (ISR priority 2) */
    void onI2cRxByte(unsigned index, uint8_t value);
    void onI2cCommit();
    void onI2cAbort();
    size_t prepareI2cRead(const uint8_t *&data);

    /* ESP32-S3 OTA bridge over USB -> encrypted I2C (zero extra buffer RAM) */
    bool espOtaBegin(uint32_t total_size, uint8_t flags, const uint8_t sha256[32]);
    bool espOtaStageChunk(uint16_t seq, const uint8_t *data, uint16_t len, uint32_t crc32);
    bool espOtaFinish();
    void espOtaAbort();
    void getEspOtaStatus(uint8_t &stm_st, uint8_t &esp_st, uint8_t &esp_err,
                         uint16_t &ack_seq, uint8_t &esp_ver, uint8_t &part_idx,
                         bool &esp_online, uint32_t now_ms) const;

    /* PC Studio encrypted live telemetry, non-destructive point peek & two-way UI sync */
    uint32_t fifoHeadIndex() const { return fifo_.headIndex(); }
    size_t pcBuildLiveSnapshot(uint8_t *dst, size_t cap, uint32_t now_ms) const;
    size_t pcPeekPoints(uint32_t &cursor, uint8_t *dst, size_t cap, size_t max_recs = 48U) const;
    bool pcApplyUiControl(uint8_t cmd_kind, uint8_t work_mode,
                          uint16_t interp_1vpp, uint16_t interp_ttl, uint16_t pitch_nm,
                          uint8_t lang_opt,
                          uint16_t &out_sync_seq, uint8_t &out_ui_flags,
                          uint8_t &out_head_pwr, uint8_t &out_ctrl);
    void pcHandleStcP2(uint8_t cmd_flags, uint8_t mask, uint8_t out_resp[7]);

    /* Read-only accessors */
    uint8_t status() const;
    uint32_t fifoCount() const { return fifo_.count(); }
    uint8_t encCtrl() const { return enc_ctrl_; }
    uint8_t headPower() const { return head_pwr_; }
    bool isOcpTripped() const { return ocp_tripped_; }
    uint8_t workMode() const { return work_mode_; }
    uint16_t interp1vpp() const { return cordic_.interpolation(); }
    uint16_t interpTtl() const { return interp_ttl_; }
    uint16_t pitchNm() const { return pitch_nm_; }
    uint32_t secAuthErrors() const { return sec_auth_errors_; }
    uint32_t secReplayErrors() const { return sec_replay_errors_; }
    lower_cordic_telem_t cordicTelem() const;
    const CordicDecoder &cordicDecoder() const { return cordic_; }
    const CordicDecoder &stcCordicDecoder() const { return stc_cordic_; }
    const HeydemannCalibrator &calibrator() const { return calibrator_; }
    const PowerMonitor &powerMonitor() const { return power_; }
    const StcSerialHost &serialHost() const { return serial_; }
    const lower_encoder_t &encoder() const { return encoder_; }

private:
    void setDefaults();
    void resetAccumulator();
    void updateDrdy();
    void updateJ3Limits();
    void updateTtlDirection(int32_t j2_count);
    int64_t computePosNm(int32_t count, uint32_t divisor) const;
    bool isCalOutputActive() const;
    void zeroAllPositions();
    void resetTtlTvState();
    void resetHilbertState();
    void updateHilbertDecim();
    void pushSampleRecord(const int16_t ch[LOWER_CHANNEL_COUNT]);
    void writeCtrl(uint8_t value);
    void writeWorkMode(uint8_t value);
    void applyPlainWriteByte(unsigned index, uint8_t value);
    void commitPendingHwUpdates();
    size_t preparePlainRead(uint8_t *dst, size_t capacity);
    size_t prepareFifoRead(uint8_t *dst, size_t capacity);
    size_t prepareWorkModeRead(uint8_t *dst, size_t capacity);
    size_t prepareInnerRead(uint8_t *dst, size_t max_len);

    IBoardHal &hal_;
    CordicDecoder cordic_;
    CordicDecoder stc_cordic_;
    HeydemannCalibrator calibrator_;
    HilbertPhaseEstimator hilbert_;
    SampleFifo<lower_sample_t, kFifoDepth> fifo_;
    PowerMonitor power_;
    StcSerialHost serial_;

    /* Register state */
    uint8_t ctrl_      = 0U;
    uint16_t rate_div_ = kRateDivDefault;
    uint8_t avg_log2_  = kAvgLog2Default;
    uint8_t drdy_th_   = kDrdyThDefault;
    uint8_t enc_ctrl_  = LOWER_ENC_CTRL_ENABLE;
    uint8_t io_status_ = 0U;
    uint8_t head_pwr_  = 0U;
    uint8_t src_sel_   = LOWER_SRC_J1_ADC_RAW;
    uint8_t out_cfg_   = LOWER_OUT_CFG_DAC_EN;
    uint8_t work_mode_ = LOWER_MODE_1VPP | LOWER_MODE_CAL_OUT_EN;
    uint16_t interp_1vpp_staged_ = LOWER_INTERP_1VPP_DEFAULT;
    uint16_t interp_ttl_staged_  = LOWER_INTERP_TTL_DEFAULT;
    uint16_t interp_ttl_         = LOWER_INTERP_TTL_DEFAULT;
    uint16_t pitch_nm_staged_    = LOWER_PITCH_NM_DEFAULT;
    uint16_t pitch_nm_           = LOWER_PITCH_NM_DEFAULT;
    bool adc_fault_    = false;
    bool zero_event_   = false;
    uint16_t ocp_fault_cnt_ = 0U;
    bool ocp_tripped_  = false;
    lower_encoder_t encoder_{};

    /* TTL direction & pulse-density (edge rate Hz) tracking */
    int32_t  ttl_prev_raw_       = 0;
    uint32_t ttl_idle_samples_   = 0U;
    int8_t   dir_ttl_            = LOWER_DIR_STOPPED;
    int32_t  ttl_rate_prev_cnt_  = 0;
    uint32_t ttl_rate_prev_ms_   = 0U;
    bool     ttl_rate_primed_    = false;
    uint32_t ttl_edge_rate_hz_   = 0U;
    int32_t  vel_edges_s_        = 0;
    int32_t  ttl_cnt_hist_[kTtlVelWinMs]{};
    uint8_t  ttl_hist_idx_       = 0U;
    bool     ttl_hist_primed_    = false;
    uint16_t ttl_sim_phase_u16_  = 0U;
    lower_ttl_wave_t ttl_wave_{};

    /* Full 20 um grating-pitch gated TTL TV A / TV B hold state */
    int32_t  ttl_tv_min_cnt_     = 0;
    int32_t  ttl_tv_max_cnt_     = 0;
    bool     ttl_tv_span_primed_ = false;
    int32_t  tv_ttl_a_q8_        = 0;
    int32_t  tv_ttl_b_q8_        = 0;
    uint16_t tv_ttl_a_permille_  = LOWER_TV_INVALID;
    uint16_t tv_ttl_b_permille_  = LOWER_TV_INVALID;

    /* Two-tier dual-channel TTL quadrature gate state */
    bool     ttl_chan_mon_armed_    = false;
    bool     ttl_pin_primed_        = false;
    bool     ttl_prev_a_            = false;
    bool     ttl_prev_b_            = false;
    uint32_t ttl_last_a_ms_         = 0U;
    uint32_t ttl_last_b_ms_         = 0U;
    bool     ttl_seen_a_            = false;
    bool     ttl_seen_b_            = false;
    uint16_t ttl_a_streak_          = 0U;
    uint16_t ttl_b_streak_          = 0U;
    uint32_t ttl_dma_both_until_ms_ = 0U;
    bool     ttl_dma_both_armed_    = false;
    uint32_t ttl_fault_until_ms_    = 0U;
    bool     ttl_single_fault_      = false;
    bool     ttl_fault_a_only_      = false;
    bool     ttl_fault_b_only_      = false;

    /* 20 ms millisecond sliding window smoother for STC32 differential modulus */
    uint32_t stc_win_sum_[kStcWinMs]{};
    uint16_t stc_win_cnt_[kStcWinMs]{};
    uint64_t stc_win_total_sum_  = 0ULL;
    uint32_t stc_win_total_cnt_  = 0U;
    uint8_t  stc_win_idx_        = 0U;
    bool     stc_win_clipped_    = false;

    /* 1Vpp adaptive uniform-time Hilbert capture shared with ESP32 OTA 512B bridge (zero extra RAM) */
    union SharedBuf {
        struct {
            int16_t sin[kHilbert1VppLen];
            int16_t cos[kHilbert1VppLen];
        } h1;
        struct {
            uint8_t chunk[LOWER_ESP_OTA_CHUNK_MAX];
            uint8_t sha256[LOWER_ESP_OTA_SHA_LEN];
        } esp_ota;
    };
    SharedBuf shared_buf_{};
    uint8_t  esp_ota_stm_state_   = LOWER_ESP_OTA_STM_IDLE;
    uint8_t  esp_ota_flags_       = 0U;
    uint16_t esp_ota_chunk_seq_   = 0U;
    uint16_t esp_ota_chunk_len_   = 0U;
    uint32_t esp_ota_total_size_  = 0U;
    uint32_t esp_ota_chunk_crc32_ = 0U;
    uint8_t  esp_ota_esp_state_   = LOWER_ESP_OTA_ESP_IDLE;
    uint8_t  esp_ota_esp_err_     = 0U;
    uint16_t esp_ota_ack_seq_     = 0U;
    uint8_t  esp_ota_esp_fw_ver_  = 0U;
    uint8_t  esp_ota_part_idx_    = 0U;
    uint32_t esp_ota_last_i2c_ms_ = 0U;
    uint32_t last_now_ms_         = 0U;
    uint8_t  esp_ota_ack_buf_[LOWER_ESP_OTA_ACK_LEN]{};
    uint8_t  esp_ota_ack_len_     = 0U;
    lower_ui_sync_t ui_sync_{};
    uint8_t  ui_sync_rx_buf_[LOWER_UI_SYNC_WRITE_LEN]{};
    uint8_t  ui_sync_rx_len_      = 0U;
    uint8_t  prov_uid_[12]{};
    uint8_t  prov_i2c_key_[LOWER_SEC_KEY_LEN]{};
    uint8_t  prov_stm_state_      = LOWER_PROV_STM_IDLE;
    uint8_t  prov_esp_state_      = LOWER_PROV_ESP_IDLE;
    uint8_t  prov_esp_err_        = 0U;
    uint8_t  prov_ack_buf_[LOWER_PROV_I2C_ACK_LEN]{};
    uint8_t  prov_ack_len_        = 0U;
    uint16_t h1_decim_           = 32U;
    uint16_t h1_sub_             = 0U;
    uint8_t  h1_idx_             = 0U;
    int8_t   h1_dir_             = 0;
    bool     h1_ready_           = false;
    int64_t  h1_prev_phase64_    = 0;
    int64_t  h1_start_phase64_   = 0;
    int64_t  h1_prev_sample_phase64_ = 0;
    uint64_t h1_min_dph_         = 0ULL;
    uint64_t h1_max_dph_         = 0ULL;
    uint32_t h1_prev_ms_         = 0U;
    bool     h1_rate_primed_     = false;
    uint32_t h1_cyc_dhz_         = 0U;
    int32_t  ph_err_1vpp_q8_     = 0;
    int16_t  ph_err_1vpp_ddeg_   = 0;
    bool     ph_err_1vpp_valid_  = false;
    int32_t  ph_err_ttl_q8_      = 0;
    int16_t  ph_err_ttl_ddeg_    = 0;
    bool     ph_err_ttl_valid_   = false;
    int32_t  ttl_ph_start_cnt_   = 0;
    int8_t   ttl_ph_dir_         = 0;
    bool     ttl_ph_primed_      = false;

    /* Averaging & sequence state */
    int32_t acc_[2]{};
    int32_t last_enc_count_ = 0;
    uint16_t acc_count_     = 0U;
    uint16_t polar_r0_      = 0U;
    uint16_t polar_ph0_     = 0U;
    bool     polar_staged_  = false;
    uint32_t seq_           = 0U;
    lower_sample_t latest_{};

    /* I2C transaction & dirty flags */
    uint8_t reg_ptr_       = 0U;
    uint8_t burst_request_ = 1U;
    bool acq_dirty_        = false;
    bool enc_dirty_        = false;
    bool enc_clear_req_    = false;
    bool pwr_dirty_        = false;
    bool out_dirty_        = false;
    bool drdy_asserted_    = false;
    uint8_t stc_p2_cmd_staged_ = 0U;
    bool    stc_p2_staged_     = false;
    uint8_t tx_[kTxCapacity]{};
    lower_sample_t fifo_burst_buf_[LOWER_FIFO_MAX_BURST]{};

    /* Encrypted I2C session & frame staging (RFC 8439 ChaCha20-Poly1305) */
    uint8_t sec_master_key_[LOWER_SEC_KEY_LEN]{};
    lower_sec_session_t sec_session_{};
    uint8_t sec_rx_[kSecRxCapacity]{};
    uint8_t sec_plain_[kSecPlainMax]{};
    uint8_t sec_rx_len_      = 0U;
    bool    sec_rx_active_   = false;
    bool    sec_hello_req_   = false;
    uint32_t sec_auth_errors_   = 0U;
    uint32_t sec_replay_errors_ = 0U;
};

}  // namespace grating::lower

#endif
