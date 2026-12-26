#include "lower_board_app.hpp"

#include <cstring>

namespace grating::lower {

namespace {

inline void putU16Le(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFU);
    p[1] = static_cast<uint8_t>(v >> 8);
}

}  // namespace

LowerBoardApp::LowerBoardApp(IBoardHal &hal, PowerMonitor::Policy pwr_policy)
    : hal_(hal), cordic_(CordicDecoder::defaultConfig()),
      stc_cordic_(CordicDecoder::stc32Config()), power_(pwr_policy) {}

void LowerBoardApp::setDefaults() {
    ctrl_       = 0U;
    rate_div_   = kRateDivDefault;
    avg_log2_   = kAvgLog2Default;
    drdy_th_    = kDrdyThDefault;
    enc_ctrl_   = LOWER_ENC_CTRL_ENABLE;
    head_pwr_   = 0U; /* All DB15 5V head rails OFF until ESP32 confirms Debug entry */
    src_sel_    = LOWER_SRC_J1_ADC_RAW;
    out_cfg_    = LOWER_OUT_CFG_DAC_EN; /* DAC on, Z from J1, P/Q from J1 */
    work_mode_          = LOWER_MODE_1VPP | LOWER_MODE_CAL_OUT_EN;
    interp_1vpp_staged_ = LOWER_INTERP_1VPP_DEFAULT;
    interp_ttl_staged_  = LOWER_INTERP_TTL_DEFAULT;
    interp_ttl_         = LOWER_INTERP_TTL_DEFAULT;
    pitch_nm_staged_    = LOWER_PITCH_NM_DEFAULT;
    pitch_nm_           = LOWER_PITCH_NM_DEFAULT;
    zero_event_ = false;
    ocp_fault_cnt_     = 0U;
    ocp_tripped_       = false;
    ttl_prev_raw_      = 0;
    ttl_idle_samples_  = 0U;
    dir_ttl_           = LOWER_DIR_STOPPED;
    ttl_rate_prev_cnt_ = 0;
    ttl_rate_prev_ms_  = 0U;
    ttl_rate_primed_   = false;
    ttl_edge_rate_hz_  = 0U;
    vel_edges_s_       = 0;
    std::memset(ttl_cnt_hist_, 0, sizeof(ttl_cnt_hist_));
    ttl_hist_idx_      = 0U;
    ttl_hist_primed_   = false;
    ttl_sim_phase_u16_ = 0U;
    std::memset(&ttl_wave_, 0, sizeof(ttl_wave_));
    resetTtlTvState();
    ttl_chan_mon_armed_    = false;
    ttl_pin_primed_        = false;
    ttl_prev_a_            = false;
    ttl_prev_b_            = false;
    ttl_last_a_ms_         = 0U;
    ttl_last_b_ms_         = 0U;
    ttl_seen_a_            = false;
    ttl_seen_b_            = false;
    ttl_a_streak_          = 0U;
    ttl_b_streak_          = 0U;
    ttl_dma_both_until_ms_ = 0U;
    ttl_dma_both_armed_    = false;
    ttl_fault_until_ms_    = 0U;
    ttl_single_fault_      = false;
    ttl_fault_a_only_      = false;
    ttl_fault_b_only_      = false;
    std::memset(stc_win_sum_, 0, sizeof(stc_win_sum_));
    std::memset(stc_win_cnt_, 0, sizeof(stc_win_cnt_));
    stc_win_total_sum_ = 0ULL;
    stc_win_total_cnt_ = 0U;
    stc_win_idx_       = 0U;
    stc_win_clipped_   = false;

    cordic_.reset();
    stc_cordic_.reset();
    calibrator_.reset();
    serial_.reset();
    fifo_.clear();
    resetAccumulator();
    resetHilbertState();

    seq_ = 0U;
    std::memset(&latest_, 0, sizeof(latest_));
    std::memset(&encoder_, 0, sizeof(encoder_));

    reg_ptr_       = 0U;
    burst_request_ = 1U;
    stc_p2_cmd_staged_ = 0U;
    stc_p2_staged_     = false;
    std::memset(&ui_sync_, 0, sizeof(ui_sync_));
    ui_sync_.origin      = LOWER_UI_ORIGIN_NONE;
    ui_sync_.ui_flags    = LOWER_UI_FLAG_LANG_ZH;
    ui_sync_.work_mode   = work_mode_;
    ui_sync_.interp_1vpp = LOWER_INTERP_1VPP_DEFAULT;
    ui_sync_.interp_ttl  = LOWER_INTERP_TTL_DEFAULT;
    ui_sync_.pitch_nm    = LOWER_PITCH_NM_DEFAULT;
    ui_sync_rx_len_      = 0U;
}

void LowerBoardApp::init() {
    io_status_ = 0U;
    adc_fault_ = false;
    acq_dirty_ = enc_dirty_ = enc_clear_req_ = pwr_dirty_ = out_dirty_ = false;

    lower_sec_get_master_key(sec_master_key_);
    std::memset(&sec_session_, 0, sizeof(sec_session_));
    sec_rx_len_        = 0U;
    sec_rx_active_     = false;
    sec_hello_req_     = false;
    sec_auth_errors_   = 0U;
    sec_replay_errors_ = 0U;

    setDefaults();

    hal_.setAcquisition(false, rate_div_);
    hal_.writeDac(HeydemannCalibrator::kDacMidCode, HeydemannCalibrator::kDacMidCode);
    hal_.setHeadPower(head_pwr_);
    hal_.applyEncoderCtrl(static_cast<uint8_t>(enc_ctrl_ & ~LOWER_ENC_CTRL_ENABLE), true);
    hal_.applySerialConfig(StcSerialHost::baudFromIndex(serial_.serCfg()),
                           StcSerialHost::swapFromCfg(serial_.serCfg()));
    updateJ3Limits();

    /* Force initial DRDY de-assertion */
    drdy_asserted_ = true;
    updateDrdy();
}

void LowerBoardApp::resetAccumulator() {
    acc_[0] = 0;
    acc_[1] = 0;
    acc_count_ = 0U;
    polar_staged_ = false;
}

void LowerBoardApp::resetTtlTvState() {
    ttl_tv_min_cnt_     = 0;
    ttl_tv_max_cnt_     = 0;
    ttl_tv_span_primed_ = false;
    tv_ttl_a_q8_        = 0;
    tv_ttl_b_q8_        = 0;
    tv_ttl_a_permille_  = LOWER_TV_INVALID;
    tv_ttl_b_permille_  = LOWER_TV_INVALID;
    ttl_wave_.duty_a_permille = LOWER_TV_INVALID;
    ttl_wave_.duty_b_permille = LOWER_TV_INVALID;
}

void LowerBoardApp::resetHilbertState() {
    h1_decim_          = 32U;
    h1_sub_            = 0U;
    h1_idx_            = 0U;
    h1_dir_            = 0;
    h1_ready_          = false;
    h1_prev_phase64_   = cordic_.accumPhase64();
    h1_start_phase64_  = 0;
    h1_prev_sample_phase64_ = 0;
    h1_min_dph_        = 0ULL;
    h1_max_dph_        = 0ULL;
    h1_prev_ms_        = 0U;
    h1_rate_primed_    = false;
    h1_cyc_dhz_        = 0U;
    ph_err_1vpp_q8_    = 0;
    ph_err_1vpp_ddeg_  = 0;
    ph_err_1vpp_valid_ = false;
    ph_err_ttl_q8_     = 0;
    ph_err_ttl_ddeg_   = 0;
    ph_err_ttl_valid_  = false;
    ttl_ph_start_cnt_  = 0;
    ttl_ph_dir_        = 0;
    ttl_ph_primed_     = false;
}

void LowerBoardApp::updateHilbertDecim() {
    /* Target ~6 full electrical cycles inside 128 uniform-time samples. */
    const uint32_t fs_hz = 1000000U / (static_cast<uint32_t>(rate_div_) + 1U);
    if (h1_cyc_dhz_ == 0U) {
        return;
    }
    const uint64_t num = static_cast<uint64_t>(fs_hz) * 60ULL;
    const uint64_t den = static_cast<uint64_t>(h1_cyc_dhz_) * static_cast<uint64_t>(kHilbert1VppLen);
    uint64_t decim = (den > 0ULL) ? ((num + (den / 2ULL)) / den) : 32ULL;
    if (decim < 1ULL)    { decim = 1ULL; }
    if (decim > 2048ULL) { decim = 2048ULL; }
    h1_decim_ = static_cast<uint16_t>(decim);
}

bool LowerBoardApp::popHilbert1VppIntoEstimator() {
    if (!h1_ready_ || (esp_ota_stm_state_ != LOWER_ESP_OTA_STM_IDLE)) {
        return false;
    }
    const bool loaded = hilbert_.load1Vpp(shared_buf_.h1.sin, shared_buf_.h1.cos, kHilbert1VppLen);
    h1_idx_   = 0U;
    h1_sub_   = 0U;
    h1_dir_   = 0;
    h1_ready_ = false;
    h1_start_phase64_       = 0;
    h1_prev_sample_phase64_ = 0;
    h1_min_dph_             = 0ULL;
    h1_max_dph_             = 0ULL;
    updateHilbertDecim();
    return loaded;
}

void LowerBoardApp::commitHilbert1VppResult(const HilbertPhaseEstimator::Result &res) {
    if (!res.valid) {
        return;
    }
    const int32_t target_q8 = static_cast<int32_t>(res.err_ddeg) * 256;
    if (!ph_err_1vpp_valid_) {
        ph_err_1vpp_q8_    = target_q8;
        ph_err_1vpp_valid_ = true;
    } else {
        ph_err_1vpp_q8_ += (target_q8 - ph_err_1vpp_q8_) / 4;
    }
    const int32_t rounded = (ph_err_1vpp_q8_ >= 0) ? ((ph_err_1vpp_q8_ + 128) / 256)
                                                   : ((ph_err_1vpp_q8_ - 128) / 256);
    ph_err_1vpp_ddeg_ = static_cast<int16_t>(
        (rounded < -900) ? -900 : (rounded > 900) ? 900 : rounded);
}

bool LowerBoardApp::processHilbert1Vpp() {
    if (!popHilbert1VppIntoEstimator()) {
        return false;
    }
    HilbertPhaseEstimator::Result res{};
    const bool ok = hilbert_.computeLoaded1Vpp(res);
    commitHilbert1VppResult(res);
    return ok;
}

void LowerBoardApp::updateDrdy() {
    uint32_t threshold = (drdy_th_ == 0U) ? 1U : drdy_th_;
    if ((work_mode_ & LOWER_MODE_TTL) != 0U) {
        if (threshold > 20U) { threshold = 20U; }
    } else {
        threshold = (threshold + 1U) / 2U;
        if (threshold == 0U) { threshold = 1U; }
    }
    const bool should_assert = fifo_.count() >= threshold;
    if (should_assert != drdy_asserted_) {
        drdy_asserted_ = should_assert;
        hal_.setDrdy(should_assert);
    }
}

void LowerBoardApp::updateJ3Limits() {
    const unsigned mode = (out_cfg_ & LOWER_OUT_CFG_PQ_MASK) >> LOWER_OUT_CFG_PQ_SHIFT;
    bool p = false;
    bool q = false;
    switch (mode) {
    case 0U: /* J1 */
        p = (io_status_ & LOWER_IO_J1_P) != 0U;
        q = (io_status_ & LOWER_IO_J1_Q) != 0U;
        break;
    case 1U: /* J2 */
        p = (io_status_ & LOWER_IO_J2_P) != 0U;
        q = (io_status_ & LOWER_IO_J2_Q) != 0U;
        break;
    case 2U: /* J1 | J2 */
        p = (io_status_ & (LOWER_IO_J1_P | LOWER_IO_J2_P)) != 0U;
        q = (io_status_ & (LOWER_IO_J1_Q | LOWER_IO_J2_Q)) != 0U;
        break;
    default: /* disabled */
        break;
    }
    hal_.setJ3Limits(p, q);
}

void LowerBoardApp::pushSampleRecord(const int16_t ch[LOWER_CHANNEL_COUNT]) {
    lower_sample_t sample{};
    sample.seq = seq_++;
    std::memcpy(sample.ch, ch, sizeof(sample.ch));
    latest_ = sample;
    (void)fifo_.push(sample);
    updateDrdy();
}

uint8_t LowerBoardApp::status() const {
    uint8_t st = 0U;
    if (!fifo_.isEmpty()) {
        st |= LOWER_STATUS_FIFO_NONEMPTY;
    }
    if (fifo_.overflow()) {
        st |= LOWER_STATUS_FIFO_OVERFLOW;
    }
    if ((ctrl_ & LOWER_CTRL_RUN) != 0U) {
        st |= LOWER_STATUS_RUNNING;
    }
    if (power_.isCharging()) {
        st |= LOWER_STATUS_CHARGING;
    }
    if (power_.isLowBattery()) {
        st |= LOWER_STATUS_LOW_BATTERY;
    }
    if (adc_fault_) {
        st |= LOWER_STATUS_ADC_FAULT;
    }
    if ((io_status_ & (LOWER_IO_J1_P | LOWER_IO_J1_Q | LOWER_IO_J2_P | LOWER_IO_J2_Q)) != 0U) {
        st |= LOWER_STATUS_LIMIT_ACTIVE;
    }
    if (zero_event_) {
        st |= LOWER_STATUS_ZERO_EVENT;
    }
    return st;
}

void LowerBoardApp::updateTtlDirection(int32_t j2_count) {
    static constexpr uint32_t kTtlIdleTimeoutSamples = 2500U; /* 50 ms @ 50 kHz */
    const int32_t delta = j2_count - ttl_prev_raw_;
    ttl_prev_raw_ = j2_count;
    if (delta > 0) {
        dir_ttl_ = LOWER_DIR_FORWARD;
        ttl_idle_samples_ = 0U;
    } else if (delta < 0) {
        dir_ttl_ = LOWER_DIR_REVERSE;
        ttl_idle_samples_ = 0U;
    } else {
        if (ttl_idle_samples_ < kTtlIdleTimeoutSamples) {
            ttl_idle_samples_++;
        } else {
            dir_ttl_ = LOWER_DIR_STOPPED;
        }
    }
}

int64_t LowerBoardApp::computePosNm(int32_t count, uint32_t divisor) const {
    const uint32_t div = (divisor == 0U) ? 1U : divisor;
    const int64_t num = static_cast<int64_t>(count) * static_cast<int64_t>(pitch_nm_);
    const int64_t half = static_cast<int64_t>(div / 2U);
    return (num >= 0) ? ((num + half) / static_cast<int64_t>(div))
                      : ((num - half) / static_cast<int64_t>(div));
}

bool LowerBoardApp::isCalOutputActive() const {
    return ((work_mode_ & LOWER_MODE_CAL_OUT_EN) != 0U) &&
           ((out_cfg_ & LOWER_OUT_CFG_DAC_EN) != 0U) &&
           ((work_mode_ & LOWER_MODE_TTL) == 0U);
}

void LowerBoardApp::zeroAllPositions() {
    cordic_.zeroPosition();
    stc_cordic_.zeroPosition();
    enc_clear_req_          = true;
    enc_dirty_              = true;
    encoder_.j2_count       = 0;
    encoder_.j2_index_pos   = 0;
    encoder_.j2_index_count = 0U;
    encoder_.j1_z_seq       = 0U;
    encoder_.j1_z_count     = 0U;
    encoder_.flags         &= static_cast<uint8_t>(LOWER_ENC_FLAG_J1_Z_LEVEL |
                                                   LOWER_ENC_FLAG_J2_Z_LEVEL);
    zero_event_             = false;
    ttl_prev_raw_           = 0;
    ttl_idle_samples_       = 0U;
    dir_ttl_                = LOWER_DIR_STOPPED;
    ttl_rate_prev_cnt_      = 0;
    ttl_rate_primed_        = false;
    ttl_edge_rate_hz_       = 0U;
    vel_edges_s_            = 0;
    std::memset(ttl_cnt_hist_, 0, sizeof(ttl_cnt_hist_));
    ttl_hist_idx_           = 0U;
    ttl_hist_primed_        = false;
    ttl_sim_phase_u16_      = 0U;
    ttl_a_streak_           = 0U;
    ttl_b_streak_           = 0U;
    ttl_seen_a_             = false;
    ttl_seen_b_             = false;
    ttl_dma_both_armed_     = false;
    ttl_single_fault_       = false;
    ttl_fault_a_only_       = false;
    ttl_fault_b_only_       = false;
    ttl_tv_span_primed_     = false;
    ttl_ph_primed_          = false;
    ttl_ph_dir_             = 0;
}

lower_cordic_telem_t LowerBoardApp::cordicTelem() const {
    lower_cordic_telem_t t{};
    const int32_t pos_1vpp = cordic_.position();
    const int32_t pos_ttl  = encoder_.j2_count;
    const bool is_ttl      = (work_mode_ & LOWER_MODE_TTL) != 0U;
    const CordicDecoder &liss = is_ttl ? stc_cordic_ : cordic_;
    /*
     * 1Vpp resolution = pitch_nm / interp_1vpp
     * TTL  resolution = pitch_nm / 4 / interp_ttl  (built-in 4x quadrature edges)
     */
    const uint32_t active_div = is_ttl
        ? (static_cast<uint32_t>(interp_ttl_) * LOWER_TTL_QUAD_FACTOR)
        : static_cast<uint32_t>(cordic_.interpolation());

    t.pos_active       = is_ttl ? pos_ttl : pos_1vpp;
    t.pos_nm           = computePosNm(t.pos_active, active_div);
    t.pos_1vpp         = pos_1vpp;
    t.pos_ttl          = pos_ttl;
    t.cycles_1vpp      = cordic_.cycles();
    t.ttl_edge_rate_hz = ttl_edge_rate_hz_;
    t.phase_u16        = liss.phaseU16();
    t.radius_counts    = liss.radiusCounts();
    t.vpp_avg_mv       = liss.vppAvgMv();
    t.sin_vpp_mv       = liss.sinVppMv();
    t.cos_vpp_mv       = liss.cosVppMv();
    t.radius_min_mv    = liss.radiusMinMv();
    t.radius_max_mv    = liss.radiusMaxMv();
    t.dir_1vpp         = cordic_.direction();
    t.dir_ttl          = dir_ttl_;
    t.signal_quality   = liss.signalQuality();
    t.mode_echo        = work_mode_ & LOWER_MODE_PERSIST_MASK;
    t.phase_err_ddeg   = is_ttl ? ph_err_ttl_ddeg_ : ph_err_1vpp_ddeg_;
    t.tv_a_permille    = is_ttl ? tv_ttl_a_permille_ : cordic_.tvAPermille();
    t.tv_b_permille    = is_ttl ? tv_ttl_b_permille_ : cordic_.tvBPermille();
    if (is_ttl ? ph_err_ttl_valid_ : ph_err_1vpp_valid_) {
        t.signal_quality |= LOWER_SIG_PHASE_VALID;
    }
    return t;
}

void LowerBoardApp::onAdcSample(int16_t raw_sin, int16_t raw_cos, int32_t j2_count) {
    if ((ctrl_ & LOWER_CTRL_RUN) == 0U) {
        return;
    }
    encoder_.j2_count = j2_count;
    if ((work_mode_ & LOWER_MODE_TTL) == 0U) {
        updateTtlDirection(j2_count);
    }
    if ((work_mode_ & LOWER_MODE_TTL) != 0U) {
        return;
    }

    /* Full trigger-rate Heydemann calibration & gated J3 DAC output */
    const HeydemannCalibrator::Result cal = calibrator_.apply(raw_sin, raw_cos);
    if (isCalOutputActive()) {
        hal_.writeDac(cal.dac_sin, cal.dac_cos);
    }

    /* Full trigger-rate hardware CORDIC 1Vpp interpolation, amplitude & direction */
    const bool cordic_cal = (work_mode_ & LOWER_MODE_CORDIC_USE_CAL) != 0U;
    const int16_t cordic_sin = cordic_cal ? cal.cal_sin : raw_sin;
    const int16_t cordic_cos = cordic_cal ? cal.cal_cos : raw_cos;
    cordic_.update(cordic_sin, cordic_cos, hal_);

    /* Adaptive uniform-time 1Vpp capture for discrete Hilbert phase error */
    if (!h1_ready_) {
        if (!cordic_.isMoving()) {
            h1_idx_ = 0U;
            h1_sub_ = 0U;
            h1_dir_ = 0;
        } else {
            bool skip_sub_inc = false;
            if (h1_sub_ == 0U) {
                const int64_t ph64 = cordic_.accumPhase64();
                bool accept = true;
                if (h1_idx_ == 0U) {
                    h1_start_phase64_       = ph64;
                    h1_prev_sample_phase64_ = ph64;
                    h1_min_dph_             = UINT64_MAX;
                    h1_max_dph_             = 0ULL;
                    h1_dir_                 = 0;
                } else {
                    const int64_t step = ph64 - h1_prev_sample_phase64_;
                    h1_prev_sample_phase64_ = ph64;
                    const int8_t sdir = (step > 0) ? 1 : ((step < 0) ? -1 : 0);
                    const uint64_t abs_step = (step < 0) ? static_cast<uint64_t>(-step)
                                                         : static_cast<uint64_t>(step);
                    if ((sdir == 0) ||
                        ((h1_dir_ != 0) && (sdir != h1_dir_)) ||
                        (abs_step < (1ULL << 25U)) ||
                        (abs_step > ((1ULL << 32U) / 6U))) {
                        h1_idx_ = 0U;
                        h1_sub_ = 0U;
                        h1_dir_ = 0;
                        accept = false;
                        skip_sub_inc = true;
                    } else {
                        if (h1_dir_ == 0) {
                            h1_dir_ = sdir;
                        }
                        if (abs_step < h1_min_dph_) { h1_min_dph_ = abs_step; }
                        if (abs_step > h1_max_dph_) { h1_max_dph_ = abs_step; }
                    }
                }
                if (accept && (esp_ota_stm_state_ == LOWER_ESP_OTA_STM_IDLE)) {
                    shared_buf_.h1.sin[h1_idx_] = cordic_sin;
                    shared_buf_.h1.cos[h1_idx_] = cordic_cos;
                    h1_idx_++;
                    if (h1_idx_ >= kHilbert1VppLen) {
                        const int64_t tot = ph64 - h1_start_phase64_;
                        const uint64_t abs_tot = (tot < 0) ? static_cast<uint64_t>(-tot)
                                                           : static_cast<uint64_t>(tot);
                        if ((abs_tot >= (2ULL << 32U)) &&
                            (abs_tot <= (16ULL << 32U)) &&
                            (h1_min_dph_ > 0ULL) &&
                            (h1_max_dph_ <= (h1_min_dph_ * 4ULL))) {
                            h1_ready_ = true;
                        } else {
                            h1_idx_ = 0U;
                            h1_sub_ = 0U;
                            h1_dir_ = 0;
                            skip_sub_inc = true;
                            updateHilbertDecim();
                        }
                    }
                }
            }
            if (!skip_sub_inc) {
                h1_sub_++;
                if (h1_sub_ >= h1_decim_) {
                    h1_sub_ = 0U;
                }
            }
        }
    }

    if ((src_sel_ != LOWER_SRC_J1_ADC_RAW) && (src_sel_ != LOWER_SRC_J1_ADC_CAL)) {
        return;
    }

    const uint16_t needed = static_cast<uint16_t>(1U << avg_log2_);
    const int16_t s = (src_sel_ == LOWER_SRC_J1_ADC_CAL) ? cal.cal_sin : raw_sin;
    const int16_t c = (src_sel_ == LOWER_SRC_J1_ADC_CAL) ? cal.cal_cos : raw_cos;

    acc_[0] += s;
    acc_[1] += c;
    last_enc_count_ = j2_count;
    acc_count_++;
    if (acc_count_ < needed) {
        return;
    }

    const int32_t rounding = (avg_log2_ == 0U) ? 0 : static_cast<int32_t>(1L << (avg_log2_ - 1U));
    const int16_t avg_sin = static_cast<int16_t>((acc_[0] + rounding) >> avg_log2_);
    const int16_t avg_cos = static_cast<int16_t>((acc_[1] + rounding) >> avg_log2_);
    acc_[0] = 0;
    acc_[1] = 0;
    acc_count_ = 0U;

    /* Compute polar (R_mv, phase_u16) directly on STM32 & pack 2 points per FIFO record */
    int32_t ph_q31 = 0;
    uint16_t rad_cnt = 0U;
    hal_.cordicPhaseModulus(avg_cos, avg_sin, ph_q31, rad_cnt);
    const uint16_t r_mv = cordic_.radiusToVppMv(rad_cnt);
    const uint16_t ph_u16 = static_cast<uint16_t>(static_cast<uint32_t>(ph_q31) >> 16U);

    if (!polar_staged_) {
        polar_r0_ = r_mv;
        polar_ph0_ = ph_u16;
        polar_staged_ = true;
        return;
    }
    polar_staged_ = false;
    const int16_t ch[LOWER_CHANNEL_COUNT] = {
        static_cast<int16_t>(polar_r0_),
        static_cast<int16_t>(polar_ph0_),
        static_cast<int16_t>(r_mv),
        static_cast<int16_t>(ph_u16),
    };
    pushSampleRecord(ch);
}

void LowerBoardApp::onJ1Zero(bool level) {
    if ((ctrl_ & LOWER_CTRL_RUN) != 0U) {
        if (level) {
            encoder_.flags |= LOWER_ENC_FLAG_J1_Z_LEVEL;
            encoder_.j1_z_seq = (static_cast<uint32_t>(cordic_.vppAvgMv()) << 16U) |
                                static_cast<uint32_t>(cordic_.phaseU16());
            encoder_.j1_z_count++;
            encoder_.flags |= static_cast<uint8_t>(LOWER_ENC_FLAG_J1_Z_LATCH |
                                                   LOWER_ENC_FLAG_J1_Z_VALID);
            zero_event_ = true;
        } else {
            encoder_.flags &= static_cast<uint8_t>(~LOWER_ENC_FLAG_J1_Z_LEVEL);
        }
    }
    if ((out_cfg_ & LOWER_OUT_CFG_Z_FROM_J2) == 0U) {
        hal_.setJ3Zero(level);
    }
}

void LowerBoardApp::onJ2Zero(int32_t count, bool level) {
    if ((ctrl_ & LOWER_CTRL_RUN) != 0U) {
        if (level) {
            encoder_.flags |= LOWER_ENC_FLAG_J2_Z_LEVEL;
            encoder_.j2_index_pos = count;
            encoder_.j2_index_count++;
            encoder_.flags |= static_cast<uint8_t>(LOWER_ENC_FLAG_J2_Z_LATCH |
                                                   LOWER_ENC_FLAG_J2_Z_VALID);
            zero_event_ = true;
        } else {
            encoder_.flags &= static_cast<uint8_t>(~LOWER_ENC_FLAG_J2_Z_LEVEL);
        }
    }
    if ((out_cfg_ & LOWER_OUT_CFG_Z_FROM_J2) != 0U) {
        hal_.setJ3Zero(level);
    }
}

void LowerBoardApp::updateZeroLevels(bool j1_z_level, bool j2_z_level) {
    if ((ctrl_ & LOWER_CTRL_RUN) == 0U) {
        encoder_.flags &= static_cast<uint8_t>(~(LOWER_ENC_FLAG_J1_Z_LEVEL |
                                                 LOWER_ENC_FLAG_J2_Z_LEVEL));
        hal_.setJ3Zero(((out_cfg_ & LOWER_OUT_CFG_Z_FROM_J2) != 0U) ? j2_z_level : j1_z_level);
        return;
    }
    if (j1_z_level) {
        encoder_.flags |= LOWER_ENC_FLAG_J1_Z_LEVEL;
    } else {
        encoder_.flags &= static_cast<uint8_t>(~LOWER_ENC_FLAG_J1_Z_LEVEL);
    }
    if (j2_z_level) {
        encoder_.flags |= LOWER_ENC_FLAG_J2_Z_LEVEL;
    } else {
        encoder_.flags &= static_cast<uint8_t>(~LOWER_ENC_FLAG_J2_Z_LEVEL);
    }
    hal_.setJ3Zero(((out_cfg_ & LOWER_OUT_CFG_Z_FROM_J2) != 0U) ? j2_z_level : j1_z_level);
}

void LowerBoardApp::onTtlPinSample(uint32_t now_ms, bool a_level, bool b_level) {
    if ((ctrl_ & LOWER_CTRL_RUN) == 0U) {
        ttl_pin_primed_     = false;
        ttl_seen_a_         = false;
        ttl_seen_b_         = false;
        ttl_a_streak_       = 0U;
        ttl_b_streak_       = 0U;
        ttl_dma_both_armed_ = false;
        ttl_single_fault_   = false;
        return;
    }
    ttl_chan_mon_armed_ = true;
    if (!ttl_pin_primed_) {
        ttl_prev_a_     = a_level;
        ttl_prev_b_     = b_level;
        ttl_pin_primed_ = true;
        return;
    }
    const bool a_chg = (a_level != ttl_prev_a_);
    const bool b_chg = (b_level != ttl_prev_b_);
    ttl_prev_a_ = a_level;
    ttl_prev_b_ = b_level;
    if (a_chg) {
        ttl_last_a_ms_ = now_ms;
        ttl_seen_a_    = true;
    }
    if (b_chg) {
        ttl_last_b_ms_ = now_ms;
        ttl_seen_b_    = true;
    }
    if (a_chg && b_chg) {
        ttl_a_streak_ = 0U;
        ttl_b_streak_ = 0U;
    } else if (a_chg) {
        if (ttl_a_streak_ < 0xFFFFU) { ttl_a_streak_++; }
        ttl_b_streak_ = 0U;
    } else if (b_chg) {
        if (ttl_b_streak_ < 0xFFFFU) { ttl_b_streak_++; }
        ttl_a_streak_ = 0U;
    }
}

bool LowerBoardApp::isTtlDualValid(uint32_t now_ms) const {
    if (!ttl_chan_mon_armed_) {
        return true;
    }
    if (ttl_single_fault_ && (static_cast<int32_t>(now_ms - ttl_fault_until_ms_) < 0)) {
        return false;
    }
    if (ttl_dma_both_armed_ && (static_cast<int32_t>(now_ms - ttl_dma_both_until_ms_) < 0)) {
        return true;
    }
    const bool a_rec = ttl_seen_a_ && ((now_ms - ttl_last_a_ms_) <= kTtlActiveWinMs);
    const bool b_rec = ttl_seen_b_ && ((now_ms - ttl_last_b_ms_) <= kTtlActiveWinMs);
    return a_rec && b_rec && (ttl_a_streak_ < 3U) && (ttl_b_streak_ < 3U);
}

void LowerBoardApp::updateIoStatus(uint8_t io_status) {
    if (io_status_ != io_status) {
        io_status_ = io_status;
        updateJ3Limits();
    }
    /* Debounced TPS2051B overcurrent protection (~200 ms sustained fault -> cut head 5V rails) */
    if ((io_status & LOWER_IO_PWR_FAULT) != 0U) {
        if (ocp_fault_cnt_ < kOcpDebounceCnt) {
            ocp_fault_cnt_++;
        }
        if ((ocp_fault_cnt_ >= kOcpDebounceCnt) && !ocp_tripped_ && (head_pwr_ != 0U)) {
            ocp_tripped_ = true;
            head_pwr_    = 0U;
            hal_.setHeadPower(0U);
        }
    } else {
        ocp_fault_cnt_ = 0U;
    }
}

void LowerBoardApp::updatePeriodicMetrics(uint32_t now_ms, int32_t j2_count) {
    if ((ctrl_ & LOWER_CTRL_RUN) == 0U) {
        ttl_edge_rate_hz_ = 0U;
        vel_edges_s_      = 0;
        dir_ttl_          = LOWER_DIR_STOPPED;
        ttl_rate_primed_  = false;
        return;
    }
    encoder_.j2_count = j2_count;
    if (!ttl_rate_primed_) {
        ttl_rate_primed_   = true;
        ttl_rate_prev_ms_  = now_ms;
        ttl_rate_prev_cnt_ = j2_count;
        ttl_edge_rate_hz_  = 0U;
        return;
    }

    const uint32_t dt_ms = now_ms - ttl_rate_prev_ms_;
    if (dt_ms < 50U) {
        return;
    }

    const int64_t delta = static_cast<int64_t>(j2_count) - static_cast<int64_t>(ttl_rate_prev_cnt_);
    if (!isTtlDualValid(now_ms)) {
        ttl_edge_rate_hz_  = 0U;
        vel_edges_s_       = 0;
        dir_ttl_           = LOWER_DIR_STOPPED;
        ttl_rate_prev_ms_  = now_ms;
        ttl_rate_prev_cnt_ = j2_count;
        return;
    }
    const uint64_t abs_delta = (delta < 0) ? static_cast<uint64_t>(-delta)
                                           : static_cast<uint64_t>(delta);
    const uint64_t rate = (abs_delta * 1000ULL + (dt_ms / 2U)) / dt_ms;
    ttl_edge_rate_hz_ = (rate > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : static_cast<uint32_t>(rate);

    if (delta > 0) {
        dir_ttl_ = LOWER_DIR_FORWARD;
        ttl_idle_samples_ = 0U;
    } else if (delta < 0) {
        dir_ttl_ = LOWER_DIR_REVERSE;
        ttl_idle_samples_ = 0U;
    } else {
        dir_ttl_ = LOWER_DIR_STOPPED;
    }

    ttl_rate_prev_ms_  = now_ms;
    ttl_rate_prev_cnt_ = j2_count;
}

bool LowerBoardApp::prepareStcTx(uint32_t now_ms, StcSerialHost::TxFrame &out) {
    return serial_.prepareTxFrame(now_ms, ctrl_, src_sel_, out);
}

void LowerBoardApp::tickStc(uint32_t now_ms) {
    StcSerialHost::TxFrame frame{};
    if (prepareStcTx(now_ms, frame) && (frame.len > 0U)) {
        hal_.uartSend(frame.port_j1, frame.data, frame.len);
    }
}

void LowerBoardApp::onMillisTick(uint32_t now_ms, int32_t j2_count) {
    last_now_ms_ = now_ms;
    if ((ctrl_ & LOWER_CTRL_RUN) == 0U) {
        vel_edges_s_        = 0;
        ttl_edge_rate_hz_   = 0U;
        dir_ttl_            = LOWER_DIR_STOPPED;
        ttl_hist_primed_    = false;
        ttl_ph_primed_      = false;
        ttl_tv_span_primed_ = false;
        return;
    }
    encoder_.j2_count = j2_count;

    /* Track traversed TTL edge span (20 um grating pitch = interp_ttl_ * 4 edges) */
    if (!ttl_tv_span_primed_) {
        ttl_tv_min_cnt_ = j2_count;
        ttl_tv_max_cnt_ = j2_count;
        ttl_tv_span_primed_ = true;
    } else {
        if (j2_count < ttl_tv_min_cnt_) { ttl_tv_min_cnt_ = j2_count; }
        if (j2_count > ttl_tv_max_cnt_) { ttl_tv_max_cnt_ = j2_count; }
    }

    /* 0. Measure 1Vpp electrical frequency (0.1 Hz) every 50 ms for adaptive Hilbert decimation */
    if ((work_mode_ & LOWER_MODE_TTL) == 0U) {
        const int64_t ph64 = cordic_.accumPhase64();
        if (!h1_rate_primed_) {
            h1_rate_primed_  = true;
            h1_prev_ms_      = now_ms;
            h1_prev_phase64_ = ph64;
        } else {
            const uint32_t dt_ms = now_ms - h1_prev_ms_;
            if (dt_ms >= 50U) {
                const int64_t dph = ph64 - h1_prev_phase64_;
                const uint64_t mag = (dph < 0) ? static_cast<uint64_t>(-dph)
                                               : static_cast<uint64_t>(dph);
                const uint64_t dhz = (mag * 10000ULL) / (static_cast<uint64_t>(dt_ms) << 32U);
                h1_cyc_dhz_ = (dhz > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : static_cast<uint32_t>(dhz);
                h1_prev_ms_ = now_ms;
                h1_prev_phase64_ = ph64;
                if (h1_idx_ == 0U) {
                    updateHilbertDecim();
                }
            }
        }
    }

    /* 1. 20 ms sliding millisecond-window smoother for STC32 amplitude (used ONLY for radius) */
    if (stc_win_total_cnt_ > 0U) {
        const uint16_t mean_rad = static_cast<uint16_t>(
            (stc_win_total_sum_ + (stc_win_total_cnt_ / 2U)) / stc_win_total_cnt_);
        stc_cordic_.updateAmplitudeFromRadius(mean_rad, stc_win_clipped_);
    }
    stc_win_idx_ = static_cast<uint8_t>((stc_win_idx_ + 1U) % kStcWinMs);
    stc_win_total_sum_ -= stc_win_sum_[stc_win_idx_];
    stc_win_total_cnt_ -= stc_win_cnt_[stc_win_idx_];
    stc_win_sum_[stc_win_idx_] = 0U;
    stc_win_cnt_[stc_win_idx_] = 0U;
    stc_win_clipped_ = false;

    /* 2. 20 ms sliding signed TTL velocity (edges/s) from TIM2 hardware counter */
    const bool dual_ok = isTtlDualValid(now_ms);
    if (!ttl_hist_primed_) {
        for (size_t i = 0U; i < kTtlVelWinMs; ++i) {
            ttl_cnt_hist_[i] = j2_count;
        }
        ttl_hist_primed_ = true;
        vel_edges_s_ = 0;
        ttl_edge_rate_hz_ = 0U;
    } else {
        const int32_t old_cnt = ttl_cnt_hist_[ttl_hist_idx_];
        ttl_cnt_hist_[ttl_hist_idx_] = j2_count;
        ttl_hist_idx_ = static_cast<uint8_t>((ttl_hist_idx_ + 1U) % kTtlVelWinMs);

        if (!dual_ok) {
            vel_edges_s_ = 0;
            ttl_edge_rate_hz_ = 0U;
            dir_ttl_ = LOWER_DIR_STOPPED;
        } else {
            const int64_t delta20 = static_cast<int64_t>(j2_count) - static_cast<int64_t>(old_cnt);
            const int64_t vel = delta20 * static_cast<int64_t>(1000U / kTtlVelWinMs);
            vel_edges_s_ = (vel > INT32_MAX) ? INT32_MAX
                         : (vel < INT32_MIN) ? INT32_MIN
                         : static_cast<int32_t>(vel);
            ttl_edge_rate_hz_ = (vel < 0) ? static_cast<uint32_t>(-vel) : static_cast<uint32_t>(vel);
            if (vel > 0) {
                dir_ttl_ = LOWER_DIR_FORWARD;
            } else if (vel < 0) {
                dir_ttl_ = LOWER_DIR_REVERSE;
            } else {
                dir_ttl_ = LOWER_DIR_STOPPED;
            }
        }
    }

    /* Track monotonic TTL travel for full-pitch Pha update gating */
    if (!dual_ok || (vel_edges_s_ == 0)) {
        ttl_ph_primed_ = false;
        ttl_ph_dir_    = 0;
    } else {
        const int8_t vdir = (vel_edges_s_ > 0) ? 1 : -1;
        if (!ttl_ph_primed_ || (vdir != ttl_ph_dir_)) {
            ttl_ph_start_cnt_ = j2_count;
            ttl_ph_dir_       = vdir;
            ttl_ph_primed_    = true;
        }
    }

    /* 3. Velocity-driven synthetic TTL Lissajous circle (2000 pts/s = 1 packed 2-pt FIFO record / 1 ms).
     *    Strictly gated: emit ZERO points when stationary or single-channel fault occurs. */
    if (((ctrl_ & LOWER_CTRL_RUN) != 0U) && ((work_mode_ & LOWER_MODE_TTL) != 0U)) {
        if (!dual_ok || (vel_edges_s_ == 0)) {
            stc_cordic_.setDisplayPhase(ttl_sim_phase_u16_, false);
            return;
        }
        uint64_t mag = (static_cast<uint64_t>(ttl_edge_rate_hz_) * 65536ULL) / 8000ULL;
        if (mag < 16ULL)  { mag = 16ULL; }   /* >= 0.088 deg/pt -> <= 4096 pts/rev */
        if (mag > 182ULL) { mag = 182ULL; }  /* <= 1.00  deg/pt -> >= 360 pts/rev  */
        const int32_t step = (vel_edges_s_ > 0) ? static_cast<int32_t>(mag)
                                                : -static_cast<int32_t>(mag);
        const uint16_t ph0 = static_cast<uint16_t>(static_cast<int32_t>(ttl_sim_phase_u16_) + step);
        const uint16_t ph1 = static_cast<uint16_t>(static_cast<int32_t>(ph0) + step);
        ttl_sim_phase_u16_ = ph1;
        stc_cordic_.setDisplayPhase(ph1, true);

        const uint16_t r_ttl_mv = static_cast<uint16_t>((stc_cordic_.vppAvgMv() + 1U) / 2U);
        const int16_t ch[LOWER_CHANNEL_COUNT] = {
            static_cast<int16_t>(r_ttl_mv),
            static_cast<int16_t>(ph0),
            static_cast<int16_t>(r_ttl_mv),
            static_cast<int16_t>(ph1),
        };
        pushSampleRecord(ch);
    }
}

void LowerBoardApp::updateTtlWave(uint32_t now_ms, const lower_ttl_wave_t &wave) {
    if ((ctrl_ & LOWER_CTRL_RUN) == 0U) {
        return;
    }
    ttl_chan_mon_armed_ = true;
    ttl_wave_ = wave;

    const bool dma_a = (wave.flags & LOWER_TTL_WAVE_A_ACTIVE) != 0U;
    const bool dma_b = (wave.flags & LOWER_TTL_WAVE_B_ACTIVE) != 0U;
    if (dma_a && dma_b) {
        ttl_dma_both_armed_    = true;
        ttl_dma_both_until_ms_ = now_ms + kTtlDmaValidHoldMs;
        ttl_single_fault_      = false;
        ttl_fault_a_only_      = false;
        ttl_fault_b_only_      = false;
        ttl_last_a_ms_         = now_ms;
        ttl_last_b_ms_         = now_ms;
        ttl_seen_a_            = true;
        ttl_seen_b_            = true;
        ttl_a_streak_          = 0U;
        ttl_b_streak_          = 0U;
    } else if (dma_a && !dma_b) {
        ttl_dma_both_armed_ = false;
        ttl_single_fault_   = true;
        ttl_fault_until_ms_ = now_ms + kTtlFaultHoldMs;
        ttl_fault_a_only_   = true;
        ttl_fault_b_only_   = false;
        ttl_last_a_ms_      = now_ms;
        ttl_seen_a_         = true;
    } else if (!dma_a && dma_b) {
        ttl_dma_both_armed_ = false;
        ttl_single_fault_   = true;
        ttl_fault_until_ms_ = now_ms + kTtlFaultHoldMs;
        ttl_fault_a_only_   = false;
        ttl_fault_b_only_   = true;
        ttl_last_b_ms_      = now_ms;
        ttl_seen_b_         = true;
    } else {
        /* Merge slow Tier-2 pin-polling activity into flags so slow single-channel faults also surface */
        const bool a_rec = ttl_seen_a_ && ((now_ms - ttl_last_a_ms_) <= kTtlActiveWinMs);
        const bool b_rec = ttl_seen_b_ && ((now_ms - ttl_last_b_ms_) <= kTtlActiveWinMs);
        if (a_rec && (!b_rec || (ttl_a_streak_ >= 3U))) {
            ttl_wave_.flags |= LOWER_TTL_WAVE_A_ACTIVE;
            ttl_wave_.flags &= static_cast<uint8_t>(~LOWER_TTL_WAVE_B_ACTIVE);
        } else if (b_rec && (!a_rec || (ttl_b_streak_ >= 3U))) {
            ttl_wave_.flags |= LOWER_TTL_WAVE_B_ACTIVE;
            ttl_wave_.flags &= static_cast<uint8_t>(~LOWER_TTL_WAVE_A_ACTIVE);
        } else if (a_rec && b_rec) {
            ttl_wave_.flags |= static_cast<uint8_t>(LOWER_TTL_WAVE_A_ACTIVE | LOWER_TTL_WAVE_B_ACTIVE);
        }
    }

    const int64_t pitch_edges = static_cast<int64_t>(interp_ttl_) * static_cast<int64_t>(LOWER_TTL_QUAD_FACTOR);
    const int64_t span_edges = ttl_tv_span_primed_
        ? (static_cast<int64_t>(ttl_tv_max_cnt_) - static_cast<int64_t>(ttl_tv_min_cnt_))
        : 0;
    if (isTtlDualValid(now_ms) &&
        (wave.duty_a_permille <= 1000U) &&
        (wave.duty_b_permille <= 1000U) &&
        (span_edges >= pitch_edges)) {
        const int32_t ta_q8 = static_cast<int32_t>(wave.duty_a_permille) * 256;
        const int32_t tb_q8 = static_cast<int32_t>(wave.duty_b_permille) * 256;
        if (tv_ttl_a_permille_ > 1000U) {
            tv_ttl_a_q8_ = ta_q8;
        } else {
            tv_ttl_a_q8_ += (ta_q8 - tv_ttl_a_q8_) / 4;
        }
        if (tv_ttl_b_permille_ > 1000U) {
            tv_ttl_b_q8_ = tb_q8;
        } else {
            tv_ttl_b_q8_ += (tb_q8 - tv_ttl_b_q8_) / 4;
        }
        tv_ttl_a_permille_ = static_cast<uint16_t>((tv_ttl_a_q8_ + 128) / 256);
        tv_ttl_b_permille_ = static_cast<uint16_t>((tv_ttl_b_q8_ + 128) / 256);
        ttl_tv_min_cnt_ = encoder_.j2_count;
        ttl_tv_max_cnt_ = encoder_.j2_count;
        ttl_tv_span_primed_ = true;
    }
    ttl_wave_.duty_a_permille = tv_ttl_a_permille_;
    ttl_wave_.duty_b_permille = tv_ttl_b_permille_;

    if (!isTtlDualValid(now_ms)) {
        ttl_wave_.vel_edges_s = 0;
        ttl_wave_.flags &= static_cast<uint8_t>(~LOWER_TTL_WAVE_PHASE_VALID);
        if (ttl_single_fault_) {
            ph_err_ttl_valid_ = false;
        }
    } else if ((ttl_wave_.flags & LOWER_TTL_WAVE_PHASE_VALID) != 0U) {
        const int32_t abs_vel = (vel_edges_s_ < 0) ? -vel_edges_s_ : vel_edges_s_;
        const int64_t net_disp = static_cast<int64_t>(encoder_.j2_count) -
                                 static_cast<int64_t>(ttl_ph_start_cnt_);
        const int64_t abs_disp = (net_disp < 0) ? -net_disp : net_disp;
        if (ttl_ph_primed_ && (abs_vel >= 80) && (abs_disp >= pitch_edges)) {
            const int16_t abs_dph = (ttl_wave_.phase_diff_ddeg < 0)
                ? static_cast<int16_t>(-ttl_wave_.phase_diff_ddeg)
                : ttl_wave_.phase_diff_ddeg;
            const int16_t err_ddeg = static_cast<int16_t>(abs_dph - 900);
            const int32_t target_q8 = static_cast<int32_t>(err_ddeg) * 256;
            if (!ph_err_ttl_valid_) {
                ph_err_ttl_q8_    = target_q8;
                ph_err_ttl_valid_ = true;
            } else {
                ph_err_ttl_q8_ += (target_q8 - ph_err_ttl_q8_) / 4;
            }
            const int32_t rounded = (ph_err_ttl_q8_ >= 0) ? ((ph_err_ttl_q8_ + 128) / 256)
                                                          : ((ph_err_ttl_q8_ - 128) / 256);
            ph_err_ttl_ddeg_ = static_cast<int16_t>(
                (rounded < -900) ? -900 : (rounded > 900) ? 900 : rounded);
            ttl_ph_start_cnt_ = encoder_.j2_count;
        }
    }
}

void LowerBoardApp::onStcRxByte(bool port_j1, uint8_t byte) {
    int16_t sin_d[ADC_DEBUG_MAX_DIFF_BATCH]{};
    int16_t cos_d[ADC_DEBUG_MAX_DIFF_BATCH]{};
    uint8_t count = 0U;
    if (serial_.onRxByteDiff(port_j1, byte, ctrl_, src_sel_, sin_d, cos_d, count) &&
        ((ctrl_ & LOWER_CTRL_RUN) != 0U)) {
        for (uint8_t k = 0U; k < count; ++k) {
            int32_t ph_q31 = 0;
            uint16_t rad_cnt = 0U;
            hal_.cordicPhaseModulus(cos_d[k], sin_d[k], ph_q31, rad_cnt);
            stc_win_sum_[stc_win_idx_] += rad_cnt;
            stc_win_cnt_[stc_win_idx_]++;
            stc_win_total_sum_ += rad_cnt;
            stc_win_total_cnt_++;
            if ((sin_d[k] >= 3900) || (sin_d[k] <= -3900) ||
                (cos_d[k] >= 3900) || (cos_d[k] <= -3900)) {
                stc_win_clipped_ = true;
            }
        }
    }
}

void LowerBoardApp::updatePowerRailCode14(int32_t code14, uint32_t vref_mv, uint32_t ratio_milli) {
    power_.updateFromCode14(code14, vref_mv, ratio_milli);
}

void LowerBoardApp::setPower(const lower_power_t &power) {
    power_.setPower(power);
}

void LowerBoardApp::setI2cMasterKey(const uint8_t key[LOWER_SEC_KEY_LEN]) {
    std::memcpy(sec_master_key_, key, LOWER_SEC_KEY_LEN);
    std::memset(&sec_session_, 0, sizeof(sec_session_));
    sec_rx_len_    = 0U;
    sec_rx_active_ = false;
    sec_hello_req_ = false;
}

void LowerBoardApp::provBegin(const uint8_t uid[12], const uint8_t key[LOWER_SEC_KEY_LEN]) {
    std::memcpy(prov_uid_, uid, 12U);
    std::memcpy(prov_i2c_key_, key, LOWER_SEC_KEY_LEN);
    prov_stm_state_ = LOWER_PROV_STM_PENDING;
    prov_esp_state_ = LOWER_PROV_ESP_IDLE;
    prov_esp_err_   = 0U;
    prov_ack_len_   = 0U;
}

void LowerBoardApp::provReset() {
    std::memset(prov_i2c_key_, 0, sizeof(prov_i2c_key_));
    prov_stm_state_ = LOWER_PROV_STM_IDLE;
    prov_esp_state_ = LOWER_PROV_ESP_IDLE;
    prov_esp_err_   = 0U;
    prov_ack_len_   = 0U;
}

void LowerBoardApp::setAdcFault(bool fault) {
    adc_fault_ = fault;
}

void LowerBoardApp::writeCtrl(uint8_t value) {
    if (esp_ota_stm_state_ != LOWER_ESP_OTA_STM_IDLE) {
        value &= static_cast<uint8_t>(~LOWER_CTRL_RUN);
    }
    const uint8_t old_run = ctrl_ & LOWER_CTRL_RUN;
    if ((value & LOWER_CTRL_SOFT_RESET) != 0U) {
        setDefaults();
        acq_dirty_     = true;
        enc_dirty_     = true;
        enc_clear_req_ = true;
        pwr_dirty_     = true;
        out_dirty_     = true;
        serial_.markCfgDirty();
        updateDrdy();
        return;
    }
    if ((value & LOWER_CTRL_FIFO_CLEAR) != 0U) {
        fifo_.clear();
        resetAccumulator();
        updateDrdy();
    }
    ctrl_ = value & static_cast<uint8_t>(LOWER_CTRL_RUN | LOWER_CTRL_TUNNEL);
    if ((ctrl_ & LOWER_CTRL_RUN) != old_run) {
        resetAccumulator();
        if ((ctrl_ & LOWER_CTRL_RUN) != 0U) {
            if ((work_mode_ & LOWER_MODE_TTL) != 0U) {
                src_sel_ = LOWER_SRC_J2_STC;
                if (serial_.pollMs() == 0U) {
                    serial_.setPollMs(StcSerialHost::kDefaultPollMs);
                }
                serial_.cancelPending();
            }
        } else {
            vel_edges_s_        = 0;
            ttl_edge_rate_hz_   = 0U;
            dir_ttl_            = LOWER_DIR_STOPPED;
            ttl_rate_primed_    = false;
            ttl_hist_primed_    = false;
            ttl_ph_primed_      = false;
            ttl_ph_dir_         = 0;
            ttl_tv_span_primed_ = false;
            ttl_pin_primed_     = false;
            ttl_seen_a_         = false;
            ttl_seen_b_         = false;
            ttl_a_streak_       = 0U;
            ttl_b_streak_       = 0U;
            ttl_dma_both_armed_ = false;
            ttl_single_fault_   = false;
            std::memset(stc_win_sum_, 0, sizeof(stc_win_sum_));
            std::memset(stc_win_cnt_, 0, sizeof(stc_win_cnt_));
            stc_win_total_sum_  = 0ULL;
            stc_win_total_cnt_  = 0U;
            stc_win_idx_        = 0U;
            stc_win_clipped_    = false;
        }
        acq_dirty_ = true;
    }
}

void LowerBoardApp::writeWorkMode(uint8_t value) {
    const uint8_t prev_mode = work_mode_;
    if ((value & LOWER_MODE_ZERO_ALL) != 0U) {
        zeroAllPositions();
    }
    if ((value & LOWER_MODE_RESET_AMP_STATS) != 0U) {
        cordic_.resetAmpStats();
        stc_cordic_.resetAmpStats();
        resetTtlTvState();
        resetHilbertState();
    }

    /* Lock encoder type (1Vpp / TTL) and calibration mode while acquisition is running. */
    if ((ctrl_ & LOWER_CTRL_RUN) != 0U) {
        return;
    }

    work_mode_ = value & LOWER_MODE_PERSIST_MASK;
    const bool was_ttl = (prev_mode & LOWER_MODE_TTL) != 0U;
    const bool now_ttl = (work_mode_ & LOWER_MODE_TTL) != 0U;
    if (now_ttl) {
        /* TTL mode: always enforce J2 STC32 serial stream for Lissajous plot (even on reconnect). */
        src_sel_ = LOWER_SRC_J2_STC;
        if (serial_.pollMs() == 0U) {
            serial_.setPollMs(StcSerialHost::kDefaultPollMs);
        }
        if (now_ttl != was_ttl) {
            serial_.cancelPending();
            resetTtlTvState();
            resetHilbertState();
        }
    } else {
        /* 1Vpp mode: always enforce J1 internal ADC stream. */
        src_sel_ = ((work_mode_ & LOWER_MODE_CORDIC_USE_CAL) != 0U)
            ? LOWER_SRC_J1_ADC_CAL
            : LOWER_SRC_J1_ADC_RAW;
        if (now_ttl != was_ttl) {
            resetAccumulator();
            serial_.cancelPending();
            resetTtlTvState();
            resetHilbertState();
        }
    }

    if ((work_mode_ & (LOWER_MODE_TTL | LOWER_MODE_CAL_OUT_EN)) !=
        (prev_mode & (LOWER_MODE_TTL | LOWER_MODE_CAL_OUT_EN))) {
        out_dirty_ = true;
    }
}

void LowerBoardApp::applyPlainWriteByte(unsigned index, uint8_t value) {
    if (index == 0U) {
        reg_ptr_ = value;
        if (value == LOWER_REG_TUNNEL_TX) {
            serial_.beginTunnelTx();
        } else if (value == LOWER_REG_ESP_OTA_CTRL) {
            esp_ota_ack_len_ = 0U;
        } else if (value == LOWER_REG_UI_SYNC) {
            ui_sync_rx_len_ = 0U;
        } else if (value == LOWER_REG_PROV_I2C_ACK) {
            prov_ack_len_ = 0U;
        }
        return;
    }

    if (reg_ptr_ == LOWER_REG_TUNNEL_TX) {
        serial_.pushTunnelTxByte(value);
        return;
    }

    if ((reg_ptr_ >= LOWER_REG_CAL_PARAMS) &&
        (reg_ptr_ < (LOWER_REG_CAL_PARAMS + LOWER_CAL_PARAMS_LEN))) {
        calibrator_.stageByte(reg_ptr_ - LOWER_REG_CAL_PARAMS, value);
        reg_ptr_++;
        return;
    }

    if (reg_ptr_ == LOWER_REG_ESP_OTA_CTRL) {
        if (esp_ota_ack_len_ < LOWER_ESP_OTA_ACK_LEN) {
            esp_ota_ack_buf_[esp_ota_ack_len_++] = value;
        }
        return;
    }

    if (reg_ptr_ == LOWER_REG_UI_SYNC) {
        if (ui_sync_rx_len_ < LOWER_UI_SYNC_WRITE_LEN) {
            ui_sync_rx_buf_[ui_sync_rx_len_++] = value;
        }
        return;
    }

    if (reg_ptr_ == LOWER_REG_PROV_I2C_ACK) {
        if (prov_ack_len_ < LOWER_PROV_I2C_ACK_LEN) {
            prov_ack_buf_[prov_ack_len_++] = value;
        }
        return;
    }

    switch (reg_ptr_) {
    case LOWER_REG_CTRL:
        writeCtrl(value);
        break;
    case LOWER_REG_RATE_DIV:
        rate_div_ = static_cast<uint16_t>((rate_div_ & 0xFF00U) | value);
        acq_dirty_ = true;
        break;
    case LOWER_REG_RATE_DIV + 1U:
        rate_div_ = static_cast<uint16_t>((rate_div_ & 0x00FFU) | (static_cast<uint32_t>(value) << 8U));
        acq_dirty_ = true;
        break;
    case LOWER_REG_AVG_LOG2:
        avg_log2_ = (value > kAvgLog2Max) ? kAvgLog2Max : value;
        resetAccumulator();
        break;
    case LOWER_REG_DRDY_TH:
        drdy_th_ = value;
        updateDrdy();
        break;
    case LOWER_REG_ENC_CTRL:
        if ((value & LOWER_ENC_CTRL_CLEAR_CNT) != 0U) {
            zeroAllPositions();
        }
        enc_ctrl_ = value & static_cast<uint8_t>(LOWER_ENC_CTRL_ENABLE |
                                                 LOWER_ENC_CTRL_Z_CLEAR |
                                                 LOWER_ENC_CTRL_INVERT);
        cordic_.setInvertDirection((enc_ctrl_ & LOWER_ENC_CTRL_INVERT) != 0U);
        enc_dirty_ = true;
        break;
    case LOWER_REG_HEAD_PWR:
        if (esp_ota_stm_state_ != LOWER_ESP_OTA_STM_IDLE) {
            head_pwr_ = 0U;
        } else {
            head_pwr_ = value & LOWER_HEAD_PWR_ALL;
        }
        ocp_fault_cnt_ = 0U;
        ocp_tripped_   = false;
        pwr_dirty_ = true;
        break;
    case LOWER_REG_SRC_SEL:
        if (((ctrl_ & LOWER_CTRL_RUN) == 0U) && (value <= LOWER_SRC_J1_ADC_CAL)) {
            src_sel_ = value;
            resetAccumulator();
            serial_.cancelPending();
        }
        break;
    case LOWER_REG_STC_POLL_MS:
        serial_.setPollMs(value);
        break;
    case LOWER_REG_OUT_CFG:
        out_cfg_ = value;
        out_dirty_ = true;
        break;
    case LOWER_REG_SER_CFG:
        serial_.setSerCfg(value);
        break;
    case LOWER_REG_WORK_MODE:
        writeWorkMode(value);
        break;
    case LOWER_REG_INTERP_1VPP:
        if ((ctrl_ & LOWER_CTRL_RUN) == 0U) {
            interp_1vpp_staged_ = static_cast<uint16_t>((interp_1vpp_staged_ & 0xFF00U) | value);
            cordic_.setInterpolation(interp_1vpp_staged_);
        }
        break;
    case LOWER_REG_INTERP_1VPP + 1U:
        if ((ctrl_ & LOWER_CTRL_RUN) == 0U) {
            interp_1vpp_staged_ = static_cast<uint16_t>(
                (interp_1vpp_staged_ & 0x00FFU) | (static_cast<uint32_t>(value) << 8U));
            cordic_.setInterpolation(interp_1vpp_staged_);
        }
        break;
    case LOWER_REG_INTERP_TTL:
        if ((ctrl_ & LOWER_CTRL_RUN) == 0U) {
            interp_ttl_staged_ = static_cast<uint16_t>((interp_ttl_staged_ & 0xFF00U) | value);
            interp_ttl_ = (interp_ttl_staged_ < LOWER_INTERP_TTL_MIN) ? LOWER_INTERP_TTL_MIN
                        : (interp_ttl_staged_ > LOWER_INTERP_TTL_MAX) ? LOWER_INTERP_TTL_MAX
                        : interp_ttl_staged_;
        }
        break;
    case LOWER_REG_INTERP_TTL + 1U:
        if ((ctrl_ & LOWER_CTRL_RUN) == 0U) {
            interp_ttl_staged_ = static_cast<uint16_t>(
                (interp_ttl_staged_ & 0x00FFU) | (static_cast<uint32_t>(value) << 8U));
            interp_ttl_ = (interp_ttl_staged_ < LOWER_INTERP_TTL_MIN) ? LOWER_INTERP_TTL_MIN
                        : (interp_ttl_staged_ > LOWER_INTERP_TTL_MAX) ? LOWER_INTERP_TTL_MAX
                        : interp_ttl_staged_;
        }
        break;
    case LOWER_REG_PITCH_NM:
        if ((ctrl_ & LOWER_CTRL_RUN) == 0U) {
            pitch_nm_staged_ = static_cast<uint16_t>((pitch_nm_staged_ & 0xFF00U) | value);
            pitch_nm_ = (pitch_nm_staged_ < LOWER_PITCH_NM_MIN) ? LOWER_PITCH_NM_MIN : pitch_nm_staged_;
        }
        break;
    case LOWER_REG_PITCH_NM + 1U:
        if ((ctrl_ & LOWER_CTRL_RUN) == 0U) {
            pitch_nm_staged_ = static_cast<uint16_t>(
                (pitch_nm_staged_ & 0x00FFU) | (static_cast<uint32_t>(value) << 8U));
            pitch_nm_ = (pitch_nm_staged_ < LOWER_PITCH_NM_MIN) ? LOWER_PITCH_NM_MIN : pitch_nm_staged_;
        }
        break;
    case LOWER_REG_STC_P2:
        stc_p2_cmd_staged_ = value;
        stc_p2_staged_     = true;
        break;
    case LOWER_REG_STC_P2 + 1U:
        if (stc_p2_staged_) {
            stc_p2_staged_ = false;
            const bool port_j1 = ((stc_p2_cmd_staged_ & LOWER_STC_P2_PORT_AUTO) != 0U)
                ? ((work_mode_ & LOWER_MODE_TTL) == 0U)
                : ((stc_p2_cmd_staged_ & LOWER_STC_P2_PORT_J1) != 0U);
            const uint8_t cmd_code = stc_p2_cmd_staged_ & LOWER_STC_P2_CMD_MASK;
            serial_.requestP2Cmd(cmd_code, value, port_j1);
        }
        break;
    case LOWER_REG_FIFO_DATA:
        burst_request_ = (value == 0U) ? 1U
                       : (value > LOWER_FIFO_MAX_BURST) ? static_cast<uint8_t>(LOWER_FIFO_MAX_BURST)
                       : value;
        return;
    default:
        break;
    }
    reg_ptr_++;
}

void LowerBoardApp::commitPendingHwUpdates() {
    if (reg_ptr_ == LOWER_REG_TUNNEL_TX) {
        serial_.commitTunnelTx();
    }
    if (esp_ota_ack_len_ >= LOWER_ESP_OTA_ACK_LEN) {
        esp_ota_esp_state_   = esp_ota_ack_buf_[0];
        esp_ota_esp_err_     = esp_ota_ack_buf_[1];
        esp_ota_ack_seq_     = static_cast<uint16_t>(esp_ota_ack_buf_[2]) |
                               (static_cast<uint16_t>(esp_ota_ack_buf_[3]) << 8U);
        esp_ota_esp_fw_ver_  = esp_ota_ack_buf_[4];
        esp_ota_part_idx_    = esp_ota_ack_buf_[5];
        esp_ota_last_i2c_ms_ = last_now_ms_;
        esp_ota_ack_len_     = 0U;
    }
    if (ui_sync_rx_len_ >= LOWER_UI_SYNC_WRITE_LEN) {
        ui_sync_.ui_flags    = ui_sync_rx_buf_[0];
        ui_sync_.work_mode   = ui_sync_rx_buf_[1] & LOWER_MODE_PERSIST_MASK;
        ui_sync_.interp_1vpp = static_cast<uint16_t>(ui_sync_rx_buf_[2]) |
                               (static_cast<uint16_t>(ui_sync_rx_buf_[3]) << 8U);
        ui_sync_.interp_ttl  = static_cast<uint16_t>(ui_sync_rx_buf_[4]) |
                               (static_cast<uint16_t>(ui_sync_rx_buf_[5]) << 8U);
        ui_sync_.pitch_nm    = static_cast<uint16_t>(ui_sync_rx_buf_[6]) |
                               (static_cast<uint16_t>(ui_sync_rx_buf_[7]) << 8U);
        const uint8_t act    = ui_sync_rx_buf_[8];
        if (act != LOWER_UI_ACT_NONE) {
            ui_sync_.action_cmd = act;
            ui_sync_.action_seq++;
        }
        ui_sync_.origin      = LOWER_UI_ORIGIN_ESP32;
        ui_sync_.sync_seq++;
        esp_ota_last_i2c_ms_ = last_now_ms_;
        ui_sync_rx_len_      = 0U;
    }
    if (prov_ack_len_ >= LOWER_PROV_I2C_ACK_LEN) {
        prov_esp_state_      = prov_ack_buf_[0];
        prov_esp_err_        = prov_ack_buf_[1];
        esp_ota_last_i2c_ms_ = last_now_ms_;
        prov_ack_len_        = 0U;
    }
    (void)calibrator_.commitStaged();
    if (pwr_dirty_) {
        pwr_dirty_ = false;
        hal_.setHeadPower(head_pwr_);
        if (head_pwr_ == 0U) {
            zeroAllPositions();
            cordic_.resetAmpStats();
            stc_cordic_.resetAmpStats();
            resetTtlTvState();
            resetHilbertState();
            std::memset(&ttl_wave_, 0, sizeof(ttl_wave_));
            ttl_wave_.duty_a_permille = LOWER_TV_INVALID;
            ttl_wave_.duty_b_permille = LOWER_TV_INVALID;
        }
    }
    if (acq_dirty_) {
        acq_dirty_ = false;
        if (rate_div_ < kRateDivMin) {
            rate_div_ = kRateDivMin;
        }
        hal_.setAcquisition((ctrl_ & LOWER_CTRL_RUN) != 0U, rate_div_);
        enc_dirty_ = true;
    }
    if (enc_dirty_) {
        const bool clear = enc_clear_req_;
        enc_dirty_ = false;
        enc_clear_req_ = false;
        const uint8_t eff_enc = ((ctrl_ & LOWER_CTRL_RUN) != 0U)
            ? enc_ctrl_
            : static_cast<uint8_t>(enc_ctrl_ & ~LOWER_ENC_CTRL_ENABLE);
        hal_.applyEncoderCtrl(eff_enc, clear);
    }
    if (out_dirty_) {
        out_dirty_ = false;
        updateJ3Limits();
        if (!isCalOutputActive()) {
            hal_.writeDac(HeydemannCalibrator::kDacMidCode, HeydemannCalibrator::kDacMidCode);
        }
    }
    uint32_t baud = 0U;
    bool swap = false;
    if (serial_.consumeCfgDirty(baud, swap)) {
        hal_.applySerialConfig(baud, swap);
    }
}

void LowerBoardApp::onI2cRxByte(unsigned index, uint8_t value) {
    if (index == 0U) {
        if (value == LOWER_REG_SEC_HELLO) {
            sec_hello_req_ = true;
            sec_rx_active_ = false;
            sec_rx_len_    = 0U;
        } else if (value == LOWER_REG_SEC_FRAME) {
            sec_hello_req_ = false;
            sec_rx_active_ = true;
            sec_rx_[0]     = value;
            sec_rx_len_    = 1U;
        } else {
            /* Strict encrypted-only I2C: reject all plaintext register access. */
            sec_hello_req_ = false;
            sec_rx_active_ = false;
            sec_rx_len_    = 0U;
            sec_auth_errors_++;
        }
        return;
    }

    if (sec_rx_active_ && (sec_rx_len_ < kSecRxCapacity)) {
        sec_rx_[sec_rx_len_++] = value;
    }
}

void LowerBoardApp::onI2cCommit() {
    if (!sec_rx_active_) {
        return;
    }
    if ((sec_rx_len_ >= LOWER_SEC_OVERHEAD) && (sec_rx_[1] == LOWER_SEC_FLAG_WRITE)) {
        uint8_t flags = 0U;
        uint32_t seq = 0U;
        size_t plain_len = 0U;
        const bool ok = lower_sec_open_frame(&sec_session_,
                                             LOWER_SEC_FLAG_WRITE,
                                             LOWER_SEC_DIR_HOST_TO_LOWER,
                                             sec_rx_, sec_rx_len_,
                                             &flags, &seq,
                                             sec_plain_, sizeof(sec_plain_), &plain_len);
        if (!ok) {
            sec_auth_errors_++;
        } else if (seq <= sec_session_.seq) {
            sec_replay_errors_++;
        } else {
            sec_session_.seq = seq;
            for (unsigned i = 0U; i < plain_len; ++i) {
                applyPlainWriteByte(i, sec_plain_[i]);
            }
            commitPendingHwUpdates();
        }
    } else if (sec_rx_len_ > 0U) {
        sec_auth_errors_++;
    }
    sec_rx_active_ = false;
    sec_rx_len_    = 0U;
}

void LowerBoardApp::onI2cAbort() {
    sec_hello_req_ = false;
    sec_rx_active_ = false;
    sec_rx_len_    = 0U;
}

size_t LowerBoardApp::preparePlainRead(uint8_t *dst, size_t capacity) {
    uint8_t image[LOWER_REG_LATEST]{};
    const uint32_t count = fifo_.count();

    image[LOWER_REG_WHO_AM_I]    = LOWER_WHO_AM_I_VALUE;
    image[LOWER_REG_FW_VER]      = kFwVersion;
    image[LOWER_REG_STATUS]      = status();
    image[LOWER_REG_CTRL]        = ctrl_;
    putU16Le(&image[LOWER_REG_RATE_DIV], rate_div_);
    image[LOWER_REG_AVG_LOG2]    = avg_log2_;
    image[LOWER_REG_DRDY_TH]     = drdy_th_;
    putU16Le(&image[LOWER_REG_FIFO_COUNT],
             static_cast<uint16_t>(count > 0xFFFFU ? 0xFFFFU : count));
    image[LOWER_REG_ENC_CTRL]    = enc_ctrl_;
    image[LOWER_REG_IO_STATUS]   = io_status_;
    image[LOWER_REG_HEAD_PWR]    = head_pwr_;
    image[LOWER_REG_SRC_SEL]     = src_sel_;
    image[LOWER_REG_STC_POLL_MS] = serial_.pollMs();
    image[LOWER_REG_OUT_CFG]     = out_cfg_;

    const size_t n = (capacity < kPlainReadLen) ? capacity : kPlainReadLen;
    for (unsigned i = 0U; i < n; ++i) {
        const unsigned reg = static_cast<unsigned>(reg_ptr_) + i;
        dst[i] = (reg < sizeof(image)) ? image[reg] : 0U;
    }
    return n;
}

size_t LowerBoardApp::prepareFifoRead(uint8_t *dst, size_t capacity) {
    const unsigned requested = burst_request_;
    unsigned n = 0U;
    while ((n < requested) && (n < LOWER_FIFO_MAX_BURST) && fifo_.pop(fifo_burst_buf_[n])) {
        n++;
    }
    updateDrdy();
    return lower_encode_fifo_burst(fifo_burst_buf_, n, requested, dst, capacity);
}

size_t LowerBoardApp::prepareWorkModeRead(uint8_t *dst, size_t capacity) {
    uint8_t block[7]{};
    block[0] = work_mode_ & LOWER_MODE_PERSIST_MASK;
    putU16Le(&block[1], cordic_.interpolation());
    putU16Le(&block[3], interp_ttl_);
    putU16Le(&block[5], pitch_nm_);

    const unsigned offset = static_cast<unsigned>(reg_ptr_ - LOWER_REG_WORK_MODE);
    size_t len = 0U;
    for (unsigned i = offset; (i < sizeof(block)) && (len < capacity); ++i) {
        dst[len++] = block[i];
    }
    return (len > 0U) ? len : 1U;
}

size_t LowerBoardApp::prepareInnerRead(uint8_t *dst, size_t max_len) {
    switch (reg_ptr_) {
    case LOWER_REG_LATEST:
        return lower_encode_latest(&latest_, dst, max_len);
    case LOWER_REG_FIFO_DATA:
        return prepareFifoRead(dst, max_len);
    case LOWER_REG_POWER:
        return power_.encode(dst, max_len);
    case LOWER_REG_ENCODER: {
        const size_t n = lower_encode_encoder(&encoder_, dst, max_len);
        zero_event_ = false;
        encoder_.flags &= static_cast<uint8_t>(~(LOWER_ENC_FLAG_J1_Z_LATCH |
                                                 LOWER_ENC_FLAG_J2_Z_LATCH));
        return n;
    }
    case LOWER_REG_SER_STATS:
        return serial_.encodeStats(dst, max_len);
    case LOWER_REG_SER_CFG:
        if (max_len > 0U) { dst[0] = serial_.serCfg(); }
        return (max_len > 0U) ? 1U : 0U;
    case LOWER_REG_WORK_MODE:
    case LOWER_REG_INTERP_1VPP:
    case LOWER_REG_INTERP_1VPP + 1U:
    case LOWER_REG_INTERP_TTL:
    case LOWER_REG_INTERP_TTL + 1U:
    case LOWER_REG_PITCH_NM:
    case LOWER_REG_PITCH_NM + 1U:
        return prepareWorkModeRead(dst, max_len);
    case LOWER_REG_CORDIC_TELEM: {
        const lower_cordic_telem_t telem = cordicTelem();
        return lower_encode_cordic_telem(&telem, dst, max_len);
    }
    case LOWER_REG_TTL_WAVE:
        return lower_encode_ttl_wave(&ttl_wave_, dst, max_len);
    case LOWER_REG_STC_P2:
        return serial_.encodeP2State(dst, max_len);
    case LOWER_REG_CAL_PARAMS:
        return calibrator_.encode(dst, max_len);
    case LOWER_REG_TUNNEL_RX:
        return serial_.readTunnelRx(dst, max_len);
    case LOWER_REG_ESP_OTA_CTRL: {
        if (max_len < LOWER_ESP_OTA_CTRL_LEN) {
            return 0U;
        }
        esp_ota_last_i2c_ms_ = last_now_ms_;
        dst[0] = esp_ota_stm_state_;
        dst[1] = esp_ota_flags_;
        putU16Le(&dst[2], esp_ota_chunk_seq_);
        putU16Le(&dst[4], esp_ota_chunk_len_);
        putU16Le(&dst[6], 0U);
        dst[8]  = static_cast<uint8_t>(esp_ota_total_size_ & 0xFFU);
        dst[9]  = static_cast<uint8_t>((esp_ota_total_size_ >> 8U) & 0xFFU);
        dst[10] = static_cast<uint8_t>((esp_ota_total_size_ >> 16U) & 0xFFU);
        dst[11] = static_cast<uint8_t>((esp_ota_total_size_ >> 24U) & 0xFFU);
        dst[12] = static_cast<uint8_t>(esp_ota_chunk_crc32_ & 0xFFU);
        dst[13] = static_cast<uint8_t>((esp_ota_chunk_crc32_ >> 8U) & 0xFFU);
        dst[14] = static_cast<uint8_t>((esp_ota_chunk_crc32_ >> 16U) & 0xFFU);
        dst[15] = static_cast<uint8_t>((esp_ota_chunk_crc32_ >> 24U) & 0xFFU);
        return LOWER_ESP_OTA_CTRL_LEN;
    }
    case LOWER_REG_ESP_OTA_DATA: {
        esp_ota_last_i2c_ms_ = last_now_ms_;
        if (esp_ota_stm_state_ == LOWER_ESP_OTA_STM_BEGIN_REQ) {
            const size_t n = (max_len < LOWER_ESP_OTA_SHA_LEN) ? max_len : LOWER_ESP_OTA_SHA_LEN;
            std::memcpy(dst, shared_buf_.esp_ota.sha256, n);
            return n;
        }
        if ((esp_ota_stm_state_ == LOWER_ESP_OTA_STM_CHUNK_RDY) &&
            (max_len >= LOWER_ESP_OTA_DATA_LEN)) {
            putU16Le(&dst[0], esp_ota_chunk_seq_);
            putU16Le(&dst[2], esp_ota_chunk_len_);
            std::memcpy(&dst[4], shared_buf_.esp_ota.chunk, LOWER_ESP_OTA_CHUNK_MAX);
            return LOWER_ESP_OTA_DATA_LEN;
        }
        return 0U;
    }
    case LOWER_REG_UI_SYNC: {
        if (max_len < LOWER_UI_SYNC_LEN) {
            return 0U;
        }
        esp_ota_last_i2c_ms_ = last_now_ms_;
        putU16Le(&dst[0], ui_sync_.sync_seq);
        dst[2] = ui_sync_.origin;
        dst[3] = ui_sync_.ui_flags;
        dst[4] = ui_sync_.work_mode;
        dst[5] = ui_sync_.action_cmd;
        putU16Le(&dst[6], ui_sync_.action_seq);
        putU16Le(&dst[8], ui_sync_.interp_1vpp);
        putU16Le(&dst[10], ui_sync_.interp_ttl);
        putU16Le(&dst[12], ui_sync_.pitch_nm);
        const uint16_t crc = lower_crc16(dst, 14U);
        dst[14] = static_cast<uint8_t>(crc >> 8U);
        dst[15] = static_cast<uint8_t>(crc & 0xFFU);
        return LOWER_UI_SYNC_LEN;
    }
    case LOWER_REG_PROV_I2C_KEY: {
        if (max_len < LOWER_PROV_I2C_READ_LEN) {
            return 0U;
        }
        std::memset(dst, 0, LOWER_PROV_I2C_READ_LEN);
        if (prov_stm_state_ == LOWER_PROV_STM_PENDING) {
            dst[0] = static_cast<uint8_t>(LOWER_PROV_I2C_MAGIC & 0xFFU);
            dst[1] = static_cast<uint8_t>((LOWER_PROV_I2C_MAGIC >> 8U) & 0xFFU);
            dst[2] = static_cast<uint8_t>((LOWER_PROV_I2C_MAGIC >> 16U) & 0xFFU);
            dst[3] = static_cast<uint8_t>((LOWER_PROV_I2C_MAGIC >> 24U) & 0xFFU);
            std::memcpy(&dst[4], prov_uid_, 12U);
            std::memcpy(&dst[16], prov_i2c_key_, LOWER_SEC_KEY_LEN);
        }
        return LOWER_PROV_I2C_READ_LEN;
    }
    case LOWER_REG_PROV_I2C_ACK: {
        if (max_len < LOWER_PROV_I2C_ACK_LEN) {
            return 0U;
        }
        dst[0] = prov_esp_state_;
        dst[1] = prov_esp_err_;
        dst[2] = prov_stm_state_;
        dst[3] = 0U;
        return LOWER_PROV_I2C_ACK_LEN;
    }
    default:
        return (reg_ptr_ < LOWER_REG_LATEST) ? preparePlainRead(dst, max_len) : 0U;
    }
}

bool LowerBoardApp::espOtaBegin(uint32_t total_size, uint8_t flags, const uint8_t sha256[32]) {
    if ((total_size == 0U) || (sha256 == nullptr)) {
        return false;
    }
    ctrl_ = 0U;
    head_pwr_ = 0U;
    hal_.setAcquisition(false, rate_div_);
    hal_.setHeadPower(0U);
    resetHilbertState();
    resetAccumulator();
    std::memset(shared_buf_.esp_ota.chunk, 0, LOWER_ESP_OTA_CHUNK_MAX);
    std::memcpy(shared_buf_.esp_ota.sha256, sha256, LOWER_ESP_OTA_SHA_LEN);
    esp_ota_total_size_  = total_size;
    esp_ota_flags_       = flags;
    esp_ota_chunk_seq_   = 0U;
    esp_ota_chunk_len_   = 0U;
    esp_ota_chunk_crc32_ = 0U;
    esp_ota_esp_state_   = LOWER_ESP_OTA_ESP_IDLE;
    esp_ota_esp_err_     = 0U;
    esp_ota_ack_seq_     = 0U;
    esp_ota_stm_state_   = LOWER_ESP_OTA_STM_BEGIN_REQ;
    return true;
}

bool LowerBoardApp::espOtaStageChunk(uint16_t seq, const uint8_t *data, uint16_t len, uint32_t crc32) {
    if ((data == nullptr) || (len == 0U) || (len > LOWER_ESP_OTA_CHUNK_MAX)) {
        return false;
    }
    if ((esp_ota_stm_state_ != LOWER_ESP_OTA_STM_BEGIN_REQ) &&
        (esp_ota_stm_state_ != LOWER_ESP_OTA_STM_CHUNK_RDY)) {
        return false;
    }
    std::memcpy(shared_buf_.esp_ota.chunk, data, len);
    if (len < LOWER_ESP_OTA_CHUNK_MAX) {
        std::memset(shared_buf_.esp_ota.chunk + len, 0, LOWER_ESP_OTA_CHUNK_MAX - len);
    }
    esp_ota_chunk_seq_   = seq;
    esp_ota_chunk_len_   = len;
    esp_ota_chunk_crc32_ = crc32;
    esp_ota_stm_state_   = LOWER_ESP_OTA_STM_CHUNK_RDY;
    return true;
}

bool LowerBoardApp::espOtaFinish() {
    if ((esp_ota_stm_state_ != LOWER_ESP_OTA_STM_BEGIN_REQ) &&
        (esp_ota_stm_state_ != LOWER_ESP_OTA_STM_CHUNK_RDY)) {
        return false;
    }
    esp_ota_stm_state_ = LOWER_ESP_OTA_STM_FINISH;
    return true;
}

void LowerBoardApp::espOtaAbort() {
    esp_ota_stm_state_   = LOWER_ESP_OTA_STM_IDLE;
    esp_ota_chunk_seq_   = 0U;
    esp_ota_chunk_len_   = 0U;
    esp_ota_total_size_  = 0U;
    esp_ota_chunk_crc32_ = 0U;
    esp_ota_esp_state_   = LOWER_ESP_OTA_ESP_IDLE;
    esp_ota_esp_err_     = 0U;
    resetHilbertState();
}

void LowerBoardApp::getEspOtaStatus(uint8_t &stm_st, uint8_t &esp_st, uint8_t &esp_err,
                                    uint16_t &ack_seq, uint8_t &esp_ver, uint8_t &part_idx,
                                    bool &esp_online, uint32_t now_ms) const {
    stm_st     = esp_ota_stm_state_;
    esp_st     = esp_ota_esp_state_;
    esp_err    = esp_ota_esp_err_;
    ack_seq    = esp_ota_ack_seq_;
    esp_ver    = esp_ota_esp_fw_ver_;
    part_idx   = esp_ota_part_idx_;
    esp_online = (esp_ota_esp_fw_ver_ != 0U) &&
                 (static_cast<uint32_t>(now_ms - esp_ota_last_i2c_ms_) < 3000U);
}

size_t LowerBoardApp::pcBuildLiveSnapshot(uint8_t *dst, size_t cap, uint32_t now_ms) const {
    constexpr size_t kSnapLen = 153U;
    if ((dst == nullptr) || (cap < kSnapLen)) {
        return 0U;
    }
    std::memset(dst, 0, kSnapLen);
    dst[0] = 0U; /* KS_ST_OK */

    putU16Le(&dst[1], ui_sync_.sync_seq);
    dst[3] = ui_sync_.origin;
    dst[4] = ui_sync_.ui_flags;
    dst[5] = work_mode_;
    dst[6] = head_pwr_;
    putU16Le(&dst[7], cordic_.interpolation());
    putU16Le(&dst[9], interp_ttl_);
    putU16Le(&dst[11], pitch_nm_);

    const lower_power_t &pwr = power_.state();
    putU16Le(&dst[13], pwr.vbat_mv);
    dst[15] = pwr.soc_percent;
    dst[16] = pwr.charge_state;
    dst[17] = static_cast<uint8_t>(pwr.temperature_c);
    dst[18] = pwr.flags;

    uint8_t tmp[LOWER_TTL_WAVE_LEN];
    const lower_cordic_telem_t telem = cordicTelem();
    (void)lower_encode_cordic_telem(&telem, tmp, sizeof(tmp));
    std::memcpy(&dst[19], tmp, LOWER_CORDIC_TELEM_LEN - 2U); /* 52 B */

    (void)lower_encode_encoder(&encoder_, tmp, sizeof(tmp));
    std::memcpy(&dst[71], tmp, LOWER_ENCODER_LEN - 2U); /* 16 B */

    (void)lower_encode_ttl_wave(&ttl_wave_, tmp, sizeof(tmp));
    std::memcpy(&dst[87], tmp, LOWER_TTL_WAVE_LEN - 2U); /* 64 B */

    dst[151] = io_status_;
    const bool esp_online = (esp_ota_esp_fw_ver_ != 0U) &&
                            (static_cast<uint32_t>(now_ms - esp_ota_last_i2c_ms_) < 3000U);
    dst[152] = esp_online ? 1U : 0U;
    return kSnapLen;
}

size_t LowerBoardApp::pcPeekPoints(uint32_t &cursor, uint8_t *dst, size_t cap,
                                   size_t max_recs) const {
    if ((dst == nullptr) || (cap < 4U)) {
        return 0U;
    }
    const size_t cap_recs = (cap - 4U) / 8U;
    if (max_recs > cap_recs) {
        max_recs = cap_recs;
    }
    size_t n = 0U;
    lower_sample_t rec{};
    while ((n < max_recs) && (fifo_.peekFrom(cursor, &rec, 1U) == 1U)) {
        uint8_t *p = &dst[4U + (n * 8U)];
        putU16Le(&p[0], static_cast<uint16_t>(rec.ch[0]));
        putU16Le(&p[2], static_cast<uint16_t>(rec.ch[1]));
        putU16Le(&p[4], static_cast<uint16_t>(rec.ch[2]));
        putU16Le(&p[6], static_cast<uint16_t>(rec.ch[3]));
        n++;
    }
    dst[0] = 0U; /* KS_ST_OK */
    dst[1] = static_cast<uint8_t>(n);
    dst[2] = work_mode_;
    dst[3] = ctrl_;
    return 4U + (n * 8U);
}

bool LowerBoardApp::pcApplyUiControl(uint8_t cmd_kind, uint8_t work_mode,
                                     uint16_t interp_1vpp, uint16_t interp_ttl,
                                     uint16_t pitch_nm, uint8_t lang_opt,
                                     uint16_t &out_sync_seq, uint8_t &out_ui_flags,
                                     uint8_t &out_head_pwr, uint8_t &out_ctrl) {
    if (esp_ota_stm_state_ != LOWER_ESP_OTA_STM_IDLE) {
        return false;
    }
    const uint8_t lang_bit = ((lang_opt & 0x02U) != 0U)
        ? (((lang_opt & 0x01U) != 0U) ? LOWER_UI_FLAG_LANG_ZH : 0U)
        : static_cast<uint8_t>(ui_sync_.ui_flags & LOWER_UI_FLAG_LANG_ZH);
    const uint8_t wm = work_mode & LOWER_MODE_PERSIST_MASK;
    const uint16_t n1 = (interp_1vpp < LOWER_INTERP_1VPP_MIN) ? LOWER_INTERP_1VPP_MIN
                      : (interp_1vpp > LOWER_INTERP_1VPP_MAX) ? LOWER_INTERP_1VPP_MAX
                      : interp_1vpp;
    const uint16_t nt = (interp_ttl < LOWER_INTERP_TTL_MIN) ? LOWER_INTERP_TTL_MIN
                      : (interp_ttl > LOWER_INTERP_TTL_MAX) ? LOWER_INTERP_TTL_MAX
                      : interp_ttl;
    const uint16_t pm = (pitch_nm < LOWER_PITCH_NM_MIN) ? LOWER_PITCH_NM_DEFAULT : pitch_nm;
    const uint8_t target_pwr = ((wm & LOWER_MODE_TTL) != 0U) ? LOWER_HEAD_PWR_J2 : LOWER_HEAD_PWR_J1;

    auto applyCfgLocked = [&]() {
        interp_1vpp_staged_ = n1;
        cordic_.setInterpolation(n1);
        interp_ttl_staged_ = nt;
        interp_ttl_ = nt;
        pitch_nm_staged_ = pm;
        pitch_nm_ = pm;
        writeWorkMode(wm);
    };

    switch (cmd_kind) {
    case 7U: /* KS_UI_CMD_SELECT_SETUP */
        if ((ctrl_ & LOWER_CTRL_RUN) == 0U) {
            applyCfgLocked();
        }
        ui_sync_.ui_flags = static_cast<uint8_t>((ui_sync_.ui_flags & ~LOWER_UI_FLAG_LANG_ZH) | lang_bit);
        break;
    case 8U: /* KS_UI_CMD_SET_LANG */
        ui_sync_.ui_flags = static_cast<uint8_t>((ui_sync_.ui_flags & ~LOWER_UI_FLAG_LANG_ZH) | lang_bit);
        ui_sync_.action_cmd = LOWER_UI_ACT_NONE;
        break;
    case 1U: /* KS_UI_CMD_APPLY_CONFIG (Enter/Update Debug) */
        writeCtrl(0U);
        applyCfgLocked();
        head_pwr_ = target_pwr;
        ocp_fault_cnt_ = 0U;
        ocp_tripped_ = false;
        pwr_dirty_ = true;
        ui_sync_.ui_flags = static_cast<uint8_t>(LOWER_UI_FLAG_DEBUG_ENTERED | lang_bit);
        ui_sync_.action_cmd = LOWER_UI_ACT_NONE;
        break;
    case 2U: /* KS_UI_CMD_START_ACQ */
        writeCtrl(0U);
        applyCfgLocked();
        head_pwr_ = target_pwr;
        ocp_fault_cnt_ = 0U;
        ocp_tripped_ = false;
        pwr_dirty_ = true;
        writeCtrl(LOWER_CTRL_RUN | LOWER_CTRL_FIFO_CLEAR);
        ui_sync_.ui_flags = static_cast<uint8_t>(LOWER_UI_FLAG_DEBUG_ENTERED | LOWER_UI_FLAG_ACQUIRING | lang_bit);
        ui_sync_.action_cmd = LOWER_UI_ACT_NONE;
        break;
    case 3U: /* KS_UI_CMD_STOP_ACQ */
        writeCtrl(0U);
        ui_sync_.ui_flags = static_cast<uint8_t>((ui_sync_.ui_flags & ~LOWER_UI_FLAG_ACQUIRING & ~LOWER_UI_FLAG_LANG_ZH) | lang_bit);
        ui_sync_.action_cmd = LOWER_UI_ACT_NONE;
        break;
    case 4U: /* KS_UI_CMD_ZERO_POS */
        zeroAllPositions();
        ui_sync_.action_cmd = LOWER_UI_ACT_ZERO_POS;
        ui_sync_.action_seq++;
        break;
    case 5U: /* KS_UI_CMD_RST_AMP */
        cordic_.resetAmpStats();
        stc_cordic_.resetAmpStats();
        resetTtlTvState();
        resetHilbertState();
        ui_sync_.action_cmd = LOWER_UI_ACT_RST_AMP;
        ui_sync_.action_seq++;
        break;
    case 6U: /* KS_UI_CMD_EXIT_DEBUG */
        writeCtrl(0U);
        head_pwr_ = 0U;
        ocp_fault_cnt_ = 0U;
        ocp_tripped_ = false;
        pwr_dirty_ = true;
        ui_sync_.ui_flags = lang_bit;
        ui_sync_.action_cmd = LOWER_UI_ACT_NONE;
        break;
    default:
        return false;
    }

    commitPendingHwUpdates();
    ui_sync_.work_mode   = work_mode_;
    ui_sync_.interp_1vpp = cordic_.interpolation();
    ui_sync_.interp_ttl  = interp_ttl_;
    ui_sync_.pitch_nm    = pitch_nm_;
    ui_sync_.origin      = LOWER_UI_ORIGIN_PC;
    ui_sync_.sync_seq++;

    out_sync_seq = ui_sync_.sync_seq;
    out_ui_flags = ui_sync_.ui_flags;
    out_head_pwr = head_pwr_;
    out_ctrl     = ctrl_;
    return true;
}

void LowerBoardApp::pcHandleStcP2(uint8_t cmd_flags, uint8_t mask, uint8_t out_resp[7]) {
    const uint8_t cmd_code = cmd_flags & LOWER_STC_P2_CMD_MASK;
    if (cmd_code != 0U) {
        const bool port_j1 = ((cmd_flags & LOWER_STC_P2_PORT_AUTO) != 0U)
            ? ((work_mode_ & LOWER_MODE_TTL) == 0U)
            : ((cmd_flags & LOWER_STC_P2_PORT_J1) != 0U);
        serial_.requestP2Cmd(cmd_code, mask, port_j1);
    }
    const lower_stc_p2_t &p2 = serial_.p2State();
    out_resp[0] = 0U; /* KS_ST_OK */
    out_resp[1] = p2.current_mask;
    out_resp[2] = p2.eeprom_mask;
    out_resp[3] = p2.state;
    out_resp[4] = p2.stc_status;
    out_resp[5] = p2.ack_seq;
    out_resp[6] = p2.active_port;
}

size_t LowerBoardApp::prepareI2cRead(const uint8_t *&data) {
    /* 1. Authenticated HELLO handshake: issue fresh salt & derive session key */
    if (sec_hello_req_) {
        sec_hello_req_ = false;
        esp_ota_last_i2c_ms_ = last_now_ms_;
        const uint32_t salt = hal_.nextSessionSalt();
        lower_sec_derive_session(&sec_session_, sec_master_key_, salt);
        const size_t n = lower_sec_encode_hello(sec_master_key_, kFwVersion, salt, tx_);
        std::memset(tx_ + n, 0, kReadPad);
        data = tx_;
        return n + kReadPad;
    }

    /* 2. Encrypted READ_REQ -> in-place encrypted READ_RESP */
    if (sec_rx_active_ && (sec_rx_len_ >= LOWER_SEC_OVERHEAD) &&
        (sec_rx_[1] == LOWER_SEC_FLAG_READ_REQ)) {
        uint8_t flags = 0U;
        uint32_t seq = 0U;
        size_t plain_len = 0U;
        const bool ok = lower_sec_open_frame(&sec_session_,
                                             LOWER_SEC_FLAG_READ_REQ,
                                             LOWER_SEC_DIR_HOST_TO_LOWER,
                                             sec_rx_, sec_rx_len_,
                                             &flags, &seq,
                                             sec_plain_, sizeof(sec_plain_), &plain_len);
        sec_rx_active_ = false;
        sec_rx_len_    = 0U;

        if (!ok || (plain_len < 3U)) {
            sec_auth_errors_++;
            std::memset(tx_, 0, LOWER_SEC_OVERHEAD + kReadPad);
            tx_[0] = LOWER_REG_SEC_FRAME;
            tx_[1] = LOWER_SEC_FLAG_ERR_AUTH;
            data = tx_;
            return LOWER_SEC_OVERHEAD + kReadPad;
        }
        if (seq <= sec_session_.seq) {
            sec_replay_errors_++;
            std::memset(tx_, 0, LOWER_SEC_OVERHEAD + kReadPad);
            tx_[0] = LOWER_REG_SEC_FRAME;
            tx_[1] = LOWER_SEC_FLAG_ERR_AUTH;
            data = tx_;
            return LOWER_SEC_OVERHEAD + kReadPad;
        }

        sec_session_.seq = seq;
        reg_ptr_ = sec_plain_[0];
        size_t resp_len = static_cast<size_t>(sec_plain_[1]) |
                          (static_cast<size_t>(sec_plain_[2]) << 8U);
        if (resp_len > kMaxInnerRead) {
            resp_len = kMaxInnerRead;
        }
        if ((reg_ptr_ == LOWER_REG_FIFO_DATA) && (plain_len >= 4U)) {
            const uint8_t req_n = sec_plain_[3];
            burst_request_ = (req_n == 0U) ? 1U
                           : (req_n > LOWER_FIFO_MAX_BURST)
                                 ? static_cast<uint8_t>(LOWER_FIFO_MAX_BURST)
                                 : req_n;
        }

        uint8_t *const plain_dst = tx_ + LOWER_SEC_HDR_LEN;
        std::memset(plain_dst, 0, resp_len);
        (void)prepareInnerRead(plain_dst, resp_len);
        const size_t total = lower_sec_seal_frame(&sec_session_,
                                                  LOWER_SEC_FLAG_READ_RESP,
                                                  LOWER_SEC_DIR_LOWER_TO_HOST,
                                                  seq,
                                                  plain_dst, resp_len,
                                                  tx_, sizeof(tx_));
        std::memset(tx_ + total, 0, kReadPad);
        data = tx_;
        return total + kReadPad;
    }

    /* 3. Unencrypted read attempt -> reject with zero plaintext disclosure */
    if (sec_rx_active_) {
        sec_auth_errors_++;
    }
    sec_rx_active_ = false;
    sec_rx_len_    = 0U;
    std::memset(tx_, 0, LOWER_SEC_OVERHEAD + kReadPad);
    tx_[0] = LOWER_REG_SEC_FRAME;
    tx_[1] = LOWER_SEC_FLAG_ERR_AUTH;
    data = tx_;
    return LOWER_SEC_OVERHEAD + kReadPad;
}

}  // namespace grating::lower
