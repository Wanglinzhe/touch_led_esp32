#ifndef GRATING_LOWER_STM32_BOARD_HAL_HPP
#define GRATING_LOWER_STM32_BOARD_HAL_HPP

#include <cstddef>
#include <cstdint>

extern "C" {
#include "board_pins.h"
#include "lower_link_protocol.h"
}

#include "board_hal.hpp"

namespace grating::lower {

class HilbertPhaseEstimator;
class LowerBoardApp;

/**
 * Concrete STM32G431CBT6 HAL driver class implementing IBoardHal.
 *
 * Owns all ST HAL peripheral handles, circular dual-ADC DMA buffer, and
 * interrupt-routing callbacks in a single encapsulated singleton with zero
 * dynamic allocation.
 */
class Stm32BoardHal final : public IBoardHal {
public:
    static constexpr size_t kAdcDmaHalfLen     = 16U;
    static constexpr size_t kAdcWordsPerSample = 2U;
    static constexpr size_t kAdcHalfWords      = kAdcDmaHalfLen * kAdcWordsPerSample;
    static constexpr size_t kTtlCapLen         = 256U;
    static constexpr size_t kUartTxBufLen      = 32U;

    struct Raw1VppSnapshot {
        uint32_t seq;      /* Incremented every DMA half-buffer (3125 Hz while TIM6 runs) */
        uint16_t sin_p;    /* PA0 ADC1_IN1 14-bit mean (0..16380, VREF=2500mV) */
        uint16_t sin_n;    /* PA1 ADC1_IN2 14-bit mean (0..16380, VREF=2500mV) */
        uint16_t cos_p;    /* PA6 ADC2_IN3 14-bit mean (0..16380, VREF=2500mV) */
        uint16_t cos_n;    /* PA7 ADC2_IN4 14-bit mean (0..16380, VREF=2500mV) */
        int16_t  raw_sin;  /* Signed 14-bit diff ((sin_p - sin_n)/2, 305.176 uV/LSB) */
        int16_t  raw_cos;  /* Signed 14-bit diff ((cos_p - cos_n)/2, 305.176 uV/LSB) */
    };

    struct TtlZeroDiagSnapshot {
        uint32_t exti9_fall_cnt;
        uint32_t tim4_rise_cnt;
        uint16_t tim4_ccr4;
        uint8_t  head_pwr;
        uint8_t  pb9_raw;
        uint8_t  pa15_raw;
        uint8_t  pb3_raw;
        uint8_t  pb0_raw;
    };

    static Stm32BoardHal &instance();

    /** Initialize clocks (24 MHz HSE -> 170 MHz + HSI16 fallback, VREFBUF 2.5V), GPIO, TIM, ADC/DAC. */
    void initCorePeripherals();

    /** Attach LowerBoardApp and start I2C2 slave, USART1/3 RX, and optional IWDG. */
    void attachAndStartComm(LowerBoardApp &app);

    /* Main-loop helpers */
    uint8_t sampleIoStatus() const;
    void readTtlAndZeroPins(bool &ttl_a, bool &ttl_b, bool &j1_z, bool &j2_z) const;
    int32_t readTtlEncoderCount() const;
    bool sample5vRail14Bit(int32_t &out_code14);
    uint32_t nowMs() const;
    void pollI2cWatchdog(uint32_t now_ms);
    uint32_t i2cRecoverCount() const { return i2c_recover_cnt_; }
    Raw1VppSnapshot raw1VppSnapshot() const { return raw_1vpp_snap_; }
    TtlZeroDiagSnapshot ttlZeroDiagSnapshot() const;
    bool pollTtlWaveCapture(uint32_t now_ms, bool ttl_active, uint32_t edge_rate_hz,
                            int32_t vel_edges_s, HilbertPhaseEstimator &hilbert,
                            lower_ttl_wave_t &out_wave);
    void pollUsb();
    void feedWatchdog();
    void sleepUntilEvent();

    /* Fail-safe emergency shutdown (called from fault vectors / init errors) */
    [[noreturn]] void enterSafeFaultState();

    /* IBoardHal overrides */
    void setAcquisition(bool run, uint16_t rate_div) override;
    void setDrdy(bool asserted) override;
    void writeDac(uint16_t dac_sin, uint16_t dac_cos) override;
    void setHeadPower(uint8_t mask) override;
    void setJ3Limits(bool p_triggered, bool q_triggered) override;
    void setJ3Zero(bool asserted) override;
    void applyEncoderCtrl(uint8_t enc_ctrl, bool clear_cnt) override;
    void applySerialConfig(uint32_t baudrate, bool swap_txrx) override;
    void uartSend(bool port_j1, const uint8_t *data, size_t len) override;
    void cordicPhaseModulus(int16_t cos_val, int16_t sin_val,
                            int32_t &phase_q31, uint16_t &radius_counts) override;
    uint32_t nextSessionSalt() override;

    /* Interrupt & HAL callback dispatchers (invoked by extern "C" bridges) */
    void irqDmaAdc();
    void irqDmaI2cTx();
    void irqI2cEv();
    void irqI2cEr();
    void irqUsart1();
    void irqUsart3();
    void irqTim4();

    void onAdcHalfCplt(ADC_HandleTypeDef *hadc);
    void onAdcFullCplt(ADC_HandleTypeDef *hadc);
    void onAdcError(ADC_HandleTypeDef *hadc);
    void onGpioExti(uint16_t pin);
    void onUartRxCplt(UART_HandleTypeDef *huart);
    void onUartError(UART_HandleTypeDef *huart);
    void onI2cAddr(I2C_HandleTypeDef *hi2c, uint8_t direction);
    void onI2cSlaveRxCplt(I2C_HandleTypeDef *hi2c);
    void onI2cListenCplt(I2C_HandleTypeDef *hi2c);
    void onI2cError(I2C_HandleTypeDef *hi2c);

private:
    Stm32BoardHal() = default;
    Stm32BoardHal(const Stm32BoardHal &) = delete;
    Stm32BoardHal &operator=(const Stm32BoardHal &) = delete;

    void initClocksAndVref();
    void initGpio();
    void initTimers();
    void initTtlCapture();
    void initAnalog();
    void initCordic();
    void initRng();
    void initComm();
    void initUsb();
    void enableI2cSlaveListen();
    void initWatchdog();
    void processAdcBlock(const uint32_t *buf, unsigned count);
    void reconfigOneUart(UART_HandleTypeDef &huart, volatile size_t &tx_idx,
                         volatile size_t &tx_rem, uint32_t baudrate, bool swap_txrx);
    void enableUartRxIrq(USART_TypeDef *u);
    void handleUartIrq(USART_TypeDef *u, bool port_j1, const uint8_t *tx_buf,
                       volatile size_t &tx_idx, volatile size_t &tx_rem);
    static uint16_t applyBoardDacTrim(uint16_t code);

    LowerBoardApp *app_ = nullptr;

    ADC_HandleTypeDef hadc1_{};
    ADC_HandleTypeDef hadc2_{};
    DMA_HandleTypeDef hdma_adc1_{};
    DMA_HandleTypeDef hdma_ttl_a_{};
    DMA_HandleTypeDef hdma_ttl_b_{};
    DAC_HandleTypeDef hdac1_{};
    I2C_HandleTypeDef hi2c2_{};
    DMA_HandleTypeDef hdma_i2c2_tx_{};
    TIM_HandleTypeDef htim2_{};
    TIM_HandleTypeDef htim6_{};
    UART_HandleTypeDef huart1_{};
    UART_HandleTypeDef huart3_{};
#if defined(ENABLE_IWDG) && (ENABLE_IWDG != 0)
    IWDG_HandleTypeDef hiwdg_{};
#endif

    uint32_t adc_cdr_[kAdcHalfWords * 2U]{};
    Raw1VppSnapshot raw_1vpp_snap_{};
    uint16_t ttl_cap_a_[kTtlCapLen]{};
    uint16_t ttl_cap_b_[kTtlCapLen]{};
    bool ttl_cap_busy_       = false;
    uint32_t ttl_cap_start_ms_ = 0U;
    uint32_t ttl_cap_next_ms_  = 0U;
    uint32_t ttl_cap_fs_hz_    = 8000U;
    uint8_t i2c_rx_byte_       = 0U;
    unsigned i2c_rx_idx_       = 0U;
    const uint8_t *i2c_tx_ptr_ = nullptr;
    size_t i2c_tx_rem_         = 0U;
    uint32_t i2c_busy_since_ms_ = 0U;
    uint32_t i2c_recover_cnt_   = 0U;
    uint8_t u1_rx_byte_        = 0U;
    uint8_t u3_rx_byte_   = 0U;
    uint8_t u1_tx_buf_[kUartTxBufLen]{};
    uint8_t u3_tx_buf_[kUartTxBufLen]{};
    volatile size_t u1_tx_idx_ = 0U;
    volatile size_t u1_tx_rem_ = 0U;
    volatile size_t u3_tx_idx_ = 0U;
    volatile size_t u3_tx_rem_ = 0U;
    uint32_t uart_baud_   = 460800U;
    uint32_t salt_seq_    = 0U;
    bool uart_swap_       = false;
    bool uart_ready_      = false;
    bool rng_ready_       = false;
    uint8_t last_head_pwr_ = 0U;
    uint32_t j2_z_blank_until_ms_ = 0U;
    volatile uint32_t j2_z_exti_fall_cnt_  = 0U;
    volatile uint32_t j2_z_tim4_rise_cnt_  = 0U;
    volatile uint16_t j2_z_tim4_last_ccr4_ = 0U;
};

}  // namespace grating::lower

#endif
