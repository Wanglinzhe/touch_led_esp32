#ifndef STM32_INTERP_HAL_HPP
#define STM32_INTERP_HAL_HPP

#include <cstdint>

#include "board_pins.h"
#include "interp_config.hpp"
#include "quadrature_synthesizer.hpp"

namespace grating::interp1000 {

class InterpEngine;

/**
 * Hardware abstraction singleton for STM32G431CBT6 (ProPrj_touch_lcd_0DRC_FIXED_main).
 * Manages:
 *   - 24 MHz HSE -> 170 MHz PLL (with 16 MHz HSI fallback), 2.500 V VREFBUF
 *   - 100 kSPS 1-rank dual hardware differential ADC1/ADC2 + DMA1_Ch1 (4x HW oversampling)
 *   - Zero-overhead hardware CORDIC (PHASE + modulus)
 *   - TIM7 + DMA2_Ch1 -> GPIOA->BSRR zero-CPU quadrature burst engine (DAC fallback via TIM7 ISR)
 *   - EXTI0 J1 Z capture, P/Q forwarding, J1/J3 5V TPS2051B power + OCP
 *   - Flash Page 61 (0x0801E800) NV record persistence
 *   - USB 2.0 FS CDC console + clean reboot to Bootloader (0x08000000)
 */
class Stm32InterpHal {
public:
    static Stm32InterpHal &instance();

    Stm32InterpHal(const Stm32InterpHal &) = delete;
    Stm32InterpHal &operator=(const Stm32InterpHal &) = delete;

    void init(InterpEngine &engine);
    [[noreturn]] void enterSafeFaultState();

    uint32_t nowMs() const { return HAL_GetTick(); }
    void feedWatchdog();
    void pollUsb();

    /* Power & output control */
    void setHeadPower(bool enable);
    bool isHeadPowerOn() const { return head_pwr_on_; }
    bool isOcpFault() const;
    bool readJ1P() const;
    bool readJ1Q() const;
    void setJ3Limits(bool p_triggered, bool q_triggered);

    /* J2 hardware loopback counters (TIM2 32-bit x4 + TIM4_CH4 Z) */
    int32_t  readJ2Tim2Count() const;
    uint32_t readJ2ZCount() const;
    void     zeroJ2Counters();

    /* Output mode (Analog 1Vpp vs 1000x TTL), drive mode & pulse rate */
    void setOutputMode(OutputMode mode);
    OutputMode outputMode() const { return out_mode_; }
    void setDriveMode(DriveMode mode);
    DriveMode driveMode() const { return drive_mode_; }
    void setMinEdgeUs(uint16_t us);
    void setMinEdgeNs(uint32_t ns);
    void startOutputTimer(bool enable);
    void kickOutputTimerIfIdle();
    void reapDmaOutput();
    void startAdc(bool enable);

    /* Inline atomic J3 A/B/Z output update called from Priority-0 TIM7 ISR */
    inline void writeJ3Abz(bool a, bool b, bool z) {
        if (drive_mode_ == DriveMode::DacSymmetric) {
            const uint32_t da = a ? dac_high_trimmed_ : dac_low_trimmed_;
            const uint32_t db = b ? dac_high_trimmed_ : dac_low_trimmed_;
            DAC1->DHR12RD = (db << 16U) | da;
            GPIOA->BSRR   = z ? PIN_J3_Z : (static_cast<uint32_t>(PIN_J3_Z) << 16U);
        } else {
            uint32_t bsrr = 0U;
            bsrr |= a ? PIN_J3_A : (static_cast<uint32_t>(PIN_J3_A) << 16U);
            bsrr |= b ? PIN_J3_B : (static_cast<uint32_t>(PIN_J3_B) << 16U);
            bsrr |= z ? PIN_J3_Z : (static_cast<uint32_t>(PIN_J3_Z) << 16U);
            GPIOA->BSRR = bsrr;
        }
    }

    /* Hardware CORDIC phase/modulus (static callback compatible with PhaseModFn) */
    static void cordicPhaseModulus(int16_t cos_val, int16_t sin_val,
                                   int32_t &phase_q31, uint16_t &radius);

    /* 5V supply rail measurement */
    bool sample5vRailMv(uint16_t &out_mv);

    /* Flash Page 61 NV persistence (strictly refuses any page other than 61) */
    bool loadNvRecord(InterpNvRecord &rec) const;
    bool saveNvRecord(const InterpNvRecord &rec);

    /* Cleanly cut head power, write BKP0R magic, and reset into Bootloader */
    [[noreturn]] void rebootToBootloader();

    /* Interrupt entry points */
    void irqDmaAdc();
    void irqTim7();
    void irqTim4();
    void irqExti0();

    uint32_t isrLastCycles() const { return isr_last_cyc_; }
    uint32_t isrMaxCycles() const { return isr_max_cyc_; }
    void     resetIsrCycleStats() { isr_max_cyc_ = 0U; }

    /* ST HAL callbacks */
    void onAdcHalfCplt(ADC_HandleTypeDef *hadc);
    void onAdcFullCplt(ADC_HandleTypeDef *hadc);
    void onAdcError(ADC_HandleTypeDef *hadc);

private:
    Stm32InterpHal() = default;

    static constexpr size_t   kAdcDmaHalfLen = 4U;     /* 4 samples @ 100 kSPS = 40.0 us frame (25 kHz ISR) */
    static constexpr size_t   kAdcHalfWords  = kAdcDmaHalfLen; /* 1 CDR word per dual diff sample */
    static constexpr uint32_t kFrameTicks    = 6800U;  /* 40.0 us @ 170 MHz */

    static uint16_t applyBoardDacTrim(uint16_t code);

    void initClocksAndVref();
    void initGpio();
    void initCordic();
    void initAnalog();
    void initTimers();
    void initOutputDma();
    void configureTim7ForDriveMode();
    void configureOutputHardware();
    void reapDmaBurst(uint32_t &elapsed_ticks, uint32_t &rem_after);
    void serviceDmaOutput();
    void serviceAnalogDacOutput();
    void initUsb();
    void initWatchdog();
    void processAdcBlock(const uint32_t *buf, unsigned count);

    InterpEngine *engine_ = nullptr;

    ADC_HandleTypeDef hadc1_{};
    ADC_HandleTypeDef hadc2_{};
    DAC_HandleTypeDef hdac1_{};
    DMA_HandleTypeDef hdma_adc1_{};
    DMA_HandleTypeDef hdma_tim7_{};
    TIM_HandleTypeDef htim2_{};
    TIM_HandleTypeDef htim6_{};
    IWDG_HandleTypeDef hiwdg_{};

    alignas(4) uint32_t adc_cdr_[kAdcHalfWords * 2U]{};
    alignas(4) uint32_t dma_bsrr_[QuadratureSynthesizer::kMaxBurstWords]{};
    alignas(4) uint32_t dma_dac_[kAdcDmaHalfLen]{};
    QuadratureSynthesizer::BurstPlan dma_plan_{};
    bool               dma_active_       = false;
    uint32_t           dma_arr_          = 16U;
    uint32_t           min_edge_ticks_   = 17U;  /* 100 ns @ 170 MHz */

    volatile OutputMode out_mode_        = OutputMode::Analog1Vpp;
    volatile DriveMode  drive_mode_      = DriveMode::GpioPushPull;
    uint32_t           dac_low_trimmed_  = 0U;
    uint32_t           dac_high_trimmed_ = 3925U;
    bool               head_pwr_on_      = false;
    bool               dac_initialized_  = false;
    volatile bool      output_enabled_   = false;
    volatile uint32_t  j2_z_count_       = 0U;
    volatile uint32_t  isr_last_cyc_     = 0U;
    volatile uint32_t  isr_max_cyc_      = 0U;
};

}  // namespace grating::interp1000

#endif  // STM32_INTERP_HAL_HPP
