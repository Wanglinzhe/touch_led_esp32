#include "stm32_interp_hal.hpp"

#include <cstring>
#include <new>

#include "interp_engine.hpp"
#include "usb_cdc.h"

namespace grating::interp1000 {

Stm32InterpHal &Stm32InterpHal::instance() {
    alignas(Stm32InterpHal) static unsigned char s_storage[sizeof(Stm32InterpHal)];
    static Stm32InterpHal *const s_instance = new (s_storage) Stm32InterpHal();
    return *s_instance;
}

uint16_t Stm32InterpHal::applyBoardDacTrim(uint16_t code) {
#if defined(BOARD_J3_AUTO_ZERO_COMP) && (BOARD_J3_AUTO_ZERO_COMP != 0)
    int32_t v = static_cast<int32_t>(code) + BOARD_J3_DAC_ZERO_OFFSET_COUNTS;
    if (v < 0) { v = 0; }
    if (v > 4095) { v = 4095; }
    return static_cast<uint16_t>(v);
#else
    return code;
#endif
}

[[noreturn]] void Stm32InterpHal::enterSafeFaultState() {
    __disable_irq();
    TIM6->CR1 &= ~TIM_CR1_CEN;
    TIM7->CR1 &= ~TIM_CR1_CEN;
    TIM7->DIER = 0U;
    DMA2_Channel1->CCR &= ~DMA_CCR_EN;
    USB->BCDR &= ~USB_BCDR_DPPU;
    HAL_GPIO_WritePin(PIN_PWR_J1_PORT, PIN_PWR_J1_EN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_PWR_J2_PORT, PIN_PWR_J2_EN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_PWR_J3_PORT, PIN_PWR_J3_EN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_J3_Z_PORT, PIN_J3_Z, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_J3_P_PORT, PIN_J3_P, GPIO_PIN_SET);
    HAL_GPIO_WritePin(PIN_J3_Q_PORT, PIN_J3_Q, GPIO_PIN_SET);
    while (true) {
        /* Halt safely (IWDG resets MCU when enabled). */
    }
}

void Stm32InterpHal::init(InterpEngine &engine) {
    engine_ = &engine;
    dac_low_trimmed_  = applyBoardDacTrim(kDacLowCode);
    dac_high_trimmed_ = applyBoardDacTrim(kDacHighCode);

    HAL_Init();
    initClocksAndVref();
    initGpio();
    initCordic();
    initAnalog();
    initTimers();
    initOutputDma();
    setMinEdgeNs(engine.config().min_edge_ns);
    drive_mode_ = engine.config().drive_mode;
    setOutputMode(engine.config().out_mode);
    initUsb();
    initWatchdog();
}

void Stm32InterpHal::initClocksAndVref() {
    RCC_OscInitTypeDef osc{};
    RCC_ClkInitTypeDef clk{};

    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM       = RCC_PLLM_DIV6; /* 24 MHz / 6 = 4 MHz PFD */
    osc.PLL.PLLN       = 85U;           /* 340 MHz VCO */
    osc.PLL.PLLP       = RCC_PLLP_DIV6;
    osc.PLL.PLLQ       = RCC_PLLQ_DIV2;
    osc.PLL.PLLR       = RCC_PLLR_DIV2; /* 170 MHz SYSCLK */

    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        /* Fallback to 16 MHz internal HSI -> 170 MHz PLL */
        std::memset(&osc, 0, sizeof(osc));
        osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
        osc.HSIState            = RCC_HSI_ON;
        osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        osc.PLL.PLLState        = RCC_PLL_ON;
        osc.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
        osc.PLL.PLLM            = RCC_PLLM_DIV4;
        osc.PLL.PLLN            = 85U;
        osc.PLL.PLLP            = RCC_PLLP_DIV6;
        osc.PLL.PLLQ            = RCC_PLLQ_DIV2;
        osc.PLL.PLLR            = RCC_PLLR_DIV2;
        if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
            enterSafeFaultState();
        }
    }

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) {
        enterSafeFaultState();
    }

    /* Internal 2.500 V reference on VREF+ */
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    HAL_SYSCFG_VREFBUF_VoltageScalingConfig(SYSCFG_VREFBUF_VOLTAGE_SCALE1);
    HAL_SYSCFG_VREFBUF_HighImpedanceConfig(SYSCFG_VREFBUF_HIGH_IMPEDANCE_DISABLE);
    if (HAL_SYSCFG_EnableVREFBUF() != HAL_OK) {
        enterSafeFaultState();
    }
}

void Stm32InterpHal::initGpio() {
    GPIO_InitTypeDef g{};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();

    /* Safe pre-loaded output states */
    HAL_GPIO_WritePin(PIN_PWR_J1_PORT, PIN_PWR_J1_EN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_PWR_J2_PORT, PIN_PWR_J2_EN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_PWR_J3_PORT, PIN_PWR_J3_EN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_J3_Z_PORT, PIN_J3_Z, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_J3_P_PORT, PIN_J3_P, GPIO_PIN_SET);
    HAL_GPIO_WritePin(PIN_J3_Q_PORT, PIN_J3_Q, GPIO_PIN_SET);

    /* Analog inputs: J1 SIN/COS (PA0,1,6,7), 5V monitor (PB1), J3 DAC (PA4,5) */
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    g.Pin  = PIN_J1_SIN_P | PIN_J1_SIN_N | PIN_J1_COS_P | PIN_J1_COS_N |
             PIN_J3_A | PIN_J3_B | PIN_HOST_I2C_SDA | PIN_HOST_I2C_SCL | PIN_HOST_DRDY;
    HAL_GPIO_Init(GPIOA, &g);

    g.Pin = PIN_RAIL_5V;
    HAL_GPIO_Init(GPIOB, &g);

    /* Isolate J1/J2 UART pins to prevent back-powering */
    g.Mode  = GPIO_MODE_INPUT;
    g.Pull  = GPIO_PULLDOWN;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin   = PIN_J1_UART_TX | PIN_J2_UART_TX;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, PIN_J1_UART_RX | PIN_J2_UART_RX, GPIO_PIN_RESET);
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_NOPULL;
    g.Pin  = PIN_J1_UART_RX | PIN_J2_UART_RX;
    HAL_GPIO_Init(GPIOB, &g);

    /* Push-pull outputs: power switches, J3 Z (MEDIUM slew for multi-MHz DMA bursts), J3 P/Q */
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_MEDIUM;
    g.Pin   = PIN_J3_Z;
    HAL_GPIO_Init(GPIOA, &g);

    g.Speed = GPIO_SPEED_FREQ_MEDIUM;
    g.Pin   = PIN_PWR_J3_EN;
    HAL_GPIO_Init(GPIOA, &g);

    g.Pin = PIN_PWR_J1_EN | PIN_PWR_J2_EN;
    HAL_GPIO_Init(GPIOB, &g);

    g.Pin = PIN_J3_P | PIN_J3_Q;
    HAL_GPIO_Init(GPIOC, &g);

    /* Digital inputs: OCP fault (active-LOW, pull-up) and J1 P/Q limits */
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    g.Pin  = PIN_PWR_FLT;
    HAL_GPIO_Init(PIN_PWR_FLT_PORT, &g);

    g.Pull = GPIO_NOPULL;
    g.Pin  = PIN_J1_P | PIN_J1_Q;
    HAL_GPIO_Init(GPIOB, &g);

    /* J1 Z (PB0 EXTI0 rising-edge active-HIGH from AM26LV32E Ch4) */
    g.Mode = GPIO_MODE_IT_RISING;
    g.Pull = GPIO_NOPULL;
    g.Pin  = PIN_J1_Z;
    HAL_GPIO_Init(PIN_J1_Z_PORT, &g);
    HAL_NVIC_SetPriority(EXTI0_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);

    /* J2 loopback receiver inputs: PA15 (TIM2_CH1), PB3 (TIM2_CH2), PB9 (TIM4_CH4) */
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_NOPULL;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF1_TIM2;
    g.Pin       = PIN_J2_A;
    HAL_GPIO_Init(PIN_J2_A_PORT, &g);
    g.Pin       = PIN_J2_B;
    HAL_GPIO_Init(PIN_J2_B_PORT, &g);

    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF2_TIM4;
    g.Pin       = PIN_J2_Z;
    HAL_GPIO_Init(PIN_J2_Z_PORT, &g);
}

void Stm32InterpHal::initCordic() {
    __HAL_RCC_CORDIC_CLK_ENABLE();
    /* FUNC=PHASE (2), PRECISION=6 (24 iters ~20-bit, ~35 ns @ 170 MHz), NRES=1, NARGS=1 */
    CORDIC->CSR = CORDIC_CSR_FUNC_1
                | CORDIC_CSR_PRECISION_2 | CORDIC_CSR_PRECISION_1
                | CORDIC_CSR_NRES
                | CORDIC_CSR_NARGS;
}

void Stm32InterpHal::initAnalog() {
    ADC_ChannelConfTypeDef ch{};
    ADC_InjectionConfTypeDef inj{};
    ADC_MultiModeTypeDef multi{};
    DAC_ChannelConfTypeDef dch{};

    __HAL_RCC_ADC12_CLK_ENABLE();
    __HAL_RCC_DAC1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_DMAMUX1_CLK_ENABLE();

    /* DMA1 Ch1: dual diff ADC CDR -> circular ping-pong buffer (4 samples/half = 40 us frame @ 100 kSPS) */
    hdma_adc1_.Instance                 = DMA1_Channel1;
    hdma_adc1_.Init.Request             = DMA_REQUEST_ADC1;
    hdma_adc1_.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_adc1_.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_adc1_.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_adc1_.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_adc1_.Init.MemDataAlignment    = DMA_MDATAALIGN_WORD;
    hdma_adc1_.Init.Mode                = DMA_CIRCULAR;
    hdma_adc1_.Init.Priority            = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&hdma_adc1_) != HAL_OK) {
        enterSafeFaultState();
    }
    __HAL_LINKDMA(&hadc1_, DMA_Handle, hdma_adc1_);
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

    /* ADC1 (master): 42.5 MHz sync clock, 1-rank hardware differential, 4x HW oversampling (0..16380, mid 8192), TIM6 TRGO */
    hadc1_.Instance                             = ADC1;
    hadc1_.Init.ClockPrescaler                  = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1_.Init.Resolution                      = ADC_RESOLUTION_12B;
    hadc1_.Init.DataAlign                       = ADC_DATAALIGN_RIGHT;
    hadc1_.Init.ScanConvMode                    = ADC_SCAN_DISABLE;
    hadc1_.Init.EOCSelection                    = ADC_EOC_SINGLE_CONV;
    hadc1_.Init.ContinuousConvMode              = DISABLE;
    hadc1_.Init.NbrOfConversion                 = 1U;
    hadc1_.Init.ExternalTrigConv                = ADC_EXTERNALTRIG_T6_TRGO;
    hadc1_.Init.ExternalTrigConvEdge            = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1_.Init.DMAContinuousRequests           = ENABLE;
    hadc1_.Init.Overrun                         = ADC_OVR_DATA_OVERWRITTEN;
    hadc1_.Init.OversamplingMode                = ENABLE;
    hadc1_.Init.Oversampling.Ratio              = ADC_OVERSAMPLING_RATIO_4;
    hadc1_.Init.Oversampling.RightBitShift      = ADC_RIGHTBITSHIFT_NONE;
    hadc1_.Init.Oversampling.TriggeredMode      = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
    hadc1_.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
    if (HAL_ADC_Init(&hadc1_) != HAL_OK) {
        enterSafeFaultState();
    }

    /* ADC2 (slave) */
    hadc2_.Instance                   = ADC2;
    hadc2_.Init                       = hadc1_.Init;
    hadc2_.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc2_.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc2_.Init.DMAContinuousRequests = DISABLE;
    if (HAL_ADC_Init(&hadc2_) != HAL_OK) {
        enterSafeFaultState();
    }

    multi.Mode             = ADC_DUALMODE_REGSIMULT;
    multi.DMAAccessMode    = ADC_DMAACCESSMODE_12_10_BITS;
    multi.TwoSamplingDelay = ADC_TWOSAMPLINGDELAY_1CYCLE;
    if (HAL_ADCEx_MultiModeConfigChannel(&hadc1_, &multi) != HAL_OK) {
        enterSafeFaultState();
    }

    ch.SamplingTime = ADC_SAMPLETIME_6CYCLES_5;  /* 4*19 cyc / 42.5 MHz = 1.788 us < 10.0 us (100 kSPS) */
    ch.SingleDiff   = ADC_DIFFERENTIAL_ENDED;
    ch.OffsetNumber = ADC_OFFSET_NONE;

    ch.Channel = ADC_CHANNEL_1;  /* PA0+ / PA1- = SIN differential */
    ch.Rank    = ADC_REGULAR_RANK_1;
    if (HAL_ADC_ConfigChannel(&hadc1_, &ch) != HAL_OK) { enterSafeFaultState(); }

    ch.Channel = ADC_CHANNEL_3;  /* PA6+ / PA7- = COS differential */
    ch.Rank    = ADC_REGULAR_RANK_1;
    if (HAL_ADC_ConfigChannel(&hadc2_, &ch) != HAL_OK) { enterSafeFaultState(); }

    /* ADC1 Injected IN12 (PB1) single-ended for 5V rail monitoring (12.5 cyc = 0.588 us) */
    inj.InjectedChannel       = ADC_CHANNEL_12;
    inj.InjectedRank          = ADC_INJECTED_RANK_1;
    inj.InjectedSamplingTime  = ADC_SAMPLETIME_12CYCLES_5;
    inj.InjectedSingleDiff    = ADC_SINGLE_ENDED;
    inj.InjectedNbrOfConversion = 1U;
    inj.ExternalTrigInjecConv = ADC_INJECTED_SOFTWARE_START;
    if (HAL_ADCEx_InjectedConfigChannel(&hadc1_, &inj) != HAL_OK) {
        enterSafeFaultState();
    }

    /* Calibrate ADC1 single-ended (for IN12 5V monitor) AND both ADCs differential before DMA start */
    (void)HAL_ADCEx_Calibration_Start(&hadc1_, ADC_SINGLE_ENDED);
    (void)HAL_ADCEx_Calibration_Start(&hadc1_, ADC_DIFFERENTIAL_ENDED);
    (void)HAL_ADCEx_Calibration_Start(&hadc2_, ADC_DIFFERENTIAL_ENDED);

    (void)HAL_ADC_Start(&hadc2_);
    (void)HAL_ADCEx_MultiModeStart_DMA(&hadc1_, adc_cdr_, kAdcHalfWords * 2U);

    /* DAC1 dual CH1/CH2 (PA4/PA5) for symmetric J3 A/B square-wave drive */
    hdac1_.Instance = DAC1;
    if (HAL_DAC_Init(&hdac1_) != HAL_OK) {
        enterSafeFaultState();
    }
    dch.DAC_Trigger                 = DAC_TRIGGER_NONE;
    dch.DAC_OutputBuffer            = DAC_OUTPUTBUFFER_ENABLE;
    dch.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
    dch.DAC_UserTrimming            = DAC_TRIMMING_FACTORY;
    (void)HAL_DAC_ConfigChannel(&hdac1_, &dch, DAC_CHANNEL_1);
    (void)HAL_DAC_ConfigChannel(&hdac1_, &dch, DAC_CHANNEL_2);
    (void)HAL_DAC_Start(&hdac1_, DAC_CHANNEL_1);
    (void)HAL_DAC_Start(&hdac1_, DAC_CHANNEL_2);
    dac_initialized_ = true;
    DAC1->DHR12RD = (dac_low_trimmed_ << 16U) | dac_low_trimmed_;
}

void Stm32InterpHal::initTimers() {
    TIM_Encoder_InitTypeDef enc{};
    TIM_MasterConfigTypeDef master{};

    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_TIM6_CLK_ENABLE();
    __HAL_RCC_TIM7_CLK_ENABLE();

    /* TIM2: 32-bit x4 hardware encoder for J2 loopback (IC2 inverted on PCB U7 Ch2) */
    htim2_.Instance           = TIM2;
    htim2_.Init.Prescaler     = 0U;
    htim2_.Init.CounterMode   = TIM_COUNTERMODE_UP;
    htim2_.Init.Period        = 0xFFFFFFFFU;
    htim2_.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    enc.EncoderMode           = TIM_ENCODERMODE_TI12;
    enc.IC1Polarity           = TIM_ICPOLARITY_RISING;
    enc.IC1Selection          = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler          = TIM_ICPSC_DIV1;
    enc.IC1Filter             = 2U;  /* 23.5 ns glitch filter -> supports ~20 MEdges/s loopback */
    enc.IC2Polarity           = TIM_ICPOLARITY_FALLING;
    enc.IC2Selection          = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Prescaler          = TIM_ICPSC_DIV1;
    enc.IC2Filter             = 2U;
    if (HAL_TIM_Encoder_Init(&htim2_, &enc) != HAL_OK) {
        enterSafeFaultState();
    }
    TIM2->CNT = 0U;
    (void)HAL_TIM_Encoder_Start(&htim2_, TIM_CHANNEL_ALL);

    /* TIM4_CH4 (PB9 AF2): hardware falling-edge capture for active-LOW J2 Z loopback */
    TIM4->CR1   = 0U;
    TIM4->DIER  = 0U;
    TIM4->CCER  = 0U;
    TIM4->PSC   = 0U;
    TIM4->ARR   = 0xFFFFU;
    TIM4->CCMR2 = TIM_CCMR2_CC4S_0 | (1U << TIM_CCMR2_IC4F_Pos);
    TIM4->CCER  = TIM_CCER_CC4E | TIM_CCER_CC4P;
    TIM4->EGR   = TIM_EGR_UG;
    TIM4->SR    = 0U;
    TIM4->DIER  = TIM_DIER_CC4IE;
    TIM4->CR1   = TIM_CR1_CEN;
    HAL_NVIC_SetPriority(TIM4_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);

    /* TIM6: 170 MHz / 1700 = 100 kHz TRGO exact (10.0 us per dual differential ADC sample) */
    htim6_.Instance         = TIM6;
    htim6_.Init.Prescaler   = 0U;
    htim6_.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6_.Init.Period      = 1699U;
    if (HAL_TIM_Base_Init(&htim6_) != HAL_OK) {
        enterSafeFaultState();
    }
    master.MasterOutputTrigger = TIM_TRGO_UPDATE;
    master.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim6_, &master) != HAL_OK) {
        enterSafeFaultState();
    }

    /* TIM7 starts parked; configureTim7ForDriveMode() selects DMA (170 MHz) or DAC ISR (10 MHz) */
    TIM7->CR1  = 0U;
    TIM7->DIER = 0U;
    TIM7->PSC  = 0U;
    TIM7->ARR  = min_edge_ticks_ - 1U;
    TIM7->EGR  = TIM_EGR_UG;
    TIM7->SR   = 0U;
    HAL_NVIC_SetPriority(TIM7_IRQn, 0, 0);

    /* Enable Cortex-M4 DWT cycle counter for real-time ISR load telemetry */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

void Stm32InterpHal::initOutputDma() {
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* DMA2_Channel1 (DMAMUX1_Channel6 = DMA_REQUEST_TIM7_UP): SRAM BSRR words -> GPIOA->BSRR */
    hdma_tim7_.Instance                 = DMA2_Channel1;
    hdma_tim7_.Init.Request             = DMA_REQUEST_TIM7_UP;
    hdma_tim7_.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_tim7_.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_tim7_.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_tim7_.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_tim7_.Init.MemDataAlignment    = DMA_MDATAALIGN_WORD;
    hdma_tim7_.Init.Mode                = DMA_NORMAL;
    hdma_tim7_.Init.Priority            = DMA_PRIORITY_VERY_HIGH;
    if (HAL_DMA_Init(&hdma_tim7_) != HAL_OK) {
        enterSafeFaultState();
    }
    DMA2_Channel1->CCR &= ~DMA_CCR_EN;
    DMA2_Channel1->CPAR = reinterpret_cast<uint32_t>(&GPIOA->BSRR);
    DMA2_Channel1->CNDTR = 0U;
    DMA2->IFCR = 0x0000000FU;
}

void Stm32InterpHal::configureTim7ForDriveMode() {
    TIM7->CR1  &= ~TIM_CR1_CEN;
    TIM7->DIER  = 0U;
    DMA2_Channel1->CCR &= ~DMA_CCR_EN;
    dma_active_ = false;
    DMA2->IFCR  = 0x0000000FU;

    if (drive_mode_ == DriveMode::GpioPushPull) {
        HAL_NVIC_DisableIRQ(TIM7_IRQn);
        TIM7->PSC = 0U;
        TIM7->ARR = min_edge_ticks_ - 1U;
        TIM7->EGR = TIM_EGR_UG;  /* Latch PSC=0 into shadow register cleanly */
        TIM7->SR  = 0U;
        if (engine_ != nullptr) {
            GPIOA->BSRR = engine_->synthesizer().currentAbzBsrr(PIN_J3_A, PIN_J3_B, PIN_J3_Z);
        }
    } else {
        /* Legacy DAC mode: 10 MHz tick (0.1 us) with Priority-0 TIM7 ISR */
        uint32_t dac_ticks = (min_edge_ticks_ + 8U) / 17U;
        if (dac_ticks < 10U) { dac_ticks = 10U; }
        TIM7->PSC  = 16U;
        TIM7->ARR  = dac_ticks - 1U;
        TIM7->EGR  = TIM_EGR_UG;
        TIM7->SR   = 0U;
        TIM7->DIER = TIM_DIER_UIE;
        HAL_NVIC_EnableIRQ(TIM7_IRQn);
    }
}

void Stm32InterpHal::initUsb() {
    RCC->CRRCR |= RCC_CRRCR_HSI48ON;
    uint32_t wait = 50000U;
    while (((RCC->CRRCR & RCC_CRRCR_HSI48RDY) == 0U) && (wait > 0U)) {
        wait--;
    }
    if ((RCC->CRRCR & RCC_CRRCR_HSI48RDY) == 0U) {
        return;
    }
    /* CLK48SEL = 00 -> HSI48 (keeps 170 MHz SYSCLK untouched) */
    RCC->CCIPR &= ~RCC_CCIPR_CLK48SEL_Msk;
    RCC->APB1ENR1 |= RCC_APB1ENR1_CRSEN;
    (void)RCC->APB1ENR1;
    CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;
    usb_cdc_init();
}

void Stm32InterpHal::initWatchdog() {
#if defined(ENABLE_IWDG) && (ENABLE_IWDG != 0)
    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;
    hiwdg_.Instance       = IWDG;
    hiwdg_.Init.Prescaler = IWDG_PRESCALER_32;
    hiwdg_.Init.Window    = 1000U;
    hiwdg_.Init.Reload    = 1000U;
    (void)HAL_IWDG_Init(&hiwdg_);
#endif
}

void Stm32InterpHal::feedWatchdog() {
#if defined(ENABLE_IWDG) && (ENABLE_IWDG != 0)
    (void)HAL_IWDG_Refresh(&hiwdg_);
#endif
}

void Stm32InterpHal::pollUsb() {
    usb_cdc_poll();
}

void Stm32InterpHal::setHeadPower(bool enable) {
    GPIO_InitTypeDef g{};
    if (!enable) {
        /* Isolate J1 UART pins FIRST to prevent ESD back-powering through R37/R38 */
        g.Mode  = GPIO_MODE_INPUT;
        g.Pull  = GPIO_PULLDOWN;
        g.Speed = GPIO_SPEED_FREQ_LOW;
        g.Pin   = PIN_J1_UART_TX;
        HAL_GPIO_Init(PIN_J1_UART_PORT, &g);

        HAL_GPIO_WritePin(PIN_J1_UART_PORT, PIN_J1_UART_RX, GPIO_PIN_RESET);
        g.Mode = GPIO_MODE_OUTPUT_OD;
        g.Pull = GPIO_NOPULL;
        g.Pin  = PIN_J1_UART_RX;
        HAL_GPIO_Init(PIN_J1_UART_PORT, &g);

        HAL_GPIO_WritePin(PIN_PWR_J1_PORT, PIN_PWR_J1_EN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(PIN_PWR_J2_PORT, PIN_PWR_J2_EN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(PIN_PWR_J3_PORT, PIN_PWR_J3_EN, GPIO_PIN_RESET);
    } else {
        /* Enable J1 (1Vpp) & J3 (TTL diff out) 5V switches; J2 stays OFF */
        HAL_GPIO_WritePin(PIN_PWR_J1_PORT, PIN_PWR_J1_EN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(PIN_PWR_J2_PORT, PIN_PWR_J2_EN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(PIN_PWR_J3_PORT, PIN_PWR_J3_EN, GPIO_PIN_SET);

        /* Release PB6/PB7 to high-Z input so PB7 does not sink current via R38=100R */
        g.Mode  = GPIO_MODE_INPUT;
        g.Pull  = GPIO_NOPULL;
        g.Speed = GPIO_SPEED_FREQ_LOW;
        g.Pin   = PIN_J1_UART_TX | PIN_J1_UART_RX;
        HAL_GPIO_Init(PIN_J1_UART_PORT, &g);
    }
    head_pwr_on_ = enable;
}

bool Stm32InterpHal::isOcpFault() const {
    return HAL_GPIO_ReadPin(PIN_PWR_FLT_PORT, PIN_PWR_FLT) == GPIO_PIN_RESET;
}

bool Stm32InterpHal::readJ1P() const {
    return HAL_GPIO_ReadPin(PIN_J1_P_PORT, PIN_J1_P) == GPIO_PIN_SET;
}

bool Stm32InterpHal::readJ1Q() const {
    return HAL_GPIO_ReadPin(PIN_J1_Q_PORT, PIN_J1_Q) == GPIO_PIN_SET;
}

void Stm32InterpHal::setJ3Limits(bool p_triggered, bool q_triggered) {
    /* Open-collector active-HIGH via 2N7002DW: gate LOW -> OFF -> pull-up HIGH */
    HAL_GPIO_WritePin(PIN_J3_P_PORT, PIN_J3_P, p_triggered ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(PIN_J3_Q_PORT, PIN_J3_Q, q_triggered ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

int32_t Stm32InterpHal::readJ2Tim2Count() const {
    return static_cast<int32_t>(TIM2->CNT);
}

uint32_t Stm32InterpHal::readJ2ZCount() const {
    return j2_z_count_;
}

void Stm32InterpHal::zeroJ2Counters() {
    TIM2->CNT   = 0U;
    j2_z_count_ = 0U;
}

void Stm32InterpHal::configureOutputHardware() {
    TIM7->CR1  &= ~TIM_CR1_CEN;
    TIM7->DIER  = 0U;
    DMA2_Channel1->CCR &= ~DMA_CCR_EN;
    while ((DMA2_Channel1->CCR & DMA_CCR_EN) != 0U) {}
    DMA2->IFCR  = 0x0000000FU;
    dma_active_ = false;

    GPIO_InitTypeDef g{};
    if (out_mode_ == OutputMode::Analog1Vpp) {
        HAL_NVIC_DisableIRQ(TIM7_IRQn);
        g.Mode = GPIO_MODE_ANALOG;
        g.Pull = GPIO_NOPULL;
        g.Pin  = PIN_J3_A | PIN_J3_B;
        HAL_GPIO_Init(GPIOA, &g);

        DAC1->CR |= (DAC_CR_EN1 | DAC_CR_EN2);
        for (volatile uint32_t i = 0U; i < 2600U; ++i) {
            __NOP();
        }
        int32_t center = static_cast<int32_t>(kDacMidCode) +
                         ((engine_ != nullptr) ? static_cast<int32_t>(engine_->config().dac_zero_trim)
                                               : static_cast<int32_t>(kDacTrimDefault));
        if (center < 0)    { center = 0; }
        if (center > 4095) { center = 4095; }
        DAC1->DHR12RD = (static_cast<uint32_t>(center) << 16U) | static_cast<uint32_t>(center);

        DMA2_Channel1->CPAR = reinterpret_cast<uint32_t>(&DAC1->DHR12RD);
        TIM7->PSC = 0U;
        TIM7->ARR = 1699U;  /* Exact 100.000 kSPS (10.0 us spacing) */
        TIM7->EGR = TIM_EGR_UG;
        TIM7->SR  = 0U;
    } else {
        if (engine_ != nullptr) {
            engine_->synthesizerMut().syncToEdge(engine_->interpolator().targetEdge32(),
                                                 engine_->interpolator().targetEdge64());
        }
        if (drive_mode_ == DriveMode::DacSymmetric) {
            g.Mode = GPIO_MODE_ANALOG;
            g.Pull = GPIO_NOPULL;
            g.Pin  = PIN_J3_A | PIN_J3_B;
            HAL_GPIO_Init(GPIOA, &g);
            DAC1->CR |= (DAC_CR_EN1 | DAC_CR_EN2);
            for (volatile uint32_t i = 0U; i < 2600U; ++i) {
                __NOP();
            }
            DAC1->DHR12RD = (dac_low_trimmed_ << 16U) | dac_low_trimmed_;
        } else {
            DAC1->CR &= ~(DAC_CR_EN1 | DAC_CR_EN2);
            GPIOA->BSRR = (static_cast<uint32_t>(PIN_J3_A | PIN_J3_B) << 16U);
            g.Mode  = GPIO_MODE_OUTPUT_PP;
            g.Pull  = GPIO_NOPULL;
            g.Speed = GPIO_SPEED_FREQ_MEDIUM;
            g.Pin   = PIN_J3_A | PIN_J3_B;
            HAL_GPIO_Init(GPIOA, &g);
            DMA2_Channel1->CPAR = reinterpret_cast<uint32_t>(&GPIOA->BSRR);
        }
        configureTim7ForDriveMode();
        if (output_enabled_ && (drive_mode_ == DriveMode::DacSymmetric)) {
            TIM7->SR = 0U;
            TIM7->CR1 |= TIM_CR1_CEN;
        }
    }
}

void Stm32InterpHal::setOutputMode(OutputMode mode) {
    if (!dac_initialized_) {
        out_mode_ = mode;
        return;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (out_mode_ == OutputMode::Ttl1000x) {
        reapDmaOutput();
    }
    out_mode_ = mode;
    configureOutputHardware();
    if (primask == 0U) {
        __enable_irq();
    }
}

void Stm32InterpHal::setDriveMode(DriveMode mode) {
    if (!dac_initialized_) {
        drive_mode_ = mode;
        return;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (out_mode_ == OutputMode::Ttl1000x) {
        reapDmaOutput();
    }
    drive_mode_ = mode;
    if (out_mode_ == OutputMode::Ttl1000x) {
        configureOutputHardware();
    }
    if (primask == 0U) {
        __enable_irq();
    }
}

void Stm32InterpHal::setMinEdgeUs(uint16_t us) {
    if (us < kMinEdgeUsMin) { us = kMinEdgeUsMin; }
    if (us > kMinEdgeUsMax) { us = kMinEdgeUsMax; }
    setMinEdgeNs(static_cast<uint32_t>(us) * 1000U);
}

void Stm32InterpHal::setMinEdgeNs(uint32_t ns) {
    if (ns < kMinEdgeNsMin) { ns = kMinEdgeNsMin; }
    if (ns > kMinEdgeNsMax) { ns = kMinEdgeNsMax; }
    /* Exact ticks = round(ns * 170 MHz / 1e9) = round(ns * 0.17) */
    uint32_t ticks = (ns * 17U + 50U) / 100U;
    if (ticks < 14U)    { ticks = 14U; }     /* 82.35 ns = 12.14 MEdges/s hardware floor */
    if (ticks > 34000U) { ticks = 34000U; }  /* 200.0 us */
    min_edge_ticks_ = ticks;

    if (drive_mode_ == DriveMode::DacSymmetric && out_mode_ == OutputMode::Ttl1000x) {
        uint32_t dac_ticks = (ns + 50U) / 100U;
        if (dac_ticks < 10U) { dac_ticks = 10U; }
        TIM7->ARR = dac_ticks - 1U;
        if (TIM7->CNT > TIM7->ARR) {
            TIM7->CNT = 0U;
        }
    }
}

void Stm32InterpHal::startOutputTimer(bool enable) {
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    output_enabled_ = enable;
    if (enable) {
        configureOutputHardware();
    } else {
        if (out_mode_ == OutputMode::Ttl1000x) {
            reapDmaOutput();
        }
        TIM7->CR1 &= ~TIM_CR1_CEN;
        TIM7->DIER = 0U;
        DMA2_Channel1->CCR &= ~DMA_CCR_EN;
    }
    if (primask == 0U) {
        __enable_irq();
    }
}

void Stm32InterpHal::kickOutputTimerIfIdle() {
    if (!output_enabled_ || (engine_ == nullptr) ||
        (out_mode_ != OutputMode::Ttl1000x) || (drive_mode_ != DriveMode::DacSymmetric)) {
        return;
    }
    if (!engine_->synthesizer().hasPendingWork(engine_->interpolator().targetEdge32())) {
        return;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if ((TIM7->CR1 & TIM_CR1_CEN) == 0U) {
        TIM7->SR  = 0U;
        TIM7->CNT = 0U;
        TIM7->CR1 |= TIM_CR1_CEN;
        TIM7->EGR = TIM_EGR_UG;  /* Fire Priority-0 TIM7 immediately (<0.2 us) */
    }
    if (primask == 0U) {
        __enable_irq();
    }
}

void Stm32InterpHal::reapDmaOutput() {
    if (!dma_active_ || (out_mode_ != OutputMode::Ttl1000x)) {
        return;
    }
    uint32_t elapsed_ticks = 0U;
    uint32_t rem_after     = 0U;
    reapDmaBurst(elapsed_ticks, rem_after);
}

void Stm32InterpHal::serviceAnalogDacOutput() {
    if (!output_enabled_ || (engine_ == nullptr)) {
        return;
    }
    /* Stream 4 calibrated 1Vpp words to DAC1->DHR12RD at exact 100.000 kSPS (10.0 us spacing) */
    TIM7->CR1 &= ~TIM_CR1_CEN;
    TIM7->DIER = 0U;
    DMA2_Channel1->CCR &= ~DMA_CCR_EN;
    while ((DMA2_Channel1->CCR & DMA_CCR_EN) != 0U) {}

    TIM7->SR   = 0U;
    TIM7->ARR  = 1699U;
    TIM7->CNT  = 1699U;  /* First sample transfers immediately (~5.9 ns), next 3 at 10, 20, 30 us */
    DMA2->IFCR = 0x0000000FU;
    DMA2_Channel1->CPAR  = reinterpret_cast<uint32_t>(&DAC1->DHR12RD);
    DMA2_Channel1->CMAR  = reinterpret_cast<uint32_t>(dma_dac_);
    DMA2_Channel1->CNDTR = kAdcDmaHalfLen;
    DMA2_Channel1->CCR  |= DMA_CCR_EN;
    TIM7->DIER = TIM_DIER_UDE;
    TIM7->CR1  = TIM_CR1_CEN;

    /* Drive J3 Z+- oscilloscope trigger / index mirror */
    const bool z_hi = (engine_->config().z_mode == ZMode::PerCycle)
                          ? engine_->analogCycleZHigh()
                          : (HAL_GPIO_ReadPin(PIN_J1_Z_PORT, PIN_J1_Z) == GPIO_PIN_SET);
    GPIOA->BSRR = z_hi ? PIN_J3_Z : (static_cast<uint32_t>(PIN_J3_Z) << 16U);
}

void Stm32InterpHal::reapDmaBurst(uint32_t &elapsed_ticks, uint32_t &rem_after) {
    if (!dma_active_) {
        elapsed_ticks = 0xFFFFFFFFU;
        rem_after     = 0U;
        return;
    }
    TIM7->CR1  &= ~TIM_CR1_CEN;
    TIM7->DIER  = 0U;
    __DSB();
    DMA2_Channel1->CCR &= ~DMA_CCR_EN;
    while ((DMA2_Channel1->CCR & DMA_CCR_EN) != 0U) {}

    const uint32_t remaining = DMA2_Channel1->CNDTR;
    const uint32_t old_cnt   = TIM7->CNT;
    const uint32_t total     = dma_plan_.total_words;
    const uint32_t xfer      = (remaining <= total) ? (total - remaining) : total;
    uint32_t real_done       = 0U;
    if (xfer > dma_plan_.lead_nops) {
        real_done = xfer - dma_plan_.lead_nops;
        if (real_done > dma_plan_.real_edges) {
            real_done = dma_plan_.real_edges;
        }
    }

    const uint32_t edge_ticks = dma_arr_ + 1U;
    if (remaining == 0U) {
        elapsed_ticks = edge_ticks * 2U;  /* Both trailing guard NOPs fired -> >= 2 * T_edge */
    } else if (remaining == 1U) {
        elapsed_ticks = edge_ticks + old_cnt;  /* 1st guard NOP fired -> >= 1 * T_edge */
    } else {
        elapsed_ticks = (real_done > 0U) ? old_cnt : 0xFFFFFFFFU;
    }

    rem_after   = remaining;
    dma_active_ = false;

    if (engine_ != nullptr) {
        const uint32_t idr = GPIOA->IDR;
        const auto &cfg = engine_->config();
        engine_->synthesizerMut().commitDmaBurst(
            dma_plan_, real_done, cfg.z_mode, cfg.z_width_edges,
            true, (idr & PIN_J3_A) != 0U, (idr & PIN_J3_B) != 0U);
    }
}

void Stm32InterpHal::serviceDmaOutput() {
    if (!output_enabled_ || (engine_ == nullptr)) {
        return;
    }

    const int32_t target = engine_->interpolator().targetEdge32();
    QuadratureSynthesizer &synth = engine_->synthesizerMut();

    /* No-preemption fast path: preserve exact TMIN spacing for multi-frame slow bursts */
    if (dma_active_) {
        const uint32_t rem_peek = DMA2_Channel1->CNDTR;
        if ((rem_peek > 2U) && ((dma_arr_ + 1U) <= min_edge_ticks_)) {
            const uint32_t total     = dma_plan_.total_words;
            const uint32_t xfer_peek = (rem_peek <= total) ? (total - rem_peek) : total;
            uint32_t done_peek = 0U;
            if (xfer_peek > dma_plan_.lead_nops) {
                done_peek = xfer_peek - dma_plan_.lead_nops;
                if (done_peek > dma_plan_.real_edges) {
                    done_peek = dma_plan_.real_edges;
                }
            }
            const int32_t rem_real = static_cast<int32_t>(dma_plan_.real_edges - done_peek);
            const int32_t live_emitted = static_cast<int32_t>(
                static_cast<uint32_t>(synth.emittedEdge32()) +
                static_cast<uint32_t>(static_cast<int32_t>(dma_plan_.dir) * static_cast<int32_t>(done_peek)));
            const int32_t live_diff = static_cast<int32_t>(
                static_cast<uint32_t>(target) - static_cast<uint32_t>(live_emitted));
            if (((dma_plan_.dir > 0) && (live_diff >= rem_real)) ||
                ((dma_plan_.dir < 0) && (live_diff <= -rem_real))) {
                synth.updateLiveBacklog(live_diff);
                return;
            }
        }
    }

    uint32_t elapsed_ticks = 0xFFFFFFFFU;
    uint32_t rem_after     = 0U;
    reapDmaBurst(elapsed_ticks, rem_after);
    (void)rem_after;

    const int32_t diff = static_cast<int32_t>(
        static_cast<uint32_t>(target) - static_cast<uint32_t>(synth.emittedEdge32()));
    if (diff == 0) {
        synth.updateLiveBacklog(0);
        uint32_t z_bsrr = 0U;
        const auto &cfg = engine_->config();
        if (synth.serviceStandstillZ(cfg.z_width_edges, cfg.z_mode,
                                     PIN_J3_A, PIN_J3_B, PIN_J3_Z, z_bsrr)) {
            GPIOA->BSRR = z_bsrr;
        }
        return;
    }

    const int8_t   want_dir  = (diff > 0) ? 1 : -1;
    const uint32_t abs_diff  = static_cast<uint32_t>((diff < 0) ? (0 - diff) : diff);
    const bool     reversing = (synth.lastDir() != 0) && (want_dir != synth.lastDir());
    const uint32_t req_ticks = reversing ? (2U * min_edge_ticks_) : min_edge_ticks_;
    const uint32_t need_wait = (elapsed_ticks < req_ticks) ? (req_ticks - elapsed_ticks) : 1U;

    uint16_t max_edges = 1U;
    uint32_t edge_ticks = min_edge_ticks_;
    if (min_edge_ticks_ > kFrameTicks) {
        /* Slow TMIN > 8 us: queue up to 16 edges at exact TMIN spacing */
        max_edges = static_cast<uint16_t>((abs_diff < 16U) ? abs_diff : 16U);
    } else {
        uint32_t frame_cap = kFrameTicks / min_edge_ticks_;
        if (frame_cap == 0U) { frame_cap = 1U; }
        if (frame_cap > QuadratureSynthesizer::kMaxBurstEdges) {
            frame_cap = QuadratureSynthesizer::kMaxBurstEdges;
        }
        max_edges = static_cast<uint16_t>((abs_diff < frame_cap) ? abs_diff : frame_cap);
        edge_ticks = kFrameTicks / static_cast<uint32_t>(max_edges);
        if (edge_ticks < min_edge_ticks_) { edge_ticks = min_edge_ticks_; }
        if (edge_ticks > 34000U)          { edge_ticks = 34000U; }
    }

    uint8_t  lead_nops  = 0U;
    uint32_t first_wait = need_wait;
    if (first_wait > edge_ticks) {
        lead_nops  = 1U;
        first_wait = first_wait - edge_ticks;
        if (first_wait > edge_ticks) {
            first_wait = edge_ticks;
        }
        if (first_wait == 0U) {
            first_wait = 1U;
        }
    }

    const auto &cfg = engine_->config();
    if (!synth.buildDmaBurst(target, max_edges, lead_nops, cfg.z_width_edges, cfg.z_mode,
                             PIN_J3_A, PIN_J3_B, PIN_J3_Z, dma_bsrr_, dma_plan_)) {
        return;
    }

    const uint32_t new_arr   = edge_ticks - 1U;
    const uint32_t start_cnt = edge_ticks - first_wait;
    dma_arr_    = new_arr;
    dma_active_ = true;

    TIM7->SR   = 0U;
    TIM7->ARR  = new_arr;
    TIM7->CNT  = start_cnt;
    DMA2->IFCR = 0x0000000FU;
    DMA2_Channel1->CMAR  = reinterpret_cast<uint32_t>(dma_bsrr_);
    DMA2_Channel1->CNDTR = dma_plan_.total_words;
    DMA2_Channel1->CCR  |= DMA_CCR_EN;
    TIM7->DIER = TIM_DIER_UDE;
    TIM7->CR1  = TIM_CR1_CEN;
}

void Stm32InterpHal::startAdc(bool enable) {
    if (enable) {
        __HAL_TIM_SET_COUNTER(&htim6_, 0U);
        __HAL_TIM_ENABLE(&htim6_);
    } else {
        __HAL_TIM_DISABLE(&htim6_);
    }
}

void Stm32InterpHal::cordicPhaseModulus(int16_t cos_val, int16_t sin_val,
                                        int32_t &phase_q31, uint16_t &radius) {
    if ((cos_val == 0) && (sin_val == 0)) {
        phase_q31 = 0;
        radius    = 0U;
        return;
    }
    /* Map int16 into Q1.31 [-0.5, +0.5); max modulus = 0.7071 < 1.0 (never saturates) */
    CORDIC->WDATA = static_cast<uint32_t>(static_cast<int32_t>(cos_val)) << 15U;
    CORDIC->WDATA = static_cast<uint32_t>(static_cast<int32_t>(sin_val)) << 15U;
    phase_q31     = static_cast<int32_t>(CORDIC->RDATA);
    radius        = static_cast<uint16_t>(CORDIC->RDATA >> 15U);
}

bool Stm32InterpHal::sample5vRailMv(uint16_t &out_mv) {
    if (HAL_ADCEx_InjectedStart(&hadc1_) != HAL_OK) {
        return false;
    }
    if (HAL_ADCEx_InjectedPollForConversion(&hadc1_, 2U) != HAL_OK) {
        return false;
    }
    const uint32_t raw12 = HAL_ADCEx_InjectedGetValue(&hadc1_, ADC_INJECTED_RANK_1);
    const uint32_t vpin_mv = (raw12 * VREF_MV + 2048U) / 4095U;
    out_mv = static_cast<uint16_t>((vpin_mv * RAIL_DIV_RATIO_MILLI + 500U) / 1000U);
    return true;
}

bool Stm32InterpHal::loadNvRecord(InterpNvRecord &rec) const {
    const auto *src = reinterpret_cast<const InterpNvRecord *>(kNvFlashBase);
    std::memcpy(&rec, src, sizeof(rec));
    return rec.isValid();
}

bool Stm32InterpHal::saveNvRecord(const InterpNvRecord &rec) {
    /* Strict safety guard: ONLY ever touch Page 61 (0x0801E800) */
    static_assert(kNvFlashPage == 61U, "NV storage must strictly reside on Page 61");
    static_assert(kNvFlashBase == 0x0801E800U, "NV base must strictly be 0x0801E800");

    InterpNvRecord copy = rec;
    copy.updateCrc();

    constexpr uint32_t kFlashKey1 = 0x45670123U;
    constexpr uint32_t kFlashKey2 = 0xCDEF89ABU;
    constexpr uint32_t kErrMask =
        FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR |
        FLASH_SR_SIZERR | FLASH_SR_PGSERR | FLASH_SR_MISERR | FLASH_SR_FASTERR |
        FLASH_SR_RDERR | FLASH_SR_OPTVERR;

    auto waitIdle = [&]() -> bool {
        uint32_t tries = 200000U;
        while (((FLASH->SR & FLASH_SR_BSY) != 0U) && (tries > 0U)) {
            tries--;
        }
        return (FLASH->SR & FLASH_SR_BSY) == 0U;
    };

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    TIM6->CR1 &= ~TIM_CR1_CEN;
    reapDmaOutput();
    TIM7->CR1 &= ~TIM_CR1_CEN;
    TIM7->DIER = 0U;
    DMA2_Channel1->CCR &= ~DMA_CCR_EN;

    bool ok = waitIdle();
    if (ok && ((FLASH->CR & FLASH_CR_LOCK) != 0U)) {
        FLASH->KEYR = kFlashKey1;
        FLASH->KEYR = kFlashKey2;
    }
    FLASH->SR = kErrMask | FLASH_SR_EOP;

    /* Erase Page 61 */
    if (ok) {
        FLASH->CR = (FLASH->CR & ~(FLASH_CR_PNB_Msk | FLASH_CR_PG)) |
                    FLASH_CR_PER | (kNvFlashPage << FLASH_CR_PNB_Pos);
        FLASH->CR |= FLASH_CR_STRT;
        __DSB();
        ok = waitIdle() && ((FLASH->SR & kErrMask) == 0U);
        FLASH->CR &= ~(FLASH_CR_PER | FLASH_CR_PNB_Msk);
        FLASH->SR = kErrMask | FLASH_SR_EOP;
    }

    /* Program 64-byte record as 8 double-words */
    const auto *dw_src = reinterpret_cast<const uint64_t *>(&copy);
    for (size_t i = 0U; ok && (i < (sizeof(copy) / 8U)); ++i) {
        const uint32_t addr = kNvFlashBase + static_cast<uint32_t>(i * 8U);
        const uint64_t dw = dw_src[i];
        FLASH->CR |= FLASH_CR_PG;
        *reinterpret_cast<volatile uint32_t *>(addr)      = static_cast<uint32_t>(dw & 0xFFFFFFFFULL);
        *reinterpret_cast<volatile uint32_t *>(addr + 4U) = static_cast<uint32_t>(dw >> 32U);
        __DSB();
        ok = waitIdle() && ((FLASH->SR & kErrMask) == 0U);
        FLASH->CR &= ~FLASH_CR_PG;
        FLASH->SR = kErrMask | FLASH_SR_EOP;
        if (ok && (*reinterpret_cast<volatile uint64_t *>(addr) != dw)) {
            ok = false;
        }
    }

    /* Flush Flash ICache/DCache */
    const uint32_t acr = FLASH->ACR;
    FLASH->ACR = acr & ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN);
    FLASH->ACR = (acr & ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN)) | FLASH_ACR_ICRST | FLASH_ACR_DCRST;
    FLASH->ACR = (acr & ~(FLASH_ACR_ICRST | FLASH_ACR_DCRST)) | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    __DSB();
    __ISB();
    FLASH->CR |= FLASH_CR_LOCK;

    if (output_enabled_ && (drive_mode_ == DriveMode::DacSymmetric)) {
        TIM7->SR = 0U;
        TIM7->CR1 |= TIM_CR1_CEN;
    }
    __HAL_TIM_ENABLE(&htim6_);
    if (primask == 0U) {
        __enable_irq();
    }
    return ok && (std::memcmp(reinterpret_cast<const void *>(kNvFlashBase), &copy, sizeof(copy)) == 0);
}

[[noreturn]] void Stm32InterpHal::rebootToBootloader() {
    setHeadPower(false);
    startAdc(false);
    startOutputTimer(false);

    /* Write Bootloader entry magic into TAMP->BKP0R */
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;
    PWR->CR1 |= PWR_CR1_DBP;
    while ((PWR->CR1 & PWR_CR1_DBP) == 0U) {}
    RCC->APB1ENR1 |= RCC_APB1ENR1_RTCAPBEN;
    (void)RCC->APB1ENR1;
    TAMP->BKP0R = kBkpBootMagic;
    __DSB();

    const uint32_t start = HAL_GetTick();
    while ((HAL_GetTick() - start) < 40U) {
        usb_cdc_poll();
    }
    NVIC_SystemReset();
    while (true) {}
}

void Stm32InterpHal::processAdcBlock(const uint32_t *buf, unsigned count) {
    if ((engine_ == nullptr) || (count == 0U)) {
        return;
    }
    if (out_mode_ == OutputMode::Analog1Vpp) {
        for (unsigned i = 0U; i < count; ++i) {
            const uint32_t w = buf[i];
            const int16_t raw_sin = static_cast<int16_t>(static_cast<int32_t>(w & 0xFFFFU) - 8192);
            const int16_t raw_cos = static_cast<int16_t>(static_cast<int32_t>(w >> 16U) - 8192);
            const bool feed_cal = (i == (count - 1U));
            engine_->onAdcSampleIsr(raw_sin, raw_cos, &Stm32InterpHal::cordicPhaseModulus,
                                    feed_cal, &dma_dac_[i]);
        }
        serviceAnalogDacOutput();
    } else {
        for (unsigned i = 0U; i < count; ++i) {
            const uint32_t w = buf[i];
            const int16_t raw_sin = static_cast<int16_t>(static_cast<int32_t>(w & 0xFFFFU) - 8192);
            const int16_t raw_cos = static_cast<int16_t>(static_cast<int32_t>(w >> 16U) - 8192);
            const bool feed_cal = (i == (count - 1U));
            engine_->onAdcSampleIsr(raw_sin, raw_cos, &Stm32InterpHal::cordicPhaseModulus,
                                    feed_cal, nullptr);
        }
        if (drive_mode_ == DriveMode::GpioPushPull) {
            serviceDmaOutput();
        } else {
            kickOutputTimerIfIdle();
        }
    }
}

void Stm32InterpHal::irqDmaAdc() {
    const uint32_t t0 = DWT->CYCCNT;
    const uint32_t isr = DMA1->ISR;
    if ((isr & DMA_ISR_HTIF1) != 0U) {
        DMA1->IFCR = DMA_IFCR_CHTIF1;
        processAdcBlock(&adc_cdr_[0], kAdcDmaHalfLen);
    }
    if ((isr & DMA_ISR_TCIF1) != 0U) {
        DMA1->IFCR = DMA_IFCR_CTCIF1;
        processAdcBlock(&adc_cdr_[kAdcHalfWords], kAdcDmaHalfLen);
    }
    if ((isr & DMA_ISR_TEIF1) != 0U) {
        DMA1->IFCR = DMA_IFCR_CTEIF1;
    }
    if ((ADC1->ISR & ADC_ISR_OVR) != 0U) {
        ADC1->ISR = ADC_ISR_OVR;
    }
    if ((ADC2->ISR & ADC_ISR_OVR) != 0U) {
        ADC2->ISR = ADC_ISR_OVR;
    }
    const uint32_t dt = DWT->CYCCNT - t0;
    isr_last_cyc_ = dt;
    if (dt > isr_max_cyc_) {
        isr_max_cyc_ = dt;
    }
}

void Stm32InterpHal::irqTim7() {
    if ((TIM7->SR & TIM_SR_UIF) != 0U) {
        TIM7->SR = 0U;
        if (engine_ != nullptr) {
            bool a = false, b = false, z = false;
            engine_->onTim7TickIsr(a, b, z);
            writeJ3Abz(a, b, z);
            if (drive_mode_ == DriveMode::GpioPushPull) {
                __DSB();
                const uint32_t idr = GPIOA->IDR;
                engine_->observeOutputAbIsr((idr & PIN_J3_A) != 0U, (idr & PIN_J3_B) != 0U);
            } else {
                engine_->observeOutputAbIsr(a, b);
            }
            if (engine_->synthesizer().isIdle()) {
                TIM7->CR1 &= ~TIM_CR1_CEN;  /* Park TIM7 cleanly so next edge wakes immediately */
            }
        }
    }
}

void Stm32InterpHal::irqTim4() {
    const uint32_t sr = TIM4->SR;
    if ((sr & (TIM_SR_CC4IF | TIM_SR_CC4OF)) == 0U) {
        return;
    }
    (void)TIM4->CCR4;  /* Clears CC4IF */
    TIM4->SR = static_cast<uint32_t>(~TIM_SR_CC4OF);
    j2_z_count_++;
}

void Stm32InterpHal::irqExti0() {
    if ((EXTI->PR1 & PIN_J1_Z) != 0U) {
        EXTI->PR1 = PIN_J1_Z;
        if (engine_ != nullptr) {
            engine_->onJ1ZeroIsr();
            if (drive_mode_ == DriveMode::DacSymmetric) {
                kickOutputTimerIfIdle();
            }
        }
    }
}

void Stm32InterpHal::onAdcHalfCplt(ADC_HandleTypeDef *hadc) {
    if (hadc == &hadc1_) {
        processAdcBlock(&adc_cdr_[0], kAdcDmaHalfLen);
    }
}

void Stm32InterpHal::onAdcFullCplt(ADC_HandleTypeDef *hadc) {
    if (hadc == &hadc1_) {
        processAdcBlock(&adc_cdr_[kAdcHalfWords], kAdcDmaHalfLen);
    }
}

void Stm32InterpHal::onAdcError(ADC_HandleTypeDef *hadc) {
    if ((hadc == &hadc1_) || (hadc == &hadc2_)) {
        __HAL_ADC_CLEAR_FLAG(hadc, ADC_FLAG_OVR);
    }
}

}  // namespace grating::interp1000

extern "C" {

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc) {
    grating::interp1000::Stm32InterpHal::instance().onAdcHalfCplt(hadc);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
    grating::interp1000::Stm32InterpHal::instance().onAdcFullCplt(hadc);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc) {
    grating::interp1000::Stm32InterpHal::instance().onAdcError(hadc);
}

}  // extern "C"
