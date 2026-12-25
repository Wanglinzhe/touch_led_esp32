#include "stm32_board_hal.hpp"

#include <cstring>
#include <new>

#include "hilbert_phase.hpp"
#include "lower_board_app.hpp"
#include "usb_cdc.h"

namespace grating::lower {

Stm32BoardHal &Stm32BoardHal::instance() {
    alignas(Stm32BoardHal) static unsigned char s_storage[sizeof(Stm32BoardHal)];
    static Stm32BoardHal *const s_instance = new (s_storage) Stm32BoardHal();
    return *s_instance;
}

uint16_t Stm32BoardHal::applyBoardDacTrim(uint16_t code) {
#if defined(BOARD_J3_AUTO_ZERO_COMP) && (BOARD_J3_AUTO_ZERO_COMP != 0)
    int32_t v = static_cast<int32_t>(code) + BOARD_J3_DAC_ZERO_OFFSET_COUNTS;
    if (v < 0) { v = 0; }
    if (v > 4095) { v = 4095; }
    return static_cast<uint16_t>(v);
#else
    return code;
#endif
}

[[noreturn]] void Stm32BoardHal::enterSafeFaultState() {
    __disable_irq();
    HAL_GPIO_WritePin(PIN_PWR_J1_PORT, PIN_PWR_J1_EN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_PWR_J2_PORT, PIN_PWR_J2_EN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_PWR_J3_PORT, PIN_PWR_J3_EN, GPIO_PIN_RESET);
    setUartPortEnabled(true, false);
    setUartPortEnabled(false, false);
    HAL_GPIO_WritePin(PIN_J3_Z_PORT, PIN_J3_Z, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_J3_P_PORT, PIN_J3_P, GPIO_PIN_SET);
    HAL_GPIO_WritePin(PIN_J3_Q_PORT, PIN_J3_Q, GPIO_PIN_SET);
    HAL_GPIO_WritePin(PIN_HOST_DRDY_PORT, PIN_HOST_DRDY, GPIO_PIN_SET);
    while (true) {
        /* Halt safely (or reset via IWDG if ENABLE_IWDG=1). */
    }
}

/* ---------------------------------------------------------------------------
 * Initialization sequence
 * ------------------------------------------------------------------------ */

void Stm32BoardHal::initCorePeripherals() {
    HAL_Init();
    initClocksAndVref();
    initGpio();
    initTimers();
    initAnalog();
    initTtlCapture();
    initCordic();
    initRng();
}

void Stm32BoardHal::attachAndStartComm(LowerBoardApp &app) {
    app_ = &app;
    initComm();
    initWatchdog();
}

void Stm32BoardHal::initClocksAndVref() {
    RCC_OscInitTypeDef osc{};
    RCC_ClkInitTypeDef clk{};

    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM       = RCC_PLLM_DIV6; /* 24 MHz / 6 = 4 MHz PFD */
    osc.PLL.PLLN       = 85U;           /* 340 MHz VCO */
    osc.PLL.PLLP       = RCC_PLLP_DIV6; /* 56.67 MHz */
    osc.PLL.PLLQ       = RCC_PLLQ_DIV2;
    osc.PLL.PLLR       = RCC_PLLR_DIV2; /* 170 MHz SYSCLK */

    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        /* Automatic fallback to 16 MHz internal HSI -> 170 MHz PLL. */
        std::memset(&osc, 0, sizeof(osc));
        osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
        osc.HSIState            = RCC_HSI_ON;
        osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        osc.PLL.PLLState        = RCC_PLL_ON;
        osc.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
        osc.PLL.PLLM            = RCC_PLLM_DIV4; /* 16 MHz / 4 = 4 MHz PFD */
        osc.PLL.PLLN            = 85U;           /* 340 MHz VCO */
        osc.PLL.PLLP            = RCC_PLLP_DIV6;
        osc.PLL.PLLQ            = RCC_PLLQ_DIV2;
        osc.PLL.PLLR            = RCC_PLLR_DIV2; /* 170 MHz SYSCLK */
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

    /* Internal 2.500 V reference on VREF+ (C18=1uF + C19=100nF, VDDA=3.3V). */
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    HAL_SYSCFG_VREFBUF_VoltageScalingConfig(SYSCFG_VREFBUF_VOLTAGE_SCALE1);
    HAL_SYSCFG_VREFBUF_HighImpedanceConfig(SYSCFG_VREFBUF_HIGH_IMPEDANCE_DISABLE);
    if (HAL_SYSCFG_EnableVREFBUF() != HAL_OK) {
        enterSafeFaultState();
    }
}

void Stm32BoardHal::initGpio() {
    GPIO_InitTypeDef g{};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();

    /* Safe pre-loaded output states before driving pins */
    HAL_GPIO_WritePin(PIN_HOST_DRDY_PORT, PIN_HOST_DRDY, GPIO_PIN_SET);
    HAL_GPIO_WritePin(PIN_PWR_J1_PORT, PIN_PWR_J1_EN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_PWR_J2_PORT, PIN_PWR_J2_EN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_PWR_J3_PORT, PIN_PWR_J3_EN, GPIO_PIN_RESET);
    setUartPortEnabled(true, false);
    setUartPortEnabled(false, false);
    HAL_GPIO_WritePin(PIN_J3_Z_PORT, PIN_J3_Z, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_J3_P_PORT, PIN_J3_P, GPIO_PIN_SET);
    HAL_GPIO_WritePin(PIN_J3_Q_PORT, PIN_J3_Q, GPIO_PIN_SET);

    /* Analog inputs/outputs: ADC1/2 (PA0,1,6,7), DAC1 (PA4,5), 5V rail (PB1) */
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    g.Pin  = PIN_J1_SIN_P | PIN_J1_SIN_N | PIN_J1_COS_P | PIN_J1_COS_N |
             PIN_J3_DAC_SIN | PIN_J3_DAC_COS;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin  = PIN_RAIL_5V;
    HAL_GPIO_Init(GPIOB, &g);

    /* DRDY open-drain */
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_MEDIUM;
    g.Pin   = PIN_HOST_DRDY;
    HAL_GPIO_Init(PIN_HOST_DRDY_PORT, &g);

    /* Push-pull outputs: head 5V enables, J3 Z, J3 P/Q gates */
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pin  = PIN_PWR_J3_EN | PIN_J3_Z;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin  = PIN_PWR_J1_EN | PIN_PWR_J2_EN;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin  = PIN_J3_P | PIN_J3_Q;
    HAL_GPIO_Init(GPIOC, &g);

    /* Digital inputs: P/Q limits, overcurrent FLT, J2 mode DIP4 (PB2) */
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    g.Pin  = PIN_PWR_FLT;
    HAL_GPIO_Init(PIN_PWR_FLT_PORT, &g);
    g.Pull = GPIO_NOPULL;
    g.Pin  = PIN_J1_P | PIN_J1_Q | PIN_J2_P | PIN_J2_MODE;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin  = PIN_J2_Q;
    HAL_GPIO_Init(PIN_J2_Q_PORT, &g);

    /* J1 Z (PB0 EXTI0 rising-edge active-HIGH) from AM26LV32E Ch4 */
    g.Mode = GPIO_MODE_IT_RISING;
    g.Pull = GPIO_NOPULL;
    g.Pin  = PIN_J1_Z;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_NVIC_SetPriority(EXTI0_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);

    /* J2 Z (PB9 TIM4_CH4 AF2 falling-edge active-LOW) from AM26LV32E Ch3 */
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF2_TIM4;
    g.Pin       = PIN_J2_Z;
    HAL_GPIO_Init(GPIOB, &g);

    /* TIM2 quadrature encoder A (PA15 AF1) / B (PB3 AF1) */
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_NOPULL;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF1_TIM2;
    g.Pin       = PIN_J2_A;
    HAL_GPIO_Init(PIN_J2_A_PORT, &g);
    g.Pin       = PIN_J2_B;
    HAL_GPIO_Init(PIN_J2_B_PORT, &g);

    /* I2C2 slave (PA8 SDA, PA9 SCL, AF4) */
    g.Mode      = GPIO_MODE_AF_OD;
    g.Pull      = GPIO_NOPULL;
    g.Alternate = GPIO_AF4_I2C2;
    g.Pin       = PIN_HOST_I2C_SDA | PIN_HOST_I2C_SCL;
    HAL_GPIO_Init(PIN_HOST_I2C_PORT, &g);

    /* USART1 (PB6/PB7 -> J1) & USART3 (PB10/PB11 -> J2) start isolated (head power OFF) */
    setUartPortEnabled(true, false);
    setUartPortEnabled(false, false);
}

void Stm32BoardHal::initTimers() {
    TIM_Encoder_InitTypeDef enc{};
    TIM_MasterConfigTypeDef master{};

    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_TIM6_CLK_ENABLE();

    /* TIM2: 32-bit x4 quadrature encoder for J2 */
    htim2_.Instance               = TIM2;
    htim2_.Init.Prescaler         = 0U;
    htim2_.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2_.Init.Period            = 0xFFFFFFFFU;
    htim2_.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    enc.EncoderMode               = TIM_ENCODERMODE_TI12;
    enc.IC1Polarity               = TIM_ICPOLARITY_RISING;
    enc.IC1Selection              = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler              = TIM_ICPSC_DIV1;
    enc.IC1Filter                 = 4U;
    enc.IC2Polarity               = TIM_ICPOLARITY_RISING;
    enc.IC2Selection              = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Prescaler              = TIM_ICPSC_DIV1;
    enc.IC2Filter                 = 4U;
    if (HAL_TIM_Encoder_Init(&htim2_, &enc) != HAL_OK) {
        enterSafeFaultState();
    }

    /* TIM6: 1 MHz tick -> TRGO every (RATE_DIV + 1) us */
    htim6_.Instance         = TIM6;
    htim6_.Init.Prescaler   = 169U;
    htim6_.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6_.Init.Period      = LowerBoardApp::kRateDivDefault;
    if (HAL_TIM_Base_Init(&htim6_) != HAL_OK) {
        enterSafeFaultState();
    }
    master.MasterOutputTrigger = TIM_TRGO_UPDATE;
    master.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim6_, &master) != HAL_OK) {
        enterSafeFaultState();
    }

    /* TIM4_CH4 (PB9 AF2): hardware falling-edge capture for active-LOW J2 TTL Z pulses.
     * At 170 MHz (5.88 ns/tick), IC4F=1 (2-cycle filter ~11.8 ns) latches every KS20-N
     * pulse >= 15 ns in silicon with zero CPU/IRQ-latency dependence. */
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
    HAL_NVIC_SetPriority(TIM4_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);
}

void Stm32BoardHal::initAnalog() {
    ADC_ChannelConfTypeDef ch{};
    ADC_InjectionConfTypeDef inj{};
    ADC_MultiModeTypeDef multi{};
    DAC_ChannelConfTypeDef dch{};

    __HAL_RCC_ADC12_CLK_ENABLE();
    __HAL_RCC_DAC1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_DMAMUX1_CLK_ENABLE();

    /* DMA1 Ch1: dual ADC CDR -> circular buffer */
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
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

    /* ADC1 (master): 42.5 MHz sync clock, 2-rank single-ended scan, 4x oversampling (14-bit 0..16380), TIM6 TRGO */
    hadc1_.Instance                             = ADC1;
    hadc1_.Init.ClockPrescaler                  = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1_.Init.Resolution                      = ADC_RESOLUTION_12B;
    hadc1_.Init.DataAlign                       = ADC_DATAALIGN_RIGHT;
    hadc1_.Init.ScanConvMode                    = ADC_SCAN_ENABLE;
    hadc1_.Init.EOCSelection                    = ADC_EOC_SINGLE_CONV;
    hadc1_.Init.ContinuousConvMode              = DISABLE;
    hadc1_.Init.NbrOfConversion                 = 2U;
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

    /*
     * Simultaneous 2-rank single-ended scan for raw 4-leg 1Vpp visibility:
     *   Rank 1: ADC1_IN1 (PA0 = SIN+) & ADC2_IN3 (PA6 = COS+)
     *   Rank 2: ADC1_IN2 (PA1 = SIN-) & ADC2_IN4 (PA7 = COS-)
     */
    ch.SamplingTime = ADC_SAMPLETIME_12CYCLES_5;
    ch.SingleDiff   = ADC_SINGLE_ENDED;
    ch.OffsetNumber = ADC_OFFSET_NONE;

    ch.Channel = ADC_CHANNEL_1;
    ch.Rank    = ADC_REGULAR_RANK_1;
    if (HAL_ADC_ConfigChannel(&hadc1_, &ch) != HAL_OK) {
        enterSafeFaultState();
    }
    ch.Channel = ADC_CHANNEL_2;
    ch.Rank    = ADC_REGULAR_RANK_2;
    if (HAL_ADC_ConfigChannel(&hadc1_, &ch) != HAL_OK) {
        enterSafeFaultState();
    }

    ch.Channel = ADC_CHANNEL_3;
    ch.Rank    = ADC_REGULAR_RANK_1;
    if (HAL_ADC_ConfigChannel(&hadc2_, &ch) != HAL_OK) {
        enterSafeFaultState();
    }
    ch.Channel = ADC_CHANNEL_4;
    ch.Rank    = ADC_REGULAR_RANK_2;
    if (HAL_ADC_ConfigChannel(&hadc2_, &ch) != HAL_OK) {
        enterSafeFaultState();
    }

    /* ADC1 Injected IN12 (PB1, 12-bit single-ended) for 5V supply monitor */
    inj.InjectedChannel       = ADC_CHANNEL_12;
    inj.InjectedRank          = ADC_INJECTED_RANK_1;
    inj.InjectedSamplingTime  = ADC_SAMPLETIME_92CYCLES_5;
    inj.InjectedSingleDiff    = ADC_SINGLE_ENDED;
    inj.InjectedNbrOfConversion = 1U;
    inj.ExternalTrigInjecConv = ADC_INJECTED_SOFTWARE_START;
    if (HAL_ADCEx_InjectedConfigChannel(&hadc1_, &inj) != HAL_OK) {
        enterSafeFaultState();
    }

    /* Calibrate single-ended mode on BOTH ADC1 and ADC2 (prevents ~36 mV ADC2 offset) */
    (void)HAL_ADCEx_Calibration_Start(&hadc1_, ADC_SINGLE_ENDED);
    (void)HAL_ADCEx_Calibration_Start(&hadc2_, ADC_SINGLE_ENDED);

    (void)HAL_ADC_Start(&hadc2_);
    (void)HAL_ADCEx_MultiModeStart_DMA(&hadc1_, adc_cdr_, kAdcHalfWords * 2U);

    /* DAC1 dual CH1/CH2 (PA4/PA5) parked at 0V diff mid-scale */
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
    writeDac(BOARD_J3_DAC_MID_CODE, BOARD_J3_DAC_MID_CODE);
}

void Stm32BoardHal::initComm() {
    __HAL_RCC_I2C2_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();

    /* Note: I2C2 slave TX uses interrupt-driven HAL_I2C_Slave_Seq_Transmit_IT
     * instead of DMA to avoid HAL DMA BUSY/lockup when a master ends a read
     * early with NACK+STOP (e.g. shorter read than kReadPad). */

    /* I2C2 slave 0x42 (400 kHz timing for 170 MHz PCLK1) */
    hi2c2_.Instance              = I2C2;
    hi2c2_.Init.Timing           = 0x10B07DBCU;
    hi2c2_.Init.OwnAddress1      = static_cast<uint32_t>(LOWER_I2C_ADDR) << 1;
    hi2c2_.Init.AddressingMode   = I2C_ADDRESSINGMODE_7BIT;
    hi2c2_.Init.DualAddressMode  = I2C_DUALADDRESS_DISABLE;
    hi2c2_.Init.GeneralCallMode  = I2C_GENERALCALL_DISABLE;
    hi2c2_.Init.NoStretchMode    = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c2_) != HAL_OK) {
        enterSafeFaultState();
    }
    /* Analog + 2-cycle digital glitch filter (~12 ns) improves HY2.0 cable EMI immunity */
    (void)HAL_I2CEx_ConfigAnalogFilter(&hi2c2_, I2C_ANALOGFILTER_ENABLE);
    (void)HAL_I2CEx_ConfigDigitalFilter(&hi2c2_, 2U);
    HAL_NVIC_SetPriority(I2C2_EV_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(I2C2_EV_IRQn);
    HAL_NVIC_SetPriority(I2C2_ER_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(I2C2_ER_IRQn);
    enableI2cSlaveListen();

    /* USART1 (J1) & USART3 (J2) */
    huart1_.Instance                    = USART1;
    huart1_.Init.BaudRate               = uart_baud_;
    huart1_.Init.WordLength             = UART_WORDLENGTH_8B;
    huart1_.Init.StopBits               = UART_STOPBITS_1;
    huart1_.Init.Parity                 = UART_PARITY_NONE;
    huart1_.Init.Mode                   = UART_MODE_TX_RX;
    huart1_.Init.HwFlowCtl              = UART_HWCONTROL_NONE;
    huart1_.Init.OverSampling           = UART_OVERSAMPLING_16;
    huart1_.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_SWAP_INIT;
    huart1_.AdvancedInit.Swap           = uart_swap_ ? UART_ADVFEATURE_SWAP_ENABLE
                                                     : UART_ADVFEATURE_SWAP_DISABLE;
    if (HAL_UART_Init(&huart1_) != HAL_OK) {
        enterSafeFaultState();
    }
    HAL_NVIC_SetPriority(USART1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    enableUartRxIrq(USART1);

    huart3_.Instance     = USART3;
    huart3_.Init         = huart1_.Init;
    huart3_.AdvancedInit = huart1_.AdvancedInit;
    if (HAL_UART_Init(&huart3_) != HAL_OK) {
        enterSafeFaultState();
    }
    HAL_NVIC_SetPriority(USART3_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    enableUartRxIrq(USART3);

    uart_ready_ = true;

    /* Keep USART1/USART3 isolated while J1/J2 head power is OFF to prevent back-powering */
    setUartPortEnabled(true, (last_head_pwr_ & LOWER_HEAD_PWR_J1) != 0U);
    setUartPortEnabled(false, (last_head_pwr_ & LOWER_HEAD_PWR_J2) != 0U);

    initUsb();
}

void Stm32BoardHal::initUsb() {
    /* Ensure internal HSI48 (48 MHz) is running for both RNG and USB 2.0 FS */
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

    /* Enable CRS auto-trim synced to USB SOF frames */
    RCC->APB1ENR1 |= RCC_APB1ENR1_CRSEN;
    (void)RCC->APB1ENR1;
    CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;

    usb_cdc_init();
}

void Stm32BoardHal::initTtlCapture() {
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_DMAMUX1_CLK_ENABLE();

    /* DMA1 Ch3: TIM3_CH1 -> GPIOA->IDR (captures PA15 = J2_A) */
    hdma_ttl_a_.Instance                 = DMA1_Channel3;
    hdma_ttl_a_.Init.Request             = DMA_REQUEST_TIM3_CH1;
    hdma_ttl_a_.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_ttl_a_.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_ttl_a_.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_ttl_a_.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_ttl_a_.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    hdma_ttl_a_.Init.Mode                = DMA_NORMAL;
    hdma_ttl_a_.Init.Priority            = DMA_PRIORITY_MEDIUM;
    (void)HAL_DMA_Init(&hdma_ttl_a_);

    /* DMA1 Ch4: TIM3_CH2 -> GPIOB->IDR (captures PB3 = J2_B & PB9 = J2_Z) */
    hdma_ttl_b_.Instance                 = DMA1_Channel4;
    hdma_ttl_b_.Init.Request             = DMA_REQUEST_TIM3_CH2;
    hdma_ttl_b_.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_ttl_b_.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_ttl_b_.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_ttl_b_.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_ttl_b_.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    hdma_ttl_b_.Init.Mode                = DMA_NORMAL;
    hdma_ttl_b_.Init.Priority            = DMA_PRIORITY_MEDIUM;
    (void)HAL_DMA_Init(&hdma_ttl_b_);

    TIM3->CR1   = 0U;
    TIM3->DIER  = 0U;
    TIM3->CCMR1 = 0U;
    TIM3->CCER  = 0U;
}

bool Stm32BoardHal::pollTtlWaveCapture(uint32_t now_ms, bool ttl_active,
                                       uint32_t edge_rate_hz, int32_t vel_edges_s,
                                       HilbertPhaseEstimator &hilbert,
                                       lower_ttl_wave_t &out_wave) {
    if (!ttl_active) {
        if (ttl_cap_busy_) {
            TIM3->CR1  = 0U;
            TIM3->DIER = 0U;
            (void)HAL_DMA_Abort(&hdma_ttl_a_);
            (void)HAL_DMA_Abort(&hdma_ttl_b_);
            ttl_cap_busy_ = false;
        }
        return false;
    }

    if (ttl_cap_busy_) {
        const uint32_t rem_a = DMA1_Channel3->CNDTR;
        const uint32_t rem_b = DMA1_Channel4->CNDTR;
        if ((rem_a != 0U) || (rem_b != 0U)) {
            if ((now_ms - ttl_cap_start_ms_) < 150U) {
                return false;
            }
            /* Safety abort on timeout (e.g. DMA stalled) */
            TIM3->CR1  = 0U;
            TIM3->DIER = 0U;
            (void)HAL_DMA_Abort(&hdma_ttl_a_);
            (void)HAL_DMA_Abort(&hdma_ttl_b_);
            ttl_cap_busy_    = false;
            ttl_cap_next_ms_ = now_ms + 20U;
            return false;
        }

        /* Capture complete: stop TIM3 & process 256 samples */
        TIM3->CR1  = 0U;
        TIM3->DIER = 0U;
        (void)HAL_DMA_Abort(&hdma_ttl_a_);
        (void)HAL_DMA_Abort(&hdma_ttl_b_);
        ttl_cap_busy_    = false;
        ttl_cap_next_ms_ = now_ms + 20U;

        std::memset(&out_wave, 0, sizeof(out_wave));
        out_wave.sample_rate_hz = ttl_cap_fs_hz_;
        out_wave.vel_edges_s    = vel_edges_s;
        out_wave.sample_count   = static_cast<uint8_t>(LOWER_TTL_WAVE_SAMPLES);

        uint8_t flags = 0U;
        uint32_t trans_a = 0U;
        uint32_t trans_b = 0U;
        bool z_seen = false;
        /* U7 Ch2 (J2_B=PB3) & Ch3 (J2_Z=PB9) are inverted on PCB: 0 = active high. */
        for (size_t i = 0U; i < kTtlCapLen; ++i) {
            const bool a_hi = (ttl_cap_a_[i] & PIN_J2_A) != 0U;
            const bool b_hi = (ttl_cap_b_[i] & PIN_J2_B) == 0U;
            const bool z_hi = (ttl_cap_b_[i] & PIN_J2_Z) == 0U;
            if (z_hi) { z_seen = true; }
            if (i > 0U) {
                const bool pa_hi = (ttl_cap_a_[i - 1U] & PIN_J2_A) != 0U;
                const bool pb_hi = (ttl_cap_b_[i - 1U] & PIN_J2_B) == 0U;
                if (a_hi != pa_hi) { trans_a++; }
                if (b_hi != pb_hi) { trans_b++; }
            }
        }
        if ((GPIOA->IDR & PIN_J2_A) != 0U) { flags |= LOWER_TTL_WAVE_A_LEVEL; }
        if ((GPIOB->IDR & PIN_J2_B) == 0U) { flags |= LOWER_TTL_WAVE_B_LEVEL; }
        if ((GPIOB->IDR & PIN_J2_Z) == 0U) { flags |= LOWER_TTL_WAVE_Z_LEVEL; }
        if (z_seen)                        { flags |= LOWER_TTL_WAVE_Z_SEEN; }
        if (trans_a >= 2U)                 { flags |= LOWER_TTL_WAVE_A_ACTIVE; }
        if (trans_b >= 2U)                 { flags |= LOWER_TTL_WAVE_B_ACTIVE; }

        /* Trigger on first A rising edge in [1..127]; fall back to B rising edge when only B toggles */
        size_t trig_idx = 0U;
        bool triggered = false;
        for (size_t i = 1U; i <= kTtlCapLen - LOWER_TTL_WAVE_SAMPLES; ++i) {
            const bool prev_a = (ttl_cap_a_[i - 1U] & PIN_J2_A) != 0U;
            const bool curr_a = (ttl_cap_a_[i] & PIN_J2_A) != 0U;
            if (!prev_a && curr_a) {
                trig_idx = i;
                triggered = true;
                break;
            }
        }
        if (!triggered && (trans_b >= 2U)) {
            for (size_t i = 1U; i <= kTtlCapLen - LOWER_TTL_WAVE_SAMPLES; ++i) {
                const bool prev_b = (ttl_cap_b_[i - 1U] & PIN_J2_B) == 0U;
                const bool curr_b = (ttl_cap_b_[i] & PIN_J2_B) == 0U;
                if (!prev_b && curr_b) {
                    trig_idx = i;
                    triggered = true;
                    break;
                }
            }
        }
        if (triggered) {
            flags |= LOWER_TTL_WAVE_TRIGGERED;
        }

        for (size_t i = 0U; i < LOWER_TTL_WAVE_SAMPLES; ++i) {
            const size_t idx = trig_idx + i;
            if ((ttl_cap_a_[idx] & PIN_J2_A) != 0U) {
                out_wave.a_bits[i >> 3] |= static_cast<uint8_t>(1U << (i & 7U));
            }
            if ((ttl_cap_b_[idx] & PIN_J2_B) == 0U) {
                out_wave.b_bits[i >> 3] |= static_cast<uint8_t>(1U << (i & 7U));
            }
            if ((ttl_cap_b_[idx] & PIN_J2_Z) == 0U) {
                out_wave.z_bits[i >> 3] |= static_cast<uint8_t>(1U << (i & 7U));
            }
        }

        /* Exact integer full-period duty cycle (prefers rising edges, falls back to falling edges) */
        auto calcFullPeriodDuty = [&](bool is_ch_a) -> uint16_t {
            size_t first_rise = 0U, last_rise = 0U;
            size_t first_fall = 0U, last_fall = 0U;
            uint32_t rise_cnt = 0U, fall_cnt = 0U;
            for (size_t i = 1U; i < kTtlCapLen; ++i) {
                const bool prev = is_ch_a ? ((ttl_cap_a_[i - 1U] & PIN_J2_A) != 0U)
                                          : ((ttl_cap_b_[i - 1U] & PIN_J2_B) == 0U);
                const bool curr = is_ch_a ? ((ttl_cap_a_[i] & PIN_J2_A) != 0U)
                                          : ((ttl_cap_b_[i] & PIN_J2_B) == 0U);
                if (!prev && curr) {
                    if (rise_cnt == 0U) { first_rise = i; }
                    last_rise = i;
                    rise_cnt++;
                } else if (prev && !curr) {
                    if (fall_cnt == 0U) { first_fall = i; }
                    last_fall = i;
                    fall_cnt++;
                }
            }
            size_t start_idx = 0U, end_idx = 0U;
            if ((rise_cnt >= 2U) && (last_rise > first_rise)) {
                start_idx = first_rise;
                end_idx = last_rise;
            } else if ((fall_cnt >= 2U) && (last_fall > first_fall)) {
                start_idx = first_fall;
                end_idx = last_fall;
            } else {
                return LOWER_TV_INVALID;
            }
            const size_t span = end_idx - start_idx;
            size_t high_cnt = 0U;
            for (size_t i = start_idx; i < end_idx; ++i) {
                const bool hi = is_ch_a ? ((ttl_cap_a_[i] & PIN_J2_A) != 0U)
                                        : ((ttl_cap_b_[i] & PIN_J2_B) == 0U);
                if (hi) { high_cnt++; }
            }
            return static_cast<uint16_t>((high_cnt * 1000U + (span / 2U)) / span);
        };
        out_wave.duty_a_permille = calcFullPeriodDuty(true);
        out_wave.duty_b_permille = calcFullPeriodDuty(false);

        /* Strict TTL monotonicity, period steadiness & no-flat-tail gate before Hilbert FFT */
        static constexpr int8_t kQuadLut[16] = {
             0, -1, +1,  0,
            +1,  0,  0, -1,
            -1,  0,  0, +1,
             0, +1, -1,  0
        };
        uint32_t fwd_steps = 0U, rev_steps = 0U, err_steps = 0U;
        uint32_t rise_cnt = 0U;
        size_t first_rise = 0U, last_rise = 0U;
        size_t pmin = kTtlCapLen + 1U, pmax = 0U;
        uint8_t prev_st = static_cast<uint8_t>(
            (((ttl_cap_a_[0] & PIN_J2_A) != 0U) ? 2U : 0U) |
            (((ttl_cap_b_[0] & PIN_J2_B) == 0U) ? 1U : 0U));
        for (size_t i = 1U; i < kTtlCapLen; ++i) {
            const bool pa = (ttl_cap_a_[i - 1U] & PIN_J2_A) != 0U;
            const bool ca = (ttl_cap_a_[i] & PIN_J2_A) != 0U;
            const bool cb = (ttl_cap_b_[i] & PIN_J2_B) == 0U;
            if (!pa && ca) {
                if (rise_cnt == 0U) {
                    first_rise = i;
                } else {
                    const size_t per = i - last_rise;
                    if (per < pmin) { pmin = per; }
                    if (per > pmax) { pmax = per; }
                }
                last_rise = i;
                rise_cnt++;
            }
            const uint8_t st = static_cast<uint8_t>((ca ? 2U : 0U) | (cb ? 1U : 0U));
            if (st != prev_st) {
                if ((st ^ prev_st) == 3U) {
                    err_steps++;
                } else {
                    const int8_t d = kQuadLut[(prev_st << 2U) | st];
                    if (d > 0) { fwd_steps++; }
                    else if (d < 0) { rev_steps++; }
                }
                prev_st = st;
            }
        }
        const uint32_t trans_diff = (trans_a >= trans_b) ? (trans_a - trans_b) : (trans_b - trans_a);
        const bool mono_ok = (err_steps == 0U) &&
                             (((fwd_steps >= 8U) && (rev_steps == 0U)) ||
                              ((rev_steps >= 8U) && (fwd_steps == 0U)));
        const bool bal_ok = (trans_a >= 4U) && (trans_b >= 4U) && (trans_diff <= 2U);
        bool steady_ok = false;
        if (rise_cnt >= 3U) {
            steady_ok = (pmin >= 4U) && (pmax <= (2U * pmin + 2U)) &&
                        (first_rise <= (pmax + 2U)) &&
                        ((kTtlCapLen - 1U - last_rise) <= (pmax + 2U));
        } else if (rise_cnt == 2U) {
            const size_t p = last_rise - first_rise;
            steady_ok = (p >= 8U) && (p <= 128U) &&
                        (first_rise <= (p + 2U)) &&
                        ((kTtlCapLen - 1U - last_rise) <= (p + 2U));
        }
        const bool ttl_phase_clean = mono_ok && bal_ok && steady_ok;

        /* Compute signed A->B phase difference via discrete Hilbert transform (0.1 deg) */
        HilbertPhaseEstimator::Result hres{};
        if (ttl_phase_clean &&
            hilbert.estimateTtlSquare(ttl_cap_a_, PIN_J2_A, ttl_cap_b_, PIN_J2_B,
                                      true, kTtlCapLen, hres) &&
            hres.valid) {
            out_wave.phase_diff_ddeg = hres.signed_dph_ddeg;
            flags |= LOWER_TTL_WAVE_PHASE_VALID;
        }
        out_wave.flags = flags;
        return true;
    }

    if (static_cast<int32_t>(ttl_cap_next_ms_ - now_ms) > 500) {
        ttl_cap_next_ms_ = now_ms;
    }
    if (static_cast<int32_t>(now_ms - ttl_cap_next_ms_) < 0) {
        return false;
    }

    /* Adaptive capture rate targeting ~64 samples/cycle (~4.0 full cycles in 256 pts) */
    const uint32_t cyc_hz = edge_rate_hz / 4U;
    uint32_t target_fs = (cyc_hz > 0U) ? (cyc_hz * 64U) : 2500U;
    if (target_fs < 2500U)    { target_fs = 2500U; }
    if (target_fs > 4000000U) { target_fs = 4000000U; }

    /* Compute 170 MHz / (PSC+1) / (ARR+1) */
    constexpr uint32_t kTimClkHz = 170000000U;
    uint32_t div = (kTimClkHz + (target_fs / 2U)) / target_fs;
    if (div < 42U) { div = 42U; } /* cap at ~4.05 MHz */
    uint32_t psc = 0U;
    uint32_t arr = div - 1U;
    while (arr > 65535U) {
        psc++;
        arr = (div / (psc + 1U)) - 1U;
    }
    if (arr < 1U) { arr = 1U; }
    ttl_cap_fs_hz_ = kTimClkHz / ((psc + 1U) * (arr + 1U));

    /* Safe TIM3+DMA start order: clear DIER before EGR=UG so no spurious DMA request fires */
    TIM3->CR1  = 0U;
    TIM3->DIER = 0U;
    TIM3->PSC  = psc;
    TIM3->ARR  = arr;
    TIM3->CCR1 = 1U;
    TIM3->CCR2 = 1U;
    TIM3->CNT  = 0U;
    TIM3->EGR  = TIM_EGR_UG;
    TIM3->SR   = 0U;

    /* Check both DMA channels complete (and clear flags on abort) */
    (void)HAL_DMA_Start(&hdma_ttl_a_, reinterpret_cast<uint32_t>(&GPIOA->IDR),
                        reinterpret_cast<uint32_t>(ttl_cap_a_), kTtlCapLen);
    (void)HAL_DMA_Start(&hdma_ttl_b_, reinterpret_cast<uint32_t>(&GPIOB->IDR),
                        reinterpret_cast<uint32_t>(ttl_cap_b_), kTtlCapLen);

    TIM3->DIER = TIM_DIER_CC1DE | TIM_DIER_CC2DE;
    TIM3->CR1  = TIM_CR1_CEN;

    ttl_cap_busy_     = true;
    ttl_cap_start_ms_ = now_ms;
    return false;
}

void Stm32BoardHal::pollUsb() {
    usb_cdc_poll();
}

void Stm32BoardHal::initWatchdog() {
#if defined(ENABLE_IWDG) && (ENABLE_IWDG != 0)
    /* Freeze IWDG while halted under SWD debugger so breakpoints do not trigger resets */
    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;
    hiwdg_.Instance       = IWDG;
    hiwdg_.Init.Prescaler = IWDG_PRESCALER_32;
    hiwdg_.Init.Window    = 1000U;
    hiwdg_.Init.Reload    = 1000U;
    (void)HAL_IWDG_Init(&hiwdg_);
#endif
}

void Stm32BoardHal::initRng() {
    /* Enable internal HSI48 (default 48 MHz RNG clock source) and hardware TRNG */
    RCC->CRRCR |= RCC_CRRCR_HSI48ON;
    uint32_t wait = 50000U;
    while (((RCC->CRRCR & RCC_CRRCR_HSI48RDY) == 0U) && (wait > 0U)) {
        wait--;
    }
    if ((RCC->CRRCR & RCC_CRRCR_HSI48RDY) == 0U) {
        rng_ready_ = false;
        return;
    }
    __HAL_RCC_RNG_CLK_ENABLE();
    RNG->SR = 0U;
    RNG->CR = RNG_CR_RNGEN;
    rng_ready_ = true;
}

void Stm32BoardHal::initCordic() {
    __HAL_RCC_CORDIC_CLK_ENABLE();
    /*
     * Zero-overhead hardware CORDIC setup (STM32G431 RM0440 Section 17.4.3):
     *   FUNC      = PHASE (2): RES1 = atan2(y, x)/pi (Q1.31),
     *                          RES2 = sqrt(x^2 + y^2) (Q1.31)
     *   PRECISION = 6 cycles (24 iterations -> ~20-bit accuracy, ~35 ns @ 170 MHz)
     *   NRES      = 1 (two 32-bit reads: phase, modulus)
     *   NARGS     = 1 (two 32-bit writes: x = cos, y = sin)
     *   RESSIZE   = 0 (32-bit Q1.31), ARGSIZE = 0 (32-bit Q1.31)
     */
    CORDIC->CSR = CORDIC_CSR_FUNC_1
                | CORDIC_CSR_PRECISION_2 | CORDIC_CSR_PRECISION_1
                | CORDIC_CSR_NRES
                | CORDIC_CSR_NARGS;
}

/* ---------------------------------------------------------------------------
 * IBoardHal overrides
 * ------------------------------------------------------------------------ */

void Stm32BoardHal::setAcquisition(bool run, uint16_t rate_div) {
    __HAL_TIM_DISABLE(&htim6_);
    __HAL_TIM_SET_AUTORELOAD(&htim6_, rate_div);
    __HAL_TIM_SET_COUNTER(&htim6_, 0U);
    if (run) {
        __HAL_TIM_ENABLE(&htim6_);
    }
}

void Stm32BoardHal::setDrdy(bool asserted) {
    HAL_GPIO_WritePin(PIN_HOST_DRDY_PORT, PIN_HOST_DRDY,
                      asserted ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void Stm32BoardHal::writeDac(uint16_t dac_sin, uint16_t dac_cos) {
    (void)HAL_DACEx_DualSetValue(&hdac1_, DAC_ALIGN_12B_R,
                                 applyBoardDacTrim(dac_sin),
                                 applyBoardDacTrim(dac_cos));
}

void Stm32BoardHal::setHeadPower(uint8_t mask) {
    const bool was_j1 = (last_head_pwr_ & LOWER_HEAD_PWR_J1) != 0U;
    const bool now_j1 = (mask & LOWER_HEAD_PWR_J1) != 0U;
    const bool was_j2 = (last_head_pwr_ & LOWER_HEAD_PWR_J2) != 0U;
    const bool now_j2 = (mask & LOWER_HEAD_PWR_J2) != 0U;
    last_head_pwr_ = mask;

    /* Sequence UART isolation BEFORE cutting head power to prevent ESD back-powering */
    if (!now_j1) {
        setUartPortEnabled(true, false);
    }
    if (!now_j2) {
        setUartPortEnabled(false, false);
    }
    if (!was_j2 && now_j2) {
        j2_z_blank_until_ms_ = HAL_GetTick() + 20U;
        TIM4->SR = 0U;
    }

    HAL_GPIO_WritePin(PIN_PWR_J1_PORT, PIN_PWR_J1_EN,
                      now_j1 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_PWR_J2_PORT, PIN_PWR_J2_EN,
                      now_j2 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_PWR_J3_PORT, PIN_PWR_J3_EN,
                      (mask & LOWER_HEAD_PWR_J3) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* Restore UART AF drive only AFTER head 5V power is enabled */
    if (now_j1 && !was_j1) {
        setUartPortEnabled(true, true);
    }
    if (now_j2 && !was_j2) {
        setUartPortEnabled(false, true);
    }
}

void Stm32BoardHal::setJ3Limits(bool p_triggered, bool q_triggered) {
    /* Open-collector active-high: gate LOW -> N-MOS OFF -> pull-up HIGH. */
    HAL_GPIO_WritePin(PIN_J3_P_PORT, PIN_J3_P, p_triggered ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(PIN_J3_Q_PORT, PIN_J3_Q, q_triggered ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void Stm32BoardHal::setJ3Zero(bool asserted) {
    HAL_GPIO_WritePin(PIN_J3_Z_PORT, PIN_J3_Z, asserted ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Stm32BoardHal::applyEncoderCtrl(uint8_t enc_ctrl, bool clear_cnt) {
    const bool enable = (enc_ctrl & LOWER_ENC_CTRL_ENABLE) != 0U;
    const bool invert = (enc_ctrl & LOWER_ENC_CTRL_INVERT) != 0U;

    __HAL_TIM_DISABLE(&htim2_);
    if (invert) {
        SET_BIT(htim2_.Instance->CCER, TIM_CCER_CC1P);
    } else {
        CLEAR_BIT(htim2_.Instance->CCER, TIM_CCER_CC1P);
    }
    if (clear_cnt) {
        __HAL_TIM_SET_COUNTER(&htim2_, 0U);
    }
    if (enable) {
        __HAL_TIM_ENABLE(&htim2_);
    }
}

void Stm32BoardHal::setUartPortEnabled(bool port_j1, bool enable) {
    USART_TypeDef *const u   = port_j1 ? USART1 : USART3;
    GPIO_TypeDef *const port = port_j1 ? PIN_J1_UART_PORT : PIN_J2_UART_PORT;
    const uint16_t tx_pin    = port_j1 ? PIN_J1_UART_TX : PIN_J2_UART_TX;
    const uint16_t rx_pin    = port_j1 ? PIN_J1_UART_RX : PIN_J2_UART_RX;
    const uint32_t af        = port_j1 ? GPIO_AF7_USART1 : GPIO_AF7_USART3;
    volatile size_t &tx_idx  = port_j1 ? u1_tx_idx_ : u3_tx_idx_;
    volatile size_t &tx_rem  = port_j1 ? u1_tx_rem_ : u3_tx_rem_;
    GPIO_InitTypeDef g{};

    if (!enable) {
        u->CR1 &= ~(USART_CR1_RXNEIE | USART_CR1_TXEIE | USART_CR1_UE);
        tx_idx = 0U;
        tx_rem = 0U;

        /* TX: high-Z input with weak pull-down (eliminates 3.3V / 100R back-power) */
        g.Pin   = tx_pin;
        g.Mode  = GPIO_MODE_INPUT;
        g.Pull  = GPIO_PULLDOWN;
        g.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(port, &g);

        /* RX: open-drain LOW sinks external 10k pull-up (R50) to 0V */
        HAL_GPIO_WritePin(port, rx_pin, GPIO_PIN_RESET);
        g.Pin   = rx_pin;
        g.Mode  = GPIO_MODE_OUTPUT_OD;
        g.Pull  = GPIO_NOPULL;
        g.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(port, &g);
        return;
    }

    g.Pin       = tx_pin | rx_pin;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = af;
    HAL_GPIO_Init(port, &g);
    if (uart_ready_) {
        enableUartRxIrq(u);
    }
}

void Stm32BoardHal::enableUartRxIrq(USART_TypeDef *u) {
    /* Enable 8-byte hardware RX/TX FIFOs (173 us RX headroom @ 460800 bps). */
    u->CR1 &= ~USART_CR1_UE;
    u->CR1 |= USART_CR1_FIFOEN;
    u->CR1 |= USART_CR1_UE;
    u->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    u->RQR = USART_RQR_RXFRQ;
    u->CR1 |= USART_CR1_RXNEIE;
}

void Stm32BoardHal::handleUartIrq(USART_TypeDef *u, bool port_j1, const uint8_t *tx_buf,
                                  volatile size_t &tx_idx, volatile size_t &tx_rem) {
    const uint32_t isr = u->ISR;
    if ((isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) != 0U) {
        u->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    }

    while ((u->ISR & USART_ISR_RXNE) != 0U) {
        const uint8_t b = static_cast<uint8_t>(u->RDR & 0xFFU);
        if (app_ != nullptr) {
            app_->onStcRxByte(port_j1, b);
        }
    }

    if ((u->CR1 & USART_CR1_TXEIE) != 0U) {
        while ((tx_rem > 0U) && ((u->ISR & USART_ISR_TXE) != 0U)) {
            u->TDR = tx_buf[tx_idx++];
            tx_rem--;
        }
        if (tx_rem == 0U) {
            u->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

void Stm32BoardHal::reconfigOneUart(UART_HandleTypeDef &huart, volatile size_t &tx_idx,
                                    volatile size_t &tx_rem, uint32_t baudrate, bool swap_txrx) {
    USART_TypeDef *const u = huart.Instance;
    u->CR1 &= ~(USART_CR1_RXNEIE | USART_CR1_TXEIE);
    tx_idx = 0U;
    tx_rem = 0U;
    huart.Init.BaudRate               = baudrate;
    huart.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_SWAP_INIT;
    huart.AdvancedInit.Swap           = swap_txrx ? UART_ADVFEATURE_SWAP_ENABLE
                                                  : UART_ADVFEATURE_SWAP_DISABLE;
    (void)HAL_UART_Init(&huart);
    enableUartRxIrq(u);
}

void Stm32BoardHal::applySerialConfig(uint32_t baudrate, bool swap_txrx) {
    if ((baudrate == uart_baud_) && (swap_txrx == uart_swap_)) {
        return;
    }
    uart_baud_ = baudrate;
    uart_swap_ = swap_txrx;
    if (uart_ready_) {
        reconfigOneUart(huart1_, u1_tx_idx_, u1_tx_rem_, baudrate, swap_txrx);
        reconfigOneUart(huart3_, u3_tx_idx_, u3_tx_rem_, baudrate, swap_txrx);
        setUartPortEnabled(true, (last_head_pwr_ & LOWER_HEAD_PWR_J1) != 0U);
        setUartPortEnabled(false, (last_head_pwr_ & LOWER_HEAD_PWR_J2) != 0U);
    }
}

void Stm32BoardHal::uartSend(bool port_j1, const uint8_t *data, size_t len) {
    if ((data == nullptr) || (len == 0U)) {
        return;
    }
    const uint8_t pwr_bit = port_j1 ? LOWER_HEAD_PWR_J1 : LOWER_HEAD_PWR_J2;
    if ((last_head_pwr_ & pwr_bit) == 0U) {
        return;
    }
    USART_TypeDef *const u = port_j1 ? USART1 : USART3;
    uint8_t *const tx_buf = port_j1 ? u1_tx_buf_ : u3_tx_buf_;
    volatile size_t &tx_idx = port_j1 ? u1_tx_idx_ : u3_tx_idx_;
    volatile size_t &tx_rem = port_j1 ? u1_tx_rem_ : u3_tx_rem_;

    if (len <= kUartTxBufLen) {
        if (tx_rem != 0U) {
            return; /* Previous non-blocking transfer still draining */
        }
        std::memcpy(tx_buf, data, len);
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        tx_idx = 0U;
        tx_rem = len;
        u->CR1 |= USART_CR1_TXEIE;
        if (primask == 0U) {
            __enable_irq();
        }
        return;
    }
    UART_HandleTypeDef &huart = port_j1 ? huart1_ : huart3_;
    (void)HAL_UART_Transmit(&huart, const_cast<uint8_t *>(data),
                            static_cast<uint16_t>(len), 5U);
}

void Stm32BoardHal::cordicPhaseModulus(int16_t cos_val, int16_t sin_val,
                                       int32_t &phase_q31, uint16_t &radius_counts) {
    if ((cos_val == 0) && (sin_val == 0)) {
        phase_q31     = 0;
        radius_counts = 0U;
        return;
    }
    /*
     * Map signed int16 (-32768..+32767) into Q1.31 [-0.5, +0.5) via unsigned
     * shift (no UB). Max modulus sqrt(0.5^2 + 0.5^2) = 0.7071 < 1.0, so the
     * hardware CORDIC never saturates even for out-of-range inputs.
     */
    CORDIC->WDATA = static_cast<uint32_t>(static_cast<int32_t>(cos_val)) << 15U;
    CORDIC->WDATA = static_cast<uint32_t>(static_cast<int32_t>(sin_val)) << 15U;
    /* Zero-overhead mode: AHB stalls ~6 cycles until RRDY, then returns RES1 & RES2. */
    phase_q31     = static_cast<int32_t>(CORDIC->RDATA);
    radius_counts = static_cast<uint16_t>(CORDIC->RDATA >> 15U);
}

uint32_t Stm32BoardHal::nextSessionSalt() {
    uint32_t hw_rand = 0U;
    if (rng_ready_) {
        if ((RNG->SR & (RNG_SR_CECS | RNG_SR_SECS)) != 0U) {
            RNG->CR &= ~RNG_CR_RNGEN;
            RNG->SR = 0U;
            RNG->CR |= RNG_CR_RNGEN;
        }
        uint32_t tries = 64U;
        while (((RNG->SR & RNG_SR_DRDY) == 0U) && (tries > 0U)) {
            tries--;
        }
        if ((RNG->SR & RNG_SR_DRDY) != 0U) {
            hw_rand = RNG->DR;
        }
    }

    const volatile uint32_t *const uid = reinterpret_cast<const volatile uint32_t *>(UID_BASE);
    uint32_t x = hw_rand ^ uid[0] ^ uid[1] ^ uid[2];
    x ^= HAL_GetTick();
    x ^= SysTick->VAL;
    x ^= __HAL_TIM_GET_COUNTER(&htim2_);
    x ^= adc_cdr_[0];
    x ^= (++salt_seq_ * 0x9E3779B9U);
    x ^= (x >> 16U);
    x *= 0x85EBCA6BU;
    x ^= (x >> 13U);
    x *= 0xC2B2AE35U;
    x ^= (x >> 16U);
    return (x == 0U) ? 0xA55A1234U : x;
}

/* ---------------------------------------------------------------------------
 * Main-loop helpers
 * ------------------------------------------------------------------------ */

uint8_t Stm32BoardHal::sampleIoStatus() const {
    uint8_t st = 0U;
    if (HAL_GPIO_ReadPin(PIN_J1_P_PORT, PIN_J1_P) == GPIO_PIN_SET) { st |= LOWER_IO_J1_P; }
    if (HAL_GPIO_ReadPin(PIN_J1_Q_PORT, PIN_J1_Q) == GPIO_PIN_SET) { st |= LOWER_IO_J1_Q; }
    if (HAL_GPIO_ReadPin(PIN_J2_P_PORT, PIN_J2_P) == GPIO_PIN_SET) { st |= LOWER_IO_J2_P; }
    if (HAL_GPIO_ReadPin(PIN_J2_Q_PORT, PIN_J2_Q) == GPIO_PIN_SET) { st |= LOWER_IO_J2_Q; }
    if (HAL_GPIO_ReadPin(PIN_PWR_FLT_PORT, PIN_PWR_FLT) == GPIO_PIN_RESET) { st |= LOWER_IO_PWR_FAULT; }
    if (HAL_GPIO_ReadPin(PIN_J2_MODE_PORT, PIN_J2_MODE) == GPIO_PIN_SET) { st |= LOWER_IO_J2_TTL_MODE; }
    return st;
}

void Stm32BoardHal::readTtlAndZeroPins(bool &ttl_a, bool &ttl_b, bool &j1_z, bool &j2_z) const {
    const uint32_t idr_a = GPIOA->IDR;
    const uint32_t idr_b = GPIOB->IDR;
    /* U7 Ch2 (PB3) & Ch3 (PB9) are inverted relative to J1_Z (PB0). */
    ttl_a = (idr_a & PIN_J2_A) != 0U;
    ttl_b = (idr_b & PIN_J2_B) == 0U;
    j1_z  = (idr_b & PIN_J1_Z) != 0U;
    j2_z  = (idr_b & PIN_J2_Z) == 0U;
}

Stm32BoardHal::TtlZeroDiagSnapshot Stm32BoardHal::ttlZeroDiagSnapshot() const {
    TtlZeroDiagSnapshot s{};
    const uint32_t idr_a = GPIOA->IDR;
    const uint32_t idr_b = GPIOB->IDR;
    s.tim4_fall_cnt = j2_z_tim4_fall_cnt_;
    s.tim4_ccr4     = j2_z_tim4_last_ccr4_;
    s.head_pwr       = last_head_pwr_;
    s.pb9_raw        = ((idr_b & PIN_J2_Z) != 0U) ? 1U : 0U;
    s.pa15_raw       = ((idr_a & PIN_J2_A) != 0U) ? 1U : 0U;
    s.pb3_raw        = ((idr_b & PIN_J2_B) != 0U) ? 1U : 0U;
    s.pb0_raw        = ((idr_b & PIN_J1_Z) != 0U) ? 1U : 0U;
    return s;
}

int32_t Stm32BoardHal::readTtlEncoderCount() const {
    return static_cast<int32_t>(__HAL_TIM_GET_COUNTER(&htim2_));
}

bool Stm32BoardHal::sample5vRail14Bit(int32_t &out_code14) {
    int32_t sum = 0;
    for (unsigned i = 0; i < 4U; ++i) {
        (void)HAL_ADCEx_InjectedStart(&hadc1_);
        if (HAL_ADCEx_InjectedPollForConversion(&hadc1_, 2U) != HAL_OK) {
            return false;
        }
        sum += static_cast<int32_t>(HAL_ADCEx_InjectedGetValue(&hadc1_, ADC_INJECTED_RANK_1));
    }
    out_code14 = sum;
    return true;
}

uint32_t Stm32BoardHal::nowMs() const { return HAL_GetTick(); }

void Stm32BoardHal::feedWatchdog() {
#if defined(ENABLE_IWDG) && (ENABLE_IWDG != 0)
    (void)HAL_IWDG_Refresh(&hiwdg_);
#endif
}

void Stm32BoardHal::sleepUntilEvent() {
    __WFI();
}

/* ---------------------------------------------------------------------------
 * Interrupt & HAL callback dispatchers
 * ------------------------------------------------------------------------ */

void Stm32BoardHal::irqDmaAdc()   { HAL_DMA_IRQHandler(&hdma_adc1_); }
void Stm32BoardHal::irqDmaI2cTx() {
    if (hdma_i2c2_tx_.Instance != nullptr) {
        HAL_DMA_IRQHandler(&hdma_i2c2_tx_);
    }
}
void Stm32BoardHal::enableI2cSlaveListen() {
    I2C_TypeDef *const i2c = hi2c2_.Instance;
    i2c->ICR = I2C_ICR_ADDRCF | I2C_ICR_NACKCF | I2C_ICR_STOPCF |
               I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
    i2c->ISR |= I2C_ISR_TXE;
    i2c_rx_idx_ = 0U;
    i2c_tx_ptr_ = nullptr;
    i2c_tx_rem_ = 0U;
    i2c->CR1 = (i2c->CR1 & ~(I2C_CR1_TXIE | I2C_CR1_RXIE | I2C_CR1_TCIE)) |
               I2C_CR1_PE | I2C_CR1_ADDRIE | I2C_CR1_STOPIE |
               I2C_CR1_NACKIE | I2C_CR1_ERRIE;
}

void Stm32BoardHal::pollI2cWatchdog(uint32_t now_ms) {
    I2C_TypeDef *const i2c = hi2c2_.Instance;
    if ((i2c == nullptr) || ((i2c->ISR & I2C_ISR_BUSY) == 0U)) {
        i2c_busy_since_ms_ = 0U;
        return;
    }
    if (i2c_busy_since_ms_ == 0U) {
        i2c_busy_since_ms_ = now_ms;
        return;
    }
    if ((now_ms - i2c_busy_since_ms_) < 100U) {
        return;
    }
    /* Software reset I2C2 peripheral (PE=0 for >=3 APB cycles) to release any stuck bus */
    __disable_irq();
    i2c->CR1 &= ~I2C_CR1_PE;
    __NOP(); __NOP(); __NOP(); __NOP();
    __NOP(); __NOP(); __NOP(); __NOP();
    enableI2cSlaveListen();
    if (app_ != nullptr) {
        app_->onI2cAbort();
    }
    i2c_busy_since_ms_ = 0U;
    i2c_recover_cnt_++;
    __enable_irq();
}

void Stm32BoardHal::irqI2cEv() {
    I2C_TypeDef *const i2c = hi2c2_.Instance;
    const uint32_t isr = i2c->ISR;

    /* 1. Drain RXDR before STOPF (commit) or Repeated-START ADDR (prepareRead). */
    if ((isr & I2C_ISR_RXNE) != 0U) {
        const uint8_t b = static_cast<uint8_t>(i2c->RXDR);
        if (app_ != nullptr) {
            app_->onI2cRxByte(i2c_rx_idx_++, b);
        }
        return;
    }

    /* 2. Master NACK at end of slave read: stop TX and flush preloaded TXDR. */
    if ((isr & I2C_ISR_NACKF) != 0U) {
        i2c->ICR = I2C_ICR_NACKCF;
        i2c->CR1 &= ~I2C_CR1_TXIE;
        i2c->ISR |= I2C_ISR_TXE;
        i2c_tx_ptr_ = nullptr;
        i2c_tx_rem_ = 0U;
    }

    /* 3. STOP condition: commit previous transaction before any back-to-back ADDR. */
    if ((isr & I2C_ISR_STOPF) != 0U) {
        i2c->ICR = I2C_ICR_STOPCF;
        i2c->CR1 = (i2c->CR1 & ~(I2C_CR1_TXIE | I2C_CR1_RXIE)) |
                   (I2C_CR1_ADDRIE | I2C_CR1_STOPIE | I2C_CR1_NACKIE | I2C_CR1_ERRIE);
        i2c->ISR |= I2C_ISR_TXE;
        i2c_tx_ptr_ = nullptr;
        i2c_tx_rem_ = 0U;
        if (app_ != nullptr) {
            app_->onI2cCommit();
        }
        return;
    }

    /* 4. Address match (START or Repeated START).
     *    ADDRCF is ONLY ever cleared here after arming DIR-matched IRQ! */
    if ((isr & I2C_ISR_ADDR) != 0U) {
        if ((isr & I2C_ISR_DIR) == 0U) {
            /* Master WRITE -> Slave RX */
            i2c_rx_idx_ = 0U;
            i2c_tx_ptr_ = nullptr;
            i2c_tx_rem_ = 0U;
            i2c->CR1 = (i2c->CR1 & ~I2C_CR1_TXIE) | I2C_CR1_RXIE;
        } else {
            /* Master READ -> Slave TX */
            i2c->ISR |= I2C_ISR_TXE;
            const uint8_t *tx_data = nullptr;
            const size_t tx_len = (app_ != nullptr) ? app_->prepareI2cRead(tx_data) : 0U;
            i2c_tx_ptr_ = tx_data;
            i2c_tx_rem_ = tx_len;
            i2c->CR1 = (i2c->CR1 & ~I2C_CR1_RXIE) | I2C_CR1_TXIE;
        }
        i2c->ICR = I2C_ICR_ADDRCF;
        return;
    }

    /* 5. Slave TX ready: write next byte (or 0x00 pad so SCL never stalls). */
    if (((isr & I2C_ISR_TXIS) != 0U) && ((i2c->CR1 & I2C_CR1_TXIE) != 0U)) {
        if ((i2c_tx_ptr_ != nullptr) && (i2c_tx_rem_ > 0U)) {
            i2c->TXDR = *i2c_tx_ptr_++;
            i2c_tx_rem_--;
        } else {
            i2c->TXDR = 0x00U;
        }
    }
}

void Stm32BoardHal::irqI2cEr() {
    I2C_TypeDef *const i2c = hi2c2_.Instance;
    i2c->ICR = I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF |
               I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_ADDRCF;
    i2c->ISR |= I2C_ISR_TXE;
    i2c->CR1 = (i2c->CR1 & ~(I2C_CR1_TXIE | I2C_CR1_RXIE)) |
               (I2C_CR1_ADDRIE | I2C_CR1_STOPIE | I2C_CR1_NACKIE | I2C_CR1_ERRIE);
    i2c_rx_idx_ = 0U;
    i2c_tx_ptr_ = nullptr;
    i2c_tx_rem_ = 0U;
    if (app_ != nullptr) {
        app_->onI2cAbort();
    }
}
void Stm32BoardHal::irqUsart1() {
    handleUartIrq(USART1, true, u1_tx_buf_, u1_tx_idx_, u1_tx_rem_);
}
void Stm32BoardHal::irqUsart3() {
    handleUartIrq(USART3, false, u3_tx_buf_, u3_tx_idx_, u3_tx_rem_);
}

void Stm32BoardHal::irqTim4() {
    const uint32_t sr = TIM4->SR;
    if ((sr & (TIM_SR_CC4IF | TIM_SR_CC4OF)) == 0U) {
        return;
    }
    j2_z_tim4_last_ccr4_ = static_cast<uint16_t>(TIM4->CCR4); /* Clears CC4IF */
    TIM4->SR = static_cast<uint32_t>(~TIM_SR_CC4OF);
    j2_z_tim4_fall_cnt_++;
    if ((app_ == nullptr) || ((last_head_pwr_ & LOWER_HEAD_PWR_J2) == 0U)) {
        return;
    }
    if (static_cast<int32_t>(HAL_GetTick() - j2_z_blank_until_ms_) < 0) {
        return;
    }
    const int32_t cnt = static_cast<int32_t>(TIM2->CNT);
    if ((app_->encCtrl() & LOWER_ENC_CTRL_Z_CLEAR) != 0U) {
        TIM2->CNT = 0U;
    }
    app_->onJ2Zero(cnt, true);
}

void Stm32BoardHal::processAdcBlock(const uint32_t *buf, unsigned count) {
    if ((app_ == nullptr) || (count == 0U)) {
        return;
    }
    uint32_t sum_sin_p = 0U;
    uint32_t sum_sin_n = 0U;
    uint32_t sum_cos_p = 0U;
    uint32_t sum_cos_n = 0U;

    for (unsigned i = 0; i < count; ++i) {
        const uint32_t w_pos = buf[i * 2U];
        const uint32_t w_neg = buf[i * 2U + 1U];
        const uint16_t sin_p = static_cast<uint16_t>(w_pos & 0xFFFFU);
        const uint16_t cos_p = static_cast<uint16_t>(w_pos >> 16);
        const uint16_t sin_n = static_cast<uint16_t>(w_neg & 0xFFFFU);
        const uint16_t cos_n = static_cast<uint16_t>(w_neg >> 16);

        sum_sin_p += sin_p;
        sum_sin_n += sin_n;
        sum_cos_p += cos_p;
        sum_cos_n += cos_n;

        const int32_t sd = static_cast<int32_t>(sin_p) - static_cast<int32_t>(sin_n);
        const int32_t cd = static_cast<int32_t>(cos_p) - static_cast<int32_t>(cos_n);
        const int16_t raw_sin = static_cast<int16_t>((sd >= 0) ? ((sd + 1) / 2) : ((sd - 1) / 2));
        const int16_t raw_cos = static_cast<int16_t>((cd >= 0) ? ((cd + 1) / 2) : ((cd - 1) / 2));
        const int32_t enc_cnt = static_cast<int32_t>(TIM2->CNT);
        app_->onAdcSample(raw_sin, raw_cos, enc_cnt);
    }

    const uint32_t half = count / 2U;
    const uint16_t mp = static_cast<uint16_t>((sum_sin_p + half) / count);
    const uint16_t mn = static_cast<uint16_t>((sum_sin_n + half) / count);
    const uint16_t cp = static_cast<uint16_t>((sum_cos_p + half) / count);
    const uint16_t cn = static_cast<uint16_t>((sum_cos_n + half) / count);
    const int32_t msd = static_cast<int32_t>(mp) - static_cast<int32_t>(mn);
    const int32_t mcd = static_cast<int32_t>(cp) - static_cast<int32_t>(cn);

    raw_1vpp_snap_.sin_p   = mp;
    raw_1vpp_snap_.sin_n   = mn;
    raw_1vpp_snap_.cos_p   = cp;
    raw_1vpp_snap_.cos_n   = cn;
    raw_1vpp_snap_.raw_sin = static_cast<int16_t>((msd >= 0) ? ((msd + 1) / 2) : ((msd - 1) / 2));
    raw_1vpp_snap_.raw_cos = static_cast<int16_t>((mcd >= 0) ? ((mcd + 1) / 2) : ((mcd - 1) / 2));
    raw_1vpp_snap_.seq++;
    app_->onTtlPinSample(HAL_GetTick(),
                         (GPIOA->IDR & PIN_J2_A) != 0U,
                         (GPIOB->IDR & PIN_J2_B) == 0U);
}

void Stm32BoardHal::onAdcHalfCplt(ADC_HandleTypeDef *hadc) {
    if (hadc == &hadc1_) {
        processAdcBlock(&adc_cdr_[0], kAdcDmaHalfLen);
    }
}

void Stm32BoardHal::onAdcFullCplt(ADC_HandleTypeDef *hadc) {
    if (hadc == &hadc1_) {
        processAdcBlock(&adc_cdr_[kAdcHalfWords], kAdcDmaHalfLen);
    }
}

void Stm32BoardHal::onAdcError(ADC_HandleTypeDef *hadc) {
    if ((hadc == &hadc1_) || (hadc == &hadc2_)) {
        if (app_ != nullptr) {
            app_->setAdcFault(true);
        }
        __HAL_ADC_CLEAR_FLAG(hadc, ADC_FLAG_OVR);
    }
}

void Stm32BoardHal::onGpioExti(uint16_t pin) {
    if (app_ == nullptr) {
        return;
    }
    if (pin == PIN_J1_Z) {
        /* PB0 is configured GPIO_MODE_IT_RISING (active-HIGH): latch unconditionally. */
        app_->onJ1Zero(true);
    }
}

void Stm32BoardHal::onUartRxCplt(UART_HandleTypeDef *) {
    /* Handled lock-free in handleUartIrq(). */
}

void Stm32BoardHal::onUartError(UART_HandleTypeDef *) {
    /* Handled lock-free in handleUartIrq(). */
}

void Stm32BoardHal::onI2cAddr(I2C_HandleTypeDef *hi2c, uint8_t direction) {
    if ((hi2c != &hi2c2_) || (app_ == nullptr)) {
        return;
    }
    HAL_StatusTypeDef st = HAL_OK;
    if (direction == I2C_DIRECTION_TRANSMIT) {
        i2c_rx_idx_ = 0U;
        st = HAL_I2C_Slave_Seq_Receive_IT(hi2c, &i2c_rx_byte_, 1U, I2C_FIRST_FRAME);
    } else {
        const uint8_t *tx_data = nullptr;
        const size_t tx_len = app_->prepareI2cRead(tx_data);
        st = HAL_I2C_Slave_Seq_Transmit_IT(hi2c, const_cast<uint8_t *>(tx_data),
                                           static_cast<uint16_t>(tx_len), I2C_LAST_FRAME);
    }
    if (st != HAL_OK) {
        __HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_ADDR | I2C_FLAG_AF | I2C_FLAG_BERR |
                                   I2C_FLAG_ARLO | I2C_FLAG_OVR);
        hi2c->Instance->ISR |= I2C_ISR_TXE;
        hi2c->State = HAL_I2C_STATE_READY;
        (void)HAL_I2C_EnableListen_IT(hi2c);
    }
}

void Stm32BoardHal::onI2cSlaveRxCplt(I2C_HandleTypeDef *hi2c) {
    if ((hi2c != &hi2c2_) || (app_ == nullptr)) {
        return;
    }
    app_->onI2cRxByte(i2c_rx_idx_++, i2c_rx_byte_);
    (void)HAL_I2C_Slave_Seq_Receive_IT(hi2c, &i2c_rx_byte_, 1U, I2C_NEXT_FRAME);
}

void Stm32BoardHal::onI2cListenCplt(I2C_HandleTypeDef *hi2c) {
    if (hi2c == &hi2c2_) {
        if (app_ != nullptr) {
            app_->onI2cCommit();
        }
        (void)HAL_I2C_EnableListen_IT(hi2c);
    }
}

void Stm32BoardHal::onI2cError(I2C_HandleTypeDef *hi2c) {
    if (hi2c == &hi2c2_) {
        const uint32_t err = HAL_I2C_GetError(hi2c);
        if ((err & HAL_I2C_ERROR_AF) != 0U) {
            __HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_AF);
        } else {
            __HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_BERR | I2C_FLAG_ARLO | I2C_FLAG_OVR);
            i2c_rx_idx_ = 0U;
            if (app_ != nullptr) {
                app_->onI2cAbort();
            }
        }
        hi2c->Instance->ISR |= I2C_ISR_TXE;
        if (__HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_ADDR) != RESET) {
            __HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_ADDR);
        }
        (void)HAL_I2C_EnableListen_IT(hi2c);
    }
}

}  // namespace grating::lower

/* ---------------------------------------------------------------------------
 * extern "C" bridges from ST HAL weak callbacks -> Stm32BoardHal singleton
 * ------------------------------------------------------------------------ */
extern "C" {

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc) {
    grating::lower::Stm32BoardHal::instance().onAdcHalfCplt(hadc);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
    grating::lower::Stm32BoardHal::instance().onAdcFullCplt(hadc);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc) {
    grating::lower::Stm32BoardHal::instance().onAdcError(hadc);
}

void HAL_GPIO_EXTI_Callback(uint16_t pin) {
    grating::lower::Stm32BoardHal::instance().onGpioExti(pin);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    grating::lower::Stm32BoardHal::instance().onUartRxCplt(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    grating::lower::Stm32BoardHal::instance().onUartError(huart);
}

void HAL_I2C_AddrCallback(I2C_HandleTypeDef *hi2c, uint8_t direction, uint16_t addr_match) {
    (void)addr_match;
    grating::lower::Stm32BoardHal::instance().onI2cAddr(hi2c, direction);
}

void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *hi2c) {
    grating::lower::Stm32BoardHal::instance().onI2cSlaveRxCplt(hi2c);
}

void HAL_I2C_ListenCpltCallback(I2C_HandleTypeDef *hi2c) {
    grating::lower::Stm32BoardHal::instance().onI2cListenCplt(hi2c);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
    grating::lower::Stm32BoardHal::instance().onI2cError(hi2c);
}

}  // extern "C"
