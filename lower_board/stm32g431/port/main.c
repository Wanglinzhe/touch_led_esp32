/*
 * STM32G431CBT6 HAL port for the v6 lower board (3x DB15).
 *
 * All protocol, FIFO, Heydemann calibration, STC32 host and power-rail logic
 * lives in app/lower_fw.c (unit-tested on PC). This file wires the G431
 * peripherals to lower_fw_t.
 */
#include "board_pins.h"
#include "lower_fw.h"

#include <string.h>

/* Peripheral handles (referenced by stm32g4xx_it.c) */
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
DMA_HandleTypeDef hdma_adc1;
COMP_HandleTypeDef hcomp4;
DAC_HandleTypeDef hdac1;
I2C_HandleTypeDef hi2c2;
DMA_HandleTypeDef hdma_i2c2_tx;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;

/* DMA buffer for dual ADC CDR (low 16b = ADC1 SIN, high 16b = ADC2 COS). */
#define ADC_DMA_HALF_LEN 16U
static uint32_t s_adc_cdr[ADC_DMA_HALF_LEN * 2U];

/* Single-byte RX buffers for I2C2 slave writes and USART1/USART3 STC32 RX. */
static uint8_t s_i2c_rx_byte;
static unsigned s_i2c_rx_index;
static uint8_t s_u1_rx_byte;
static uint8_t s_u3_rx_byte;

static lower_fw_t s_fw;
static const lower_power_policy_t s_pwr_policy = LOWER_POWER_POLICY_DEFAULT;

/* ---------------------------------------------------------------------------
 * Hooks from lower_fw_t -> STM32G431 hardware
 * ------------------------------------------------------------------------ */

static void hw_apply_acquisition(void *ctx, bool run, uint16_t rate_div)
{
    (void)ctx;
    __HAL_TIM_DISABLE(&htim6);
    __HAL_TIM_SET_AUTORELOAD(&htim6, rate_div);
    __HAL_TIM_SET_COUNTER(&htim6, 0);
    if (run)
    {
        __HAL_TIM_ENABLE(&htim6);
    }
}

static void hw_set_drdy(void *ctx, bool asserted)
{
    (void)ctx;
    HAL_GPIO_WritePin(PIN_HOST_DRDY_PORT, PIN_HOST_DRDY,
                      asserted ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void hw_write_dac(void *ctx, uint16_t dac_sin, uint16_t dac_cos)
{
    (void)ctx;
    (void)HAL_DACEx_DualSetValue(&hdac1, DAC_ALIGN_12B_R, dac_sin, dac_cos);
}

static void hw_set_head_pwr(void *ctx, uint8_t mask)
{
    (void)ctx;
    HAL_GPIO_WritePin(PIN_PWR_J1_PORT, PIN_PWR_J1_EN,
                      (mask & LOWER_HEAD_PWR_J1) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_PWR_J2_PORT, PIN_PWR_J2_EN,
                      (mask & LOWER_HEAD_PWR_J2) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_PWR_J3_PORT, PIN_PWR_J3_EN,
                      (mask & LOWER_HEAD_PWR_J3) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void hw_set_j3_pq(void *ctx, bool p_triggered, bool q_triggered)
{
    (void)ctx;
    /* Open-collector active-high: gate LOW turns N-MOS OFF -> external pull-up pulls HIGH. */
    HAL_GPIO_WritePin(PIN_J3_P_PORT, PIN_J3_P, p_triggered ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(PIN_J3_Q_PORT, PIN_J3_Q, q_triggered ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void hw_set_j3_z(void *ctx, bool asserted)
{
    (void)ctx;
    HAL_GPIO_WritePin(PIN_J3_Z_PORT, PIN_J3_Z, asserted ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void hw_apply_enc_ctrl(void *ctx, uint8_t enc_ctrl, bool clear_cnt)
{
    (void)ctx;
    if (clear_cnt)
    {
        __HAL_TIM_SET_COUNTER(&htim2, 0);
    }
    if ((enc_ctrl & LOWER_ENC_CTRL_ENABLE) != 0U)
    {
        __HAL_TIM_ENABLE(&htim2);
    }
    else
    {
        __HAL_TIM_DISABLE(&htim2);
    }
}

static void hw_uart_send(void *ctx, bool port_j1, const uint8_t *data, size_t len)
{
    UART_HandleTypeDef *huart = port_j1 ? &huart1 : &huart3;
    (void)ctx;
    /* Short 16-24 byte STC frames at 460800 bps (~0.4 ms) sent blocking from main loop. */
    (void)HAL_UART_Transmit(huart, (uint8_t *)data, (uint16_t)len, 5U);
}

static uint8_t hw_sample_io_status(void)
{
    uint8_t st = 0;
    if (HAL_GPIO_ReadPin(PIN_J1_P_PORT, PIN_J1_P) == GPIO_PIN_SET) { st |= LOWER_IO_J1_P; }
    if (HAL_GPIO_ReadPin(PIN_J1_Q_PORT, PIN_J1_Q) == GPIO_PIN_SET) { st |= LOWER_IO_J1_Q; }
    if (HAL_GPIO_ReadPin(PIN_J2_P_PORT, PIN_J2_P) == GPIO_PIN_SET) { st |= LOWER_IO_J2_P; }
    if (HAL_GPIO_ReadPin(PIN_J2_Q_PORT, PIN_J2_Q) == GPIO_PIN_SET) { st |= LOWER_IO_J2_Q; }
    if (HAL_GPIO_ReadPin(PIN_PWR_FLT_PORT, PIN_PWR_FLT) == GPIO_PIN_RESET) { st |= LOWER_IO_PWR_FAULT; }
    if (HAL_GPIO_ReadPin(PIN_J2_MODE_PORT, PIN_J2_MODE) == GPIO_PIN_SET) { st |= LOWER_IO_J2_TTL_MODE; }
    return st;
}

/* ---------------------------------------------------------------------------
 * HAL callbacks (all at NVIC preemption priority 2 so they never preempt each other)
 * ------------------------------------------------------------------------ */

static void process_adc_block(const uint32_t *buf, unsigned count)
{
    const int32_t enc_cnt = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
    for (unsigned i = 0; i < count; ++i)
    {
        const uint32_t cdr = buf[i];
        const int16_t raw_sin = (int16_t)((int32_t)(cdr & 0xFFFFU) - 8192);
        const int16_t raw_cos = (int16_t)((int32_t)(cdr >> 16) - 8192);
        lower_fw_push_adc(&s_fw, raw_sin, raw_cos, enc_cnt);
    }
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1)
    {
        process_adc_block(&s_adc_cdr[0], ADC_DMA_HALF_LEN);
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1)
    {
        process_adc_block(&s_adc_cdr[ADC_DMA_HALF_LEN], ADC_DMA_HALF_LEN);
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin == PIN_J1_Z)
    {
        const bool level = HAL_GPIO_ReadPin(PIN_J1_Z_PORT, PIN_J1_Z) == GPIO_PIN_SET;
        lower_fw_on_j1_zero(&s_fw, level);
    }
    else if (pin == PIN_J2_Z)
    {
        const bool level = HAL_GPIO_ReadPin(PIN_J2_Z_PORT, PIN_J2_Z) == GPIO_PIN_SET;
        const int32_t cnt = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
        if (level && ((s_fw.enc_ctrl & LOWER_ENC_CTRL_Z_CLEAR) != 0U))
        {
            __HAL_TIM_SET_COUNTER(&htim2, 0);
        }
        lower_fw_on_j2_zero(&s_fw, cnt, level);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        lower_fw_stc_rx_byte(&s_fw, true, s_u1_rx_byte);
        (void)HAL_UART_Receive_IT(&huart1, &s_u1_rx_byte, 1U);
    }
    else if (huart == &huart3)
    {
        lower_fw_stc_rx_byte(&s_fw, false, s_u3_rx_byte);
        (void)HAL_UART_Receive_IT(&huart3, &s_u3_rx_byte, 1U);
    }
}

void HAL_I2C_AddrCallback(I2C_HandleTypeDef *hi2c, uint8_t direction, uint16_t addr_match)
{
    (void)addr_match;
    if (hi2c != &hi2c2)
    {
        return;
    }
    if (direction == I2C_DIRECTION_TRANSMIT)
    {
        s_i2c_rx_index = 0;
        (void)HAL_I2C_Slave_Seq_Receive_IT(hi2c, &s_i2c_rx_byte, 1U, I2C_FIRST_FRAME);
    }
    else
    {
        const uint8_t *tx_data = NULL;
        const size_t tx_len = lower_fw_i2c_prepare_read(&s_fw, &tx_data);
        (void)HAL_I2C_Slave_Seq_Transmit_DMA(hi2c, (uint8_t *)tx_data, (uint16_t)tx_len,
                                             I2C_LAST_FRAME);
    }
}

void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c != &hi2c2)
    {
        return;
    }
    lower_fw_i2c_rx_byte(&s_fw, s_i2c_rx_index++, s_i2c_rx_byte);
    (void)HAL_I2C_Slave_Seq_Receive_IT(hi2c, &s_i2c_rx_byte, 1U, I2C_NEXT_FRAME);
}

void HAL_I2C_ListenCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &hi2c2)
    {
        lower_fw_i2c_commit(&s_fw);
        (void)HAL_I2C_EnableListen_IT(hi2c);
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &hi2c2)
    {
        (void)HAL_I2C_EnableListen_IT(hi2c);
    }
}

/* ---------------------------------------------------------------------------
 * Peripheral initialization (170 MHz from HSI16, VREFBUF 2.5 V)
 * ------------------------------------------------------------------------ */

static void system_clock_config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM = RCC_PLLM_DIV4;   /* 4 MHz */
    osc.PLL.PLLN = 85U;             /* 340 MHz VCO */
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = RCC_PLLQ_DIV2;
    osc.PLL.PLLR = RCC_PLLR_DIV2;   /* 170 MHz SYSCLK */
    (void)HAL_RCC_OscConfig(&osc);

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    (void)HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4);

    /* Internal 2.5 V reference on VREF+ pin (requires VDDA >= 2.8 V). */
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    HAL_SYSCFG_VREFBUF_VoltageScalingConfig(SYSCFG_VREFBUF_VOLTAGE_SCALE1);
    HAL_SYSCFG_VREFBUF_HighImpedanceConfig(SYSCFG_VREFBUF_HIGH_IMPEDANCE_DISABLE);
    (void)HAL_SYSCFG_EnableVREFBUF();
}

static void gpio_init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();

    /* Analog pins: ADC1/2, DAC1, COMP4, 5V rail */
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    g.Pin = PIN_J1_SIN_P | PIN_J1_SIN_N | PIN_J1_COS_P | PIN_J1_COS_N |
            PIN_J3_DAC_SIN | PIN_J3_DAC_COS;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = PIN_RAIL_5V;
    HAL_GPIO_Init(GPIOB, &g);

    /* DRDY open-drain, released high */
    HAL_GPIO_WritePin(PIN_HOST_DRDY_PORT, PIN_HOST_DRDY, GPIO_PIN_SET);
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_MEDIUM;
    g.Pin = PIN_HOST_DRDY;
    HAL_GPIO_Init(PIN_HOST_DRDY_PORT, &g);

    /* Push-pull outputs: 3x 5V power switches, J3 Z, J3 P/Q MOSFET gates, LED */
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pin = PIN_PWR_J3_EN | PIN_J3_Z;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = PIN_PWR_J1_EN | PIN_PWR_J2_EN;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = PIN_J3_P | PIN_J3_Q;
    HAL_GPIO_Init(GPIOC, &g);
    g.Pin = PIN_LED;
    HAL_GPIO_Init(PIN_LED_PORT, &g);

    /* Inputs: P/Q limits (external 4.7k pull-up), FLT (open-drain), J2 mode DIP */
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    g.Pin = PIN_PWR_FLT;
    HAL_GPIO_Init(PIN_PWR_FLT_PORT, &g);
    g.Pull = GPIO_NOPULL;
    g.Pin = PIN_J1_P | PIN_J1_Q | PIN_J2_P;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = PIN_J2_Q;
    HAL_GPIO_Init(PIN_J2_Q_PORT, &g);
    g.Pin = PIN_J2_MODE;
    HAL_GPIO_Init(PIN_J2_MODE_PORT, &g);

    /* J1 Z (PB0 EXTI0) & J2 Z (PB9 EXTI9_5) from AM26LV32E on both edges */
    g.Mode = GPIO_MODE_IT_RISING_FALLING;
    g.Pull = GPIO_NOPULL;
    g.Pin = PIN_J1_Z | PIN_J2_Z;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_NVIC_SetPriority(EXTI0_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

    /* TIM2 encoder A (PA15 AF1) / B (PB3 AF1) */
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF1_TIM2;
    g.Pin = PIN_J2_A;
    HAL_GPIO_Init(PIN_J2_A_PORT, &g);
    g.Pin = PIN_J2_B;
    HAL_GPIO_Init(PIN_J2_B_PORT, &g);

    /* I2C2 slave (PA8 SDA, PA9 SCL, AF4) */
    g.Mode = GPIO_MODE_AF_OD;
    g.Pull = GPIO_NOPULL;
    g.Alternate = GPIO_AF4_I2C2;
    g.Pin = PIN_HOST_I2C_SDA | PIN_HOST_I2C_SCL;
    HAL_GPIO_Init(PIN_HOST_I2C_PORT, &g);

    /* USART1 (PB6/PB7 AF7) & USART3 (PB10/PB11 AF7) */
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Alternate = GPIO_AF7_USART1;
    g.Pin = PIN_J1_UART_TX | PIN_J1_UART_RX;
    HAL_GPIO_Init(PIN_J1_UART_PORT, &g);
    g.Alternate = GPIO_AF7_USART3;
    g.Pin = PIN_J2_UART_TX | PIN_J2_UART_RX;
    HAL_GPIO_Init(PIN_J2_UART_PORT, &g);
}

static void tim_init(void)
{
    TIM_Encoder_InitTypeDef enc = {0};
    TIM_MasterConfigTypeDef master = {0};
    TIM_IC_InitTypeDef ic = {0};

    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM6_CLK_ENABLE();

    /* TIM2: 32-bit quadrature encoder x4 for J2 */
    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 0;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 0xFFFFFFFFU;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    enc.EncoderMode = TIM_ENCODERMODE_TI12;
    enc.IC1Polarity = TIM_ICPOLARITY_RISING;
    enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler = TIM_ICPSC_DIV1;
    enc.IC1Filter = 4U;
    enc.IC2Polarity = TIM_ICPOLARITY_RISING;
    enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Prescaler = TIM_ICPSC_DIV1;
    enc.IC2Filter = 4U;
    (void)HAL_TIM_Encoder_Init(&htim2, &enc);

    /* TIM3: input capture with digital filter fed internally by COMP4 */
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 169U;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 0xFFFFU;
    (void)HAL_TIM_IC_Init(&htim3);
    ic.ICPolarity = TIM_INPUTCHANNELPOLARITY_BOTHEDGE;
    ic.ICSelection = TIM_ICSELECTION_DIRECTTI;
    ic.ICPrescaler = TIM_ICPSC_DIV1;
    ic.ICFilter = 8U;  /* suppresses G4 comparator transition glitches */
    (void)HAL_TIM_IC_ConfigChannel(&htim3, &ic, TIM_CHANNEL_1);
    /* TIM3 TISEL: route COMP4 output to TI1 (confirm selection in RM0440). */
    MODIFY_REG(TIM3->TISEL, TIM_TISEL_TI1SEL_Msk, (2U << TIM_TISEL_TI1SEL_Pos));
    HAL_NVIC_SetPriority(TIM3_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
    (void)HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_1);

    /* TIM6: 1 MHz tick -> TRGO every (RATE_DIV + 1) us */
    htim6.Instance = TIM6;
    htim6.Init.Prescaler = 169U;
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6.Init.Period = LOWER_FW_RATE_DIV_DEFAULT;
    (void)HAL_TIM_Base_Init(&htim6);
    master.MasterOutputTrigger = TIM_TRGO_UPDATE;
    master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    (void)HAL_TIMEx_MasterConfigSynchronization(&htim6, &master);
}

static void analog_init(void)
{
    ADC_ChannelConfTypeDef ch = {0};
    ADC_InjectionConfTypeDef inj = {0};
    ADC_MultiModeTypeDef multi = {0};
    DAC_ChannelConfTypeDef dch = {0};

    __HAL_RCC_ADC12_CLK_ENABLE();
    __HAL_RCC_DAC1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_DMAMUX1_CLK_ENABLE();

    /* DMA1 Channel 1: ADC1/2 common CDR -> circular buffer */
    hdma_adc1.Instance = DMA1_Channel1;
    hdma_adc1.Init.Request = DMA_REQUEST_ADC1;
    hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    hdma_adc1.Init.Mode = DMA_CIRCULAR;
    hdma_adc1.Init.Priority = DMA_PRIORITY_HIGH;
    (void)HAL_DMA_Init(&hdma_adc1);
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

    /* ADC1 (master): 16x oversampling >> 2 -> 14-bit, TIM6 TRGO */
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T6_TRGO;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    hadc1.Init.OversamplingMode = ENABLE;
    hadc1.Init.Oversampling.Ratio = ADC_OVERSAMPLING_RATIO_16;
    hadc1.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_2;
    hadc1.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
    hadc1.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
    (void)HAL_ADC_Init(&hadc1);

    /* ADC2 (slave): matching configuration */
    hadc2.Instance = ADC2;
    hadc2.Init = hadc1.Init;
    hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc2.Init.DMAContinuousRequests = DISABLE;
    (void)HAL_ADC_Init(&hadc2);

    /* Dual regular simultaneous mode */
    multi.Mode = ADC_DUALMODE_REGSIMULT;
    multi.DMAAccessMode = ADC_DMAACCESSMODE_12_10_BITS;
    multi.TwoSamplingDelay = ADC_TWOSAMPLINGDELAY_1CYCLE;
    (void)HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multi);

    /* ADC1 differential IN1 (PA0+ / PA1-); ADC2 differential IN3 (PA6+ / PA7-) */
    ch.Channel = ADC_CHANNEL_1;
    ch.Rank = ADC_REGULAR_RANK_1;
    ch.SamplingTime = ADC_SAMPLETIME_12CYCLES_5;
    ch.SingleDiff = ADC_DIFFERENTIAL_ENDED;
    ch.OffsetNumber = ADC_OFFSET_NONE;
    (void)HAL_ADC_ConfigChannel(&hadc1, &ch);

    ch.Channel = ADC_CHANNEL_3;
    (void)HAL_ADC_ConfigChannel(&hadc2, &ch);

    /* ADC1 injected channel: PB1 (ADC1_IN12) for 5V battery pack rail monitoring */
    inj.InjectedChannel = ADC_CHANNEL_12;
    inj.InjectedRank = ADC_INJECTED_RANK_1;
    inj.InjectedSamplingTime = ADC_SAMPLETIME_92CYCLES_5;
    inj.InjectedSingleDiff = ADC_SINGLE_ENDED;
    inj.InjectedNbrOfConversion = 1;
    inj.ExternalTrigInjecConv = ADC_INJECTED_SOFTWARE_START;
    (void)HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj);

    (void)HAL_ADCEx_Calibration_Start(&hadc1, ADC_DIFFERENTIAL_ENDED);
    (void)HAL_ADCEx_Calibration_Start(&hadc2, ADC_DIFFERENTIAL_ENDED);
    (void)HAL_ADC_Start(&hadc2);
    (void)HAL_ADCEx_MultiModeStart_DMA(&hadc1, s_adc_cdr, ADC_DMA_HALF_LEN * 2U);

    /* DAC1 dual CH1/CH2 -> J3 calibrated SIN/COS */
    hdac1.Instance = DAC1;
    (void)HAL_DAC_Init(&hdac1);
    dch.DAC_Trigger = DAC_TRIGGER_NONE;
    dch.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
    dch.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
    dch.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
    (void)HAL_DAC_ConfigChannel(&hdac1, &dch, DAC_CHANNEL_1);
    (void)HAL_DAC_ConfigChannel(&hdac1, &dch, DAC_CHANNEL_2);
    (void)HAL_DAC_Start(&hdac1, DAC_CHANNEL_1);
    (void)HAL_DAC_Start(&hdac1, DAC_CHANNEL_2);
    (void)HAL_DACEx_DualSetValue(&hdac1, DAC_ALIGN_12B_R, 2048U, 2048U);

    /* COMP4 differential zero detector for J1 Z+- (PB0 INP / PB2 INM), max hysteresis */
    hcomp4.Instance = COMP4;
    hcomp4.Init.InputPlus = COMP_INPUT_PLUS_IO1;   /* PB0 */
    hcomp4.Init.InputMinus = COMP_INPUT_MINUS_IO1; /* verify PB2 in CubeMX */
    hcomp4.Init.OutputPol = COMP_OUTPUTPOL_NONINVERTED;
    hcomp4.Init.Hysteresis = COMP_HYSTERESIS_70MV;
    hcomp4.Init.BlankingSrce = COMP_BLANKINGSRC_NONE;
    hcomp4.Init.TriggerMode = COMP_TRIGGERMODE_NONE;
    (void)HAL_COMP_Init(&hcomp4);
    (void)HAL_COMP_Start(&hcomp4);
}

static void comm_init(void)
{
    __HAL_RCC_I2C2_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();

    /* DMA1 Channel 2: I2C2 slave TX */
    hdma_i2c2_tx.Instance = DMA1_Channel2;
    hdma_i2c2_tx.Init.Request = DMA_REQUEST_I2C2_TX;
    hdma_i2c2_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_i2c2_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_i2c2_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_i2c2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_i2c2_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_i2c2_tx.Init.Mode = DMA_NORMAL;
    hdma_i2c2_tx.Init.Priority = DMA_PRIORITY_HIGH;
    (void)HAL_DMA_Init(&hdma_i2c2_tx);
    __HAL_LINKDMA(&hi2c2, hdmatx, hdma_i2c2_tx);
    HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

    /* I2C2 slave 0x42 (400 kHz timing for 170 MHz PCLK1) */
    hi2c2.Instance = I2C2;
    hi2c2.Init.Timing = 0x10B07DBCU;
    hi2c2.Init.OwnAddress1 = (uint32_t)LOWER_I2C_ADDR << 1;
    hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    (void)HAL_I2C_Init(&hi2c2);
    HAL_NVIC_SetPriority(I2C2_EV_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(I2C2_EV_IRQn);
    HAL_NVIC_SetPriority(I2C2_ER_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(I2C2_ER_IRQn);
    (void)HAL_I2C_EnableListen_IT(&hi2c2);

    /* USART1 (J1) & USART3 (J2) for 3.3V STC32 heads at 460800 8N1 */
    huart1.Instance = USART1;
    huart1.Init.BaudRate = 460800U;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    (void)HAL_UART_Init(&huart1);
    HAL_NVIC_SetPriority(USART1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    (void)HAL_UART_Receive_IT(&huart1, &s_u1_rx_byte, 1U);

    huart3.Instance = USART3;
    huart3.Init = huart1.Init;
    (void)HAL_UART_Init(&huart3);
    HAL_NVIC_SetPriority(USART3_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    (void)HAL_UART_Receive_IT(&huart3, &s_u3_rx_byte, 1U);
}

int main(void)
{
    const lower_fw_hooks_t hooks = {
        .apply_acquisition = hw_apply_acquisition,
        .set_drdy = hw_set_drdy,
        .write_dac = hw_write_dac,
        .set_head_pwr = hw_set_head_pwr,
        .set_j3_pq = hw_set_j3_pq,
        .set_j3_z = hw_set_j3_z,
        .apply_enc_ctrl = hw_apply_enc_ctrl,
        .uart_send = hw_uart_send,
        .ctx = NULL,
    };
    uint32_t next_pwr_ms = 0;

    HAL_Init();
    system_clock_config();
    gpio_init();
    tim_init();
    analog_init();
    lower_fw_init(&s_fw, &hooks);
    comm_init();

    while (1)
    {
        const uint32_t now = HAL_GetTick();

        /* Poll P/Q limits + overcurrent + mode DIP (fast enough for 1 ms debounce). */
        __disable_irq();
        lower_fw_set_io_status(&s_fw, hw_sample_io_status());
        lower_fw_stc_tick(&s_fw, now);
        __enable_irq();

        /* Sample 5V battery pack rail every 100 ms via ADC1 injected channel. */
        if ((int32_t)(now - next_pwr_ms) >= 0)
        {
            lower_power_t pwr;
            uint16_t rail_mv;

            next_pwr_ms = now + 100U;
            (void)HAL_ADCEx_InjectedStart(&hadc1);
            if (HAL_ADCEx_InjectedPollForConversion(&hadc1, 2U) == HAL_OK)
            {
                const int32_t code = (int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
                rail_mv = lower_rail_code_to_mv(code, VREF_MV, RAIL_DIV_RATIO_MILLI);
                lower_power_evaluate(&s_pwr_policy, rail_mv, &pwr);
                __disable_irq();
                lower_fw_set_power(&s_fw, &pwr);
                __enable_irq();
            }
            HAL_GPIO_TogglePin(PIN_LED_PORT, PIN_LED);
        }
    }
}
