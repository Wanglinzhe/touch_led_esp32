#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include "stm32g4xx_hal.h"

/* J1 1Vpp analog inputs (ADC1 differential IN1/IN2, ADC2 differential IN3/IN4) */
#define PIN_J1_SIN_PORT         GPIOA
#define PIN_J1_SIN_P            GPIO_PIN_0
#define PIN_J1_SIN_N            GPIO_PIN_1
#define PIN_J1_COS_PORT         GPIOA
#define PIN_J1_COS_P            GPIO_PIN_6
#define PIN_J1_COS_N            GPIO_PIN_7

/* J3 calibrated 1Vpp DAC outputs (DAC1_OUT1 / DAC1_OUT2 -> R55/R62=100R -> THS4521) */
#define PIN_J3_DAC_PORT         GPIOA
#define PIN_J3_DAC_SIN          GPIO_PIN_4
#define PIN_J3_DAC_COS          GPIO_PIN_5
#define BOARD_J3_DAC_MID_CODE   2048U
/*
 * Hardware MNA simulation note (R55/R62 = 100R, R56/R57 = 2k, R58/R59 = 1.6k):
 * Full-scale DAC (0..2.5V) drives 0.959 Vpp into 120R (-3dB = 167 kHz) with
 * +13.3 mV static offset (~57 DAC counts). Define BOARD_J3_AUTO_ZERO_COMP=1
 * if you want hardware zero-offset trim applied in hw_write_dac() before
 * Heydemann host calibration runs.
 */
#define BOARD_J3_DAC_ZERO_OFFSET_COUNTS (-57)

/* J1 Z+- (5V differential) via AM26LV32E Ch4 (4A=J1_Z_P, 4B=J1_Z_N -> active-HIGH) -> PB0 EXTI0 */
#define PIN_J1_Z_PORT           GPIOB
#define PIN_J1_Z                GPIO_PIN_0

/* 5V battery pack rail monitor (ADC1_IN12, 100k/47k divider) */
#define PIN_RAIL_5V_PORT        GPIOB
#define PIN_RAIL_5V             GPIO_PIN_1
#define RAIL_DIV_RATIO_MILLI    3128U   /* (100k + 47k) / 47k x 1000 */
#define VREF_MV                 2500U

/*
 * J2 quadrature encoder A/B (TIM2 CH1/CH2) and Z (PB9 = TIM4_CH4 AF2).
 * Verified PCB U7 (AM26LV32E) polarities (ProPrj_touch_lcd_0DRC_FIXED_main):
 *   Ch1 (PB..->PA15): 1A=J2_A_P, 1B=J2_A_N -> 1Y non-inverted (1 = A+ > A-)
 *   Ch2 (PB3):        2A=J2_B_N, 2B=J2_B_P -> 2Y INVERTED     (0 = B+ > B-)
 *   Ch3 (PB9):        3A=J2_Z_N, 3B=J2_Z_P -> 3Y ACTIVE-LOW   (0 = Z+ > Z-, 1 = idle)
 *   Ch4 (PB0):        4A=J1_Z_P, 4B=J1_Z_N -> 4Y ACTIVE-HIGH  (1 = Z+ > Z-, 0 = idle)
 */
#define PIN_J2_A_PORT           GPIOA
#define PIN_J2_A                GPIO_PIN_15
#define PIN_J2_B_PORT           GPIOB
#define PIN_J2_B                GPIO_PIN_3
#define PIN_J2_Z_PORT           GPIOB
#define PIN_J2_Z                GPIO_PIN_9

/* I2C2 slave (0x42, HY2.0-4P J_I2C) -> ESP32-S3-Touch-LCD-7 */
#define PIN_HOST_I2C_PORT       GPIOA
#define PIN_HOST_I2C_SDA        GPIO_PIN_8
#define PIN_HOST_I2C_SCL        GPIO_PIN_9
#define PIN_HOST_DRDY_PORT      GPIOA
#define PIN_HOST_DRDY           GPIO_PIN_10

/* J1/J2 STC32 serial (3.3V TTL, 460800 8N1) */
#define PIN_J1_UART_PORT        GPIOB
#define PIN_J1_UART_TX          GPIO_PIN_6
#define PIN_J1_UART_RX          GPIO_PIN_7
#define PIN_J2_UART_PORT        GPIOB
#define PIN_J2_UART_TX          GPIO_PIN_10
#define PIN_J2_UART_RX          GPIO_PIN_11

/* Head 5V current-limited power switches (TPS2051B, active high EN, active low FLT) */
#define PIN_PWR_J1_PORT         GPIOB
#define PIN_PWR_J1_EN           GPIO_PIN_4
#define PIN_PWR_J2_PORT         GPIOB
#define PIN_PWR_J2_EN           GPIO_PIN_5
#define PIN_PWR_J3_PORT         GPIOA
#define PIN_PWR_J3_EN           GPIO_PIN_2
#define PIN_PWR_FLT_PORT        GPIOB
#define PIN_PWR_FLT             GPIO_PIN_12

/* P/Q limit inputs (open-collector, active high = triggered) */
#define PIN_J1_P_PORT           GPIOB
#define PIN_J1_P                GPIO_PIN_13
#define PIN_J1_Q_PORT           GPIOB
#define PIN_J1_Q                GPIO_PIN_14
#define PIN_J2_P_PORT           GPIOB
#define PIN_J2_P                GPIO_PIN_15
#define PIN_J2_Q_PORT           GPIOC
#define PIN_J2_Q                GPIO_PIN_13

/* J3 forwarded outputs: P/Q open-drain MOSFET gates (low gate = open = high = triggered) */
#define PIN_J3_P_PORT           GPIOC
#define PIN_J3_P                GPIO_PIN_14
#define PIN_J3_Q_PORT           GPIOC
#define PIN_J3_Q                GPIO_PIN_15
#define PIN_J3_Z_PORT           GPIOA
#define PIN_J3_Z                GPIO_PIN_3

/* USB 2.0 FS (DFU / CDC debug, top edge USB-C): PA11=USB_DM, PA12=USB_DP */

/* Misc (PF0/PF1 = 24 MHz HSE crystal; D2 = hardware 3.3V power indicator LED) */
#define PIN_J2_MODE_PORT        GPIOB
#define PIN_J2_MODE             GPIO_PIN_2  /* DIP4: high = TTL single-ended */

#endif
