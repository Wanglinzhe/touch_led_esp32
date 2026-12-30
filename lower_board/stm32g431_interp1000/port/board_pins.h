#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include "stm32g4xx_hal.h"

/*
 * Pinout for PCB ProPrj_touch_lcd_0DRC_FIXED_main (STM32G431CBT6 LQFP48)
 * Role: J1 1Vpp input -> Heydemann Lissajous calibration -> 1000x TTL output on J3.
 */

/* J1 1Vpp analog inputs (ADC1_IN1/IN2 hw diff PA0+/PA1-, ADC2_IN3/IN4 hw diff PA6+/PA7-, via THS4521 G=3.0x) */
#define PIN_J1_SIN_PORT         GPIOA
#define PIN_J1_SIN_P            GPIO_PIN_0
#define PIN_J1_SIN_N            GPIO_PIN_1
#define PIN_J1_COS_PORT         GPIOA
#define PIN_J1_COS_P            GPIO_PIN_6
#define PIN_J1_COS_N            GPIO_PIN_7

/* J2 TTL/RS422 hardware loopback receiver inputs (U7 AM26LV32E, EN_J2_5V stays OFF):
 *   Ch1 (PA15 AF1 TIM2_CH1): 1A=J2_A_P -> non-inverted
 *   Ch2 (PB3  AF1 TIM2_CH2): 2A=J2_B_N -> INVERTED (use FALLING polarity on TIM2 IC2)
 *   Ch3 (PB9  AF2 TIM4_CH4): 3A=J2_Z_N -> ACTIVE-LOW (falling edge capture) */
#define PIN_J2_A_PORT           GPIOA
#define PIN_J2_A                GPIO_PIN_15
#define PIN_J2_B_PORT           GPIOB
#define PIN_J2_B                GPIO_PIN_3
#define PIN_J2_Z_PORT           GPIOB
#define PIN_J2_Z                GPIO_PIN_9

/* J1 Z+- (5V differential) via AM26LV32E Ch4 (active-HIGH) -> PB0 EXTI0 */
#define PIN_J1_Z_PORT           GPIOB
#define PIN_J1_Z                GPIO_PIN_0

/* J3 DB15 differential TTL outputs:
 *   PA4 (DAC1_OUT1 / GPIO_PP) -> R55(1k)/C30(10nF) -> THS4521 U4 -> J3 Pin 14 (A+) / Pin 6 (A-)
 *   PA5 (DAC1_OUT2 / GPIO_PP) -> R62(1k)/C31(10nF) -> THS4521 U5 -> J3 Pin 13 (B+) / Pin 5 (B-)
 *   PA3 (GPIO_PP)             -> MAX485ESA U20                  -> J3 Pin 12 (Z+) / Pin 4 (Z-) */
#define PIN_J3_A_PORT           GPIOA
#define PIN_J3_A                GPIO_PIN_4
#define PIN_J3_B_PORT           GPIOA
#define PIN_J3_B                GPIO_PIN_5
#define PIN_J3_Z_PORT           GPIOA
#define PIN_J3_Z                GPIO_PIN_3

/* Hardware MNA zero-offset trim for J3 THS4521 output stage (+13.3 mV ~= +57 DAC counts) */
#define BOARD_J3_DAC_ZERO_OFFSET_COUNTS (-57)

/* J3 forwarded P/Q open-drain MOSFET gates (2N7002DW: gate LOW = open = pulled HIGH = triggered) */
#define PIN_J3_P_PORT           GPIOC
#define PIN_J3_P                GPIO_PIN_14
#define PIN_J3_Q_PORT           GPIOC
#define PIN_J3_Q                GPIO_PIN_15

/* J1 P/Q open-collector limit inputs (active HIGH = triggered) */
#define PIN_J1_P_PORT           GPIOB
#define PIN_J1_P                GPIO_PIN_13
#define PIN_J1_Q_PORT           GPIOB
#define PIN_J1_Q                GPIO_PIN_14

/* Head 5V TPS2051B power switches (active HIGH EN, active LOW shared FLT) */
#define PIN_PWR_J1_PORT         GPIOB
#define PIN_PWR_J1_EN           GPIO_PIN_4
#define PIN_PWR_J2_PORT         GPIOB
#define PIN_PWR_J2_EN           GPIO_PIN_5
#define PIN_PWR_J3_PORT         GPIOA
#define PIN_PWR_J3_EN           GPIO_PIN_2
#define PIN_PWR_FLT_PORT        GPIOB
#define PIN_PWR_FLT             GPIO_PIN_12

/* 5V battery pack rail monitor (ADC1_IN12, 100k/47k divider) */
#define PIN_RAIL_5V_PORT        GPIOB
#define PIN_RAIL_5V             GPIO_PIN_1
#define RAIL_DIV_RATIO_MILLI    3128U   /* (100k + 47k) / 47k x 1000 */
#define VREF_MV                 2500U

/* Reserved pins kept high-Z (do not disturb I2C2 bus or J2 UART) */
#define PIN_HOST_I2C_PORT       GPIOA
#define PIN_HOST_I2C_SDA        GPIO_PIN_8
#define PIN_HOST_I2C_SCL        GPIO_PIN_9
#define PIN_HOST_DRDY           GPIO_PIN_10

#define PIN_J1_UART_PORT        GPIOB
#define PIN_J1_UART_TX          GPIO_PIN_6
#define PIN_J1_UART_RX          GPIO_PIN_7
#define PIN_J2_UART_PORT        GPIOB
#define PIN_J2_UART_TX          GPIO_PIN_10
#define PIN_J2_UART_RX          GPIO_PIN_11

#endif  /* BOARD_PINS_H */
