#include "stm32_board_hal.hpp"

extern "C" {

void NMI_Handler(void)        { grating::lower::Stm32BoardHal::instance().enterSafeFaultState(); }
void HardFault_Handler(void)  { grating::lower::Stm32BoardHal::instance().enterSafeFaultState(); }
void MemManage_Handler(void)  { grating::lower::Stm32BoardHal::instance().enterSafeFaultState(); }
void BusFault_Handler(void)   { grating::lower::Stm32BoardHal::instance().enterSafeFaultState(); }
void UsageFault_Handler(void) { grating::lower::Stm32BoardHal::instance().enterSafeFaultState(); }

void SysTick_Handler(void)       { HAL_IncTick(); }
void DMA1_Channel1_IRQHandler(void) { grating::lower::Stm32BoardHal::instance().irqDmaAdc(); }
void DMA1_Channel2_IRQHandler(void) { grating::lower::Stm32BoardHal::instance().irqDmaI2cTx(); }
void I2C2_EV_IRQHandler(void)    { grating::lower::Stm32BoardHal::instance().irqI2cEv(); }
void I2C2_ER_IRQHandler(void)    { grating::lower::Stm32BoardHal::instance().irqI2cEr(); }
void EXTI0_IRQHandler(void)      { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0); }
void EXTI9_5_IRQHandler(void)    { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_9); }
void TIM4_IRQHandler(void)       { grating::lower::Stm32BoardHal::instance().irqTim4(); }
void USART1_IRQHandler(void)     { grating::lower::Stm32BoardHal::instance().irqUsart1(); }
void USART3_IRQHandler(void)     { grating::lower::Stm32BoardHal::instance().irqUsart3(); }

}  // extern "C"
