#include "stm32_interp_hal.hpp"

extern "C" {

void NMI_Handler(void)        { grating::interp1000::Stm32InterpHal::instance().enterSafeFaultState(); }
void HardFault_Handler(void)  { grating::interp1000::Stm32InterpHal::instance().enterSafeFaultState(); }
void MemManage_Handler(void)  { grating::interp1000::Stm32InterpHal::instance().enterSafeFaultState(); }
void BusFault_Handler(void)   { grating::interp1000::Stm32InterpHal::instance().enterSafeFaultState(); }
void UsageFault_Handler(void) { grating::interp1000::Stm32InterpHal::instance().enterSafeFaultState(); }

void SysTick_Handler(void)        { HAL_IncTick(); }
void DMA1_Channel1_IRQHandler(void) { grating::interp1000::Stm32InterpHal::instance().irqDmaAdc(); }
void TIM4_IRQHandler(void)        { grating::interp1000::Stm32InterpHal::instance().irqTim4(); }
void TIM7_IRQHandler(void)        { grating::interp1000::Stm32InterpHal::instance().irqTim7(); }
void EXTI0_IRQHandler(void)       { grating::interp1000::Stm32InterpHal::instance().irqExti0(); }

}  // extern "C"
