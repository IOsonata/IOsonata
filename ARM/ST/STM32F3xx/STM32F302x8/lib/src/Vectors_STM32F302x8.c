/**-------------------------------------------------------------------------
@file	Vectors_STM32302x8.c

@brief	Interrupt Vectors table for ARM Cortex-M4 STM32302x8.

		 CMSIS & GCC compiler
		 linker section name .Vectors is used for the table

@author	Hoang Nguyen Hoan
@date	Dec. 2, 2026

@license

Copyright (c) 2026, I-SYST inc., all rights reserved

Permission to use, copy, modify, and distribute this software for any purpose
with or without fee is hereby granted, provided that the above copyright
notice and this permission notice appear in all copies, and none of the
names : I-SYST or its contributors may be used to endorse or
promote products derived from this software without specific prior written
permission.

For info or contributing contact : hnhoan at i-syst dot com

THIS SOFTWARE IS PROVIDED BY THE REGENTS AND CONTRIBUTORS ``AS IS'' AND ANY
EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE REGENTS OR CONTRIBUTORS BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

----------------------------------------------------------------------------*/
#include <stdint.h>

// The device header maps the name USBWakeUp_IRQHandler to the remap vector. The
// two vectors are listed apart here.
#undef USBWakeUp_IRQHandler

extern unsigned long __StackTop;
extern void ResetEntry(void);

void DEF_IRQHandler(void) { while(1); }

// Timer vectors. With the timer driver linked (TimerInit), Stm32TimerVector
// runs Stm32TimerIRQHandler for the interrupt being serviced, the exception
// number in SCB ICSR VECTACTIVE less 16. TimerInit refuses a timer whose
// vector is replaced by an application handler.
__attribute__((weak)) void Stm32TimerIRQHandler(int IrqNo);
void Stm32TimerVector(void)
{
	if (Stm32TimerIRQHandler)
	{
		Stm32TimerIRQHandler((int)(*(volatile uint32_t *)0xE000ED04 & 0x1FFU) - 16);
	}
	else
	{
		DEF_IRQHandler();
	}
}
__attribute__((weak, alias("DEF_IRQHandler"))) void NMI_Handler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void HardFault_Handler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void MemManage_Handler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void BusFault_Handler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void UsageFault_Handler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void SVC_Handler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void DebugMon_Handler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void PendSV_Handler(void);
__attribute__((weak)) void SysTick_Handler(void) {}

__attribute__((weak, alias("DEF_IRQHandler"))) void WWDG_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void PVD_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void TAMP_STAMP_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void RTC_WKUP_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void FLASH_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void RCC_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void EXTI0_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void EXTI1_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void EXTI2_TSC_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void EXTI3_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void EXTI4_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void DMA1_Channel1_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void DMA1_Channel2_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void DMA1_Channel3_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void DMA1_Channel4_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void DMA1_Channel5_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void DMA1_Channel6_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void DMA1_Channel7_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void ADC1_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void USB_HP_CAN_TX_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void USB_LP_CAN_RX0_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void CAN_RX1_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void CAN_SCE_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void EXTI9_5_IRQHandler(void);
__attribute__((weak, alias("Stm32TimerVector"))) void TIM1_BRK_TIM15_IRQHandler(void);
__attribute__((weak, alias("Stm32TimerVector"))) void TIM1_UP_TIM16_IRQHandler(void);
__attribute__((weak, alias("Stm32TimerVector"))) void TIM1_TRG_COM_TIM17_IRQHandler(void);
__attribute__((weak, alias("Stm32TimerVector"))) void TIM1_CC_IRQHandler(void);
__attribute__((weak, alias("Stm32TimerVector"))) void TIM2_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void I2C1_EV_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void I2C1_ER_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void I2C2_EV_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void I2C2_ER_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void SPI2_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void USART1_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void USART2_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void USART3_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void EXTI15_10_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void RTC_Alarm_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void USBWakeUp_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void SPI3_IRQHandler(void);
__attribute__((weak, alias("Stm32TimerVector"))) void TIM6_DAC_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void COMP2_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void COMP4_6_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void I2C3_EV_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void I2C3_ER_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void USB_HP_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void USB_LP_IRQHandler(void);
__attribute__((weak, alias("DEF_IRQHandler"))) void USBWakeUp_RMP_IRQHandler(void);

__attribute__((weak, alias("DEF_IRQHandler"))) void FPU_IRQHandler(void);

/**
 * This interrupt vector is by default located in FLASH. All functions in the
 * vector are weak, an application can replace them.
 */
__attribute__ ((section(".vectors"), used))
void (* const __Vectors[])(void) = {
	(void (*)(void) )((uint32_t)&__StackTop),
	ResetEntry,
	NMI_Handler,
	HardFault_Handler,
	MemManage_Handler,
	BusFault_Handler,
	UsageFault_Handler,
	0, 0, 0, 0,
	SVC_Handler,
	DebugMon_Handler,
	0,
	PendSV_Handler,
	SysTick_Handler,

// STM32F302x8 specific
	WWDG_IRQHandler,	// 0
	PVD_IRQHandler,	// 1
	TAMP_STAMP_IRQHandler,	// 2
	RTC_WKUP_IRQHandler,	// 3
	FLASH_IRQHandler,	// 4
	RCC_IRQHandler,	// 5
	EXTI0_IRQHandler,	// 6
	EXTI1_IRQHandler,	// 7
	EXTI2_TSC_IRQHandler,	// 8
	EXTI3_IRQHandler,	// 9
	EXTI4_IRQHandler,	// 10
	DMA1_Channel1_IRQHandler,	// 11
	DMA1_Channel2_IRQHandler,	// 12
	DMA1_Channel3_IRQHandler,	// 13
	DMA1_Channel4_IRQHandler,	// 14
	DMA1_Channel5_IRQHandler,	// 15
	DMA1_Channel6_IRQHandler,	// 16
	DMA1_Channel7_IRQHandler,	// 17
	ADC1_IRQHandler,	// 18
	USB_HP_CAN_TX_IRQHandler,	// 19
	USB_LP_CAN_RX0_IRQHandler,	// 20
	CAN_RX1_IRQHandler,	// 21
	CAN_SCE_IRQHandler,	// 22
	EXTI9_5_IRQHandler,	// 23
	TIM1_BRK_TIM15_IRQHandler,	// 24
	TIM1_UP_TIM16_IRQHandler,	// 25
	TIM1_TRG_COM_TIM17_IRQHandler,	// 26
	TIM1_CC_IRQHandler,	// 27
	TIM2_IRQHandler,	// 28
	0,	// 29
	0,	// 30
	I2C1_EV_IRQHandler,	// 31
	I2C1_ER_IRQHandler,	// 32
	I2C2_EV_IRQHandler,	// 33
	I2C2_ER_IRQHandler,	// 34
	0,	// 35
	SPI2_IRQHandler,	// 36
	USART1_IRQHandler,	// 37
	USART2_IRQHandler,	// 38
	USART3_IRQHandler,	// 39
	EXTI15_10_IRQHandler,	// 40
	RTC_Alarm_IRQHandler,	// 41
	USBWakeUp_IRQHandler,	// 42
	0,	// 43
	0,	// 44
	0,	// 45
	0,	// 46
	0,	// 47
	0,	// 48
	0,	// 49
	0,	// 50
	SPI3_IRQHandler,	// 51
	0,	// 52
	0,	// 53
	TIM6_DAC_IRQHandler,	// 54
	0,	// 55
	0,	// 56
	0,	// 57
	0,	// 58
	0,	// 59
	0,	// 60
	0,	// 61
	0,	// 62
	0,	// 63
	COMP2_IRQHandler,	// 64
	COMP4_6_IRQHandler,	// 65
	0,	// 66
	0,	// 67
	0,	// 68
	0,	// 69
	0,	// 70
	0,	// 71
	I2C3_EV_IRQHandler,	// 72
	I2C3_ER_IRQHandler,	// 73
	USB_HP_IRQHandler,	// 74
	USB_LP_IRQHandler,	// 75
	USBWakeUp_RMP_IRQHandler,	// 76
	0,	// 77
	0,	// 78
	0,	// 79
	0,	// 80
	FPU_IRQHandler,	// 81
};
