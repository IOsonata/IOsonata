// Core 0 Arm exception and interrupt vectors.
#include <stdint.h>
#include "hardware/platform_defs.h"
#include "hardware/regs/intctrl.h"
typedef void (*Vector_t)(void);
extern uint32_t __StackTop;
extern void ResetEntry(void);
extern void RpTimerIrq(void);
extern void RpUartDmaIrq(void);
extern void RpUartIrq(void);
extern void RpUsbIrq(void);
extern void RpPinIrq(void);
static void DefaultHandler(void) { for (;;) {} }

void PendSV_Handler(void) __attribute__((weak, alias("DefaultHandler")));
#ifdef SYSTICK_TIMER_SHARED_VECTOR
// A kernel can replace both handlers. The bare-metal timer registers its
// callback only when the application selects SysTick as a timer.
void (*g_SysTickTimerIrq)(void);
__attribute__((weak)) void SysTick_Handler(void)
{
	if (g_SysTickTimerIrq)
	{
		g_SysTickTimerIrq();
	}
}
#else
extern void SysTick_Handler(void);
#pragma weak SysTick_Handler
#endif

// Weak handlers let an application that only uses GPIO omit UART and timers.
#pragma weak RpTimerIrq
#pragma weak RpUartDmaIrq
#pragma weak RpUartIrq
#pragma weak RpUsbIrq
#pragma weak RpPinIrq
__attribute__((section(".vectors"), used))
Vector_t const __Vectors[16 + NUM_IRQS] = {
	[0] = (Vector_t)&__StackTop, [1] = ResetEntry,
	[2 ... 13] = DefaultHandler, [14] = PendSV_Handler, [15] = SysTick_Handler,
#ifdef RP2350
	[16 + TIMER0_IRQ_0 ... 16 + TIMER1_IRQ_3] = RpTimerIrq,
#else
	[16 + TIMER_IRQ_0 ... 16 + TIMER_IRQ_3] = RpTimerIrq,
#endif
	[16 + USBCTRL_IRQ] = RpUsbIrq,
	[16 + IO_IRQ_BANK0] = RpPinIrq,
	[16 + DMA_IRQ_0] = RpUartDmaIrq, [16 + DMA_IRQ_1] = RpUartDmaIrq,
	[16 + UART0_IRQ] = RpUartIrq, [16 + UART1_IRQ] = RpUartIrq,
};
