// RP2350 core 0 machine-mode interrupts. MEINEXT selects the highest pending IRQ.
#include <stdint.h>
#include "hardware/platform_defs.h"
#include "hardware/regs/intctrl.h"
#include "hardware/regs/rvcsr.h"
#include "riscv_cycle_csr.h"

extern void RpTimerIrq(void) __attribute__((weak));
extern void RpUartDmaIrq(void) __attribute__((weak));
extern void RpUartIrq(void) __attribute__((weak));
extern void RpPinIrq(void) __attribute__((weak));

static unsigned s_CurrentIrq;

unsigned RpCurrentIrq(void)
{
	return s_CurrentIrq;
}

static void __attribute__((interrupt("machine"), aligned(4))) RpTrap(void)
{
	uint32_t cause;
	int32_t next;

	__asm volatile ("csrr %0, mcause" : "=r"(cause));
	if (cause != 0x8000000bU)
	{
		for (;;) {}
	}
	__asm volatile ("csrr %0, %1" : "=r"(next) : "i"(RVCSR_MEINEXT_OFFSET));
	if (next < 0)
	{
		return;
	}
	s_CurrentIrq = (next & RVCSR_MEINEXT_IRQ_BITS) >> RVCSR_MEINEXT_IRQ_LSB;
	if (s_CurrentIrq <= TIMER1_IRQ_3 && RpTimerIrq)
	{
		RpTimerIrq();
	}
	else if ((s_CurrentIrq == DMA_IRQ_0 || s_CurrentIrq == DMA_IRQ_1) && RpUartDmaIrq)
	{
		RpUartDmaIrq();
	}
	else if (s_CurrentIrq == IO_IRQ_BANK0 && RpPinIrq)
	{
		RpPinIrq();
	}
	else if ((s_CurrentIrq == UART0_IRQ || s_CurrentIrq == UART1_IRQ) && RpUartIrq)
	{
		RpUartIrq();
	}
}

void RpCoreInit(void)
{
	uint32_t meie = 1U << 11;

	__asm volatile ("csrw mtvec, %0" :: "r"(RpTrap) : "memory");
	__asm volatile ("csrci mcountinhibit, 1");
	__asm volatile ("csrw mie, %0" :: "r"(meie) : "memory");
	__asm volatile ("csrsi mstatus, 8" ::: "memory");
}

void RpEnableIrq(unsigned irq, unsigned priority)
{
	uint32_t index = irq / 4U;
	unsigned shift = 16U + 4U * (irq % 4U);
	uint32_t mask = (irq / 16U) | (1U << (16U + irq % 16U));

	__asm volatile ("csrc %0, %1" :: "i"(RVCSR_MEIPRA_OFFSET), "r"(index | (15U << shift)));
	__asm volatile ("csrs %0, %1" :: "i"(RVCSR_MEIPRA_OFFSET), "r"(index | ((priority & 15U) << shift)));
	__asm volatile ("csrs %0, %1" :: "i"(RVCSR_MEIEA_OFFSET), "r"(mask) : "memory");
}

uint32_t IOsonataRiscvCycle32(void)
{
	uint32_t cycles;

	__asm volatile ("csrr %0, " RISCV_CYCLE_CSR : "=r"(cycles));
	return cycles;
}
