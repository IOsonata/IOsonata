// RP2350 core 0 machine-mode interrupts. MEINEXT selects the highest pending IRQ.
#include <stdint.h>
#include "hardware/platform_defs.h"
#include "hardware/regs/intctrl.h"
#include "hardware/regs/rvcsr.h"
#include "hardware/regs/sio.h"
#include "hardware/regs/ticks.h"
#include "rp2.h"
#include "riscv_cycle_csr.h"

extern void RpTimerIrq(void) __attribute__((weak));
extern void RpUartDmaIrq(void) __attribute__((weak));
extern void RpUartIrq(void) __attribute__((weak));
extern void RpUsbIrq(void) __attribute__((weak));
extern void RpPinIrq(void) __attribute__((weak));

static unsigned s_CurrentIrq;

// Core 0 uses the standard machine software and timer interrupts. The timer
// counts the 12 MHz clk_ref divided by 12, independent of the CPU divider.
// These are the existing RV32 target-data symbols; the HAL has no kernel calls.
const uintptr_t g_Rv32SoftIntAddr = SIO_BASE + SIO_RISCV_SOFTIRQ_OFFSET;
const uint32_t g_Rv32SoftIntSetValue = SIO_RISCV_SOFTIRQ_CORE0_SET_BITS;
const uint32_t g_Rv32SoftIntClearValue = SIO_RISCV_SOFTIRQ_CORE0_CLR_BITS;
uint32_t g_Rv32TimerHz = 1000000U;
const uintptr_t g_Rv32MtimeAddr = SIO_BASE + SIO_MTIME_OFFSET;
const uintptr_t g_Rv32MtimecmpAddr = SIO_BASE + SIO_MTIMECMP_OFFSET;
const uintptr_t g_Rv32MtimeControlAddr = SIO_BASE + SIO_MTIME_CTRL_OFFSET;
const uint32_t g_Rv32MtimeControlValue = SIO_MTIME_CTRL_EN_BITS |
	SIO_MTIME_CTRL_DBGPAUSE_CORE0_BITS;

void RpTrap(void);
extern void RpVectorTable(void);
// A kernel replaces the complete entry before any compiler ISR prologue.
void MSIP_IRQHandler(void) __attribute__((weak, alias("RpTrap"), used));
void MTIP_IRQHandler(void) __attribute__((weak, alias("RpTrap"), used));

// Keep the fixed-width vector jumps beside the handlers in executable RAM.
// ResetEntry copies this section before SystemInit installs mtvec. Flash is
// outside jal range of the RAM-resident kernel context entry on RP2350.
__asm__(
	".pushsection .iram.text.vectors,\"ax\",@progbits\n"
	".option push\n"
	".option norvc\n"
	".option norelax\n"
	".balign 256\n"
	".global RpVectorTable\n"
	".type RpVectorTable, @function\n"
	"RpVectorTable:\n"
	".rept 3\n"
	"jal x0, RpTrap\n"
	".endr\n"
	"jal x0, MSIP_IRQHandler\n"
	".rept 3\n"
	"jal x0, RpTrap\n"
	".endr\n"
	"jal x0, MTIP_IRQHandler\n"
	".rept 8\n"
	"jal x0, RpTrap\n"
	".endr\n"
	".size RpVectorTable, . - RpVectorTable\n"
	".option pop\n"
	".popsection\n"
);

unsigned RpCurrentIrq(void)
{
	return s_CurrentIrq;
}

void __attribute__((interrupt("machine"), aligned(4), section(".iram.text"), used)) RpTrap(void)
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
	else if (s_CurrentIrq == USBCTRL_IRQ && RpUsbIrq)
	{
		RpUsbIrq();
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

	__asm volatile ("csrci mstatus, 8" ::: "memory");
	__asm volatile ("csrw mie, zero" ::: "memory");
	__asm volatile ("csrw mtvec, %0" :: "r"((uintptr_t)RpVectorTable | 1U) : "memory");
	RP_REG(SIO_BASE, SIO_RISCV_SOFTIRQ_OFFSET) = SIO_RISCV_SOFTIRQ_CORE0_CLR_BITS;
	RP_REG(TICKS_BASE, TICKS_RISCV_CTRL_OFFSET) = 0U;
	RP_REG(TICKS_BASE, TICKS_RISCV_CYCLES_OFFSET) = 12U;
	RP_REG(TICKS_BASE, TICKS_RISCV_CTRL_OFFSET) = TICKS_RISCV_CTRL_ENABLE_BITS;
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
