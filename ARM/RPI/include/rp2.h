// RP2 core 0, using Raspberry Pi pico-sdk hardware_regs.
#ifndef IOSONATA_RP2_H
#define IOSONATA_RP2_H
#include <stdint.h>
#include <stdbool.h>
#include "hardware/regs/addressmap.h"
#include "hardware/regs/resets.h"

#ifdef RP2350
#define RP_PRIO_BITS 4U
#else
#define RP_PRIO_BITS 2U
#endif

#define RP_REG(base, off) (*(volatile uint32_t *)((uintptr_t)(base) + (off)))
#define RP_SET(base, off) RP_REG((base) + REG_ALIAS_SET_BITS, off)
#define RP_CLR(base, off) RP_REG((base) + REG_ALIAS_CLR_BITS, off)

#ifdef __cplusplus
extern "C" {
#endif
// The ROM lookup pointers are halfwords near address zero.
static inline uintptr_t RpRomPtr(uintptr_t Offset)
{
	volatile uintptr_t addr = Offset;

	return *(const volatile uint16_t *)addr;
}

// UART0 and UART1 share TIMER0 compares 2 and 3 with the application timers.
bool RpAlarmClockEnable(void);
// The caller masks interrupts when scheduling or cancelling its check.
void RpAlarmAfterUs(unsigned uart, int priority, uint32_t us, void (*handler)(void *), void *ctx);
void RpAlarmCancel(unsigned uart);
#ifdef __cplusplus
}
#endif

static inline void RpReleaseReset(uint32_t mask)
{
	RP_CLR(RESETS_BASE, RESETS_RESET_OFFSET) = mask;
	while ((RP_REG(RESETS_BASE, RESETS_RESET_DONE_OFFSET) & mask) != mask)
	{
	}
}

#ifdef __riscv
#ifdef __cplusplus
extern "C" {
#endif
void RpCoreInit(void);
unsigned RpCurrentIrq(void);
void RpEnableIrq(unsigned irq, unsigned priority);
#ifdef __cplusplus
}
#endif
#else
#include "coredev/interrupt.h"
static inline unsigned RpCurrentIrq(void) { return __get_IPSR() - 16U; }

static inline void RpEnableIrq(unsigned irq, unsigned priority)
{
	unsigned shift = (irq % 4U) * 8U;
	uint32_t field = (uint8_t)(priority << (8U - RP_PRIO_BITS));
	unsigned offset = (irq / 4U) * 4U;
	uint32_t word = RP_REG(0xe000e400UL, offset);

	RP_REG(0xe000e400UL, offset) = (word & ~(255UL << shift)) | (field << shift);
	RP_REG(0xe000e100UL, 4 * (irq / 32)) = 1UL << (irq % 32);
}
#endif
#endif
