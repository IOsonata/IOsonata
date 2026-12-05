/*
 * RISC-V MCU core timer setup and register information.
 * MIT License. Copyright (c) 2026 I-SYST inc.
 *
 * This HAL interface has no scheduler dependency. A bare-metal application
 * or a kernel may own the machine timer and software interrupt. Call before
 * enabling their handlers. Startup and vector-table installation remain in
 * the MCU library. Initialization leaves both interrupts masked and the
 * compare value at UINT64_MAX; the caller programs the period and enables
 * the two inputs when ready. Do not share the timer with TimerDev_t.
 */
#ifndef __RISCV_CORE_TIMER_H__
#define __RISCV_CORE_TIMER_H__

#include <stdint.h>
#include <stdbool.h>

typedef struct __RiscvCoreTimerInfo {
	uintptr_t CounterAddr;
	uintptr_t CompareAddr;
	uintptr_t SoftIntAddr;
	uintptr_t ClicBase;
	uint32_t ClockHz;
	uint32_t SoftIntTrigVal;
	uint32_t SoftIntClrVal;
	uint16_t SoftIntId;
	uint16_t TimerIntId;
} RiscvCoreTimerInfo_t;

#ifdef __cplusplus
extern "C" {
#endif

/* Returns false for a null output, unknown clock, or an occupied timer.
 * The returned addresses and values describe this MCU, not a kernel ABI. */
bool RiscvCoreTimerInit(RiscvCoreTimerInfo_t *pInfo);

#ifdef __cplusplus
}
#endif
#endif
