/* ESP32-C6 machine timer. MIT License, Copyright (c) 2026 I-SYST inc. */
#include <stddef.h>
#include "esp32xx.h"
#include "core_timer.h"

bool RiscvCoreTimerInit(RiscvCoreTimerInfo_t *pInfo)
{
	uint32_t clock = SystemCoreClockGet();
	uint32_t mask = (1u << 3) | (1u << 7);
	uint32_t state;
	volatile uint32_t *clint = (volatile uint32_t *)ESP32_CLINT_M_BASE;

	if (pInfo == NULL || clock == 0u)
	{
		return false;
	}
	__asm__ volatile ("csrrci %0, mstatus, 8" : "=r"(state) :: "memory");
	__asm__ volatile ("csrc mie, %0\n csrc mideleg, %0" :: "r"(mask) : "memory");
	clint[5] = UINT32_MAX;
	clint[4] = UINT32_MAX;
	clint[0] = 0u;
	clint[1] = 3u; /* MTIMECTL: counter and timer interrupt gate. */
	pInfo->CounterAddr = ESP32_CLINT_M_BASE + 8u;
	pInfo->CompareAddr = ESP32_CLINT_M_BASE + 16u;
	pInfo->SoftIntAddr = ESP32_CLINT_M_BASE;
	pInfo->ClicBase = 0u;
	pInfo->ClockHz = clock;
	pInfo->SoftIntTrigVal = 1u;
	pInfo->SoftIntClrVal = 0u;
	pInfo->SoftIntId = 3u;
	pInfo->TimerIntId = 7u;
	state &= 8u;
	__asm__ volatile ("csrs mstatus, %0" :: "r"(state) : "memory");
	return true;
}
