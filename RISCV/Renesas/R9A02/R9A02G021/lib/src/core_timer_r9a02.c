/* R9A02G021 machine timer. MIT License, Copyright (c) 2026 I-SYST inc. */
#include <stddef.h>
#include "r9a02g021.h"
#include "system_r9a02.h"
#include "clic.h"
#include "core_timer.h"

bool RiscvCoreTimerInit(RiscvCoreTimerInfo_t *pInfo)
{
	uint32_t clock = SystemCoreClock;
	uint32_t state;

	if (pInfo == NULL || clock == 0u)
	{
		return false;
	}
	__asm__ volatile ("csrrci %0, mstatus, 8" : "=r"(state) :: "memory");
	if (R9a02MtimerHeld())
	{
		state &= 8u;
		__asm__ volatile ("csrs mstatus, %0" :: "r"(state) : "memory");
		return false;
	}
	CLIC_INT_IE_REG(R9A02_CLIC_CTRL_BASE, R9A02_CLIC_ID_MSIP) = 0u;
	CLIC_INT_IE_REG(R9A02_CLIC_CTRL_BASE, R9A02_CLIC_ID_MTIP) = 0u;
	R9A02_IMT->MTIMECMP_HI = UINT32_MAX;
	R9A02_IMT->MTIMECMP_LO = UINT32_MAX;
	*(volatile uint32_t *)(R9A02_IMT_BASE + 0xFFCu) = 1u;
	CLIC_INT_IP_REG(R9A02_CLIC_CTRL_BASE, R9A02_CLIC_ID_MSIP) = 0u;
	CLIC_INT_IP_REG(R9A02_CLIC_CTRL_BASE, R9A02_CLIC_ID_MTIP) = 0u;
	R9A02_CPU_AUX_MACTCR = R9A02_MACTCR_ENABLE | R9A02_MACTCR_CLOCKSOURCE;
	pInfo->CounterAddr = R9A02_IMT_BASE;
	pInfo->CompareAddr = R9A02_IMT_BASE + 8u;
	pInfo->SoftIntAddr = R9A02_IMT_BASE + 0xFFCu;
	pInfo->ClicBase = R9A02_CLIC_BASE;
	pInfo->ClockHz = clock;
	pInfo->SoftIntTrigVal = 0u;
	pInfo->SoftIntClrVal = 1u;
	pInfo->SoftIntId = R9A02_CLIC_ID_MSIP;
	pInfo->TimerIntId = R9A02_CLIC_ID_MTIP;
	state &= 8u;
	__asm__ volatile ("csrs mstatus, %0" :: "r"(state) : "memory");
	return true;
}
