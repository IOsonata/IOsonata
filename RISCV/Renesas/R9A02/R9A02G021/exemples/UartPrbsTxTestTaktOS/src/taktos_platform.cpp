/**-------------------------------------------------------------------------
@file	taktos_platform.cpp
@brief	R9A02G021 example integration using the existing TaktOS hooks.

IOsonata owns startup, vectors and timer hardware. The application supplies
the software-interrupt address in board.h and uses Timer for the kernel tick.
The setup matches the corresponding TaktOS KVB platform.

@license MIT License
Copyright (c) 2026 I-SYST inc. All rights reserved.
----------------------------------------------------------------------------*/
#include <stddef.h>
#include <stdint.h>

#include "TaktOS.h"
#include "TaktKernel.h"
#include "TaktKernelTick.h"
#include "coredev/timer.h"
#include "interrupt_r9a02.h"
#include "clic.h"

static TimerDev_t s_TickTimer;

bool TaktKernelHandlerAssign(uintptr_t HandlerBaseAddr)
{
	(void)HandlerBaseAddr;
	g_TaktSoftIntTrigVal = 0u;
	g_TaktSoftIntClrVal = 1u;
	g_TaktRiscvIsrTest = TAKT_RISCV_ISR_TEST_MIL;
	return false;
}

static void TickHandler(TimerDev_t *pTimer, int TrigNo, void *pContext)
{
	(void)pTimer;
	(void)TrigNo;
	(void)pContext;
	TaktKernelTickHandler();
}

void TaktOSTickInit(uint32_t KernClockHz, uint32_t TickHz,
	TaktOSTickClockSrc_t TickClockSrc, uint32_t TickPriority)
{
	TimerCfg_t cfg = {};
	uint32_t priority = TickPriority != 0u ? TickPriority : 1u;
	uint64_t period;
	uint64_t actual;
	uint64_t error;
	bool ready;

	(void)KernClockHz;
	(void)TickClockSrc;
	TaktOSDisableInterrupts();
	CLIC_INT_IE_REG(R9A02_CLIC_CTRL_BASE, R9A02_CLIC_ID_MSIP) = 0u;
	*g_TaktSoftIntReg = g_TaktSoftIntClrVal;
	if (TickHz == 0u)
	{
		for (;;)
		{
			__asm__ volatile ("wfi");
		}
	}
	if (priority > 31u)
	{
		priority = 31u;
	}
	cfg.DevNo = TimerGetHighFreqDevNo();
	cfg.ClkSrc = TIMER_CLKSRC_DEFAULT;
	/* 1000 counter ticks per scheduler tick, rounded by the Timer driver. */
	cfg.Freq = TickHz <= UINT32_MAX / 1000u ? TickHz * 1000u : 0u;
	cfg.IntPrio = (int)(2u + (priority - 1u) * 13u / 30u);
	period = (1000000000ULL + TickHz / 2u) / TickHz;
	ready = TimerInit(&s_TickTimer, &cfg);
	/* Some HAL timers enable global delivery during Init. The trigger is
	 * still disarmed; hold interrupts until the first task's mret. */
	TaktOSDisableInterrupts();
	if (ready)
	{
		actual = nsTimerEnableTrigger(&s_TickTimer, 0, period,
			TIMER_TRIG_TYPE_CONTINUOUS, TickHandler, NULL);
		error = actual > period ? actual - period : period - actual;
		ready = actual != 0u && s_TickTimer.Freq != 0u &&
			error <= (1000000000ULL + s_TickTimer.Freq - 1u) / s_TickTimer.Freq;
	}
	if (!ready)
	{
		/* Do not run a scheduler with a missing or out-of-range tick. */
		for (;;)
		{
			__asm__ volatile ("wfi");
		}
	}
	/* Level 1 is reserved for the deferred context switch. */
	ClicEnableSlotRaw(R9A02_CLIC_CTRL_BASE, R9A02_CLIC_ID_MSIP,
		CLIC_INT_ATTR_SHV_Msk, ClicCtlFromLevel(1u, R9A02_CLIC_NLBITS));
	__asm__ volatile ("fence iorw, iorw" ::: "memory");
}
