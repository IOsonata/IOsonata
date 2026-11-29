/**-------------------------------------------------------------------------
@file	timer_lpcxx.cpp

@brief	Shared LPC CTIMER count, frequency and trigger implementation.

@author	Hoang Nguyen Hoan
@date	Oct. 12, 2026

@license

MIT License

Copyright (c) 2026, I-SYST inc., all rights reserved

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

----------------------------------------------------------------------------*/
#include <stddef.h>
#include <stdint.h>
#include "timer_lpcxx.h"
#include "coredev/interrupt.h"
#include "coredev/system_core_clock.h"

static LpcTimer_t *LpcTimerData(TimerDev_t * const pTimer);
static uint64_t LpcTimerCount(LpcTimer_t * const pDev);
static uint64_t LpcTimerTicks(uint32_t Freq, uint64_t nsPeriod);
static uint64_t LpcTimerTickNs(uint32_t Freq, uint64_t Ticks);
static void LpcTimerArm(LpcTimer_t * const pDev, int TrigNo);
static void LpcTimerResetCounter(LpcTimer_t * const pDev);
static bool LpcTimerRun(LpcTimer_t * const pDev, bool bRun);
static void LpcTimerRelease(LpcTimer_t * const pDev);

static void LpcTimerDisable(TimerDev_t * const pTimer);
static bool LpcTimerEnable(TimerDev_t * const pTimer);
static void LpcTimerReset(TimerDev_t * const pTimer);
static uint64_t LpcTimerGetTickCount(TimerDev_t * const pTimer);
static uint32_t LpcTimerSetFrequency(TimerDev_t * const pTimer, uint32_t Freq);
static int LpcTimerGetMaxTrigger(TimerDev_t * const pTimer);
static int LpcTimerFindAvailTrigger(TimerDev_t * const pTimer);
static void LpcTimerDisableTrigger(TimerDev_t * const pTimer, int TrigNo);
static uint64_t LpcTimerEnableTrigger(TimerDev_t * const pTimer, int TrigNo, uint64_t nsPeriod,
										   TIMER_TRIG_TYPE Type, TimerTrigEvtHandler_t const Handler,
										   void * const pContext);
static bool LpcTimerPowerOff(TimerDev_t * const pTimer);

static LpcTimer_t *LpcTimerData(TimerDev_t * const pTimer)
{
	if (pTimer == NULL || pTimer->DevNo < 0 || pTimer->DevNo >= g_LpcTimerCount ||
		g_LpcTimer[pTimer->DevNo].pTimer != pTimer)
	{
		return NULL;
	}

	return &g_LpcTimer[pTimer->DevNo];
}

// 64 bit count. Called with interrupts disabled. A counter value lower than
// the last one read is a wrap, the match 3 interrupt reads it at least twice
// per counter cycle.
static uint64_t LpcTimerCount(LpcTimer_t * const pDev)
{
	TimerDev_t *t = pDev->pTimer;
	uint32_t tc = pDev->pReg->TC & pDev->CounterMask;

	if (tc < t->LastCount)
	{
		t->Rollover += ((uint64_t)pDev->CounterMask + 1U);
	}
	t->LastCount = tc;

	return t->Rollover + tc;
}

// Ticks of a period, rounded to the nearest tick and at least
// LPC_TIMER_TICKS_MIN
static uint64_t LpcTimerTicks(uint32_t Freq, uint64_t nsPeriod)
{
	uint32_t ns;
	uint64_t seconds = Div64By32(nsPeriod, 1000000000U, &ns);
	uint64_t fraction = Div64By32(Mul32To64(ns, Freq) + 500000000U, 1000000000U, NULL);
	uint64_t high = 0U;
	uint64_t ticks = INT64_MAX;

	// Product from the two words of the seconds, no division for the limit.
	// It is above INT64_MAX from 2^31 in the upper word or when the sum wraps.
	if ((seconds >> 32) != 0U)
	{
		high = Mul32To64((uint32_t)(seconds >> 32), Freq);
	}
	if (high < 0x80000000U)
	{
		high <<= 32;
		ticks = high + Mul32To64((uint32_t)seconds, Freq);
		ticks = ticks >= high && ticks <= (uint64_t)INT64_MAX - fraction ? ticks + fraction : (uint64_t)INT64_MAX;
	}

	return ticks < LPC_TIMER_TICKS_MIN ? LPC_TIMER_TICKS_MIN : ticks;
}

static uint64_t LpcTimerTickNs(uint32_t Freq, uint64_t Ticks)
{
	uint32_t rem;
	uint64_t seconds = Div64By32(Ticks, Freq, &rem);
	uint64_t fraction = Div64By32(Mul32To64(rem, 1000000000U) + Freq / 2U, Freq, NULL);

	// Below 2^32 seconds the nsec fit 64 bits. Above UINT64_MAX past
	// UINT64_MAX / 10^9 seconds, or at it with a fraction above the
	// remainder: the fraction is at most 10^9.
	if ((seconds >> 32) == 0U)
	{
		return Mul32To64((uint32_t)seconds, 1000000000U) + fraction;
	}
	if (seconds > UINT64_MAX / 1000000000U ||
		(seconds == UINT64_MAX / 1000000000U && fraction > UINT64_MAX % 1000000000U))
	{
		return UINT64_MAX;
	}
	return Mul64(seconds, 1000000000U) + fraction;
}

// Program the match register of a trigger. Called with interrupts disabled.
static void LpcTimerArm(LpcTimer_t * const pDev, int TrigNo)
{
	LpcTimerReg_t *reg = pDev->pReg;
	uint32_t mcr = LPC_TIMER_MATCH_INT << (TrigNo * LPC_TIMER_MCR_BITS);

	reg->MCR &= ~mcr;
	reg->IR = LPC_TIMER_MATCH_FLAG << TrigNo;
	*LpcTimerMatchReg(reg, (unsigned)TrigNo) = (uint32_t)pDev->Trig[TrigNo].Deadline & pDev->CounterMask;
	reg->MCR |= mcr;

	// A deadline that passed while the match register was written would only
	// match after a full counter cycle. It goes through the interrupt now.
	if ((reg->TCR & LPC_TIMER_ENABLE) && LpcTimerCount(pDev) >= pDev->Trig[TrigNo].Deadline)
	{
		NVIC_SetPendingIRQ(pDev->IrqNo);
	}
}

// Counter to 0 and active triggers restarted for a full period. Called with
// interrupts disabled.
static void LpcTimerResetCounter(LpcTimer_t * const pDev)
{
	LpcTimerReg_t *reg = pDev->pReg;
	uint32_t tcr = reg->TCR & LPC_TIMER_ENABLE;

	// The read back makes sure the reset is taken before it is released,
	// also through the async APB bridge.
	reg->TCR = LPC_TIMER_RESET;
	(void)reg->TCR;
	*LpcTimerMatchReg(reg, LPC_TIMER_WRAP_MR) = ((pDev->CounterMask >> 1) + 1U);
	reg->IR = LPC_TIMER_MATCH_FLAGS;
	NVIC_ClearPendingIRQ(pDev->IrqNo);

	pDev->pTimer->Rollover = 0;
	pDev->pTimer->LastCount = 0;
	pDev->Epoch++;

	for (int i = 0; i < LPC_TIMER_TRIG_MAX; i++)
	{
		if (pDev->Trig[i].bActive)
		{
			pDev->Trig[i].Deadline = pDev->Trig[i].Ticks;
			LpcTimerArm(pDev, i);
		}
	}
	reg->TCR = tcr;
}

void LpcTimerIrqHandler(LpcTimer_t * const pDev)
{
	TimerDev_t *t = pDev->pTimer;
	LpcTimerReg_t *reg = pDev->pReg;

	if (t == NULL)
	{
		return;
	}

	uint32_t state = DisableInterrupt();
	uint32_t ir = reg->IR & LPC_TIMER_MATCH_FLAGS;
	bool wrap = false;

	reg->IR = ir;

	if (ir & (LPC_TIMER_MATCH_FLAG << LPC_TIMER_WRAP_MR))
	{
		// Match 3 alternates between the counter middle and 0, the match at 0
		// is the wrap.
		wrap = *LpcTimerMatchReg(reg, LPC_TIMER_WRAP_MR) == 0U;
		*LpcTimerMatchReg(reg, LPC_TIMER_WRAP_MR) = (*LpcTimerMatchReg(reg, LPC_TIMER_WRAP_MR) +
										 ((pDev->CounterMask >> 1) + 1U)) & pDev->CounterMask;
		(void)LpcTimerCount(pDev);
	}

	uint32_t epoch = pDev->Epoch;

	EnableInterrupt(state);

	if (wrap && t->EvtHandler)
	{
		t->EvtHandler(t, TIMER_EVT_COUNTER_OVR);
	}

	for (int i = 0; i < LPC_TIMER_TRIG_MAX; i++)
	{
		state = DisableInterrupt();

		// A handler may have reset the counter or stopped the timer
		if (epoch != pDev->Epoch || (reg->TCR & LPC_TIMER_ENABLE) == 0)
		{
			EnableInterrupt(state);

			return;
		}

		LpcTimerTrig_t *tr = &pDev->Trig[i];
		uint64_t now = LpcTimerCount(pDev);

		// A match on the low counter bits of a deadline more than one counter
		// cycle away is not the trigger yet.
		if (tr->bActive == false || now < tr->Deadline)
		{
			EnableInterrupt(state);
			continue;
		}

		TimerTrig_t info = tr->Info;

		if (info.Type == TIMER_TRIG_TYPE_SINGLE)
		{
			LpcTimerDisableTrigger(t, i);
		}
		else
		{
			// Same phase, periods missed are reported once. The division only
			// when a period or more was missed.
			uint64_t late = now - tr->Deadline;

			tr->Deadline += late < tr->Ticks ? tr->Ticks : NextMultiple64(late, tr->Ticks);
			LpcTimerArm(pDev, i);
		}

		EnableInterrupt(state);

		// Trigger handler first, then the event handler, as the other timer ports
		if (info.Handler)
		{
			info.Handler(t, i, info.pContext);
		}
		if (t->EvtHandler)
		{
			t->EvtHandler(t, TIMER_EVT_TRIGGER(i));
		}
	}
}

// Counter on with the high frequency clock requested, or off with the
// request released. Called with interrupts disabled.
static bool LpcTimerRun(LpcTimer_t * const pDev, bool bRun)
{
	if (bRun)
	{
		if (!pDev->bClock)
		{
			pDev->bClock = SystemHighFreqClockEnable();
			if (!pDev->bClock)
			{
				return false;
			}
		}
		pDev->pReg->TCR |= LPC_TIMER_ENABLE;
		NVIC_EnableIRQ(pDev->IrqNo);
		pDev->bRunning = true;
	}
	else
	{
		pDev->pReg->TCR &= ~LPC_TIMER_ENABLE;
		NVIC_DisableIRQ(pDev->IrqNo);
		pDev->bRunning = false;
		if (pDev->bClock)
		{
			SystemHighFreqClockDisable();
			pDev->bClock = false;
		}
	}

	return true;
}

// Counter stopped, interrupts and triggers off, timer clock off and the CTIMER
// free for Init. Called with interrupts disabled.
static void LpcTimerRelease(LpcTimer_t * const pDev)
{
	TimerDev_t *t = pDev->pTimer;

	(void)LpcTimerRun(pDev, false);
	pDev->pReg->MCR = 0;
	pDev->pReg->IR = LPC_TIMER_MATCH_FLAGS;
	NVIC_ClearPendingIRQ(pDev->IrqNo);
	for (int i = 0; i < LPC_TIMER_TRIG_MAX; i++)
	{
		pDev->Trig[i].bActive = false;
	}
	LpcTimerClockDisable(pDev);
	pDev->pTimer = NULL;
	if (t != NULL)
	{
		t->PowerOff = NULL;
		t->DevNo = -1;
		t->Freq = 0;
	}
}

// Counter stopped, count and trigger deadlines kept
static void LpcTimerDisable(TimerDev_t * const pTimer)
{
	LpcTimer_t *dev = LpcTimerData(pTimer);

	if (dev == NULL)
	{
		return;
	}

	uint32_t state = DisableInterrupt();

	(void)LpcTimerRun(dev, false);

	EnableInterrupt(state);
}

static bool LpcTimerEnable(TimerDev_t * const pTimer)
{
	LpcTimer_t *dev = LpcTimerData(pTimer);
	bool running;

	if (dev == NULL)
	{
		return false;
	}

	uint32_t state = DisableInterrupt();

	running = LpcTimerRun(dev, true);

	EnableInterrupt(state);

	return running;
}

// Power down: Init is needed to use the CTIMER again
static bool LpcTimerPowerOff(TimerDev_t * const pTimer)
{
	LpcTimer_t *dev;
	uint32_t state;

	state = DisableInterrupt();
	dev = LpcTimerData(pTimer);
	if (dev == NULL)
	{
		EnableInterrupt(state);

		return false;
	}
	LpcTimerRelease(dev);
	EnableInterrupt(state);

	return true;
}

static void LpcTimerReset(TimerDev_t * const pTimer)
{
	LpcTimer_t *dev = LpcTimerData(pTimer);

	if (dev == NULL)
	{
		return;
	}

	uint32_t state = DisableInterrupt();

	LpcTimerResetCounter(dev);

	EnableInterrupt(state);
}

static uint64_t LpcTimerGetTickCount(TimerDev_t * const pTimer)
{
	LpcTimer_t *dev = LpcTimerData(pTimer);

	if (dev == NULL)
	{
		return 0;
	}

	uint32_t state = DisableInterrupt();
	uint64_t count = LpcTimerCount(dev);

	EnableInterrupt(state);

	return count;
}

// Closest frequency from the prescaler, 0 selects the base clock. The
// counter is reset, active triggers keep their period in time.
static uint32_t LpcTimerSetFrequency(TimerDev_t * const pTimer, uint32_t Freq)
{
	LpcTimer_t *dev = LpcTimerData(pTimer);

	if (dev == NULL)
	{
		return 0;
	}

	uint32_t base = LpcTimerBaseFreq(dev);

	if (base == 0)
	{
		return 0;
	}

	// Public frequencies are integer Hz. Keep at least 1 Hz representable:
	// the divider is at most the base clock, it fits 32 bits.
	uint32_t maxdiv = dev->PrescalerMax >= base ? base : dev->PrescalerMax + 1U;
	uint32_t div = Freq == 0 ? 1U : base / Freq;

	if (div < 1U)
	{
		div = 1U;
	}
	if (div > maxdiv)
	{
		div = maxdiv;
	}
	if (Freq != 0 && div < maxdiv)
	{
		uint64_t product = Mul32To64(Freq, div);
		uint64_t error = product > base ? product - base : base - product;
		uint64_t nextproduct = Mul32To64(Freq, div + 1U);
		uint64_t nexterror = nextproduct > base ? nextproduct - base : base - nextproduct;

		if (Mul64(nexterror, div) < Mul64(error, div + 1U))
		{
			div++;
		}
	}

	uint32_t freq = base / div;
	uint32_t state = DisableInterrupt();

	uint32_t running = dev->pReg->TCR & LPC_TIMER_ENABLE;

	dev->pReg->TCR = 0;
	dev->pReg->PR = div - 1U;
	pTimer->Freq = freq;
	pTimer->nsPeriod = (1000000000U + freq / 2U) / freq;

	for (int i = 0; i < LPC_TIMER_TRIG_MAX; i++)
	{
		if (dev->Trig[i].bActive)
		{
			dev->Trig[i].Ticks = LpcTimerTicks(freq, dev->Trig[i].Info.nsPeriod);
			dev->Trig[i].Info.nsPeriod = LpcTimerTickNs(freq, dev->Trig[i].Ticks);
		}
	}

	LpcTimerResetCounter(dev);
	dev->pReg->TCR = running;

	EnableInterrupt(state);

	return freq;
}

static int LpcTimerGetMaxTrigger(TimerDev_t * const pTimer)
{
	return LpcTimerData(pTimer) != NULL ? LPC_TIMER_TRIG_MAX : 0;
}

static int LpcTimerFindAvailTrigger(TimerDev_t * const pTimer)
{
	LpcTimer_t *dev = LpcTimerData(pTimer);

	if (dev == NULL)
	{
		return -1;
	}

	uint32_t state = DisableInterrupt();
	int idx = -1;

	for (int i = 0; i < LPC_TIMER_TRIG_MAX; i++)
	{
		if (dev->Trig[i].bActive == false)
		{
			idx = i;
			break;
		}
	}

	EnableInterrupt(state);

	return idx;
}

static void LpcTimerDisableTrigger(TimerDev_t * const pTimer, int TrigNo)
{
	LpcTimer_t *dev = LpcTimerData(pTimer);

	if (dev == NULL || TrigNo < 0 || TrigNo >= LPC_TIMER_TRIG_MAX)
	{
		return;
	}

	uint32_t state = DisableInterrupt();

	dev->Trig[TrigNo].bActive = false;
	dev->pReg->MCR &= ~(LPC_TIMER_MATCH_INT << (TrigNo * LPC_TIMER_MCR_BITS));
	dev->pReg->IR = LPC_TIMER_MATCH_FLAG << TrigNo;

	EnableInterrupt(state);
}

// The period is the closest number of ticks, at least
// LPC_TIMER_TICKS_MIN. Returns the actual period in nsec.
static uint64_t LpcTimerEnableTrigger(TimerDev_t * const pTimer, int TrigNo, uint64_t nsPeriod,
										   TIMER_TRIG_TYPE Type, TimerTrigEvtHandler_t const Handler,
										   void * const pContext)
{
	LpcTimer_t *dev = LpcTimerData(pTimer);

	if (dev == NULL || TrigNo < 0 || TrigNo >= LPC_TIMER_TRIG_MAX || pTimer->Freq == 0 ||
		(Type != TIMER_TRIG_TYPE_SINGLE && Type != TIMER_TRIG_TYPE_CONTINUOUS))
	{
		return 0;
	}

	uint64_t ticks = LpcTimerTicks(pTimer->Freq, nsPeriod);
	uint64_t actual = LpcTimerTickNs(pTimer->Freq, ticks);
	uint32_t state = DisableInterrupt();
	LpcTimerTrig_t *tr = &dev->Trig[TrigNo];

	tr->Info.Type = Type;
	tr->Info.nsPeriod = actual;
	tr->Info.Handler = Handler;
	tr->Info.pContext = pContext;
	tr->Ticks = ticks;
	tr->Deadline = LpcTimerCount(dev) + ticks;
	tr->bActive = true;
	LpcTimerArm(dev, TrigNo);

	EnableInterrupt(state);

	return actual;
}

// Capture inputs are not supported as external trigger
void TimerDisableExtTrigger(TimerDev_t * const pTimer)
{
	(void)pTimer;
}

bool TimerEnableExtTrigger(TimerDev_t * const pTimer, int TrigDevNo, TIMER_EXTTRIG_SENSE Sense)
{
	(void)pTimer;
	(void)TrigDevNo;
	(void)Sense;

	return false;
}

/**
 * @brief	Timer initialization.
 *
 * Clock source TIMER_CLKSRC_DEFAULT only, no tick interrupt. A CTIMER held by
 * another Timer object stays with it until its PowerOff. A running timer is
 * disabled before Init. Init of a Timer object that holds a CTIMER powers that
 * one off first.
 */
bool TimerInit(TimerDev_t * const pTimer, const TimerCfg_t * const pCfg)
{
	LpcTimer_t *dev;
	uint32_t state;
	int priority;
	int maxprio;

	if (pTimer == NULL || pCfg == NULL || pCfg->DevNo < 0 || pCfg->DevNo >= g_LpcTimerCount ||
		pCfg->ClkSrc != TIMER_CLKSRC_DEFAULT || pCfg->bTickInt)
	{
		return false;
	}

	dev = &g_LpcTimer[pCfg->DevNo];
	if (LpcTimerBaseFreq(dev) == 0)
	{
		return false;
	}
	state = DisableInterrupt();

	if (dev->pTimer != NULL && dev->pTimer != pTimer)
	{
		EnableInterrupt(state);

		return false;
	}
	for (int i = 0; i < g_LpcTimerCount; i++)
	{
		if (g_LpcTimer[i].pTimer == pTimer && g_LpcTimer[i].bRunning)
		{
			EnableInterrupt(state);

			return false;
		}
	}
	for (int i = 0; i < g_LpcTimerCount; i++)
	{
		if (g_LpcTimer[i].pTimer == pTimer)
		{
			LpcTimerRelease(&g_LpcTimer[i]);
		}
	}

	NVIC_DisableIRQ(dev->IrqNo);

	LpcTimerClockEnable(dev);

	for (int i = 0; i < LPC_TIMER_TRIG_MAX; i++)
	{
		dev->Trig[i].bActive = false;
	}

	dev->pTimer = pTimer;
	dev->bRunning = false;

	pTimer->DevNo = pCfg->DevNo;
	pTimer->nsSetup = g_LpcTimerSetup[pCfg->DevNo];
	pTimer->EvtHandler = pCfg->EvtHandler;
	pTimer->Rollover = 0;
	pTimer->LastCount = 0;
	pTimer->Disable = LpcTimerDisable;
	pTimer->PowerOff = LpcTimerPowerOff;
	pTimer->Enable = LpcTimerEnable;
	pTimer->Reset = LpcTimerReset;
	pTimer->GetTickCount = LpcTimerGetTickCount;
	pTimer->SetFrequency = LpcTimerSetFrequency;
	pTimer->GetMaxTrigger = LpcTimerGetMaxTrigger;
	pTimer->FindAvailTrigger = LpcTimerFindAvailTrigger;
	pTimer->DisableTrigger = LpcTimerDisableTrigger;
	pTimer->EnableTrigger = LpcTimerEnableTrigger;

	// Timer mode, no match action other than the match 3 interrupt
	dev->pReg->TCR = 0;
	dev->pReg->CTCR = 0;
	dev->pReg->MCR = LPC_TIMER_MATCH_INT << (LPC_TIMER_WRAP_MR * LPC_TIMER_MCR_BITS);
	dev->pReg->CCR = 0;
	dev->pReg->EMR = 0;
	LpcTimerDisablePwm(dev->pReg);

	if (LpcTimerSetFrequency(pTimer, pCfg->Freq) == 0)
	{
		LpcTimerRelease(dev);
		EnableInterrupt(state);

		return false;
	}

	priority = pCfg->IntPrio;
	maxprio = (1U << __NVIC_PRIO_BITS) - 1U;
	if (priority < 0)
	{
		priority = 0;
	}
	else if (priority > maxprio)
	{
		priority = maxprio;
	}
	NVIC_ClearPendingIRQ(dev->IrqNo);
	NVIC_SetPriority(dev->IrqNo, (uint32_t)priority);
	if (!LpcTimerRun(dev, true))
	{
		LpcTimerRelease(dev);
		EnableInterrupt(state);

		return false;
	}

	EnableInterrupt(state);

	return true;
}

int TimerGetLowFreqDevCount(void)
{
	return 0;
}

int TimerGetHighFreqDevCount(void)
{
	return g_LpcTimerCount;
}

int TimerGetHighFreqDevNo(void)
{
	return 0;
}

