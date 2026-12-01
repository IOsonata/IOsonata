/**-------------------------------------------------------------------------
@file	timer_re01.cpp

@brief	Renesas RE01 timer class implementation

This generic implementation combines all available core timer in to one
device list. Each timer is indexed by DevNo starting from 0..max. Indexing
low frequency timer to high frequency.

For example MCU having 2 low frequency timers and 4 high frequency timers
are indexed as follow:

DevNo : 0..1 are low frequency timers
DevNo : 2..5 are high frequency timers

There are 2 ways to determine the start DevNo for high frequency timer

int HFreqDevNoStart = TimerGetLowFreqDevCount();
int HFreqDevNoStart = TimerGetHighFreqDevNo();

NOTE: In this Renesas RE01 implementation :

DevNo : 0..1 are AGTs
DevNo : 2 is TMR01 (16 bits linked)
DevNo : 3..4 are GPT0..1 (32 bits)
DevNo : 5..8 are GPT2..5 (16 bits)

@author	Hoang Nguyen Hoan
@date	Feb. 3, 2022

@license

MIT License

Copyright (c) 2022 I-SYST inc. All rights reserved.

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
#include "re01xxx.h"

#include "timer_re01.h"
#include "interrupt_re01.h"
#include "coredev/interrupt.h"

RE01_TimerData_t g_Re01TimerData[RE01_TIMER_MAXCNT] = {
	{.DevNo = 0, .pAgtReg = AGT0,	.IrqOvr = (IRQn_Type)-1, .IrqMatch = {(IRQn_Type)-1, (IRQn_Type)-1},},
	{.DevNo = 1, .pAgtReg1 = AGT1, .IrqOvr = (IRQn_Type)-1, .IrqMatch = {(IRQn_Type)-1, (IRQn_Type)-1},},
	{.DevNo = 2, .pTmrReg = TMR01, .IrqOvr = (IRQn_Type)-1, .IrqMatch = {(IRQn_Type)-1, (IRQn_Type)-1},},
	{.DevNo = 3, .pGptReg = GPT320, .IrqOvr = (IRQn_Type)-1},
	{.DevNo = 4, .pGptReg = GPT321, .IrqOvr = (IRQn_Type)-1},
	{.DevNo = 5, .pGptReg = (GPT320_Type*)GPT162, .IrqOvr = (IRQn_Type)-1},
	{.DevNo = 6, .pGptReg = (GPT320_Type*)GPT163, .IrqOvr = (IRQn_Type)-1},
	{.DevNo = 7, .pGptReg = (GPT320_Type*)GPT164, .IrqOvr = (IRQn_Type)-1},
	{.DevNo = 8, .pGptReg = (GPT320_Type*)GPT165, .IrqOvr = (IRQn_Type)-1},
};

// Setup time of a delay on each timer in nsec, DevNo order: TimerInit sets it
// in TimerDev_t nsSetup. TimerTest prints the value of each timer. 0 until
// measured.
static const int32_t s_TimerSetup[RE01_TIMER_MAXCNT] = { 0 };

static uint32_t s_TimerModuleGates;

bool Re01TimerClockEnable(RE01_TimerData_t *pDev)
{
	uint32_t state = DisableInterrupt();
	bool ready;

	if (!pDev->ClockHeld)
	{
		pDev->ClockHeld = pDev->LowClock ? SystemLowFreqClockEnable() : SystemHighFreqClockEnable();
	}
	ready = pDev->ClockHeld;
	EnableInterrupt(state);
	return ready;
}

void Re01TimerClockDisable(RE01_TimerData_t *pDev)
{
	uint32_t state = DisableInterrupt();

	if (pDev->ClockHeld)
	{
		if (pDev->LowClock)
		{
			SystemLowFreqClockDisable();
		}
		else
		{
			SystemHighFreqClockDisable();
		}
		pDev->ClockHeld = false;
	}
	EnableInterrupt(state);
}

static uint32_t TimerModuleMask(int DevNo)
{
	if (DevNo < RE01_TIMER_AGT_CNT)
	{
		return MSTP_MSTPCRD_MSTPD3_Msk >> DevNo;
	}
	if (DevNo == RE01_TIMER_AGT_CNT)
	{
		return MSTP_MSTPCRD_MSTPD1_Msk;
	}

	return DevNo < RE01_TIMER_GPT_DEVNO + 2 ? MSTP_MSTPCRD_MSTPD5_Msk : MSTP_MSTPCRD_MSTPD6_Msk;
}

static bool TimerRunning(const RE01_TimerData_t *pDev)
{
	if (pDev->DevNo < RE01_TIMER_AGT_CNT)
	{
		return (pDev->pAgtReg->AGTCR & AGT0_AGTCR_TSTART_Msk) != 0;
	}
	if (pDev->DevNo == RE01_TIMER_AGT_CNT)
	{
		return TMR1->TCCR != 0;
	}

	return (pDev->pGptReg->GTCR & GPT320_GTCR_CST_Msk) != 0;
}

static bool Re01TimerPowerOff(TimerDev_t *pTimer)
{
	uint32_t state = DisableInterrupt();
	RE01_TimerData_t *dev = Re01TimerData(pTimer);
	uint32_t mask;

	if (dev == NULL)
	{
		EnableInterrupt(state);
		return false;
	}

	mask = TimerModuleMask(dev->DevNo);
	pTimer->Disable(pTimer);
	for (int i = 0; i < pTimer->GetMaxTrigger(pTimer); i++)
	{
		pTimer->DisableTrigger(pTimer, i);
	}
	Re01UnregisterIntHandler(dev->IrqOvr);
	dev->IrqOvr = (IRQn_Type)-1;
	if (dev->DevNo < RE01_TIMER_AGT_CNT && !dev->WakeWasEnabled)
	{
		ICU->WUPEN &= ~(ICU_WUPEN_AGT0CAWUPEN_Msk >> dev->DevNo);
	}
	dev->pTimer = NULL;
	pTimer->Freq = 0;
	pTimer->nsPeriod = 0;
	pTimer->Rollover = 0;
	pTimer->LastCount = 0;

	if (s_TimerModuleGates & mask)
	{
		for (int i = 0; i < RE01_TIMER_MAXCNT; i++)
		{
			if (g_Re01TimerData[i].pTimer && TimerModuleMask(i) == mask)
			{
				EnableInterrupt(state);
				return true;
			}
		}
		MSTP->MSTPCRD |= mask;
		s_TimerModuleGates &= ~mask;
	}
	EnableInterrupt(state);
	return true;
}

bool TimerInit(TimerDev_t * const pTimer, const TimerCfg_t * const pCfg)
{
	if (pTimer == NULL || pCfg == NULL)
	{
		return false;
	}

	if (pCfg->DevNo < 0 || pCfg->DevNo >= RE01_TIMER_MAXCNT ||
		pCfg->ClkSrc < TIMER_CLKSRC_DEFAULT || pCfg->ClkSrc >= TIMER_CLKSRC_EXT ||
		pCfg->bTickInt)
	{
		return false;
	}

	RE01_TimerData_t *dev = &g_Re01TimerData[pCfg->DevNo];
	uint32_t state = DisableInterrupt();
	if (dev->pTimer && dev->pTimer != pTimer)
	{
		EnableInterrupt(state);
		return false;
	}
	for (int i = 0; i < RE01_TIMER_MAXCNT; i++)
	{
		if (g_Re01TimerData[i].pTimer == pTimer)
		{
			if (TimerRunning(&g_Re01TimerData[i]))
			{
				EnableInterrupt(state);
				return false;
			}
			Re01TimerPowerOff(pTimer);
			break;
		}
	}
	uint32_t mask = TimerModuleMask(dev->DevNo);
	s_TimerModuleGates |= MSTP->MSTPCRD & mask;
	MSTP->MSTPCRD &= ~mask;
	dev->LowClock = dev->DevNo < RE01_TIMER_AGT_CNT &&
		(pCfg->ClkSrc == TIMER_CLKSRC_DEFAULT || pCfg->ClkSrc == TIMER_CLKSRC_LFRC ||
		 pCfg->ClkSrc == TIMER_CLKSRC_LFXTAL);
	dev->WakeWasEnabled = dev->DevNo < RE01_TIMER_AGT_CNT &&
		(ICU->WUPEN & (ICU_WUPEN_AGT0CAWUPEN_Msk >> dev->DevNo));
	dev->pTimer = pTimer;
	dev->BaseFreq = 0;
	memset(dev->CC, 0, sizeof(dev->CC));
	memset(dev->Trigger, 0, sizeof(dev->Trigger));
	for (int i = 0; i < RE01_TIMER_CC_MAXCNT; i++)
	{
		dev->IrqMatch[i] = (IRQn_Type)-1;
	}
	bool result;

	if (pCfg->DevNo < RE01_TIMER_AGT_CNT)
	{
		result = Re01AgtInit(dev, pCfg);
	}
	else if (pCfg->DevNo < RE01_TIMER_GPT_DEVNO)
	{
		result = Re01TmrInit(dev, pCfg);
	}
	else
	{
		result = Re01GptInit(dev, pCfg);
	}
	pTimer->PowerOff = Re01TimerPowerOff;
	pTimer->nsSetup = s_TimerSetup[pCfg->DevNo];
	if (!result)
	{
		Re01TimerPowerOff(pTimer);
	}
	EnableInterrupt(state);
	return result;
}

int TimerGetLowFreqDevCount()
{
	return RE01_TIMER_AGT_CNT;
}

int TimerGetHighFreqDevCount()
{
	return RE01_TIMER_TMR_CNT + RE01_TIMER_GPT_CNT;
}

int TimerGetHighFreqDevNo()
{
	return RE01_TIMER_AGT_CNT;
}

// The AGT, TMR and GPT drivers have no external trigger
bool TimerEnableExtTrigger(TimerDev_t * const pTimer, int TrigDevNo, TIMER_EXTTRIG_SENSE Sense)
{
	(void)pTimer;
	(void)TrigDevNo;
	(void)Sense;

	return false;
}

void TimerDisableExtTrigger(TimerDev_t * const pTimer)
{
	(void)pTimer;
}

