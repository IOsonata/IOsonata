/**-------------------------------------------------------------------------
@file	timer_esp32.cpp

@brief	ESP32 C-series Timer Group implementation for IOsonata Timer.

C2 also exposes SYSTIMER unit 1 with comparator 2 as DevNo 1. System Core
keeps unit 0. The independent timer lets applications measure TIMG0 and
use sDelay through the same Timer API.

@author	IOsonata contributors
@date	Nov. 8, 2026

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
#include <stdint.h>
#include <stddef.h>

#include "esp32xx.h"
#include "interrupt_esp32.h"
#include "coredev/interrupt.h"
#include "coredev/timer.h"

// Timer Group source IDs and clock selectors: ESP-IDF v5.5.1 soc/hal headers.
#if defined(ESP32C2)
#define ESP32_TIMG_COUNT		1
#define ESP32_TIMER_APB_HZ		40000000UL
static const uint32_t s_TimerBases[] = { ESP32_TIMG0_BASE };
static const uint32_t s_TimerSources[] = { 23 };
#else
#define ESP32_TIMG_COUNT		2
#define ESP32_TIMER_APB_HZ		80000000UL
static const uint32_t s_TimerBases[] = { ESP32_TIMG0_BASE, ESP32_TIMG1_BASE };
#if defined(ESP32C3)
static const uint32_t s_TimerSources[] = { 32, 34 };
// ESP32-C3 TimerTest at 160 MHz, in ns for TIMG0 and TIMG1.
static const int32_t s_TimerSetup[ESP32_TIMG_COUNT] = { 53000, 16325 };
#elif defined(ESP32C5)
static const uint32_t s_TimerSources[] = { 57, 59 };
#define ESP32_TIMER_PCR_OFFSET	0x54UL
#define ESP32_TIMER_PCR_SEL		2UL
#elif defined(ESP32C6)
static const uint32_t s_TimerSources[] = { 51, 54 };
// ESP32-C6 TimerTest at 160 MHz, in ns for TIMG0 and TIMG1.
static const int32_t s_TimerSetup[ESP32_TIMG_COUNT] = { 47025, 23200 };
#define ESP32_TIMER_PCR_OFFSET	0x3CUL
#define ESP32_TIMER_PCR_SEL		1UL
#elif defined(ESP32C61)
static const uint32_t s_TimerSources[] = { 46, 49 };
#define ESP32_TIMER_PCR_OFFSET	0x40UL
#define ESP32_TIMER_PCR_SEL		2UL
#else
#error "Timer Group implementation requires ESP32C2/C3/C5/C6/C61"
#endif
#endif
#define ESP32_TIMER_MIN_DIV		2UL
#define ESP32_TIMER_MAX_DIV		65536UL
#define ESP32_TIMER_MIN_TICKS	4ULL
#define ESP32_TIMER_MAX_TICKS	((1ULL << 54) - 1ULL)

#define ESP32_T0_CONFIG		0x000UL
#define ESP32_T0_LO			0x004UL
#define ESP32_T0_HI			0x008UL
#define ESP32_T0_UPDATE		0x00CUL
#define ESP32_T0_ALARM_LO		0x010UL
#define ESP32_T0_ALARM_HI		0x014UL
#define ESP32_T0_LOAD_LO		0x018UL
#define ESP32_T0_LOAD_HI		0x01CUL
#define ESP32_T0_LOAD		0x020UL
#define ESP32_T0_INT_ENA		0x070UL
#define ESP32_T0_INT_ST		0x078UL
#define ESP32_T0_INT_CLR		0x07CUL

#define ESP32_T0_ALARM_EN		(1UL << 10)
#define ESP32_T0_DIVCNT_RST	(1UL << 12)
#define ESP32_T0_DIV_SHIFT	13
#define ESP32_T0_DIV_MASK		(0xFFFFUL << ESP32_T0_DIV_SHIFT)
#define ESP32_T0_INCREASE		(1UL << 30)
#define ESP32_T0_ENABLE		(1UL << 31)
#define ESP32_T0_UPDATE_TRIG	(1UL << 31)
#define ESP32_T0_INT_BIT		1UL

// CPU inputs 10/11 are available on all supported chips and do not overlap
// the UART or GPIO allocations. Input 6 is the disabled route on most chips.
#define ESP32_TIMER_CPUINT		10UL

#if defined(ESP32C2)
#define ESP32_TIMER_DEV_COUNT		(ESP32_TIMG_COUNT + 1)
#define ESP32_ST_CONF			0x00UL
#define ESP32_ST_UNIT1_OP		0x08UL
#define ESP32_ST_UNIT1_LOAD_HI	0x14UL
#define ESP32_ST_UNIT1_LOAD_LO	0x18UL
#define ESP32_ST_TARGET2_HI	0x2CUL
#define ESP32_ST_TARGET2_LO	0x30UL
#define ESP32_ST_TARGET2_CONF	0x3CUL
#define ESP32_ST_UNIT1_HI		0x48UL
#define ESP32_ST_UNIT1_LO		0x4CUL
#define ESP32_ST_COMP2_LOAD	0x58UL
#define ESP32_ST_UNIT1_LOAD	0x60UL
#define ESP32_ST_INT_ENA		0x64UL
#define ESP32_ST_INT_CLR		0x6CUL
#define ESP32_ST_INT_ST		0x70UL
#define ESP32_ST_CLOCK_EN		(1UL << 31)
#define ESP32_ST_UNIT1_EN		(1UL << 29)
#define ESP32_ST_UNIT1_STALL	(3UL << 25)
#define ESP32_ST_TARGET2_EN	(1UL << 22)
#define ESP32_ST_UPDATE		(1UL << 30)
#define ESP32_ST_VALID		(1UL << 29)
#define ESP32_ST_TARGET_UNIT1	(1UL << 31)
#define ESP32_ST_INT_BIT		(1UL << 2)
#define ESP32_ST_SOURCE		28UL
#define ESP32_ST_CPUINT		11UL
#define ESP32_ST_MAX_TICKS		((1ULL << 52) - 1ULL)
#else
#define ESP32_TIMER_DEV_COUNT		ESP32_TIMG_COUNT
#endif

typedef struct {
	TimerDev_t *pTimer;
	uint32_t Base;
	uint32_t Divider;
	uint32_t IrqSource;
	uint32_t CpuInt;
	bool Initializing;
	bool Running;
	bool TriggerActive;
	uint64_t TriggerTicks;
	uint64_t Deadline;
	TimerTrig_t TriggerInfo;
} Esp32TimerData_t;

static Esp32TimerData_t s_Timer[ESP32_TIMG_COUNT];
static uint32_t s_TimerGeneration[ESP32_TIMG_COUNT];

#if defined(ESP32C2)
typedef struct {
	TimerDev_t *pTimer;
	bool Initializing;
	bool Running;
	bool TriggerActive;
	uint64_t TriggerTicks;
	uint64_t Deadline;
	TimerTrig_t TriggerInfo;
} Esp32SysTimerData_t;

static Esp32SysTimerData_t s_SysTimer;
static uint32_t s_SysTimerGeneration;
#endif


#define Esp32Reg(Base, Offset) ESP32_REG32((Base) + (Offset))

static void Esp32Tg0Handler(void);
#if defined(ESP32C2)
static bool Esp32SysTimerInit(TimerDev_t *pTimer, const TimerCfg_t *pCfg);
#endif
#if ESP32_TIMG_COUNT > 1
static void Esp32Tg1Handler(void);
#endif

static const Esp32IrqHandler s_TimerHandlers[] = {
	Esp32Tg0Handler,
#if ESP32_TIMG_COUNT > 1
	Esp32Tg1Handler,
#endif
};

static void Esp32EnableTimerClock(int DevNo)
{
#if defined(ESP32C2) || defined(ESP32C3)
	uint32_t mask;

	mask = 1UL << (DevNo == 0 ? 13 : 15);
	ESP32_REG32(ESP32_SYSTEM_BASE + 0x10UL) |= mask;
	ESP32_REG32(ESP32_SYSTEM_BASE + 0x18UL) &= ~mask;
	Esp32Reg(s_TimerBases[DevNo], 0xFCUL) |= 1UL << 30;
#else
	uint32_t base;
	uint32_t config;

	base = ESP32_PCR_BASE + ESP32_TIMER_PCR_OFFSET + (uint32_t)DevNo * 12UL;
	config = ESP32_REG32(base);
	ESP32_REG32(base) = (config | 1UL) & ~2UL;
	config = ESP32_REG32(base + 4UL);
	config &= ~(3UL << 20);
	ESP32_REG32(base + 4UL) = config | (ESP32_TIMER_PCR_SEL << 20) | (1UL << 22);
#endif
}

static Esp32TimerData_t *Esp32Data(TimerDev_t *pTimer)
{
	Esp32TimerData_t *pData;

	if (pTimer == NULL || pTimer->DevNo < 0 ||
		pTimer->DevNo >= ESP32_TIMG_COUNT)
	{
		return NULL;
	}
	pData = &s_Timer[pTimer->DevNo];
	return pData->pTimer == pTimer && !pData->Initializing ? pData : NULL;
}

static uint64_t Esp32ReadCount(Esp32TimerData_t *pData)
{
	uint32_t high;
	uint32_t low;

	Esp32Reg(pData->Base, ESP32_T0_UPDATE) = ESP32_T0_UPDATE_TRIG;
	while (Esp32Reg(pData->Base, ESP32_T0_UPDATE) & ESP32_T0_UPDATE_TRIG)
	{
	}
	low = Esp32Reg(pData->Base, ESP32_T0_LO);
	high = Esp32Reg(pData->Base, ESP32_T0_HI) & 0x003FFFFFUL;
	pData->pTimer->LastCount = low;
	pData->pTimer->Rollover = (uint64_t)high << 32;
	return ((uint64_t)high << 32) | low;
}

static uint32_t Esp32ClockSelect(uint32_t Requested, uint32_t *pDivider)
{
	uint32_t div;
	uint32_t target;
	uint32_t upper;
	uint32_t lower;

	// C3 Timer Group uses APB. PCR targets select the independent 80 MHz PLL.
#if defined(ESP32C3)
	uint32_t source = SystemPeriphClockGet(0);
#else
	uint32_t source = ESP32_TIMER_APB_HZ;
#endif
	if (source < 2U)
	{
		return 0;
	}
	target = Requested == 0 ? source / 2 : Requested;
	div = source / target;
	if (div < ESP32_TIMER_MIN_DIV)
	{
		div = ESP32_TIMER_MIN_DIV;
	}
	if (div > ESP32_TIMER_MAX_DIV)
	{
		div = ESP32_TIMER_MAX_DIV;
	}
	if (div < ESP32_TIMER_MAX_DIV)
	{
		upper = source / div;
		lower = source / (div + 1);
		if (upper > target && target >= lower && upper - target > target - lower)
		{
			div++;
		}
	}
	*pDivider = div;
	return source / div;
}

static uint64_t Esp32PeriodToTicks(uint32_t Frequency, uint64_t nsPeriod,
										uint64_t *pTicks)
{
	uint64_t ticks;
	uint64_t maximum;

	if (Frequency == 0 || nsPeriod == 0)
	{
		return 0;
	}
	maximum = (UINT64_MAX / 1000000000ULL) * Frequency;
	maximum += ((UINT64_MAX % 1000000000ULL) * Frequency) / 1000000000ULL;
	if (maximum > ESP32_TIMER_MAX_TICKS)
	{
		maximum = ESP32_TIMER_MAX_TICKS;
	}
	if ((nsPeriod / 1000000000ULL) >
		ESP32_TIMER_MAX_TICKS / Frequency)
	{
		ticks = ESP32_TIMER_MAX_TICKS;
	}
	else
	{
		ticks = (nsPeriod / 1000000000ULL) * Frequency;
		ticks += ((nsPeriod % 1000000000ULL) * Frequency + 500000000ULL)
				 / 1000000000ULL;
	}
	if (ticks < ESP32_TIMER_MIN_TICKS)
	{
		ticks = ESP32_TIMER_MIN_TICKS;
	}
	if (ticks > maximum)
	{
		ticks = maximum;
	}
	*pTicks = ticks;
	return (ticks / Frequency) * 1000000000ULL +
		   ((ticks % Frequency) * 1000000000ULL + Frequency / 2) / Frequency;
}

static void Esp32ArmAlarm(Esp32TimerData_t *pData)
{
	uint32_t config;

	Esp32Reg(pData->Base, ESP32_T0_ALARM_LO) = (uint32_t)pData->Deadline;
	Esp32Reg(pData->Base, ESP32_T0_ALARM_HI) =
		(uint32_t)(pData->Deadline >> 32) & 0x003FFFFFUL;
	config = Esp32Reg(pData->Base, ESP32_T0_CONFIG);
	Esp32Reg(pData->Base, ESP32_T0_CONFIG) =
		config | ESP32_T0_ALARM_EN;
}

static void Esp32Run(Esp32TimerData_t *pData, bool Enable)
{
	uint32_t config;

	config = Esp32Reg(pData->Base, ESP32_T0_CONFIG);
	if (Enable)
	{
		Esp32Reg(pData->Base, ESP32_T0_INT_CLR) = ESP32_T0_INT_BIT;
		Esp32Reg(pData->Base, ESP32_T0_INT_ENA) |=
			ESP32_T0_INT_BIT;
		Esp32Reg(pData->Base, ESP32_T0_CONFIG) =
			config | ESP32_T0_ENABLE;
		pData->Running = true;
		if (pData->TriggerActive)
		{
			Esp32ArmAlarm(pData);
		}
	}
	else
	{
		Esp32Reg(pData->Base, ESP32_T0_CONFIG) =
			config & ~(ESP32_T0_ENABLE | ESP32_T0_ALARM_EN);
		Esp32Reg(pData->Base, ESP32_T0_INT_ENA) &=
			~ESP32_T0_INT_BIT;
		pData->Running = false;
	}
}

static void Esp32Disable(TimerDev_t *pTimer)
{
	Esp32TimerData_t *pData;
	uint32_t state;

	state = DisableInterrupt();
	pData = Esp32Data(pTimer);
	if (pData == NULL)
	{
		EnableInterrupt(state);
		return;
	}
	if (pData->Running)
	{
		Esp32Run(pData, false);
		SystemHighFreqClockDisable();
	}
	EnableInterrupt(state);
}

static bool Esp32Enable(TimerDev_t *pTimer)
{
	Esp32TimerData_t *pData;
	uint32_t state;
	uint32_t divider;
	uint32_t config;

	state = DisableInterrupt();
	pData = Esp32Data(pTimer);
	if (pData == NULL)
	{
		EnableInterrupt(state);
		return false;
	}
	if (!pData->Running)
	{
		if (!SystemHighFreqClockEnable())
		{
			EnableInterrupt(state);
			return false;
		}
		if (Esp32ClockSelect(pTimer->Freq, &divider) != pTimer->Freq)
		{
			SystemHighFreqClockDisable();
			EnableInterrupt(state);
			return false;
		}
		if (divider != pData->Divider)
		{
			config = Esp32Reg(pData->Base, ESP32_T0_CONFIG);

			config &= ~ESP32_T0_DIV_MASK;
			config |= (divider & 0xFFFFUL) << ESP32_T0_DIV_SHIFT;
			Esp32Reg(pData->Base, ESP32_T0_CONFIG) = config | ESP32_T0_DIVCNT_RST;
			pData->Divider = divider;
		}
		Esp32Run(pData, true);
	}
	EnableInterrupt(state);
	return true;
}

static bool Esp32PowerOff(TimerDev_t *pTimer)
{
	uintptr_t state;
	Esp32TimerData_t *pData;

	state = DisableInterrupt();
	pData = Esp32Data(pTimer);
	if (pData == NULL)
	{
		EnableInterrupt(state);
		return false;
	}
	Esp32Disable(pTimer);
	Esp32DisableSourceIrq(pData->IrqSource, pData->CpuInt);
	Esp32Reg(pData->Base, ESP32_T0_INT_CLR) = ESP32_T0_INT_BIT;
	s_TimerGeneration[pTimer->DevNo]++;
	*pData = {};
	pTimer->PowerOff = NULL;
	EnableInterrupt(state);

	return true;
}

static void Esp32ResetCounter(Esp32TimerData_t *pData)
{
	bool running;

	running = pData->Running;
	Esp32Run(pData, false);
	Esp32Reg(pData->Base, ESP32_T0_LOAD_LO) = 0;
	Esp32Reg(pData->Base, ESP32_T0_LOAD_HI) = 0;
	Esp32Reg(pData->Base, ESP32_T0_LOAD) = 1;
	pData->pTimer->Rollover = 0;
	pData->pTimer->LastCount = 0;
	if (pData->TriggerActive)
	{
		pData->Deadline = pData->TriggerTicks;
	}
	if (running)
	{
		Esp32Run(pData, true);
	}
}

static void Esp32Reset(TimerDev_t *pTimer)
{
	Esp32TimerData_t *pData;
	uint32_t state;

	state = DisableInterrupt();
	pData = Esp32Data(pTimer);
	if (pData == NULL)
	{
		EnableInterrupt(state);
		return;
	}
	Esp32ResetCounter(pData);
	EnableInterrupt(state);
}

static uint64_t Esp32Count(TimerDev_t *pTimer)
{
	Esp32TimerData_t *pData;
	uint32_t state;
	uint64_t count;

	state = DisableInterrupt();
	pData = Esp32Data(pTimer);
	if (pData == NULL)
	{
		EnableInterrupt(state);
		return 0;
	}
	count = Esp32ReadCount(pData);
	EnableInterrupt(state);
	return count;
}

static uint32_t Esp32SetFrequency(TimerDev_t *pTimer, uint32_t Request)
{
	Esp32TimerData_t *pData;
	uint32_t state;
	uint32_t config;
	uint32_t divider;
	uint32_t frequency;
	uint64_t ticks;
	bool running;

	state = DisableInterrupt();
	pData = Esp32Data(pTimer);
	if (pData == NULL)
	{
		EnableInterrupt(state);
		return 0;
	}
	frequency = Esp32ClockSelect(Request, &divider);
	if (frequency == 0U)
	{
		EnableInterrupt(state);
		return 0;
	}
	if (pData->TriggerActive)
	{
		if (Esp32PeriodToTicks(frequency, pData->TriggerInfo.nsPeriod,
										  &ticks) == 0)
		{
			EnableInterrupt(state);
			return 0;
		}
	}
	running = pData->Running;
	Esp32Run(pData, false);
	config = Esp32Reg(pData->Base, ESP32_T0_CONFIG);
	config &= ~(ESP32_T0_DIV_MASK | ESP32_T0_ALARM_EN);
	config |= (divider & 0xFFFFUL) << ESP32_T0_DIV_SHIFT;
	Esp32Reg(pData->Base, ESP32_T0_CONFIG) = config;
	Esp32Reg(pData->Base, ESP32_T0_CONFIG) =
		config | ESP32_T0_DIVCNT_RST;
	pData->Divider = divider;
	pTimer->Freq = frequency;
	pTimer->nsPeriod = (1000000000ULL + frequency / 2) / frequency;
	if (pData->TriggerActive)
	{
		pData->TriggerTicks = ticks;
	}
	Esp32ResetCounter(pData);
	if (running)
	{
		Esp32Run(pData, true);
	}
	EnableInterrupt(state);
	return frequency;
}

static int Esp32MaxTrigger(TimerDev_t *pTimer)
{
	return Esp32Data(pTimer) != NULL ? 1 : 0;
}

static int Esp32FindTrigger(TimerDev_t *pTimer)
{
	Esp32TimerData_t *pData;

	pData = Esp32Data(pTimer);
	return pData != NULL && !pData->TriggerActive ? 0 : -1;
}

static void Esp32DisableTrigger(TimerDev_t *pTimer, int TrigNo)
{
	Esp32TimerData_t *pData;
	uint32_t state;
	uint32_t config;

	state = DisableInterrupt();
	pData = Esp32Data(pTimer);
	if (pData == NULL || TrigNo != 0)
	{
		EnableInterrupt(state);
		return;
	}
	pData->TriggerActive = false;
	config = Esp32Reg(pData->Base, ESP32_T0_CONFIG);
	Esp32Reg(pData->Base, ESP32_T0_CONFIG) =
		config & ~ESP32_T0_ALARM_EN;
	EnableInterrupt(state);
}

static uint64_t Esp32EnableTrigger(TimerDev_t *pTimer, int TrigNo,
									uint64_t nsPeriod, TIMER_TRIG_TYPE Type,
									TimerTrigEvtHandler_t Handler, void *pContext)
{
	Esp32TimerData_t *pData;
	uint64_t ticks;
	uint64_t actual;
	uint32_t state;

	state = DisableInterrupt();
	pData = Esp32Data(pTimer);
	if (pData == NULL || TrigNo != 0 ||
		(Type != TIMER_TRIG_TYPE_SINGLE && Type != TIMER_TRIG_TYPE_CONTINUOUS))
	{
		EnableInterrupt(state);
		return 0;
	}
	actual = Esp32PeriodToTicks(pTimer->Freq, nsPeriod, &ticks);
	if (actual == 0)
	{
		EnableInterrupt(state);
		return 0;
	}
	pData->TriggerTicks = ticks;
	pData->Deadline = Esp32ReadCount(pData) + ticks;
	pData->TriggerInfo = { Type, actual, Handler, pContext };
	pData->TriggerActive = true;
	Esp32ArmAlarm(pData);
	EnableInterrupt(state);
	return actual;
}

// The timer group driver has no external trigger
void TimerDisableExtTrigger(TimerDev_t * const pTimer)
{
	(void)pTimer;
}

bool TimerEnableExtTrigger(TimerDev_t * const pTimer, int DevNo,
							TIMER_EXTTRIG_SENSE Sense)
{
	(void)pTimer;
	(void)DevNo;
	(void)Sense;
	return false;
}

static void Esp32IRQ(int DevNo)
{
	Esp32TimerData_t *pData;
	TimerDev_t *pTimer;
	TimerTrig_t info;
	TimerEvtHandler_t event;
	uint64_t now;
	uint64_t late;
	uint32_t generation;

	pData = &s_Timer[DevNo];
	Esp32Reg(s_TimerBases[DevNo], ESP32_T0_INT_CLR) = ESP32_T0_INT_BIT;
	pTimer = pData->pTimer;
	if (pTimer == NULL || pData->Initializing || !pData->Running || !pData->TriggerActive)
	{
		return;
	}
	now = Esp32ReadCount(pData);
	if (now < pData->Deadline)
	{
		Esp32ArmAlarm(pData);
		return;
	}
	info = pData->TriggerInfo;
	event = pTimer->EvtHandler;
	generation = s_TimerGeneration[DevNo];
	if (info.Type == TIMER_TRIG_TYPE_SINGLE)
	{
		pData->TriggerActive = false;
	}
	else
	{
		late = now - pData->Deadline;
		pData->Deadline += late < pData->TriggerTicks ? pData->TriggerTicks :
			(late / pData->TriggerTicks + 1) * pData->TriggerTicks;
		Esp32ArmAlarm(pData);
	}
	if (info.Handler != NULL)
	{
		info.Handler(pTimer, 0, info.pContext);
	}
	if (event != NULL && pData->pTimer == pTimer && generation == s_TimerGeneration[DevNo])
	{
		event(pTimer, TIMER_EVT_TRIGGER(0));
	}
}

static void Esp32Tg0Handler(void)
{
	Esp32IRQ(0);
}

#if ESP32_TIMG_COUNT > 1
static void Esp32Tg1Handler(void)
{
	Esp32IRQ(1);
}
#endif

#if defined(ESP32C2)
// Unit 1 and comparator 2 belong to this Timer object. Unit 0 and the other
// comparators can keep running throughout Init, Reset and PowerOff.
static bool Esp32SysTimerOwns(TimerDev_t *pTimer)
{
	return pTimer != NULL && s_SysTimer.pTimer == pTimer &&
		!s_SysTimer.Initializing && pTimer->DevNo == ESP32_TIMG_COUNT;
}

static uint64_t Esp32SysTimerRead(void)
{
	uint64_t count;
	uint64_t previous;
	uint32_t high;
	uint32_t low;
	TimerDev_t *pTimer = s_SysTimer.pTimer;

	Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_UNIT1_OP) = ESP32_ST_UPDATE;
	while ((Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_UNIT1_OP) & ESP32_ST_VALID) == 0U)
	{
	}
	high = Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_UNIT1_HI) & 0xFFFFFUL;
	low = Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_UNIT1_LO);
	count = ((uint64_t)high << 32) | low;
	previous = pTimer->Rollover | pTimer->LastCount;
	if (count < (previous & ESP32_ST_MAX_TICKS))
	{
		previous += 1ULL << 52;
	}
	pTimer->Rollover = (previous & ~ESP32_ST_MAX_TICKS) | ((uint64_t)high << 32);
	pTimer->LastCount = low;
	return pTimer->Rollover | low;
}

static void Esp32SysTimerArm(void)
{
	Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_CONF) &= ~ESP32_ST_TARGET2_EN;
	Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_TARGET2_CONF) = ESP32_ST_TARGET_UNIT1;
	Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_TARGET2_HI) =
		(uint32_t)(s_SysTimer.Deadline >> 32) & 0xFFFFFUL;
	Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_TARGET2_LO) = (uint32_t)s_SysTimer.Deadline;
	Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_COMP2_LOAD) = 1U;
	Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_INT_CLR) = ESP32_ST_INT_BIT;
	Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_CONF) |= ESP32_ST_TARGET2_EN;
}

static void Esp32SysTimerRun(bool Enable)
{
	if (Enable)
	{
		Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_INT_CLR) = ESP32_ST_INT_BIT;
		Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_INT_ENA) |= ESP32_ST_INT_BIT;
		Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_CONF) |= ESP32_ST_UNIT1_EN;
		s_SysTimer.Running = true;
		if (s_SysTimer.TriggerActive)
		{
			Esp32SysTimerArm();
		}
	}
	else
	{
		Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_CONF) &=
			~(ESP32_ST_UNIT1_EN | ESP32_ST_TARGET2_EN);
		Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_INT_ENA) &= ~ESP32_ST_INT_BIT;
		s_SysTimer.Running = false;
	}
}

static void Esp32SysTimerDisable(TimerDev_t *pTimer)
{
	uintptr_t state;

	state = DisableInterrupt();
	if (Esp32SysTimerOwns(pTimer) && s_SysTimer.Running)
	{
		Esp32SysTimerRun(false);
		SystemHighFreqClockDisable();
	}
	EnableInterrupt(state);
}

static bool Esp32SysTimerEnable(TimerDev_t *pTimer)
{
	uintptr_t state;
	bool success = false;

	state = DisableInterrupt();
	if (Esp32SysTimerOwns(pTimer))
	{
		success = s_SysTimer.Running;
		if (!success && (uint64_t)Esp32XtalClockGet() * 2U / 5U == pTimer->Freq)
		{
			success = SystemHighFreqClockEnable();
			if (success)
			{
				Esp32SysTimerRun(true);
			}
		}
	}
	EnableInterrupt(state);
	return success;
}

static bool Esp32SysTimerPowerOff(TimerDev_t *pTimer)
{
	uintptr_t state;
	bool success;

	state = DisableInterrupt();
	success = Esp32SysTimerOwns(pTimer);
	if (success)
	{
		Esp32SysTimerDisable(pTimer);
		Esp32DisableSourceIrq(ESP32_ST_SOURCE, ESP32_ST_CPUINT);
		Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_INT_CLR) = ESP32_ST_INT_BIT;
		s_SysTimer = {};
		s_SysTimerGeneration++;
		pTimer->PowerOff = NULL;
	}
	EnableInterrupt(state);
	return success;
}

static void Esp32SysTimerReset(TimerDev_t *pTimer)
{
	uintptr_t state;
	bool running;

	state = DisableInterrupt();
	if (Esp32SysTimerOwns(pTimer))
	{
		running = s_SysTimer.Running;
		Esp32SysTimerRun(false);
		Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_UNIT1_LOAD_HI) = 0U;
		Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_UNIT1_LOAD_LO) = 0U;
		Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_UNIT1_LOAD) = 1U;
		pTimer->LastCount = 0U;
		pTimer->Rollover = 0U;
		s_SysTimer.Deadline = s_SysTimer.TriggerTicks;
		if (running)
		{
			Esp32SysTimerRun(true);
		}
	}
	EnableInterrupt(state);
}

static uint64_t Esp32SysTimerCount(TimerDev_t *pTimer)
{
	uintptr_t state;
	uint64_t count;

	state = DisableInterrupt();
	count = Esp32SysTimerOwns(pTimer) ? Esp32SysTimerRead() : 0U;
	EnableInterrupt(state);
	return count;
}

static uint32_t Esp32SysTimerFrequency(TimerDev_t *pTimer, uint32_t Requested)
{
	uintptr_t state;
	uint32_t frequency = 0U;

	(void)Requested;
	state = DisableInterrupt();
	if (Esp32SysTimerOwns(pTimer))
	{
		// The divider is fixed at 2.5. Every request selects the same XTAL rate.
		Esp32SysTimerReset(pTimer);
		frequency = pTimer->Freq;
	}
	EnableInterrupt(state);
	return frequency;
}

static int Esp32SysTimerMaxTrigger(TimerDev_t *pTimer)
{
	return Esp32SysTimerOwns(pTimer) ? 1 : 0;
}

static int Esp32SysTimerFindTrigger(TimerDev_t *pTimer)
{
	return Esp32SysTimerOwns(pTimer) && !s_SysTimer.TriggerActive ? 0 : -1;
}

static void Esp32SysTimerDisableTrigger(TimerDev_t *pTimer, int TrigNo)
{
	uintptr_t state;

	state = DisableInterrupt();
	if (Esp32SysTimerOwns(pTimer) && TrigNo == 0)
	{
		s_SysTimer.TriggerActive = false;
		Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_CONF) &= ~ESP32_ST_TARGET2_EN;
		Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_INT_CLR) = ESP32_ST_INT_BIT;
	}
	EnableInterrupt(state);
}

static uint64_t Esp32SysTimerEnableTrigger(TimerDev_t *pTimer, int TrigNo,
	uint64_t nsPeriod, TIMER_TRIG_TYPE Type, TimerTrigEvtHandler_t Handler, void *pContext)
{
	uintptr_t state;
	uint64_t ticks;
	uint64_t actual;

	state = DisableInterrupt();
	if (!Esp32SysTimerOwns(pTimer) || TrigNo != 0 ||
		(Type != TIMER_TRIG_TYPE_SINGLE && Type != TIMER_TRIG_TYPE_CONTINUOUS))
	{
		EnableInterrupt(state);
		return 0U;
	}
	actual = Esp32PeriodToTicks(pTimer->Freq, nsPeriod, &ticks);
	if (actual == 0U)
	{
		EnableInterrupt(state);
		return 0U;
	}
	if (ticks > ESP32_ST_MAX_TICKS / 2U)
	{
		ticks = ESP32_ST_MAX_TICKS / 2U;
		actual = (ticks / pTimer->Freq) * 1000000000ULL +
			((ticks % pTimer->Freq) * 1000000000ULL + pTimer->Freq / 2U) / pTimer->Freq;
	}
	s_SysTimer.TriggerTicks = ticks;
	s_SysTimer.Deadline = Esp32SysTimerRead() + ticks;
	s_SysTimer.TriggerInfo = { Type, actual, Handler, pContext };
	s_SysTimer.TriggerActive = true;
	if (s_SysTimer.Running)
	{
		Esp32SysTimerArm();
	}
	EnableInterrupt(state);
	return actual;
}

static void Esp32SysTimerIRQ(void)
{
	TimerDev_t *pTimer;
	TimerTrig_t info;
	TimerEvtHandler_t event;
	uint64_t now;
	uint64_t late;
	uint32_t generation;

	if ((Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_INT_ST) & ESP32_ST_INT_BIT) == 0U)
	{
		return;
	}
	Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_INT_CLR) = ESP32_ST_INT_BIT;
	pTimer = s_SysTimer.pTimer;
	if (pTimer == NULL || s_SysTimer.Initializing || !s_SysTimer.Running || !s_SysTimer.TriggerActive)
	{
		return;
	}
	now = Esp32SysTimerRead();
	if (now < s_SysTimer.Deadline)
	{
		Esp32SysTimerArm();
		return;
	}
	info = s_SysTimer.TriggerInfo;
	event = pTimer->EvtHandler;
	generation = s_SysTimerGeneration;
	if (info.Type == TIMER_TRIG_TYPE_SINGLE)
	{
		s_SysTimer.TriggerActive = false;
		Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_CONF) &= ~ESP32_ST_TARGET2_EN;
	}
	else
	{
		late = now - s_SysTimer.Deadline;
		s_SysTimer.Deadline += (late / s_SysTimer.TriggerTicks + 1U) * s_SysTimer.TriggerTicks;
		Esp32SysTimerArm();
	}
	if (info.Handler != NULL)
	{
		info.Handler(pTimer, 0, info.pContext);
	}
	if (event != NULL && s_SysTimer.pTimer == pTimer && generation == s_SysTimerGeneration)
	{
		event(pTimer, TIMER_EVT_TRIGGER(0));
	}
}

// Called with interrupts masked, after TimerInit checked every timer owner.
static bool Esp32SysTimerInit(TimerDev_t *pTimer, const TimerCfg_t *pCfg)
{
	uint32_t frequency;
	uint32_t config;
	uint32_t prio;
	bool success;

	frequency = (uint64_t)Esp32XtalClockGet() * 2U / 5U;
	config = Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_CONF);
	if (s_SysTimer.pTimer != NULL || frequency == 0U ||
		(config & (ESP32_ST_UNIT1_EN | ESP32_ST_TARGET2_EN)) != 0U ||
		(Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_INT_ENA) & ESP32_ST_INT_BIT) != 0U)
	{
		return false;
	}
	if (!SystemHighFreqClockEnable())
	{
		return false;
	}
	// IRQ installation can admit another interrupt. Reserve the timer first,
	// and reject Timer operations until its configuration is complete.
	s_SysTimer = {};
	s_SysTimer.pTimer = pTimer;
	s_SysTimer.Initializing = true;
	prio = pCfg->IntPrio > 0 ? (uint32_t)pCfg->IntPrio : 1U;
	success = Esp32EnableSourceIrq(ESP32_ST_SOURCE, ESP32_ST_CPUINT, prio, Esp32SysTimerIRQ);
	// IRQ installation enables global delivery. Finish the timer with the
	// caller's critical section restored, before enabling its interrupt.
	DisableInterrupt();
	if (!success)
	{
		s_SysTimer = {};
		SystemHighFreqClockDisable();
		return false;
	}
	// Startup owns the shared clock gate. Never reset the SYSTIMER block.
	config = Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_CONF);
	Esp32Reg(ESP32_SYSTIMER_BASE, ESP32_ST_CONF) =
		(config | ESP32_ST_CLOCK_EN) & ~ESP32_ST_UNIT1_STALL;
	s_SysTimerGeneration++;
	pTimer->DevNo = pCfg->DevNo;
	pTimer->Freq = frequency;
	pTimer->nsPeriod = (1000000000ULL + frequency / 2U) / frequency;
	pTimer->nsSetup = 0;
	pTimer->EvtHandler = pCfg->EvtHandler;
	pTimer->Disable = Esp32SysTimerDisable;
	pTimer->Enable = Esp32SysTimerEnable;
	pTimer->PowerOff = Esp32SysTimerPowerOff;
	pTimer->Reset = Esp32SysTimerReset;
	pTimer->GetTickCount = Esp32SysTimerCount;
	pTimer->SetFrequency = Esp32SysTimerFrequency;
	pTimer->GetMaxTrigger = Esp32SysTimerMaxTrigger;
	pTimer->FindAvailTrigger = Esp32SysTimerFindTrigger;
	pTimer->DisableTrigger = Esp32SysTimerDisableTrigger;
	pTimer->EnableTrigger = Esp32SysTimerEnableTrigger;
	pTimer->GetTaskEndpoint = NULL;
	pTimer->ExecuteTask = NULL;
	s_SysTimer.Initializing = false;
	Esp32SysTimerReset(pTimer);
	Esp32SysTimerRun(true);
	return true;
}
#endif

bool TimerInit(TimerDev_t *pTimer, const TimerCfg_t *pCfg)
{
	Esp32TimerData_t *pData;
	uint32_t state;
	uint32_t divider;
	uint32_t frequency;
	uint32_t config;
	uint32_t source;
	uint32_t cpuint;
	uint32_t prio;
	int i;
	bool success;

	if (pTimer == NULL || pCfg == NULL || pCfg->DevNo < 0 ||
		pCfg->DevNo >= ESP32_TIMER_DEV_COUNT || pCfg->bTickInt ||
		pCfg->ClkSrc != TIMER_CLKSRC_DEFAULT)
	{
		return false;
	}
	state = DisableInterrupt();
	for (i = 0; i < ESP32_TIMG_COUNT; i++)
	{
		if (s_Timer[i].pTimer == pTimer)
		{
			EnableInterrupt(state);
			return false;
		}
	}
#if defined(ESP32C2)
	if (s_SysTimer.pTimer == pTimer)
	{
		if (s_SysTimer.Initializing || s_SysTimer.Running || pCfg->DevNo != ESP32_TIMG_COUNT)
		{
			EnableInterrupt(state);
			return false;
		}
		Esp32SysTimerPowerOff(pTimer);
	}
	if (pCfg->DevNo == ESP32_TIMG_COUNT)
	{
		success = Esp32SysTimerInit(pTimer, pCfg);
		EnableInterrupt(state);
		if (success)
		{
			Esp32GlobalIrqEnable();
		}
		return success;
	}
#endif
	pData = &s_Timer[pCfg->DevNo];
	if (pData->pTimer != NULL)
	{
		EnableInterrupt(state);
		return false;
	}

	if (!SystemHighFreqClockEnable())
	{
		EnableInterrupt(state);
		return false;
	}
	frequency = Esp32ClockSelect(pCfg->Freq, &divider);
	if (frequency == 0U)
	{
		SystemHighFreqClockDisable();
		EnableInterrupt(state);
		return false;
	}
	pData->Base = s_TimerBases[pCfg->DevNo];
	pData->pTimer = pTimer;
	pData->Divider = divider;
	pData->Initializing = true;
	pData->Running = false;
	source = s_TimerSources[pCfg->DevNo];
	cpuint = ESP32_TIMER_CPUINT + (uint32_t)pCfg->DevNo;
	pData->IrqSource = source;
	pData->CpuInt = cpuint;
	prio = pCfg->IntPrio > 0 ? (uint32_t)pCfg->IntPrio : 1UL;
	if (prio > 15UL)
	{
		prio = 15UL;
	}

	pTimer->DevNo = pCfg->DevNo;
	pTimer->Freq = frequency;
	pTimer->nsPeriod = (1000000000ULL + frequency / 2) / frequency;
#if defined(ESP32C3) || defined(ESP32C6)
	pTimer->nsSetup = s_TimerSetup[pCfg->DevNo];
#else
	pTimer->nsSetup = 0;
#endif
	pTimer->Rollover = 0;
	pTimer->LastCount = 0;
	pTimer->EvtHandler = pCfg->EvtHandler;
	pTimer->Disable = Esp32Disable;
	pTimer->PowerOff = Esp32PowerOff;
	pTimer->Enable = Esp32Enable;
	pTimer->Reset = Esp32Reset;
	pTimer->GetTickCount = Esp32Count;
	pTimer->SetFrequency = Esp32SetFrequency;
	pTimer->GetMaxTrigger = Esp32MaxTrigger;
	pTimer->FindAvailTrigger = Esp32FindTrigger;
	pTimer->DisableTrigger = Esp32DisableTrigger;
	pTimer->EnableTrigger = Esp32EnableTrigger;
	pTimer->GetTaskEndpoint = NULL;
	pTimer->ExecuteTask = NULL;

	Esp32EnableTimerClock(pCfg->DevNo);
	config = ESP32_T0_INCREASE |
		((divider & 0xFFFFUL) << ESP32_T0_DIV_SHIFT);
	Esp32Reg(pData->Base, ESP32_T0_CONFIG) = config;
	Esp32Reg(pData->Base, ESP32_T0_CONFIG) =
		config | ESP32_T0_DIVCNT_RST;
	Esp32Reg(pData->Base, ESP32_T0_LOAD_LO) = 0;
	Esp32Reg(pData->Base, ESP32_T0_LOAD_HI) = 0;
	Esp32Reg(pData->Base, ESP32_T0_LOAD) = 1;
	Esp32Reg(pData->Base, ESP32_T0_INT_CLR) = ESP32_T0_INT_BIT;
	Esp32Reg(pData->Base, ESP32_T0_INT_ENA) &=
		~ESP32_T0_INT_BIT;

	success = Esp32EnableSourceIrq(source, cpuint, prio, s_TimerHandlers[pCfg->DevNo]);
	DisableInterrupt();
	if (!success)
	{
		*pData = {};
		pTimer->PowerOff = NULL;
		SystemHighFreqClockDisable();
		EnableInterrupt(state);
		return false;
	}
	s_TimerGeneration[pCfg->DevNo]++;
	Esp32Run(pData, true);
	pData->Initializing = false;
	EnableInterrupt(state);
	// The saved startup mask can have MIE clear. Enable delivery after the
	// complete timer configuration, as required by Esp32EnableSourceIrq.
	Esp32GlobalIrqEnable();
	return true;
}

int TimerGetLowFreqDevCount(void)
{
	return 0;
}

int TimerGetHighFreqDevCount(void)
{
	return ESP32_TIMER_DEV_COUNT;
}

int TimerGetHighFreqDevNo(void)
{
	return 0;
}
