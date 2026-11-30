/**-------------------------------------------------------------------------
@file	timer_samd.cpp

@brief	SAM D11/D21 timer implementation

		DevNo 0 is the RTC, 32-bit counter on the 32.768 kHz generator 1,
		1 trigger. Then the TC, 16-bit counters on the main clock, 2
		triggers each: TC1, TC2 on SAM D11, TC3 to TC7 on SAM D21. Then the
		TCC on the main clock, a trigger per compare channel: TCC0 (24-bit,
		4) on SAM D11; TCC0 (24-bit, 4), TCC1 (24-bit, 2) and TCC2 (16-bit,
		2) on SAM D21. SysTick is last, on the core clock, 1 trigger.

		Frequencies: RTC 32768 Hz divided by 1 to 1024 in powers of 2,
		default 32768 Hz. TC and TCC main clock divided by 1, 2, 4, 8, 16,
		64, 256 or 1024, default main clock / 16 (3 MHz at 48 MHz).

		The counters are extended to 64 bits by the overflow interrupt, which
		must be served within half a counter period. Trigger deadlines are 64
		bits, the compare holds their low bits, a match that is not yet the
		deadline is ignored. A trigger period is at least 4 counts.

		The RTC count is read continuously synchronized, late by a few counts
		of 32768 Hz. A compare match within that distance of the deadline
		counts as the deadline. An RTC register write takes up to 6 periods
		of 32.768 kHz, about 200 us, to synchronize: the functions wait for
		it with the interrupts as the caller has them, and disable the
		interrupts only for the register accesses. A call on the RTC timer
		can still take a few hundred microseconds, the TC is the timer for
		short latency.

		The trigger handler is called first, then EvtHandler with
		TIMER_EVT_TRIGGER(n). EvtHandler also gets TIMER_EVT_COUNTER_OVR.

		Tick interrupt (bTickInt), RTC only: EvtHandler gets TIMER_EVT_TICK at
		each count, from the RTC periodic event at the count frequency
		through a resynchronized event channel and the EVSYS interrupt. The
		periodic events start at 32768 Hz / 8: with the tick the RTC
		frequency is 4096 Hz at most, the default too. TimerInit fails with
		bTickInt on a TC or TCC.

		External trigger, TC and TCC: TrigDevNo is an EIC line, its edges go
		through an asynchronous event channel to the capture input of the
		last compare channel (CC1 of a TC, CC3 of TCC0, CC1 of TCC1 and
		TCC2), which is then not a trigger. The application sets the pin of
		the line to the EIC function A (IOPINOP_FUNC0). EvtHandler gets
		TIMER_EVT_EXTTRIG with the count captured at the edge in LastCount
		(low 32 bits). A capture is extended from the count of the interrupt,
		it must be served within a counter turn. A second edge before the
		capture is read is lost. The RTC has no capture.

@author	Hoang Nguyen Hoan
@date	Oct. 29, 2026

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
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "samdxxx.h"

#include "coredev/interrupt.h"
#include "coredev/system_core_clock.h"
#include "coredev/timer.h"
#include "clock_samd.h"
#include "evsys_samd.h"
#include "timer_samd.h"
#include "timer_systick.h"

#define SAMD_TIMER_MIN_TICKS		4U
#define SAMD_TIMER_LOCK_TRIES		16U
#define SAMD_TIMER_ARM_TRIES		100000U
#define SAMD_RTC_PRESC_MAX			10U		// 32768 Hz / 1024
#define SAMD_TC_PRESC_MAX			7U
#define SAMD_TC_PRESC_DEFAULT		4U		// Main clock / 16
#define SAMD_RTC_TICK_PRESC_MIN		3U		// 4096 Hz, periodic event 0

// TC prescaler divisions, PRESCALER field values 0 to 7
static const uint8_t s_SamdTcShift[SAMD_TC_PRESC_MAX + 1] = { 0, 1, 2, 3, 4, 6, 8, 10 };

static void SamdRtcTimerIrq(SamdTimerData_t *pData);
static void SamdCounterTimerIrq(SamdTimerData_t *pData);

static const SamdTimerRtcOps_t s_SamdRtcSyncOps = {
	SamdRtcWait, SamdRtcResume, SamdRtcEvent, SamdRtcTickGen, SamdRtcLag
};

static const SamdTimerOps_t s_SamdRtcOps = {
	SamdRtcSetup, SamdRtcRun, SamdRtcReset, SamdRtcRead, SamdRtcOverflow, SamdRtcArm, SamdRtcMatched,
	NULL, NULL, &s_SamdRtcSyncOps, SamdRtcTimerIrq,
};

static const SamdTimerOps_t s_SamdTcOps = {
	SamdTcSetup, SamdTcRun, SamdTcReset, SamdTcRead, SamdTcOverflow, SamdTcArm, SamdTcMatched,
	SamdTcCapture, SamdTcCaptured, NULL, SamdCounterTimerIrq,
};

static const SamdTimerOps_t s_SamdTccOps = {
	SamdTccSetup, SamdTccRun, SamdTccReset, SamdTccRead, SamdTccOverflow, SamdTccArm, SamdTccMatched,
	SamdTccCapture, SamdTccCaptured, NULL, SamdCounterTimerIrq,
};

// Hardware of each DevNo, copied to its data by TimerInit
typedef struct {
	void *pReg;
	IRQn_Type IrqNo;
	uint32_t ApbMask;
	uint8_t GclkId;
	uint8_t NbTrig;
	uint8_t CntBits;
	uint8_t TrigIdx;			//!< First trigger in device-number order
	int8_t EvUser;				//!< Event user of the capture channel, -1 none
} SamdTimerHw_t;

#define SAMD_TC_HW(n, Gclk, Trig, User)	{ &TC##n##_REGS->COUNT16, TC##n##_IRQn, \
										  PM_APBCMASK_TC##n##_Msk, Gclk, SAMD_TC_TIMER_TRIG_MAXCNT, 16, Trig, User }
#define SAMD_TCC_HW(n, Gclk, Trig, User)	{ TCC##n##_REGS, TCC##n##_IRQn, PM_APBCMASK_TCC##n##_Msk, \
										  Gclk, TCC##n##_CC_NUM, TCC##n##_SIZE, Trig, User + TCC##n##_CC_NUM - 1 }

static const SamdTimerHw_t s_SamdTimerHw[SAMD_TIMER_MAXCNT] = {
	{ NULL, RTC_IRQn, 0, GCLK_CLKCTRL_ID_RTC_Val, SAMD_RTC_TIMER_TRIG_MAXCNT, 32, 0, -1 },
#if defined(TC3_REGS)
	SAMD_TC_HW(3, GCLK_CLKCTRL_ID_TCC2_TC3_Val, 1, SAMD_EVSYS_USER_TC3_EVU),
	SAMD_TC_HW(4, GCLK_CLKCTRL_ID_TC4_TC5_Val, 3, SAMD_EVSYS_USER_TC3_EVU + 1),
	SAMD_TC_HW(5, GCLK_CLKCTRL_ID_TC4_TC5_Val, 5, SAMD_EVSYS_USER_TC3_EVU + 2),
#if SAMD_TC_TIMER_MAXCNT > 3
	SAMD_TC_HW(6, GCLK_CLKCTRL_ID_TC6_TC7_Val, 7, SAMD_EVSYS_USER_TC3_EVU + 3),
	SAMD_TC_HW(7, GCLK_CLKCTRL_ID_TC6_TC7_Val, 9, SAMD_EVSYS_USER_TC3_EVU + 4),
#endif
	SAMD_TCC_HW(0, GCLK_CLKCTRL_ID_TCC0_TCC1_Val, 1 + 2 * SAMD_TC_TIMER_MAXCNT, SAMD_EVSYS_USER_TCC0_MC0),
	SAMD_TCC_HW(1, GCLK_CLKCTRL_ID_TCC0_TCC1_Val, 1 + 2 * SAMD_TC_TIMER_MAXCNT + TCC0_CC_NUM,
				SAMD_EVSYS_USER_TCC1_MC0),
	SAMD_TCC_HW(2, GCLK_CLKCTRL_ID_TCC2_TC3_Val, 1 + 2 * SAMD_TC_TIMER_MAXCNT + TCC0_CC_NUM + TCC1_CC_NUM,
				SAMD_EVSYS_USER_TCC2_MC0),
#else
	SAMD_TC_HW(1, GCLK_CLKCTRL_ID_TC1_TC2_Val, 1, SAMD_EVSYS_USER_TC1_EVU),
	SAMD_TC_HW(2, GCLK_CLKCTRL_ID_TC1_TC2_Val, 3, SAMD_EVSYS_USER_TC1_EVU + 1),
	SAMD_TCC_HW(0, GCLK_CLKCTRL_ID_TCC0_Val, 5, SAMD_EVSYS_USER_TCC0_MC0),
#endif
};

// Setup time of a delay on each timer in nsec, DevNo order, SysTick last:
// TimerInit sets it in TimerDev_t nsSetup. TimerTest prints the value of each
// timer. 0 until measured.
static const int32_t s_SamdTimerSetup[SAMD_SYSTICK_TIMER_DEVNO + 1] = {
#if defined(__SAMD11D14AM__)
	// SAMD11 Xplained Pro, 48 MHz, TimerTest November 29, 2026, with the
	// timers sDelay skips before each one held. The RTC runs from the OSC32K
	// RC oscillator: its 1 s delay moved by up to 2.2 ms between runs, a
	// rate change no setup time removes. sDelay runs a TC or TCC at 46875
	// Hz: TimerTest prints the setup time with the rounding of its 21.3 us
	// tick. The TC and TCC values are the setup time without it, from two
	// tables that rounded differently.
	-18666,		// RTC
	229667,		// TC1
	232334,		// TC2
	257000,		// TCC0
	188167		// SysTick
#elif defined(__SAMD21J18A__)
	// SAMD21 Xplained Pro, 48 MHz. RTC delays of 1 s and 2 s took
	// 1014736.667 us and 2027992 us against TC3. Subtract the fixed
	// overhead in nominal RTC time; the LF clock rate varies by device.
	// TC, TCC and SysTick: TimerTest runs of November 29, 2026, with the
	// timers sDelay skips before each one held. sDelay runs a TC or TCC at
	// 46875 Hz: TimerTest prints the setup time with the rounding of its
	// 21.3 us tick. The TC and TCC values are the setup time without it,
	// from two tables that rounded differently.
	1460000,	// RTC
	236667,		// TC3
	240084,		// TC4
	243084,		// TC5
	256250,		// TC6
	260000,		// TC7
	287250,		// TCC0
	279083,		// TCC1
	288750,		// TCC2
	242334		// SysTick
#else
	0
#endif
};

static SamdTimerData_t s_SamdRtcData;
static SamdTimerData_t *s_SamdTimerData[SAMD_TIMER_MAXCNT];
static TimerDev_t *s_SamdSysTickOwner;
static bool (*s_SamdSysTickBusy)(void);
static bool (*s_SamdReleaseHardware)(TimerDev_t *pTimer, int DevNo);
// Set by TimerEnableExtTrigger: the release of a timer turns off its external
// trigger without linking that code in the applications that do not use it.
static void (*s_SamdTimerExtOff)(SamdTimerData_t *pData);

static bool SamdTimerTickOpen(SamdTimerData_t *pData, int IntPrio);
static void SamdTimerTickClose(SamdTimerData_t *pData);

static const SamdTimerTickOps_t s_SamdTickOps = {
	SamdTimerTickOpen, SamdTimerTickClose
};

// Keep each timer family's storage with its initialization path. A build
// that selects only the RTC can discard the TC and TCC storage as well.
static SamdTimerData_t *SamdTimerStorage(int DevNo)
{
	static SamdTimerTrig_t rtcTrig[SAMD_RTC_TIMER_TRIG_MAXCNT];
	static SamdTimerData_t tc[SAMD_TC_TIMER_MAXCNT];
	static SamdTimerTrig_t tcTrig[SAMD_TC_TIMER_MAXCNT][SAMD_TC_TIMER_TRIG_MAXCNT];
	static SamdTimerData_t tcc[SAMD_TCC_TIMER_MAXCNT];
	static SamdTimerTrig_t tccTrig[SAMD_TCC_TIMER_TRIG_CNT];
	const int firstTcc = SAMD_RTC_TIMER_MAXCNT + SAMD_TC_TIMER_MAXCNT;
	SamdTimerData_t *data;

	if (DevNo < SAMD_RTC_TIMER_MAXCNT)
	{
		data = &s_SamdRtcData;
		data->pTrig = rtcTrig;
	}
	else if (DevNo < firstTcc)
	{
		data = &tc[DevNo - SAMD_RTC_TIMER_MAXCNT];
		data->pTrig = tcTrig[DevNo - SAMD_RTC_TIMER_MAXCNT];
	}
	else
	{
		data = &tcc[DevNo - firstTcc];
		data->pTrig = &tccTrig[s_SamdTimerHw[DevNo].TrigIdx - s_SamdTimerHw[firstTcc].TrigIdx];
	}
	return data;
}

static inline bool SamdTimerIsRtc(const SamdTimerData_t *pData)
{
	return pData->pOps->pRtc != NULL;
}

// Compare channel of the external trigger capture, -1 none
static inline int SamdTimerCaptChan(const SamdTimerData_t *pData)
{
	return pData->bCapture ? pData->NbTrig - 1 : -1;
}

// Device data of a timer, NULL if the timer is not bound to it
static SamdTimerData_t *SamdTimerGet(TimerDev_t * const pTimer)
{
	if (pTimer == NULL || pTimer->DevNo < 0 || pTimer->DevNo >= SAMD_TIMER_MAXCNT)
	{
		return NULL;
	}

	SamdTimerData_t *d = s_SamdTimerData[pTimer->DevNo];

	return d != NULL && d->pTimer == pTimer ? d : NULL;
}

static inline int SamdTimerTrigCnt(const SamdTimerData_t *pData)
{
	return pData->NbTrig;
}

static inline uint64_t SamdTimerSpan(const SamdTimerData_t *pData)
{
	return (uint64_t)pData->CountMask + 1U;
}

// RTC counts from a compare write to a compare in effect, seen from a count
// read: the count is late by up to a lag, the compare set up to a lag after
// the write
static inline uint32_t SamdTimerMargin(SamdTimerData_t *pData)
{
	return 2U * pData->pOps->pRtc->Lag(pData) + 1U;
}

static inline bool SamdTimerRead(SamdTimerData_t *pData, uint32_t *pCount)
{
	return pData->pOps->Read(pData, pCount);
}

// Count extended to 64 bits, never lower than the last one. Interrupts
// disabled. False when the count cannot be read now: the RTC is
// synchronizing, or the count was read before an overflow just taken.
static bool SamdTimerNow(SamdTimerData_t *pData, uint64_t *pNow)
{
	TimerDev_t *timer = pData->pTimer;
	uint64_t span = SamdTimerSpan(pData);
	uint32_t count;

	if (!SamdTimerRead(pData, &count))
	{
		return false;
	}

	// The RTC count is readable once the reset is in effect: an overflow
	// flag from before it is dropped
	if (pData->bResetOvf)
	{
		(void)pData->pOps->Overflow(pData);
		pData->bResetOvf = false;
	}

	if (pData->pOps->Overflow(pData))
	{
		timer->Rollover += span;
		pData->bOverflow = true;

		// The interrupt reports the event
		NVIC_SetPendingIRQ(pData->IrqNo);

		// A count near the top was read before the overflow. The RTC count
		// is not readable after the flag write until the next SamdRtcWait.
		if (count >= span / 2 && !SamdTimerRead(pData, &count))
		{
			return false;
		}
	}

	uint64_t res = timer->Rollover + count;

	if (res < pData->Floor)
	{
		res = pData->Floor;
	}
	pData->Floor = res;
	timer->LastCount = (uint32_t)res;
	*pNow = res;

	return true;
}

// Interrupts disabled and the count read, before a change of the timer
// state. The RTC synchronizations are waited for before, with the interrupts
// as the caller has them. Fresh: the count is read after the synchronization
// in progress, a register write before has taken effect. False if the count
// could not be read, the interrupts are as they were.
static bool SamdTimerLock(SamdTimerData_t *pData, uint32_t *pState, uint64_t *pNow, bool bFresh)
{
	for (uint32_t i = 0; i < SAMD_TIMER_LOCK_TRIES; i++)
	{
		// Again after a failed read: fresh, the count may be older than the
		// flags
		if (SamdTimerIsRtc(pData) && !pData->pOps->pRtc->Wait(pData, bFresh || i > 0))
		{
			break;
		}

		*pState = DisableInterrupt();
		if (SamdTimerNow(pData, pNow))
		{
			return true;
		}
		EnableInterrupt(*pState);

		// The TC and TCC reads fail only on a synchronization timeout
		if (!SamdTimerIsRtc(pData))
		{
			break;
		}
	}

	return false;
}

// End of a SamdTimerLock, the RTC continuous read started again after the
// register writes
static void SamdTimerUnlock(SamdTimerData_t *pData, uint32_t State)
{
	if (SamdTimerIsRtc(pData))
	{
		pData->pOps->pRtc->Resume(pData);
	}
	EnableInterrupt(State);
}

static void SamdTimerNvic(SamdTimerData_t *pData, bool bEnable)
{
	if (bEnable)
	{
		NVIC_EnableIRQ(pData->IrqNo);
	}
	else
	{
		NVIC_DisableIRQ(pData->IrqNo);
	}
}

// Counter started or stopped, with its interrupt. A failed stop still turns
// the interrupt off.
static bool SamdTimerRun(SamdTimerData_t *pData, bool bRun)
{
	uint32_t state;
	uint64_t now;
	bool res = false;
	uint32_t irqState;

	irqState = DisableInterrupt();

	if (bRun && !pData->ClockEnabled)
	{
		pData->ClockEnabled = SamdTimerIsRtc(pData) ?
			SystemLowFreqClockEnable() : SystemHighFreqClockEnable();
		if (!pData->ClockEnabled)
		{
			EnableInterrupt(irqState);
			return false;
		}
	}
	if (SamdTimerLock(pData, &state, &now, false))
	{
		res = pData->pOps->Run(pData, bRun);
	}
	else
	{
		state = DisableInterrupt();
	}

	pData->bRunning = bRun && res;
	SamdTimerNvic(pData, pData->bRunning);
	SamdTimerUnlock(pData, state);

	// SYNCRDY is not set at the end of an enable synchronization: the
	// continuous read is started here
	if (SamdTimerIsRtc(pData) && !pData->pOps->pRtc->Wait(pData, false))
	{
		pData->bRunning = false;
		pData->BaseFreq = 0;
		SamdTimerNvic(pData, false);
		res = false;
	}

	if (!pData->bRunning && pData->ClockEnabled)
	{
		if (SamdTimerIsRtc(pData))
		{
			SystemLowFreqClockDisable();
		}
		else
		{
			SystemHighFreqClockDisable();
		}
		pData->ClockEnabled = false;
	}
	EnableInterrupt(irqState);
	return res;
}

// Compare of a trigger set from its deadline, or cleared. Interrupts
// disabled, Count from SamdTimerLock. A TC or TCC deadline already passed when the
// compare is set would wait for the next counter turn: the trigger is due
// now. An RTC compare takes effect a synchronization later: pCheck is set
// when the deadline is close enough to pass before, SamdTimerCheck is then
// called after the interrupts are enabled.
static bool SamdTimerArm(SamdTimerData_t *pData, int TrigNo, bool bEnable, uint64_t Count, bool *pCheck)
{
	SamdTimerTrig_t *trig = &pData->pTrig[TrigNo];
	bool res = pData->pOps->Arm(pData, TrigNo, bEnable);
	uint64_t now;

	trig->bDue = false;
	trig->Seq++;
	*pCheck = false;

	if (!res || !bEnable)
	{
		return res;
	}

	if (SamdTimerIsRtc(pData))
	{
		pData->Compare = (uint32_t)trig->Deadline;
		*pCheck = trig->Deadline <= Count + SamdTimerMargin(pData);
	}
	else if (SamdTimerNow(pData, &now) && now >= trig->Deadline)
	{
		trig->bDue = true;
		NVIC_SetPendingIRQ(pData->IrqNo);
	}

	return res;
}

// RTC trigger with a close deadline, once its compare is in effect: a
// deadline already passed is due now. Seq tells the compare is still the
// one set.
static void SamdTimerCheck(SamdTimerData_t *pData, int TrigNo, uint32_t Seq)
{
	SamdTimerTrig_t *trig = &pData->pTrig[TrigNo];
	uint32_t state;
	uint64_t now;

	if (!SamdTimerLock(pData, &state, &now, true))
	{
		return;
	}

	if (trig->Seq == Seq && trig->bActive && !trig->bDue && now >= trig->Deadline)
	{
		trig->bDue = true;
		NVIC_SetPendingIRQ(pData->IrqNo);
	}
	SamdTimerUnlock(pData, state);
}

// SamdTimerLock before a new RTC compare. The old compare still matches
// until the new one is in effect, after its flag is cleared: an old value
// just ahead of the count would be taken for the new deadline. The new
// compare waits for the count to pass it, at most the margin, about 520 us
// at 32.768 kHz. The interrupt sets a compare after its deadline, already
// passed, without this.
static bool SamdTimerLockArm(SamdTimerData_t *pData, uint32_t *pState, uint64_t *pNow)
{
	for (uint32_t i = 0; i < SAMD_TIMER_ARM_TRIES; i++)
	{
		if (!SamdTimerLock(pData, pState, pNow, false))
		{
			return false;
		}
		if (!SamdTimerIsRtc(pData) || !pData->bRunning ||
			pData->Compare - (uint32_t)*pNow > SamdTimerMargin(pData))
		{
			return true;
		}
		SamdTimerUnlock(pData, *pState);
	}

	return SamdTimerLock(pData, pState, pNow, false);
}

// Prescaler and frequency the closest to the request, 0 for the default
static bool SamdTimerPlan(SamdTimerData_t *pData, uint32_t Request, uint32_t *pPresc, uint32_t *pFreq)
{
	uint32_t best = UINT32_MAX;
	uint32_t nb = SamdTimerIsRtc(pData) ? SAMD_RTC_PRESC_MAX + 1 : SAMD_TC_PRESC_MAX + 1;

	if (pData->BaseFreq == 0)
	{
		return false;
	}

	// The RTC tick is the periodic event from prescaler 3 on
	uint32_t first = SamdTimerIsRtc(pData) && pData->bTick ? SAMD_RTC_TICK_PRESC_MIN : 0U;

	if (Request == 0)
	{
		if (SamdTimerIsRtc(pData))
		{
			*pPresc = first;
			*pFreq = pData->BaseFreq >> first;
		}
		else
		{
			*pPresc = SAMD_TC_PRESC_DEFAULT;
			*pFreq = pData->BaseFreq >> s_SamdTcShift[SAMD_TC_PRESC_DEFAULT];
		}

		return true;
	}

	*pFreq = 0;
	for (uint32_t p = first; p < nb; p++)
	{
		uint32_t f = pData->BaseFreq >> (SamdTimerIsRtc(pData) ? p : s_SamdTcShift[p]);
		uint32_t diff = f > Request ? f - Request : Request - f;

		if (f != 0 && diff < best)
		{
			best = diff;
			*pPresc = p;
			*pFreq = f;
		}
	}

	return *pFreq != 0;
}

// The timer computations below use only 32-bit multiplications and
// divisions. The Cortex-M0+ has no divide instruction and no 64-bit
// multiply: the compiler library functions for the 64-bit ones add about
// 600 bytes.

// A * B
static uint64_t SamdTimerMul(uint32_t A, uint32_t B)
{
	uint32_t ll = (A & 0xFFFFU) * (B & 0xFFFFU);
	uint32_t lh = (A & 0xFFFFU) * (B >> 16);
	uint32_t hl = (A >> 16) * (B & 0xFFFFU);
	uint32_t mid = (ll >> 16) + (lh & 0xFFFFU) + (hl & 0xFFFFU);
	uint32_t hi = (A >> 16) * (B >> 16) + (lh >> 16) + (hl >> 16) + (mid >> 16);

	return ((uint64_t)hi << 32) | (mid << 16) | (ll & 0xFFFFU);
}

// N / D and its remainder, one quotient bit per step. The upper 32 bits of
// N are less than D: the quotient fits 32 bits.
static uint32_t SamdTimerDiv(uint64_t N, uint32_t D, uint32_t *pRem)
{
	uint32_t r = (uint32_t)(N >> 32);
	uint32_t q = (uint32_t)N;

	for (int i = 0; i < 32; i++)
	{
		// Bit 31 of r shifted out: r is above D
		uint32_t top = r >> 31;

		r = (r << 1) | (q >> 31);
		q <<= 1;
		if (top != 0 || r >= D)
		{
			r -= D;
			q |= 1U;
		}
	}
	*pRem = r;

	return q;
}

// Counts of a period, rounded, the closest supported value. The period is
// split into seconds and nsec.
static __attribute__((noinline)) bool SamdTimerPeriod(uint32_t Freq, uint64_t nsPeriod, uint32_t *pTicks, uint64_t *pActual)
{
	uint32_t ticks = UINT32_MAX;
	uint32_t sec;
	uint32_t ns;
	uint32_t frac;
	uint32_t rem;

	if (Freq == 0 || nsPeriod == 0)
	{
		return false;
	}

	// From 2^32 seconds, the count saturates at any frequency
	if ((uint32_t)(nsPeriod >> 32) < 1000000000U)
	{
		sec = SamdTimerDiv(nsPeriod, 1000000000U, &ns);
		if (sec <= UINT32_MAX / Freq)
		{
			frac = SamdTimerDiv(SamdTimerMul(ns, Freq) + 500000000U, 1000000000U, &rem);
			ticks = sec * Freq + frac;
			if (ticks < frac)
			{
				ticks = UINT32_MAX;
			}
		}
	}
	if (ticks < SAMD_TIMER_MIN_TICKS)
	{
		ticks = SAMD_TIMER_MIN_TICKS;
	}

	sec = ticks / Freq;
	rem = ticks - sec * Freq;
	ns = SamdTimerDiv(SamdTimerMul(rem, 1000000000U) + Freq / 2U, Freq, &rem);

	*pTicks = ticks;
	*pActual = SamdTimerMul(sec, 1000000000U) + ns;

	return true;
}

// Deadline of the first period after Now, in the phase of the trigger: the
// missed periods are one event.
static uint64_t SamdTimerNextDeadline(uint64_t Deadline, uint32_t Ticks, uint64_t Now)
{
	uint64_t late = Now - Deadline;
	uint32_t hi = (uint32_t)(late >> 32) % Ticks;
	uint32_t back;

	(void)SamdTimerDiv(((uint64_t)hi << 32) | (uint32_t)late, Ticks, &back);

	return Now - back + Ticks;
}

// Counter at zero, the active triggers set again from zero. The counter
// keeps running, or stays stopped.
static bool SamdTimerResetCounter(SamdTimerData_t *pData)
{
	TimerDev_t *timer = pData->pTimer;
	uint32_t state;
	uint64_t count;
	bool check;

	if (!SamdTimerLock(pData, &state, &count, false))
	{
		return false;
	}

	bool res = pData->pOps->Reset(pData);

	timer->LastCount = 0;
	timer->Rollover = 0;
	pData->Floor = 0;
	pData->bOverflow = false;
	pData->bResetOvf = SamdTimerIsRtc(pData);
	pData->Epoch++;
	NVIC_ClearPendingIRQ(pData->IrqNo);

	uint32_t epoch = pData->Epoch;

	for (int i = 0; i < SamdTimerTrigCnt(pData); i++)
	{
		pData->pTrig[i].Deadline = pData->pTrig[i].Ticks;
		if (i != SamdTimerCaptChan(pData))
		{
			(void)SamdTimerArm(pData, i, false, 0, &check);
		}
	}
	SamdTimerUnlock(pData, state);

	// The compares are set from the count after the reset, one at a time
	for (int i = 0; res && i < SamdTimerTrigCnt(pData); i++)
	{
		uint32_t seq = 0;

		check = false;
		if (!pData->pTrig[i].bActive)
		{
			continue;
		}
		if (!SamdTimerLockArm(pData, &state, &count))
		{
			return false;
		}
		if (epoch == pData->Epoch && pData->pTrig[i].bActive)
		{
			res = SamdTimerArm(pData, i, true, count, &check);
			seq = pData->pTrig[i].Seq;
		}
		SamdTimerUnlock(pData, state);

		if (check)
		{
			SamdTimerCheck(pData, i, seq);
		}
	}

	return res;
}

static void SamdTimerDisable(TimerDev_t * const pTimer)
{
	SamdTimerData_t *d = SamdTimerGet(pTimer);

	if (d != NULL)
	{
		(void)SamdTimerRun(d, false);
	}
}

static bool SamdTimerEnable(TimerDev_t * const pTimer)
{
	SamdTimerData_t *d = SamdTimerGet(pTimer);

	if (d == NULL || d->BaseFreq == 0U ||
		d->BaseFreq != SystemPeriphClockGet(SamdTimerIsRtc(d) ? SAMD_GCLK_LF : SAMD_GCLK_MAIN))
	{
		return false;
	}

	return SamdTimerRun(d, true);
}

static void SamdTimerReset(TimerDev_t * const pTimer)
{
	SamdTimerData_t *d = SamdTimerGet(pTimer);

	if (d != NULL)
	{
		(void)SamdTimerResetCounter(d);
	}
}

static uint64_t SamdTimerGetTickCount(TimerDev_t * const pTimer)
{
	SamdTimerData_t *d = SamdTimerGet(pTimer);
	uint32_t state;
	uint64_t count;

	if (d == NULL)
	{
		return 0;
	}

	if (!SamdTimerLock(d, &state, &count, false))
	{
		// The last count
		state = DisableInterrupt();
		count = d->Floor;
	}
	SamdTimerUnlock(d, state);

	return count;
}

// The capture channel of the external trigger is not a trigger
static int SamdTimerGetMaxTrigger(TimerDev_t * const pTimer)
{
	SamdTimerData_t *d = SamdTimerGet(pTimer);

	if (d == NULL)
	{
		return 0;
	}

	return SamdTimerTrigCnt(d) - (d->bCapture ? 1 : 0);
}

static bool SamdTimerStart(SamdTimerData_t *pData, int IntPrio)
{
	return pData->pOps->Setup(pData) &&
		   (pData->pTickOps == NULL || pData->pTickOps->Open(pData, IntPrio)) &&
		   SamdTimerResetCounter(pData) && SamdTimerRun(pData, true);
}

// New prescaler: the counter restarts from zero, the trigger periods are
// converted to the new frequency
static uint32_t SamdTimerSetFrequency(TimerDev_t * const pTimer, uint32_t Freq)
{
	SamdTimerData_t *d = SamdTimerGet(pTimer);
	uint32_t presc;
	uint32_t freq;

	if (d == NULL)
	{
		return 0;
	}

	uint32_t base = SystemPeriphClockGet(SamdTimerIsRtc(d) ? SAMD_GCLK_LF : SAMD_GCLK_MAIN);
	uint32_t previous = d->BaseFreq;

	d->BaseFreq = base;
	if (!SamdTimerPlan(d, Freq, &presc, &freq))
	{
		d->BaseFreq = previous;

		return 0;
	}

	// The prescaler is written with the counter stopped
	if (!SamdTimerRun(d, false))
	{
		d->BaseFreq = 0;

		return 0;
	}

	uint32_t state = DisableInterrupt();

	d->Prescaler = presc;
	d->Compare = 0;
	pTimer->Freq = freq;
	pTimer->nsPeriod = (1000000000U + freq / 2U) / freq;

	for (int i = 0; i < SamdTimerTrigCnt(d); i++)
	{
		SamdTimerTrig_t *trig = &d->pTrig[i];

		if (trig->bActive)
		{
			uint64_t period = trig->Info.nsPeriod;

			(void)SamdTimerPeriod(freq, period, &trig->Ticks, &period);
			trig->Info.nsPeriod = period;
		}
	}
	EnableInterrupt(state);

	bool res = SamdTimerStart(d, (int)NVIC_GetPriority(d->IrqNo));

	if (!res)
	{
		// Partial setup cannot be resumed, even if the source is unchanged.
		// A successful frequency selection is required before Enable.
		d->BaseFreq = 0;
	}

	return res ? freq : 0;
}

static int SamdTimerFindAvailTrigger(TimerDev_t * const pTimer)
{
	SamdTimerData_t *d = SamdTimerGet(pTimer);
	int res = -1;

	if (d == NULL)
	{
		return -1;
	}

	uint32_t state = DisableInterrupt();
	for (int i = 0; i < SamdTimerTrigCnt(d); i++)
	{
		if (!d->pTrig[i].bActive && i != SamdTimerCaptChan(d))
		{
			res = i;
			break;
		}
	}
	EnableInterrupt(state);

	return res;
}

static void SamdTimerDisableTrigger(TimerDev_t * const pTimer, int TrigNo)
{
	SamdTimerData_t *d = SamdTimerGet(pTimer);
	bool check;

	if (d == NULL || TrigNo < 0 || TrigNo >= SamdTimerTrigCnt(d) || TrigNo == SamdTimerCaptChan(d))
	{
		return;
	}

	// No synchronized register written, no wait
	uint32_t state = DisableInterrupt();
	d->pTrig[TrigNo].bActive = false;
	(void)SamdTimerArm(d, TrigNo, false, 0, &check);
	SamdTimerUnlock(d, state);
}

static uint64_t SamdTimerEnableTrigger(TimerDev_t * const pTimer, int TrigNo, uint64_t nsPeriod,
									   TIMER_TRIG_TYPE Type, TimerTrigEvtHandler_t const Handler,
									   void * const pContext)
{
	SamdTimerData_t *d = SamdTimerGet(pTimer);
	uint32_t ticks;
	uint64_t actual;
	uint32_t state;
	uint64_t count;
	bool check = false;
	uint32_t seq = 0;

	if (d == NULL || TrigNo < 0 || TrigNo >= SamdTimerTrigCnt(d) || TrigNo == SamdTimerCaptChan(d) ||
		(Type != TIMER_TRIG_TYPE_SINGLE && Type != TIMER_TRIG_TYPE_CONTINUOUS) ||
		!SamdTimerPeriod(pTimer->Freq, nsPeriod, &ticks, &actual))
	{
		return 0;
	}

	if (!SamdTimerLockArm(d, &state, &count))
	{
		return 0;
	}

	SamdTimerTrig_t *trig = &d->pTrig[TrigNo];

	trig->Info.Type = Type;
	trig->Info.nsPeriod = actual;
	trig->Info.Handler = Handler;
	trig->Info.pContext = pContext;
	trig->Ticks = ticks;
	trig->Deadline = count + ticks;
	trig->bActive = true;

	if (SamdTimerArm(d, TrigNo, true, count, &check))
	{
		seq = trig->Seq;
	}
	else
	{
		trig->bActive = false;
		actual = 0;
	}
	// The caller may enter Standby immediately with interrupts masked.
	// Resuming continuous RTC reads here can request a SYNCRDY IRQ before
	// the compare. SamdTimerLock restarts reads when the count is needed,
	// including for the close-deadline check and the compare handler.
	EnableInterrupt(state);

	if (check)
	{
		SamdTimerCheck(d, TrigNo, seq);
	}

	return actual;
}

// Capture of the last compare channel on or off, with the counter state
// kept. Interrupts disabled for the register accesses.
static bool SamdTimerCapture(SamdTimerData_t *pData, bool bEnable)
{
	uint32_t state = DisableInterrupt();

	pData->bCapture = bEnable;
	bool res = pData->pOps->Capture(pData, bEnable);

	EnableInterrupt(state);

	return res;
}

// External trigger off: no event from the EIC line, no capture, channel
// released
static void SamdTimerExtOff(SamdTimerData_t *pData)
{
	if (!pData->bExtOn)
	{
		return;
	}

	(void)SamdEicEvent(pData->ExtLine, IOPINSENSE_DISABLE);
	(void)SamdTimerCapture(pData, false);
	SamdEvsysClose(pData->ExtChan, pData->EvUser);
	pData->bExtOn = false;
}

void TimerDisableExtTrigger(TimerDev_t * const pTimer)
{
	SamdTimerData_t *d = SamdTimerGet(pTimer);

	if (d != NULL)
	{
		SamdTimerExtOff(d);
	}
}

// The EIC line TrigDevNo goes through an asynchronous event channel to the
// capture input of the last compare channel, which is then not a trigger.
// The RTC and SysTick have no capture.
bool TimerEnableExtTrigger(TimerDev_t * const pTimer, int TrigDevNo, TIMER_EXTTRIG_SENSE Sense)
{
	SamdTimerData_t *d = SamdTimerGet(pTimer);
	IOPINSENSE sense;

	if (d == NULL)
	{
		return false;
	}

	switch (Sense)
	{
		case TIMER_EXTTRIG_SENSE_DISABLE:
			SamdTimerExtOff(d);
			return true;
		case TIMER_EXTTRIG_SENSE_LOW_TRANSITION:
			sense = IOPINSENSE_LOW_TRANSITION;
			break;
		case TIMER_EXTTRIG_SENSE_HIGH_TRANSITION:
			sense = IOPINSENSE_HIGH_TRANSITION;
			break;
		case TIMER_EXTTRIG_SENSE_TOGGLE:
			sense = IOPINSENSE_TOGGLE;
			break;
		default:
			return false;
	}

	if (d->pOps->Capture == NULL || d->EvUser < 0 || TrigDevNo < 0 || TrigDevNo >= EIC_EXTINT_NUM ||
		d->pTrig[d->NbTrig - 1].bActive)
	{
		return false;
	}

	SamdTimerExtOff(d);
	s_SamdTimerExtOff = SamdTimerExtOff;

	int chan = SamdEvsysOpen(SAMD_EVSYS_GEN_EIC_EXTINT(TrigDevNo), SAMD_EVSYS_PATH_ASYNC, SAMD_EVSYS_EDGE_NONE,
							 d->EvUser, NULL, NULL, 0);

	if (chan < 0)
	{
		return false;
	}

	d->ExtChan = (int8_t)chan;
	d->ExtLine = (int8_t)TrigDevNo;
	d->bExtOn = true;

	// The capture before the events
	if (!SamdTimerCapture(d, true) || !SamdEicEvent(TrigDevNo, sense))
	{
		SamdTimerExtOff(d);

		return false;
	}

	return true;
}

// Tick interrupt of the RTC, from its periodic event channel
static void SamdTimerTick(int Chan, void *pCtx)
{
	SamdTimerData_t *d = (SamdTimerData_t *)pCtx;
	TimerDev_t *timer = d->pTimer;

	(void)Chan;

	if (timer != NULL && d->bRunning && timer->EvtHandler != NULL)
	{
		timer->EvtHandler(timer, TIMER_EVT_TICK);
	}
}

static void SamdTimerTickClose(SamdTimerData_t *pData)
{
	if (pData->bTickOn)
	{
		SamdEvsysClose(pData->TickChan, SAMD_EVSYS_USER_NONE);
		pData->bTickOn = false;
	}
}

// Event channel of the RTC tick, for the periodic event of the prescaler
static bool SamdTimerTickOpen(SamdTimerData_t *pData, int IntPrio)
{
	SamdTimerTickClose(pData);

	uint32_t gen = SamdTimerIsRtc(pData) ? pData->pOps->pRtc->TickGen(pData) : 0U;

	if (gen == 0U)
	{
		return !pData->bTick;
	}

	// The RTC is on another clock generator: resynchronized path
	int chan = SamdEvsysOpen((int)gen, SAMD_EVSYS_PATH_RESYNC, SAMD_EVSYS_EDGE_RISE, SAMD_EVSYS_USER_NONE,
							 SamdTimerTick, pData, IntPrio);

	pData->TickChan = (int8_t)chan;
	pData->bTickOn = chan >= 0;

	return chan >= 0;
}

// Interrupt of a timer device: overflow event, then the triggers whose
// deadline is reached, all from one count. The callbacks run with
// interrupts enabled.
static void SamdTimerService(SamdTimerData_t *d, bool bRtc, int NbTrig)
{
	TimerDev_t *timer = d->pTimer;
	struct {
		TimerTrigEvtHandler_t Handler;
		void *pContext;
		uint32_t Seq;
		bool bFired;
		bool bCheck;
	} pending[SAMD_TIMER_TRIG_MAXCNT];
	uint32_t state;
	uint64_t count;

	// RTC: the SYNCRDY interrupt alone needs no count
	if (bRtc)
	{
		state = DisableInterrupt();

		bool evt = d->pOps->pRtc->Event(d) || d->bOverflow;

		for (int i = 0; i < NbTrig; i++)
		{
			evt = evt || (d->pTrig[i].bActive && d->pTrig[i].bDue);
		}
		EnableInterrupt(state);

		if (!evt)
		{
			return;
		}
	}

	if (!SamdTimerLock(d, &state, &count, false))
	{
		// No count: the flags are cleared, the matched triggers due at the
		// next interrupt
		state = DisableInterrupt();
		for (int i = 0; i < NbTrig; i++)
		{
			if ((bRtc || i != SamdTimerCaptChan(d)) && d->pOps->Matched(d, i) && d->pTrig[i].bActive)
			{
				d->pTrig[i].bDue = true;
			}
		}
		if (d->pOps->Overflow(d))
		{
			timer->Rollover += SamdTimerSpan(d);
			d->bOverflow = true;
		}
		SamdTimerUnlock(d, state);

		return;
	}

	uint32_t epoch = d->Epoch;
	bool matched[SAMD_TIMER_TRIG_MAXCNT];

	for (int i = 0; i < NbTrig; i++)
	{
		matched[i] = (bRtc || i != SamdTimerCaptChan(d)) && d->pOps->Matched(d, i);
	}

	// External trigger captured before the count read again below
	uint32_t capt = 0;
	bool ext = !bRtc && d->bCapture && d->pOps->Captured(d, &capt);

	// A TC or TCC compare can match after the count was read, the count is
	// read again after the flags. The RTC count is not readable after the
	// flag write: a match that close is in the lag.
	if (!bRtc)
	{
		(void)SamdTimerNow(d, &count);
	}

	if (ext)
	{
		// The capture is less than a counter turn before the count
		uint32_t back = ((uint32_t)count - capt) & d->CountMask;

		capt = count >= back ? (uint32_t)count - back : 0;
	}

	for (int i = 0; i < NbTrig; i++)
	{
		SamdTimerTrig_t *trig = &d->pTrig[i];
		uint64_t now = count;

		pending[i].bFired = false;
		pending[i].bCheck = false;

		if (!trig->bActive)
		{
			continue;
		}

		if (!trig->bDue && now < trig->Deadline)
		{
			// The RTC count is late, a compare match that close is the
			// deadline
			if (!matched[i] || !bRtc || trig->Deadline - now > d->pOps->pRtc->Lag(d))
			{
				continue;
			}
			now = trig->Deadline;
			d->Floor = now;
		}

		pending[i].bFired = true;
		pending[i].Handler = trig->Info.Handler;
		pending[i].pContext = trig->Info.pContext;

		if (trig->Info.Type == TIMER_TRIG_TYPE_SINGLE)
		{
			trig->bActive = false;
			(void)SamdTimerArm(d, i, false, count, &pending[i].bCheck);
		}
		else
		{
			// Keeps the phase, missed periods are one event. No division
			// when on time.
			if (now < trig->Deadline + trig->Ticks)
			{
				trig->Deadline += trig->Ticks;
			}
			else
			{
				trig->Deadline = SamdTimerNextDeadline(trig->Deadline, trig->Ticks, now);
			}
			(void)SamdTimerArm(d, i, true, count, &pending[i].bCheck);
		}
		pending[i].Seq = trig->Seq;
	}

	// Also an overflow found by the TC reads of SamdTimerArm
	bool overflow = d->bOverflow;

	d->bOverflow = false;
	SamdTimerUnlock(d, state);

	if (overflow && timer->EvtHandler)
	{
		timer->EvtHandler(timer, TIMER_EVT_COUNTER_OVR);
	}

	// The count captured at the external trigger in LastCount
	if (ext && timer->EvtHandler && epoch == d->Epoch && d->bRunning)
	{
		timer->LastCount = capt;
		timer->EvtHandler(timer, TIMER_EVT_EXTTRIG);
	}

	for (int i = 0; i < NbTrig; i++)
	{
		if (pending[i].bCheck)
		{
			SamdTimerCheck(d, i, pending[i].Seq);
		}
	}

	for (int i = 0; i < NbTrig; i++)
	{
		// A callback reset, reconfigured or stopped the timer
		if (epoch != d->Epoch || !d->bRunning)
		{
			return;
		}

		// Not when a callback before changed this trigger
		if (pending[i].bFired && d->pTrig[i].Seq == pending[i].Seq)
		{
			if (pending[i].Handler)
			{
				pending[i].Handler(timer, i, pending[i].pContext);
			}
			if (timer->EvtHandler)
			{
				timer->EvtHandler(timer, TIMER_EVT_TRIGGER(i));
			}
		}
	}
}

static void SamdRtcTimerIrq(SamdTimerData_t *pData)
{
	SamdTimerService(pData, true, SAMD_RTC_TIMER_TRIG_MAXCNT);
}

static void SamdCounterTimerIrq(SamdTimerData_t *pData)
{
	SamdTimerService(pData, false, pData->NbTrig);
}

void SamdTimerIrq(int DevNo)
{
	SamdTimerData_t *d = s_SamdTimerData[DevNo];

	if (d != NULL && d->bRunning)
	{
		d->pOps->Irq(d);
	}
}

// A timer device not bound to any timer, its interrupt off
static void SamdTimerRelease(SamdTimerData_t *pData)
{
	if (s_SamdTimerExtOff != NULL)
	{
		s_SamdTimerExtOff(pData);
	}
	if (pData->pTickOps != NULL)
	{
		pData->pTickOps->Close(pData);
	}

	uint32_t state = DisableInterrupt();

	for (int i = 0; i < pData->NbTrig; i++)
	{
		pData->pTrig[i].bActive = false;
		pData->pTrig[i].Seq++;
	}
	s_SamdTimerData[pData->pTimer->DevNo] = NULL;
	pData->pTimer = NULL;
	EnableInterrupt(state);
}

// Release this handle's previous timer, or the selected hardware timer.
static bool SamdTimerReleaseBinding(TimerDev_t *pTimer, int DevNo)
{
	for (int i = 0; i < SAMD_TIMER_MAXCNT; i++)
	{
		if (s_SamdTimerData[i] != NULL && (i == DevNo || s_SamdTimerData[i]->pTimer == pTimer) &&
			s_SamdTimerData[i]->bRunning)
		{
			return false;
		}
	}
	// A timer held by another Timer object stays with it until its PowerOff
	if (DevNo >= 0 && DevNo < SAMD_TIMER_MAXCNT && s_SamdTimerData[DevNo] != NULL &&
		s_SamdTimerData[DevNo]->pTimer != pTimer)
	{
		return false;
	}
	for (int i = 0; i < SAMD_TIMER_MAXCNT; i++)
	{
		if (s_SamdTimerData[i] != NULL &&
			(i == DevNo || s_SamdTimerData[i]->pTimer == pTimer))
		{
			if (!TimerPowerOff(s_SamdTimerData[i]->pTimer))
			{
				return false;
			}
		}
	}
	return true;
}

static bool SamdSysTickPowerOff(TimerDev_t * const pTimer)
{
	uint32_t state;
	bool stopped;

	state = DisableInterrupt();
	stopped = s_SamdSysTickOwner == pTimer && SysTickTimerPowerOff(pTimer);
	if (stopped)
	{
		s_SamdSysTickOwner = NULL;
		s_SamdSysTickBusy = NULL;
	}
	EnableInterrupt(state);
	return stopped;
}

// APBC clocks of the other timer on the same generic clock channel, in
// virtual device order. A peripheral outside the timer driver can own it.
static const uint32_t s_SamdTimerPeerMask[SAMD_TIMER_MAXCNT] = {
	0,	// RTC
#if defined(TC3_REGS)
	PM_APBCMASK_TCC2_Msk, PM_APBCMASK_TC5_Msk, PM_APBCMASK_TC4_Msk,
#if SAMD_TC_TIMER_MAXCNT > 3
	PM_APBCMASK_TC7_Msk, PM_APBCMASK_TC6_Msk,
#endif
	PM_APBCMASK_TCC1_Msk, PM_APBCMASK_TCC0_Msk, PM_APBCMASK_TC3_Msk
#else
	PM_APBCMASK_TC2_Msk, PM_APBCMASK_TC1_Msk, 0
#endif
};

static bool SamdTimerPowerOff(TimerDev_t * const pTimer)
{
	SamdTimerData_t *pData;
	uint32_t state;

	state = DisableInterrupt();
	pData = SamdTimerGet(pTimer);
	if (pData == NULL || !SamdTimerRun(pData, false))
	{
		EnableInterrupt(state);
		return false;
	}
	SamdTimerRelease(pData);
	NVIC_ClearPendingIRQ(pData->IrqNo);
	if ((PM_REGS->PM_APBCMASK & s_SamdTimerPeerMask[pTimer->DevNo]) == 0U &&
		!SamdGclkChannelDisable(pData->GclkId))
	{
		pData->pTimer = pTimer;
		s_SamdTimerData[pTimer->DevNo] = pData;
		EnableInterrupt(state);
		return false;
	}
	if (SamdTimerIsRtc(pData))
	{
		PM_REGS->PM_APBAMASK &= ~PM_APBAMASK_RTC_Msk;
	}
	else
	{
		PM_REGS->PM_APBCMASK &= ~pData->ApbMask;
	}
	pTimer->PowerOff = NULL;
	pTimer->DevNo = -1;
	pTimer->Freq = 0U;
	EnableInterrupt(state);
	return true;
}

// Keep TimerInit small so LTO can discard the unused initializer at each call.
static __attribute__((noinline)) bool SamdSysTickInit(TimerDev_t * const pTimer, const TimerCfg_t * const pCfg)
{
	// A timer held by another Timer object stays with it until its PowerOff
	if (SysTickTimerEnabled() || (s_SamdSysTickOwner != NULL && s_SamdSysTickOwner != pTimer))
	{
		return false;
	}
	if (s_SamdReleaseHardware != NULL && !s_SamdReleaseHardware(pTimer, -1))
	{
		return false;
	}
	if (!SysTickTimerInit(pTimer, pCfg))
	{
		return false;
	}
	pTimer->DevNo = pCfg->DevNo;
	pTimer->nsSetup = s_SamdTimerSetup[pCfg->DevNo];
	pTimer->PowerOff = SamdSysTickPowerOff;
	s_SamdSysTickBusy = SysTickTimerEnabled;
	s_SamdSysTickOwner = pTimer;

	return true;
}

static __attribute__((noinline)) bool SamdHardwareTimerInit(TimerDev_t *pTimer,
	const TimerCfg_t *pCfg, SamdTimerData_t *d, const SamdTimerOps_t *ops,
	const SamdTimerTickOps_t *tickOps)
{
	int DevNo = pCfg->DevNo;

	if (s_SamdSysTickOwner == pTimer && s_SamdSysTickBusy())
	{
		return false;
	}

	if (d->bRunning)
	{
		return false;
	}
	const SamdTimerHw_t *hw = &s_SamdTimerHw[DevNo];

	// Constants of the DevNo, the same if the device is bound
	d->pOps = ops;
	d->pReg = hw->pReg;
	d->IrqNo = hw->IrqNo;
	d->ApbMask = hw->ApbMask;
	d->GclkId = hw->GclkId;
	d->NbTrig = hw->NbTrig;
	d->CountMask = UINT32_MAX >> (32U - hw->CntBits);
	d->EvUser = hw->EvUser;

	// Clock source: the RTC runs on generator 1 from the low frequency
	// oscillator of g_McuOsc, the TC and TCC on the main clock
	if (SamdTimerIsRtc(d))
	{
		static const TIMER_CLKSRC s_LfSrc[] = { TIMER_CLKSRC_LFRC, TIMER_CLKSRC_LFXTAL, TIMER_CLKSRC_EXT };
		TIMER_CLKSRC lf = s_LfSrc[GetLowFreqOscType()];

		if (pCfg->ClkSrc != TIMER_CLKSRC_DEFAULT && pCfg->ClkSrc != lf)
		{
			return false;
		}
		d->BaseFreq = SystemPeriphClockGet(SAMD_GCLK_LF);
	}
	else
	{
		if (pCfg->ClkSrc != TIMER_CLKSRC_DEFAULT)
		{
			return false;
		}
		d->BaseFreq = SystemPeriphClockGet(SAMD_GCLK_MAIN);
	}

	uint32_t presc;
	uint32_t freq;

	s_SamdReleaseHardware = SamdTimerReleaseBinding;
	if (!SamdTimerReleaseBinding(pTimer, DevNo))
	{
		return false;
	}
	if (s_SamdSysTickOwner == pTimer && !TimerPowerOff(pTimer))
	{
		return false;
	}

	d->bCapture = false;
	d->bTick = pCfg->bTickInt;
	d->pTickOps = tickOps;

	if (!SamdTimerPlan(d, pCfg->Freq, &presc, &freq))
	{
		return false;
	}

	SamdTimerNvic(d, false);
	NVIC_SetPriority(d->IrqNo, SamdIrqPrio(pCfg->IntPrio));

	d->Prescaler = presc;
	d->Compare = 0;
	d->bRunning = false;
	d->bOverflow = false;
	d->bResetOvf = false;

	pTimer->DevNo = DevNo;
	pTimer->Freq = freq;
	pTimer->nsPeriod = (1000000000U + freq / 2U) / freq;
	pTimer->nsSetup = s_SamdTimerSetup[DevNo];
	pTimer->Rollover = 0;
	pTimer->LastCount = 0;
	pTimer->EvtHandler = pCfg->EvtHandler;
	pTimer->Disable = SamdTimerDisable;
	pTimer->PowerOff = SamdTimerPowerOff;
	pTimer->Enable = SamdTimerEnable;
	pTimer->Reset = SamdTimerReset;
	pTimer->GetTickCount = SamdTimerGetTickCount;
	pTimer->SetFrequency = SamdTimerSetFrequency;
	pTimer->GetMaxTrigger = SamdTimerGetMaxTrigger;
	pTimer->FindAvailTrigger = SamdTimerFindAvailTrigger;
	pTimer->DisableTrigger = SamdTimerDisableTrigger;
	pTimer->EnableTrigger = SamdTimerEnableTrigger;

	d->pTimer = pTimer;
	s_SamdTimerData[DevNo] = d;

	bool res = SamdTimerStart(d, pCfg->IntPrio);

	if (!res)
	{
		(void)SamdTimerRun(d, false);
		SamdTimerRelease(d);
	}

	return res;
}

// Keep the public symbol for native callers. LTO must inline the device selection
// at each call site so constant device numbers do not retain other timer drivers.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wattributes"
__attribute__((always_inline)) bool TimerInit(TimerDev_t * const pTimer, const TimerCfg_t * const pCfg)
{
	int dev;
	bool rtc;
	const SamdTimerOps_t *ops;

	if (pTimer == NULL || pCfg == NULL || pCfg->IntPrio < 0)
	{
		return false;
	}
	dev = pCfg->DevNo;
	rtc = dev == 0;
	if (dev < 0 || dev > SAMD_SYSTICK_TIMER_DEVNO || (!rtc && pCfg->bTickInt))
	{
		return false;
	}
	if (dev == SAMD_SYSTICK_TIMER_DEVNO)
	{
		return SamdSysTickInit(pTimer, pCfg);
	}
	ops = rtc ? &s_SamdRtcOps :
		(dev < SAMD_RTC_TIMER_MAXCNT + SAMD_TC_TIMER_MAXCNT ? &s_SamdTcOps : &s_SamdTccOps);
	return SamdHardwareTimerInit(pTimer, pCfg, SamdTimerStorage(dev), ops,
		pCfg->bTickInt ? &s_SamdTickOps : NULL);
}
#pragma GCC diagnostic pop

int TimerGetLowFreqDevCount(void)
{
	return SAMD_RTC_TIMER_MAXCNT;
}

int TimerGetHighFreqDevCount(void)
{
	return SAMD_TC_TIMER_MAXCNT + SAMD_TCC_TIMER_MAXCNT + 1;
}

int TimerGetHighFreqDevNo(void)
{
	return SAMD_RTC_TIMER_MAXCNT;
}
