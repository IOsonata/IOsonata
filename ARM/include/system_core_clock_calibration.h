/**-------------------------------------------------------------------------
@file	system_core_clock_calibration.h

@brief	ARM System Core delay-factor calculation and optional calibration.

Calibration uses CPU-local DWT when available, or an HF hardware Timer
measurement supplied by CoreClockTest. Runtime delays never read DWT.
This header contains no vendor or MCU-specific conditional behavior.

@author	Hoang Nguyen Hoan
@date	Nov. 22, 2026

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
#ifndef __ARM_SYSTEM_CORE_CLOCK_CALIBRATION_H__
#define __ARM_SYSTEM_CORE_CLOCK_CALIBRATION_H__

#include "idelay.h"

typedef struct {
	uint32_t CpuHz;
	uint32_t UsLoopsPerSecond;
	uint32_t NsLoopsPerSecond;
	uint32_t CallCycles;	// 0: the Arm delays are timed by their loop rates
	bool Measured;
} DelayCalibrationPoint_t;

// DWT is available only to the explicit calibration probe, never runtime delay.
#if defined(DWT) && defined(CoreDebug) && \
	defined(DWT_CTRL_CYCCNTENA_Msk) && \
	defined(CoreDebug_DEMCR_TRCENA_Msk) && \
	(!defined(__DWT_PRESENT) || (__DWT_PRESENT == 1U))
#define ARM_DELAY_CAL_DWT_AVAILABLE 1
#else
#define ARM_DELAY_CAL_DWT_AVAILABLE 0
#endif

#define ARM_DELAY_CAL_LOOPS	8192U
// nsDelay of ARM_DELAY_CAL_LOOPS loops at one loop per ns
#define ARM_DELAY_CAL_NS	ARM_DELAY_CAL_LOOPS

// Loop rates of the delay factors, rounded up: the inverse of UsDelayFactor
// and NsDelayFactor, a factor from the rate gives the same factor back.
static inline uint32_t UsDelayLoopsPerSecond(uint32_t Factor)
{
	return (uint32_t)(((uint64_t)Factor * 1000000U + 65535U) >> 16);
}

static inline uint32_t NsDelayLoopsPerSecond(uint32_t Factor)
{
	return (uint32_t)(((uint64_t)Factor * 1000000000U + 65535U) >> 16);
}

// Cycles of ARM_DELAY_CAL_LOOPS iterations, measured by ArmDelayCalibrate.
typedef struct {
	uint32_t UsCycles;
	uint32_t NsCycles;
	uint32_t CpuHz;
	bool Measured;
} ArmDelayCalibration_t;

// Recalculate BOTH delay factors after every actual CPU frequency change.
// Uses the cached loop cost; never starts a counter or disables interrupts.
// Returns false if no valid loop cost or CPU frequency is available.
static inline bool ArmDelayClockUpdate(ArmDelayCalibration_t *pCal, uint32_t CpuHz)
{
	uint64_t usFactor;
	uint64_t nsFactor;

	if (pCal == NULL || CpuHz == 0U ||
		pCal->UsCycles == 0U || pCal->NsCycles == 0U)
	{
		return false;
	}

	usFactor = ((uint64_t)CpuHz * ARM_DELAY_CAL_LOOPS) / pCal->UsCycles;
	nsFactor = ((uint64_t)CpuHz * ARM_DELAY_CAL_LOOPS) / pCal->NsCycles;

	if (usFactor == 0U || nsFactor == 0U ||
		usFactor > UINT32_MAX || nsFactor > UINT32_MAX)
	{
		return false;
	}

	SystemMicroSecLoopCnt = UsDelayFactor((uint32_t)usFactor);
	SystemnsDelayFactor = NsDelayFactor((uint32_t)nsFactor);
	pCal->CpuHz = CpuHz;

	return true;
}

// Generic factor calculation using a target's existing loop divisors in
// cycles-per-iteration * 1000000. Preserve their previous calibration
// constants exactly, and call after every successful CPU frequency change.
// The function is pure clock-factor arithmetic: no calibration delay or
// higher-level timer dependency.
static inline bool ArmDelayClockSetDivisors(uint32_t CpuHz,
	uint64_t UsDivisor, uint64_t NsDivisor)
{
	uint64_t usFactor;
	uint64_t nsFactor;

	if (CpuHz == 0U || UsDivisor == 0U || NsDivisor == 0U)
	{
		return false;
	}

#ifdef __GNUC__
	// Integral cycles per loop cancel the common million in both ratios.
	if (__builtin_constant_p(UsDivisor) && __builtin_constant_p(NsDivisor) &&
		UsDivisor % 1000000U == 0U && NsDivisor % 1000000U == 0U &&
		UsDivisor / 1000000U <= UINT32_MAX && NsDivisor / 1000000U <= UINT32_MAX)
	{
		usFactor = CpuHz / (uint32_t)(UsDivisor / 1000000U);
		nsFactor = CpuHz / (uint32_t)(NsDivisor / 1000000U);
	}
	else
#endif
	{
		usFactor = ((uint64_t)CpuHz * 1000000ULL) / UsDivisor;
		nsFactor = ((uint64_t)CpuHz * 1000000ULL) / NsDivisor;
	}

	if (usFactor == 0U || nsFactor == 0U ||
		usFactor > UINT32_MAX || nsFactor > UINT32_MAX)
	{
		return false;
	}

	SystemMicroSecLoopCnt = UsDelayFactor((uint32_t)usFactor);
	SystemnsDelayFactor = NsDelayFactor((uint32_t)nsFactor);

	return true;
}

// Optional CPU-cycle measurement of the assembly fallback, not DWT waits.
// This is an explicit foreground initialization operation, not a clock
// change callback. The measured costs are cached; later frequency changes
// only call ArmDelayClockUpdate without timing loops or interrupt masking.
// Returns false on MCUs without an accessible DWT cycle counter; in that
// case, existing per-target fallback factors remain in effect.
static inline bool ArmDelayCalibrate(ArmDelayCalibration_t *pCal, uint32_t CpuHz)
{
#if ARM_DELAY_CAL_DWT_AVAILABLE
	uint32_t prevMask;
	uint32_t prevTrace;
	uint32_t prevCtrl;
	uint32_t prevUsFactor;
	uint32_t prevNsFactor;
	uint32_t start;
	uint32_t usCycles;
	uint32_t nsCycles;
	uint32_t i;
	bool valid;

	if (pCal == NULL || CpuHz == 0U || __get_IPSR() != 0U)
	{
		return false;
	}
	prevMask = __get_PRIMASK();
	__disable_irq();
	prevTrace = CoreDebug->DEMCR;
	prevUsFactor = SystemMicroSecLoopCnt;
	prevNsFactor = SystemnsDelayFactor;
	usCycles = 0U;
	nsCycles = 0U;
	valid = false;

	CoreDebug->DEMCR = prevTrace | CoreDebug_DEMCR_TRCENA_Msk;
	__DSB();
	__ISB();
	prevCtrl = DWT->CTRL;
#if defined(DWT_CTRL_NOCYCCNT_Msk)
	if ((prevCtrl & DWT_CTRL_NOCYCCNT_Msk) == 0U)
#endif
	{
		DWT->CTRL = prevCtrl | DWT_CTRL_CYCCNTENA_Msk;
		__DSB();
		__ISB();
		start = DWT->CYCCNT;
		for (i = 0U; i < 64U; i++)
		{
			__NOP();
		}
		valid = DWT->CYCCNT != start;
		if (valid)
		{
			// One loop per us and per ns: the delays run the count in loops
			SystemMicroSecLoopCnt = 1UL << 16;
			SystemnsDelayFactor = 1UL << 16;

			usDelay(ARM_DELAY_CAL_LOOPS);
			start = DWT->CYCCNT;
			usDelay(ARM_DELAY_CAL_LOOPS);
			usCycles = DWT->CYCCNT - start;

			nsDelay(ARM_DELAY_CAL_NS);
			start = DWT->CYCCNT;
			nsDelay(ARM_DELAY_CAL_NS);
			nsCycles = DWT->CYCCNT - start;
			valid = usCycles != 0U && nsCycles != 0U;
		}
	}
	SystemMicroSecLoopCnt = prevUsFactor;
	SystemnsDelayFactor = prevNsFactor;
	DWT->CTRL = prevCtrl;
	CoreDebug->DEMCR = prevTrace;
	__DSB();
	__ISB();
	__set_PRIMASK(prevMask);

	if (valid)
	{
		pCal->UsCycles = usCycles;
		pCal->NsCycles = nsCycles;
		pCal->Measured = true;
		valid = ArmDelayClockUpdate(pCal, CpuHz);
	}
	return valid;
#else
	(void)pCal;
	(void)CpuHz;
	return false;
#endif
}

/**
 * @brief Measure delay factors with DWT, leaving runtime factors unchanged.
 *
 * The application calls this explicitly from foreground context. Targets
 * without DWT return false and may use the generic high-frequency timer test.
 */
static inline bool DelayCalibrationMeasure(DelayCalibrationPoint_t *pPoint)
{
	ArmDelayCalibration_t measured;
	uint32_t oldUs;
	uint32_t oldNs;
	uint32_t cpuHz;
	bool success;

	if (pPoint == NULL)
	{
		return false;
	}
	cpuHz = SystemCoreClockGet();
	pPoint->CpuHz = cpuHz;
	pPoint->UsLoopsPerSecond = 0U;
	pPoint->NsLoopsPerSecond = 0U;
	pPoint->CallCycles = 0U;
	pPoint->Measured = false;

	oldUs = SystemMicroSecLoopCnt;
	oldNs = SystemnsDelayFactor;
	measured.UsCycles = 0U;
	measured.NsCycles = 0U;
	measured.CpuHz = 0U;
	measured.Measured = false;
	success = ArmDelayCalibrate(&measured, cpuHz);

	if (success)
	{
		pPoint->UsLoopsPerSecond = UsDelayLoopsPerSecond(SystemMicroSecLoopCnt);
		pPoint->NsLoopsPerSecond = NsDelayLoopsPerSecond(SystemnsDelayFactor);
		pPoint->Measured = true;
	}
	SystemMicroSecLoopCnt = oldUs;
	SystemnsDelayFactor = oldNs;
	return success;
}

// The high-frequency Timer reports recommended default factors.
// Measuring does not replace production factors.
static inline bool DelayCalibrationFromTimer(uint32_t CpuHz,
	uint32_t UsElapsed, uint32_t NsElapsed,
	DelayCalibrationPoint_t *pPoint)
{
	uint64_t us;
	uint64_t ns;

	if (pPoint == NULL || CpuHz == 0U ||
		UsElapsed == 0U || NsElapsed == 0U)
	{
		return false;
	}
	us = (uint64_t)UsDelayLoopsPerSecond(SystemMicroSecLoopCnt) * 100000U / UsElapsed;
	ns = (uint64_t)NsDelayLoopsPerSecond(SystemnsDelayFactor) * 100000U / NsElapsed;

	if (us == 0U || ns == 0U || us > UINT32_MAX || ns > UINT32_MAX)
	{
		return false;
	}
	pPoint->CpuHz = CpuHz;
	pPoint->UsLoopsPerSecond = (uint32_t)us;
	pPoint->NsLoopsPerSecond = (uint32_t)ns;
	pPoint->CallCycles = 0U;
	pPoint->Measured = true;
	return true;
}

// Set the delay factors of a point, to time the delays with them. The
// factors in use are saved in pOld first when it is not NULL, a later call
// with them puts them back.
static inline bool DelayCalibrationApply(const DelayCalibrationPoint_t *pPoint,
	DelayCalibrationPoint_t *pOld)
{
	if (pPoint == NULL || pPoint->UsLoopsPerSecond == 0U ||
		pPoint->NsLoopsPerSecond == 0U)
	{
		return false;
	}
	if (pOld != NULL)
	{
		pOld->CpuHz = SystemCoreClockGet();
		pOld->UsLoopsPerSecond = UsDelayLoopsPerSecond(SystemMicroSecLoopCnt);
		pOld->NsLoopsPerSecond = NsDelayLoopsPerSecond(SystemnsDelayFactor);
		pOld->CallCycles = 0U;
		pOld->Measured = false;
	}
	SystemMicroSecLoopCnt = UsDelayFactor(pPoint->UsLoopsPerSecond);
	SystemnsDelayFactor = NsDelayFactor(pPoint->NsLoopsPerSecond);

	return true;
}


#endif // __ARM_SYSTEM_CORE_CLOCK_CALIBRATION_H__
