/**-------------------------------------------------------------------------
@file	system_core_clock_calibration.h

@brief	RISC-V delay calibration interface for CoreClockTest.

@author	Hoang Nguyen Hoan
@date	Nov. 29, 2026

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
#ifndef __RISCV_SYSTEM_CORE_CLOCK_CALIBRATION_H__
#define __RISCV_SYSTEM_CORE_CLOCK_CALIBRATION_H__

#include <stddef.h>
#include "coredev/system_core_clock.h"
#include "coredev/interrupt.h"
#include "idelay.h"

typedef struct {
	uint32_t CpuHz;
	uint32_t UsLoopsPerSecond;
	uint32_t NsLoopsPerSecond;
	uint32_t CallCycles;	// CPU cycles of a delay call beyond its count
	bool Measured;
} DelayCalibrationPoint_t;

// Delay calls of each kind timed for CallCycles. The nsDelay counts are one
// cycle apart and the usDelay counts 1 us apart, so where the count falls in
// the poll loop is averaged.
#define RISCV_DELAY_CAL_CALLS	32U

// The CPU cycle counter, read inline for the measure, as the delays read it
static inline __attribute__((always_inline)) uint32_t RiscvDelayCalCycle(void)
{
	uint32_t count;

	__asm__ volatile (" csrr %0, " RISCV_CYCLE_CSR "\n" : "=r" (count) : : "memory");

	return count;
}

/**
 * @brief Measure the CPU cycles of a delay call beyond its count.
 *
 * The RISC-V delays count CPU cycles, there is no loop factor to measure.
 * They take RISCV_DELAY_OVERHEAD_CYCLES of the port off each count: this
 * measures the value it should have. With the interrupts off, each call is
 * timed with the cycle counter, from a read before it to a read after it,
 * less the time of two reads; RISCV_DELAY_OVERHEAD_CYCLES is added back. The
 * average of RISCV_DELAY_CAL_CALLS nsDelay calls of 1000 cycles and up, one
 * cycle apart, and as many usDelay calls of 1 us and up goes in CallCycles.
 * The loop rates stay 0: the delays have none.
 */
static inline bool DelayCalibrationMeasure(DelayCalibrationPoint_t *pPoint)
{
	uint32_t cpuHz;
	uint32_t state;
	uint32_t start;
	uint32_t reads;
	uint32_t cnt;
	uint32_t cycles;
	uint32_t i;
	int32_t beyond;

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
	if (cpuHz == 0U)
	{
		return false;
	}

	beyond = (int32_t)(2U * RISCV_DELAY_CAL_CALLS * RISCV_DELAY_OVERHEAD_CYCLES);
	state = DisableInterrupt();
	start = RiscvDelayCalCycle();
	reads = RiscvDelayCalCycle() - start;
	for (i = 0U; i < RISCV_DELAY_CAL_CALLS; i++)
	{
		cnt = (uint32_t)(((uint64_t)(1000U + i) * 1000000000ULL + cpuHz - 1U) / cpuHz);
		cycles = (uint32_t)(((uint64_t)cnt * SystemnsCycleFactor) >> 32);
		start = RiscvDelayCalCycle();
		nsDelay(cnt);
		beyond += (int32_t)(RiscvDelayCalCycle() - start - reads - cycles);

		cycles = (uint32_t)(((uint64_t)(i + 1U) * SystemusCycleFactor) >> 16);
		start = RiscvDelayCalCycle();
		usDelay(i + 1U);
		beyond += (int32_t)(RiscvDelayCalCycle() - start - reads - cycles);
	}
	EnableInterrupt(state);

	if (beyond > 0)
	{
		pPoint->CallCycles = ((uint32_t)beyond + RISCV_DELAY_CAL_CALLS) /
			(2U * RISCV_DELAY_CAL_CALLS);
	}

	return true;
}

static inline bool DelayCalibrationFromTimer(uint32_t CpuHz,
		uint32_t UsElapsed, uint32_t NsElapsed,
		DelayCalibrationPoint_t *pPoint)
{
	(void)UsElapsed;
	(void)NsElapsed;

	if (pPoint != NULL)
	{
		pPoint->CpuHz = CpuHz;
		pPoint->UsLoopsPerSecond = 0U;
		pPoint->NsLoopsPerSecond = 0U;
		pPoint->CallCycles = 0U;
		pPoint->Measured = false;
	}

	return false;
}

// The delays count CPU cycles, there is no delay factor to set
static inline bool DelayCalibrationApply(const DelayCalibrationPoint_t *pPoint,
		DelayCalibrationPoint_t *pOld)
{
	(void)pPoint;
	(void)pOld;

	return false;
}

#endif // __RISCV_SYSTEM_CORE_CLOCK_CALIBRATION_H__
