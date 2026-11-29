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

typedef struct {
	uint32_t CpuHz;
	uint32_t UsLoopsPerSecond;
	uint32_t NsLoopsPerSecond;
	bool Measured;
} DelayCalibrationPoint_t;

// RISC-V ports currently supply no measured loop factors.
static inline bool DelayCalibrationMeasure(DelayCalibrationPoint_t *pPoint)
{
	if (pPoint != NULL)
	{
		pPoint->CpuHz = SystemCoreClockGet();
		pPoint->UsLoopsPerSecond = 0U;
		pPoint->NsLoopsPerSecond = 0U;
		pPoint->Measured = false;
	}

	return false;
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

#endif
