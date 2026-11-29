/**-------------------------------------------------------------------------
@file	system_core_clock_calibration.h

@brief	RISC-V delay calibration interface for CoreClockTest.

@license
MIT License
Copyright (c) 2026 I-SYST inc. All rights reserved.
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
