/* SAM4L protected peripheral clock mask. Copyright (c) 2026 I-SYST inc. MIT License. */
#ifndef __SAM4L_POWER_H__
#define __SAM4L_POWER_H__

#include <stddef.h>
#include "sam4lxxx.h"

#include "coredev/iopincfg.h"

void Sam4lGpioSense(int PortNo, int PinNo, IOPINSENSE Sense);

#define SAM4L_BACKUP_WAKE_EIC (1UL << 0)

static inline void Sam4lPowerClockEnable(uint32_t Mask)
{
	uint32_t value;

	value = SAM4L_PM->PM_PBDMASK | Mask;

	SAM4L_PM->PM_UNLOCK = PM_UNLOCK_KEY(0xaa) |
			PM_UNLOCK_ADDR(offsetof(Pm, PM_PBDMASK));
	SAM4L_PM->PM_PBDMASK = value;
}

#endif
