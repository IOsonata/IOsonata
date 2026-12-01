/**-------------------------------------------------------------------------
@file system_power_sam4l.cpp
@brief SAM4L sleep modes, reset reasons, wake pins and backup registers.

Backup mode loses all SRAM. Wakeup resets the core. EIC wake pins use the
backup pin assignments, not the alternative GPIO peripheral routes.
The caller stops DMA and peripheral transfers before entering Backup mode.

@license

MIT License

Copyright (c) 2026 I-SYST inc. All rights reserved.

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
#include "sam4lxxx.h"
#include "coredev/system_core_clock.h"
#include "sam4l_power.h"

// Datasheet 42023H, table 11-3. The device header defines no field names.
#define SAM4L_BACKUP_WAKE_AST (1UL << 1)
#define SAM4L_BACKUP_WAKE_WDT (1UL << 2)
#define SAM4L_BACKUP_WAKE_BOD ((1UL << 3) | (1UL << 4))

uint32_t SystemResetReason(void)
{
	uint32_t reset;
	uint32_t reason;
	uint32_t wake;
	uint32_t state;

	reset = SAM4L_PM->PM_RCAUSE;
	reason = 0;

	if (reset & (PM_RCAUSE_POR | PM_RCAUSE_POR33 | PM_RCAUSE_BOD | PM_RCAUSE_BOD33))
	{
		reason |= SYSTEM_RESET_POWERON;
	}
	if (reset & PM_RCAUSE_EXT)
	{
		reason |= SYSTEM_RESET_PIN;
	}
	if (reset & PM_RCAUSE_WDT)
	{
		reason |= SYSTEM_RESET_WDT;
	}
	// SYSRESETREQ is reported as OCDRST, including software reset requests.
	if (reset & PM_RCAUSE_OCDRST)
	{
		reason |= SYSTEM_RESET_SOFT;
	}
	if (reset & PM_RCAUSE_BKUP)
	{
		state = DisableInterrupt();
		Sam4lPowerClockEnable(PM_PBDMASK_BPM);
		wake = SAM4L_BPM->BPM_BKUPWCAUSE;
		EnableInterrupt(state);
		if (wake & SAM4L_BACKUP_WAKE_EIC)
		{
			reason |= SYSTEM_RESET_WAKE_PIN;
		}
		if (wake & SAM4L_BACKUP_WAKE_AST)
		{
			reason |= SYSTEM_RESET_WAKE_TIMER;
		}
		if (wake & SAM4L_BACKUP_WAKE_WDT)
		{
			reason |= SYSTEM_RESET_WDT;
		}
		if (wake & SAM4L_BACKUP_WAKE_BOD)
		{
			reason |= SYSTEM_RESET_POWERON;
		}
	}
	// Both cause registers retain their value until the next reset/wakeup.
	return reason;
}

// RETENTION: the core and the logic are off, RAM and registers are kept.
// The wake sources are the interrupts the application enabled through the
// device drivers and that work without the main clock: an EIC pin, the AST
// timer, the UART receive wake. No device driver is called from here.
void SystemSleep(void)
{
	uint32_t state;
	uint32_t scr;
	uint32_t clocks;
	uint32_t pmcon;
	uint32_t wakeMask;
	uint32_t irqEnabled;
	uint32_t irqPending;
	uint32_t wakeEic;

	if (__get_IPSR() != 0U)
	{
		return;
	}

	state = DisableInterrupt();

	scr = SCB->SCR;
	clocks = SAM4L_PM->PM_PBDMASK;
	Sam4lPowerClockEnable(PM_PBDMASK_BPM | PM_PBDMASK_BSCIF | PM_PBDMASK_EIC);
	pmcon = SAM4L_BPM->BPM_PMCON;
	wakeMask = SAM4L_PM->PM_IMR & PM_IMR_WAKE;
	irqEnabled = NVIC_GetEnableIRQ(PM_IRQn);
	irqPending = NVIC_GetPendingIRQ(PM_IRQn);

	// The power mode is changed only with the regulator ready
	if ((SAM4L_BSCIF->BSCIF_PCLKSR & BSCIF_PCLKSR_VREGOK) != 0U)
	{
		SAM4L_BPM->BPM_UNLOCK = BPM_UNLOCK_KEY(0xaa) |
			BPM_UNLOCK_ADDR(offsetof(Bpm, BPM_PMCON));
		SAM4L_BPM->BPM_PMCON = (pmcon & ~(BPM_PMCON_BKUP | BPM_PMCON_SLEEP_Msk)) |
			BPM_PMCON_RET;
		(void)SAM4L_BPM->BPM_PMCON;
		SCB->SCR = (scr & ~SCB_SCR_SLEEPONEXIT_Msk) | SCB_SCR_SLEEPDEEP_Msk;

		// The pin driver uses level-triggered EIC wake. Its flag can stay set
		// after the button is released; acknowledge it just before WFI.
		// Flags of other EIC interrupt handlers are not touched.
		wakeEic = SAM4L_EIC->EIC_CTRL & SAM4L_EIC->EIC_IMR & SAM4L_EIC->EIC_ASYNC &
			SAM4L_BPM->BPM_BKUPPMUX;
		if (wakeEic != 0U)
		{
			SAM4L_EIC->EIC_ICR = SAM4L_EIC->EIC_ISR & wakeEic;
		}

		// The PM wake interrupt brings the core back
		if (wakeMask == 0U)
		{
			SAM4L_PM->PM_ICR = PM_ICR_WAKE;
		}
		SAM4L_PM->PM_IER = PM_IER_WAKE;
		NVIC_EnableIRQ(PM_IRQn);

		__DSB();
		__WFI();
		__NOP();

		SAM4L_BPM->BPM_UNLOCK = BPM_UNLOCK_KEY(0xaa) |
			BPM_UNLOCK_ADDR(offsetof(Bpm, BPM_PMCON));
		SAM4L_BPM->BPM_PMCON = pmcon;
		(void)SAM4L_BPM->BPM_PMCON;
		SCB->SCR = scr;

		if (wakeMask == 0U)
		{
			SAM4L_PM->PM_IDR = PM_IDR_WAKE;
			SAM4L_PM->PM_ICR = PM_ICR_WAKE;
			if (irqPending == 0U &&
				(SAM4L_PM->PM_ISR & SAM4L_PM->PM_IMR & ~PM_IMR_WAKE) == 0U)
			{
				NVIC_ClearPendingIRQ(PM_IRQn);
			}
		}
		if (irqEnabled == 0U)
		{
			NVIC_DisableIRQ(PM_IRQn);
		}
	}

	SAM4L_PM->PM_UNLOCK = PM_UNLOCK_KEY(0xaa) |
		PM_UNLOCK_ADDR(offsetof(Pm, PM_PBDMASK));
	SAM4L_PM->PM_PBDMASK = clocks;
	__DSB();
	__ISB();

	(void)SystemCoreClockGet();

	EnableInterrupt(state);
}

void SystemPowerOff(void)
{
	uint32_t value;

	(void)DisableInterrupt();
	Sam4lPowerClockEnable(PM_PBDMASK_BPM);
	value = (SAM4L_BPM->BPM_PMCON & ~BPM_PMCON_RET) | BPM_PMCON_BKUP;
	SAM4L_BPM->BPM_UNLOCK = BPM_UNLOCK_KEY(0xaa) |
			BPM_UNLOCK_ADDR(offsetof(Bpm, BPM_PMCON));
	SAM4L_BPM->BPM_PMCON = value;
	// Drain APB writes before stopping its clock (datasheet section 11.5.6).
	(void)SAM4L_BPM->BPM_PMCON;
	SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
	__DSB();
	while (1)
	{
		__WFI();
	}
}

int SystemRetRegCount(void)
{
	return 4;
}

uint32_t SystemRetRegRead(int Idx)
{
	uint32_t value;
	uint32_t state;

	if (Idx < 0 || Idx >= SystemRetRegCount())
	{
		return 0;
	}
	state = DisableInterrupt();
	Sam4lPowerClockEnable(PM_PBDMASK_BSCIF);
	value = SAM4L_BSCIF->BSCIF_BR[Idx].BSCIF_BR;
	EnableInterrupt(state);
	return value;
}

bool SystemRetRegWrite(int Idx, uint32_t Val)
{
	uint32_t state;
	bool result;

	if (Idx < 0 || Idx >= SystemRetRegCount())
	{
		return false;
	}
	state = DisableInterrupt();
	Sam4lPowerClockEnable(PM_PBDMASK_BSCIF);
	SAM4L_BSCIF->BSCIF_UNLOCK = BSCIF_UNLOCK_KEY(0xaa) |
			BSCIF_UNLOCK_ADDR(offsetof(Bscif, BSCIF_BR) + Idx * sizeof(BscifBr));
	SAM4L_BSCIF->BSCIF_BR[Idx].BSCIF_BR = Val;
	result = SAM4L_BSCIF->BSCIF_BR[Idx].BSCIF_BR == Val;
	EnableInterrupt(state);
	return result;
}

bool SystemRamRetain(uintptr_t Addr, uint32_t Size, bool bRetain)
{
	// Both SRAM banks lose power in Backup mode.
	(void)Addr;
	(void)Size;
	(void)bRetain;
	return false;
}

uint32_t SystemPowerCapabilitiesGet(void)
{
	return SYSTEM_POWER_CAP_SLEEP |
		SYSTEM_POWER_CAP_TIMER_WAKE |
		SYSTEM_POWER_CAP_WAKE_PIN |
		SYSTEM_POWER_CAP_SYSTEM_OFF |
		SYSTEM_POWER_CAP_RET_REG |
		SYSTEM_POWER_CAP_LOW_POWER;
}
