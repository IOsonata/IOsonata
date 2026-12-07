/**-------------------------------------------------------------------------
@file	system_r9a02.c

@brief	R9A02G021 system initialization and clock control

Implements SystemInit, SystemCoreClockUpdate and the system_core_clock.h
functions for the Renesas R9A02G021 (RISC-V, CLIC), from the R9A02G021
User's Manual: Hardware R01UH1036EJ0110 chapters 8, 10 and 11.

After reset ICLK and PCLKB are MOCO / 16 (500 kHz) in middle-speed mode.
SystemInit divides the selected CoreOsc source for the CPU rate requested by
g_McuOsc.CoreFreq, and sets the subsystem clock from g_McuOsc.LowPwrOsc. See
system_r9a02.h for the supported oscillators.

Operating power mode: high-speed above 24 MHz, middle-speed otherwise. The
code flash needs one wait cycle (MEMWAIT, FLDWAITR) above 32 MHz, its
instruction prefetch buffer (PFBER) is turned on at startup. With the
internal clock supply type B (OFS1.ICSATS = 0) ICLK and PCLKB are always
equal and HOCO 48 MHz is not allowed (6.2.2).

@author	Hoang Nguyen Hoan
@date	Aug. 29, 2025

@license

MIT License

Copyright (c) 2025, I-SYST inc., all rights reserved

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
#include "coredev/clock_rate_select.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "coredev/system_core_clock.h"
#include "coredev/interrupt.h"
#include "r9a02g021.h"
#include "system_r9a02.h"
#include "interrupt_r9a02.h"
#include "clic.h"
#include "idelay.h"

#define R9A02_EXTAL_FREQ_MIN		1000000UL	//!< Datasheet 2.3.3
#define R9A02_LOCO_START_US			100U		//!< tLOCO, manual 37.3
#define R9A02_MOCO_START_US			1U			//!< tMOCO, manual 37.3
#define R9A02_SOSC_STOP_US			200U		//!< 5 SOSC cycles before WUTMMCK0 = 1

#define R9A02_PRCR_MSK				(R9A02_PRCR_PRC0 | R9A02_PRCR_PRC1 | R9A02_PRCR_PRC3)

// LOCO trim, SystemLowFreqClockCalibrate. The LOCO ticks counted in each
// measure: 512 ticks are 15.6 ms and about 10 ppm of the CPU cycles at 48 MHz.
#define R9A02_LOCO_CAL_TICKS		512U
// Measures of the search: the first two give the step of the trim, the rest
// move to the trim that makes the LOCO 32768 Hz
#define R9A02_LOCO_CAL_MEASURES		8U
// The trim is accepted when the LOCO is within this error, ppm
#define R9A02_LOCO_CAL_LIMIT_PPM	2000
// Trim step of the first two measures, codes: the first FPB board moved the LOCO
// 37 percent in 8 codes, so the step is found at the code next to it
#define R9A02_LOCO_CAL_PROBE		1

/// Core clock setting computed by SystemCoreClockSelect
typedef struct __R9a02_Clock_Plan {
	uint32_t SrcHz;			//!< Source frequency, ICLK = SrcHz
	uint8_t Cksel;			//!< SCKSCR.CKSEL
	uint8_t Hcfrq;			//!< HOCOCR2 value when Cksel is HOCO
	uint8_t Opcm;			//!< Operating power control mode
} R9a02ClockPlan_t;

// ICLK after reset is MOCO / 16. ResetEntry initializes this storage before
// calling SystemInit, including an application's strong g_McuOsc.
uint32_t SystemCoreClock = 500000UL;
uint64_t SystemCoreClockPeriodus = 1ULL;

// Delay factors of idelay.h for the 500 kHz ICLK after reset,
// IOsonataRiscvDelaySet
uint32_t SystemnsCycleFactor = 2147484UL;
uint32_t SystemusCycleFactor = 32768UL;
uint32_t SystemmsCycleCnt = 500UL;
volatile uint32_t g_R9a02StartupError;

__attribute__((weak)) McuOsc_t g_McuOsc = {
	{ OSC_TYPE_RC, R9A02_HOCO_48MHZ, 0U, 0U },
	{ OSC_TYPE_RC, R9A02_LOCO_FREQ, 0U, 0U },
	false,
	0,
	0	// CoreFreq, 0 - the fastest
};

// Nominal EXTAL frequency, the registers do not give it
static uint8_t s_PerformanceDivider;
static uint32_t s_ExtalFreq;
static uint32_t s_SourceHz = R9A02_MOCO_FREQ;

// Snooze set by R9a02SnoozeSet: SNZCR without SNZE, 0 when off
static uint8_t s_R9a02SnzCr;
static bool s_bR9a02Snooze;
static int s_R9a02SnzIntNo = -1;
static R9a02SnoozeHandler_t s_R9a02SnzHandler;
static void *s_R9a02SnzCtx;

// Software Standby hooks of the drivers
static R9a02StandbyHook_t s_R9a02SbyHook[R9A02_STANDBY_HOOK_CNT];
static void *s_R9a02SbyHookCtx[R9A02_STANDBY_HOOK_CNT];

static uint32_t s_HfUsers;
static uint32_t s_LfUsers;

volatile int8_t g_R9a02LocoTrim;
volatile int32_t g_R9a02LocoErrorPpm[2];
volatile uint32_t g_R9a02LocoStatus;
static volatile uint32_t s_LocoHz;
volatile int32_t g_R9a02LocoLogTrim[R9A02_LOCO_LOG_MAX];
volatile int32_t g_R9a02LocoLogPpm[R9A02_LOCO_LOG_MAX];
volatile uint32_t g_R9a02LocoMeasures;
static uint32_t s_ResetReason;
static bool s_ResetRead;



uint32_t IOsonataRiscvCycle32(void)
{
	uint32_t v;

	__asm volatile ("csrr %0, " RISCV_CYCLE_CSR : "=r"(v));

	return v;
}

static bool R9a02Wait8(volatile uint8_t *pReg, uint8_t Mask, uint8_t Value)
{
	uint32_t n = R9A02_STARTUP_TIMEOUT;

	do {
		if ((*pReg & Mask) == Value)
		{
			return true;
		}
	} while (--n != 0U);

	return false;
}

static uint16_t R9a02Unprotect(uint16_t Bits)
{
	uint16_t prev = R9A02_SYSC_PRCR & R9A02_PRCR_MSK;

	R9A02_SYSC_PRCR = R9A02_PRCR_KEY | prev | Bits;

	return prev;
}

static void R9a02Protect(uint16_t Prev)
{
	R9A02_SYSC_PRCR = R9A02_PRCR_KEY | Prev;
}

// Internal clock supply type A lets ICLK and PCLKB differ, OFS1.ICSATS
static bool R9a02ClockTypeA(void)
{
	const volatile uint32_t *ofs1 = (const volatile uint32_t *)R9A02_OFS1_ADDR;

	// OFS1 is at 0x404. Hide the constant address from the compiler, which
	// takes an access below 4 KB for a null pointer access.
	__asm volatile ("" : "+r"(ofs1));

	return (*ofs1 & R9A02_OFS1_ICSATS) != 0U;
}

static uint32_t R9a02HocoHz(void)
{
	switch (R9A02_SYSC_HOCOCR2 & R9A02_HOCOCR2_HCFRQ1_Msk)
	{
		case R9A02_HOCOCR2_24MHZ:
			return R9A02_HOCO_24MHZ;
		case R9A02_HOCOCR2_32MHZ:
			return R9A02_HOCO_32MHZ;
		case R9A02_HOCOCR2_48MHZ:
			return R9A02_HOCO_48MHZ;
		default:
			return 0U;
	}
}

static uint32_t R9a02SourceHz(void)
{
	switch (R9A02_SYSC_SCKSCR & R9A02_SCKSCR_CKSEL_Msk)
	{
		case R9A02_SCKSCR_HOCO:
			return R9a02HocoClockGet();
		case R9A02_SCKSCR_MOCO:
			return (R9A02_SYSC_MOCOCR & R9A02_MOCOCR_MCSTP) ? 0U : R9A02_MOCO_FREQ;
		case R9A02_SCKSCR_LOCO:
			return (R9A02_SYSC_LOCOCR & R9A02_LOCOCR_LCSTP) ? 0U : R9A02_LOCO_FREQ;
		case R9A02_SCKSCR_EXTAL:
			return R9a02ExtalClockGet();
		case R9A02_SCKSCR_SOSC:
			return (R9A02_SYSC_SOSCCR & R9A02_SOSCCR_SOSTP) ? 0U : R9A02_SOSC_FREQ;
		default:
			return 0U;
	}
}

uint32_t R9a02HocoClockGet(void)
{
	if ((R9A02_SYSC_HOCOCR & R9A02_HOCOCR_HCSTP) || (R9A02_SYSC_OSCSF & R9A02_OSCSF_HOCOSF) == 0U)
	{
		return 0U;
	}

	return R9a02HocoHz();
}

uint32_t R9a02ExtalClockGet(void)
{
	return (R9A02_SYSC_MOSCCR & R9A02_MOSCCR_MOSTP) ? 0U : s_ExtalFreq;
}

void R9a02DelayUs(uint32_t Us)
{
	usDelay(Us);
}

static volatile uint32_t *R9a02MstpReg(R9A02_MSTPCR Reg)
{
	switch (Reg)
	{
		case R9A02_MSTPCR_A:
			return &R9A02_SYSC_MSTPCRA;
		case R9A02_MSTPCR_B:
			return &R9A02_MSTP_MSTPCRB;
		case R9A02_MSTPCR_C:
			return &R9A02_MSTP_MSTPCRC;
		case R9A02_MSTPCR_D:
			return &R9A02_MSTP_MSTPCRD;
		default:
			return NULL;
	}
}

void R9a02ModuleStart(R9A02_MSTPCR Reg, uint32_t Mask)
{
	volatile uint32_t *p = R9a02MstpReg(Reg);

	if (p == NULL)
	{
		return;
	}

	uintptr_t state = DisableInterrupt();
	uint16_t prev = R9a02Unprotect(R9A02_PRCR_PRC1);

	// Reserved bits read as 1 and keep their required value 1
	*p &= ~Mask;
	(void)*p;

	R9a02Protect(prev);
	EnableInterrupt(state);
}

void R9a02ModuleStop(R9A02_MSTPCR Reg, uint32_t Mask)
{
	volatile uint32_t *p = R9a02MstpReg(Reg);

	if (p == NULL)
	{
		return;
	}

	uintptr_t state = DisableInterrupt();
	uint16_t prev = R9a02Unprotect(R9A02_PRCR_PRC1);

	*p |= Mask;
	(void)*p;

	R9a02Protect(prev);
	EnableInterrupt(state);
}

bool R9a02ModuleRunning(R9A02_MSTPCR Reg, uint32_t Mask)
{
	volatile uint32_t *p = R9a02MstpReg(Reg);

	return p != NULL && (*p & Mask) == 0U;
}

static bool R9a02MakePlan(OSC_TYPE Type, uint32_t Freq, R9a02ClockPlan_t *pPlan)
{
	switch (Type)
	{
		case OSC_TYPE_RC:
			pPlan->SrcHz = Freq;
			pPlan->Cksel = R9A02_SCKSCR_HOCO;
			if (Freq == R9A02_HOCO_24MHZ)
			{
				pPlan->Hcfrq = R9A02_HOCOCR2_24MHZ;
			}
			else if (Freq == R9A02_HOCO_32MHZ)
			{
				pPlan->Hcfrq = R9A02_HOCOCR2_32MHZ;
			}
			else if (Freq == R9A02_HOCO_48MHZ && R9a02ClockTypeA())
			{
				pPlan->Hcfrq = R9A02_HOCOCR2_48MHZ;
			}
			else if (Freq == R9A02_MOCO_FREQ)
			{
				pPlan->Cksel = R9A02_SCKSCR_MOCO;
				pPlan->Hcfrq = 0U;
			}
			else
			{
				return false;
			}
			break;

		case OSC_TYPE_TCXO:
			if (Freq < R9A02_EXTAL_FREQ_MIN || Freq > R9A02_EXTAL_FREQ_MAX)
			{
				return false;
			}
			pPlan->SrcHz = Freq;
			pPlan->Cksel = R9A02_SCKSCR_EXTAL;
			pPlan->Hcfrq = 0U;
			break;

		default:
			// No main crystal oscillator on this part
			return false;
	}

	pPlan->Opcm = pPlan->SrcHz > R9A02_ICLK_MIDDLE_MAX ? R9A02_OPCCR_HIGH_SPEED : R9A02_OPCCR_MIDDLE_SPEED;

	return true;
}

// Operating power control mode change, manual 10.2.6 and 10.5.1
static bool R9a02SetOpcm(uint8_t Mode)
{
	if ((R9A02_SYSC_OPCCR & R9A02_OPCCR_OPCM_Msk) == Mode)
	{
		return true;
	}

	// OPCCR must not be written while the HOCO stabilization counter runs
	if ((R9A02_SYSC_HOCOCR & R9A02_HOCOCR_HCSTP) == 0U &&
		!R9a02Wait8(&R9A02_SYSC_OSCSF, R9A02_OSCSF_HOCOSF, R9A02_OSCSF_HOCOSF))
	{
		return false;
	}

	if (!R9a02Wait8(&R9A02_SYSC_OPCCR, R9A02_OPCCR_OPCMTSF, 0U))
	{
		return false;
	}

	R9A02_SYSC_OPCCR = Mode;

	return R9a02Wait8(&R9A02_SYSC_OPCCR, R9A02_OPCCR_OPCMTSF, 0U) &&
		   (R9A02_SYSC_OPCCR & R9A02_OPCCR_OPCM_Msk) == Mode;
}

static bool R9a02LeaveSubosc(void)
{
	if ((R9A02_SYSC_SOPCCR & R9A02_SOPCCR_SOPCM) == 0U)
	{
		return true;
	}

	if (!R9a02Wait8(&R9A02_SYSC_SOPCCR, R9A02_SOPCCR_SOPCMTSF, 0U))
	{
		return false;
	}

	R9A02_SYSC_SOPCCR = 0U;

	return R9a02Wait8(&R9A02_SYSC_SOPCCR, R9A02_SOPCCR_SOPCMTSF | R9A02_SOPCCR_SOPCM, 0U);
}

static bool R9a02StartMoco(void)
{
	if ((R9A02_SYSC_MOCOCR & R9A02_MOCOCR_MCSTP) == 0U)
	{
		return true;
	}

	R9A02_SYSC_MOCOCR = 0U;
	if (R9A02_SYSC_MOCOCR != 0U)
	{
		return false;
	}
	R9a02DelayUs(R9A02_MOCO_START_US);

	return true;
}

// HOCO must be stable before it is stopped and must read stopped before it
// is started again (8.2.8).
static bool R9a02StopHoco(void)
{
	if ((R9A02_SYSC_HOCOCR & R9A02_HOCOCR_HCSTP) == 0U)
	{
		if (!R9a02Wait8(&R9A02_SYSC_OSCSF, R9A02_OSCSF_HOCOSF, R9A02_OSCSF_HOCOSF))
		{
			return false;
		}
		R9A02_SYSC_HOCOCR = R9A02_HOCOCR_HCSTP;
	}

	return R9a02Wait8(&R9A02_SYSC_OSCSF, R9A02_OSCSF_HOCOSF, 0U);
}

static bool R9a02SetMemWait(bool bWait)
{
	uint8_t v = bWait ? 1U : 0U;

	R9A02_SYSC_MEMWAIT = v;
	R9A02_FLCN_FLDWAITR = v;

	return R9A02_SYSC_MEMWAIT == v && R9A02_FLCN_FLDWAITR == v;
}

// Called with interrupts disabled and PRC0, PRC1 write enabled. Every step
// keeps a valid clock: the operating mode is raised first and lowered last,
// the flash wait cycle is set before ICLK goes above 32 MHz and cleared after
// it comes back down, the source is switched before the divider so ICLK never
// goes above the target.
static R9a02StartupError_t R9a02ApplyPlan(const R9a02ClockPlan_t *pPlan)
{
	uint8_t cur = R9A02_SYSC_SCKSCR & R9A02_SCKSCR_CKSEL_Msk;
	bool typea = R9a02ClockTypeA();
	unsigned ick = ClockDividerShift(pPlan->SrcHz, g_McuOsc.CoreFreq, 0U, R9A02_SCKDIVCR_DIV_MAX);
	unsigned pckb = ick;
	uint32_t divcr;

	if (!R9a02LeaveSubosc())
	{
		return R9A02_STARTUP_POWER_MODE;
	}

	if (pPlan->Opcm < (R9A02_SYSC_OPCCR & R9A02_OPCCR_OPCM_Msk) && !R9a02SetOpcm(pPlan->Opcm))
	{
		return R9A02_STARTUP_POWER_MODE;
	}

	if (pPlan->Cksel == R9A02_SCKSCR_HOCO && (R9A02_SYSC_HOCOCR & R9A02_HOCOCR_HCSTP) == 0U &&
		(R9A02_SYSC_HOCOCR2 & R9A02_HOCOCR2_HCFRQ1_Msk) != pPlan->Hcfrq)
	{
		// The frequency of a running HOCO cannot change. Move off it first.
		if (cur == R9A02_SCKSCR_HOCO)
		{
			if (!R9a02StartMoco())
			{
				return R9A02_STARTUP_CLOCK;
			}
			R9A02_SYSC_SCKSCR = R9A02_SCKSCR_MOCO;
			if ((R9A02_SYSC_SCKSCR & R9A02_SCKSCR_CKSEL_Msk) != R9A02_SCKSCR_MOCO)
			{
				return R9A02_STARTUP_CLOCK;
			}
		}
		if (!R9a02StopHoco())
		{
			return R9A02_STARTUP_HOCO;
		}
	}

	switch (pPlan->Cksel)
	{
		case R9A02_SCKSCR_HOCO:
			if (R9A02_SYSC_HOCOCR & R9A02_HOCOCR_HCSTP)
			{
				if (!R9a02Wait8(&R9A02_SYSC_OSCSF, R9A02_OSCSF_HOCOSF, 0U))
				{
					return R9A02_STARTUP_HOCO;
				}
				R9A02_SYSC_HOCOCR2 = pPlan->Hcfrq;
				if ((R9A02_SYSC_HOCOCR2 & R9A02_HOCOCR2_HCFRQ1_Msk) != pPlan->Hcfrq)
				{
					return R9A02_STARTUP_HOCO;
				}
				R9A02_SYSC_HOCOCR = 0U;
			}
			if (!R9a02Wait8(&R9A02_SYSC_OSCSF, R9A02_OSCSF_HOCOSF, R9A02_OSCSF_HOCOSF))
			{
				return R9A02_STARTUP_HOCO;
			}
			break;

		case R9A02_SCKSCR_MOCO:
			if (!R9a02StartMoco())
			{
				return R9A02_STARTUP_CLOCK;
			}
			break;

		case R9A02_SCKSCR_EXTAL:
			if (R9A02_SYSC_MOSCCR & R9A02_MOSCCR_MOSTP)
			{
				R9A02_SYSC_MOSCCR = 0U;
				if (R9A02_SYSC_MOSCCR != 0U)
				{
					return R9A02_STARTUP_CLOCK;
				}
			}
			s_ExtalFreq = pPlan->SrcHz;
			break;

		default:
			return R9A02_STARTUP_BAD_OSC;
	}

	if (pPlan->SrcHz > R9A02_ICLK_NOWAIT_MAX && !R9a02SetMemWait(true))
	{
		return R9A02_STARTUP_FLASH_WAIT;
	}

	R9A02_SYSC_SCKSCR = pPlan->Cksel;
	if ((R9A02_SYSC_SCKSCR & R9A02_SCKSCR_CKSEL_Msk) != pPlan->Cksel)
	{
		return R9A02_STARTUP_CLOCK;
	}

	// Type B needs ICK and PCKB equal
	if (typea && pckb < R9A02_SCKDIVCR_DIV_MAX)
	{
		pckb++;
	}
	divcr = (ick << R9A02_SCKDIVCR_ICK_Pos) | (pckb << R9A02_SCKDIVCR_PCKB_Pos) | R9A02_SCKDIVCR_FIXED;

	R9A02_SYSC_SCKDIVCR = divcr;
	if (R9A02_SYSC_SCKDIVCR != divcr)
	{
		return R9A02_STARTUP_CLOCK;
	}

	if (pPlan->SrcHz <= R9A02_ICLK_NOWAIT_MAX && (R9A02_SYSC_MEMWAIT & R9A02_MEMWAIT_MEMWAIT) &&
		!R9a02SetMemWait(false))
	{
		return R9A02_STARTUP_FLASH_WAIT;
	}

	// Stop the previous source when it was the HOCO or EXTAL and is not used
	if (cur == R9A02_SCKSCR_HOCO && pPlan->Cksel != R9A02_SCKSCR_HOCO)
	{
		R9A02_SYSC_HOCOCR = R9A02_HOCOCR_HCSTP;
		(void)R9A02_SYSC_HOCOCR;
	}
	if (cur == R9A02_SCKSCR_EXTAL && pPlan->Cksel != R9A02_SCKSCR_EXTAL)
	{
		R9A02_SYSC_MOSCCR = R9A02_MOSCCR_MOSTP;
		(void)R9A02_SYSC_MOSCCR;
	}

	if (pPlan->Opcm > (R9A02_SYSC_OPCCR & R9A02_OPCCR_OPCM_Msk) && !R9a02SetOpcm(pPlan->Opcm))
	{
		return R9A02_STARTUP_POWER_MODE;
	}

	s_PerformanceDivider = ick;
	return R9A02_STARTUP_OK;
}

void SystemCoreClockUpdate(void)
{
	uint32_t divcr = R9A02_SYSC_SCKDIVCR;
	uint32_t ick = (divcr & R9A02_SCKDIVCR_ICK_Msk) >> R9A02_SCKDIVCR_ICK_Pos;
	uint32_t hz = ick <= R9A02_SCKDIVCR_DIV_MAX ? s_SourceHz >> ick : 0U;

	if (hz == 0U)
	{
		SystemCoreClock = 0U;
		SystemCoreClockPeriodus = 0U;
		// Unknown EXTAL frequency: delays for the fastest ICLK, never short
		IOsonataRiscvDelaySet(R9A02_ICLK_MAX);
		return;
	}

	SystemCoreClock = hz;
	SystemCoreClockPeriodus = (hz + 500000UL) / 1000000UL;
	IOsonataRiscvDelaySet(hz);
}

uint32_t SystemCoreClockGet(void)
{
	return SystemCoreClock;
}

uint32_t SystemPeriphClockGet(int Idx)
{
	uint32_t div;

	if (Idx != 0)
	{
		return 0U;
	}

	div = (R9A02_SYSC_SCKDIVCR & R9A02_SCKDIVCR_PCKB_Msk) >> R9A02_SCKDIVCR_PCKB_Pos;

	return div <= R9A02_SCKDIVCR_DIV_MAX ? R9a02SourceHz() >> div : 0U;
}

// PCLKB is shared. Peripheral drivers select their own prescalers.
uint32_t SystemPeriphClockSet(int Idx, uint32_t Freq)
{
	(void)Freq;
	return SystemPeriphClockGet(Idx);
}

static bool R9a02ClockEnable(uint32_t *pCount, bool Running)
{
	uintptr_t state = DisableInterrupt();
	bool ready = Running && *pCount != UINT32_MAX;

	if (ready)
	{
		(*pCount)++;
	}
	EnableInterrupt(state);
	return ready;
}

static void R9a02ClockDisable(uint32_t *pCount)
{
	uintptr_t state = DisableInterrupt();

	if (*pCount)
	{
		(*pCount)--;
	}
	EnableInterrupt(state);
}

bool SystemHighFreqClockEnable(void)
{
	return R9a02ClockEnable(&s_HfUsers, SystemCoreClock != 0U);
}

void SystemHighFreqClockDisable(void)
{
	R9a02ClockDisable(&s_HfUsers);
}

bool SystemLowFreqClockEnable(void)
{
	bool running = g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC ?
		(R9A02_SYSC_LOCOCR & R9A02_LOCOCR_LCSTP) == 0U :
		(R9A02_SYSC_SOSCCR & R9A02_SOSCCR_SOSTP) == 0U;

	return R9a02ClockEnable(&s_LfUsers, running);
}

void SystemLowFreqClockDisable(void)
{
	R9a02ClockDisable(&s_LfUsers);
}

// The CPU cycles of Ticks machine timer ticks. Both ends wait for a tick, so
// the interval is exact to the poll loop. 0 when the machine timer does not
// count, or an interrupt held the end past its tick. The interrupts are off
// only while waiting for a tick.
static uint32_t R9a02LocoCycles(uint32_t Ticks)
{
	uint32_t limit = SystemCoreClock / 8192U + 16U;
	uint32_t state;
	uint32_t t0;
	uint32_t t1;
	uint32_t c0;
	uint32_t c1;
	uint32_t n;

	state = DisableInterrupt();
	t0 = R9A02_IMT->MTIME_LO;
	n = limit;
	do {
		t1 = R9A02_IMT->MTIME_LO;
	} while (t1 == t0 && --n != 0U);
	c0 = IOsonataRiscvCycle32();
	EnableInterrupt(state);
	if (n == 0U)
	{
		return 0U;
	}

	// To the tick before the end with the interrupts on, then to the end
	n = limit * (Ticks + 2U);
	while ((int32_t)(R9A02_IMT->MTIME_LO - (t1 + Ticks - 1U)) < 0 && --n != 0U)
	{
	}
	state = DisableInterrupt();
	while ((int32_t)(R9A02_IMT->MTIME_LO - (t1 + Ticks)) < 0 && --n != 0U)
	{
	}
	t0 = R9A02_IMT->MTIME_LO;
	c1 = IOsonataRiscvCycle32();
	EnableInterrupt(state);

	return n != 0U && t0 == t1 + Ticks ? c1 - c0 : 0U;
}

// Error of the LOCO in ppm, positive when slow: the cycles counted over the
// cycles of a 32768 Hz LOCO. INT32_MIN when it does not count.
static int32_t R9a02LocoError(void)
{
	uint64_t expected = ((uint64_t)SystemCoreClock * R9A02_LOCO_CAL_TICKS + 16384U) / 32768U;
	uint32_t cycles = 0U;
	uint32_t i;

	// An interrupt that runs past a tick spoils a measure: the next is clean
	for (i = 0U; i < 3U && cycles == 0U; i++)
	{
		cycles = R9a02LocoCycles(R9A02_LOCO_CAL_TICKS);
	}
	if (cycles == 0U || expected == 0U)
	{
		return INT32_MIN;
	}

	return (int32_t)(((int64_t)cycles - (int64_t)expected) * 1000000LL / (int64_t)expected);
}

// LOCOUTCR written and the LOCO given the time it takes to settle
static bool R9a02LocoTrimSet(int32_t Trim)
{
	uint16_t prev = R9a02Unprotect(R9A02_PRCR_PRC0);
	bool ok = (R9A02_SYSC_PRCR & R9A02_PRCR_PRC0) != 0U;

	if (ok)
	{
		R9A02_SYSC_LOCOUTCR = (uint8_t)Trim;
		ok = R9A02_SYSC_LOCOUTCR == (uint8_t)Trim;
	}
	R9a02Protect(prev);
	if (ok)
	{
		g_R9a02LocoTrim = (int8_t)Trim;
		R9a02DelayUs(R9A02_LOCO_START_US);
	}

	return ok;
}

static int32_t R9a02Abs(int32_t Val)
{
	return Val < 0 ? -Val : Val;
}

uint32_t R9a02LocoFreqGet(void)
{
	return s_LocoHz != 0U ? s_LocoHz : R9A02_LOCO_FREQ;
}

// Trim the LOCO to 32768 Hz against the CPU clock. LOCOUTCR is a signed
// offset on the factory trim, -128 to 127. The manual gives no step: the
// first two measures, a probe apart, find it on this chip, then each measure
// moves to where the line through the last two crosses zero. The best trim
// measured is kept, and the rate the LOCO has at it is measured: a code is
// 3.5 percent on the first board, the LOCO can be off by more than half of it.
// True when the rate is known, DONE when the LOCO is also within the limit.
bool SystemLowFreqClockCalibrate(void)
{
	uint32_t sck = R9A02_SYSC_SCKSCR & R9A02_SCKSCR_CKSEL_Msk;
	uint32_t mactcr = R9A02_CPU_AUX_MACTCR;
	int32_t trim[2];
	int32_t err[2];
	int32_t next;
	int32_t best;
	int32_t besterr;
	int32_t slope;
	uint32_t i;
	bool owned = (mactcr & R9A02_MACTCR_ENABLE) == 0U;
	bool ok = false;

	g_R9a02LocoStatus = R9A02_LOCO_NOT_RUN;
	g_R9a02LocoMeasures = 0U;
	// The CPU clock is the reference, not the LOCO or the SOSC. The machine
	// timer counts the LOCO. A held timer that is not running keeps its count.
	if (sck == R9A02_SCKSCR_LOCO || sck == R9A02_SCKSCR_SOSC || SystemCoreClock == 0U)
	{
		g_R9a02LocoStatus = R9A02_LOCO_REFUSED_CLOCK;
	}
	else if ((R9A02_SYSC_LOCOCR & R9A02_LOCOCR_LCSTP) != 0U)
	{
		g_R9a02LocoStatus = R9A02_LOCO_REFUSED_LOCO;
	}
	else if ((mactcr & R9A02_MACTCR_CLOCKSOURCE) != 0U)
	{
		g_R9a02LocoStatus = R9A02_LOCO_REFUSED_MACTCR;
	}
	else if (owned && R9a02MtimerHeld())
	{
		g_R9a02LocoStatus = R9A02_LOCO_REFUSED_TIMER;
	}
	else if (s_LfUsers == 0U)
	{
		g_R9a02LocoStatus = R9A02_LOCO_REFUSED_USERS;
	}
	if (g_R9a02LocoStatus != R9A02_LOCO_NOT_RUN)
	{
		return false;
	}
	if (owned)
	{
		R9A02_CPU_AUX_MACTCR = R9A02_MACTCR_ENABLE;
	}

	g_R9a02LocoStatus = R9A02_LOCO_NO_TICK;
	trim[1] = (int8_t)R9A02_SYSC_LOCOUTCR;
	err[1] = R9a02LocoError();
	if (err[1] != INT32_MIN)
	{
		g_R9a02LocoLogTrim[0] = trim[1];
		g_R9a02LocoLogPpm[0] = err[1];
		g_R9a02LocoMeasures = 1U;
		g_R9a02LocoStatus = R9A02_LOCO_RATE;
		best = trim[1];
		besterr = err[1];
		g_R9a02LocoErrorPpm[0] = err[1];
		next = trim[1] + R9A02_LOCO_CAL_PROBE;
		if (next > 127)
		{
			next = trim[1] - R9A02_LOCO_CAL_PROBE;
		}
		for (i = 1U; i < R9A02_LOCO_CAL_MEASURES; i++)
		{
			if (!R9a02LocoTrimSet(next))
			{
				g_R9a02LocoStatus = R9A02_LOCO_TRIM_WRITE;
				break;
			}
			trim[0] = trim[1];
			err[0] = err[1];
			trim[1] = next;
			err[1] = R9a02LocoError();
			if (err[1] == INT32_MIN)
			{
				g_R9a02LocoStatus = R9A02_LOCO_NO_TICK;
				break;
			}
			g_R9a02LocoLogTrim[i] = trim[1];
			g_R9a02LocoLogPpm[i] = err[1];
			g_R9a02LocoMeasures = i + 1U;
			if (R9a02Abs(err[1]) < R9a02Abs(besterr))
			{
				best = trim[1];
				besterr = err[1];
			}
			if (R9a02Abs(besterr) <= R9A02_LOCO_CAL_LIMIT_PPM / 8)
			{
				break;
			}
			// ppm a step, negative when a larger trim speeds the LOCO up
			slope = (err[1] - err[0]) / (trim[1] - trim[0]);
			if (slope == 0)
			{
				break;
			}
			// The trim where the line through the last two crosses 0, rounded
			next = trim[1] - (2 * err[1] + (err[1] < 0 ? -R9a02Abs(slope) : R9a02Abs(slope))) / (2 * slope);
			// Past the range the end of it is measured
			if (next < -128)
			{
				next = -128;
			}
			else if (next > 127)
			{
				next = 127;
			}
			if (next == trim[1])
			{
				// Within half a step: the neighbour on the side of the error
				next = trim[1] + ((err[1] > 0) == (slope < 0) ? 1 : -1);
			}
			if (next < -128 || next > 127 || next == trim[0])
			{
				break;
			}
		}
		if (best != trim[1])
		{
			(void)R9a02LocoTrimSet(best);
		}
		g_R9a02LocoErrorPpm[1] = besterr;
		if (R9a02Abs(besterr) <= R9A02_LOCO_CAL_LIMIT_PPM)
		{
			g_R9a02LocoStatus = R9A02_LOCO_DONE;
		}
		// The rate at the trim kept: the cycles counted over those of 32768 Hz
		s_LocoHz = (uint32_t)((32768ULL * 1000000ULL + (uint64_t)(1000000 + besterr) / 2U) /
			(uint64_t)(1000000 + besterr));
		ok = true;
	}
	if (owned)
	{
		R9A02_CPU_AUX_MACTCR = 0U;
	}

	return ok;
}

uint32_t SystemHighFreqClockStartTime(void)
{
	return 0;
}

uint32_t SystemLowFreqClockStartTime(void)
{
	return 0;
}

SYSTEM_POWER_MODE SystemPowerModeGet(void)
{
	return ((R9A02_SYSC_SCKDIVCR & R9A02_SCKDIVCR_ICK_Msk) >> R9A02_SCKDIVCR_ICK_Pos) != s_PerformanceDivider ?
		SYSTEM_POWER_MODE_LOW_POWER : SYSTEM_POWER_MODE_PERFORMANCE;
}

bool SystemPowerModeSet(SYSTEM_POWER_MODE Mode)
{
	uintptr_t state;
	uint16_t protection;
	uint32_t divcr;
	uint32_t ick = s_PerformanceDivider;
	bool ready;

	if (Mode != SYSTEM_POWER_MODE_PERFORMANCE &&
		(Mode != SYSTEM_POWER_MODE_LOW_POWER || !R9a02ClockTypeA()))
	{
		return false;
	}
	state = DisableInterrupt();
	divcr = R9A02_SYSC_SCKDIVCR & ~R9A02_SCKDIVCR_ICK_Msk;
	if (Mode == SYSTEM_POWER_MODE_LOW_POWER)
	{
		ick++;
		if (ick > ((divcr & R9A02_SCKDIVCR_PCKB_Msk) >> R9A02_SCKDIVCR_PCKB_Pos))
		{
			EnableInterrupt(state);
			return false;
		}
	}
	divcr |= ick << R9A02_SCKDIVCR_ICK_Pos;
	ready = R9A02_SYSC_SCKDIVCR == divcr;
	if (!ready && R9A02_FLCN_FENTRYR == 0U)
	{
		protection = R9a02Unprotect(R9A02_PRCR_PRC0);
		R9A02_SYSC_SCKDIVCR = divcr;
		ready = R9A02_SYSC_SCKDIVCR == divcr;
		R9a02Protect(protection);
		SystemCoreClockUpdate();
	}
	EnableInterrupt(state);
	return ready;
}

uint32_t SystemPowerCapabilitiesGet(void)
{
	return SYSTEM_POWER_CAP_SLEEP | SYSTEM_POWER_CAP_TIMER_WAKE | SYSTEM_POWER_CAP_WAKE_PIN |
		(R9a02ClockTypeA() && s_PerformanceDivider < R9A02_SCKDIVCR_DIV_MAX ? SYSTEM_POWER_CAP_LOW_POWER : 0U);
}

static bool R9a02CoreClockSelect(OSC_TYPE ClkSrc, uint32_t OscFreq)
{
	R9a02ClockPlan_t plan;

	if (!R9a02MakePlan(ClkSrc, OscFreq, &plan))
	{
		g_R9a02StartupError = R9A02_STARTUP_BAD_OSC;

		return false;
	}

	uintptr_t state = DisableInterrupt();
	uint16_t prev = R9a02Unprotect(R9A02_PRCR_PRC0 | R9A02_PRCR_PRC1);
	R9a02StartupError_t err = R9A02_STARTUP_PROTECT;

	if ((R9A02_SYSC_PRCR & (R9A02_PRCR_PRC0 | R9A02_PRCR_PRC1)) == (R9A02_PRCR_PRC0 | R9A02_PRCR_PRC1))
	{
		err = R9a02ApplyPlan(&plan);
	}

	R9a02Protect(prev);

	if (err == R9A02_STARTUP_OK)
	{
		g_McuOsc.CoreOsc.Type = ClkSrc;
		g_McuOsc.CoreOsc.Freq = OscFreq;
	}
	g_R9a02StartupError = err;
	s_SourceHz = R9a02SourceHz();
	SystemCoreClockUpdate();
	EnableInterrupt(state);

	return err == R9A02_STARTUP_OK;
}

// The shared subsystem clock may change only with its users stopped.
static bool R9a02LowFreqClockSelect(OSC_TYPE ClkSrc, uint32_t OscFreq)
{
	if (OscFreq != R9A02_LOCO_FREQ || (ClkSrc != OSC_TYPE_RC && ClkSrc != OSC_TYPE_XTAL))
	{
		g_R9a02StartupError = R9A02_STARTUP_BAD_LF_OSC;

		return false;
	}

	uintptr_t state = DisableInterrupt();
	bool change = ((R9A02_SYSC_OSMCR & R9A02_OSMCR_WUTMMCK0) != 0U) != (ClkSrc == OSC_TYPE_RC);
	bool users = (R9A02_RTC->RTCC0 & R9A02_RTCC0_RTCE) != 0U ||
		(R9A02_MSTP_MSTPCRB & R9A02_MSTPCRB_UARTA) == 0U ||
		(R9A02_MSTP_MSTPCRC & R9A02_MSTPCRC_REMC) == 0U ||
		(R9A02_MSTP_MSTPCRD & R9A02_MSTPCRD_TML32) == 0U || s_bR9a02Snooze ||
		(R9A02_SYSC_CKOCR & 0x80U) != 0U ||
		(R9A02_SYSC_SCKSCR & R9A02_SCKSCR_CKSEL_Msk) == R9A02_SCKSCR_SOSC;

	if ((change && users) || R9A02_FLCN_FENTRYR != 0U)
	{
		g_R9a02StartupError = R9A02_STARTUP_LF_CLOCK;
		EnableInterrupt(state);
		return false;
	}
	uint16_t prev = R9a02Unprotect(R9A02_PRCR_PRC0);
	bool ok = (R9A02_SYSC_PRCR & R9A02_PRCR_PRC0) != 0U;

	if (ok && ClkSrc == OSC_TYPE_RC)
	{
		if (R9A02_SYSC_LOCOCR & R9A02_LOCOCR_LCSTP)
		{
			R9A02_SYSC_LOCOCR = 0U;
			ok = R9A02_SYSC_LOCOCR == 0U;
			if (ok)
			{
				R9a02DelayUs(R9A02_LOCO_START_US);
			}
		}
		if (ok && (R9A02_SYSC_OSMCR & R9A02_OSMCR_WUTMMCK0) == 0U)
		{
			// LOCO is not selectable while SOSC oscillates
			if ((R9A02_SYSC_SOSCCR & R9A02_SOSCCR_SOSTP) == 0U)
			{
				ok = (R9A02_SYSC_SCKSCR & R9A02_SCKSCR_CKSEL_Msk) != R9A02_SCKSCR_SOSC;
				if (ok)
				{
					R9A02_SYSC_SOSCCR = R9A02_SOSCCR_SOSTP;
					ok = R9A02_SYSC_SOSCCR == R9A02_SOSCCR_SOSTP;
					R9a02DelayUs(R9A02_SOSC_STOP_US);
				}
			}
			if (ok)
			{
				R9A02_SYSC_OSMCR = R9A02_OSMCR_WUTMMCK0;
				ok = R9A02_SYSC_OSMCR == R9A02_OSMCR_WUTMMCK0;
			}
		}
	}
	else if (ok)
	{
		if (R9A02_SYSC_SOSCCR & R9A02_SOSCCR_SOSTP)
		{
			// Normal drive. SOMCR is written only while SOSC is stopped.
			R9A02_SYSC_SOMCR = 0U;
			R9A02_SYSC_SOSCCR = 0U;
			ok = R9A02_SYSC_SOSCCR == 0U;
			if (ok)
			{
				R9a02DelayUs(R9A02_SOSC_STARTUP_US);
			}
		}
		if (ok && (R9A02_SYSC_OSMCR & R9A02_OSMCR_WUTMMCK0))
		{
			R9A02_SYSC_OSMCR = 0U;
			ok = R9A02_SYSC_OSMCR == 0U;
		}
	}

	R9a02Protect(prev);

	if (ok)
	{
		g_McuOsc.LowPwrOsc.Type = ClkSrc;
		g_McuOsc.LowPwrOsc.Freq = OscFreq;
	}
	g_R9a02StartupError = ok ? R9A02_STARTUP_OK : R9A02_STARTUP_LF_CLOCK;
	EnableInterrupt(state);

	return ok;
}

// Applies g_McuOsc: core clock, then subsystem clock
void SystemOscInit(void)
{
	if (R9a02CoreClockSelect(g_McuOsc.CoreOsc.Type, g_McuOsc.CoreOsc.Freq))
	{
		OSC_TYPE lf = g_McuOsc.LowPwrOsc.Type;

		if (R9A02_RTC->RTCC0 & R9A02_RTCC0_RTCE)
		{
			lf = (R9A02_SYSC_OSMCR & R9A02_OSMCR_WUTMMCK0) ? OSC_TYPE_RC : OSC_TYPE_XTAL;
		}
		R9a02LowFreqClockSelect(lf, g_McuOsc.LowPwrOsc.Freq);
	}
}

void *SystemRamStart(void)
{
	extern unsigned long __data_start__;

	return (void *)&__data_start__;
}

// Module-stop function for an unused circuit, manual 10.9.13
static void R9a02UnusedCircuitInit(void)
{
	uint16_t prev = R9a02Unprotect(R9A02_PRCR_PRC1);

	R9A02_MSTP_MSTPCRC &= ~R9A02_MSTPCRC_TRNG;

	// Wait 3 PCLKB cycles, each peripheral read takes at least one
	(void)R9A02_PORT(1)->PODR;
	(void)R9A02_PORT(1)->PODR;
	(void)R9A02_PORT(1)->PODR;

	R9A02_MSTP_MSTPCRC |= R9A02_MSTPCRC_TRNG;

	R9a02Protect(prev);
}

// Keep UART0 TxD0_B (P302) disconnected and high impedance during startup.
// UARTInit configures the pin function when the application opens UART0.
static void R9a02StartupUartTxHiZ(void)
{
	uint8_t pwpr = R9A02_PFS_PWPR;
	uint32_t pfs;

	R9A02_PFS_PWPR = 0U;
	R9A02_PFS_PWPR = R9A02_PWPR_PFSWE;

	pfs = R9A02_PFS(3, 2);
	R9A02_PFS(3, 2) = pfs & ~R9A02_PFS_PMR;
	R9A02_PFS(3, 2) = pfs & ~(R9A02_PFS_PMR | R9A02_PFS_PDR);

	R9A02_PFS_PWPR = 0U;
	R9A02_PFS_PWPR = (pwpr & R9A02_PWPR_PFSWE) ? R9A02_PWPR_PFSWE : R9A02_PWPR_B0WI;
}

static void R9a02StartupStop(void)
{
	__asm volatile ("csrci mstatus, 8" ::: "memory");
	for (;;)
	{
		__asm volatile ("wfi");
	}
}

void SystemInit(void)
{
	g_R9a02StartupError = R9A02_STARTUP_OK;

	// Trap and interrupt entries first, so a fault in the rest of startup
	// stops in R9a02ExceptionHandler.
	R9a02TrapInit();

	R9a02StartupUartTxHiZ();
	R9a02UnusedCircuitInit();

	// Instruction prefetch from the code flash (35.4), off after reset. The
	// DFU turns it off while it programs the flash.
	R9A02_FLCN_PFBER = R9A02_PFBER_PFBE;

	SystemOscInit();
	if (g_R9a02StartupError != R9A02_STARTUP_OK)
	{
		R9a02StartupStop();
	}

	SystemCoreClockUpdate();

	// mstatus.MPP must hold 11b (2.7.2.3.6). Interrupts on, as on Cortex-M
	// after reset: every CLIC input is still disabled.
	__asm volatile (
		"li		t0, 0x1800\n"
		"csrs	mstatus, t0\n"
		"csrsi	mstatus, 8\n"
		::: "t0", "memory");
}

// Software Standby wake-up enable bit of an ICU event (table 10.3, 12.2.7,
// 12.2.8). Returns false for an event that cannot end Software Standby.
static bool R9a02WakeupBit(uint8_t EvtId, volatile uint32_t **ppReg, uint32_t *pBit)
{
	volatile uint32_t *wup0 = &R9A02_ICU->WUPEN0;
	volatile uint32_t *wup1 = &R9A02_ICU->WUPEN1;

	if (EvtId >= R9A02_EVT_PORT_IRQ0 && EvtId <= R9A02_EVT_PORT_IRQ7)
	{
		*ppReg = wup0;
		*pBit = R9A02_WUPEN0_IRQ(EvtId - R9A02_EVT_PORT_IRQ0);

		return true;
	}

	switch (EvtId)
	{
		case R9A02_EVT_IWDT_NMIUNDF:
			*ppReg = wup0;
			*pBit = R9A02_WUPEN0_IWDT;
			break;
		case R9A02_EVT_KEY_INTKR:
			*ppReg = wup0;
			*pBit = R9A02_WUPEN0_KEY;
			break;
		case R9A02_EVT_LVD_LVD1:
			*ppReg = wup0;
			*pBit = R9A02_WUPEN0_LVD1;
			break;
		case R9A02_EVT_LVD_LVD2:
			*ppReg = wup0;
			*pBit = R9A02_WUPEN0_LVD2;
			break;
		case R9A02_EVT_RTC_ALM_OR_PRD:
			*ppReg = wup0;
			*pBit = R9A02_WUPEN0_RTC;
			break;
		case R9A02_EVT_TML32_OUTI:
			*ppReg = wup0;
			*pBit = R9A02_WUPEN0_TML32;
			break;
		case R9A02_EVT_IIC0_ENDI:
			*ppReg = wup1;
			*pBit = R9A02_WUPEN1_IICA0;
			break;
		case R9A02_EVT_IIC1_ENDI:
			*ppReg = wup1;
			*pBit = R9A02_WUPEN1_IICA1;
			break;
		case R9A02_EVT_UARTA_RX_ENDI0:
			*ppReg = wup1;
			*pBit = R9A02_WUPEN1_UARTA_RX_ENDI0;
			break;
		case R9A02_EVT_UARTA_RX_ERI0:
			*ppReg = wup1;
			*pBit = R9A02_WUPEN1_UARTA_RX_ERI0;
			break;
		case R9A02_EVT_UARTA_RX_ENDI1:
			*ppReg = wup1;
			*pBit = R9A02_WUPEN1_UARTA_RX_ENDI1;
			break;
		case R9A02_EVT_UARTA_RX_ERI1:
			*ppReg = wup1;
			*pBit = R9A02_WUPEN1_UARTA_RX_ERI1;
			break;
		case R9A02_EVT_COMP_DET0:
			*ppReg = wup1;
			*pBit = R9A02_WUPEN1_COMP_DET0;
			break;
		case R9A02_EVT_COMP_DET1:
			*ppReg = wup1;
			*pBit = R9A02_WUPEN1_COMP_DET1;
			break;
		default:
			return false;
	}

	return true;
}

bool R9a02WakeupSet(uint8_t EvtId, bool bEnable)
{
	volatile uint32_t *reg;
	uint32_t bit;

	if (!R9a02WakeupBit(EvtId, &reg, &bit))
	{
		return false;
	}

	uintptr_t state = DisableInterrupt();

	*reg = bEnable ? (*reg | bit) : (*reg & ~bit);
	bool ok = ((*reg & bit) != 0U) == bEnable;

	EnableInterrupt(state);

	return ok;
}

// ICU_SNZCANCEL: Snooze ended in Normal mode by the SELSR0 event
static void R9a02SnoozeIrqHandler(int IntNo, void *pCtx)
{
	(void)IntNo;
	(void)pCtx;

	if (s_R9a02SnzHandler != NULL)
	{
		s_R9a02SnzHandler(s_R9a02SnzCtx);
	}
}

// Events of table 12.4 that end Snooze through SELSR0
static bool R9a02SnoozeWakeEvt(uint8_t EvtId)
{
	switch (EvtId)
	{
		case R9A02_EVT_DTC_COMPLETE:
		case R9A02_EVT_SAU0_ENDI0:
		case R9A02_EVT_SAU0_ENDI1:
		case R9A02_EVT_SAU1_ENDI0:
		case R9A02_EVT_SAU1_ENDI1:
		case R9A02_EVT_SAU0_INTSRE0:
		case R9A02_EVT_SAU1_INTSRE2:
		case R9A02_EVT_REMC_OUTI:
		case R9A02_EVT_ADC_ENDI:
		case R9A02_EVT_DOC_DOPCI:
			return true;
		default:
			return false;
	}
}

// Snooze registers (10.2.8 to 10.2.11, 12.2.10), written in Normal mode
// with PRC1 = 1. Turned off first, then the new set up.
bool R9a02SnoozeSet(const R9a02SnoozeCfg_t *pCfg)
{
	uint32_t req = 0;
	uint8_t snzcr = 0;
	uint32_t wup = 0;

	if (pCfg != NULL)
	{
		uint32_t r = pCfg->Request;
		uint32_t endmsk = R9A02_SNZEND_DTC_LAST | R9A02_SNZEND_DTC | R9A02_SNZEND_ADC_NOMATCH |
						  R9A02_SNZEND_TML32 | R9A02_SNZEND_REMC | R9A02_SNZEND_SAU0_ERR | R9A02_SNZEND_SAU1_ERR;

		// One request source (10.8.1)
		if (r == 0U || (r & (r - 1U)) != 0U || (pCfg->End & ~endmsk) != 0U ||
			(pCfg->WakeEvt != 0U && !R9a02SnoozeWakeEvt(pCfg->WakeEvt)) ||
			(pCfg->WakeEvt == R9A02_EVT_DTC_COMPLETE && (pCfg->End & R9A02_SNZEND_DTC_LAST)) ||
			(pCfg->WakeEvt != 0U && (pCfg->IntPrio < 0 || pCfg->IntPrio > (int)R9A02_CLIC_PRIO_MAX)))
		{
			return false;
		}

		switch (r)
		{
			case R9A02_SNZREQ_RXD0:
				snzcr = R9A02_SNZCR_RXD0REQEN;
				break;
			case R9A02_SNZREQ_RXD2:
				snzcr = R9A02_SNZCR_RXD2REQEN;
				break;
			case R9A02_SNZREQ_REMC:
				snzcr = R9A02_SNZCR_REMC0REQEN;
				break;
			case R9A02_SNZREQ_KEY:
				wup = R9A02_WUPEN0_KEY;
				req = r;
				break;
			case R9A02_SNZREQ_RTC:
				wup = R9A02_WUPEN0_RTC;
				req = r;
				break;
			case R9A02_SNZREQ_TML32:
				wup = R9A02_WUPEN0_TML32;
				req = r;
				break;
			default:
				if (r > R9A02_SNZREQ_IRQ(7))
				{
					return false;
				}
				wup = r;
				req = r;
				break;
		}

		// The wake-up enable wins over the Snooze request (10.2.11)
		if (R9A02_ICU->WUPEN0 & wup)
		{
			return false;
		}

		if (pCfg->bDtc)
		{
			snzcr |= R9A02_SNZCR_SNZDTCEN;
		}
	}

	uintptr_t state = DisableInterrupt();
	uint16_t prev = R9a02Unprotect(R9A02_PRCR_PRC1);

	R9A02_SYSC_SNZCR = 0U;
	R9A02_SYSC_SNZREQCR0 = 0U;
	R9A02_SYSC_SNZEDCR0 = 0U;
	R9A02_SYSC_SNZEDCR1 = 0U;
	R9A02_ICU->SELSR0 = 0U;
	s_bR9a02Snooze = false;
	s_R9a02SnzCr = 0U;

	if (s_R9a02SnzIntNo >= 0)
	{
		R9a02UnregisterIntHandler(s_R9a02SnzIntNo);
		s_R9a02SnzIntNo = -1;
	}

	bool ok = true;

	if (pCfg != NULL)
	{
		s_R9a02SnzHandler = pCfg->Handler;
		s_R9a02SnzCtx = pCfg->pCtx;

		if (pCfg->WakeEvt != 0U)
		{
			// SELSR0 event to the CPU as ICU_SNZCANCEL (12.7.3)
			R9A02_ICU->SELSR0 = pCfg->WakeEvt;
			s_R9a02SnzIntNo = R9a02RegisterIntHandler(R9A02_EVT_ICU_SNZCANCEL, pCfg->IntPrio,
													  R9a02SnoozeIrqHandler, NULL);
			ok = s_R9a02SnzIntNo >= 0;

			// On only for the time of a Software Standby (R9a02LowPowerEnter):
			// whether the event also reaches ICU_SNZCANCEL in Normal mode is
			// not given by 12.2.10
			R9a02IntEnable(s_R9a02SnzIntNo, false);
		}

		if (ok)
		{
			R9A02_SYSC_SNZREQCR0 = req;
			R9A02_SYSC_SNZEDCR0 = (uint8_t)pCfg->End;
			R9A02_SYSC_SNZEDCR1 = (uint8_t)(pCfg->End >> 8);
			R9A02_SYSC_SNZCR = snzcr;
			s_R9a02SnzCr = snzcr;
			s_bR9a02Snooze = true;
		}
		else
		{
			R9A02_ICU->SELSR0 = 0U;
		}
	}

	R9a02Protect(prev);
	EnableInterrupt(state);

	return ok;
}

bool R9a02SnoozeIsSet(R9a02SnoozeHandler_t Handler, void *pCtx)
{
	return s_bR9a02Snooze && s_R9a02SnzHandler == Handler && s_R9a02SnzCtx == pCtx;
}

bool R9a02StandbyHookSet(R9a02StandbyHook_t pHook, void *pCtx, bool bAdd)
{
	if (pHook == NULL)
	{
		return false;
	}

	uintptr_t state = DisableInterrupt();
	int idx = -1;

	for (int i = 0; i < R9A02_STANDBY_HOOK_CNT; i++)
	{
		if (s_R9a02SbyHook[i] == pHook && s_R9a02SbyHookCtx[i] == pCtx)
		{
			if (!bAdd)
			{
				s_R9a02SbyHook[i] = NULL;
				s_R9a02SbyHookCtx[i] = NULL;
			}
			EnableInterrupt(state);

			return true;
		}
		if (idx < 0 && s_R9a02SbyHook[i] == NULL)
		{
			idx = i;
		}
	}

	if (bAdd && idx >= 0)
	{
		s_R9a02SbyHook[idx] = pHook;
		s_R9a02SbyHookCtx[idx] = pCtx;
	}

	EnableInterrupt(state);

	return !bAdd || idx >= 0;
}

static void R9a02StandbyHooks(bool bEnter)
{
	for (int i = 0; i < R9A02_STANDBY_HOOK_CNT; i++)
	{
		if (s_R9a02SbyHook[i] != NULL)
		{
			s_R9a02SbyHook[i](bEnter, s_R9a02SbyHookCtx[i]);
		}
	}
}

// Sleep or Software Standby until an interrupt (10.6, 10.7). SBYCR.SSBY is
// set back to 0 after the wake-up, it stays 1 otherwise (10.2.1). For
// Software Standby the DTC stops accepting requests (14.9) unless Snooze
// uses it, and Snooze is enabled when set, both put back after the wake-up.
// The Snooze wake-up interrupt (ICU_SNZCANCEL) is on from after the hooks
// to the wake-up, a request left from Normal mode dropped first.
static bool R9a02EnterSleep(bool bStandby, bool bDriverHooks)
{
	// No SYSTEM register write during flash P/E (10.9.1)
	if (R9A02_FLCN_FENTRYR != 0U)
	{
		return false;
	}

	// Software Standby: HOCOSF at 1 for a running HOCO, at 0 for a stopped
	// one (8.2.8)
	uint8_t hocosf = (R9A02_SYSC_HOCOCR & R9A02_HOCOCR_HCSTP) ? 0U : R9A02_OSCSF_HOCOSF;

	if ((bStandby && !R9a02Wait8(&R9A02_SYSC_OSCSF, R9A02_OSCSF_HOCOSF, hocosf)) ||
		!R9a02Wait8(&R9A02_SYSC_OPCCR, R9A02_OPCCR_OPCMTSF, 0U) ||
		!R9a02Wait8(&R9A02_SYSC_SOPCCR, R9A02_SOPCCR_SOPCMTSF, 0U))
	{
		return false;
	}

	if (bStandby && bDriverHooks)
	{
		R9a02StandbyHooks(true);
	}

	uint16_t sbycr = bStandby ? R9A02_SBYCR_SSBY : 0U;
	bool dtc = bDriverHooks && bStandby && R9a02ModuleRunning(R9A02_MSTPCR_A, R9A02_MSTPCRA_DTC);
	uint8_t dtcst = dtc ? R9A02_DTC->DTCST : 0U;
	bool snooze = bStandby && s_bR9a02Snooze;
	int snzint = snooze ? s_R9a02SnzIntNo : -1;

	if (snzint >= 0)
	{
		R9a02ClearPendingInt(snzint);
		R9a02IntEnable(snzint, true);
	}

	if (dtc)
	{
		R9A02_DTC->DTCST = (snooze && (s_R9a02SnzCr & R9A02_SNZCR_SNZDTCEN)) ? R9A02_DTCST_DTCST : 0U;
	}

	uint16_t prev = R9a02Unprotect(R9A02_PRCR_PRC1);

	if (R9A02_SYSC_SBYCR != sbycr)
	{
		R9A02_SYSC_SBYCR = sbycr;
	}
	if (snooze)
	{
		R9A02_SYSC_SNZCR = (uint8_t)(s_R9a02SnzCr | R9A02_SNZCR_SNZE);
		(void)R9A02_SYSC_SNZCR;
	}
	bool entered = R9A02_SYSC_SBYCR == sbycr &&
		(!snooze || (R9A02_SYSC_SNZCR & R9A02_SNZCR_SNZE) != 0U);
	R9a02Protect(prev);

	// The last register write is done before WFI (10.9.5)
	(void)R9A02_SYSC_SBYCR;
	(void)R9A02_SYSC_PRCR;

	if (entered)
	{
		__asm volatile ("wfi" ::: "memory");
	}

	if (bStandby)
	{
		prev = R9a02Unprotect(R9A02_PRCR_PRC1);
		R9A02_SYSC_SBYCR = 0U;

		// SNZE written 0 after each return to Normal mode (10.2.8)
		if (snooze)
		{
			R9A02_SYSC_SNZCR = s_R9a02SnzCr;
		}
		R9a02Protect(prev);

		if (dtc)
		{
			R9A02_DTC->DTCST = dtcst;
		}

		// Unless a wake-up interrupt turned Snooze off, the slot is then free
		// or another one's, a new set up has it off
		if (snzint >= 0 && snzint == s_R9a02SnzIntNo)
		{
			R9a02IntEnable(snzint, false);
		}

		if (bDriverHooks)
		{
			R9a02StandbyHooks(false);
		}
	}

	return entered;
}

bool R9a02LowPowerEnter(bool bStandby)
{
	return R9a02EnterSleep(bStandby, true);
}

uint32_t SystemResetReason(void)
{
	uintptr_t state = DisableInterrupt();

	if (!s_ResetRead)
	{
		uint8_t reset0 = R9A02_SYSC_RSTSR0 & 0x0fU;
		uint16_t reset1 = R9A02_SYSC_RSTSR1 & 0x1307U;

		if (reset0)
		{
			s_ResetReason |= SYSTEM_RESET_POWERON;
		}
		if (reset1 & 3U)
		{
			s_ResetReason |= SYSTEM_RESET_WDT;
		}
		if (reset1 & 4U)
		{
			s_ResetReason |= SYSTEM_RESET_SOFT;
		}
		if (reset0 == 0U && reset1 == 0U)
		{
			s_ResetReason = SYSTEM_RESET_PIN;
		}
		R9A02_SYSC_RSTSR0 = 0U;
		R9A02_SYSC_RSTSR1 = 0U;
		s_ResetRead = true;
	}
	EnableInterrupt(state);
	return s_ResetReason;
}

void SystemSleep(void)
{
	uintptr_t state = DisableInterrupt();
	uint8_t enables[R9A02_CLIC_INT_COUNT];
	// MTIP wakes ordinary Sleep. Software Standby accepts ICU wake sources.
	bool standby = !s_bR9a02Snooze && R9A02_SYSC_SNZCR == 0U &&
		!CLIC_INT_IE_REG(R9A02_CLIC_CTRL_BASE, R9A02_CLIC_ID_MTIP);
	bool wake = false;
	bool pending = false;

	if (R9A02_FLCN_FENTRYR != 0U)
	{
		EnableInterrupt(state);
		return;
	}
	for (unsigned id = 0; id < R9A02_CLIC_INT_COUNT; id++)
	{
		enables[id] = CLIC_INT_IE_REG(R9A02_CLIC_CTRL_BASE, id);
		if (enables[id] && CLIC_INT_IP_REG(R9A02_CLIC_CTRL_BASE, id))
		{
			pending = true;
		}
		if (id >= R9A02_CLIC_ID_IELSR0 && enables[id])
		{
			pending |= (R9A02_ICU->IELSR[id - R9A02_CLIC_ID_IELSR0] & R9A02_IELSR_IR) != 0U;
			volatile uint32_t *reg;
			uint32_t bit;

			if (R9a02WakeupBit(R9a02IntEvent(id - R9A02_CLIC_ID_IELSR0), &reg, &bit) && (*reg & bit))
			{
				wake = true;
			}
		}
	}
	if (pending)
	{
		EnableInterrupt(state);
		return;
	}
	standby = standby && wake;
	if (!standby)
	{
		R9a02EnterSleep(false, false);
		EnableInterrupt(state);
		return;
	}

	// TN-RIS-A0001B/E procedure B. Leave IELSR and pending flags intact.
	// The application prepares its peripherals before entering Standby.
	for (unsigned id = 0; id < R9A02_CLIC_INT_COUNT; id++)
	{
		bool keep = false;

		if (id >= R9A02_CLIC_ID_IELSR0)
		{
			volatile uint32_t *reg;
			uint32_t bit;

			keep = R9a02WakeupBit(R9a02IntEvent(id - R9A02_CLIC_ID_IELSR0), &reg, &bit) && (*reg & bit);
		}
		if (!keep && enables[id])
		{
			CLIC_INT_IE_REG(R9A02_CLIC_CTRL_BASE, id) = 0U;
			(void)CLIC_INT_IE_REG(R9A02_CLIC_CTRL_BASE, id);
		}
	}
	__asm volatile ("fence iorw, iorw" ::: "memory");
	R9a02EnterSleep(true, false);
	for (unsigned id = 0; id < R9A02_CLIC_INT_COUNT; id++)
	{
		CLIC_INT_IE_REG(R9A02_CLIC_CTRL_BASE, id) = enables[id];
	}
	EnableInterrupt(state);
}

// This MCU has no reset-on-wake System OFF mode.
void SystemPowerOff(void)
{
}

int SystemRetRegCount(void)
{
	return 0;
}

uint32_t SystemRetRegRead(int Idx)
{
	(void)Idx;
	return 0;
}

bool SystemRetRegWrite(int Idx, uint32_t Val)
{
	(void)Idx;
	(void)Val;
	return false;
}

bool SystemRamRetain(uintptr_t Addr, uint32_t Size, bool bRetain)
{
	(void)Addr;
	(void)Size;
	(void)bRetain;
	return false;
}

/* Optional TaktOS RV32 interrupt integration, independent of the tick timer. */
extern volatile uint32_t *g_TaktSoftIntReg __attribute__((weak));
extern uint32_t g_TaktSoftIntTrigVal __attribute__((weak));
extern uint32_t g_TaktSoftIntClrVal __attribute__((weak));
extern uint32_t g_TaktRiscvIsrTest __attribute__((weak));

int TaktRiscvIrqInit(uint32_t TickPriority)
{
	uint32_t priority = TickPriority == 0U ? 1U : TickPriority;

	__asm__ volatile ("csrci mstatus, 8" ::: "memory");
	if (&g_TaktSoftIntReg == NULL || &g_TaktSoftIntTrigVal == NULL ||
		&g_TaktSoftIntClrVal == NULL || &g_TaktRiscvIsrTest == NULL)
	{
		return -1;
	}
	if (priority > 31U)
	{
		priority = 31U;
	}
	if ((uintptr_t)g_TaktSoftIntReg != 0x02000000UL &&
		g_TaktSoftIntReg != &R9A02_IMT->MSIP)
	{
		return -1;
	}
	CLIC_INT_IE_REG(R9A02_CLIC_CTRL_BASE, R9A02_CLIC_ID_MSIP) = 0U;
	g_TaktSoftIntReg = &R9A02_IMT->MSIP;
	g_TaktSoftIntTrigVal = 0U;
	g_TaktSoftIntClrVal = 1U;
	g_TaktRiscvIsrTest = 1U; // TAKT_RISCV_ISR_TEST_MIL
	*g_TaktSoftIntReg = 1U;
	ClicEnableSlotRaw(R9A02_CLIC_CTRL_BASE, R9A02_CLIC_ID_MSIP,
		CLIC_INT_ATTR_SHV_Msk, ClicCtlFromLevel(1U, R9A02_CLIC_NLBITS));
	__asm__ volatile ("fence iorw, iorw" ::: "memory");
	return (int)(2U + (priority - 1U) * 13U / 30U);
}
