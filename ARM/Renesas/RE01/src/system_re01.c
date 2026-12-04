/**-------------------------------------------------------------------------
@file	system_re01.c

@brief	Implementation of CMSIS SystemInit for Renesas RE01 Device Series

Note: 	USB operation requires PLL as clock source running at 48MHz
		PLL operation requires boost mode and main clock (crystal or ext osc)
		Therefore main clock source (8-32MHz) must be chosen to allows PLL to
		generate 48MHz

Note:	Running at max freq 64MHz cause limitation on UART timing.  Many standard
		Baudrate would not work.

@author	Hoang Nguyen Hoan
@date	Nov. 11, 2021

@license

MIT License

Copyright (c) 2021 I-SYST inc. All rights reserved.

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
#include <stdbool.h>
#include <stdlib.h>
#include "coredev/interrupt.h"

#include "re01xxx.h"
#include "coredev/system_core_clock.h"
#include "idelay.h"

#define SYSTEM_CORE_CLOCK_MAX			64000000UL
#define RE01_OSC_WAIT_COUNT				1000000UL

#define SYSTEM_SCKSCR_CKSEL_HOCO	(0)		// High speed RC
#define SYSTEM_SCKSCR_CKSEL_MOCO	(1)		// Mid speed RC
#define SYSTEM_SCKSCR_CKSEL_LOCO	(2)		// Low speed RC
#define SYSTEM_SCKSCR_CKSEL_MCO		(3)		// Main Clock osc
#define SYSTEM_SCKSCR_CKSEL_SCO		(4)		// Sub-clock osc
#define SYSTEM_SCKSCR_CKSEL_PLL		(5)		// PLL

uint32_t SystemCoreClock = SYSTEM_CORE_CLOCK_MAX;
// nsDelay loops per ns, 16 fraction bits: 1000000 loops per second
uint32_t SystemnsDelayFactor = 65UL;

// Overload this variable in application firmware to change oscillator
__WEAK McuOsc_t g_McuOsc = {
	{
		OSC_TYPE_RC,
		48000000,		// Default to 48MHz because at 64MHz many UART baudrate could not be matched
		20, 0
	},
	{
		OSC_TYPE_RC,
		32768, 20, 0
	},
	true,
	0,
	0	// CoreFreq, 0 - the fastest
};

static uint32_t s_PeriphSrcFreq = 0;
static uint32_t s_PeriphBusFreq;
static uint32_t s_PllFreq;

static uint8_t s_PerformanceDivider;
static uint32_t s_HfUsers;
static uint32_t s_LfUsers;

static void SetFlashWaitState(uint32_t CoreFreq)
{
	if (CoreFreq > 32000000U)
	{
		FLASH->FLWT = 1;
	}
	else
	{
		FLASH->FLWT = 0;
	}
}

static bool Re01WaitOsc(uint8_t Mask, bool bStable)
{
	for (uint32_t retry = RE01_OSC_WAIT_COUNT; retry > 0; retry--)
	{
		if (((SYSTEM->OSCSF & Mask) != 0) == bStable)
		{
			return true;
		}
	}
	return false;
}

static bool EnterBoostMode(void)
{
	if (SYSTEM->PWSTF_b.BOOSTM)
	{
		return true;
	}
	if (SYSTEM->PWSTF != SYSTEM_PWSTF_ALLPWONM_Msk ||
		(SYSTEM->SYOCDCR & (SYSTEM_SYOCDCR_DOCDF_Msk | SYSTEM_SYOCDCR_DBGEN_Msk)))
	{
		return false;
	}
	uint16_t sbycr = SYSTEM->SBYCR;
	uint8_t dpsbycr = SYSTEM->DPSBYCR;
	uint8_t snzcr = SYSTEM->SNZCR;
	uint8_t power = SYSTEM->PWSTCR;
	// Consume a stale event before the WFE power transition.
	__SEV();
	__WFE();
	// Boost entry uses Software Standby as a power-mode transition.
	SYSTEM->SBYCR = SYSTEM_SBYCR_SSBY_Msk;
	SYSTEM->DPSBYCR_b.DPSBY = 0;
	SYSTEM->SNZCR_b.SNZE = 0;
	SYSTEM->PWSTCR = 5;
	if (SYSTEM->PWSTCR != 5)
	{
		SYSTEM->SBYCR = sbycr;
		SYSTEM->DPSBYCR = dpsbycr;
		SYSTEM->SNZCR = snzcr;
		SYSTEM->PWSTCR = power;
		return false;
	}
	__DSB();
	__WFE();

	uint32_t retry = RE01_OSC_WAIT_COUNT;
	while (!SYSTEM->PWSTF_b.BOOSTM && retry > 0)
	{
		retry--;
	}
	bool ready = SYSTEM->PWSTF_b.BOOSTM != 0;
	SYSTEM->SBYCR = sbycr;
	SYSTEM->DPSBYCR = dpsbycr;
	SYSTEM->SNZCR = snzcr;
	SYSTEM->PWSTCR = power;
	return ready;
}

bool Re01LeaveBoostMode(void)
{
	uint32_t state = DisableInterrupt();
	if ((SYSTEM->PWSTF & SYSTEM_PWSTF_BOOSTM_Msk) == 0)
	{
		EnableInterrupt(state);
		return true;
	}
	if (SYSTEM->PWSTF != (SYSTEM_PWSTF_ALLPWONM_Msk | SYSTEM_PWSTF_BOOSTM_Msk) ||
		(SYSTEM->SYOCDCR & (SYSTEM_SYOCDCR_DOCDF_Msk | SYSTEM_SYOCDCR_DBGEN_Msk)))
	{
		EnableInterrupt(state);
		return false;
	}
	uint16_t protection = SYSTEM->PRCR & 0xfU;
	uint16_t standby = SYSTEM->SBYCR;
	uint8_t deepstandby = SYSTEM->DPSBYCR;
	uint8_t snooze = SYSTEM->SNZCR;
	uint8_t power = SYSTEM->PWSTCR;
	uint8_t operating = SYSTEM->OPCCR;
	uint8_t suboperating = SYSTEM->SOPCCR;
	SYSTEM->PRCR = 0xa503U | protection;

	// PLL and clocks above 32 MHz require Boost. Move to MOCO first.
	SYSTEM->MOCOCR = 0;
	SYSTEM->SCKSCR = SYSTEM_SCKSCR_CKSEL_MOCO;
	bool ready = SYSTEM->MOCOCR == 0 && SYSTEM->SCKSCR_b.CKSEL == SYSTEM_SCKSCR_CKSEL_MOCO;
	if (ready)
	{
		SYSTEM->PLLCR = SYSTEM_PLLCR_PLLSTP_Msk;
		SYSTEM->HOCOCR = 1;
		ready = SYSTEM->PLLCR == SYSTEM_PLLCR_PLLSTP_Msk && SYSTEM->HOCOCR == 1 &&
			Re01WaitOsc(SYSTEM_OSCSF_PLLSF_Msk | SYSTEM_OSCSF_HOCOSF_Msk, false);
		g_McuOsc.bUSBClk = false;
	}
	if (ready)
	{
		// Consume a stale event before selecting the transition request.
		__SEV();
		__WFE();
		SYSTEM->SOPCCR_b.SOPCM = 0;
		SYSTEM->OPCCR_b.OPCM = 0;
		SYSTEM->SBYCR = SYSTEM_SBYCR_SSBY_Msk;
		SYSTEM->DPSBYCR_b.DPSBY = 0;
		SYSTEM->SNZCR_b.SNZE = 0;
		SYSTEM->PWSTCR = 4;
		ready = SYSTEM->PWSTCR == 4;
		SYSTEM->PRCR = 0xa500U | protection;
		if (ready)
		{
			__DSB();
			__WFE();
			uint32_t retry = RE01_OSC_WAIT_COUNT;
			while ((SYSTEM->PWSTF & (SYSTEM_PWSTF_BOOSTM_Msk | SYSTEM_PWSTF_VBBM_Msk)) && retry > 0)
			{
				retry--;
			}
			ready = SYSTEM->PWSTF == SYSTEM_PWSTF_ALLPWONM_Msk;
		}
	}
	SYSTEM->PRCR = 0xa503U | protection;
	SYSTEM->SBYCR = standby;
	SYSTEM->DPSBYCR = deepstandby;
	SYSTEM->SNZCR = snooze;
	SYSTEM->PWSTCR = power;
	if (!ready)
	{
		SYSTEM->OPCCR = operating;
		SYSTEM->SOPCCR = suboperating;
	}
	SYSTEM->PRCR = 0xa500U | protection;
	SystemCoreClockUpdate();
	SetFlashWaitState(SystemCoreClock);
	EnableInterrupt(state);
	return ready;
}

// USB operation requires PLL clock source
// Target PLL for 48MHz operating for compatibility with USB
// PLL operation can only work in Boost mode
static uint32_t ConfigPLL(uint32_t SrcFreq)
{
	uint32_t tf = 64000000;

	if (g_McuOsc.bUSBClk)
	{
		tf = 48000000;
	}
	// Make sure PLL is stopped
	if (SYSTEM->SCKSCR_b.CKSEL == SYSTEM_SCKSCR_CKSEL_PLL)
	{
		return 0;
	}
	SYSTEM->PLLCR = SYSTEM_PLLCR_PLLSTP_Msk;
	if (!Re01WaitOsc(SYSTEM_OSCSF_PLLSF_Msk, false))
	{
		return 0;
	}

	for (int div = 1; div < 5; div++)
	{
		for (int mul = 2; mul < 9; mul++)
		{
			// PLL Freq = (SrcFreq / div) * mul;
			if ((uint64_t)SrcFreq * mul == (uint64_t)tf * div)
			{
				if (!EnterBoostMode())
				{
					return 0;
				}
				SYSTEM->PLLCCR = ((div - 1) << SYSTEM_PLLCCR_PLIDIV_Pos) |
								 ((mul - 1) << SYSTEM_PLLCCR_PLLMUL_Pos);
				SYSTEM->PLLCR = 0;	// Start PLL

				if (!Re01WaitOsc(SYSTEM_OSCSF_PLLSF_Msk, true))
				{
					SYSTEM->PLLCR = SYSTEM_PLLCR_PLLSTP_Msk;
					return 0;
				}
				return tf;
			}
		}
	}

	return 0;
}

void SystemCoreClockUpdate(void)
{
	uint8_t clksrc = SYSTEM->SCKSCR_b.CKSEL;
	uint32_t divider = (SYSTEM->SCKDIVCR & SYSTEM_SCKDIVCR_ICK_Msk) >> SYSTEM_SCKDIVCR_ICK_Pos;

	switch (clksrc)
	{
		case SYSTEM_SCKSCR_CKSEL_HOCO:
			if (SYSTEM->HOCOCR || !(SYSTEM->OSCSF & SYSTEM_OSCSF_HOCOSF_Msk))
			{
				SystemCoreClock = 0;
				break;
			}
			switch (SYSTEM->HOCOMCR & SYSTEM_HOCOMCR_HCFRQ_Msk)
			{
				case 0:
					SystemCoreClock = 24000000UL;
					break;
				case 1:
					SystemCoreClock = 32000000UL;
					break;
				case 2:
					SystemCoreClock = 48000000UL;
					break;
				case 3:
					SystemCoreClock = 64000000UL;
					break;
			}
			break;
		case SYSTEM_SCKSCR_CKSEL_MOCO:
			SystemCoreClock = SYSTEM->MOCOCR ? 0 : 2000000UL;
			break;
		case SYSTEM_SCKSCR_CKSEL_LOCO:
			SystemCoreClock = SYSTEM->LOCOCR ? 0 : 32768UL;
			break;
		case SYSTEM_SCKSCR_CKSEL_SCO:
			SystemCoreClock = SYSTEM->SOSCCR ? 0 : 32768UL;
			break;
		case SYSTEM_SCKSCR_CKSEL_MCO:
			SystemCoreClock = SYSTEM->MOSCCR || !(SYSTEM->OSCSF & SYSTEM_OSCSF_MOSCSF_Msk) ?
				0 : g_McuOsc.CoreOsc.Freq;
			break;
		case SYSTEM_SCKSCR_CKSEL_PLL:
			if (SYSTEM->MOSCCR || SYSTEM->PLLCR ||
				(SYSTEM->OSCSF & (SYSTEM_OSCSF_MOSCSF_Msk | SYSTEM_OSCSF_PLLSF_Msk)) !=
				(SYSTEM_OSCSF_MOSCSF_Msk | SYSTEM_OSCSF_PLLSF_Msk))
			{
				SystemCoreClock = 0;
				break;
			}
			if (s_PllFreq == 0)
			{
				// A bootloader may have selected the PLL before SystemInit.
				s_PllFreq = (uint64_t)g_McuOsc.CoreOsc.Freq * (SYSTEM->PLLCCR_b.PLLMUL + 1) /
							(SYSTEM->PLLCCR_b.PLIDIV + 1);
			}
			SystemCoreClock = s_PllFreq;
			break;
		default:
			SystemCoreClock = 0;
			break;
	}

	s_PeriphSrcFreq = SystemCoreClock;
	s_PeriphBusFreq = SYSTEM->SCKDIVCR_b.PCKB <= 6 ? s_PeriphSrcFreq >> SYSTEM->SCKDIVCR_b.PCKB : 0;

	SystemCoreClock = divider <= 6 ? SystemCoreClock >> divider : 0;

	// EK-RE01 1500KB CoreClockTest loop rates at 16 MHz and 32 MHz.
	if (SystemCoreClock != 0U)
	{
		SystemMicroSecLoopCnt = UsDelayFactor(CalcDelayFactor(SystemCoreClock,
			16000000U, 1998220U, 32000000U, 3997978U));
		SystemnsDelayFactor = NsDelayFactor(CalcDelayFactor(SystemCoreClock,
			16000000U, 5267920U, 32000000U, 10596992U));
	}
}


static bool Re01SetCoreClock(OSC_TYPE ClkSrc, uint32_t OscFreq)
{
	FLASH->FLWT = 1;
	SYSTEM->MOCOCR = 0;
	SYSTEM->SCKSCR = SYSTEM_SCKSCR_CKSEL_MOCO;
	if (SYSTEM->MOCOCR || SYSTEM->SCKSCR_b.CKSEL != SYSTEM_SCKSCR_CKSEL_MOCO)
	{
		return false;
	}
	s_PllFreq = 0;
	g_McuOsc.CoreOsc.Type = ClkSrc;
	g_McuOsc.CoreOsc.Freq = OscFreq;
	SYSTEM->SCKDIVCR = (SYSTEM->SCKDIVCR & ~(SYSTEM_SCKDIVCR_ICK_Msk | SYSTEM_SCKDIVCR_PCKB_Msk)) |
		(1UL << SYSTEM_SCKDIVCR_PCKB_Pos);

	if (ClkSrc == OSC_TYPE_RC && OscFreq <= 32000000UL && !Re01LeaveBoostMode())
	{
		return false;
	}

	if (g_McuOsc.CoreOsc.Type == OSC_TYPE_RC)
	{
		g_McuOsc.bUSBClk = false;
		if (g_McuOsc.CoreOsc.Freq <= 2000000UL)
		{
			return true;
		}
		uint8_t hcfrq = g_McuOsc.CoreOsc.Freq <= 24000000UL ? 0 :
			(g_McuOsc.CoreOsc.Freq <= 32000000UL ? 1 :
			(g_McuOsc.CoreOsc.Freq <= 48000000UL ? 2 : 3));
		if (hcfrq >= 2 && !EnterBoostMode())
		{
			return false;
		}
		SYSTEM->HOCOCR = 1;
		if (!Re01WaitOsc(SYSTEM_OSCSF_HOCOSF_Msk, false))
		{
			return false;
		}
		SYSTEM->HOCOMCR = hcfrq;
		SYSTEM->HOCOCR = 0;
		if (!Re01WaitOsc(SYSTEM_OSCSF_HOCOSF_Msk, true))
		{
			return false;
		}
		SYSTEM->SCKSCR = SYSTEM_SCKSCR_CKSEL_HOCO;
		return SYSTEM->SCKSCR_b.CKSEL == SYSTEM_SCKSCR_CKSEL_HOCO;
	}
	if ((g_McuOsc.CoreOsc.Type != OSC_TYPE_XTAL && g_McuOsc.CoreOsc.Type != OSC_TYPE_TCXO) ||
		g_McuOsc.CoreOsc.Freq < 8000000UL || g_McuOsc.CoreOsc.Freq > 32000000UL)
	{
		g_McuOsc.bUSBClk = false;
		return false;
	}
	SYSTEM->PLLCR = SYSTEM_PLLCR_PLLSTP_Msk;
	if (!Re01WaitOsc(SYSTEM_OSCSF_PLLSF_Msk, false))
	{
		g_McuOsc.bUSBClk = false;
		return false;
	}
	SYSTEM->MOSCCR = 1;
	if (!Re01WaitOsc(SYSTEM_OSCSF_MOSCSF_Msk, false))
	{
		g_McuOsc.bUSBClk = false;
		return false;
	}
	if (g_McuOsc.CoreOsc.Type == OSC_TYPE_XTAL && g_McuOsc.CoreOsc.Freq == 32000000UL)
	{
		// Renesas EK-RE01 32 MHz crystal drive and stabilization interval.
		SYSTEM->MOMCR = 7U << SYSTEM_MOMCR_MODRV_Pos;
		SYSTEM->MOSCWTCR = 5U;
	}
	else
	{
		SYSTEM->MOMCR = SYSTEM_MOMCR_OSCLPEN_Msk | (4U << SYSTEM_MOMCR_MODRV_Pos) |
			(g_McuOsc.CoreOsc.Type == OSC_TYPE_TCXO ? SYSTEM_MOMCR_MOSEL_Msk : 0U);
	}
	SYSTEM->MOSCCR = 0;
	if (!Re01WaitOsc(SYSTEM_OSCSF_MOSCSF_Msk, true))
	{
		g_McuOsc.bUSBClk = false;
		return false;
	}
	s_PllFreq = ConfigPLL(g_McuOsc.CoreOsc.Freq);
	if (s_PllFreq != 0)
	{
		SYSTEM->SCKSCR = SYSTEM_SCKSCR_CKSEL_PLL;
		return SYSTEM->SCKSCR_b.CKSEL == SYSTEM_SCKSCR_CKSEL_PLL;
	}
	// A failed PLL leaves a live main clock selected.
	SYSTEM->SCKSCR = SYSTEM_SCKSCR_CKSEL_MCO;
	g_McuOsc.bUSBClk = false;
	return false;
}

static bool Re01LowFreqClockSelect(OSC_TYPE ClkSrc, uint32_t OscFreq)
{
	if (ClkSrc != OSC_TYPE_RC && ClkSrc != OSC_TYPE_XTAL)
	{
		return false;
	}
	(void)OscFreq;
	uint32_t state = DisableInterrupt();
	uint16_t protection = SYSTEM->PRCR & 0xfU;
	SYSTEM->PRCR = 0xa501U | protection;
	if (ClkSrc == OSC_TYPE_RC)
	{
		SYSTEM->LOCOCR = 0;
	}
	else
	{
		SYSTEM->SOSCCR = 0;
	}
	bool ready = false;
	for (uint32_t retry = RE01_OSC_WAIT_COUNT; retry > 0; retry--)
	{
		if ((ClkSrc == OSC_TYPE_RC ? SYSTEM->LOCOCR : SYSTEM->SOSCCR) == 0)
		{
			ready = true;
			break;
		}
	}
	SYSTEM->PRCR = 0xa500U | protection;
	if (ready)
	{
		// Starting a source does not stop the oscillator used by RTC or AGT.
		g_McuOsc.LowPwrOsc.Type = ClkSrc;
		g_McuOsc.LowPwrOsc.Freq = 32768;
	}
	EnableInterrupt(state);
	return ready;
}

// Startup keeps the configured oscillators running for the CPU and RTC.
bool SystemHighFreqClockEnable(void)
{
	uint32_t state = DisableInterrupt();
	bool ready = s_PeriphSrcFreq != 0 && s_HfUsers != UINT32_MAX;

	if (ready)
	{
		s_HfUsers++;
	}
	EnableInterrupt(state);
	return ready;
}

void SystemHighFreqClockDisable(void)
{
	uint32_t state = DisableInterrupt();

	if (s_HfUsers)
	{
		s_HfUsers--;
	}
	EnableInterrupt(state);
}

bool SystemLowFreqClockEnable(void)
{
	uint32_t state = DisableInterrupt();
	bool ready = g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC ?
		SYSTEM->LOCOCR == 0 : SYSTEM->SOSCCR == 0;

	ready = ready && s_LfUsers != UINT32_MAX;
	if (ready)
	{
		s_LfUsers++;
	}
	EnableInterrupt(state);
	return ready;
}

void SystemLowFreqClockDisable(void)
{
	uint32_t state = DisableInterrupt();

	if (s_LfUsers)
	{
		s_LfUsers--;
	}
	EnableInterrupt(state);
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
	return SYSTEM->SCKDIVCR_b.ICK == s_PerformanceDivider ? SYSTEM_POWER_MODE_PERFORMANCE : SYSTEM_POWER_MODE_LOW_POWER;
}

bool SystemPowerModeSet(SYSTEM_POWER_MODE Mode)
{
	uint32_t state;
	uint16_t protection;
	uint32_t divider;
	bool ready;

	if (Mode != SYSTEM_POWER_MODE_PERFORMANCE && Mode != SYSTEM_POWER_MODE_LOW_POWER)
	{
		return false;
	}
	divider = s_PerformanceDivider + (Mode == SYSTEM_POWER_MODE_LOW_POWER);
	state = DisableInterrupt();
	if (s_PeriphSrcFreq == 0 || SYSTEM->SCKDIVCR_b.PCKB < divider)
	{
		EnableInterrupt(state);
		return false;
	}
	protection = SYSTEM->PRCR & 0xfU;
	SYSTEM->PRCR = 0xa501U | protection;
	if (divider < SYSTEM->SCKDIVCR_b.ICK)
	{
		SetFlashWaitState(s_PeriphSrcFreq >> divider);
	}
	SYSTEM->SCKDIVCR_b.ICK = divider;
	ready = SYSTEM->SCKDIVCR_b.ICK == divider;
	SystemCoreClockUpdate();
	SetFlashWaitState(SystemCoreClock);
	SYSTEM->PRCR = 0xa500U | protection;
	EnableInterrupt(state);
	return ready;
}

void SystemInit(void)
{
	uint16_t protection = SYSTEM->PRCR & 0xfU;
	uint32_t dividers;
	uint32_t pckb;

	SYSTEM->PRCR = 0xa503U | protection;
	if (SYSTEM->RSTSR0 & SYSTEM_RSTSR0_DPSRSTF_Msk)
	{
		// Release the retained pins for this boot, including the UART pins.
		// Leave the wake flags available for SystemResetReason.
		SYSTEM->SBYCR = 0;
		SYSTEM->DPSBYCR = 0;
		SYSTEM->PWSTCR = 0;
		SYSTEM->SNZCR_b.SNZE = 0;
		SYSTEM->DPSIER0 = 0;
		SYSTEM->DPSIER1 = 0;
	}
	(void)Re01SetCoreClock(g_McuOsc.CoreOsc.Type, g_McuOsc.CoreOsc.Freq);
	// Read the selected source, including MOCO or main-clock fallback.
	SystemCoreClockUpdate();
	s_PerformanceDivider = ClockDividerShift(s_PeriphSrcFreq, g_McuOsc.CoreFreq, 0U, 6U);
	pckb = s_PerformanceDivider < 6U ? s_PerformanceDivider + 1U : 6U;
	dividers = SYSTEM->SCKDIVCR & ~(SYSTEM_SCKDIVCR_ICK_Msk | SYSTEM_SCKDIVCR_PCKB_Msk);
	SYSTEM->SCKDIVCR = dividers | ((uint32_t)s_PerformanceDivider << SYSTEM_SCKDIVCR_ICK_Pos) |
		(pckb << SYSTEM_SCKDIVCR_PCKB_Pos);
	s_PerformanceDivider = SYSTEM->SCKDIVCR_b.ICK;
	SYSTEM->PRCR = 0xa500U | protection;
	(void)Re01LowFreqClockSelect(g_McuOsc.LowPwrOsc.Type, g_McuOsc.LowPwrOsc.Freq);
	SystemCoreClockUpdate();
	SetFlashWaitState(SystemCoreClock);
}

/**
 * @brief	Get high frequency clock frequency (HCLK)
 *
 * @return	HCLK clock frequency in Hz.
 */
uint32_t SystemHFClockGet()
{
	return s_PeriphSrcFreq;
}

/**
 * @brief	Get peripheral clock frequency (PCLK)
 *
 * Most often the PCLK numbering starts from 1 (PCLK1, PCLK2,...).
 * Therefore the clock Idx parameter = 0 indicate PCK1, 1 indicate PCLK2
 *
 * @param	Idx : Zero based peripheral clock number. Many processors can
 * 				  have more than 1 peripheral clock settings.
 *
 * @return	Peripheral clock frequency in Hz.
 * 			0 - Bad clock number
 */
uint32_t SystemPeriphClockGet(int Idx)
{
	uint32_t clk = 0;

	if (Idx == 0)
	{
		clk = SystemCoreClock;
	}
	else if (Idx == 1)
	{
		clk = s_PeriphBusFreq;
	}

	return clk;
}

// ICLK and PCLKB are shared. Peripheral drivers select their local divider.
uint32_t SystemPeriphClockSet(int Idx, uint32_t Freq)
{
	(void)Freq;
	return SystemPeriphClockGet(Idx);
}

uint32_t SystemCoreClockGet()
{
	return SystemCoreClock;
}
