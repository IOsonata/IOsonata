/**-------------------------------------------------------------------------
@file	system_sam4e.c

@brief	CMSIS System initializations


@author	Hoang Nguyen Hoan
@date	June. 24, 2020

@license

MIT License

Copyright (c) 2020 I-SYST inc. All rights reserved.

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

#include "sam4e.h"

#include "system_sam4e.h"
#include "coredev/system_core_clock.h"
#include "idelay.h"
#include "system_core_clock_calibration.h"

#define SYSTEM_CORE_CLOCK				120000000UL	// Default core frequency
#define SYSTEM_NSDELAY_CORE_FACTOR		(27UL)		// Adjustment value for nanosec delay

#define CORE_FREQ_MAX			120000000UL	// Maximum MCK
#define PLLA_FREQ_MIN			80000000UL
#define PRES_SHIFT_MAX			6			// MCK prescaler 1 to 64
// Flash wait state: one more cycle for each 16 MHz of the MCK, 5 at most
#define FLASH_WS_HZ				16000000UL
#define FLASH_WS_MAX			5U

#define MAINOSC_FREQ_MIN		3000000
#define MAINOSC_FREQ_MAX		20000000

#define USB_FREQ				48000000
#define PLLA_FREQ				240000000UL

#define SAM4E_CLOCK_POLLS		1000000U

__WEAK McuOsc_t g_McuOsc = {
	{ OSC_TYPE_XTAL, 12000000, 20, 0},
	{ OSC_TYPE_RC, 32000, 20, 0 },
	false,
	0,
	0	// CoreFreq, 0 - the fastest
};

// Calibrated delay-loop iterations per second, defined in ResetEntry.c
extern uint32_t SystemMicroSecLoopCnt;

static uint32_t s_HfUsers;
static SYSTEM_POWER_MODE s_PowerMode;
// The frequency of the clock before the MCK prescaler, stored when the clock is
// set up, and the prescaler as a power of two: the CPU runs at
// s_MainHz >> s_PresShift. s_PerfShift is the prescaler of the performance mode.
static uint32_t s_MainHz = SYSTEM_CORE_CLOCK;
static uint32_t s_PresShift;
static uint32_t s_PerfShift;
uint32_t SystemCoreClock = SYSTEM_CORE_CLOCK;
// nsDelay loops per ns, 16 fraction bits: 1000000 loops per second
uint32_t SystemnsDelayFactor = 65UL;
static bool Sam4eClockWait(uint32_t Mask, uint32_t Value)
{
	uint32_t i;

	for (i = 0; i < SAM4E_CLOCK_POLLS; i++)
	{
		if ((SAM4E_PMC->PMC_SR & Mask) == Value)
		{
			return true;
		}
	}
	return false;
}

typedef struct {
	uint32_t Div;		// PLLA divider
	uint32_t Mul;		// PLLA multiplier
	uint32_t Shift;		// MCK prescaler as a power of two
	uint32_t PllHz;		// PLLA output
	uint32_t Mck;		// CPU frequency
} Sam4eClkPlan_t;

// Flash wait states of an MCK frequency
static uint32_t Sam4eFlashWait(uint32_t Mck)
{
	uint32_t ws = Mck > 0U ? (Mck - 1U) / FLASH_WS_HZ : 0U;

	return ws > FLASH_WS_MAX ? FLASH_WS_MAX : ws;
}

static void Sam4eFlashWaitSet(uint32_t Ws)
{
	SAM4E_EFC->EEFC_FMR = (SAM4E_EFC->EEFC_FMR & ~EEFC_FMR_FWS_Msk) |
			EEFC_FMR_FWS(Ws) | EEFC_FMR_CLOE;
}

// Find the PLLA setting and the MCK prescaler of the CPU frequency. Target is
// the frequency of g_McuOsc.CoreFreq: 0 is the fastest, otherwise the fastest at
// or below it, or the slowest one when it is below all of them. The lower PLLA
// output wins between two settings of the same CPU frequency.
// PLL input: 3..32 MHz, output: 80..240 MHz, multiplier: 2..81, MCK: 120 MHz
// at most.
static bool Sam4eClockPlan(uint32_t Freq, uint32_t Target, bool bUsb, Sam4eClkPlan_t *pPlan)
{
	Sam4eClkPlan_t fit = { 0, 0, 0, 0, 0 };		// Fastest at or below the target
	Sam4eClkPlan_t slow = { 0, 0, 0, 0, 0 };	// Slowest of all
	uint32_t limit = (Target == 0U || Target > CORE_FREQ_MAX) ? CORE_FREQ_MAX : Target;
	uint32_t div;
	uint32_t mul;
	uint32_t shift;
	uint32_t pll;
	uint32_t mck;

	for (div = 1; div <= 16; div++)
	{
		if (Freq < 3000000U * div || Freq > 32000000U * div)
		{
			continue;
		}
		for (mul = 2; mul <= 81; mul++)
		{
			if ((uint64_t)Freq * mul > (uint64_t)PLLA_FREQ * div)
			{
				break;
			}
			pll = (uint32_t)((uint64_t)Freq * mul / div);
			if (pll < PLLA_FREQ_MIN)
			{
				continue;
			}
			if (bUsb && ((uint64_t)Freq * mul % ((uint64_t)USB_FREQ * div)))
			{
				continue;
			}
			for (shift = 0; shift <= PRES_SHIFT_MAX; shift++)
			{
				mck = pll >> shift;
				if (mck > CORE_FREQ_MAX)
				{
					continue;
				}
				if (slow.Mck == 0U || mck < slow.Mck || (mck == slow.Mck && pll < slow.PllHz))
				{
					slow.Div = div;
					slow.Mul = mul;
					slow.Shift = shift;
					slow.PllHz = pll;
					slow.Mck = mck;
				}
				if (mck <= limit &&
					(fit.Mck == 0U || mck > fit.Mck || (mck == fit.Mck && pll < fit.PllHz)))
				{
					fit.Div = div;
					fit.Mul = mul;
					fit.Shift = shift;
					fit.PllHz = pll;
					fit.Mck = mck;
				}
			}
		}
	}
	if (fit.Mck != 0U)
	{
		*pPlan = fit;
	}
	else if (slow.Mck != 0U)
	{
		*pPlan = slow;
	}
	else
	{
		return false;
	}
	return true;
}

// The clock hardware stopped on the slow clock: report it
static void Sam4eClockFallback(void)
{
	s_MainHz = (SAM4E_SUPC->SUPC_SR & SUPC_SR_OSCSEL) ? 32768U : 32000U;
	s_PresShift = (SAM4E_PMC->PMC_MCKR & PMC_MCKR_PRES_Msk) >> PMC_MCKR_PRES_Pos;
	if (s_PresShift > PRES_SHIFT_MAX)
	{
		s_PresShift = 0;
	}
	s_PerfShift = s_PresShift;
	s_PowerMode = SYSTEM_POWER_MODE_PERFORMANCE;
	SystemCoreClockUpdate();
}

// Startup only: SystemInit sets the core clock once, from g_McuOsc.
static bool Sam4eClockSelect(OSC_TYPE ClkSrc, uint32_t Freq, uint32_t Target)
{
	Sam4eClkPlan_t plan;
	uint32_t mor;
	uint32_t rc = CKGR_MOR_MOSCRCF_4_MHz;
	volatile uint32_t delay;

	if (ClkSrc == OSC_TYPE_RC)
	{
		Freq = Freq <= 6000000 ? 4000000 : (Freq <= 10000000 ? 8000000 : 12000000);
		if (Freq == 8000000)
		{
			rc = CKGR_MOR_MOSCRCF_8_MHz;
		}
		else if (Freq == 12000000)
		{
			rc = CKGR_MOR_MOSCRCF_12_MHz;
		}
	}
	else if ((ClkSrc != OSC_TYPE_XTAL && ClkSrc != OSC_TYPE_TCXO) ||
			Freq < MAINOSC_FREQ_MIN ||
			Freq > (ClkSrc == OSC_TYPE_XTAL ? MAINOSC_FREQ_MAX : 50000000U))
	{
		return false;
	}

	// The clock registers are write protected
	if (SAM4E_PMC->PMC_WPMR & PMC_WPMR_WPEN)
	{
		return false;
	}
	if (!Sam4eClockPlan(Freq, Target, g_McuOsc.bUSBClk, &plan))
	{
		return false;
	}

	// Raise flash wait states before changing frequency. Preserve other settings.
	Sam4eFlashWaitSet(FLASH_WS_MAX);
	// Use SLCK while changing MAINCK and PLLA, including repeated selections.
	SAM4E_PMC->PMC_MCKR &= ~PMC_MCKR_CSS_Msk;
	if (!Sam4eClockWait(PMC_SR_MCKRDY, PMC_SR_MCKRDY))
	{
		Sam4eClockFallback();
		return false;
	}
	SAM4E_PMC->CKGR_PLLAR = CKGR_PLLAR_ONE;
	// MCK now runs at SLCK or slower; allow at least two SLCK cycles.
	for (delay = 0; delay < 16; delay++)
	{
	}
	mor = (SAM4E_PMC->CKGR_MOR & ~(CKGR_MOR_KEY_Msk | CKGR_MOR_MOSCSEL)) |
			CKGR_MOR_KEY_PASSWD | CKGR_MOR_MOSCRCEN;
	SAM4E_PMC->CKGR_MOR = mor;
	if (!Sam4eClockWait(PMC_SR_MOSCRCS | PMC_SR_MOSCSELS, PMC_SR_MOSCRCS))
	{
		Sam4eClockFallback();
		return false;
	}
	mor &= ~(CKGR_MOR_MOSCRCF_Msk | CKGR_MOR_MOSCXTEN | CKGR_MOR_MOSCXTBY |
			CKGR_MOR_MOSCXTST_Msk);
	mor |= rc | CKGR_MOR_MOSCXTST(0xff);
	if (ClkSrc == OSC_TYPE_XTAL)
	{
		mor |= CKGR_MOR_MOSCXTEN;
	}
	else if (ClkSrc == OSC_TYPE_TCXO)
	{
		mor |= CKGR_MOR_MOSCXTBY;
	}
	SAM4E_PMC->CKGR_MOR = mor;
	if (!Sam4eClockWait(PMC_SR_MOSCRCS, PMC_SR_MOSCRCS))
	{
		Sam4eClockFallback();
		return false;
	}
	if (ClkSrc != OSC_TYPE_RC)
	{
		if (ClkSrc == OSC_TYPE_XTAL && !Sam4eClockWait(PMC_SR_MOSCXTS, PMC_SR_MOSCXTS))
		{
			Sam4eClockFallback();
			return false;
		}
		SAM4E_PMC->CKGR_MOR = mor | CKGR_MOR_MOSCSEL;
		if (!Sam4eClockWait(PMC_SR_MOSCSELS, PMC_SR_MOSCSELS))
		{
			Sam4eClockFallback();
			return false;
		}
	}
	g_McuOsc.CoreOsc.Type = ClkSrc;
	g_McuOsc.CoreOsc.Freq = Freq;
	SAM4E_PMC->CKGR_PLLAR = CKGR_PLLAR_ONE | CKGR_PLLAR_PLLACOUNT(0x3f) |
			CKGR_PLLAR_DIVA(plan.Div) | CKGR_PLLAR_MULA(plan.Mul - 1);
	if (!Sam4eClockWait(PMC_SR_LOCKA, PMC_SR_LOCKA))
	{
		Sam4eClockFallback();
		return false;
	}
	// PRES and CSS must be written separately, each followed by MCKRDY.
	SAM4E_PMC->PMC_MCKR = (SAM4E_PMC->PMC_MCKR &
			~(PMC_MCKR_PRES_Msk | PMC_MCKR_PLLADIV2)) | (plan.Shift << PMC_MCKR_PRES_Pos);
	if (!Sam4eClockWait(PMC_SR_MCKRDY, PMC_SR_MCKRDY))
	{
		Sam4eClockFallback();
		return false;
	}
	SAM4E_PMC->PMC_MCKR = (SAM4E_PMC->PMC_MCKR & ~PMC_MCKR_CSS_Msk) |
			PMC_MCKR_CSS_PLLA_CLK;
	if (!Sam4eClockWait(PMC_SR_MCKRDY, PMC_SR_MCKRDY))
	{
		Sam4eClockFallback();
		return false;
	}
	if (g_McuOsc.bUSBClk)
	{
		SAM4E_PMC->PMC_USB = PMC_USB_USBDIV(plan.PllHz / USB_FREQ - 1);
	}
	s_MainHz = plan.PllHz;
	s_PresShift = plan.Shift;
	s_PerfShift = plan.Shift;
	s_PowerMode = SYSTEM_POWER_MODE_PERFORMANCE;
	Sam4eFlashWaitSet(Sam4eFlashWait(plan.Mck));
	return true;
}

void SystemInit(void)
{
	// Preserve read-to-clear wake flags before clock initialization.
	(void)SystemResetReason();
	SystemOscInit();
	SAM4E_WDT->WDT_MR = WDT_MR_WDDIS;
	(void)Sam4eClockSelect(g_McuOsc.CoreOsc.Type, g_McuOsc.CoreOsc.Freq, g_McuOsc.CoreFreq);
	SystemCoreClockUpdate();

#if (__FPU_USED == 1)
	SCB->CPACR |= (3UL << 20) | (3UL << 22);
	__DSB();
	__ISB();
#endif
}

void SystemCoreClockUpdate( void )
{
	SystemCoreClock = s_MainHz >> s_PresShift;

	(void)ArmDelayClockSetDivisors(SystemCoreClock,
		11000000UL, ((uint64_t)SYSTEM_NSDELAY_CORE_FACTOR * SYSTEM_CORE_CLOCK / 1000UL));
}

uint32_t SystemCoreClockGet()
{
	return SystemCoreClock;
}

/**
 * @brief	Get peripheral clock frequency
 *
 * Peripheral clock on the SAM4E is the same as MCK which is the core clock
 *
 * @param	Idx : Zero based peripheral clock number. Many processors can
 * 				  have more than 1 peripheral clock settings.
 *
 * @return	Peripheral clock frequency in Hz.
 */
uint32_t SystemPeriphClockGet(int Idx)
{
	return Idx == 0 ? SystemCoreClock : 0;
}

/**
 * @brief	Set peripheral clock (PCLK) frequency
 *
 * Peripheral clock on the SAM4E is the same as MCK which is the core clock
 * there is no settings to change freq.
 *
 * @param	Idx  : Zero based peripheral clock number. Many processors can
 * 				   have more than 1 peripheral clock settings.
 * @param	Freq : Clock frequency in Hz.
 *
 * @return	Actual frequency set in Hz.
 */
uint32_t SystemPeriphClockSet(int Idx, uint32_t Freq)
{
	(void)Freq;
	return SystemPeriphClockGet(Idx);
}


bool SystemHighFreqClockEnable(void)
{
	uint32_t state;
	bool ready;

	state = __get_PRIMASK();
	__disable_irq();
	ready = s_HfUsers != UINT32_MAX && (SystemCoreClockGet() != 0U);
	if (ready)
	{
		s_HfUsers++;
	}
	__set_PRIMASK(state);
	return ready;
}

void SystemHighFreqClockDisable(void)
{
	uint32_t state;

	state = __get_PRIMASK();
	__disable_irq();
	if (s_HfUsers != 0U)
	{
		s_HfUsers--;
	}
	__set_PRIMASK(state);
}

bool SystemHighFreqClockCalibrate(void)
{
	return false;
}

uint32_t SystemHighFreqClockStartTime(void)
{
	// The oscillator is started in SystemInit, Enable never waits for it
	return 0U;
}

// The MCK prescaler of the running mode. The low power mode divides the
// performance clock by two more. The peripheral clocks are the MCK, they follow:
// the caller sets the timing of its devices again.
static bool Sam4eSetRunningMode(SYSTEM_POWER_MODE Mode)
{
	uint32_t shift = s_PerfShift;
	uint32_t previous = SAM4E_PMC->PMC_MCKR;

	if (SAM4E_PMC->PMC_WPMR & PMC_WPMR_WPEN)
	{
		return false;
	}
	if (Mode == SYSTEM_POWER_MODE_LOW_POWER)
	{
		if (shift >= PRES_SHIFT_MAX)
		{
			return false;
		}
		shift++;
	}
	else
	{
		// Flash wait states first, the clock gets faster
		Sam4eFlashWaitSet(Sam4eFlashWait(s_MainHz >> shift));
	}
	SAM4E_PMC->PMC_MCKR = (previous & ~PMC_MCKR_PRES_Msk) | (shift << PMC_MCKR_PRES_Pos);
	if (!Sam4eClockWait(PMC_SR_MCKRDY, PMC_SR_MCKRDY) ||
		(SAM4E_PMC->PMC_MCKR & PMC_MCKR_PRES_Msk) != (shift << PMC_MCKR_PRES_Pos))
	{
		SAM4E_PMC->PMC_MCKR = previous;
		(void)Sam4eClockWait(PMC_SR_MCKRDY, PMC_SR_MCKRDY);
		Sam4eFlashWaitSet(Sam4eFlashWait(s_MainHz >> s_PresShift));
		return false;
	}
	s_PresShift = shift;
	s_PowerMode = Mode;
	if (Mode == SYSTEM_POWER_MODE_LOW_POWER)
	{
		Sam4eFlashWaitSet(Sam4eFlashWait(s_MainHz >> shift));
	}
	SystemCoreClockUpdate();
	return true;
}

bool SystemPowerModeSet(SYSTEM_POWER_MODE Mode)
{
	uint32_t state;
	bool result;

	if (__get_IPSR() != 0U ||
		(Mode != SYSTEM_POWER_MODE_LOW_POWER && Mode != SYSTEM_POWER_MODE_PERFORMANCE))
	{
		return false;
	}
	state = __get_PRIMASK();
	__disable_irq();
	result = Mode == s_PowerMode || Sam4eSetRunningMode(Mode);
	__set_PRIMASK(state);
	return result;
}

SYSTEM_POWER_MODE SystemPowerModeGet(void)
{
	return s_PowerMode;
}
