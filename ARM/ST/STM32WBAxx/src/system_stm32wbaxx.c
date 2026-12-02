/**-------------------------------------------------------------------------
@file	system_stm32wbaxx.c

@brief	STM32WBA common Cortex-M33 system initialization for IOsonata ResetEntry.

		SystemInit sets the clock once from g_McuOsc. The source is HSE32 when
		g_McuOsc describes a 32 MHz crystal or oscillator and it starts, HSI16
		otherwise, direct or through PLL1R, at the fastest frequency up to
		100 MHz that is at or below g_McuOsc.CoreFreq (0 is the fastest). HCLK
		and the APB buses are not divided. Stop restores the clock on wake.

@author	Hoang Nguyen Hoan
@date	October 14, 2026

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
#include <stdint.h>

#include "stm32wbaxx.h"
#include "system_stm32wbaxx.h"
#include "coredev/system_core_clock.h"
#include "idelay.h"
#include "system_core_clock_calibration.h"

#define SYSTEM_HSI_FREQ					16000000UL
#define SYSTEM_HSE_FREQ					32000000UL		// The only HSE crystal frequency
#define SYSTEM_CORE_CLOCK_MAX			100000000UL
#define SYSTEM_NSDELAY_CORE_FACTOR		(3UL)			// Cycles of an nsDelay loop

// PLL1 limits, RM0515 and the STM32WBA65 datasheet
#define SYSTEM_PLLM_MAX					8U
#define SYSTEM_PLLN_MIN					4U
#define SYSTEM_PLLN_MAX					512U
#define SYSTEM_PLLR_MAX					128U
#define SYSTEM_PLLIN_MIN				4000000UL
#define SYSTEM_PLLIN_MAX				16000000UL
#define SYSTEM_PLLIN_RANGE0_MAX			8000000UL		// VCO input range 0 is 4 to 8 MHz
#define SYSTEM_VCO_MIN					128000000UL
#define SYSTEM_VCO_MAX					544000000UL

// Voltage scaling range 1 is needed above 16 MHz
#define SYSTEM_RANGE1_ABOVE				16000000UL

// Highest HCLK5, the 2.4 GHz RADIO bus clock, in voltage scaling range 1 and 2
#define SYSTEM_HCLK5_MAX_RANGE1			32000000UL
#define SYSTEM_HCLK5_MAX_RANGE2			12000000UL

#define SYSTEM_WS_MAX					3U				// Wait states at 100 MHz

// Polls of a ready flag, at least 50 ms at 16 MHz. The host test shortens the
// two limits.
#ifndef SYSTEM_CLOCK_POLLS
#define SYSTEM_CLOCK_POLLS				200000UL
#endif
#define SYSTEM_LF_POLL_US				10U
#ifndef SYSTEM_LF_START_MAX_US
#define SYSTEM_LF_START_MAX_US			4000000UL
#endif

// SW field of the system clock
#define SYSTEM_SW_HSI					0U
#define SYSTEM_SW_HSE					RCC_CFGR1_SW_1
#define SYSTEM_SW_PLL					(RCC_CFGR1_SW_1 | RCC_CFGR1_SW_0)

// Source of the core clock, the order is the preference at the same frequency
#define SYSTEM_SRC_HSI					0U
#define SYSTEM_SRC_HSE					1U

#pragma pack(push, 4)

// Clock the setup selected
typedef struct {
	uint32_t Hz;			// SYSCLK frequency
	uint32_t SrcHz;			// Frequency of the source
	uint32_t Src;			// SYSTEM_SRC_xxx
	uint32_t M;				// PLL input divider, 1 to SYSTEM_PLLM_MAX
	uint32_t N;				// PLL multiplier
	uint32_t R;				// PLL output divider, 1 to SYSTEM_PLLR_MAX
	bool bPll;				// SYSCLK comes from PLL1R
} Stm32waClock_t;

#pragma pack(pop)

extern void (* const __Vectors[])(void);

// Calibrated delay-loop iterations per second, defined in ResetEntry.c
extern uint32_t SystemMicroSecLoopCnt;
// nsDelay loops per ns, 16 fraction bits: 1000000 loops per second
uint32_t SystemnsDelayFactor = 65UL;

uint32_t SystemCoreClock = SYSTEM_HSI_FREQ;

const uint8_t AHBPrescTable[8] = {0U, 0U, 0U, 0U, 1U, 2U, 3U, 4U};
const uint8_t APBPrescTable[8] = {0U, 0U, 0U, 0U, 1U, 2U, 3U, 4U};
const uint8_t AHB5PrescTable[8] = {1U, 1U, 1U, 1U, 2U, 3U, 4U, 6U};

/* Overload in the application firmware to describe the board oscillators.
 * HSE32 is used for the core clock when the type is crystal or external
 * oscillator and the frequency is 32 MHz. The LSE is started by the first
 * request for the low frequency clock.
 */
__WEAK McuOsc_t g_McuOsc = {
	{OSC_TYPE_RC, SYSTEM_HSI_FREQ, 20, 0},
	{OSC_TYPE_RC, 32000, 20, 0},
	false,
	0,
	0
};

static uint32_t s_Sw = SYSTEM_SW_HSI;			// SW field of the clock in use
static Stm32waClock_t s_Clk = { SYSTEM_HSI_FREQ, SYSTEM_HSI_FREQ, SYSTEM_SRC_HSI, 1, 1, 1, false };	// Clock in use, also what Stop restores
static bool s_bRange1;							// Voltage scaling range 1
static uint32_t s_Ppre[3];						// APB1, APB2 and APB7 prescaler fields of the performance mode
static uint32_t s_HfUsers;
static uint32_t s_LfUsers;
static uint32_t s_LfStartUs;
static bool s_bLfStarting;
static bool s_bLfStarted;						// The low frequency oscillator was started by Enable
static SYSTEM_POWER_MODE s_PowerMode = SYSTEM_POWER_MODE_PERFORMANCE;

static uint32_t Stm32waSysClk(uint32_t Cfgr)
{
	uint32_t hse = SYSTEM_HSE_FREQ >> ((RCC->CR & RCC_CR_HSEPRE) >> RCC_CR_HSEPRE_Pos);
	uint32_t pll;
	uint32_t divr;
	uint32_t src;
	uint32_t m;
	uint32_t n;
	uint32_t r;
	uint32_t frac = 0;

	switch ((Cfgr & RCC_CFGR1_SWS) >> RCC_CFGR1_SWS_Pos)
	{
		case SYSTEM_SW_HSI:
			return SYSTEM_HSI_FREQ;
		case SYSTEM_SW_HSE:
			return hse;
		case SYSTEM_SW_PLL:
			break;
		default:
			return 0;
	}
	pll = RCC->PLL1CFGR;
	// RCC gives no frequency for individual steps during the PLL1R switch.
	if (pll & RCC_PLL1CFGR_PLL1RCLKPRE)
	{
		return 0;
	}
	switch (pll & RCC_PLL1CFGR_PLL1SRC)
	{
		case RCC_PLL1CFGR_PLL1SRC_1:
			src = SYSTEM_HSI_FREQ;
			break;
		case RCC_PLL1CFGR_PLL1SRC_1 | RCC_PLL1CFGR_PLL1SRC_0:
			src = hse;
			break;
		default:
			return 0;
	}
	divr = RCC->PLL1DIVR;
	m = ((pll & RCC_PLL1CFGR_PLL1M) >> RCC_PLL1CFGR_PLL1M_Pos) + 1U;
	n = ((divr & RCC_PLL1DIVR_PLL1N) >> RCC_PLL1DIVR_PLL1N_Pos) + 1U;
	r = ((divr & RCC_PLL1DIVR_PLL1R) >> RCC_PLL1DIVR_PLL1R_Pos) + 1U;
	if (pll & RCC_PLL1CFGR_PLL1FRACEN)
	{
		frac = (RCC->PLL1FRACR & RCC_PLL1FRACR_PLL1FRACN) >> RCC_PLL1FRACR_PLL1FRACN_Pos;
	}

	return (uint64_t)src * (8192U * n + frac) / (8192U * m * r);
}

uint32_t SystemCoreClockGet(void)
{
	return Stm32waSysClk(RCC->CFGR1) >> AHBPrescTable[(RCC->CFGR2 & RCC_CFGR2_HPRE) >> RCC_CFGR2_HPRE_Pos];
}

// HCLK
uint32_t SystemHFClockGet(void)
{
	return SystemCoreClockGet();
}

void SystemCoreClockUpdate(void)
{
	SystemCoreClock = SystemCoreClockGet();
#if defined(STM32WBA65xx)
	// STM32WBA65 CoreClockTest measurements, in loops per second.
	SystemMicroSecLoopCnt = UsDelayFactor(CalcDelayFactor(SystemCoreClock,
		50000000UL, 8330445UL, 100000000UL, 16659882UL));
	SystemnsDelayFactor = NsDelayFactor(CalcDelayFactor(SystemCoreClock,
		50000000UL, 16662598UL, 100000000UL, 33325196UL));
#else
	(void)ArmDelayClockSetDivisors(SystemCoreClock,
		11000000UL, ((uint64_t)SYSTEM_NSDELAY_CORE_FACTOR * 1000000UL));
#endif
}

// Wait until the bits of Mask are set, or clear. Bounded: a source that does
// not start must not stop the MCU.
static bool Stm32waWait(volatile uint32_t *pReg, uint32_t Mask, bool bSet)
{
	for (uint32_t n = 0; n < SYSTEM_CLOCK_POLLS; n++)
	{
		if (((*pReg & Mask) != 0U) == bSet)
		{
			return true;
		}
	}

	return false;
}

// Wait until the clock Sw is the system clock
static bool Stm32waSwsWait(uint32_t Sw)
{
	for (uint32_t n = 0; n < SYSTEM_CLOCK_POLLS; n++)
	{
		if (((RCC->CFGR1 & RCC_CFGR1_SWS_Msk) >> RCC_CFGR1_SWS_Pos) == Sw)
		{
			return true;
		}
	}

	return false;
}

// Flash wait states of HCLK. Voltage scaling range 1, as the ST LL utils: 0 up
// to 32 MHz, 1 up to 64, 2 up to 96, 3 up to 100. Range 2: 0 up to 8 MHz, 1
// up to 16.
static uint32_t Stm32waLatencyIn(uint32_t HclkHz, bool bRange1)
{
	uint32_t ws = 0;

	if (bRange1 == false)
	{
		return HclkHz > 8000000UL ? 1U : 0U;
	}
	while (HclkHz > 32000000UL * (ws + 1U) && ws < SYSTEM_WS_MAX)
	{
		ws++;
	}

	return ws;
}

static uint32_t Stm32waLatency(uint32_t HclkHz)
{
	return Stm32waLatencyIn(HclkHz, s_bRange1);
}

static bool Stm32waFlashLatency(uint32_t Ws)
{
	uint32_t val = Ws << FLASH_ACR_LATENCY_Pos;

	FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | val | FLASH_ACR_PRFTEN;

	for (uint32_t n = 0; n < SYSTEM_CLOCK_POLLS; n++)
	{
		if ((FLASH->ACR & FLASH_ACR_LATENCY) == val)
		{
			return true;
		}
	}

	return false;
}

// HPRE5 value for PLL1R as system clock at HclkHz: the smallest AHB5 divider
// that keeps HCLK5 within its limit for the voltage scaling range. Values 0 to
// 3 do not divide, 4 to 7 divide by 2, 3, 4 and 6 (AHB5PrescTable).
static uint32_t Stm32waAhb5PllPresc(uint32_t SysHz)
{
	uint32_t limit = SysHz > SYSTEM_RANGE1_ABOVE ? SYSTEM_HCLK5_MAX_RANGE1 : SYSTEM_HCLK5_MAX_RANGE2;
	uint32_t presc = 0;

	while (presc < 7U && SysHz > limit * AHB5PrescTable[presc])
	{
		presc = presc < 4U ? 4U : presc + 1U;
	}

	return presc << RCC_CFGR4_HPRE5_Pos;
}

// At the same frequency the crystal or external clock of the board is more
// accurate than the HSI16, without the PLL takes less power, then the lower
// VCO and input divider.
static bool Stm32waClockPrefer(const Stm32waClock_t *pA, const Stm32waClock_t *pB)
{
	uint64_t vcoA;
	uint64_t vcoB;

	if ((pA->Src == SYSTEM_SRC_HSE) != (pB->Src == SYSTEM_SRC_HSE))
	{
		return pA->Src == SYSTEM_SRC_HSE;
	}
	if (pA->bPll != pB->bPll)
	{
		return pA->bPll == false;
	}
	vcoA = (uint64_t)pA->SrcHz * pA->N / pA->M;
	vcoB = (uint64_t)pB->SrcHz * pB->N / pB->M;
	if (vcoA != vcoB)
	{
		return vcoA < vcoB;
	}

	return pA->M < pB->M;
}

static void Stm32waClockConsider(Stm32waClock_t *pBest, Stm32waClock_t *pLow,
								 const Stm32waClock_t *pCand, uint32_t Target)
{
	if (pCand->Hz > SYSTEM_CORE_CLOCK_MAX)
	{
		return;
	}
	if (pLow->Hz == 0U || pCand->Hz < pLow->Hz ||
		(pCand->Hz == pLow->Hz && Stm32waClockPrefer(pCand, pLow)))
	{
		*pLow = *pCand;
	}
	if (pCand->Hz <= Target && (pCand->Hz > pBest->Hz ||
		(pCand->Hz == pBest->Hz && Stm32waClockPrefer(pCand, pBest))))
	{
		*pBest = *pCand;
	}
}

// The source direct, then through PLL1R: for each input divider and output
// divider the largest multiplier that keeps the clock at or below Target and
// the VCO in its range. The slowest PLL clock is also a candidate, for a
// Target below all of them.
static void Stm32waClockSource(Stm32waClock_t *pBest, Stm32waClock_t *pLow, uint32_t Src,
							   uint32_t SrcHz, uint32_t Target)
{
	Stm32waClock_t cand = { SrcHz, SrcHz, Src, 1, 1, 1, false };

	Stm32waClockConsider(pBest, pLow, &cand, Target);
	cand.bPll = true;
	for (uint32_t m = 1; m <= SYSTEM_PLLM_MAX; m++)
	{
		uint64_t nmin;
		uint64_t nmax;
		uint32_t rmin;
		uint32_t rmax;

		if (SrcHz < m * SYSTEM_PLLIN_MIN || SrcHz > m * SYSTEM_PLLIN_MAX)
		{
			continue;
		}
		nmin = ((uint64_t)SYSTEM_VCO_MIN * m + SrcHz - 1U) / SrcHz;
		nmax = (uint64_t)SYSTEM_VCO_MAX * m / SrcHz;
		if (nmin < SYSTEM_PLLN_MIN)
		{
			nmin = SYSTEM_PLLN_MIN;
		}
		if (nmax > SYSTEM_PLLN_MAX)
		{
			nmax = SYSTEM_PLLN_MAX;
		}
		if (nmin > nmax)
		{
			continue;
		}
		cand.M = m;

		// The slowest clock of this input divider
		cand.N = (uint32_t)nmin;
		cand.R = SYSTEM_PLLR_MAX;
		cand.Hz = (uint32_t)((uint64_t)SrcHz * nmin / ((uint64_t)m * SYSTEM_PLLR_MAX));
		Stm32waClockConsider(pBest, pLow, &cand, Target);

		// Output dividers that put the VCO of Target in its range
		rmin = (SYSTEM_VCO_MIN + Target - 1U) / Target;
		rmax = SYSTEM_VCO_MAX / Target;
		if (rmax > SYSTEM_PLLR_MAX)
		{
			rmax = SYSTEM_PLLR_MAX;
		}
		for (uint32_t r = rmin; r <= rmax; r++)
		{
			uint64_t n = (uint64_t)Target * m * r / SrcHz;

			if (n < nmin)
			{
				n = nmin;
			}
			if (n > nmax)
			{
				n = nmax;
			}
			cand.N = (uint32_t)n;
			cand.R = r;
			cand.Hz = (uint32_t)((uint64_t)SrcHz * n / ((uint64_t)m * r));
			Stm32waClockConsider(pBest, pLow, &cand, Target);
		}
	}
}

// The fastest clock at or below Target, the slowest one when Target is below
// all of them. The HSE when bHse, the HSI16 otherwise.
static bool Stm32waClockPlan(bool bHse, uint32_t Target, Stm32waClock_t *pPlan)
{
	Stm32waClock_t best = { 0, 0, 0, 1, 1, 1, false };
	Stm32waClock_t low = best;

	if (bHse)
	{
		Stm32waClockSource(&best, &low, SYSTEM_SRC_HSE, SYSTEM_HSE_FREQ, Target);
	}
	else
	{
		Stm32waClockSource(&best, &low, SYSTEM_SRC_HSI, SYSTEM_HSI_FREQ, Target);
	}
	*pPlan = best.Hz != 0U ? best : low;

	return pPlan->Hz != 0U;
}

static void Stm32waHseOff(void)
{
	RCC->CR &= ~(RCC_CR_HSEON | RCC_CR_HSEPRE);
	(void)Stm32waWait(&RCC->CR, RCC_CR_HSERDY, false);
}

// Voltage scaling range 1 above 16 MHz, range 2 below
static bool Stm32waRange(bool bRange1)
{
	if (bRange1)
	{
		PWR->VOSR |= PWR_VOSR_VOS;
	}
	else
	{
		PWR->VOSR &= ~PWR_VOSR_VOS;
	}

	return Stm32waWait(&PWR->VOSR, PWR_VOSR_VOSRDY, true) &&
		   Stm32waWait(&PWR->SVMSR, PWR_SVMSR_ACTVOSRDY, true);
}

static void Stm32waShortDelay(uint32_t Cnt)
{
	while (Cnt-- > 0)
	{
		__NOP();
	}
}

// Select the system clock Sw. PLL1R goes through its two step divider: select
// the 2 step mode, enable the divider with the 2 extra pulses of the ST HAL
// for early silicon, then switch, release the divider and wait for it.
static bool Stm32waSwitch(uint32_t Sw)
{
	if (Sw == SYSTEM_SW_PLL)
	{
		RCC->PLL1CFGR &= ~RCC_PLL1CFGR_PLL1RCLKPRESTEP;
		RCC->PLL1CFGR |= RCC_PLL1CFGR_PLL1RCLKPRE;
		RCC->PLL1CFGR &= ~RCC_PLL1CFGR_PLL1RCLKPRE;
		RCC->PLL1CFGR |= RCC_PLL1CFGR_PLL1RCLKPRE;
		RCC->PLL1CFGR &= ~RCC_PLL1CFGR_PLL1RCLKPRE;
		RCC->PLL1CFGR |= RCC_PLL1CFGR_PLL1RCLKPRE;
	}
	RCC->CFGR1 = (RCC->CFGR1 & ~RCC_CFGR1_SW) | Sw;
	if (Stm32waSwsWait(Sw) == false)
	{
		return false;
	}
	if (Sw == SYSTEM_SW_PLL)
	{
		RCC->PLL1CFGR &= ~RCC_PLL1CFGR_PLL1RCLKPRE;
		(void)Stm32waWait(&RCC->PLL1CFGR, RCC_PLL1CFGR_PLL1RCLKPRERDY, true);
		Stm32waShortDelay(100);
	}

	return true;
}

// Start the clock of the plan. The core ends on the HSI16 when it fails.
static bool Stm32waClockStart(const Stm32waClock_t *pClk)
{
	uint32_t sw = SYSTEM_SW_HSI;
	bool bRange1 = pClk->Hz > SYSTEM_RANGE1_ABOVE;

	// Also handle entry from a bootloader or an earlier call: the HSI16 on and
	// selected, PLL1 and the HSE off, no divider. The wait states cover the
	// clock running now and the HSI16 in the range of now and in the range to
	// come, as the range changes while the HSI16 runs.
	uint32_t run = s_Clk.Hz > SYSTEM_HSI_FREQ ? s_Clk.Hz : SYSTEM_HSI_FREQ;
	uint32_t next = pClk->Hz > SYSTEM_HSI_FREQ ? pClk->Hz : SYSTEM_HSI_FREQ;
	uint32_t ws = Stm32waLatencyIn(run, s_bRange1);

	if (Stm32waLatencyIn(next, bRange1) > ws)
	{
		ws = Stm32waLatencyIn(next, bRange1);
	}
	if (Stm32waFlashLatency(ws) == false)
	{
		return false;
	}
	RCC->CR |= RCC_CR_HSION;
	if (Stm32waWait(&RCC->CR, RCC_CR_HSIRDY, true) == false)
	{
		return false;
	}
	RCC->CFGR1 &= ~RCC_CFGR1_SW;
	if (Stm32waSwsWait(SYSTEM_SW_HSI) == false)
	{
		return false;
	}
	RCC->CR &= ~RCC_CR_PLL1ON;
	if (Stm32waWait(&RCC->CR, RCC_CR_PLL1RDY, false) == false)
	{
		return false;
	}
	RCC->CFGR2 &= ~(RCC_CFGR2_HPRE | RCC_CFGR2_PPRE1 | RCC_CFGR2_PPRE2);
	RCC->CFGR3 &= ~RCC_CFGR3_PPRE7;
	Stm32waHseOff();

	if (pClk->Src == SYSTEM_SRC_HSE)
	{
		RCC->CR |= RCC_CR_HSEON;
		if (Stm32waWait(&RCC->CR, RCC_CR_HSERDY, true) == false)
		{
			Stm32waHseOff();

			return false;
		}
		sw = SYSTEM_SW_HSE;
	}
	if (Stm32waRange(bRange1) == false)
	{
		return false;
	}
	s_bRange1 = bRange1;
	// The HSI16 runs until the switch: the wait states cover it as well
	if (Stm32waFlashLatency(Stm32waLatency(pClk->Hz > SYSTEM_HSI_FREQ ? pClk->Hz : SYSTEM_HSI_FREQ)) == false)
	{
		return false;
	}
	if (pClk->bPll)
	{
		uint32_t rge = (pClk->SrcHz / pClk->M) > SYSTEM_PLLIN_RANGE0_MAX ?
					   (RCC_PLL1CFGR_PLL1RGE_1 | RCC_PLL1CFGR_PLL1RGE_0) : 0U;
		uint32_t src = pClk->Src == SYSTEM_SRC_HSE ?
					   (RCC_PLL1CFGR_PLL1SRC_1 | RCC_PLL1CFGR_PLL1SRC_0) : RCC_PLL1CFGR_PLL1SRC_1;

		RCC->PLL1CFGR = src | rge | ((pClk->M - 1U) << RCC_PLL1CFGR_PLL1M_Pos) | RCC_PLL1CFGR_PLL1REN;
		RCC->PLL1DIVR = ((pClk->N - 1U) << RCC_PLL1DIVR_PLL1N_Pos) | (1UL << RCC_PLL1DIVR_PLL1P_Pos) |
						(1UL << RCC_PLL1DIVR_PLL1Q_Pos) | ((pClk->R - 1U) << RCC_PLL1DIVR_PLL1R_Pos);
		RCC->CR |= RCC_CR_PLL1ON;
		if (Stm32waWait(&RCC->CR, RCC_CR_PLL1RDY, true) == false)
		{
			RCC->CR &= ~RCC_CR_PLL1ON;
			Stm32waHseOff();

			return false;
		}
		// HCLK5 follows SYSCLK through HPRE5 once PLL1R is the system clock, and
		// shall not exceed its limit (ST HAL HAL_RCC_ClockConfig). The reset
		// value does not divide, so set it before the switch.
		RCC->CFGR4 = (RCC->CFGR4 & ~RCC_CFGR4_HPRE5) | Stm32waAhb5PllPresc(pClk->Hz);
		sw = SYSTEM_SW_PLL;
	}
	if (Stm32waSwitch(sw) == false)
	{
		return false;
	}
	s_Sw = sw;
	s_Clk = *pClk;
	if (pClk->Hz < SYSTEM_HSI_FREQ)
	{
		// Slower than the HSI16: fewer wait states. A refusal leaves more, safe.
		(void)Stm32waFlashLatency(Stm32waLatency(pClk->Hz));
	}

	return true;
}

/* Core clock setup, run by ResetEntry before main.
 *
 * The clock is the fastest at or below g_McuOsc.CoreFreq (the fastest the MCU
 * gives, 100 MHz, when it is 0), or the slowest one when CoreFreq is below all
 * of them: PLL1R from HSE32 when g_McuOsc.CoreOsc is a 32 MHz crystal or
 * oscillator and it starts, otherwise from HSI16. The sequence is the ST HAL
 * one (HAL_RCC_OscConfig, HAL_RCC_ClockConfig): voltage scaling range and the
 * flash wait states first, then PLL1, the switch through the PLL1R two step
 * divider, and the divider released. HCLK, PCLK1, PCLK2 and PCLK7 are not
 * divided. HCLK5, the radio bus clock, is divided within its limit. If the
 * clock does not start the core stays on HSI16.
 */
void SystemInit(void)
{
	Stm32waClock_t clk;
	uint32_t target = g_McuOsc.CoreFreq;
	bool bHse = g_McuOsc.CoreOsc.Type != OSC_TYPE_RC && g_McuOsc.CoreOsc.Freq == SYSTEM_HSE_FREQ;
	bool ok = false;

#if (__FPU_PRESENT == 1) && (__FPU_USED == 1)
	/* The library is built for the FPU (hard float ABI). Enable CP10 and CP11
	   before any floating point instruction runs. */
	SCB->CPACR |= ((3UL << 20U) | (3UL << 22U));
#endif
	SCB->VTOR = (uint32_t)__Vectors;
	__DSB();
	__ISB();

	RCC->AHB4ENR |= RCC_AHB4ENR_PWREN;
	(void)RCC->AHB4ENR;

	// Match CubeWBA's MX_ICACHE_Init: retain the cache RAM and use the
	// direct-mapped mode. Flash prefetch alone does not cache host/LL code.
	// Preserve a cache already enabled by a boot loader; changing its mode
	// while running is unsafe.
	PWR->CR2 &= ~PWR_CR2_ICRAMPDS;
	if ((ICACHE->CR & ICACHE_CR_EN) == 0U)
	{
		ICACHE->CR &= ~ICACHE_CR_WAYSEL;
		ICACHE->CR |= ICACHE_CR_EN;
		__DSB();
		__ISB();
	}

	if (target == 0U || target > SYSTEM_CORE_CLOCK_MAX)
	{
		target = SYSTEM_CORE_CLOCK_MAX;
	}
	if (bHse && Stm32waClockPlan(true, target, &clk))
	{
		ok = Stm32waClockStart(&clk);
	}
	if (ok == false)
	{
		if (g_McuOsc.CoreOsc.Type != OSC_TYPE_RC)
		{
			// No usable oscillator: record it, the core runs from the internal one
			g_McuOsc.CoreOsc.Type = OSC_TYPE_RC;
			g_McuOsc.CoreOsc.Freq = SYSTEM_HSI_FREQ;
		}
		if (Stm32waClockPlan(false, target, &clk))
		{
			ok = Stm32waClockStart(&clk);
		}
	}
	if (ok == false)
	{
		// The HSI16 is the clock of the reset. When the switch to it does not
		// happen the clock of before stays in use and is the one reported.
		RCC->CR |= RCC_CR_HSION;
		(void)Stm32waWait(&RCC->CR, RCC_CR_HSIRDY, true);
		RCC->CFGR1 &= ~RCC_CFGR1_SW;
		if (Stm32waSwsWait(SYSTEM_SW_HSI))
		{
			s_Sw = SYSTEM_SW_HSI;
			s_Clk = (Stm32waClock_t){ SYSTEM_HSI_FREQ, SYSTEM_HSI_FREQ, SYSTEM_SRC_HSI, 1, 1, 1, false };
		}
		clk = s_Clk;
	}
	s_PowerMode = SYSTEM_POWER_MODE_PERFORMANCE;
	s_Ppre[0] = 0;
	s_Ppre[1] = 0;
	s_Ppre[2] = 0;
	SystemCoreClockUpdate();
}

/* Peripheral clock frequency in Hz, HCLK1 divided by the APB prescaler.
 * Idx : 0 PCLK1 (APB1), 1 PCLK2 (APB2), 2 PCLK7 (APB7). 0 for another Idx.
 */
uint32_t SystemPeriphClockGet(int Idx)
{
	uint32_t ppre;

	switch (Idx)
	{
		case 0:
			ppre = (RCC->CFGR2 & RCC_CFGR2_PPRE1_Msk) >> RCC_CFGR2_PPRE1_Pos;
			break;
		case 1:
			ppre = (RCC->CFGR2 & RCC_CFGR2_PPRE2_Msk) >> RCC_CFGR2_PPRE2_Pos;
			break;
		case 2:
			ppre = (RCC->CFGR3 & RCC_CFGR3_PPRE7_Msk) >> RCC_CFGR3_PPRE7_Pos;
			break;
		default:
			return 0;
	}

	return SystemCoreClockGet() >> APBPrescTable[ppre];
}

// The prescaler of the low power mode keeps the APB frequency when the AHB
// divides by two
static uint32_t Stm32waPpreLow(uint32_t Field)
{
	return Field > 4U ? Field - 1U : 0U;
}

static void Stm32waPpreWrite(int Idx, uint32_t Field)
{
	switch (Idx)
	{
		case 0:
			RCC->CFGR2 = (RCC->CFGR2 & ~RCC_CFGR2_PPRE1_Msk) | (Field << RCC_CFGR2_PPRE1_Pos);
			break;
		case 1:
			RCC->CFGR2 = (RCC->CFGR2 & ~RCC_CFGR2_PPRE2_Msk) | (Field << RCC_CFGR2_PPRE2_Pos);
			break;
		default:
			RCC->CFGR3 = (RCC->CFGR3 & ~RCC_CFGR3_PPRE7_Msk) | (Field << RCC_CFGR3_PPRE7_Pos);
			break;
	}
}

// Each APB clock is shared by the peripherals on that bus.
uint32_t SystemPeriphClockSet(int Idx, uint32_t Freq)
{
	(void)Freq;

	return SystemPeriphClockGet(Idx);
}

// SystemInit started the clock of the CPU: HF has nothing to start or stop
bool SystemHighFreqClockEnable(void)
{
	uint32_t state = __get_PRIMASK();
	bool ready;

	__disable_irq();
	ready = s_HfUsers != UINT32_MAX;
	if (ready)
	{
		s_HfUsers++;
	}
	__set_PRIMASK(state);

	return ready;
}

void SystemHighFreqClockDisable(void)
{
	uint32_t state = __get_PRIMASK();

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
	// SystemInit starts the oscillator, Enable never waits for it
	return 0U;
}

// The LSI1, or the LSE with its system output for a crystal or an external
// clock, as g_McuOsc.LowPwrOsc
static bool Stm32waLfRunning(void)
{
	if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC)
	{
		return (RCC->BDCR1 & RCC_BDCR1_LSI1RDY) != 0U;
	}

	return (RCC->BDCR1 & (RCC_BDCR1_LSERDY | RCC_BDCR1_LSESYSRDY)) == (RCC_BDCR1_LSERDY | RCC_BDCR1_LSESYSRDY);
}

// LSEBYP changes only while the LSE is off: the oscillator first, then the bypass
static void Stm32waLseOff(void)
{
	RCC->BDCR1 &= ~(RCC_BDCR1_LSESYSEN | RCC_BDCR1_LSEON);
	(void)Stm32waWait(&RCC->BDCR1, RCC_BDCR1_LSERDY | RCC_BDCR1_LSESYSRDY, false);
	RCC->BDCR1 &= ~RCC_BDCR1_LSEBYP;
}

// Start the oscillator and wait for it, the wait in us
static bool Stm32waLfStart(uint32_t *pWaitUs)
{
	uint32_t us = 0;
	bool bRc = g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC;

	RCC->AHB4ENR |= RCC_AHB4ENR_PWREN;
	(void)RCC->AHB4ENR;
	PWR->DBPR |= PWR_DBPR_DBP;
	(void)PWR->DBPR;
	if (bRc)
	{
		// The divider changes only while the LSI1 is off
		if ((RCC->BDCR1 & RCC_BDCR1_LSI1ON) == 0U)
		{
			RCC->BDCR1 &= ~RCC_BDCR1_LSI1PREDIV;
		}
		RCC->BDCR1 |= RCC_BDCR1_LSI1ON;
	}
	else
	{
		if ((RCC->BDCR1 & RCC_BDCR1_LSEON) == 0U)
		{
			// The drive level of the Cube WBA crystal start up, and the bypass
			// of an external clock
			RCC->BDCR1 = (RCC->BDCR1 & ~RCC_BDCR1_LSEDRV) | RCC_BDCR1_LSEDRV_0;
			if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_TCXO)
			{
				RCC->BDCR1 |= RCC_BDCR1_LSEBYP;
			}
			else
			{
				RCC->BDCR1 &= ~RCC_BDCR1_LSEBYP;
			}
		}
		RCC->BDCR1 |= RCC_BDCR1_LSEON | RCC_BDCR1_LSESYSEN;
	}
	while (Stm32waLfRunning() == false)
	{
		if (us >= SYSTEM_LF_START_MAX_US)
		{
			if (bRc)
			{
				RCC->BDCR1 &= ~RCC_BDCR1_LSI1ON;
			}
			else
			{
				Stm32waLseOff();
			}

			return false;
		}
		usDelay(SYSTEM_LF_POLL_US);
		us += SYSTEM_LF_POLL_US;
	}
	*pWaitUs = us;

	return true;
}

// The RTC or the radio sleep timer counts on the oscillator
static bool Stm32waLfInUse(void)
{
	uint32_t rtc = (RCC->BDCR1 & RCC_BDCR1_RTCSEL_Msk) >> RCC_BDCR1_RTCSEL_Pos;
	uint32_t radio = (RCC->BDCR1 & RCC_BDCR1_RADIOSTSEL_Msk) >> RCC_BDCR1_RADIOSTSEL_Pos;
	uint32_t sel = g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC ? 2U : 1U;

	return rtc == sel || radio == sel;
}

bool SystemLowFreqClockEnable(void)
{
	uint32_t state = __get_PRIMASK();
	uint32_t us = 0;
	bool ready = true;

	__disable_irq();
	if (s_bLfStarting || s_LfUsers == UINT32_MAX)
	{
		__set_PRIMASK(state);
		return false;
	}
	if (s_LfUsers == 0U && Stm32waLfRunning() == false)
	{
		// Only the cold start waits with the caller's interrupt mask restored.
		s_bLfStarting = true;
		__set_PRIMASK(state);
		ready = Stm32waLfStart(&us);
		__disable_irq();
		s_bLfStarting = false;
		s_bLfStarted = ready;
	}
	if (ready)
	{
		s_LfStartUs = us;
		s_LfUsers++;
	}
	__set_PRIMASK(state);

	return ready;
}

void SystemLowFreqClockDisable(void)
{
	uint32_t state = __get_PRIMASK();

	__disable_irq();
	if (s_LfUsers != 0U)
	{
		s_LfUsers--;
		if (s_LfUsers == 0U)
		{
			// An oscillator running before the first Enable, or counted on by
			// the RTC or the radio, is not stopped
			if (s_bLfStarted && Stm32waLfInUse() == false)
			{
				if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC)
				{
					RCC->BDCR1 &= ~RCC_BDCR1_LSI1ON;
				}
				else
				{
					Stm32waLseOff();
				}
			}
			s_bLfStarted = false;
		}
	}
	__set_PRIMASK(state);
}

bool SystemLowFreqClockCalibrate(void)
{
	return false;
}

uint32_t SystemLowFreqClockStartTime(void)
{
	return s_LfStartUs;
}

// The AHB divider of the running mode. The APB prescalers follow, so the APB
// frequency stays when the prescaler can.
static bool Stm32waRunningMode(SYSTEM_POWER_MODE Mode)
{
	uint32_t sysclk = Stm32waSysClk(RCC->CFGR1);
	uint32_t cfgr2 = RCC->CFGR2;
	uint32_t cfgr3 = RCC->CFGR3;
	bool bLow = s_PowerMode == SYSTEM_POWER_MODE_LOW_POWER;
	uint32_t p[3];

	for (int i = 0; i < 3; i++)
	{
		p[i] = bLow ? Stm32waPpreLow(s_Ppre[i]) : s_Ppre[i];
	}

	// The dividers were changed by other code
	if ((cfgr2 & RCC_CFGR2_HPRE_Msk) != (bLow ? RCC_CFGR2_HPRE_2 : 0U) ||
		((cfgr2 & RCC_CFGR2_PPRE1_Msk) >> RCC_CFGR2_PPRE1_Pos) != p[0] ||
		((cfgr2 & RCC_CFGR2_PPRE2_Msk) >> RCC_CFGR2_PPRE2_Pos) != p[1] ||
		((cfgr3 & RCC_CFGR3_PPRE7_Msk) >> RCC_CFGR3_PPRE7_Pos) != p[2])
	{
		return false;
	}
	if (Mode == SYSTEM_POWER_MODE_LOW_POWER)
	{
		RCC->CFGR2 = (cfgr2 & ~(RCC_CFGR2_HPRE_Msk | RCC_CFGR2_PPRE1_Msk | RCC_CFGR2_PPRE2_Msk)) |
					 RCC_CFGR2_HPRE_2 | (Stm32waPpreLow(s_Ppre[0]) << RCC_CFGR2_PPRE1_Pos) |
					 (Stm32waPpreLow(s_Ppre[1]) << RCC_CFGR2_PPRE2_Pos);
		Stm32waPpreWrite(2, Stm32waPpreLow(s_Ppre[2]));
		(void)Stm32waFlashLatency(Stm32waLatency(sysclk >> 1));
	}
	else
	{
		(void)Stm32waFlashLatency(Stm32waLatency(sysclk));
		RCC->CFGR2 = (cfgr2 & ~(RCC_CFGR2_HPRE_Msk | RCC_CFGR2_PPRE1_Msk | RCC_CFGR2_PPRE2_Msk)) |
					 (s_Ppre[0] << RCC_CFGR2_PPRE1_Pos) | (s_Ppre[1] << RCC_CFGR2_PPRE2_Pos);
		Stm32waPpreWrite(2, s_Ppre[2]);
	}
	__DSB();
	__ISB();
	s_PowerMode = Mode;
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
	result = Mode == s_PowerMode || Stm32waRunningMode(Mode);
	__set_PRIMASK(state);

	return result;
}

SYSTEM_POWER_MODE SystemPowerModeGet(void)
{
	return s_PowerMode;
}

// Stop mode leaves the HSI16 as the system clock: the HSE, the source of
// PLL1 and PLL1 are started again, and the clock of before is selected.
static void Stm32waClockRestore(uint32_t Cr)
{
	bool ok = true;

	if (((RCC->CFGR1 & RCC_CFGR1_SWS_Msk) >> RCC_CFGR1_SWS_Pos) == s_Sw)
	{
		return;
	}
	if ((Cr & RCC_CR_HSEON) != 0U)
	{
		RCC->CR |= RCC_CR_HSEON;
		ok = Stm32waWait(&RCC->CR, RCC_CR_HSERDY, true);
	}
	if (ok && (Cr & RCC_CR_PLL1ON) != 0U)
	{
		RCC->CR |= RCC_CR_PLL1ON;
		ok = Stm32waWait(&RCC->CR, RCC_CR_PLL1RDY, true);
	}
	if (ok)
	{
		ok = Stm32waSwitch(s_Sw);
	}
	if (ok == false)
	{
		// The source did not come back: the core runs on the HSI16
		s_Sw = SYSTEM_SW_HSI;
	}
}

// Stop 1. The wake sources are the interrupts the application enabled through
// the drivers: a pin of the pin driver, the RTC.
void SystemSleep(void)
{
	uint32_t state;
	uint32_t currentHz;
	uint32_t scr;
	uint32_t cr;
	uint32_t cr1;

	if (__get_IPSR() != 0U)
	{
		return;
	}

	// Maskable wake interrupts stay pending until WFI has completed
	state = __get_PRIMASK();
	__disable_irq();
	currentHz = SystemHFClockGet();
	RCC->AHB4ENR |= RCC_AHB4ENR_PWREN;
	(void)RCC->AHB4ENR;
	cr1 = PWR->CR1;
	PWR->CR1 = (cr1 & ~PWR_CR1_LPMS_Msk) | PWR_CR1_LPMS_0;
	PWR->SR = PWR_SR_CSSF;
	cr = RCC->CR;

	// The core wakes up on the HSI16 at the wait states of the clock before:
	// they cover the HSI16 too
	(void)Stm32waFlashLatency(Stm32waLatency(SYSTEM_HSI_FREQ > currentHz ? SYSTEM_HSI_FREQ : currentHz));
	scr = SCB->SCR;
	// Stop returns to this caller: never inherit SLEEPONEXIT
	SCB->SCR = (scr | SCB_SCR_SLEEPDEEP_Msk) & ~SCB_SCR_SLEEPONEXIT_Msk;
	__DSB();
	__WFI();
	__ISB();
	SCB->SCR = scr;
	PWR->CR1 = cr1;
	Stm32waClockRestore(cr);
	SystemCoreClockUpdate();
	(void)Stm32waFlashLatency(Stm32waLatency(SystemCoreClock));
	__set_PRIMASK(state);
}
