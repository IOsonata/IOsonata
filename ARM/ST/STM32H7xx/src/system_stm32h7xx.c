/**-------------------------------------------------------------------------
@file	system_stm32h7xx.c

@brief	Implementation of CMSIS SystemInit for STM32H7xx Device Series

SystemInit sets the clock once from g_McuOsc. The sources are the HSI (64 MHz),
the CSI (4 MHz) and the HSE crystal or external clock, direct or through PLL1.
The CPU runs at g_McuOsc.CoreFreq, the fastest the part supports (400 MHz in
voltage scale 1) when it is 0, or the fastest frequency at or below it, or the
slowest one when it is below all. HCLK (AXI and the AHBs) is at most 200 MHz and
the APBs run at half of HCLK. SystemCoreClock is the CPU clock, SystemD2Clock
is HCLK.

The high and low frequency clock requests are counted. SystemSleep enters Stop:
the HSE, the CSI and PLL1 are restored before it returns. The low power mode
divides the CPU clock by two, and with it HCLK.

@author	Hoang Nguyen Hoan
@date	Dec. 1, 2026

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

#include "stm32h7xx.h"
#include "coredev/system_core_clock.h"
#include "idelay.h"
#include "system_core_clock_calibration.h"

#define SYSTEM_CORE_CLOCK				400000000UL		// Voltage scale 1
#define SYSTEM_HCLK_MAX					200000000UL		// AXI and AHB clock in voltage scale 1
#define SYSTEM_APB_MAX					100000000UL
#define SYSTEM_NSDELAY_CORE_FACTOR		(3UL)			// Cycles of an nsDelay loop

#define SYSTEM_HSI_FREQ					64000000UL
#define SYSTEM_CSI_FREQ					4000000UL
#define SYSTEM_HSE_MIN					4000000UL
#define SYSTEM_HSE_MAX					48000000UL

#define SYSTEM_PLLIN_MIN				1000000UL
#define SYSTEM_PLLIN_MAX				16000000UL
#define SYSTEM_PLLM_MAX					63U
#define SYSTEM_PLLN_MIN					4U
#define SYSTEM_PLLN_MAX					512U
#define SYSTEM_PLLP_MAX					128U			// Even values only
#define SYSTEM_VCO_WIDE_MIN				192000000UL
#define SYSTEM_VCO_WIDE_MAX				836000000UL
#define SYSTEM_VCO_MED_MIN				150000000UL
#define SYSTEM_VCO_MED_MAX				420000000UL

#define SYSTEM_WS_MAX					4U				// Wait states up to 225 MHz
#define SYSTEM_WS_STEP					45000000UL		// Hz per wait state, the slowest voltage scale
#define SYSTEM_CLOCK_POLLS				2000000UL		// Bound of a wait for an oscillator or the PLL
#define SYSTEM_LF_POLL_US				10U
#define SYSTEM_LF_START_MAX_US			4000000UL

// Source of the core clock
#define SYSTEM_SRC_HSI					0U
#define SYSTEM_SRC_CSI					1U
#define SYSTEM_SRC_HSE					2U

#pragma pack(push, 4)

// Clock the setup selected
typedef struct {
	uint32_t Hz;			// SYSCLK frequency
	uint32_t SrcHz;			// Frequency of the source
	uint32_t Src;			// SYSTEM_SRC_xxx
	uint32_t M;				// PLL input divider, 1 to SYSTEM_PLLM_MAX
	uint32_t N;				// PLL multiplier
	uint32_t P;				// PLL output divider, even 2 to 128
	bool bPll;				// SYSCLK comes from PLL1
	bool bMedium;			// PLL1 VCO in the medium range
} Stm32h7Clock_t;

#pragma pack(pop)

// Overload this variable in application firmware to change oscillator
__WEAK McuOsc_t g_McuOsc = {
	{ OSC_TYPE_RC, SYSTEM_HSI_FREQ, 10000, 0 },
	{ OSC_TYPE_XTAL, 32768, 20, 0 },
	false,
	0,
	0
};

// Keep these names for compatibility with STM code
const uint8_t D1CorePrescTable[16] = {
	0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 6, 7, 8, 9
};

extern void (* const __Vectors[])(void);
// Calibrated delay-loop iterations per second, defined in ResetEntry.c
extern uint32_t SystemMicroSecLoopCnt;
// nsDelay loops per ns, 16 fraction bits: 1000000 loops per second
uint32_t SystemnsDelayFactor = 65UL;

uint32_t SystemCoreClock = SYSTEM_HSI_FREQ;		// CPU clock
uint32_t SystemD2Clock = SYSTEM_HSI_FREQ;		// HCLK, the AXI and AHB clock

static uint32_t s_MainHz = SYSTEM_HSI_FREQ;		// SYSCLK, before the CPU divider
static uint32_t s_Sw = RCC_CFGR_SW_HSI;			// SW field of the clock in use
static Stm32h7Clock_t s_Clk;					// Clock in use, also what Stop restores
static uint32_t s_Ppre[4];						// APB prescaler fields of the performance mode
static uint32_t s_HfUsers;
static uint32_t s_LfUsers;
static uint32_t s_LfStartUs;
static bool s_bLfStarted;						// The low frequency oscillator was started by Enable
static SYSTEM_POWER_MODE s_PowerMode = SYSTEM_POWER_MODE_PERFORMANCE;

uint32_t SystemCoreClockGet(void)
{
	return SystemCoreClock;
}

// HCLK
uint32_t SystemHFClockGet(void)
{
	return SystemD2Clock;
}

// SYSCLK is stored by the clock setup, only the dividers are read
void SystemCoreClockUpdate(void)
{
	SystemCoreClock = s_MainHz >> D1CorePrescTable[(RCC->D1CFGR & RCC_D1CFGR_D1CPRE) >> RCC_D1CFGR_D1CPRE_Pos];
	SystemD2Clock = SystemCoreClock >> D1CorePrescTable[(RCC->D1CFGR & RCC_D1CFGR_HPRE) >> RCC_D1CFGR_HPRE_Pos];
	(void)ArmDelayClockSetDivisors(SystemCoreClock,
		11000000UL, ((uint64_t)SYSTEM_NSDELAY_CORE_FACTOR * 1000000UL));
}

// Wait until the bits of Mask are set, or clear. Bounded: a source that does
// not start must not stop the MCU.
static bool Stm32h7Wait(volatile uint32_t *pReg, uint32_t Mask, bool bSet)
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
static bool Stm32h7SwsWait(uint32_t Sw)
{
	for (uint32_t n = 0; n < SYSTEM_CLOCK_POLLS; n++)
	{
		if (((RCC->CFGR & RCC_CFGR_SWS_Msk) >> RCC_CFGR_SWS_Pos) == Sw)
		{
			return true;
		}
	}

	return false;
}

// Wait states of HCLK. The step is the one of the slowest voltage scale, so
// the count is at least the one the reference manual gives for scale 1.
static uint32_t Stm32h7Latency(uint32_t HclkHz)
{
	uint32_t ws = (HclkHz + SYSTEM_WS_STEP - 1U) / SYSTEM_WS_STEP;

	ws = ws == 0U ? 0U : ws - 1U;

	return ws > SYSTEM_WS_MAX ? SYSTEM_WS_MAX : ws;
}

// The wait states follow HCLK. Going down, the divider is set first and the
// latency after. Going up, the latency first. The programming delay field
// follows the frequency range.
static bool Stm32h7FlashLatency(uint32_t HclkHz)
{
	uint32_t ws = Stm32h7Latency(HclkHz);
	uint32_t wr = HclkHz <= 70000000UL ? 0U : (HclkHz <= 140000000UL ? 1U : 2U);

	FLASH->ACR = (FLASH->ACR & ~(FLASH_ACR_LATENCY_Msk | FLASH_ACR_WRHIGHFREQ_Msk)) | ws |
				 (wr << FLASH_ACR_WRHIGHFREQ_Pos);

	for (uint32_t n = 0; n < SYSTEM_CLOCK_POLLS; n++)
	{
		if ((FLASH->ACR & FLASH_ACR_LATENCY_Msk) == ws)
		{
			return true;
		}
	}

	return false;
}

// At the same frequency the crystal or external clock of the board is more
// accurate than the internal ones, then the clock without the PLL takes less
// power.
static bool Stm32h7ClockPrefer(const Stm32h7Clock_t *pA, const Stm32h7Clock_t *pB)
{
	if ((pA->Src == SYSTEM_SRC_HSE) != (pB->Src == SYSTEM_SRC_HSE))
	{
		return pA->Src == SYSTEM_SRC_HSE;
	}
	if (pA->bPll != pB->bPll)
	{
		return pA->bPll == false;
	}

	// The HSI is more accurate than the CSI
	return pA->Src < pB->Src;
}

static void Stm32h7ClockConsider(Stm32h7Clock_t *pBest, Stm32h7Clock_t *pLow,
								 const Stm32h7Clock_t *pCand, uint32_t Target)
{
	if (pCand->Hz > SYSTEM_CORE_CLOCK)
	{
		return;
	}
	if (pLow->Hz == 0U || pCand->Hz < pLow->Hz ||
		(pCand->Hz == pLow->Hz && Stm32h7ClockPrefer(pCand, pLow)))
	{
		*pLow = *pCand;
	}
	if (pCand->Hz <= Target && (pCand->Hz > pBest->Hz ||
		(pCand->Hz == pBest->Hz && Stm32h7ClockPrefer(pCand, pBest))))
	{
		*pBest = *pCand;
	}
}

// The source direct, then through PLL1: for each input divider and output
// divider the largest multiplier that keeps the clock at or below Target and
// the VCO in one of its two ranges
static void Stm32h7ClockSource(Stm32h7Clock_t *pBest, Stm32h7Clock_t *pLow, uint32_t Src,
							   uint32_t SrcHz, uint32_t Target)
{
	Stm32h7Clock_t cand = { SrcHz, SrcHz, Src, 1, 1, 2, false, false };

	Stm32h7ClockConsider(pBest, pLow, &cand, Target);
	cand.bPll = true;
	for (uint32_t m = 1; m <= SYSTEM_PLLM_MAX; m++)
	{
		if (SrcHz < m * SYSTEM_PLLIN_MIN || SrcHz > m * SYSTEM_PLLIN_MAX)
		{
			continue;
		}
		cand.M = m;
		for (uint32_t p = 2; p <= SYSTEM_PLLP_MAX; p += 2U)
		{
			uint64_t n = (uint64_t)Target * m * p / SrcHz;
			uint64_t nmax = (uint64_t)SYSTEM_VCO_WIDE_MAX * m / SrcHz;
			uint64_t nmin = ((uint64_t)SYSTEM_VCO_MED_MIN * m + SrcHz - 1U) / SrcHz;

			if (nmax > SYSTEM_PLLN_MAX)
			{
				nmax = SYSTEM_PLLN_MAX;
			}
			if (nmin < SYSTEM_PLLN_MIN)
			{
				nmin = SYSTEM_PLLN_MIN;
			}
			// Below the smallest multiplier the candidate is still a way to
			// find the slowest clock
			if (n < nmin)
			{
				n = nmin;
			}
			if (n > nmax)
			{
				n = nmax;
			}
			if (n < nmin)
			{
				continue;
			}
			uint64_t vco = (uint64_t)SrcHz * n / m;

			cand.N = (uint32_t)n;
			cand.P = p;
			cand.bMedium = vco < SYSTEM_VCO_WIDE_MIN;
			cand.Hz = (uint32_t)(vco / p);
			Stm32h7ClockConsider(pBest, pLow, &cand, Target);
		}
	}
}

// The fastest clock at or below Target, the slowest one when Target is below
// all of them. The HSE when bHse, the HSI and the CSI otherwise.
static bool Stm32h7ClockPlan(bool bHse, uint32_t SrcHz, uint32_t Target, Stm32h7Clock_t *pPlan)
{
	Stm32h7Clock_t best = { 0, 0, 0, 1, 1, 2, false, false };
	Stm32h7Clock_t low = best;

	if (bHse)
	{
		Stm32h7ClockSource(&best, &low, SYSTEM_SRC_HSE, SrcHz, Target);
	}
	else
	{
		Stm32h7ClockSource(&best, &low, SYSTEM_SRC_HSI, SYSTEM_HSI_FREQ, Target);
		Stm32h7ClockSource(&best, &low, SYSTEM_SRC_CSI, SYSTEM_CSI_FREQ, Target);
	}
	*pPlan = best.Hz != 0U ? best : low;

	return pPlan->Hz != 0U;
}

// HSEBYP changes only while the HSE is off: the oscillator first, then the bypass
static void Stm32h7HseOff(void)
{
	RCC->CR &= ~(RCC_CR_CSSHSEON | RCC_CR_HSEON);
	(void)Stm32h7Wait(&RCC->CR, RCC_CR_HSERDY, false);
	RCC->CR &= ~RCC_CR_HSEBYP;
}

// HCLK divider field of a SYSCLK, at most 200 MHz on the AXI and the AHBs
static uint32_t Stm32h7Hpre(uint32_t SysHz)
{
	return SysHz > SYSTEM_HCLK_MAX ? RCC_D1CFGR_HPRE_DIV2 : RCC_D1CFGR_HPRE_DIV1;
}

// Select the system clock
static bool Stm32h7Switch(uint32_t Sw)
{
	RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | Sw;

	return Stm32h7SwsWait(Sw);
}

// The oscillators the clock does not use stop, unless a kernel needs them
static void Stm32h7OscTrim(const Stm32h7Clock_t *pClk)
{
	if (pClk->Src != SYSTEM_SRC_CSI && (RCC->CR & RCC_CR_CSIKERON) == 0U)
	{
		RCC->CR &= ~RCC_CR_CSION;
	}
	if (pClk->Src != SYSTEM_SRC_HSI && (RCC->CR & RCC_CR_HSIKERON) == 0U)
	{
		RCC->CR &= ~RCC_CR_HSION;
	}
}

// Start the clock of the plan. The core ends on the HSI when it fails.
static bool Stm32h7ClockStart(const Stm32h7Clock_t *pClk, bool bBypass)
{
	uint32_t sw = RCC_CFGR_SW_HSI;
	uint32_t rge;
	uint32_t in;

	// Also handle entry from a bootloader without a peripheral reset, or from
	// an earlier call: the HSI at 64 MHz on and selected before PLL1 and the
	// HSE are changed
	RCC->CR = (RCC->CR & ~RCC_CR_HSIDIV_Msk) | RCC_CR_HSION | RCC_CR_HSIDIV_1;
	if (Stm32h7Wait(&RCC->CR, RCC_CR_HSIRDY, true) == false ||
		Stm32h7Wait(&RCC->CR, RCC_CR_HSIDIVF, true) == false ||
		Stm32h7Switch(RCC_CFGR_SW_HSI) == false)
	{
		return false;
	}
	RCC->CR &= ~RCC_CR_PLL1ON;
	(void)Stm32h7Wait(&RCC->CR, RCC_CR_PLL1RDY, false);
	Stm32h7HseOff();
	RCC->CIER = 0;

	// Voltage scale 1 and the wait states for the fastest clock, then the
	// dividers of the clock: HCLK at most 200 MHz, the APBs at half of it
	PWR->D3CR = (PWR->D3CR & ~PWR_D3CR_VOS_Msk) | PWR_D3CR_VOS;
	if (Stm32h7Wait(&PWR->D3CR, PWR_D3CR_VOSRDY, true) == false ||
		Stm32h7FlashLatency(SYSTEM_HCLK_MAX) == false)
	{
		return false;
	}
	RCC->D1CFGR = Stm32h7Hpre(pClk->Hz) | RCC_D1CFGR_D1CPRE_DIV1 | RCC_D1CFGR_D1PPRE_DIV2;
	RCC->D2CFGR = RCC_D2CFGR_D2PPRE1_DIV2 | RCC_D2CFGR_D2PPRE2_DIV2;
	RCC->D3CFGR = RCC_D3CFGR_D3PPRE_DIV2;
	RCC->CFGR &= ~RCC_CFGR_TIMPRE;

	switch (pClk->Src)
	{
		case SYSTEM_SRC_CSI:
			RCC->CR |= RCC_CR_CSION;
			if (Stm32h7Wait(&RCC->CR, RCC_CR_CSIRDY, true) == false)
			{
				return false;
			}
			sw = RCC_CFGR_SW_CSI;
			break;
		case SYSTEM_SRC_HSE:
			if (bBypass)
			{
				RCC->CR |= RCC_CR_HSEBYP;
			}
			RCC->CR |= RCC_CR_HSEON;
			if (Stm32h7Wait(&RCC->CR, RCC_CR_HSERDY, true) == false)
			{
				Stm32h7HseOff();

				return false;
			}
			sw = RCC_CFGR_SW_HSE;
			break;
		default:
			break;
	}
	if (pClk->bPll)
	{
		in = pClk->SrcHz / pClk->M;
		rge = in <= 2000000UL ? RCC_PLLCFGR_PLL1RGE_0 : (in <= 4000000UL ? RCC_PLLCFGR_PLL1RGE_1 :
			  (in <= 8000000UL ? RCC_PLLCFGR_PLL1RGE_2 : RCC_PLLCFGR_PLL1RGE_3));
		RCC->PLLCKSELR = (RCC->PLLCKSELR & ~(RCC_PLLCKSELR_PLLSRC_Msk | RCC_PLLCKSELR_DIVM1_Msk)) |
			(pClk->Src == SYSTEM_SRC_HSE ? RCC_PLLCKSELR_PLLSRC_HSE :
			 (pClk->Src == SYSTEM_SRC_CSI ? RCC_PLLCKSELR_PLLSRC_CSI : RCC_PLLCKSELR_PLLSRC_HSI)) |
			(pClk->M << RCC_PLLCKSELR_DIVM1_Pos);
		RCC->PLL1DIVR = ((pClk->N - 1U) << RCC_PLL1DIVR_N1_Pos) | ((pClk->P - 1U) << RCC_PLL1DIVR_P1_Pos) |
			(1U << RCC_PLL1DIVR_Q1_Pos) | (1U << RCC_PLL1DIVR_R1_Pos);
		RCC->PLL1FRACR = 0;
		RCC->PLLCFGR = (RCC->PLLCFGR & ~(RCC_PLLCFGR_PLL1RGE_Msk | RCC_PLLCFGR_PLL1VCOSEL_Msk |
			RCC_PLLCFGR_PLL1FRACEN_Msk | RCC_PLLCFGR_DIVQ1EN_Msk | RCC_PLLCFGR_DIVR1EN_Msk)) |
			rge | (pClk->bMedium ? RCC_PLLCFGR_PLL1VCOSEL : 0U) | RCC_PLLCFGR_DIVP1EN;
		RCC->CR |= RCC_CR_PLL1ON;
		if (Stm32h7Wait(&RCC->CR, RCC_CR_PLL1RDY, true) == false)
		{
			RCC->CR &= ~RCC_CR_PLL1ON;
			Stm32h7HseOff();

			return false;
		}
		sw = RCC_CFGR_SW_PLL1;
	}
	if (Stm32h7Switch(sw) == false)
	{
		return false;
	}
	s_Sw = sw;
	s_Clk = *pClk;
	Stm32h7OscTrim(pClk);

	return Stm32h7FlashLatency(pClk->Hz >> D1CorePrescTable[Stm32h7Hpre(pClk->Hz) >> RCC_D1CFGR_HPRE_Pos]);
}

void SystemInit(void)
{
	Stm32h7Clock_t clk;
	uint32_t target = g_McuOsc.CoreFreq;
	uint32_t src = g_McuOsc.CoreOsc.Freq;
	bool bHse = g_McuOsc.CoreOsc.Type != OSC_TYPE_RC && src >= SYSTEM_HSE_MIN && src <= SYSTEM_HSE_MAX;
	bool ok = false;

#if (__FPU_PRESENT == 1) && (__FPU_USED == 1)
	SCB->CPACR |= (3UL << 20) | (3UL << 22);
	__DSB();
	__ISB();
#endif
	SCB->VTOR = (uint32_t)__Vectors;
	// CMSIS invalidates I-cache before enabling it and supplies DSB/ISB.
	// USB ISR and stack execute from flash, not ITCM.
	SCB_EnableICache();

	// Select the H753 internal LDO while supply configuration is unlocked.
	// NUCLEO-H753ZI supplies VCAP through this regulator.
	if (PWR->CR3 & PWR_CR3_SCUEN)
	{
		PWR->CR3 = (PWR->CR3 & ~(PWR_CR3_SCUEN | PWR_CR3_BYPASS)) | PWR_CR3_LDOEN;
	}
	if (target == 0U || target > SYSTEM_CORE_CLOCK)
	{
		target = SYSTEM_CORE_CLOCK;
	}
	if (Stm32h7Wait(&PWR->CSR1, PWR_CSR1_ACTVOSRDY, true))
	{
		if (bHse && Stm32h7ClockPlan(true, src, target, &clk))
		{
			ok = Stm32h7ClockStart(&clk, g_McuOsc.CoreOsc.Type == OSC_TYPE_TCXO);
		}
		// A crystal that does not start leaves the internal clock
		if (ok == false && Stm32h7ClockPlan(false, SYSTEM_HSI_FREQ, target, &clk))
		{
			ok = Stm32h7ClockStart(&clk, false);
		}
	}
	if (ok == false)
	{
		// The HSI is the clock of the reset, 64 MHz or divided as left
		uint32_t div = (RCC->CR & RCC_CR_HSIDIV_Msk) >> RCC_CR_HSIDIV_Pos;

		RCC->CR |= RCC_CR_HSION;
		(void)Stm32h7Wait(&RCC->CR, RCC_CR_HSIRDY, true);
		(void)Stm32h7Switch(RCC_CFGR_SW_HSI);
		s_Sw = RCC_CFGR_SW_HSI;
		clk = (Stm32h7Clock_t){ SYSTEM_HSI_FREQ >> div, SYSTEM_HSI_FREQ >> div, SYSTEM_SRC_HSI, 1, 1, 2, false, false };
		s_Clk = clk;
		RCC->D1CFGR = Stm32h7Hpre(clk.Hz) | RCC_D1CFGR_D1CPRE_DIV1 | RCC_D1CFGR_D1PPRE_DIV2;
		RCC->D2CFGR = RCC_D2CFGR_D2PPRE1_DIV2 | RCC_D2CFGR_D2PPRE2_DIV2;
		RCC->D3CFGR = RCC_D3CFGR_D3PPRE_DIV2;
		(void)Stm32h7FlashLatency(clk.Hz);
	}
	s_MainHz = clk.Hz;

	// The APBs at half of HCLK
	s_PowerMode = SYSTEM_POWER_MODE_PERFORMANCE;
	for (int i = 0; i < 4; i++)
	{
		s_Ppre[i] = 4U;
	}
	SystemCoreClockUpdate();
}

// APB prescaler register and field position of an APB: 0 APB1, 1 APB2 (D2),
// 2 APB3 (D1), 3 APB4 (D3)
static volatile uint32_t *Stm32h7PrescReg(int Idx, uint32_t *pPos)
{
	switch (Idx)
	{
		case 0:
			*pPos = RCC_D2CFGR_D2PPRE1_Pos;
			return &RCC->D2CFGR;
		case 1:
			*pPos = RCC_D2CFGR_D2PPRE2_Pos;
			return &RCC->D2CFGR;
		case 2:
			*pPos = RCC_D1CFGR_D1PPRE_Pos;
			return &RCC->D1CFGR;
		case 3:
			*pPos = RCC_D3CFGR_D3PPRE_Pos;
			return &RCC->D3CFGR;
		default:
			return 0;
	}
}

uint32_t SystemPeriphClockGet(int Idx)
{
	uint32_t pos;
	volatile uint32_t *reg = Stm32h7PrescReg(Idx, &pos);
	uint32_t pre;

	if (reg == 0)
	{
		return 0;
	}
	pre = (*reg >> pos) & 7U;

	return (pre & 4U) != 0U ? SystemD2Clock >> ((pre & 3U) + 1U) : SystemD2Clock;
}

// The APB prescaler field of the performance mode, of the divider nearest to
// Freq, 1 to 16, with an APB clock of at most 100 MHz
static uint32_t Stm32h7PpreField(uint32_t Freq)
{
	uint32_t hclk = s_MainHz >> D1CorePrescTable[(RCC->D1CFGR & RCC_D1CFGR_D1CPRE) >> RCC_D1CFGR_D1CPRE_Pos];
	uint32_t best = 4U;
	uint32_t error = UINT32_MAX;

	// The clock of the divider is HCLK of the performance mode
	hclk >>= D1CorePrescTable[(RCC->D1CFGR & RCC_D1CFGR_HPRE) >> RCC_D1CFGR_HPRE_Pos];
	if (s_PowerMode == SYSTEM_POWER_MODE_LOW_POWER)
	{
		hclk <<= 1;
	}
	for (uint32_t shift = 0; shift <= 4U; shift++)
	{
		uint32_t rate = hclk >> shift;
		uint32_t diff = rate > Freq ? rate - Freq : Freq - rate;

		if (rate <= SYSTEM_APB_MAX && diff < error)
		{
			best = shift;
			error = diff;
		}
	}

	return best == 0U ? 0U : best + 3U;
}

// The prescaler of the low power mode keeps the APB frequency when the CPU
// clock and HCLK divide by two
static uint32_t Stm32h7PpreLow(uint32_t Field)
{
	return Field > 4U ? Field - 1U : 0U;
}

// Frequency in effect of the APB clock, the divider nearest to Freq
uint32_t SystemPeriphClockSet(int Idx, uint32_t Freq)
{
	uint32_t pos;
	volatile uint32_t *reg = Stm32h7PrescReg(Idx, &pos);
	uint32_t field;
	uint32_t state;

	if (reg == 0)
	{
		return 0;
	}
	state = __get_PRIMASK();
	__disable_irq();
	field = Stm32h7PpreField(Freq);
	s_Ppre[Idx] = field;
	if (s_PowerMode == SYSTEM_POWER_MODE_LOW_POWER)
	{
		field = Stm32h7PpreLow(field);
	}
	*reg = (*reg & ~(7UL << pos)) | (field << pos);
	__set_PRIMASK(state);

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

// The LSI, or the LSE for a crystal or an external clock, as g_McuOsc.LowPwrOsc
static bool Stm32h7LfRunning(void)
{
	if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC)
	{
		return (RCC->CSR & RCC_CSR_LSIRDY) != 0U;
	}

	return (RCC->BDCR & RCC_BDCR_LSERDY) != 0U;
}

// LSEBYP changes only while the LSE is off: the oscillator first, then the bypass
static void Stm32h7LseOff(void)
{
	RCC->BDCR &= ~RCC_BDCR_LSEON;
	(void)Stm32h7Wait(&RCC->BDCR, RCC_BDCR_LSERDY, false);
	RCC->BDCR &= ~RCC_BDCR_LSEBYP;
}

// Start the oscillator and wait for it, the wait in us
static bool Stm32h7LfStart(uint32_t *pWaitUs)
{
	uint32_t us = 0;
	bool bRc = g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC;

	if (bRc)
	{
		RCC->CSR |= RCC_CSR_LSION;
	}
	else
	{
		PWR->CR1 |= PWR_CR1_DBP;
		if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_TCXO)
		{
			RCC->BDCR |= RCC_BDCR_LSEBYP;
		}
		RCC->BDCR |= RCC_BDCR_LSEON;
	}
	while (Stm32h7LfRunning() == false)
	{
		if (us >= SYSTEM_LF_START_MAX_US)
		{
			if (bRc)
			{
				RCC->CSR &= ~RCC_CSR_LSION;
			}
			else
			{
				Stm32h7LseOff();
			}

			return false;
		}
		usDelay(SYSTEM_LF_POLL_US);
		us += SYSTEM_LF_POLL_US;
	}
	*pWaitUs = us;

	return true;
}

// The RTC counts on the oscillator
static bool Stm32h7LfInUse(void)
{
	uint32_t sel = (RCC->BDCR & RCC_BDCR_RTCSEL_Msk) >> RCC_BDCR_RTCSEL_Pos;

	if ((RCC->BDCR & RCC_BDCR_RTCEN) == 0U)
	{
		return false;
	}

	return g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC ? sel == 2U : sel == 1U;
}

bool SystemLowFreqClockEnable(void)
{
	uint32_t state;
	uint32_t us = 0;
	bool first = false;
	bool ready = true;

	state = __get_PRIMASK();
	__disable_irq();
	first = s_LfUsers == 0U && Stm32h7LfRunning() == false;
	__set_PRIMASK(state);
	if (first)
	{
		ready = Stm32h7LfStart(&us);
	}
	state = __get_PRIMASK();
	__disable_irq();
	if (ready && s_LfUsers != UINT32_MAX)
	{
		if (first)
		{
			s_bLfStarted = true;
		}
		// The wait belongs to this Enable. A request for a running clock takes zero.
		s_LfStartUs = us;
		s_LfUsers++;
	}
	else
	{
		ready = false;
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
			// the RTC, is not stopped
			if (s_bLfStarted && Stm32h7LfInUse() == false)
			{
				if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC)
				{
					RCC->CSR &= ~RCC_CSR_LSION;
				}
				else
				{
					Stm32h7LseOff();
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

// The CPU divider of the running mode, HCLK and the APB follow it. The APB
// prescalers drop a step so the APB frequency stays when the prescaler can.
static void Stm32h7ApbSet(bool bLow)
{
	for (int i = 0; i < 4; i++)
	{
		uint32_t pos;
		volatile uint32_t *reg = Stm32h7PrescReg(i, &pos);
		uint32_t f = bLow ? Stm32h7PpreLow(s_Ppre[i]) : s_Ppre[i];

		*reg = (*reg & ~(7UL << pos)) | (f << pos);
	}
}

static bool Stm32h7RunningMode(SYSTEM_POWER_MODE Mode)
{
	bool bLow = s_PowerMode == SYSTEM_POWER_MODE_LOW_POWER;
	uint32_t hpre = Stm32h7Hpre(s_MainHz);
	uint32_t cpre = bLow ? RCC_D1CFGR_D1CPRE_DIV2 : RCC_D1CFGR_D1CPRE_DIV1;
	uint32_t d1 = RCC->D1CFGR;

	// The dividers were changed by other code
	if ((d1 & (RCC_D1CFGR_D1CPRE_Msk | RCC_D1CFGR_HPRE_Msk)) != (cpre | hpre))
	{
		return false;
	}
	for (int i = 0; i < 4; i++)
	{
		uint32_t pos;
		volatile uint32_t *reg = Stm32h7PrescReg(i, &pos);

		if (((*reg >> pos) & 7U) != (bLow ? Stm32h7PpreLow(s_Ppre[i]) : s_Ppre[i]))
		{
			return false;
		}
	}
	if (Mode == SYSTEM_POWER_MODE_LOW_POWER)
	{
		RCC->D1CFGR = (d1 & ~RCC_D1CFGR_D1CPRE_Msk) | RCC_D1CFGR_D1CPRE_DIV2;
		Stm32h7ApbSet(true);
		__DSB();
		__ISB();
		s_PowerMode = Mode;
		SystemCoreClockUpdate();
		(void)Stm32h7FlashLatency(SystemD2Clock);
	}
	else
	{
		// The wait states for the faster HCLK, the APB prescalers for it, then
		// the divider: the APB clock never exceeds its limit
		s_PowerMode = Mode;
		SystemCoreClockUpdate();
		(void)Stm32h7FlashLatency(s_MainHz >> D1CorePrescTable[hpre >> RCC_D1CFGR_HPRE_Pos]);
		Stm32h7ApbSet(false);
		RCC->D1CFGR = (RCC->D1CFGR & ~RCC_D1CFGR_D1CPRE_Msk) | RCC_D1CFGR_D1CPRE_DIV1;
		__DSB();
		__ISB();
		SystemCoreClockUpdate();
	}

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
	result = Mode == s_PowerMode || Stm32h7RunningMode(Mode);
	__set_PRIMASK(state);

	return result;
}

SYSTEM_POWER_MODE SystemPowerModeGet(void)
{
	return s_PowerMode;
}

// Stop mode leaves the HSI as the system clock: the HSE, the CSI, PLL1 and the
// clock of before are started again.
static void Stm32h7ClockRestore(uint32_t Cr)
{
	bool ok = true;

	if (((RCC->CFGR & RCC_CFGR_SWS_Msk) >> RCC_CFGR_SWS_Pos) == s_Sw)
	{
		return;
	}
	if ((Cr & RCC_CR_HSEON) != 0U)
	{
		RCC->CR |= RCC_CR_HSEON;
		ok = Stm32h7Wait(&RCC->CR, RCC_CR_HSERDY, true);
	}
	if (ok && (Cr & RCC_CR_CSION) != 0U)
	{
		RCC->CR |= RCC_CR_CSION;
		ok = Stm32h7Wait(&RCC->CR, RCC_CR_CSIRDY, true);
	}
	if (ok && (Cr & RCC_CR_PLL1ON) != 0U)
	{
		RCC->CR |= RCC_CR_PLL1ON;
		ok = Stm32h7Wait(&RCC->CR, RCC_CR_PLL1RDY, true);
	}
	if (ok)
	{
		ok = Stm32h7Switch(s_Sw);
	}
	if (ok)
	{
		// The wake up left the HSI on: it stops when it was off before
		if ((Cr & RCC_CR_HSION) == 0U && (RCC->CR & RCC_CR_HSIKERON) == 0U)
		{
			RCC->CR &= ~RCC_CR_HSION;
		}
	}
	else
	{
		// The source did not come back: the core runs on the HSI
		s_Sw = RCC_CFGR_SW_HSI;
		s_MainHz = SYSTEM_HSI_FREQ >> ((RCC->CR & RCC_CR_HSIDIV_Msk) >> RCC_CR_HSIDIV_Pos);
	}
}

// Stop with the domains in DStop, regulator in low power. The wake sources
// are the interrupts the application enabled through the drivers: a pin of
// the pin driver, the RTC.
void SystemSleep(void)
{
	uint32_t state;
	uint32_t scr;
	uint32_t cr;
	uint32_t cr1;
	uint32_t cpucr;
	uint32_t hclk;

	if (__get_IPSR() != 0U)
	{
		return;
	}

	// Maskable wake interrupts stay pending until WFI has completed
	state = __get_PRIMASK();
	__disable_irq();
	cr1 = PWR->CR1;
	cpucr = PWR->CPUCR;
	PWR->CR1 = cr1 | PWR_CR1_LPDS;
	PWR->CPUCR = (cpucr & ~(PWR_CPUCR_PDDS_D1 | PWR_CPUCR_PDDS_D2 | PWR_CPUCR_PDDS_D3)) | PWR_CPUCR_CSSF;
	// The HSI wakes the core up, the CSI is not the wake up clock
	RCC->CFGR &= ~(RCC_CFGR_STOPWUCK | RCC_CFGR_STOPKERWUCK);
	cr = RCC->CR;

	// The core wakes up on the HSI at the dividers in use: the wait states
	// cover it as well as the clock of before
	hclk = SYSTEM_HSI_FREQ >> (D1CorePrescTable[(RCC->D1CFGR & RCC_D1CFGR_D1CPRE) >> RCC_D1CFGR_D1CPRE_Pos] +
							   D1CorePrescTable[(RCC->D1CFGR & RCC_D1CFGR_HPRE) >> RCC_D1CFGR_HPRE_Pos]);
	(void)Stm32h7FlashLatency(hclk > SystemD2Clock ? hclk : SystemD2Clock);
	scr = SCB->SCR;
	// Stop returns to this caller: never inherit SLEEPONEXIT
	SCB->SCR = (scr | SCB_SCR_SLEEPDEEP_Msk) & ~SCB_SCR_SLEEPONEXIT_Msk;
	__DSB();
	__WFI();
	__ISB();
	SCB->SCR = scr;
	PWR->CR1 = cr1;
	PWR->CPUCR = cpucr | PWR_CPUCR_CSSF;
	// The voltage scale of the clock, ready before it is selected
	if ((PWR->D3CR & PWR_D3CR_VOS_Msk) != PWR_D3CR_VOS)
	{
		PWR->D3CR = (PWR->D3CR & ~PWR_D3CR_VOS_Msk) | PWR_D3CR_VOS;
	}
	(void)Stm32h7Wait(&PWR->D3CR, PWR_D3CR_VOSRDY, true);
	Stm32h7ClockRestore(cr);
	SystemCoreClockUpdate();
	(void)Stm32h7FlashLatency(SystemD2Clock);
	__set_PRIMASK(state);
}
