/**-------------------------------------------------------------------------
@file	system_stm32g4xx.c

@brief	Implementation of CMSIS SystemInit for STM32G4xx Device Series

SystemInit sets the clock once from g_McuOsc. The sources are the HSI16 and the
HSE crystal or external clock, direct or through the PLL. The CPU runs at
g_McuOsc.CoreFreq, the fastest the part supports (170 MHz) when it is 0, or the
fastest frequency at or below it, or the slowest one when it is below all. Above
150 MHz the regulator runs in range 1 boost mode. APB1 and APB2 run at half
of HCLK.

The high and low frequency clock requests are counted. SystemSleep enters Stop
1: the HSE, the PLL and the clock are restored before it returns. The low power
mode divides HCLK by two.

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

#include "stm32g4xx.h"
#include "coredev/system_core_clock.h"
#include "idelay.h"
#include "system_core_clock_calibration.h"

#define SYSTEM_CORE_CLOCK				170000000UL		// Range 1 boost mode
#define SYSTEM_NORMAL_CLOCK				150000000UL		// Range 1 normal mode
#define SYSTEM_BOOST_ABOVE				150000000UL		// HCLK needing boost mode
#define SYSTEM_STEP_ABOVE				80000000UL		// Switch with the AHB divider at 2 above
#define SYSTEM_NSDELAY_CORE_FACTOR		(3UL)			// Cycles of an nsDelay loop

#define SYSTEM_PLLIN_MIN				2660000UL
#define SYSTEM_PLLIN_MAX				16000000UL
#define SYSTEM_PLLN_MIN					8U
#define SYSTEM_PLLN_MAX					((RCC_PLLCFGR_PLLN_Msk >> RCC_PLLCFGR_PLLN_Pos))
#define SYSTEM_PLLM_MAX					((RCC_PLLCFGR_PLLM_Msk >> RCC_PLLCFGR_PLLM_Pos) + 1U)
#define SYSTEM_VCO_MIN					96000000UL
#define SYSTEM_VCO_MAX					344000000UL
#define SYSTEM_HSI_FREQ					16000000UL
#define SYSTEM_HSE_MIN					4000000UL
#define SYSTEM_HSE_MAX					48000000UL
#define SYSTEM_WS_MAX					4U				// Wait states at 170 MHz
#define SYSTEM_CLOCK_POLLS				1000000UL		// Bound of a wait for an oscillator or the PLL
#define SYSTEM_LF_POLL_US				10U
#define SYSTEM_LF_START_MAX_US			4000000UL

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
	uint32_t R;				// PLL output divider, 2, 4, 6 or 8
	bool bPll;				// SYSCLK comes from the PLL
} Stm32g4Clock_t;

#pragma pack(pop)

// Overload this variable in application firmware to change oscillator
__WEAK McuOsc_t g_McuOsc = {
	{OSC_TYPE_RC, SYSTEM_HSI_FREQ, 20, 0},
	{OSC_TYPE_XTAL, 32768, 20, 0},
	false,
	0,
	0
};

// Keep these names for compatibility with STM code
const uint8_t AHBPrescTable[16] = {
	0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 1U, 2U, 3U, 4U, 6U, 7U, 8U, 9U
};
const uint8_t APBPrescTable[8] = {
	0U, 0U, 0U, 0U, 1U, 2U, 3U, 4U
};

// Calibrated delay-loop iterations per second, defined in ResetEntry.c
extern uint32_t SystemMicroSecLoopCnt;
// nsDelay loops per ns, 16 fraction bits: 1000000 loops per second
uint32_t SystemnsDelayFactor = 65UL;

extern void (* const __Vectors[])(void);

uint32_t SystemCoreClock = SYSTEM_HSI_FREQ;

static uint32_t s_MainHz = SYSTEM_HSI_FREQ;		// SYSCLK, before the AHB divider
static uint32_t s_Sw = RCC_CFGR_SW_HSI;			// SW field of the clock in use
static Stm32g4Clock_t s_Clk;					// Clock in use, also what Stop restores
static uint32_t s_Ppre[2];						// APB1 and APB2 prescaler fields of the performance mode
static uint32_t s_HfUsers;
static uint32_t s_LfUsers;
static uint32_t s_LfStartUs;
static bool s_bLfStarted;						// The low frequency oscillator was started by Enable
static bool s_bBoost;							// Range 1 boost mode
static SYSTEM_POWER_MODE s_PowerMode = SYSTEM_POWER_MODE_PERFORMANCE;

uint32_t SystemCoreClockGet(void)
{
	return SystemCoreClock;
}

// HCLK, the clock of the ADC driver
uint32_t SystemHFClockGet(void)
{
	return SystemCoreClock;
}

// SYSCLK is stored by the clock setup, only the AHB divider is read
void SystemCoreClockUpdate(void)
{
	SystemCoreClock = s_MainHz >> AHBPrescTable[(RCC->CFGR & RCC_CFGR_HPRE_Msk) >> RCC_CFGR_HPRE_Pos];
#if defined(STM32G474xx)
	// NUCLEO-G474RE CoreClockTest measurements, in loops per second.
	SystemMicroSecLoopCnt = UsDelayFactor(CalcDelayFactor(SystemCoreClock,
		85000000UL, 10621430UL, 170000000UL, 21238968UL));
	SystemnsDelayFactor = NsDelayFactor(CalcDelayFactor(SystemCoreClock,
		85000000UL, 28320313UL, 170000000UL, 56610108UL));
#else
	(void)ArmDelayClockSetDivisors(SystemCoreClock,
		11000000UL, ((uint64_t)SYSTEM_NSDELAY_CORE_FACTOR * 1000000UL));
#endif
}

// Wait until the bits of Mask are set, or clear. Bounded: a source that does
// not start must not stop the MCU.
static bool Stm32g4Wait(volatile uint32_t *pReg, uint32_t Mask, bool bSet)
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
static bool Stm32g4SwsWait(uint32_t Sw)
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

// Wait states of HCLK in range 1, RM0440 table 9: 34 MHz per wait state in
// boost mode, 30 MHz in normal mode
static uint32_t Stm32g4Latency(uint32_t HclkHz)
{
	uint32_t step = s_bBoost ? 34000000UL : 30000000UL;
	uint32_t ws = (HclkHz + step - 1U) / step;

	ws = ws == 0U ? 0U : ws - 1U;

	return ws > SYSTEM_WS_MAX ? SYSTEM_WS_MAX : ws;
}

// The wait states follow HCLK. Going down, the divider is set first and the
// latency after. Going up, the latency first.
static bool Stm32g4FlashLatency(uint32_t Ws)
{
	FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY_Msk) | Ws | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

	for (uint32_t n = 0; n < SYSTEM_CLOCK_POLLS; n++)
	{
		if ((FLASH->ACR & FLASH_ACR_LATENCY_Msk) == Ws)
		{
			return true;
		}
	}

	return false;
}

// At the same frequency the crystal or external clock of the board is more
// accurate than the HSI16. Without the PLL takes less power.
static bool Stm32g4ClockPrefer(const Stm32g4Clock_t *pA, const Stm32g4Clock_t *pB)
{
	if ((pA->Src == SYSTEM_SRC_HSE) != (pB->Src == SYSTEM_SRC_HSE))
	{
		return pA->Src == SYSTEM_SRC_HSE;
	}

	return pA->bPll == false && pB->bPll;
}

static void Stm32g4ClockConsider(Stm32g4Clock_t *pBest, Stm32g4Clock_t *pLow,
								 const Stm32g4Clock_t *pCand, uint32_t Target)
{
	if (pCand->Hz > SYSTEM_CORE_CLOCK)
	{
		return;
	}
	if (pLow->Hz == 0U || pCand->Hz < pLow->Hz ||
		(pCand->Hz == pLow->Hz && Stm32g4ClockPrefer(pCand, pLow)))
	{
		*pLow = *pCand;
	}
	if (pCand->Hz <= Target && (pCand->Hz > pBest->Hz ||
		(pCand->Hz == pBest->Hz && Stm32g4ClockPrefer(pCand, pBest))))
	{
		*pBest = *pCand;
	}
}

// The source direct, then through the PLL: for each input divider and output
// divider the largest multiplier that keeps the clock at or below Target and
// the VCO in its range
static void Stm32g4ClockSource(Stm32g4Clock_t *pBest, Stm32g4Clock_t *pLow, uint32_t Src,
							   uint32_t SrcHz, uint32_t Target)
{
	Stm32g4Clock_t cand = { SrcHz, SrcHz, Src, 1, 1, 2, false };

	Stm32g4ClockConsider(pBest, pLow, &cand, Target);
	cand.bPll = true;
	for (uint32_t m = 1; m <= SYSTEM_PLLM_MAX; m++)
	{
		if (SrcHz < m * SYSTEM_PLLIN_MIN || SrcHz > m * SYSTEM_PLLIN_MAX)
		{
			continue;
		}
		cand.M = m;
		for (uint32_t r = 2; r <= 8U; r += 2U)
		{
			uint64_t n = (uint64_t)Target * m * r / SrcHz;
			uint64_t nvco = (uint64_t)SYSTEM_VCO_MAX * m / SrcHz;
			uint64_t nmin = ((uint64_t)SYSTEM_VCO_MIN * m + SrcHz - 1U) / SrcHz;

			// Below the smallest multiplier the candidate is still a way to
			// find the slowest clock
			if (nmin < SYSTEM_PLLN_MIN)
			{
				nmin = SYSTEM_PLLN_MIN;
			}
			if (n < nmin)
			{
				n = nmin;
			}
			if (n > SYSTEM_PLLN_MAX)
			{
				n = SYSTEM_PLLN_MAX;
			}
			if (n > nvco)
			{
				n = nvco;
			}
			if (n < nmin)
			{
				continue;
			}
			cand.N = (uint32_t)n;
			cand.R = r;
			cand.Hz = (uint32_t)((uint64_t)SrcHz * n / ((uint64_t)m * r));
			Stm32g4ClockConsider(pBest, pLow, &cand, Target);
		}
	}
}

// The fastest clock at or below Target, the slowest one when Target is below
// all of them. The HSE when bHse, the HSI16 otherwise.
static bool Stm32g4ClockPlan(bool bHse, uint32_t SrcHz, uint32_t Target, Stm32g4Clock_t *pPlan)
{
	Stm32g4Clock_t best = { 0, 0, 0, 1, 1, 2, false };
	Stm32g4Clock_t low = best;

	if (bHse)
	{
		Stm32g4ClockSource(&best, &low, SYSTEM_SRC_HSE, SrcHz, Target);
	}
	else
	{
		Stm32g4ClockSource(&best, &low, SYSTEM_SRC_HSI, SYSTEM_HSI_FREQ, Target);
	}
	*pPlan = best.Hz != 0U ? best : low;

	return pPlan->Hz != 0U;
}

// HSEBYP changes only while the HSE is off: the oscillator first, then the bypass
static void Stm32g4HseOff(void)
{
	RCC->CR &= ~(RCC_CR_CSSON | RCC_CR_HSEON);
	(void)Stm32g4Wait(&RCC->CR, RCC_CR_HSERDY, false);
	RCC->CR &= ~RCC_CR_HSEBYP;
}

// Range 1 boost mode, needed above 150 MHz. Normal mode below.
static bool Stm32g4Boost(bool bOn)
{
	uint32_t en = RCC->APB1ENR1 & RCC_APB1ENR1_PWREN;
	bool ok;

	RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
	(void)RCC->APB1ENR1;
	if (bOn)
	{
		PWR->CR5 &= ~PWR_CR5_R1MODE;
	}
	else
	{
		PWR->CR5 |= PWR_CR5_R1MODE;
	}
	ok = Stm32g4Wait(&PWR->SR2, PWR_SR2_VOSF, false);
	if (en == 0U)
	{
		RCC->APB1ENR1 &= ~RCC_APB1ENR1_PWREN;
	}
	s_bBoost = bOn;

	return ok;
}

// Select the system clock. Above 80 MHz the AHB divider is 2 for the first
// microsecond, then 1.
static bool Stm32g4Switch(uint32_t Sw, uint32_t HclkHz)
{
	bool bStep = HclkHz > SYSTEM_STEP_ABOVE;
	uint32_t hpre = RCC->CFGR & RCC_CFGR_HPRE_Msk;

	if (bStep && hpre == RCC_CFGR_HPRE_DIV1)
	{
		RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE_Msk) | RCC_CFGR_HPRE_DIV2;
	}
	RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | Sw;
	if (Stm32g4SwsWait(Sw) == false)
	{
		return false;
	}
	if (bStep && hpre == RCC_CFGR_HPRE_DIV1)
	{
		for (volatile uint32_t n = 0; n < 64U; n++)
		{
		}
		RCC->CFGR &= ~RCC_CFGR_HPRE_Msk;
	}

	return true;
}

// Start the clock of the plan. The core ends on the HSI16 when it fails.
static bool Stm32g4ClockStart(const Stm32g4Clock_t *pClk, bool bBypass)
{
	uint32_t sw = RCC_CFGR_SW_HSI;

	// Also handle entry from a bootloader without a peripheral reset, or from
	// an earlier call: the HSI16 on and selected before the PLL and the HSE
	// are changed, the wait states for the fastest clock. Leaving a PLL above
	// 80 MHz goes through HCLK divided by 2.
	RCC->CR |= RCC_CR_HSION;
	if (Stm32g4Wait(&RCC->CR, RCC_CR_HSIRDY, true) == false)
	{
		return false;
	}
	if (((RCC->CFGR & RCC_CFGR_SWS_Msk) >> RCC_CFGR_SWS_Pos) == RCC_CFGR_SW_PLL)
	{
		RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE_Msk) | RCC_CFGR_HPRE_DIV2;
	}
	RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_HSI;
	if (Stm32g4SwsWait(RCC_CFGR_SW_HSI) == false ||
		Stm32g4FlashLatency(SYSTEM_WS_MAX) == false)
	{
		return false;
	}
	RCC->CR &= ~RCC_CR_PLLON;
	(void)Stm32g4Wait(&RCC->CR, RCC_CR_PLLRDY, false);
	RCC->PLLCFGR &= ~RCC_PLLCFGR_PLLREN;
	Stm32g4HseOff();
	RCC->CFGR = RCC_CFGR_SW_HSI;
	RCC->CIER = 0;
	if (Stm32g4Boost(pClk->Hz > SYSTEM_BOOST_ABOVE) == false)
	{
		return false;
	}

	if (pClk->Src == SYSTEM_SRC_HSE)
	{
		if (bBypass)
		{
			RCC->CR |= RCC_CR_HSEBYP;
		}
		RCC->CR |= RCC_CR_HSEON;
		if (Stm32g4Wait(&RCC->CR, RCC_CR_HSERDY, true) == false)
		{
			Stm32g4HseOff();

			return false;
		}
		sw = RCC_CFGR_SW_HSE;
	}
	if (pClk->bPll)
	{
		RCC->PLLCFGR = (pClk->Src == SYSTEM_SRC_HSE ? RCC_PLLCFGR_PLLSRC_HSE : RCC_PLLCFGR_PLLSRC_HSI) |
					   ((pClk->M - 1U) << RCC_PLLCFGR_PLLM_Pos) | (pClk->N << RCC_PLLCFGR_PLLN_Pos) |
					   (((pClk->R >> 1) - 1U) << RCC_PLLCFGR_PLLR_Pos);
		RCC->CR |= RCC_CR_PLLON;
		if (Stm32g4Wait(&RCC->CR, RCC_CR_PLLRDY, true) == false)
		{
			RCC->CR &= ~RCC_CR_PLLON;
			Stm32g4HseOff();

			return false;
		}
		RCC->PLLCFGR |= RCC_PLLCFGR_PLLREN;
		sw = RCC_CFGR_SW_PLL;
	}
	if (Stm32g4Switch(sw, pClk->Hz) == false)
	{
		return false;
	}
	s_Sw = sw;
	s_Clk = *pClk;

	// The HSI16 stops when the clock does not use it and no kernel needs it
	if (pClk->Src != SYSTEM_SRC_HSI && (RCC->CR & RCC_CR_HSIKERON) == 0U)
	{
		RCC->CR &= ~RCC_CR_HSION;
	}

	return Stm32g4FlashLatency(Stm32g4Latency(pClk->Hz));
}

void SystemInit(void)
{
	Stm32g4Clock_t clk;
	uint32_t target = g_McuOsc.CoreFreq;
	uint32_t src = g_McuOsc.CoreOsc.Freq;
	bool bHse = g_McuOsc.CoreOsc.Type != OSC_TYPE_RC && src >= SYSTEM_HSE_MIN && src <= SYSTEM_HSE_MAX;
	bool ok = false;

#if (__FPU_PRESENT == 1) && (__FPU_USED == 1)
	// Enable CP10 and CP11 before any floating point instruction runs
	SCB->CPACR |= ((3UL << 20U) | (3UL << 22U));
#endif
	SCB->VTOR = (uint32_t)__Vectors;
	__DSB();
	__ISB();

	if (target == 0U || target > SYSTEM_CORE_CLOCK)
	{
		target = SYSTEM_CORE_CLOCK;
	}
	if (bHse && Stm32g4ClockPlan(true, src, target, &clk))
	{
		ok = Stm32g4ClockStart(&clk, g_McuOsc.CoreOsc.Type == OSC_TYPE_TCXO);
	}
	// A crystal that does not start leaves the internal clock
	if (ok == false && Stm32g4ClockPlan(false, SYSTEM_HSI_FREQ, target, &clk))
	{
		ok = Stm32g4ClockStart(&clk, false);
	}
	if (ok == false)
	{
		// The HSI16 is the clock of the reset
		RCC->CR |= RCC_CR_HSION;
		(void)Stm32g4Wait(&RCC->CR, RCC_CR_HSIRDY, true);
		RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_HSI;
		(void)Stm32g4SwsWait(RCC_CFGR_SW_HSI);
		s_Sw = RCC_CFGR_SW_HSI;
		clk = (Stm32g4Clock_t){ SYSTEM_HSI_FREQ, SYSTEM_HSI_FREQ, SYSTEM_SRC_HSI, 1, 1, 2, false };
		s_Clk = clk;
	}
	s_MainHz = clk.Hz;

	// APB1 and APB2 at half of HCLK
	s_PowerMode = SYSTEM_POWER_MODE_PERFORMANCE;
	s_Ppre[0] = RCC_CFGR_PPRE1_DIV2 >> RCC_CFGR_PPRE1_Pos;
	s_Ppre[1] = RCC_CFGR_PPRE2_DIV2 >> RCC_CFGR_PPRE2_Pos;
	RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE_Msk | RCC_CFGR_PPRE1_Msk | RCC_CFGR_PPRE2_Msk)) |
				RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV2;
	SystemCoreClockUpdate();
}

uint32_t SystemPeriphClockGet(int Idx)
{
	uint32_t f;

	if (Idx < 0 || Idx > 1)
	{
		return 0;
	}
	f = Idx == 0 ? (RCC->CFGR & RCC_CFGR_PPRE1_Msk) >> RCC_CFGR_PPRE1_Pos :
				   (RCC->CFGR & RCC_CFGR_PPRE2_Msk) >> RCC_CFGR_PPRE2_Pos;

	return (f & 4U) != 0U ? SystemCoreClock >> ((f & 3U) + 1U) : SystemCoreClock;
}

// The APB prescaler field of the performance mode, of the divider nearest to
// Freq, 1 to 16
static uint32_t Stm32g4PpreField(uint32_t Freq)
{
	uint32_t div = Freq == 0U ? 16U : (s_MainHz + (Freq >> 1)) / Freq;

	if (div < 2U)
	{
		return 0;
	}
	if (div < 4U)
	{
		return 4;
	}
	if (div < 8U)
	{
		return 5;
	}
	if (div < 16U)
	{
		return 6;
	}

	return 7;
}

// The prescaler of the low power mode keeps the APB frequency when the AHB
// divides by two
static uint32_t Stm32g4PpreLow(uint32_t Field)
{
	return Field > 4U ? Field - 1U : 0U;
}

// Frequency in effect of the APB clock, the divider nearest to Freq
uint32_t SystemPeriphClockSet(int Idx, uint32_t Freq)
{
	uint32_t field;
	uint32_t state;

	if (Idx < 0 || Idx > 1 || Freq > SYSTEM_CORE_CLOCK)
	{
		return 0;
	}
	state = __get_PRIMASK();
	__disable_irq();
	field = Stm32g4PpreField(Freq);
	s_Ppre[Idx] = field;
	if (s_PowerMode == SYSTEM_POWER_MODE_LOW_POWER)
	{
		field = Stm32g4PpreLow(field);
	}
	if (Idx == 0)
	{
		RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_PPRE1_Msk) | (field << RCC_CFGR_PPRE1_Pos);
	}
	else
	{
		RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_PPRE2_Msk) | (field << RCC_CFGR_PPRE2_Pos);
	}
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
static bool Stm32g4LfRunning(void)
{
	if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC)
	{
		return (RCC->CSR & RCC_CSR_LSIRDY) != 0U;
	}

	return (RCC->BDCR & RCC_BDCR_LSERDY) != 0U;
}

// LSEBYP changes only while the LSE is off: the oscillator first, then the bypass
static void Stm32g4LseOff(void)
{
	RCC->BDCR &= ~RCC_BDCR_LSEON;
	(void)Stm32g4Wait(&RCC->BDCR, RCC_BDCR_LSERDY, false);
	RCC->BDCR &= ~RCC_BDCR_LSEBYP;
}

// Start the oscillator and wait for it, the wait in us
static bool Stm32g4LfStart(uint32_t *pWaitUs)
{
	uint32_t us = 0;
	bool bRc = g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC;

	if (bRc)
	{
		RCC->CSR |= RCC_CSR_LSION;
	}
	else
	{
		RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
		(void)RCC->APB1ENR1;
		PWR->CR1 |= PWR_CR1_DBP;
		if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_TCXO)
		{
			RCC->BDCR |= RCC_BDCR_LSEBYP;
		}
		RCC->BDCR |= RCC_BDCR_LSEON;
	}
	while (Stm32g4LfRunning() == false)
	{
		if (us >= SYSTEM_LF_START_MAX_US)
		{
			if (bRc)
			{
				RCC->CSR &= ~RCC_CSR_LSION;
			}
			else
			{
				Stm32g4LseOff();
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
static bool Stm32g4LfInUse(void)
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
	first = s_LfUsers == 0U && Stm32g4LfRunning() == false;
	__set_PRIMASK(state);
	if (first)
	{
		ready = Stm32g4LfStart(&us);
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
			if (s_bLfStarted && Stm32g4LfInUse() == false)
			{
				if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC)
				{
					RCC->CSR &= ~RCC_CSR_LSION;
				}
				else
				{
					Stm32g4LseOff();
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
static bool Stm32g4RunningMode(SYSTEM_POWER_MODE Mode)
{
	uint32_t cfgr = RCC->CFGR;
	bool bLow = s_PowerMode == SYSTEM_POWER_MODE_LOW_POWER;
	uint32_t p1 = bLow ? Stm32g4PpreLow(s_Ppre[0]) : s_Ppre[0];
	uint32_t p2 = bLow ? Stm32g4PpreLow(s_Ppre[1]) : s_Ppre[1];

	// The dividers were changed by other code
	if ((cfgr & RCC_CFGR_HPRE_Msk) != (bLow ? RCC_CFGR_HPRE_DIV2 : RCC_CFGR_HPRE_DIV1) ||
		((cfgr & RCC_CFGR_PPRE1_Msk) >> RCC_CFGR_PPRE1_Pos) != p1 ||
		((cfgr & RCC_CFGR_PPRE2_Msk) >> RCC_CFGR_PPRE2_Pos) != p2)
	{
		return false;
	}
	cfgr &= ~(RCC_CFGR_HPRE_Msk | RCC_CFGR_PPRE1_Msk | RCC_CFGR_PPRE2_Msk);
	if (Mode == SYSTEM_POWER_MODE_LOW_POWER)
	{
		RCC->CFGR = cfgr | RCC_CFGR_HPRE_DIV2 | (Stm32g4PpreLow(s_Ppre[0]) << RCC_CFGR_PPRE1_Pos) |
					(Stm32g4PpreLow(s_Ppre[1]) << RCC_CFGR_PPRE2_Pos);
		(void)Stm32g4FlashLatency(Stm32g4Latency(s_MainHz >> 1));
	}
	else
	{
		(void)Stm32g4FlashLatency(Stm32g4Latency(s_MainHz));
		RCC->CFGR = cfgr | RCC_CFGR_HPRE_DIV1 | (s_Ppre[0] << RCC_CFGR_PPRE1_Pos) |
					(s_Ppre[1] << RCC_CFGR_PPRE2_Pos);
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
	result = Mode == s_PowerMode || Stm32g4RunningMode(Mode);
	__set_PRIMASK(state);

	return result;
}

SYSTEM_POWER_MODE SystemPowerModeGet(void)
{
	return s_PowerMode;
}

// Stop mode leaves the HSI16 as the system clock: the HSE, the source of the
// PLL and the PLL are started again, and the clock of before is selected.
static void Stm32g4ClockRestore(uint32_t Cr)
{
	bool ok = true;

	if (((RCC->CFGR & RCC_CFGR_SWS_Msk) >> RCC_CFGR_SWS_Pos) == s_Sw)
	{
		return;
	}
	if ((Cr & RCC_CR_HSEON) != 0U)
	{
		RCC->CR |= RCC_CR_HSEON;
		ok = Stm32g4Wait(&RCC->CR, RCC_CR_HSERDY, true);
	}
	if (ok && (Cr & RCC_CR_PLLON) != 0U)
	{
		RCC->CR |= RCC_CR_PLLON;
		ok = Stm32g4Wait(&RCC->CR, RCC_CR_PLLRDY, true);
	}
	if (ok)
	{
		ok = Stm32g4Switch(s_Sw, s_Clk.Hz);
	}
	if (ok)
	{
		// The wake up left the HSI16 on: it stops when it was off before
		if ((Cr & RCC_CR_HSION) == 0U && (RCC->CR & RCC_CR_HSIKERON) == 0U)
		{
			RCC->CR &= ~RCC_CR_HSION;
		}
	}
	else
	{
		// The source did not come back: the core runs on the HSI16
		s_Sw = RCC_CFGR_SW_HSI;
		s_MainHz = SYSTEM_HSI_FREQ;
	}
}

// Stop 1, regulator in low power. The wake sources are the interrupts the
// application enabled through the drivers: a pin of the pin driver, the RTC.
void SystemSleep(void)
{
	uint32_t state;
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
	RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
	(void)RCC->APB1ENR1;
	cr1 = PWR->CR1;
	PWR->CR1 = (cr1 & ~PWR_CR1_LPMS_Msk) | PWR_CR1_LPMS_STOP1;
	PWR->SCR = PWR_SCR_CWUF;
	cr = RCC->CR;

	// The core wakes up on the HSI16 at the wait states of the clock before:
	// they cover the HSI16 too
	(void)Stm32g4FlashLatency(Stm32g4Latency(SYSTEM_HSI_FREQ > SystemCoreClock ? SYSTEM_HSI_FREQ : SystemCoreClock));
	scr = SCB->SCR;
	// Stop returns to this caller: never inherit SLEEPONEXIT
	SCB->SCR = (scr | SCB_SCR_SLEEPDEEP_Msk) & ~SCB_SCR_SLEEPONEXIT_Msk;
	__DSB();
	__WFI();
	__ISB();
	SCB->SCR = scr;
	PWR->CR1 = cr1;
	Stm32g4ClockRestore(cr);
	SystemCoreClockUpdate();
	(void)Stm32g4FlashLatency(Stm32g4Latency(SystemCoreClock));
	__set_PRIMASK(state);
}
