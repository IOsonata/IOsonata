/**-------------------------------------------------------------------------
@file	system_stm32f3xx.c

@brief	Core clock, power mode and sleep of the STM32F3xx Device Series (F301x8, F302x8)

SystemInit sets the clock once from g_McuOsc. The PLL source is the HSI/2 or the
HSE crystal or external clock, the CPU runs at g_McuOsc.CoreFreq, the fastest
the part supports when it is 0: 72 MHz from the HSE, 64 MHz from the HSI. APB1
is divided by 2 above 36 MHz, APB2 runs at HCLK. SystemSleep enters Stop mode: a pin interrupt
of the pin driver or an RTC interrupt wakes the MCU, and the clock is
restored before it returns.

@author	Hoang Nguyen Hoan
@date	Nov. 30, 2026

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
#include <stdlib.h>

#include "stm32f3xx.h"
#include "coredev/system_core_clock.h"
#include "idelay.h"
#include "system_core_clock_calibration.h"

#define SYSTEM_CORE_CLOCK				72000000UL		// STM32F3 max core frequency
#define SYSTEM_HSI_PLL_MAX				64000000UL		// Core clock from the HSI/2 PLL
#define SYSTEM_NSDELAY_CORE_FACTOR		(3UL)			// Cycles of an nsDelay loop
#define SYSTEM_HSI_FREQ					8000000UL
#define SYSTEM_HSE_MIN					4000000UL
#define SYSTEM_HSE_MAX					32000000UL
#define SYSTEM_PLLIN_MIN				1000000UL
#define SYSTEM_PLLIN_MAX				24000000UL
#define SYSTEM_PLLOUT_MIN				16000000UL
#define SYSTEM_APB1_MAX					36000000UL
#define SYSTEM_FLASH_WS0_MAX			24000000UL		// HCLK without a flash wait state
#define SYSTEM_FLASH_WS1_MAX			48000000UL		// HCLK with one wait state
#define SYSTEM_CLOCK_POLLS				1000000UL		// Bound of a wait for an oscillator or the PLL
#define SYSTEM_LF_POLL_US				10U
#define SYSTEM_LF_START_MAX_US			4000000UL

#pragma pack(push, 4)

// Clock the setup selected
typedef struct {
	uint32_t Hz;			// SYSCLK frequency
	uint32_t Div;			// PREDIV of the PLL input, 1 to 16
	uint32_t Mul;			// PLL multiplier, 2 to 16
	bool bHse;				// The source is the HSE, else the HSI
	bool bPll;				// SYSCLK comes from the PLL
} Stm32f3Clock_t;

#pragma pack(pop)

// Overload this variable in application firmware to change oscillator
__WEAK McuOsc_t g_McuOsc = {
	{OSC_TYPE_RC, 8000000, 20},
	{OSC_TYPE_RC, 32768, 20},
	false
};

// Calibrated delay-loop iterations per second, defined in ResetEntry.c
extern uint32_t SystemMicroSecLoopCnt;
// nsDelay loops per ns, 16 fraction bits: 1000000 loops per second
uint32_t SystemnsDelayFactor = 65UL;

uint32_t SystemCoreClock = SYSTEM_CORE_CLOCK;

static uint32_t s_Sw = RCC_CFGR_SW_HSI;			// SW field of the clock in use
static uint32_t s_HfUsers;
static uint32_t s_LfUsers;
static uint32_t s_LfStartUs;
static bool s_bLfStarting;
static bool s_bLfStarted;						// The low frequency oscillator was started by Enable
static SYSTEM_POWER_MODE s_PowerMode = SYSTEM_POWER_MODE_PERFORMANCE;

// SYSCLK from the RCC switch status, the PLL source, PREDIV and multiplier
static uint32_t Stm32f3SysClk(uint32_t Cfgr)
{
	uint32_t src = SYSTEM_HSI_FREQ;
	uint32_t div;
	uint32_t mul;

	switch (Cfgr & RCC_CFGR_SWS_Msk)
	{
		case RCC_CFGR_SWS_HSI:
			return SYSTEM_HSI_FREQ;
		case RCC_CFGR_SWS_HSE:
			return g_McuOsc.CoreOsc.Freq;
		case RCC_CFGR_SWS_PLL:
			break;
		default:
			return 0;
	}
	div = ((RCC->CFGR2 & RCC_CFGR2_PREDIV) >> RCC_CFGR2_PREDIV_Pos) + 1U;
	switch (Cfgr & RCC_CFGR_PLLSRC)
	{
		case RCC_CFGR_PLLSRC_HSI_DIV2:
			div = 2U;
			break;
		case RCC_CFGR_PLLSRC_HSE_PREDIV:
			src = g_McuOsc.CoreOsc.Freq;
			break;
		default:
			return 0;
	}
	mul = ((Cfgr & RCC_CFGR_PLLMUL) >> RCC_CFGR_PLLMUL_Pos) + 2U;

	return src * (mul > 16U ? 16U : mul) / div;
}

static uint32_t Stm32f3Hclk(uint32_t Cfgr)
{
	static const uint8_t ahbshift[16] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 6, 7, 8, 9};

	return Stm32f3SysClk(Cfgr) >> ahbshift[(Cfgr & RCC_CFGR_HPRE_Msk) >> RCC_CFGR_HPRE_Pos];
}

// The rate in effect, from the RCC registers. No side effects.
uint32_t SystemCoreClockGet(void)
{
	return Stm32f3Hclk(RCC->CFGR);
}

void SystemCoreClockUpdate(void)
{
	SystemCoreClock = SystemCoreClockGet();
	// Not measured on the part yet: the delay loops use the Cortex-M4 cycle counts
	(void)ArmDelayClockSetDivisors(SystemCoreClock,
		11000000UL, ((uint64_t)SYSTEM_NSDELAY_CORE_FACTOR * 1000000UL));
}

// Wait until the bits of Mask are set, or clear. Bounded: a source that does
// not start must not stop the MCU.
static bool Stm32f3Wait(volatile uint32_t *pReg, uint32_t Mask, bool bSet)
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

// The wait states follow HCLK. Going down, the divider is set first and the
// latency after. Going up, the latency first.
static void Stm32f3FlashLatency(uint32_t HclkHz)
{
	uint32_t acr = FLASH->ACR & ~FLASH_ACR_LATENCY;
	uint32_t ws = 0;

	if (HclkHz > SYSTEM_FLASH_WS1_MAX)
	{
		ws = 2U;
	}
	else if (HclkHz > SYSTEM_FLASH_WS0_MAX)
	{
		ws = 1U;
	}
	FLASH->ACR = acr | ws;
}

// APB1 is limited to 36 MHz. APB2 and the AHB divider stay as set.
static uint32_t Stm32f3Ppre1(uint32_t HclkHz)
{
	return HclkHz > SYSTEM_APB1_MAX ? RCC_CFGR_PPRE1_DIV2 : RCC_CFGR_PPRE1_DIV1;
}

// At the same frequency the crystal or external clock of the board is more
// accurate than the HSI, then the one without the PLL takes less power
static bool Stm32f3ClockPrefer(const Stm32f3Clock_t *pA, const Stm32f3Clock_t *pB)
{
	if (pA->bHse != pB->bHse)
	{
		return pA->bHse;
	}

	return pA->bPll == false && pB->bPll;
}

static void Stm32f3ClockConsider(Stm32f3Clock_t *pBest, Stm32f3Clock_t *pLow,
								 const Stm32f3Clock_t *pCand, uint32_t Target)
{
	if (pCand->Hz > SYSTEM_CORE_CLOCK || (pCand->bPll && pCand->Hz < SYSTEM_PLLOUT_MIN) ||
		(pCand->bPll && pCand->bHse == false && pCand->Hz > SYSTEM_HSI_PLL_MAX))
	{
		return;
	}
	if (pLow->Hz == 0U || pCand->Hz < pLow->Hz ||
		(pCand->Hz == pLow->Hz && Stm32f3ClockPrefer(pCand, pLow)))
	{
		*pLow = *pCand;
	}
	if (pCand->Hz <= Target && (pCand->Hz > pBest->Hz ||
		(pCand->Hz == pBest->Hz && Stm32f3ClockPrefer(pCand, pBest))))
	{
		*pBest = *pCand;
	}
}

// The fastest clock at or below Target, the slowest one when Target is below
// all of them
static bool Stm32f3ClockPlan(bool bHse, uint32_t HseHz, uint32_t Target, Stm32f3Clock_t *pPlan)
{
	Stm32f3Clock_t best = { 0, 1, 1, false, false };
	Stm32f3Clock_t low = best;
	Stm32f3Clock_t cand = best;

	cand.Hz = SYSTEM_HSI_FREQ;
	Stm32f3ClockConsider(&best, &low, &cand, Target);
	cand.bPll = true;
	for (uint32_t mul = 2; mul <= 16; mul++)
	{
		cand.Mul = mul;
		cand.Hz = SYSTEM_HSI_FREQ / 2U * mul;
		Stm32f3ClockConsider(&best, &low, &cand, Target);
	}
	if (bHse)
	{
		cand.bHse = true;
		cand.bPll = false;
		cand.Mul = 1;
		cand.Hz = HseHz;
		Stm32f3ClockConsider(&best, &low, &cand, Target);
		cand.bPll = true;
		for (uint32_t div = 1; div <= 16; div++)
		{
			uint32_t in = HseHz / div;

			if (in < SYSTEM_PLLIN_MIN || in > SYSTEM_PLLIN_MAX)
			{
				continue;
			}
			cand.Div = div;
			for (uint32_t mul = 2; mul <= 16; mul++)
			{
				cand.Mul = mul;
				cand.Hz = (uint32_t)(((uint64_t)HseHz * mul + div / 2U) / div);
				Stm32f3ClockConsider(&best, &low, &cand, Target);
			}
		}
	}
	*pPlan = best.Hz != 0U ? best : low;

	return pPlan->Hz != 0U;
}

// HSEBYP changes only while the HSE is off: the oscillator first, then the bypass
static void Stm32f3HseOff(void)
{
	RCC->CR &= ~(RCC_CR_CSSON | RCC_CR_HSEON);
	(void)Stm32f3Wait(&RCC->CR, RCC_CR_HSERDY, false);
	RCC->CR &= ~RCC_CR_HSEBYP;
}

// Start the clock of the plan. The core ends on the HSI when it fails.
static bool Stm32f3ClockStart(const Stm32f3Clock_t *pClk, bool bBypass)
{
	uint32_t cfgr = 0;
	uint32_t sw = RCC_CFGR_SW_HSI;

	// Also handle entry from a bootloader without a peripheral reset: HSI on
	// and selected before the PLL and the HSE are changed.
	RCC->CR |= RCC_CR_HSION;
	if (Stm32f3Wait(&RCC->CR, RCC_CR_HSIRDY, true) == false)
	{
		return false;
	}
	RCC->CFGR &= ~RCC_CFGR_SW_Msk;
	if (Stm32f3Wait(&RCC->CFGR, RCC_CFGR_SWS_Msk, false) == false)
	{
		return false;
	}
	FLASH->ACR = FLASH_ACR_PRFTBE;
	RCC->CR &= ~RCC_CR_PLLON;
	(void)Stm32f3Wait(&RCC->CR, RCC_CR_PLLRDY, false);
	Stm32f3HseOff();
	RCC->CFGR = 0;
	RCC->CFGR2 = 0;
	RCC->CFGR3 = 0;
	RCC->CIR = 0x00FF0000U;

	if (pClk->bHse)
	{
		if (bBypass)
		{
			RCC->CR |= RCC_CR_HSEBYP;
		}
		RCC->CR |= RCC_CR_HSEON;
		if (Stm32f3Wait(&RCC->CR, RCC_CR_HSERDY, true) == false)
		{
			Stm32f3HseOff();

			return false;
		}
		sw = RCC_CFGR_SW_HSE;
	}
	if (pClk->bPll)
	{
		if (pClk->bHse)
		{
			cfgr = RCC_CFGR_PLLSRC_HSE_PREDIV;
			RCC->CFGR2 = pClk->Div - 1U;
		}
		else
		{
			cfgr = RCC_CFGR_PLLSRC_HSI_DIV2;
		}
		RCC->CFGR = cfgr | (pClk->Mul - 2U) * RCC_CFGR_PLLMUL3;
		RCC->CR |= RCC_CR_PLLON;
		if (Stm32f3Wait(&RCC->CR, RCC_CR_PLLRDY, true) == false)
		{
			RCC->CR &= ~RCC_CR_PLLON;
			Stm32f3HseOff();
			RCC->CFGR = 0;
			RCC->CFGR2 = 0;

			return false;
		}
		sw = RCC_CFGR_SW_PLL;
	}

	// The wait states and the APB1 divider before the clock goes up
	Stm32f3FlashLatency(pClk->Hz);
	RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_SW_Msk | RCC_CFGR_PPRE1_Msk)) | Stm32f3Ppre1(pClk->Hz) | sw;
	if (Stm32f3Wait(&RCC->CFGR, RCC_CFGR_SWS_Msk, sw != RCC_CFGR_SW_HSI) == false ||
		((RCC->CFGR & RCC_CFGR_SWS_Msk) >> RCC_CFGR_SWS_Pos) != sw)
	{
		return false;
	}
	s_Sw = sw;

	return true;
}

void SystemInit(void)
{
	Stm32f3Clock_t clk = { SYSTEM_HSI_FREQ, 1, 1, false, false };
	uint32_t target = g_McuOsc.CoreFreq;
	uint32_t hse = g_McuOsc.CoreOsc.Freq;
	bool bHse = g_McuOsc.CoreOsc.Type != OSC_TYPE_RC && hse >= SYSTEM_HSE_MIN && hse <= SYSTEM_HSE_MAX;
	bool ok = false;

	if (target == 0U || target > SYSTEM_CORE_CLOCK)
	{
		target = SYSTEM_CORE_CLOCK;
	}
	if (bHse && Stm32f3ClockPlan(true, hse, target, &clk))
	{
		ok = Stm32f3ClockStart(&clk, g_McuOsc.CoreOsc.Type == OSC_TYPE_TCXO);
	}
	// A crystal that does not start leaves the internal clock
	if (ok == false && Stm32f3ClockPlan(false, 0, target, &clk))
	{
		ok = Stm32f3ClockStart(&clk, false);
	}
	if (ok == false)
	{
		clk.Hz = SYSTEM_HSI_FREQ;
		s_Sw = RCC_CFGR_SW_HSI;
	}
	SystemCoreClockUpdate();
}

// Idx 0 is APB1, Idx 1 is APB2, from the prescalers in effect
uint32_t SystemPeriphClockGet(int Idx)
{
	uint32_t cfgr = RCC->CFGR;
	uint32_t f;

	if (Idx == 0)
	{
		f = (cfgr & RCC_CFGR_PPRE1_Msk) >> RCC_CFGR_PPRE1_Pos;
	}
	else if (Idx == 1)
	{
		f = (cfgr & RCC_CFGR_PPRE2_Msk) >> RCC_CFGR_PPRE2_Pos;
	}
	else
	{
		return 0U;
	}

	return Stm32f3Hclk(cfgr) >> ((f & 4U) != 0U ? (f & 3U) + 1U : 0U);
}

// The prescalers are set by the clock setup: the frequency in effect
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

// The LSI, or the LSE for a crystal or an external clock, as g_McuOsc.LowPwrOsc
static bool Stm32f3LfRunning(void)
{
	if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC)
	{
		return (RCC->CSR & RCC_CSR_LSIRDY) != 0U;
	}

	return (RCC->BDCR & RCC_BDCR_LSERDY) != 0U;
}

// LSEBYP changes only while the LSE is off: the oscillator first, then the bypass
static void Stm32f3LseOff(void)
{
	RCC->BDCR &= ~RCC_BDCR_LSEON;
	(void)Stm32f3Wait(&RCC->BDCR, RCC_BDCR_LSERDY, false);
	RCC->BDCR &= ~RCC_BDCR_LSEBYP;
}

// Start the oscillator and wait for it, the wait in us
static bool Stm32f3LfStart(uint32_t *pWaitUs)
{
	uint32_t us = 0;
	bool bRc = g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC;

	if (bRc)
	{
		RCC->CSR |= RCC_CSR_LSION;
	}
	else
	{
		RCC->APB1ENR |= RCC_APB1ENR_PWREN;
		(void)RCC->APB1ENR;
		PWR->CR |= PWR_CR_DBP;
		if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_TCXO)
		{
			RCC->BDCR |= RCC_BDCR_LSEBYP;
		}
		RCC->BDCR |= RCC_BDCR_LSEON;
	}
	while (Stm32f3LfRunning() == false)
	{
		if (us >= SYSTEM_LF_START_MAX_US)
		{
			if (bRc)
			{
				RCC->CSR &= ~RCC_CSR_LSION;
			}
			else
			{
				Stm32f3LseOff();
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
static bool Stm32f3LfInUse(void)
{
	uint32_t sel = (RCC->BDCR & RCC_BDCR_RTCSEL_Msk) >> RCC_BDCR_RTCSEL_Pos;

	if ((RCC->BDCR & RCC_BDCR_RTCEN) == 0U)
	{
		return false;
	}

	return g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC ? sel == 3U : sel == 1U;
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
	if (s_LfUsers == 0U && Stm32f3LfRunning() == false)
	{
		// Only the cold start waits with the caller's interrupt mask restored.
		s_bLfStarting = true;
		__set_PRIMASK(state);
		ready = Stm32f3LfStart(&us);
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
			// the RTC, is not stopped
			if (s_bLfStarted && Stm32f3LfInUse() == false)
			{
				if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC)
				{
					RCC->CSR &= ~RCC_CSR_LSION;
				}
				else
				{
					Stm32f3LseOff();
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

// The AHB divider of the running mode, PCLK follows it
static bool Stm32f3RunningMode(SYSTEM_POWER_MODE Mode)
{
	uint32_t sysclk = Stm32f3SysClk(RCC->CFGR);
	uint32_t hpre = RCC->CFGR & RCC_CFGR_HPRE_Msk;
	uint32_t expected = s_PowerMode == SYSTEM_POWER_MODE_LOW_POWER ?
						RCC_CFGR_HPRE_DIV2 : RCC_CFGR_HPRE_DIV1;

	// The divider was changed by other code
	if (hpre != expected)
	{
		return false;
	}
	if (Mode == SYSTEM_POWER_MODE_LOW_POWER)
	{
		// APB1 keeps its divider, a slower HCLK never exceeds its limit
		RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE_Msk) | RCC_CFGR_HPRE_DIV2;
		Stm32f3FlashLatency(sysclk >> 1);
	}
	else
	{
		Stm32f3FlashLatency(sysclk);
		RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE_Msk) | RCC_CFGR_HPRE_DIV1;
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
	result = Mode == s_PowerMode || Stm32f3RunningMode(Mode);
	__set_PRIMASK(state);

	return result;
}

SYSTEM_POWER_MODE SystemPowerModeGet(void)
{
	return s_PowerMode;
}

// Stop mode leaves the HSI as the system clock: the HSE and the PLL are
// started again, and the clock of before is selected. The flash wait states
// and the APB1 divider are kept over Stop.
static void Stm32f3ClockRestore(uint32_t Cr)
{
	bool ok = true;

	if ((Cr & RCC_CR_HSEON) != 0U)
	{
		RCC->CR |= RCC_CR_HSEON;
		ok = Stm32f3Wait(&RCC->CR, RCC_CR_HSERDY, true);
	}
	if (ok && (Cr & RCC_CR_PLLON) != 0U)
	{
		RCC->CR |= RCC_CR_PLLON;
		ok = Stm32f3Wait(&RCC->CR, RCC_CR_PLLRDY, true);
	}
	if (ok)
	{
		RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | s_Sw;
		ok = Stm32f3Wait(&RCC->CFGR, RCC_CFGR_SWS_Msk, s_Sw != RCC_CFGR_SW_HSI) &&
			((RCC->CFGR & RCC_CFGR_SWS_Msk) >> RCC_CFGR_SWS_Pos) == s_Sw;
	}
	if (ok == false)
	{
		// The source did not come back: the core runs on the HSI
		RCC->CFGR &= ~RCC_CFGR_SW_Msk;
		s_Sw = RCC_CFGR_SW_HSI;
	}
}

// Stop mode, regulator in low power. The wake sources are the interrupts the
// application enabled through the drivers: a pin of the pin driver, the RTC.
void SystemSleep(void)
{
	uint32_t state;
	uint32_t scr;
	uint32_t cr;

	if (__get_IPSR() != 0U)
	{
		return;
	}

	// Maskable wake interrupts stay pending until WFI has completed
	state = __get_PRIMASK();
	__disable_irq();
	RCC->APB1ENR |= RCC_APB1ENR_PWREN;
	(void)RCC->APB1ENR;
	PWR->CR = (PWR->CR & ~PWR_CR_PDDS) | PWR_CR_LPDS | PWR_CR_CWUF;
	cr = RCC->CR;
	scr = SCB->SCR;
	// Stop returns to this caller: never inherit SLEEPONEXIT
	SCB->SCR = (scr | SCB_SCR_SLEEPDEEP_Msk) & ~SCB_SCR_SLEEPONEXIT_Msk;
	__DSB();
	__WFI();
	__ISB();
	SCB->SCR = scr;
	Stm32f3ClockRestore(cr);
	SystemCoreClockUpdate();
	__set_PRIMASK(state);
}
