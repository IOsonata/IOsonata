/**-------------------------------------------------------------------------
@file	system_stm32l1xx.c

@brief	STM32L152RE: HSI16 * 6 / 3, 32 MHz CPU and APB clocks.

@author	Hoang Nguyen Hoan
@date	Oct. 18, 2026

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

#include "stm32l1xx.h"
#include "coredev/system_core_clock.h"
#include "idelay.h"
#include "system_core_clock_calibration.h"

#define HSI_FREQ 16000000UL
#ifndef HSE_VALUE
#define HSE_VALUE 8000000UL
#endif
#define CLOCK_POLLS 2000000UL
#define MAX_CPU_FREQ 32000000UL
#define LF_POLL_US 10U
#define LF_TIMEOUT_US 4000000UL

extern void (* const __Vectors[])(void);
// Calibrated delay-loop iterations per second, defined in ResetEntry.c
extern uint32_t SystemMicroSecLoopCnt;
// nsDelay loops per ns, 16 fraction bits: 1000000 loops per second
uint32_t SystemnsDelayFactor = 65UL;

uint32_t SystemCoreClock = 2097152UL;
const uint8_t PLLMulTable[9] = {3, 4, 6, 8, 12, 16, 24, 32, 48};
const uint8_t AHBPrescTable[16] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 6, 7, 8, 9};
const uint8_t APBPrescTable[8] = {0, 0, 0, 0, 1, 2, 3, 4};
__WEAK McuOsc_t g_McuOsc = {
	{ OSC_TYPE_RC, HSI_FREQ, 10000, 0 },
	{ OSC_TYPE_XTAL, 32768, 20, 0 },
	false
};

static uint32_t s_MainHz = 2097152UL;
static uint32_t s_Pclk[2];
static uint32_t s_HfUsers;
static uint32_t s_LfUsers;
static uint32_t s_LfStartUs;
static bool s_bLfOwned;
static bool s_bLfStarting;
static uint32_t s_PerformanceHpre;
static SYSTEM_POWER_MODE s_PowerMode = SYSTEM_POWER_MODE_PERFORMANCE;

static bool WaitFlag(volatile uint32_t *pReg, uint32_t Mask, uint32_t Value)
{
	for (uint32_t i = 0; i < CLOCK_POLLS; i++)
	{
		if ((*pReg & Mask) == Value)
		{
			return true;
		}
	}
	return false;
}

// Read the system clock once at startup or after a failed wake restoration.
static void ReadMainClock(void)
{
	uint32_t cfgr = RCC->CFGR;
	uint32_t freq;

	switch (cfgr & RCC_CFGR_SWS)
	{
		case RCC_CFGR_SWS_HSI:
			freq = HSI_FREQ;
			break;
		case RCC_CFGR_SWS_HSE:
			freq = g_McuOsc.CoreOsc.Type == OSC_TYPE_RC ? HSE_VALUE : g_McuOsc.CoreOsc.Freq;
			break;
		case RCC_CFGR_SWS_PLL:
		{
			uint32_t mul = (cfgr & RCC_CFGR_PLLMUL) >> RCC_CFGR_PLLMUL_Pos;
			uint32_t div = ((cfgr & RCC_CFGR_PLLDIV) >> RCC_CFGR_PLLDIV_Pos) + 1U;
			uint32_t input = HSI_FREQ;

			if (cfgr & RCC_CFGR_PLLSRC)
			{
				input = g_McuOsc.CoreOsc.Type == OSC_TYPE_RC ? HSE_VALUE : g_McuOsc.CoreOsc.Freq;
			}

			freq = mul < 9U ? input * PLLMulTable[mul] / div : 0U;
			break;
		}
		default:
			freq = 32768UL << (((RCC->ICSCR & RCC_ICSCR_MSIRANGE) >> RCC_ICSCR_MSIRANGE_Pos) + 1U);
			break;
	}
	s_MainHz = freq;
}

void SystemCoreClockUpdate(void)
{
	uint32_t cfgr = RCC->CFGR;

	SystemCoreClock = s_MainHz >> AHBPrescTable[(cfgr & RCC_CFGR_HPRE) >> RCC_CFGR_HPRE_Pos];
	s_Pclk[0] = SystemCoreClock >> APBPrescTable[(cfgr & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos];
	s_Pclk[1] = SystemCoreClock >> APBPrescTable[(cfgr & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos];
#if defined(STM32L152xE)
	// NUCLEO-L152RE CoreClockTest measurements, in loops per second.
	SystemMicroSecLoopCnt = UsDelayFactor(CalcDelayFactor(SystemCoreClock,
		16000000UL, 1599640UL, 32000000UL, 3199296UL));
	SystemnsDelayFactor = NsDelayFactor(CalcDelayFactor(SystemCoreClock,
		16000000UL, 3189087UL, 32000000UL, 6393433UL));
#else
	(void)ArmDelayClockSetDivisors(SystemCoreClock,
		11000000UL, 3000000UL);
#endif
}

static bool ClockSwitch(uint32_t Sw)
{
	RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | Sw;
	return WaitFlag(&RCC->CFGR, RCC_CFGR_SWS, Sw << RCC_CFGR_SWS_Pos);
}

// Select the board clock. Change HSEBYP only while the oscillator is off.
static bool StartHse(void)
{
	uint32_t hz = g_McuOsc.CoreOsc.Freq;

	if (g_McuOsc.CoreOsc.Type == OSC_TYPE_RC || hz < 1000000U || hz > 24000000U)
	{
		return false;
	}
	RCC->CR &= ~RCC_CR_HSEON;
	if (!WaitFlag(&RCC->CR, RCC_CR_HSERDY, 0U))
	{
		return false;
	}
	if (g_McuOsc.CoreOsc.Type == OSC_TYPE_TCXO)
	{
		RCC->CR |= RCC_CR_HSEBYP;
	}
	else
	{
		RCC->CR &= ~RCC_CR_HSEBYP;
	}
	RCC->CR |= RCC_CR_HSEON;
	if (!WaitFlag(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY))
	{
		RCC->CR &= ~RCC_CR_HSEON;
		return false;
	}
	return true;
}

typedef struct {
	uint32_t Hz;
	uint32_t Hpre;
	uint32_t Pll;
} RunClock_t;

// For each source try the first AHB divider at or below the request.
// Below all achievable rates keep the slowest one.
static void ConsiderClock(RunClock_t *pBest, uint32_t Source, uint32_t Target,
						  uint32_t Pll, bool UsbClock)
{
	uint32_t pre = 0U;
	uint32_t hz = Source;

	while (hz > Target && pre < 15U)
	{
		pre = pre == 0U ? 8U : pre + 1U;
		hz = Source >> AHBPrescTable[pre];
	}
	if (pBest->Hz == 0U || (pBest->Hz > Target && hz < pBest->Hz) ||
		(hz <= Target && hz > pBest->Hz) || (UsbClock && hz == MAX_CPU_FREQ))
	{
		pBest->Hz = hz;
		pBest->Hpre = pre << RCC_CFGR_HPRE_Pos;
		pBest->Pll = Pll;
	}
}

// Range 1 permits a VCO up to 96 MHz and SYSCLK up to 32 MHz.
// At 32 MHz prefer the 96 MHz VCO for the USB divider.
static void StartRunClock(void)
{
	bool hse = StartHse();
	uint32_t input = hse ? g_McuOsc.CoreOsc.Freq : HSI_FREQ;
	uint32_t target = g_McuOsc.CoreFreq;
	uint32_t sw = hse ? RCC_CFGR_SW_HSE : RCC_CFGR_SW_HSI;
	RunClock_t best = {0};
	uint32_t pll = 0U;
	uint32_t vco;
	uint32_t hz;
	uint32_t mul;
	uint32_t div;

	if (target == 0U || target > MAX_CPU_FREQ)
	{
		target = MAX_CPU_FREQ;
	}
	ConsiderClock(&best, input, target, 0U, false);
	for (mul = 0U; input >= 2000000U && mul < sizeof(PLLMulTable); mul++)
	{
		vco = input * PLLMulTable[mul];
		if (vco > 96000000U)
		{
			break;
		}
		for (div = 2U; div <= 4U; div++)
		{
			hz = vco / div;
			if (hz >= 2000000U && hz <= MAX_CPU_FREQ)
			{
				pll = (mul << RCC_CFGR_PLLMUL_Pos) | ((div - 1U) << RCC_CFGR_PLLDIV_Pos);
				ConsiderClock(&best, hz, target, pll, vco == 96000000U);
			}
		}
	}
	s_PerformanceHpre = best.Hpre;
	pll = best.Pll;
	RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_PLLSRC | RCC_CFGR_PLLMUL | RCC_CFGR_PLLDIV |
		RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2)) | s_PerformanceHpre |
		pll | (hse ? RCC_CFGR_PLLSRC : 0U);
	if (pll != 0U)
	{
		RCC->CR |= RCC_CR_PLLON;
		if (WaitFlag(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY))
		{
			sw = RCC_CFGR_SW_PLL;
		}
		else
		{
			RCC->CR &= ~RCC_CR_PLLON;
		}
	}
	(void)ClockSwitch(sw);
}

static void InitClock(void)
{
	RCC->APB1ENR |= RCC_APB1ENR_PWREN;
	(void)RCC->APB1ENR;
	if (WaitFlag(&PWR->CSR, PWR_CSR_VOSF, 0) == false)
	{
		return;
	}
	PWR->CR = (PWR->CR & ~PWR_CR_VOS) | PWR_CR_VOS_0;
	if (WaitFlag(&PWR->CSR, PWR_CSR_VOSF, 0) == false)
	{
		return;
	}
	// 64-bit flash access must be enabled before prefetch and one wait state.
	FLASH->ACR |= FLASH_ACR_ACC64;
	FLASH->ACR |= FLASH_ACR_LATENCY | FLASH_ACR_PRFTEN;
	if (WaitFlag(&FLASH->ACR, FLASH_ACR_LATENCY, FLASH_ACR_LATENCY) == false)
	{
		return;
	}
	RCC->CR |= RCC_CR_HSION;
	if (WaitFlag(&RCC->CR, RCC_CR_HSIRDY, RCC_CR_HSIRDY) == false)
	{
		return;
	}
	RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_HSI;
	if (WaitFlag(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_HSI) == false)
	{
		return;
	}
	RCC->CR &= ~RCC_CR_PLLON;
	if (WaitFlag(&RCC->CR, RCC_CR_PLLRDY, 0) == false)
	{
		return;
	}
	StartRunClock();
}

void SystemInit(void)
{
	SCB->VTOR = (uint32_t)__Vectors;
	InitClock();
	ReadMainClock();
	s_PerformanceHpre = RCC->CFGR & RCC_CFGR_HPRE;
	s_PowerMode = SYSTEM_POWER_MODE_PERFORMANCE;
	SystemCoreClockUpdate();
}

uint32_t SystemCoreClockGet(void)
{
	return SystemCoreClock;
}

uint32_t SystemPeriphClockGet(int Idx)
{
	return Idx >= 0 && Idx < 2 ? s_Pclk[Idx] : 0U;
}

uint32_t SystemPeriphClockSet(int Idx, uint32_t Freq)
{
	// APB1 and APB2 each feed several devices.
	(void)Freq;
	return SystemPeriphClockGet(Idx);
}

bool SystemHighFreqClockEnable(void)
{
	uint32_t state = __get_PRIMASK();
	bool ok;

	__disable_irq();
	ok = s_HfUsers < UINT32_MAX;
	if (ok)
	{
		s_HfUsers++;
	}
	__set_PRIMASK(state);
	return ok;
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

uint32_t SystemHighFreqClockStartTime(void)
{
	return 0U;
}

bool SystemHighFreqClockCalibrate(void)
{
	return false;
}

static bool LfRtcUses(bool Rc)
{
	uint32_t sel = Rc ? RCC_CSR_RTCSEL_LSI : RCC_CSR_RTCSEL_LSE;

	return (RCC->CSR & (RCC_CSR_RTCEN | RCC_CSR_RTCSEL)) == (RCC_CSR_RTCEN | sel);
}

bool SystemLowFreqClockEnable(void)
{
	bool rc = g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC;
	uint32_t on = rc ? RCC_CSR_LSION : RCC_CSR_LSEON;
	uint32_t ready = rc ? RCC_CSR_LSIRDY : RCC_CSR_LSERDY;
	uint32_t state = __get_PRIMASK();
	uint32_t us = 0U;
	bool ok;

	__disable_irq();
	if (s_bLfStarting || s_LfUsers == UINT32_MAX)
	{
		__set_PRIMASK(state);
		return false;
	}
	if ((RCC->CSR & (on | ready)) == (on | ready))
	{
		s_LfUsers++;
		s_LfStartUs = 0U;
		__set_PRIMASK(state);
		return true;
	}
	s_bLfStarting = true;
	s_bLfOwned = (RCC->CSR & on) == 0U;
	if (s_bLfOwned)
	{
		if (!rc)
		{
			RCC->APB1ENR |= RCC_APB1ENR_PWREN;
			(void)RCC->APB1ENR;
			PWR->CR |= PWR_CR_DBP;
			(void)PWR->CR;
			if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_TCXO)
			{
				RCC->CSR |= RCC_CSR_LSEBYP;
			}
			else
			{
				RCC->CSR &= ~RCC_CSR_LSEBYP;
			}
		}
		RCC->CSR |= on;
	}
	__set_PRIMASK(state);
	while (!(RCC->CSR & ready) && us < LF_TIMEOUT_US)
	{
		usDelay(LF_POLL_US);
		us += LF_POLL_US;
	}
	__disable_irq();
	ok = (RCC->CSR & ready) != 0U;
	if (ok)
	{
		s_LfUsers++;
	}
	else if (s_bLfOwned && !LfRtcUses(rc))
	{
		RCC->CSR &= ~on;
		s_bLfOwned = false;
	}
	s_LfStartUs = us;
	s_bLfStarting = false;
	__set_PRIMASK(state);
	return ok;
}

void SystemLowFreqClockDisable(void)
{
	bool rc = g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC;
	uint32_t state = __get_PRIMASK();

	__disable_irq();
	if (s_LfUsers != 0U)
	{
		s_LfUsers--;
		if (s_LfUsers == 0U && s_bLfOwned)
		{
			if (!LfRtcUses(rc))
			{
				RCC->CSR &= ~(rc ? RCC_CSR_LSION : RCC_CSR_LSEON);
			}
			s_bLfOwned = false;
		}
	}
	__set_PRIMASK(state);
}

uint32_t SystemLowFreqClockStartTime(void)
{
	return s_LfStartUs;
}

bool SystemLowFreqClockCalibrate(void)
{
	return false;
}

bool SystemPowerModeSet(SYSTEM_POWER_MODE Mode)
{
	uint32_t pre = s_PerformanceHpre >> RCC_CFGR_HPRE_Pos;
	uint32_t state = __get_PRIMASK();

	if (__get_IPSR() != 0U ||
		(Mode != SYSTEM_POWER_MODE_PERFORMANCE && Mode != SYSTEM_POWER_MODE_LOW_POWER))
	{
		return false;
	}
	if (Mode == SYSTEM_POWER_MODE_LOW_POWER)
	{
		if (pre == 15U)
		{
			return false;
		}
		pre = pre == 0U ? 8U : pre + 1U;
	}
	__disable_irq();
	RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE) | (pre << RCC_CFGR_HPRE_Pos);
	__DSB();
	__ISB();
	SystemCoreClockUpdate();
	s_PowerMode = Mode;
	__set_PRIMASK(state);
	return true;
}

SYSTEM_POWER_MODE SystemPowerModeGet(void)
{
	return s_PowerMode;
}

void SystemSleep(void)
{
	uint32_t state = __get_PRIMASK();
	uint32_t sw;
	uint32_t cr;
	uint32_t scr;
	uint32_t ready;
	bool restored = false;

	if (__get_IPSR() != 0U)
	{
		return;
	}
	__disable_irq();
	cr = RCC->CR;
	sw = (RCC->CFGR & RCC_CFGR_SWS) >> RCC_CFGR_SWS_Pos;
	scr = SCB->SCR;
	RCC->APB1ENR |= RCC_APB1ENR_PWREN;
	(void)RCC->APB1ENR;
	PWR->CR = (PWR->CR & ~PWR_CR_PDDS) | PWR_CR_LPSDSR | PWR_CR_CWUF;
	SCB->SCR = (scr | SCB_SCR_SLEEPDEEP_Msk) & ~SCB_SCR_SLEEPONEXIT_Msk;
	__DSB();
	__WFI();
	__ISB();
	SCB->SCR = scr;

	// Stop keeps the bus dividers and PLL settings. Restore the sources
	// before allowing the pending GPIO interrupt to run.
	cr &= RCC_CR_HSION | RCC_CR_HSEON | RCC_CR_MSION | RCC_CR_PLLON;
	RCC->CR |= cr & ~RCC_CR_PLLON;
	ready = (cr & ~RCC_CR_PLLON) << 1;
	if (WaitFlag(&RCC->CR, ready, ready))
	{
		if (cr & RCC_CR_PLLON)
		{
			RCC->CR |= RCC_CR_PLLON;
			ready |= RCC_CR_PLLRDY;
		}
		if (WaitFlag(&RCC->CR, ready, ready))
		{
			restored = ClockSwitch(sw);
		}
	}
	if (!restored)
	{
		// Cancel a pending switch to a source that failed to return.
		RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) |
			((RCC->CFGR & RCC_CFGR_SWS) >> RCC_CFGR_SWS_Pos);
		ReadMainClock();
	}
	SystemCoreClockUpdate();
	__set_PRIMASK(state);
}
