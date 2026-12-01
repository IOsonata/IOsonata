/**-------------------------------------------------------------------------
@file	system_stm32f4xx.c

@brief	Implementation of CMSIS SystemInit for STM32F4xx Device Series

SystemInit sets the clock once from g_McuOsc. The sources are the HSI and the
HSE crystal or external clock, direct or through the PLL. The CPU runs at
g_McuOsc.CoreFreq, the fastest the part supports when it is 0, or the fastest
frequency at or below it, or the slowest one when it is below all. The
regulator stays in scale 1. Over-drive is on above 168 MHz on the parts that
have it. The APB prescalers are the smallest that keep each bus within its
limit.

The high and low frequency clock requests are counted. SystemSleep enters Stop
with the regulator in low power: the HSE, the PLL and the clock are restored
before it returns. The low power mode divides HCLK by two.

The flash wait states assume a supply of 2.7 V to 3.6 V. Define
SYSTEM_FLASH_STEP for a lower supply.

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

#include "stm32f4xx.h"
#include "coredev/system_core_clock.h"
#include "idelay.h"
#include "system_core_clock_calibration.h"

// Highest SYSCLK and APB clocks of the part
#if defined(STM32F401xC) || defined(STM32F401xE)
#define SYSTEM_CORE_CLOCK				84000000UL
#define SYSTEM_APB1_MAX					42000000UL
#define SYSTEM_APB2_MAX					84000000UL
#elif defined(STM32F410Tx) || defined(STM32F410Cx) || defined(STM32F410Rx) || defined(STM32F411xE) || \
	defined(STM32F412Cx) || defined(STM32F412Zx) || defined(STM32F412Rx) || defined(STM32F412Vx) || \
	defined(STM32F413xx) || defined(STM32F423xx)
#define SYSTEM_CORE_CLOCK				100000000UL
#define SYSTEM_APB1_MAX					50000000UL
#define SYSTEM_APB2_MAX					100000000UL
#elif defined(STM32F405xx) || defined(STM32F415xx) || defined(STM32F407xx) || defined(STM32F417xx)
#define SYSTEM_CORE_CLOCK				168000000UL
#define SYSTEM_APB1_MAX					42000000UL
#define SYSTEM_APB2_MAX					84000000UL
#elif defined(STM32F427xx) || defined(STM32F437xx) || defined(STM32F429xx) || defined(STM32F439xx) || \
	defined(STM32F446xx) || defined(STM32F469xx) || defined(STM32F479xx)
#define SYSTEM_CORE_CLOCK				180000000UL
#define SYSTEM_APB1_MAX					45000000UL
#define SYSTEM_APB2_MAX					90000000UL
#else
#error "STM32F4 part not supported by system_stm32f4xx.c"
#endif

#define SYSTEM_OD_ABOVE					168000000UL		// SYSCLK needing over-drive
#define SYSTEM_NSDELAY_CORE_FACTOR		(3UL)			// Cycles of an nsDelay loop

#ifndef SYSTEM_FLASH_STEP
#define SYSTEM_FLASH_STEP				30000000UL		// HCLK per wait state, supply 2.7 V to 3.6 V
#endif
#define SYSTEM_WS_MAX					(FLASH_ACR_LATENCY_Msk >> FLASH_ACR_LATENCY_Pos)

#define SYSTEM_PLLIN_MIN				1000000UL
#define SYSTEM_PLLIN_MAX				2000000UL
#define SYSTEM_PLLM_MIN					2U
#define SYSTEM_PLLM_MAX					63U
#define SYSTEM_PLLN_MIN					50U
#define SYSTEM_PLLN_MAX					432U
#define SYSTEM_VCO_MIN					192000000UL
#define SYSTEM_VCO_MAX					432000000UL
#define SYSTEM_USB_FREQ					48000000UL		// PLLQ output of the USB and SDIO
#define SYSTEM_HSI_FREQ					16000000UL
#define SYSTEM_HSE_MIN					4000000UL
#define SYSTEM_HSE_MAX					50000000UL
#define SYSTEM_CLOCK_POLLS				1000000UL		// Bound of a wait for an oscillator or the PLL
#define SYSTEM_LF_POLL_US				10U
#define SYSTEM_LF_START_MAX_US			4000000UL

// Source of the core clock
#define SYSTEM_SRC_HSI					0U
#define SYSTEM_SRC_HSE					1U

/************************* Miscellaneous Configuration ************************/
/*!< Uncomment the following line if you need to use external SRAM or SDRAM as data memory  */
#if defined(STM32F405xx) || defined(STM32F415xx) || defined(STM32F407xx) || defined(STM32F417xx)\
 || defined(STM32F427xx) || defined(STM32F437xx) || defined(STM32F429xx) || defined(STM32F439xx)\
 || defined(STM32F469xx) || defined(STM32F479xx) || defined(STM32F412Zx) || defined(STM32F412Vx)
/* #define DATA_IN_ExtSRAM */
#endif /* STM32F40xxx || STM32F41xxx || STM32F42xxx || STM32F43xxx || STM32F469xx || STM32F479xx ||\
          STM32F412Zx || STM32F412Vx */
 
#if defined(STM32F427xx) || defined(STM32F437xx) || defined(STM32F429xx) || defined(STM32F439xx)\
 || defined(STM32F446xx) || defined(STM32F469xx) || defined(STM32F479xx)
/* #define DATA_IN_ExtSDRAM */
#endif /* STM32F427xx || STM32F437xx || STM32F429xx || STM32F439xx || STM32F446xx || STM32F469xx ||\
          STM32F479xx */

/*!< Uncomment the following line if you need to relocate your vector Table in
     Internal SRAM. */
/* #define VECT_TAB_SRAM */
#define VECT_TAB_OFFSET  0x00 /*!< Vector Table base offset field. 
                                   This value must be a multiple of 0x200. */
/******************************************************************************/

#if defined (DATA_IN_ExtSRAM) || defined (DATA_IN_ExtSDRAM)
  static void SystemInit_ExtMemCtl(void); 
#endif /* DATA_IN_ExtSRAM || DATA_IN_ExtSDRAM */

#pragma pack(push, 4)

// Clock the setup selected
typedef struct {
	uint32_t Hz;			// SYSCLK frequency
	uint32_t SrcHz;			// Frequency of the source
	uint32_t Src;			// SYSTEM_SRC_xxx
	uint32_t M;				// PLL input divider
	uint32_t N;				// PLL multiplier
	uint32_t P;				// PLL output divider, 2, 4, 6 or 8
	uint32_t Q;				// PLL divider of the 48 MHz clock
	uint32_t Vco;			// VCO frequency
	bool bPll;				// SYSCLK comes from the PLL
} Stm32f4Clock_t;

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
const uint8_t AHBPrescTable[16] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 6, 7, 8, 9};
const uint8_t APBPrescTable[8]  = {0, 0, 0, 0, 1, 2, 3, 4};

// Calibrated delay-loop iterations per second, defined in ResetEntry.c
extern uint32_t SystemMicroSecLoopCnt;
// nsDelay loops per ns, 16 fraction bits: 1000000 loops per second
uint32_t SystemnsDelayFactor = 65UL;

extern void (* const __Vectors[])(void);

uint32_t SystemCoreClock = SYSTEM_HSI_FREQ;

static uint32_t s_MainHz = SYSTEM_HSI_FREQ;		// SYSCLK, before the AHB divider
static uint32_t s_Sw = RCC_CFGR_SW_HSI;			// SW field of the clock in use
static Stm32f4Clock_t s_Clk;					// Clock in use, also what Stop restores
static uint32_t s_Ppre[2];						// APB1 and APB2 prescaler fields of the performance mode
static uint32_t s_HfUsers;
static uint32_t s_LfUsers;
static uint32_t s_LfStartUs;
static bool s_bLfStarted;						// The low frequency oscillator was started by Enable
static bool s_bOd;								// Over-drive is on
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
	(void)ArmDelayClockSetDivisors(SystemCoreClock,
		11000000UL, ((uint64_t)SYSTEM_NSDELAY_CORE_FACTOR * 1000000UL));
}

// Wait until the bits of Mask are set, or clear. Bounded: a source that does
// not start must not hang the boot.
static bool Stm32f4Wait(volatile uint32_t *pReg, uint32_t Mask, bool bSet)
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
static bool Stm32f4SwsWait(uint32_t Sw)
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

// Wait states of HCLK
static uint32_t Stm32f4Latency(uint32_t HclkHz)
{
	uint32_t ws = (HclkHz + SYSTEM_FLASH_STEP - 1U) / SYSTEM_FLASH_STEP;

	ws = ws == 0U ? 0U : ws - 1U;

	return ws > SYSTEM_WS_MAX ? SYSTEM_WS_MAX : ws;
}

// The wait states follow HCLK. Going down, the divider is set first and the
// latency after. Going up, the latency first.
static bool Stm32f4FlashLatency(uint32_t Ws)
{
	FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY_Msk) | (Ws << FLASH_ACR_LATENCY_Pos) |
				 FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

	for (uint32_t n = 0; n < SYSTEM_CLOCK_POLLS; n++)
	{
		if (((FLASH->ACR & FLASH_ACR_LATENCY_Msk) >> FLASH_ACR_LATENCY_Pos) == Ws)
		{
			return true;
		}
	}

	return false;
}

// At the same frequency the crystal or external clock of the board is more
// accurate than the HSI. Without the PLL takes less power. Between two PLL
// settings the one with a 48 MHz clock for the USB, then the highest input.
static bool Stm32f4ClockPrefer(const Stm32f4Clock_t *pA, const Stm32f4Clock_t *pB)
{
	if ((pA->Src == SYSTEM_SRC_HSE) != (pB->Src == SYSTEM_SRC_HSE))
	{
		return pA->Src == SYSTEM_SRC_HSE;
	}
	if (pA->bPll != pB->bPll)
	{
		return pA->bPll == false;
	}
	if (pA->bPll)
	{
		bool bUsbA = (pA->Vco % SYSTEM_USB_FREQ) == 0U;
		bool bUsbB = (pB->Vco % SYSTEM_USB_FREQ) == 0U;

		if (bUsbA != bUsbB)
		{
			return bUsbA;
		}

		return pA->M < pB->M;
	}

	return false;
}

static void Stm32f4ClockConsider(Stm32f4Clock_t *pBest, Stm32f4Clock_t *pLow,
								 const Stm32f4Clock_t *pCand, uint32_t Target)
{
	if (pCand->Hz > SYSTEM_CORE_CLOCK)
	{
		return;
	}
	if (pLow->Hz == 0U || pCand->Hz < pLow->Hz ||
		(pCand->Hz == pLow->Hz && Stm32f4ClockPrefer(pCand, pLow)))
	{
		*pLow = *pCand;
	}
	if (pCand->Hz <= Target && (pCand->Hz > pBest->Hz ||
		(pCand->Hz == pBest->Hz && Stm32f4ClockPrefer(pCand, pBest))))
	{
		*pBest = *pCand;
	}
}

// The source direct, then through the PLL: for each input divider and output
// divider the largest multiplier that keeps the clock at or below Target and
// the VCO in its range
static void Stm32f4ClockSource(Stm32f4Clock_t *pBest, Stm32f4Clock_t *pLow, uint32_t Src,
							   uint32_t SrcHz, uint32_t Target)
{
	Stm32f4Clock_t cand = { SrcHz, SrcHz, Src, 1, 1, 2, 0, 0, false };

	Stm32f4ClockConsider(pBest, pLow, &cand, Target);
	cand.bPll = true;
	for (uint32_t m = SYSTEM_PLLM_MIN; m <= SYSTEM_PLLM_MAX; m++)
	{
		if (SrcHz < m * SYSTEM_PLLIN_MIN || SrcHz > m * SYSTEM_PLLIN_MAX)
		{
			continue;
		}
		cand.M = m;
		for (uint32_t p = 2; p <= 8U; p += 2U)
		{
			uint64_t n = (uint64_t)Target * m * p / SrcHz;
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
			cand.P = p;
			cand.Vco = (uint32_t)((uint64_t)SrcHz * n / m);
			cand.Hz = cand.Vco / p;
			// The 48 MHz clock at or below 48 MHz, the closest
			cand.Q = (cand.Vco + SYSTEM_USB_FREQ - 1U) / SYSTEM_USB_FREQ;
			if (cand.Q < 2U)
			{
				cand.Q = 2U;
			}
			Stm32f4ClockConsider(pBest, pLow, &cand, Target);
		}
	}
}

// The fastest clock at or below Target, the slowest one when Target is below
// all of them. The HSE when bHse, the HSI otherwise.
static bool Stm32f4ClockPlan(bool bHse, uint32_t SrcHz, uint32_t Target, Stm32f4Clock_t *pPlan)
{
	Stm32f4Clock_t best = { 0, 0, 0, 1, 1, 2, 0, 0, false };
	Stm32f4Clock_t low = best;

	if (bHse)
	{
		Stm32f4ClockSource(&best, &low, SYSTEM_SRC_HSE, SrcHz, Target);
	}
	else
	{
		Stm32f4ClockSource(&best, &low, SYSTEM_SRC_HSI, SYSTEM_HSI_FREQ, Target);
	}
	*pPlan = best.Hz != 0U ? best : low;

	return pPlan->Hz != 0U;
}

// HSEBYP changes only while the HSE is off: the oscillator first, then the bypass
static void Stm32f4HseOff(void)
{
	RCC->CR &= ~(RCC_CR_CSSON | RCC_CR_HSEON);
	(void)Stm32f4Wait(&RCC->CR, RCC_CR_HSERDY, false);
	RCC->CR &= ~RCC_CR_HSEBYP;
}

// The power controller clock, on while a PWR register is changed
static uint32_t Stm32f4PwrClockOn(void)
{
	uint32_t en = RCC->APB1ENR & RCC_APB1ENR_PWREN;

	RCC->APB1ENR |= RCC_APB1ENR_PWREN;
	(void)RCC->APB1ENR;

	return en;
}

static void Stm32f4PwrClockRestore(uint32_t En)
{
	if (En == 0U)
	{
		RCC->APB1ENR &= ~RCC_APB1ENR_PWREN;
	}
}

// Over-drive, needed above 168 MHz. The system clock is below 168 MHz when it
// changes, and the PLL runs when it is turned on.
static bool Stm32f4OverDrive(bool bOn)
{
#if defined(PWR_CR_ODEN)
	uint32_t en = Stm32f4PwrClockOn();
	bool ok = true;

	if (bOn)
	{
		PWR->CR |= PWR_CR_ODEN;
		ok = Stm32f4Wait(&PWR->CSR, PWR_CSR_ODRDY, true);
		if (ok)
		{
			PWR->CR |= PWR_CR_ODSWEN;
			ok = Stm32f4Wait(&PWR->CSR, PWR_CSR_ODSWRDY, true);
		}
		if (ok == false)
		{
			PWR->CR &= ~(PWR_CR_ODSWEN | PWR_CR_ODEN);
		}
		s_bOd = ok;
	}
	else
	{
		PWR->CR &= ~PWR_CR_ODSWEN;
		ok = Stm32f4Wait(&PWR->CSR, PWR_CSR_ODSWRDY, false);
		PWR->CR &= ~PWR_CR_ODEN;
		ok = Stm32f4Wait(&PWR->CSR, PWR_CSR_ODRDY, false) && ok;
		s_bOd = false;
	}
	Stm32f4PwrClockRestore(en);

	return ok;
#else
	return bOn == false;
#endif
}

// Select the system clock
static bool Stm32f4Switch(uint32_t Sw)
{
	RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | Sw;

	return Stm32f4SwsWait(Sw);
}

// Start the clock of the plan. The core ends on the HSI when it fails.
static bool Stm32f4ClockStart(const Stm32f4Clock_t *pClk, bool bBypass)
{
	uint32_t sw = RCC_CFGR_SW_HSI;

	// Also handle entry from a bootloader without a peripheral reset, or from
	// an earlier call: the HSI on and selected before the PLL and the HSE are
	// changed, the wait states for the fastest clock, over-drive off.
	RCC->CR |= RCC_CR_HSION;
	if (Stm32f4Wait(&RCC->CR, RCC_CR_HSIRDY, true) == false ||
		Stm32f4Switch(RCC_CFGR_SW_HSI) == false ||
		Stm32f4FlashLatency(Stm32f4Latency(SYSTEM_CORE_CLOCK)) == false)
	{
		return false;
	}
	RCC->CR &= ~RCC_CR_PLLON;
	(void)Stm32f4Wait(&RCC->CR, RCC_CR_PLLRDY, false);
	Stm32f4HseOff();
	RCC->CFGR = RCC_CFGR_SW_HSI;
	RCC->CIR = 0;
	if (s_bOd)
	{
		(void)Stm32f4OverDrive(false);
	}

	if (pClk->Src == SYSTEM_SRC_HSE)
	{
		if (bBypass)
		{
			RCC->CR |= RCC_CR_HSEBYP;
		}
		RCC->CR |= RCC_CR_HSEON;
		if (Stm32f4Wait(&RCC->CR, RCC_CR_HSERDY, true) == false)
		{
			Stm32f4HseOff();

			return false;
		}
		sw = RCC_CFGR_SW_HSE;
	}
	if (pClk->bPll)
	{
		RCC->PLLCFGR = (RCC->PLLCFGR & ~(RCC_PLLCFGR_PLLM_Msk | RCC_PLLCFGR_PLLN_Msk | RCC_PLLCFGR_PLLP_Msk |
										 RCC_PLLCFGR_PLLQ_Msk | RCC_PLLCFGR_PLLSRC_Msk)) |
					   (pClk->Src == SYSTEM_SRC_HSE ? RCC_PLLCFGR_PLLSRC_HSE : RCC_PLLCFGR_PLLSRC_HSI) |
					   (pClk->M << RCC_PLLCFGR_PLLM_Pos) | (pClk->N << RCC_PLLCFGR_PLLN_Pos) |
					   (((pClk->P >> 1) - 1U) << RCC_PLLCFGR_PLLP_Pos) | (pClk->Q << RCC_PLLCFGR_PLLQ_Pos);
		RCC->CR |= RCC_CR_PLLON;
		if (Stm32f4Wait(&RCC->CR, RCC_CR_PLLRDY, true) == false)
		{
			RCC->CR &= ~RCC_CR_PLLON;
			Stm32f4HseOff();

			return false;
		}
		sw = RCC_CFGR_SW_PLL;
	}
	if (pClk->Hz > SYSTEM_OD_ABOVE && Stm32f4OverDrive(true) == false)
	{
		RCC->CR &= ~RCC_CR_PLLON;
		Stm32f4HseOff();

		return false;
	}
	// The APB prescalers at 16 until SystemInit sets them: no bus runs above
	// its limit while the clock changes
	RCC->CFGR |= RCC_CFGR_PPRE1_DIV16 | RCC_CFGR_PPRE2_DIV16;
	if (Stm32f4Switch(sw) == false)
	{
		return false;
	}
	s_Sw = sw;
	s_Clk = *pClk;

	// The HSI stops when the clock does not use it
	if (pClk->Src != SYSTEM_SRC_HSI)
	{
		RCC->CR &= ~RCC_CR_HSION;
	}

	return Stm32f4FlashLatency(Stm32f4Latency(pClk->Hz));
}

// The APB prescaler field of the performance mode, of the divider nearest to
// Freq, 1 to 16, raised until the bus is within its limit
static uint32_t Stm32f4PpreField(int Idx, uint32_t Freq)
{
	uint32_t max = Idx == 0 ? SYSTEM_APB1_MAX : SYSTEM_APB2_MAX;
	uint32_t div = Freq == 0U ? 16U : (s_MainHz + (Freq >> 1)) / Freq;
	uint32_t field;

	if (div < 2U)
	{
		field = 0;
	}
	else if (div < 4U)
	{
		field = 4;
	}
	else if (div < 8U)
	{
		field = 5;
	}
	else if (div < 16U)
	{
		field = 6;
	}
	else
	{
		field = 7;
	}
	while (field < 7U && (field == 0U ? s_MainHz : s_MainHz >> ((field & 3U) + 1U)) > max)
	{
		field = field == 0U ? 4U : field + 1U;
	}

	return field;
}

// The prescaler of the low power mode keeps the APB frequency when the AHB
// divides by two
static uint32_t Stm32f4PpreLow(uint32_t Field)
{
	return Field > 4U ? Field - 1U : 0U;
}

void SystemInit(void)
{
	Stm32f4Clock_t clk;
	uint32_t target = g_McuOsc.CoreFreq;
	uint32_t src = g_McuOsc.CoreOsc.Freq;
	bool bHse = g_McuOsc.CoreOsc.Type != OSC_TYPE_RC && src >= SYSTEM_HSE_MIN && src <= SYSTEM_HSE_MAX;
	bool ok = false;
	uint32_t en;

#if (__FPU_PRESENT == 1) && (__FPU_USED == 1)
	// Enable CP10 and CP11 before any floating point instruction runs
	SCB->CPACR |= ((3UL << 20U) | (3UL << 22U));
#endif
	// Reset the RCC clock configuration to the default reset state
	RCC->CR |= (uint32_t)0x00000001;
	RCC->CFGR = 0x00000000;
	RCC->CR &= (uint32_t)0xFEF6FFFF;
	RCC->PLLCFGR = 0x24003010;
	RCC->CR &= (uint32_t)0xFFFBFFFF;
	RCC->CIR = 0x00000000;

#if defined (DATA_IN_ExtSRAM) || defined (DATA_IN_ExtSDRAM)
	SystemInit_ExtMemCtl();
#endif

	// Use this image's linked vectors, including an application in a DFU slot.
#ifdef __ICCARM__
	extern void (* const __vector_table[])(void);
	SCB->VTOR = (uint32_t)(uintptr_t)__vector_table;
#else
	SCB->VTOR = (uint32_t)(uintptr_t)__Vectors;
#endif
	__DSB();
	__ISB();

	// Regulator scale 1, the setting of the reset, the one the clock needs
	en = Stm32f4PwrClockOn();
	PWR->CR |= PWR_CR_VOS_Msk;
#if defined(PWR_CR_ODEN)
	s_bOd = (PWR->CR & PWR_CR_ODEN) != 0U;
#endif
	Stm32f4PwrClockRestore(en);

	if (target == 0U || target > SYSTEM_CORE_CLOCK)
	{
		target = SYSTEM_CORE_CLOCK;
	}
	if (bHse && Stm32f4ClockPlan(true, src, target, &clk))
	{
		ok = Stm32f4ClockStart(&clk, g_McuOsc.CoreOsc.Type == OSC_TYPE_TCXO);
	}
	// A crystal that does not start leaves the internal clock
	if (ok == false && Stm32f4ClockPlan(false, SYSTEM_HSI_FREQ, target, &clk))
	{
		ok = Stm32f4ClockStart(&clk, false);
	}
	if (ok == false)
	{
		// The HSI is the clock of the reset
		RCC->CR |= RCC_CR_HSION;
		(void)Stm32f4Wait(&RCC->CR, RCC_CR_HSIRDY, true);
		RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_HSI;
		(void)Stm32f4SwsWait(RCC_CFGR_SW_HSI);
		s_Sw = RCC_CFGR_SW_HSI;
		clk = (Stm32f4Clock_t){ SYSTEM_HSI_FREQ, SYSTEM_HSI_FREQ, SYSTEM_SRC_HSI, 1, 1, 2, 0, 0, false };
		s_Clk = clk;
		(void)Stm32f4FlashLatency(Stm32f4Latency(clk.Hz));
	}
	s_MainHz = clk.Hz;

	// The APB buses at the highest frequency within their limit
	s_PowerMode = SYSTEM_POWER_MODE_PERFORMANCE;
	s_Ppre[0] = Stm32f4PpreField(0, s_MainHz);
	s_Ppre[1] = Stm32f4PpreField(1, s_MainHz);
	RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE_Msk | RCC_CFGR_PPRE1_Msk | RCC_CFGR_PPRE2_Msk)) |
				(s_Ppre[0] << RCC_CFGR_PPRE1_Pos) | (s_Ppre[1] << RCC_CFGR_PPRE2_Pos);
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

// Frequency in effect of the APB clock, the divider nearest to Freq and within
// the limit of the bus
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
	field = Stm32f4PpreField(Idx, Freq);
	s_Ppre[Idx] = field;
	if (s_PowerMode == SYSTEM_POWER_MODE_LOW_POWER)
	{
		field = Stm32f4PpreLow(field);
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
static bool Stm32f4LfRunning(void)
{
	if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC)
	{
		return (RCC->CSR & RCC_CSR_LSIRDY) != 0U;
	}

	return (RCC->BDCR & RCC_BDCR_LSERDY) != 0U;
}

// LSEBYP changes only while the LSE is off: the oscillator first, then the bypass
static void Stm32f4LseOff(void)
{
	RCC->BDCR &= ~RCC_BDCR_LSEON;
	(void)Stm32f4Wait(&RCC->BDCR, RCC_BDCR_LSERDY, false);
	RCC->BDCR &= ~RCC_BDCR_LSEBYP;
}

// Start the oscillator and wait for it, the wait in us
static bool Stm32f4LfStart(uint32_t *pWaitUs)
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
	while (Stm32f4LfRunning() == false)
	{
		if (us >= SYSTEM_LF_START_MAX_US)
		{
			if (bRc)
			{
				RCC->CSR &= ~RCC_CSR_LSION;
			}
			else
			{
				Stm32f4LseOff();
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
static bool Stm32f4LfInUse(void)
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
	first = s_LfUsers == 0U && Stm32f4LfRunning() == false;
	__set_PRIMASK(state);
	if (first)
	{
		ready = Stm32f4LfStart(&us);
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
			if (s_bLfStarted && Stm32f4LfInUse() == false)
			{
				if (g_McuOsc.LowPwrOsc.Type == OSC_TYPE_RC)
				{
					RCC->CSR &= ~RCC_CSR_LSION;
				}
				else
				{
					Stm32f4LseOff();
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
static bool Stm32f4RunningMode(SYSTEM_POWER_MODE Mode)
{
	uint32_t cfgr = RCC->CFGR;
	bool bLow = s_PowerMode == SYSTEM_POWER_MODE_LOW_POWER;
	uint32_t p1 = bLow ? Stm32f4PpreLow(s_Ppre[0]) : s_Ppre[0];
	uint32_t p2 = bLow ? Stm32f4PpreLow(s_Ppre[1]) : s_Ppre[1];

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
		RCC->CFGR = cfgr | RCC_CFGR_HPRE_DIV2 | (Stm32f4PpreLow(s_Ppre[0]) << RCC_CFGR_PPRE1_Pos) |
					(Stm32f4PpreLow(s_Ppre[1]) << RCC_CFGR_PPRE2_Pos);
		(void)Stm32f4FlashLatency(Stm32f4Latency(s_MainHz >> 1));
	}
	else
	{
		(void)Stm32f4FlashLatency(Stm32f4Latency(s_MainHz));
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
	result = Mode == s_PowerMode || Stm32f4RunningMode(Mode);
	__set_PRIMASK(state);

	return result;
}

SYSTEM_POWER_MODE SystemPowerModeGet(void)
{
	return s_PowerMode;
}

// Stop mode leaves the HSI as the system clock: the HSE, the source of the
// PLL and the PLL are started again, over-drive when the clock needs it, and
// the clock of before is selected.
static void Stm32f4ClockRestore(uint32_t Cr)
{
	bool ok = true;

	if (((RCC->CFGR & RCC_CFGR_SWS_Msk) >> RCC_CFGR_SWS_Pos) == s_Sw)
	{
		return;
	}
	if ((Cr & RCC_CR_HSEON) != 0U)
	{
		RCC->CR |= RCC_CR_HSEON;
		ok = Stm32f4Wait(&RCC->CR, RCC_CR_HSERDY, true);
	}
	if (ok && (Cr & RCC_CR_PLLON) != 0U)
	{
		RCC->CR |= RCC_CR_PLLON;
		ok = Stm32f4Wait(&RCC->CR, RCC_CR_PLLRDY, true);
	}
	if (ok && s_Clk.Hz > SYSTEM_OD_ABOVE)
	{
		ok = Stm32f4OverDrive(true);
	}
	if (ok)
	{
		ok = Stm32f4Switch(s_Sw);
	}
	if (ok)
	{
		// The wake up left the HSI on: it stops when it was off before
		if ((Cr & RCC_CR_HSION) == 0U)
		{
			RCC->CR &= ~RCC_CR_HSION;
		}
	}
	else
	{
		// The source did not come back: the core runs on the HSI
		s_Sw = RCC_CFGR_SW_HSI;
		s_MainHz = SYSTEM_HSI_FREQ;
	}
}

// Stop, regulator in low power. The wake sources are the interrupts the
// application enabled through the drivers: a pin of the pin driver, the RTC.
void SystemSleep(void)
{
	uint32_t state;
	uint32_t scr;
	uint32_t cr;
	uint32_t pwr;

	if (__get_IPSR() != 0U)
	{
		return;
	}

	// Maskable wake interrupts stay pending until WFI has completed
	state = __get_PRIMASK();
	__disable_irq();
	RCC->APB1ENR |= RCC_APB1ENR_PWREN;
	(void)RCC->APB1ENR;
	cr = RCC->CR;

	// Over-drive is off in Stop: the core runs on the HSI first
	if (s_bOd)
	{
		RCC->CR |= RCC_CR_HSION;
		if (Stm32f4Wait(&RCC->CR, RCC_CR_HSIRDY, true) == false ||
			Stm32f4Switch(RCC_CFGR_SW_HSI) == false)
		{
			// The HSI does not start: the core stays awake on its clock
			RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | s_Sw;
			if ((cr & RCC_CR_HSION) == 0U)
			{
				RCC->CR &= ~RCC_CR_HSION;
			}
			__set_PRIMASK(state);

			return;
		}
		(void)Stm32f4OverDrive(false);
	}
	pwr = PWR->CR;
	PWR->CR = (pwr & ~PWR_CR_PDDS) | PWR_CR_LPDS | PWR_CR_CWUF;

	// The core wakes up on the HSI at the wait states of the clock before:
	// they cover the HSI too
	(void)Stm32f4FlashLatency(Stm32f4Latency(SYSTEM_HSI_FREQ > SystemCoreClock ? SYSTEM_HSI_FREQ : SystemCoreClock));
	scr = SCB->SCR;
	// Stop returns to this caller: never inherit SLEEPONEXIT
	SCB->SCR = (scr | SCB_SCR_SLEEPDEEP_Msk) & ~SCB_SCR_SLEEPONEXIT_Msk;
	__DSB();
	__WFI();
	__ISB();
	SCB->SCR = scr;
	PWR->CR = pwr;
	Stm32f4ClockRestore(cr);
	SystemCoreClockUpdate();
	(void)Stm32f4FlashLatency(Stm32f4Latency(SystemCoreClock));
	__set_PRIMASK(state);
}

#if defined (DATA_IN_ExtSRAM) && defined (DATA_IN_ExtSDRAM)
#if defined(STM32F427xx) || defined(STM32F437xx) || defined(STM32F429xx) || defined(STM32F439xx)\
 || defined(STM32F469xx) || defined(STM32F479xx)
/**
  * @brief  Setup the external memory controller.
  *         Called in startup_stm32f4xx.s before jump to main.
  *         This function configures the external memories (SRAM/SDRAM)
  *         This SRAM/SDRAM will be used as program data memory (including heap and stack).
  * @param  None
  * @retval None
  */
void SystemInit_ExtMemCtl(void)
{
  __IO uint32_t tmp = 0x00;

  register uint32_t tmpreg = 0, timeout = 0xFFFF;
  register __IO uint32_t index;

  /* Enable GPIOC, GPIOD, GPIOE, GPIOF, GPIOG, GPIOH and GPIOI interface clock */
  RCC->AHB1ENR |= 0x000001F8;

  /* Delay after an RCC peripheral clock enabling */
  tmp = READ_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOCEN);
  
  /* Connect PDx pins to FMC Alternate function */
  GPIOD->AFR[0]  = 0x00CCC0CC;
  GPIOD->AFR[1]  = 0xCCCCCCCC;
  /* Configure PDx pins in Alternate function mode */  
  GPIOD->MODER   = 0xAAAA0A8A;
  /* Configure PDx pins speed to 100 MHz */  
  GPIOD->OSPEEDR = 0xFFFF0FCF;
  /* Configure PDx pins Output type to push-pull */  
  GPIOD->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PDx pins */ 
  GPIOD->PUPDR   = 0x00000000;

  /* Connect PEx pins to FMC Alternate function */
  GPIOE->AFR[0]  = 0xC00CC0CC;
  GPIOE->AFR[1]  = 0xCCCCCCCC;
  /* Configure PEx pins in Alternate function mode */ 
  GPIOE->MODER   = 0xAAAA828A;
  /* Configure PEx pins speed to 100 MHz */ 
  GPIOE->OSPEEDR = 0xFFFFC3CF;
  /* Configure PEx pins Output type to push-pull */  
  GPIOE->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PEx pins */ 
  GPIOE->PUPDR   = 0x00000000;
  
  /* Connect PFx pins to FMC Alternate function */
  GPIOF->AFR[0]  = 0xCCCCCCCC;
  GPIOF->AFR[1]  = 0xCCCCCCCC;
  /* Configure PFx pins in Alternate function mode */   
  GPIOF->MODER   = 0xAA800AAA;
  /* Configure PFx pins speed to 50 MHz */ 
  GPIOF->OSPEEDR = 0xAA800AAA;
  /* Configure PFx pins Output type to push-pull */  
  GPIOF->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PFx pins */ 
  GPIOF->PUPDR   = 0x00000000;

  /* Connect PGx pins to FMC Alternate function */
  GPIOG->AFR[0]  = 0xCCCCCCCC;
  GPIOG->AFR[1]  = 0xCCCCCCCC;
  /* Configure PGx pins in Alternate function mode */ 
  GPIOG->MODER   = 0xAAAAAAAA;
  /* Configure PGx pins speed to 50 MHz */ 
  GPIOG->OSPEEDR = 0xAAAAAAAA;
  /* Configure PGx pins Output type to push-pull */  
  GPIOG->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PGx pins */ 
  GPIOG->PUPDR   = 0x00000000;
  
  /* Connect PHx pins to FMC Alternate function */
  GPIOH->AFR[0]  = 0x00C0CC00;
  GPIOH->AFR[1]  = 0xCCCCCCCC;
  /* Configure PHx pins in Alternate function mode */ 
  GPIOH->MODER   = 0xAAAA08A0;
  /* Configure PHx pins speed to 50 MHz */ 
  GPIOH->OSPEEDR = 0xAAAA08A0;
  /* Configure PHx pins Output type to push-pull */  
  GPIOH->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PHx pins */ 
  GPIOH->PUPDR   = 0x00000000;
  
  /* Connect PIx pins to FMC Alternate function */
  GPIOI->AFR[0]  = 0xCCCCCCCC;
  GPIOI->AFR[1]  = 0x00000CC0;
  /* Configure PIx pins in Alternate function mode */ 
  GPIOI->MODER   = 0x0028AAAA;
  /* Configure PIx pins speed to 50 MHz */ 
  GPIOI->OSPEEDR = 0x0028AAAA;
  /* Configure PIx pins Output type to push-pull */  
  GPIOI->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PIx pins */ 
  GPIOI->PUPDR   = 0x00000000;
  
/*-- FMC Configuration -------------------------------------------------------*/
  /* Enable the FMC interface clock */
  RCC->AHB3ENR |= 0x00000001;
  /* Delay after an RCC peripheral clock enabling */
  tmp = READ_BIT(RCC->AHB3ENR, RCC_AHB3ENR_FMCEN);

  FMC_Bank5_6->SDCR[0] = 0x000019E4;
  FMC_Bank5_6->SDTR[0] = 0x01115351;      
  
  /* SDRAM initialization sequence */
  /* Clock enable command */
  FMC_Bank5_6->SDCMR = 0x00000011; 
  tmpreg = FMC_Bank5_6->SDSR & 0x00000020; 
  while((tmpreg != 0) && (timeout-- > 0))
  {
    tmpreg = FMC_Bank5_6->SDSR & 0x00000020; 
  }

  /* Delay */
  for (index = 0; index<1000; index++);
  
  /* PALL command */
  FMC_Bank5_6->SDCMR = 0x00000012;           
  timeout = 0xFFFF;
  while((tmpreg != 0) && (timeout-- > 0))
  {
    tmpreg = FMC_Bank5_6->SDSR & 0x00000020; 
  }
  
  /* Auto refresh command */
  FMC_Bank5_6->SDCMR = 0x00000073;
  timeout = 0xFFFF;
  while((tmpreg != 0) && (timeout-- > 0))
  {
    tmpreg = FMC_Bank5_6->SDSR & 0x00000020; 
  }
 
  /* MRD register program */
  FMC_Bank5_6->SDCMR = 0x00046014;
  timeout = 0xFFFF;
  while((tmpreg != 0) && (timeout-- > 0))
  {
    tmpreg = FMC_Bank5_6->SDSR & 0x00000020; 
  } 
  
  /* Set refresh count */
  tmpreg = FMC_Bank5_6->SDRTR;
  FMC_Bank5_6->SDRTR = (tmpreg | (0x0000027C<<1));
  
  /* Disable write protection */
  tmpreg = FMC_Bank5_6->SDCR[0]; 
  FMC_Bank5_6->SDCR[0] = (tmpreg & 0xFFFFFDFF);

#if defined(STM32F427xx) || defined(STM32F437xx) || defined(STM32F429xx) || defined(STM32F439xx)
  /* Configure and enable Bank1_SRAM2 */
  FMC_Bank1->BTCR[2]  = 0x00001011;
  FMC_Bank1->BTCR[3]  = 0x00000201;
  FMC_Bank1E->BWTR[2] = 0x0fffffff;
#endif /* STM32F427xx || STM32F437xx || STM32F429xx || STM32F439xx */ 
#if defined(STM32F469xx) || defined(STM32F479xx)
  /* Configure and enable Bank1_SRAM2 */
  FMC_Bank1->BTCR[2]  = 0x00001091;
  FMC_Bank1->BTCR[3]  = 0x00110212;
  FMC_Bank1E->BWTR[2] = 0x0fffffff;
#endif /* STM32F469xx || STM32F479xx */

  (void)(tmp); 
}
#endif /* STM32F427xx || STM32F437xx || STM32F429xx || STM32F439xx || STM32F469xx || STM32F479xx */
#elif defined (DATA_IN_ExtSRAM) || defined (DATA_IN_ExtSDRAM)
/**
  * @brief  Setup the external memory controller.
  *         Called in startup_stm32f4xx.s before jump to main.
  *         This function configures the external memories (SRAM/SDRAM)
  *         This SRAM/SDRAM will be used as program data memory (including heap and stack).
  * @param  None
  * @retval None
  */
void SystemInit_ExtMemCtl(void)
{
  __IO uint32_t tmp = 0x00;
#if defined(STM32F427xx) || defined(STM32F437xx) || defined(STM32F429xx) || defined(STM32F439xx)\
 || defined(STM32F446xx) || defined(STM32F469xx) || defined(STM32F479xx)
#if defined (DATA_IN_ExtSDRAM)
  register uint32_t tmpreg = 0, timeout = 0xFFFF;
  register __IO uint32_t index;

#if defined(STM32F446xx)
  /* Enable GPIOA, GPIOC, GPIOD, GPIOE, GPIOF, GPIOG interface
      clock */
  RCC->AHB1ENR |= 0x0000007D;
#else
  /* Enable GPIOC, GPIOD, GPIOE, GPIOF, GPIOG, GPIOH and GPIOI interface 
      clock */
  RCC->AHB1ENR |= 0x000001F8;
#endif /* STM32F446xx */  
  /* Delay after an RCC peripheral clock enabling */
  tmp = READ_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOCEN);
  
#if defined(STM32F446xx)
  /* Connect PAx pins to FMC Alternate function */
  GPIOA->AFR[0]  |= 0xC0000000;
  GPIOA->AFR[1]  |= 0x00000000;
  /* Configure PDx pins in Alternate function mode */
  GPIOA->MODER   |= 0x00008000;
  /* Configure PDx pins speed to 50 MHz */
  GPIOA->OSPEEDR |= 0x00008000;
  /* Configure PDx pins Output type to push-pull */
  GPIOA->OTYPER  |= 0x00000000;
  /* No pull-up, pull-down for PDx pins */
  GPIOA->PUPDR   |= 0x00000000;

  /* Connect PCx pins to FMC Alternate function */
  GPIOC->AFR[0]  |= 0x00CC0000;
  GPIOC->AFR[1]  |= 0x00000000;
  /* Configure PDx pins in Alternate function mode */
  GPIOC->MODER   |= 0x00000A00;
  /* Configure PDx pins speed to 50 MHz */
  GPIOC->OSPEEDR |= 0x00000A00;
  /* Configure PDx pins Output type to push-pull */
  GPIOC->OTYPER  |= 0x00000000;
  /* No pull-up, pull-down for PDx pins */
  GPIOC->PUPDR   |= 0x00000000;
#endif /* STM32F446xx */

  /* Connect PDx pins to FMC Alternate function */
  GPIOD->AFR[0]  = 0x000000CC;
  GPIOD->AFR[1]  = 0xCC000CCC;
  /* Configure PDx pins in Alternate function mode */  
  GPIOD->MODER   = 0xA02A000A;
  /* Configure PDx pins speed to 50 MHz */  
  GPIOD->OSPEEDR = 0xA02A000A;
  /* Configure PDx pins Output type to push-pull */  
  GPIOD->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PDx pins */ 
  GPIOD->PUPDR   = 0x00000000;

  /* Connect PEx pins to FMC Alternate function */
  GPIOE->AFR[0]  = 0xC00000CC;
  GPIOE->AFR[1]  = 0xCCCCCCCC;
  /* Configure PEx pins in Alternate function mode */ 
  GPIOE->MODER   = 0xAAAA800A;
  /* Configure PEx pins speed to 50 MHz */ 
  GPIOE->OSPEEDR = 0xAAAA800A;
  /* Configure PEx pins Output type to push-pull */  
  GPIOE->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PEx pins */ 
  GPIOE->PUPDR   = 0x00000000;

  /* Connect PFx pins to FMC Alternate function */
  GPIOF->AFR[0]  = 0xCCCCCCCC;
  GPIOF->AFR[1]  = 0xCCCCCCCC;
  /* Configure PFx pins in Alternate function mode */   
  GPIOF->MODER   = 0xAA800AAA;
  /* Configure PFx pins speed to 50 MHz */ 
  GPIOF->OSPEEDR = 0xAA800AAA;
  /* Configure PFx pins Output type to push-pull */  
  GPIOF->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PFx pins */ 
  GPIOF->PUPDR   = 0x00000000;

  /* Connect PGx pins to FMC Alternate function */
  GPIOG->AFR[0]  = 0xCCCCCCCC;
  GPIOG->AFR[1]  = 0xCCCCCCCC;
  /* Configure PGx pins in Alternate function mode */ 
  GPIOG->MODER   = 0xAAAAAAAA;
  /* Configure PGx pins speed to 50 MHz */ 
  GPIOG->OSPEEDR = 0xAAAAAAAA;
  /* Configure PGx pins Output type to push-pull */  
  GPIOG->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PGx pins */ 
  GPIOG->PUPDR   = 0x00000000;

#if defined(STM32F427xx) || defined(STM32F437xx) || defined(STM32F429xx) || defined(STM32F439xx)\
 || defined(STM32F469xx) || defined(STM32F479xx)  
  /* Connect PHx pins to FMC Alternate function */
  GPIOH->AFR[0]  = 0x00C0CC00;
  GPIOH->AFR[1]  = 0xCCCCCCCC;
  /* Configure PHx pins in Alternate function mode */ 
  GPIOH->MODER   = 0xAAAA08A0;
  /* Configure PHx pins speed to 50 MHz */ 
  GPIOH->OSPEEDR = 0xAAAA08A0;
  /* Configure PHx pins Output type to push-pull */  
  GPIOH->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PHx pins */ 
  GPIOH->PUPDR   = 0x00000000;
  
  /* Connect PIx pins to FMC Alternate function */
  GPIOI->AFR[0]  = 0xCCCCCCCC;
  GPIOI->AFR[1]  = 0x00000CC0;
  /* Configure PIx pins in Alternate function mode */ 
  GPIOI->MODER   = 0x0028AAAA;
  /* Configure PIx pins speed to 50 MHz */ 
  GPIOI->OSPEEDR = 0x0028AAAA;
  /* Configure PIx pins Output type to push-pull */  
  GPIOI->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PIx pins */ 
  GPIOI->PUPDR   = 0x00000000;
#endif /* STM32F427xx || STM32F437xx || STM32F429xx || STM32F439xx || STM32F469xx || STM32F479xx */
  
/*-- FMC Configuration -------------------------------------------------------*/
  /* Enable the FMC interface clock */
  RCC->AHB3ENR |= 0x00000001;
  /* Delay after an RCC peripheral clock enabling */
  tmp = READ_BIT(RCC->AHB3ENR, RCC_AHB3ENR_FMCEN);

  /* Configure and enable SDRAM bank1 */
#if defined(STM32F446xx)
  FMC_Bank5_6->SDCR[0] = 0x00001954;
#else  
  FMC_Bank5_6->SDCR[0] = 0x000019E4;
#endif /* STM32F446xx */
  FMC_Bank5_6->SDTR[0] = 0x01115351;      
  
  /* SDRAM initialization sequence */
  /* Clock enable command */
  FMC_Bank5_6->SDCMR = 0x00000011; 
  tmpreg = FMC_Bank5_6->SDSR & 0x00000020; 
  while((tmpreg != 0) && (timeout-- > 0))
  {
    tmpreg = FMC_Bank5_6->SDSR & 0x00000020; 
  }

  /* Delay */
  for (index = 0; index<1000; index++);
  
  /* PALL command */
  FMC_Bank5_6->SDCMR = 0x00000012;           
  timeout = 0xFFFF;
  while((tmpreg != 0) && (timeout-- > 0))
  {
    tmpreg = FMC_Bank5_6->SDSR & 0x00000020; 
  }
  
  /* Auto refresh command */
#if defined(STM32F446xx)
  FMC_Bank5_6->SDCMR = 0x000000F3;
#else  
  FMC_Bank5_6->SDCMR = 0x00000073;
#endif /* STM32F446xx */
  timeout = 0xFFFF;
  while((tmpreg != 0) && (timeout-- > 0))
  {
    tmpreg = FMC_Bank5_6->SDSR & 0x00000020; 
  }
 
  /* MRD register program */
#if defined(STM32F446xx)
  FMC_Bank5_6->SDCMR = 0x00044014;
#else  
  FMC_Bank5_6->SDCMR = 0x00046014;
#endif /* STM32F446xx */
  timeout = 0xFFFF;
  while((tmpreg != 0) && (timeout-- > 0))
  {
    tmpreg = FMC_Bank5_6->SDSR & 0x00000020; 
  } 
  
  /* Set refresh count */
  tmpreg = FMC_Bank5_6->SDRTR;
#if defined(STM32F446xx)
  FMC_Bank5_6->SDRTR = (tmpreg | (0x0000050C<<1));
#else    
  FMC_Bank5_6->SDRTR = (tmpreg | (0x0000027C<<1));
#endif /* STM32F446xx */
  
  /* Disable write protection */
  tmpreg = FMC_Bank5_6->SDCR[0]; 
  FMC_Bank5_6->SDCR[0] = (tmpreg & 0xFFFFFDFF);
#endif /* DATA_IN_ExtSDRAM */
#endif /* STM32F427xx || STM32F437xx || STM32F429xx || STM32F439xx || STM32F446xx || STM32F469xx || STM32F479xx */

#if defined(STM32F405xx) || defined(STM32F415xx) || defined(STM32F407xx) || defined(STM32F417xx)\
 || defined(STM32F427xx) || defined(STM32F437xx) || defined(STM32F429xx) || defined(STM32F439xx)\
 || defined(STM32F469xx) || defined(STM32F479xx) || defined(STM32F412Zx) || defined(STM32F412Vx)

#if defined(DATA_IN_ExtSRAM)
/*-- GPIOs Configuration -----------------------------------------------------*/
   /* Enable GPIOD, GPIOE, GPIOF and GPIOG interface clock */
  RCC->AHB1ENR   |= 0x00000078;
  /* Delay after an RCC peripheral clock enabling */
  tmp = READ_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIODEN);
  
  /* Connect PDx pins to FMC Alternate function */
  GPIOD->AFR[0]  = 0x00CCC0CC;
  GPIOD->AFR[1]  = 0xCCCCCCCC;
  /* Configure PDx pins in Alternate function mode */  
  GPIOD->MODER   = 0xAAAA0A8A;
  /* Configure PDx pins speed to 100 MHz */  
  GPIOD->OSPEEDR = 0xFFFF0FCF;
  /* Configure PDx pins Output type to push-pull */  
  GPIOD->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PDx pins */ 
  GPIOD->PUPDR   = 0x00000000;

  /* Connect PEx pins to FMC Alternate function */
  GPIOE->AFR[0]  = 0xC00CC0CC;
  GPIOE->AFR[1]  = 0xCCCCCCCC;
  /* Configure PEx pins in Alternate function mode */ 
  GPIOE->MODER   = 0xAAAA828A;
  /* Configure PEx pins speed to 100 MHz */ 
  GPIOE->OSPEEDR = 0xFFFFC3CF;
  /* Configure PEx pins Output type to push-pull */  
  GPIOE->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PEx pins */ 
  GPIOE->PUPDR   = 0x00000000;

  /* Connect PFx pins to FMC Alternate function */
  GPIOF->AFR[0]  = 0x00CCCCCC;
  GPIOF->AFR[1]  = 0xCCCC0000;
  /* Configure PFx pins in Alternate function mode */   
  GPIOF->MODER   = 0xAA000AAA;
  /* Configure PFx pins speed to 100 MHz */ 
  GPIOF->OSPEEDR = 0xFF000FFF;
  /* Configure PFx pins Output type to push-pull */  
  GPIOF->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PFx pins */ 
  GPIOF->PUPDR   = 0x00000000;

  /* Connect PGx pins to FMC Alternate function */
  GPIOG->AFR[0]  = 0x00CCCCCC;
  GPIOG->AFR[1]  = 0x000000C0;
  /* Configure PGx pins in Alternate function mode */ 
  GPIOG->MODER   = 0x00085AAA;
  /* Configure PGx pins speed to 100 MHz */ 
  GPIOG->OSPEEDR = 0x000CAFFF;
  /* Configure PGx pins Output type to push-pull */  
  GPIOG->OTYPER  = 0x00000000;
  /* No pull-up, pull-down for PGx pins */ 
  GPIOG->PUPDR   = 0x00000000;
  
/*-- FMC/FSMC Configuration --------------------------------------------------*/
  /* Enable the FMC/FSMC interface clock */
  RCC->AHB3ENR         |= 0x00000001;

#if defined(STM32F427xx) || defined(STM32F437xx) || defined(STM32F429xx) || defined(STM32F439xx)
  /* Delay after an RCC peripheral clock enabling */
  tmp = READ_BIT(RCC->AHB3ENR, RCC_AHB3ENR_FMCEN);
  /* Configure and enable Bank1_SRAM2 */
  FMC_Bank1->BTCR[2]  = 0x00001011;
  FMC_Bank1->BTCR[3]  = 0x00000201;
  FMC_Bank1E->BWTR[2] = 0x0fffffff;
#endif /* STM32F427xx || STM32F437xx || STM32F429xx || STM32F439xx */ 
#if defined(STM32F469xx) || defined(STM32F479xx)
  /* Delay after an RCC peripheral clock enabling */
  tmp = READ_BIT(RCC->AHB3ENR, RCC_AHB3ENR_FMCEN);
  /* Configure and enable Bank1_SRAM2 */
  FMC_Bank1->BTCR[2]  = 0x00001091;
  FMC_Bank1->BTCR[3]  = 0x00110212;
  FMC_Bank1E->BWTR[2] = 0x0fffffff;
#endif /* STM32F469xx || STM32F479xx */
#if defined(STM32F405xx) || defined(STM32F415xx) || defined(STM32F407xx)|| defined(STM32F417xx)\
   || defined(STM32F412Zx) || defined(STM32F412Vx)
  /* Delay after an RCC peripheral clock enabling */
  tmp = READ_BIT(RCC->AHB3ENR, RCC_AHB3ENR_FSMCEN);
  /* Configure and enable Bank1_SRAM2 */
  FSMC_Bank1->BTCR[2]  = 0x00001011;
  FSMC_Bank1->BTCR[3]  = 0x00000201;
  FSMC_Bank1E->BWTR[2] = 0x0FFFFFFF;
#endif /* STM32F405xx || STM32F415xx || STM32F407xx || STM32F417xx || STM32F412Zx || STM32F412Vx */

#endif /* DATA_IN_ExtSRAM */
#endif /* STM32F405xx || STM32F415xx || STM32F407xx || STM32F417xx || STM32F427xx || STM32F437xx ||\
          STM32F429xx || STM32F439xx || STM32F469xx || STM32F479xx || STM32F412Zx || STM32F412Vx  */ 
  (void)(tmp); 
}
#endif /* DATA_IN_ExtSRAM && DATA_IN_ExtSDRAM */
/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */
/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/

