/*--------------------------------------------------------------------------
File   : system_LPC17xx.c

Author : Hoang Nguyen Hoan          Jan. 23, 2012

Desc   : Implementation of CMSIS Cortex-M3 Device for LPC17xx Device Series

Copyright (c) 2012, I-SYST inc., all rights reserved

Permission to use, copy, modify, and distribute this software for any purpose
with or without fee is hereby granted, provided that the above copyright
notice and this permission notice appear in all copies, and none of the
names : I-SYST or its contributors may be used to endorse or
promote products derived from this software without specific prior written
permission.

For info or contributing contact : hnhoan at i-syst dot com

THIS SOFTWARE IS PROVIDED BY THE REGENTS AND CONTRIBUTORS ``AS IS'' AND ANY
EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE REGENTS OR CONTRIBUTORS BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

----------------------------------------------------------------------------
Modified by          Date              Description

----------------------------------------------------------------------------*/
#include <stdint.h>
#include <string.h>

#include "LPC17xx.h"
#include "system_LPC17xx.h"
#include "coredev/system_core_clock.h"
#include "idelay.h"
#include "system_core_clock_calibration.h"

#define IRC_FREQ				(4000000UL)		/* Internal RC freq */
#define IRC_ACCURACY			10000U			/* ppm, UM10360 +/-1 percent */
#define RTC_FREQ				(32768UL)		/* RTC frequency */
#define LPC17_OSC_WAIT_MAX		1000000U		/* Bounded status reads */
#define LPC17_PLL_WAIT_MAX		1000000U		/* Bounded status reads */

typedef struct {
	uint64_t Numerator;
	uint32_t Denominator;
	uint32_t PllCfg;
	uint32_t CpuDiv;
	uint32_t PllFreq;
	uint32_t UsbExact;
} Lpc17ClockConfig_t;

static const uint8_t s_Lpc17PclkDividers[] = {4, 1, 2, 8};

// Preserve the legacy IRC startup unless the application supplies its board descriptor.
__WEAK McuOsc_t g_McuOsc = {
	{OSC_TYPE_RC, IRC_FREQ, IRC_ACCURACY, 0},
	{OSC_TYPE_XTAL, RTC_FREQ, 0, 0},
	false,
	0,
	CORE_FREQ	// Default startup rate when the board supplies no descriptor
};

/*
 * This variable indicates actual Core Clock (cclk) in Hz
 * Update this by calling SystemCoreClockUpdate.
 *
 * Default on reset, internal RC is selected
 */
uint32_t SystemCoreClock = IRC_FREQ;/*!< System Clock Frequency (Core Clock)*/
extern uint32_t SystemMicroSecLoopCnt;
// nsDelay loops per ns, 16 fraction bits: 1000000 loops per second
uint32_t SystemnsDelayFactor = 65UL;
extern void (* const __Vectors[])(void);

// Optional initialized AHB RAM section supplied by the application linker.
extern unsigned char __data_ahb_loc__[] __attribute__((weak));
extern unsigned char __data_ahb_start__[] __attribute__((weak));
extern unsigned char __data_ahb_size__ __attribute__((weak));

// A timed-out PLL disconnect or stop leaves the active clock uncertain.
static bool s_ClockUnknown;
static uint32_t s_HfUsers;
static uint32_t s_LfUsers;
static uint32_t s_PerformanceDiv;		// CPU divider set by SystemInit
static SYSTEM_POWER_MODE s_PowerMode;

// No system-control register access may interrupt the two feed writes.
static void Lpc17PllFeed(volatile uint32_t *pFeed)
{
	uint32_t primask = __get_PRIMASK();

	__disable_irq();
	*pFeed = 0xAA;
	*pFeed = 0x55;
	__set_PRIMASK(primask);
}

static bool Lpc17HasRtcCrystal(void)
{
	return g_McuOsc.LowPwrOsc.Type == OSC_TYPE_XTAL && g_McuOsc.LowPwrOsc.Freq == RTC_FREQ;
}

// PLL0STAT contains the multiplier and predivider accepted by the feed sequence.
static uint32_t Lpc17CpuInputClock(uint32_t MainFreq)
{
	uint32_t input;
	uint32_t status;
	uint32_t m;
	uint32_t n;

	if (s_ClockUnknown)
	{
		return 0;
	}
	switch (LPC_SC->CLKSRCSEL & 3U)
	{
		case CLKSRCSEL_IRC:
			input = IRC_FREQ;
			break;
		case CLKSRCSEL_MAIN:
			input = MainFreq;
			break;
		case CLKSRCSEL_RTC:
			input = Lpc17HasRtcCrystal() ? RTC_FREQ : 0U;
			break;
		default:
			return 0;
	}
	status = LPC_SC->PLL0STAT;
	if (status & (1U << 25))
	{
		m = (status & 0x7FFFU) + 1U;
		n = ((status >> 16) & 0xFFU) + 1U;

		input = (uint32_t)((uint64_t)input * 2U * m / n);
	}

	return input;
}

static uint32_t Lpc17CoreClockAtDivider(uint32_t Div)
{
	uint32_t mainFreq = 0;

	if (g_McuOsc.CoreOsc.Type == OSC_TYPE_XTAL || g_McuOsc.CoreOsc.Type == OSC_TYPE_TCXO)
	{
		mainFreq = g_McuOsc.CoreOsc.Freq;
	}
	return Lpc17CpuInputClock(mainFreq) / Div;
}

uint32_t SystemCoreClockGet(void)
{
	return Lpc17CoreClockAtDivider((LPC_SC->CCLKCFG & 0xFFU) + 1U);
}

uint32_t SystemPeriphClockGet(int Idx)
{
	uint32_t select;
	uint32_t div;

	if (Idx == LPC17_PCLK_RTC)
	{
		return SystemCoreClockGet() / 8U;
	}
	// Reserved PCLKSEL fields have no peripheral clock to report.
	if (Idx < 0 || Idx >= 32 || Idx == 5 || Idx == 9 || Idx == 20 || Idx == 28)
	{
		return 0;
	}
	select = Idx < 16 ? LPC_SC->PCLKSEL0 : LPC_SC->PCLKSEL1;
	select = (select >> (2U * ((uint32_t)Idx & 15U))) & 3U;
	div = s_Lpc17PclkDividers[select];
	if (select == 3U && Idx >= LPC17_PCLK_CAN1 && Idx <= LPC17_PCLK_ACF)
	{
		div = 6;
	}

	return SystemCoreClockGet() / div;
}

uint32_t SystemPeriphClockSet(int Idx, uint32_t Freq)
{
	uint32_t core;
	uint32_t bestdiv = 0;
	uint32_t bestsel = 0;
	uint64_t besterror = 0;
	uint32_t mask;
	uint32_t value;
	uint32_t primask;
	volatile uint32_t *reg;

	if (Idx == LPC17_PCLK_RTC || (Idx >= LPC17_PCLK_CAN1 && Idx <= LPC17_PCLK_ACF))
	{
		return SystemPeriphClockGet(Idx);
	}
	if (Idx < 0 || Idx >= 32 || Idx == 5 || Idx == 9 || Idx == 20 || Idx == 28)
	{
		return 0;
	}
	core = SystemCoreClockGet();
	if (core == 0U)
	{
		return 0;
	}
	for (uint32_t sel = 0; sel < 4; sel++)
	{
		uint32_t div = s_Lpc17PclkDividers[sel];
		uint64_t target = (uint64_t)Freq * div;
		uint64_t error = target > core ? target - core : core - target;

		// Compare rational errors before truncating Hz; ties select the slower clock.
		if (bestdiv == 0 || error * bestdiv < besterror * div ||
			(error * bestdiv == besterror * div && div > bestdiv))
		{
			bestdiv = div;
			bestsel = sel;
			besterror = error;
		}
	}
	reg = Idx < 16 ? &LPC_SC->PCLKSEL0 : &LPC_SC->PCLKSEL1;
	mask = 3U << (2U * ((uint32_t)Idx & 15U));
	value = bestsel << (2U * ((uint32_t)Idx & 15U));
	primask = __get_PRIMASK();
	__disable_irq();
	*reg = (*reg & ~mask) | value;
	__set_PRIMASK(primask);

	return core / bestdiv;
}

static void Lpc17UpdateDelayClock(uint32_t Freq)
{
	SystemCoreClock = Freq;
	(void)ArmDelayClockSetDivisors(Freq, 11000000UL, 3000000UL);
}

void SystemCoreClockUpdate(void)
{
	Lpc17UpdateDelayClock(SystemCoreClockGet());
}

static void Lpc17ClockUnknown(void)
{
	s_ClockUnknown = true;
	Lpc17UpdateDelayClock(0);
}

// Flash access time for a CPU clock: FLASHTIM is the number of access clocks
// minus one, one clock per 20 MHz, 6 clocks at most (UM10360 table 49)
static void Lpc17FlashTime(uint32_t Freq)
{
	uint32_t tim;

	tim = 0;
	if (Freq > 0U)
	{
		tim = (Freq - 1U) / 20000000U;
	}
	if (tim > 5U)
	{
		tim = 5U;
	}
	LPC_SC->FLASHCFG = (LPC_SC->FLASHCFG & ~0xF000U) | (tim << 12);
}

// Compare both dividers bracketing Request at the exact PLL ratio.
static void Lpc17ClockCandidate(Lpc17ClockConfig_t *pBest, uint32_t Request,
	uint32_t Input, uint32_t M, uint32_t N)
{
	uint64_t numerator = M ? (uint64_t)Input * 2U * M : Input;
	uint64_t limit = (uint64_t)Request * N;
	uint64_t error;
	uint64_t bestError;
	uint64_t bestTarget;
	uint32_t first;
	uint32_t last;
	uint32_t div;
	uint32_t denominator;
	uint32_t usb = 0;

	if (M != 0)
	{
		if (numerator < 275000000ULL * N || numerator > 550000000ULL * N)
		{
			return;
		}
		usb = numerator % (96000000ULL * N) == 0;
	}
	first = (uint32_t)(numerator / limit);
	if (first < 1U)
	{
		first = 1U;
	}
	if (first > 256U)
	{
		first = 256U;
	}
	last = first < 256U ? first + 1U : first;
	for (div = first; div <= last; div++)
	{
		denominator = N * div;
		if (numerator > (uint64_t)LPC17_MAX_CORE_FREQ * denominator)
		{
			continue;
		}
		error = numerator > limit * div ? numerator - limit * div : limit * div - numerator;
		bestTarget = (uint64_t)Request * pBest->Denominator;
		bestError = pBest->Numerator > bestTarget ? pBest->Numerator - bestTarget : bestTarget - pBest->Numerator;
		error *= pBest->Denominator;
		bestError *= denominator;
		if (pBest->Denominator == 0U || error < bestError ||
			(error == bestError && (numerator * pBest->Denominator < pBest->Numerator * denominator ||
			(numerator * pBest->Denominator == pBest->Numerator * denominator &&
			 pBest->PllFreq != 0U && usb > pBest->UsbExact))))
		{
			pBest->Numerator = numerator;
			pBest->Denominator = denominator;
			pBest->PllCfg = M ? ((N - 1U) << 16) | (M - 1U) : 0;
			pBest->CpuDiv = div;
			pBest->PllFreq = M ? (uint32_t)(numerator / N) : 0;
			pBest->UsbExact = usb;
		}
	}
}

static Lpc17ClockConfig_t Lpc17ClockSelect(uint32_t Request, uint32_t Input)
{
	Lpc17ClockConfig_t best = {0};

	Lpc17ClockCandidate(&best, Request, Input, 0, 1);
	for (uint32_t n = 1; n <= 32; n++)
	{
		for (uint32_t m = 6; m <= 512; m++)
		{
			Lpc17ClockCandidate(&best, Request, Input, m, n);
		}
	}

	return best;
}

static uint32_t Lpc17SetCoreClock(uint32_t ClkFreq, uint32_t clksrcsel, const Lpc17ClockConfig_t *pClock)
{
	uint32_t temp = 0;
	Lpc17ClockConfig_t clock = *pClock;

	// Six flash clocks are safe throughout clock-source and divider changes.
	LPC_SC->FLASHCFG = (LPC_SC->FLASHCFG & ~0xF000U) | 0x5000U;

	/* Init system clock */

	if (clksrcsel == CLKSRCSEL_MAIN)
	{
		uint32_t wait = LPC17_OSC_WAIT_MAX;

		// Select MAIN clk source
		// OSCEN - Oscillator enable
		temp = 0x20;
		clksrcsel = CLKSRCSEL_MAIN;
		if (ClkFreq > 15000000U)
			temp |= 0x10;	/* Oscillator range 15MHz-25MHz */

		if ((LPC_SC->SCS & 0x20U) != 0 && (LPC_SC->SCS & 0x10U) != (temp & 0x10U))
		{
			// The caller already refused a range change on the active source.
			LPC_SC->SCS &= ~0x20U;
			while ((LPC_SC->SCS & 0x40U) != 0)
			{
				if (--wait == 0)
				{
					return 0;
				}
			}
			wait = LPC17_OSC_WAIT_MAX;
		}
		LPC_SC->SCS = (LPC_SC->SCS & ~0x30U) | temp;
		// OSCSTAT (bit 6) must be set before selecting the main oscillator.
		while ((LPC_SC->SCS & (1U << 6)) == 0U)
		{
			if (--wait == 0U)
			{
				// The source/divider/PLL and clock globals have not changed.
				return 0;
			}
		}

	}


	// Disconnect the CPU before disabling PLL0 (UM10360 section 4.5.13).
	if ((LPC_SC->PLL0STAT & (1U << 25)) != 0U ||
		(LPC_SC->PLL0CON & 2U) != 0U)
	{
		LPC_SC->PLL0CON = 1;
		Lpc17PllFeed(&LPC_SC->PLL0FEED);
		temp = LPC17_PLL_WAIT_MAX;
		while ((LPC_SC->PLL0STAT & (1U << 25)) != 0U)
		{
			if (--temp == 0U)
			{
				// Keep a possibly active CPU clock enabled
				Lpc17ClockUnknown();

				return 0;
			}
		}
	}

	LPC_SC->PLL0CON = 0;
	Lpc17PllFeed(&LPC_SC->PLL0FEED);
	temp = LPC17_PLL_WAIT_MAX;
	while ((LPC_SC->PLL0STAT & (3U << 24)) != 0U)
	{
		if (--temp == 0U)
		{
			Lpc17ClockUnknown();

			return 0;
		}
	}

	LPC_SC->CCLKCFG = clock.CpuDiv - 1U;
	LPC_SC->CLKSRCSEL = clksrcsel;
	s_ClockUnknown = false;
	if (clock.PllFreq != 0)
	{
		LPC_SC->PLL0CFG = clock.PllCfg;
		Lpc17PllFeed(&LPC_SC->PLL0FEED);

		LPC_SC->PLL0CON   = 0x01;
		Lpc17PllFeed(&LPC_SC->PLL0FEED);
		// PLOCK0 is unreliable outside 100 kHz..20 MHz reference frequency.
		temp = ((clock.PllCfg >> 16) & 0xFFU) + 1U;
		if (ClkFreq < 100000U * temp || ClkFreq > 20000000U * temp)
		{
			volatile uint32_t wait;

			// CPU still runs at FIN / CpuDiv. UM10360 4.5.6 requires
			// 200 / FREF seconds below 100 kHz, or 500 us above 20 MHz.
			if (ClkFreq < 100000U * temp)
			{
				wait = (200U * temp + clock.CpuDiv - 1U) / clock.CpuDiv;
			}
			else
			{
				wait = (ClkFreq + 2000U * clock.CpuDiv - 1U) /
					(2000U * clock.CpuDiv);
			}
			// A volatile decrement consumes at least one CPU cycle per count.
			// Loop overhead and interrupts only extend this minimum delay.
			while (wait != 0)
			{
				__NOP();
				wait--;
			}
		}
		else
		{
			// Within the reliable range, do not connect without reported lock.
			temp = LPC17_PLL_WAIT_MAX;
			while ((LPC_SC->PLL0STAT & (1U << 26)) == 0U)
			{
				if (--temp == 0U)
				{
					// The CPU runs from the input through its divider
					Lpc17UpdateDelayClock(ClkFreq / clock.CpuDiv);

					return 0;
				}
			}
		}

		LPC_SC->PLL0CON   = 0x03;
		Lpc17PllFeed(&LPC_SC->PLL0FEED);
		temp = LPC17_PLL_WAIT_MAX;
		while ((LPC_SC->PLL0STAT & (1U << 25)) == 0U)
		{
			if (--temp == 0U)
			{
				// Cancel a pending connection, but keep PLL0 enabled in case
				// the hardware connects late or cannot acknowledge disconnect.
				LPC_SC->PLL0CON = 0x01;
				Lpc17PllFeed(&LPC_SC->PLL0FEED);

				temp = LPC17_PLL_WAIT_MAX;
				while ((LPC_SC->PLL0STAT & (1U << 25)) != 0U)
				{
					if (--temp == 0U)
					{
						break;
					}
				}
				if (temp == 0U)
				{
					Lpc17ClockUnknown();
				}
				else
				{
					Lpc17UpdateDelayClock(ClkFreq / clock.CpuDiv);
				}

				return 0;
			}
		}

		// USB needs MAIN input and an even division to exactly 48 MHz.
		// A rounded CPU rate alone does not establish a usable USB clock.
		if (clksrcsel == CLKSRCSEL_MAIN && clock.UsbExact)
		{
			LPC_SC->USBCLKCFG = clock.PllFreq / 48000000U - 1U;
		}
	}

	Lpc17UpdateDelayClock(Lpc17CpuInputClock(ClkFreq) / clock.CpuDiv);

	// Reduce access time only after the resulting CPU clock is known.
	Lpc17FlashTime(SystemCoreClock);

	return SystemCoreClock;
}

// CPU clock closest to CoreFreq from the input ClkFreq on Source, with PLL0
// when UsePll, the undivided input otherwise. Startup only.
static uint32_t Lpc17CoreClockSet(uint32_t CoreFreq, uint32_t ClkFreq, uint32_t Source,
		bool UsePll)
{
	Lpc17ClockConfig_t clock;
	uint32_t state;
	uint32_t result;
	bool rangeChange;

	// ClkFreq describes a physical input, not the requested CPU rate.
	if (ClkFreq < 1000000U || ClkFreq > 25000000U)
	{
		return 0;
	}

	if (CoreFreq == 0U || CoreFreq > LPC17_MAX_CORE_FREQ)
	{
		CoreFreq = LPC17_MAX_CORE_FREQ;
	}
	if (UsePll)
	{
		clock = Lpc17ClockSelect(CoreFreq, ClkFreq);
	}
	else
	{
		// Startup recovery must not depend on a working PLL.
		memset(&clock, 0, sizeof(clock));
		Lpc17ClockCandidate(&clock, CoreFreq, ClkFreq, 0, 1);
	}

	state = __get_PRIMASK();
	result = 0;
	__disable_irq();
	// Never change the range of an oscillator feeding the CPU, as one left
	// running by a bootloader.
	rangeChange = Source == CLKSRCSEL_MAIN &&
		(LPC_SC->CLKSRCSEL & 3U) == CLKSRCSEL_MAIN &&
		((LPC_SC->SCS & 0x10U) != (ClkFreq > 15000000U ? 0x10U : 0U));
	if (!rangeChange)
	{
		result = Lpc17SetCoreClock(ClkFreq, Source, &clock);
	}
	__set_PRIMASK(state);
	return result;
}

// CPU clock at the board startup rate, or the closest rate, from an oscillator of
// g_McuOsc.CoreOsc: the 4 MHz IRC, a crystal or an external clock on XTAL1.
static bool Lpc17CoreClockSelect(OSC_TYPE ClkSrc, uint32_t OscFreq)
{
	uint32_t source;

	if (ClkSrc == OSC_TYPE_RC && OscFreq == IRC_FREQ)
	{
		source = CLKSRCSEL_IRC;
	}
	else if ((ClkSrc == OSC_TYPE_XTAL || ClkSrc == OSC_TYPE_TCXO) &&
		OscFreq >= 1000000U && OscFreq <= 25000000U)
	{
		// XTAL1 external drive uses the same oscillator enable/ready sequence
		// as a crystal (UM10360 4.3.2); no separate bypass bit is present.
		source = CLKSRCSEL_MAIN;
	}
	else
	{
		return false;
	}

	if (Lpc17CoreClockSet(g_McuOsc.CoreFreq, OscFreq, source, true) == 0)
	{
		return false;
	}
	if (ClkSrc == OSC_TYPE_RC && g_McuOsc.CoreOsc.Type != OSC_TYPE_RC)
	{
		// External accuracy and crystal load do not describe the internal RC.
		// Retain application calibration when the descriptor already is RC.
		g_McuOsc.CoreOsc.Accuracy = IRC_ACCURACY;
		g_McuOsc.CoreOsc.LoadCap = 0;
	}
	g_McuOsc.CoreOsc.Type = ClkSrc;
	g_McuOsc.CoreOsc.Freq = OscFreq;

	return true;
}

/**
 * Initialize the system
 *
 * @param  none
 * @return none
 *
 * @brief  Setup the microcontroller system.
 *         Initialize the System.
 */
void SystemInit (void)
{
	size_t ahbsize = (size_t)&__data_ahb_size__;

	// Select this image's vectors, including when linked in the DFU slot.
	SCB->VTOR = (uint32_t)(uintptr_t)__Vectors;
	__DSB();
	__ISB();

	// ResetEntry initializes local SRAM before calling SystemInit.
	// Copy the separate AHB load image before application initialization.
	if (ahbsize != 0 && &__data_ahb_start__[0] != &__data_ahb_loc__[0])
	{
		memcpy(__data_ahb_start__, __data_ahb_loc__, ahbsize);
	}

	if (Lpc17CoreClockSelect(g_McuOsc.CoreOsc.Type, g_McuOsc.CoreOsc.Freq) == false)
	{
		// Recover from a missing external source or PLL failure on bare IRC.
		// The shared transition still requires PLL disconnect/stop acknowledgement.
		if (Lpc17CoreClockSet(g_McuOsc.CoreFreq, IRC_FREQ, CLKSRCSEL_IRC, false) != 0)
		{
			g_McuOsc.CoreOsc.Type = OSC_TYPE_RC;
			g_McuOsc.CoreOsc.Freq = IRC_FREQ;
			// The failed crystal's tolerance and load do not describe the IRC.
			g_McuOsc.CoreOsc.Accuracy = IRC_ACCURACY;
			g_McuOsc.CoreOsc.LoadCap = 0;
		}
	}
	s_PerformanceDiv = (LPC_SC->CCLKCFG & 0xFFU) + 1U;
	s_PowerMode = SYSTEM_POWER_MODE_PERFORMANCE;
}

bool SystemHighFreqClockEnable(void)
{
	uint32_t state;
	bool ready;

	state = __get_PRIMASK();
	__disable_irq();
	ready = s_HfUsers != UINT32_MAX && SystemCoreClockGet() != 0U;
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

uint32_t SystemHighFreqClockStartTime(void)
{
	// The oscillator is started in SystemInit, Enable never waits for it
	return 0U;
}

// The RTC crystal runs independently of the calendar and its bus clock.
bool SystemLowFreqClockEnable(void)
{
	uint32_t state;
	bool ready;

	state = __get_PRIMASK();
	__disable_irq();
	ready = Lpc17HasRtcCrystal() && s_LfUsers != UINT32_MAX;
	if (ready)
	{
		s_LfUsers++;
	}
	__set_PRIMASK(state);
	return ready;
}

void SystemLowFreqClockDisable(void)
{
	uint32_t state;

	state = __get_PRIMASK();
	__disable_irq();
	if (s_LfUsers != 0U)
	{
		s_LfUsers--;
	}
	__set_PRIMASK(state);
}

uint32_t SystemLowFreqClockStartTime(void)
{
	return 0U;
}

/**
 * @brief	CPU running mode.
 *
 * LOW_POWER doubles the CPU divider: the CPU and every peripheral clock, PCLK
 * being CCLK divided by PCLKSEL, run at half the frequency. A UART sets its
 * baud rate again and the timers and SysTick count at half the rate. The USB
 * clock comes from PLL0 through its own divider and does not change. The
 * flash access time follows the CPU clock.
 */
bool SystemPowerModeSet(SYSTEM_POWER_MODE Mode)
{
	uint32_t state;
	uint32_t div;
	uint32_t freq;

	if (__get_IPSR() != 0U ||
		(Mode != SYSTEM_POWER_MODE_PERFORMANCE && Mode != SYSTEM_POWER_MODE_LOW_POWER) ||
		s_PerformanceDiv == 0U ||
		(Mode == SYSTEM_POWER_MODE_LOW_POWER && s_PerformanceDiv > 128U))
	{
		return false;
	}
	div = Mode == SYSTEM_POWER_MODE_LOW_POWER ? s_PerformanceDiv << 1 : s_PerformanceDiv;
	freq = Lpc17CoreClockAtDivider(div);
	if (freq == 0U)
	{
		return false;
	}
	state = __get_PRIMASK();
	__disable_irq();
	if (Mode != s_PowerMode)
	{
		// The longer flash access before the faster clock, after the slower one
		if (Mode == SYSTEM_POWER_MODE_PERFORMANCE)
		{
			Lpc17FlashTime(freq);
		}
		LPC_SC->CCLKCFG = div - 1U;
		if (Mode == SYSTEM_POWER_MODE_LOW_POWER)
		{
			Lpc17FlashTime(freq);
		}
		SystemCoreClockUpdate();
		s_PowerMode = Mode;
	}
	__set_PRIMASK(state);
	return true;
}

SYSTEM_POWER_MODE SystemPowerModeGet(void)
{
	return s_PowerMode;
}
