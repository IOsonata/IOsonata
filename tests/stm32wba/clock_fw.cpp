/**-------------------------------------------------------------------------
@file	clock_fw.cpp

@brief	STM32WBA core clock test firmware

Runs on the instruction set emulator of run_clock.py, which models the RCC,
PWR and flash registers used by the clock setup. Each step calls the
library clock functions and records the result in g_ClkTestResult.
ClkTestMark tells the emulator which step starts.

Not hardware validation.

@author	Hoang Nguyen Hoan
@date	Oct. 14, 2026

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
#include <stdint.h>

#include "stm32wbaxx.h"
#include "coredev/system_core_clock.h"

extern "C" void SystemInit(void);

#define CLK_TEST_MAX_RESULT		192

extern "C" volatile int32_t g_ClkTestResult[CLK_TEST_MAX_RESULT];
extern "C" volatile uint32_t g_ClkTestDone;

extern "C" void ClkTestMark(int Id) __attribute__((noinline));
extern "C" void ClkTestDoneHook(void) __attribute__((noinline));

volatile int32_t g_ClkTestResult[CLK_TEST_MAX_RESULT];
volatile uint32_t g_ClkTestDone;

extern "C" void ClkTestMark(int Id)
{
	__asm volatile ("" : : "r" (Id) : "memory");
}

extern "C" void ClkTestDoneHook(void)
{
	__asm volatile ("" ::: "memory");
}

extern "C" uint32_t SystemCoreClock;
// Delay loop count, defined by ResetEntry.c in the library
extern "C" uint32_t SystemMicroSecLoopCnt;
uint32_t SystemMicroSecLoopCnt = 65536UL;	// 1 loop per us, 16 fraction bits

static int s_R;

static void Rec(int32_t v)
{
	g_ClkTestResult[s_R++] = v;
}

static void RecClocks(void)
{
	Rec((int32_t)SystemCoreClock);
	Rec((int32_t)SystemPeriphClockGet(0));
	Rec((int32_t)SystemPeriphClockGet(1));
	Rec((int32_t)SystemPeriphClockGet(2));
}

// Oscillator selection of the test, before SystemInit
static void Osc(OSC_TYPE CoreType, uint32_t CoreHz, OSC_TYPE LowType, uint32_t CoreFreq)
{
	g_McuOsc.CoreOsc.Type = CoreType;
	g_McuOsc.CoreOsc.Freq = CoreHz;
	g_McuOsc.LowPwrOsc.Type = LowType;
	g_McuOsc.LowPwrOsc.Freq = LowType == OSC_TYPE_RC ? 32000 : 32768;
	g_McuOsc.CoreFreq = CoreFreq;
}

static void Init(int Id, OSC_TYPE CoreType, uint32_t CoreHz, uint32_t CoreFreq)
{
	ClkTestMark(Id);
	Osc(CoreType, CoreHz, OSC_TYPE_RC, CoreFreq);
	SystemInit();
	RecClocks();
	Rec((int32_t)g_McuOsc.CoreOsc.Type);
	Rec((int32_t)g_McuOsc.CoreOsc.Freq);
}

extern "C" int main(void)
{
	// 0 : default, HSI16 as the PLL1 source, the fastest clock
	Init(0, OSC_TYPE_RC, 0, 0);

	// 1 : 32 MHz crystal, HSE32 as the PLL1 source, the fastest clock
	Init(1, OSC_TYPE_XTAL, 32000000, 0);

	// 2 : 32 MHz crystal, CoreFreq 32 MHz: HSE32 direct
	Init(2, OSC_TYPE_XTAL, 32000000, 32000000);

	// 3 : internal RC, CoreFreq 16 MHz: HSI16 direct
	Init(3, OSC_TYPE_RC, 0, 16000000);

	// 4 : internal RC, CoreFreq 50 MHz: PLL1 from HSI16
	Init(4, OSC_TYPE_RC, 0, 50000000);

	// 5 : CoreFreq below every clock: the slowest
	Init(5, OSC_TYPE_RC, 0, 500000);

	// 6 : a crystal frequency the part does not take
	Init(6, OSC_TYPE_XTAL, 24000000, 0);

	// 7 : crystal that does not start, the emulator keeps HSERDY low
	Init(7, OSC_TYPE_XTAL, 32000000, 0);

	// 8 : peripheral clock prescalers at 100 MHz
	Init(8, OSC_TYPE_XTAL, 32000000, 0);
	Rec((int32_t)SystemPeriphClockSet(0, 50000000));
	Rec((int32_t)SystemPeriphClockSet(1, 25000000));
	Rec((int32_t)SystemPeriphClockSet(2, 0));
	Rec((int32_t)SystemPeriphClockSet(3, 1000));
	RecClocks();

	// 9 : low power mode halves HCLK, performance mode restores it
	ClkTestMark(9);
	Rec(SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER) ? 1 : 0);
	Rec((int32_t)SystemPowerModeGet());
	RecClocks();
	Rec(SystemPowerModeSet(SYSTEM_POWER_MODE_PERFORMANCE) ? 1 : 0);
	Rec((int32_t)SystemPowerModeGet());
	RecClocks();
	Rec(SystemPowerModeSet((SYSTEM_POWER_MODE)99) ? 1 : 0);

	// 10 : high frequency clock users are counted, the CPU clock runs
	ClkTestMark(10);
	Rec(SystemHighFreqClockEnable() ? 1 : 0);
	Rec(SystemHighFreqClockEnable() ? 1 : 0);
	SystemHighFreqClockDisable();
	SystemHighFreqClockDisable();
	Rec((int32_t)SystemCoreClock);
	Rec((int32_t)SystemHighFreqClockStartTime());

	// 11 : low frequency RC, the LSI1: started once, stopped with the last user
	ClkTestMark(11);
	Osc(OSC_TYPE_XTAL, 32000000, OSC_TYPE_RC, 0);
	Rec(SystemLowFreqClockEnable() ? 1 : 0);
	Rec(SystemLowFreqClockEnable() ? 1 : 0);
	Rec((int32_t)SystemLowFreqClockStartTime());
	SystemLowFreqClockDisable();
	ClkTestMark(111);
	SystemLowFreqClockDisable();
	ClkTestMark(112);
	SystemLowFreqClockDisable();
	Rec(SystemLowFreqClockCalibrate() ? 1 : 0);

	// 12 : low frequency crystal, the LSE with its system output
	ClkTestMark(12);
	Osc(OSC_TYPE_XTAL, 32000000, OSC_TYPE_XTAL, 0);
	Rec(SystemLowFreqClockEnable() ? 1 : 0);
	Rec((int32_t)SystemLowFreqClockStartTime());
	SystemLowFreqClockDisable();

	// 13 : external clock on the LSE, bypass
	ClkTestMark(13);
	Osc(OSC_TYPE_XTAL, 32000000, OSC_TYPE_TCXO, 0);
	Rec(SystemLowFreqClockEnable() ? 1 : 0);
	SystemLowFreqClockDisable();

	// 14 : crystal that does not start, the wait ends
	ClkTestMark(14);
	Osc(OSC_TYPE_XTAL, 32000000, OSC_TYPE_XTAL, 0);
	Rec(SystemLowFreqClockEnable() ? 1 : 0);
	SystemLowFreqClockDisable();

	// 15 : the RTC counts on the oscillator: the last Disable keeps it running
	ClkTestMark(15);
	Osc(OSC_TYPE_XTAL, 32000000, OSC_TYPE_RC, 0);
	Rec(SystemLowFreqClockEnable() ? 1 : 0);
	RCC->BDCR1 = (RCC->BDCR1 & ~RCC_BDCR1_RTCSEL) | RCC_BDCR1_RTCSEL_1;
	SystemLowFreqClockDisable();
	ClkTestMark(115);
	RCC->BDCR1 &= ~RCC_BDCR1_RTCSEL;

	// Voltage acknowledgements must arrive before increasing the clock.
	Init(16, OSC_TYPE_RC, 0, 0);
	Init(17, OSC_TYPE_RC, 0, 0);

	// Restore PLL operation before refusing the switch back to HSI.
	Init(18, OSC_TYPE_RC, 0, 0);
	Init(19, OSC_TYPE_RC, 0, 0);

	// Refuse PLL shutdown after the core has returned to HSI.
	Init(20, OSC_TYPE_RC, 0, 0);
	Init(21, OSC_TYPE_RC, 0, 0);

	// 22 : Stop, from PLL1 on HSE32
	Init(22, OSC_TYPE_XTAL, 32000000, 0);
	ClkTestMark(23);
	SystemSleep();
	RecClocks();

	// 24 : Stop, HSE32 does not restart
	Init(24, OSC_TYPE_XTAL, 32000000, 0);
	ClkTestMark(25);
	SystemSleep();
	RecClocks();

	// 26 : Stop in low power mode, from PLL1 on HSI16
	Init(26, OSC_TYPE_RC, 0, 0);
	Rec(SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER) ? 1 : 0);
	ClkTestMark(27);
	SystemSleep();
	RecClocks();

	ClkTestMark(28);
	Rec((int32_t)SystemCoreClockGet());
	RecClocks();
	SystemCoreClockUpdate();
	Rec((int32_t)SystemCoreClock);
	ClkTestMark(29);
	Rec((int32_t)SystemCoreClockGet());
	g_ClkTestResult[CLK_TEST_MAX_RESULT - 1] = s_R;
	g_ClkTestDone = 1;
	ClkTestDoneHook();

	while (1)
	{
	}

	return 0;
}

// Minimal start: stack, data and bss, then main. SystemInit is not needed.
extern "C" uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;

extern "C" void ResetHandler(void)
{
	uint32_t *src = &_sidata;

	for (uint32_t *dst = &_sdata; dst < &_edata; )
	{
		*dst++ = *src++;
	}
	for (uint32_t *dst = &_sbss; dst < &_ebss; )
	{
		*dst++ = 0;
	}
	main();
	while (1)
	{
	}
}

extern "C" __attribute__((section(".isr_vector"), used))
void (* const __Vectors[16 + 128])(void) = {
	(void (*)(void))&_estack,
	ResetHandler,
};
