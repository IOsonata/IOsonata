/**-------------------------------------------------------------------------
@file	audpll_test.c

@brief	LPC546xx audio PLL regression

Builds the real system_LPC546xx.c with SYSCON and the voltage registers in
mapped host memory. Checks the audio PLL output for the audio rates the I2S
driver asks, closest outputs against a full search of the dividers, the
register values with the NXP decoders, the clock input, power down, VD3 and
lock failures, and that no other SYSCON register changes. The lock and VD3
ready bits are supplied by the test, the analog PLL is not simulated.

@author	Hoang Nguyen Hoan
@date	Oct. 27, 2026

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
#include <assert.h>
#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>

#include "LPC546xx.h"

// SystemInit is not run, SCB and the vector table only need to exist
static struct { uint32_t CPACR, VTOR; } s_Scb;
#define SCB (&s_Scb)
void (* const __Vectors[])(void) = {0};
uint32_t g_IrqMasked;
// Defined by ResetEntry.c in the library
uint32_t SystemMicroSecLoopCnt;

#pragma GCC diagnostic ignored "-Wpointer-to-int-cast"
#include "../../../ARM/NXP/LPC546xx/src/system_LPC546xx.c"

#define MAP_BASE	0x40000000UL
#define MAP_SIZE	0x41000UL

#define CCO_MIN		275000000ULL
#define CCO_MAX		550000000ULL
#define REF_MIN		10000ULL

#define VD3_RDY		(1UL << 5)
#define AUD_PD		SYSCON_PDRUNCFG_PDEN_AUD_PLL_MASK

// The PLL setting in the registers
typedef struct {
	uint32_t N, M, P;
	uint64_t Num, Den;		// Output = Num / Den
} Setting_t;

static uint8_t s_Before[MAP_SIZE];
static volatile bool s_Watched;

// Divider value of an NDEC, PDEC or MDEC encoding (UM10912, NXP SDK
// pllDecodeN, pllDecodeP, pllDecodeM), independent of the encoders under test
static uint32_t TestPllDecode(uint32_t Dec, uint32_t Max, uint32_t Seed, uint32_t Mask)
{
	uint32_t x;
	uint32_t i;

	x = Seed;
	for (i = Max; i >= 3U; i--)
	{
		if (Max == 0x100U)
		{
			x = (((x ^ (x >> 2U) ^ (x >> 3U) ^ (x >> 4U)) & 1U) << 7U) | ((x >> 1U) & 0x7FU);
		}
		else if (Max == 0x20U)
		{
			x = (((x ^ (x >> 2U)) & 1U) << 4U) | ((x >> 1U) & 0xFU);
		}
		else
		{
			x = (((x ^ (x >> 1U)) & 1U) << 14U) | ((x >> 1U) & 0x3FFFU);
		}
		if ((x & Mask) == Dec)
		{
			return i;
		}
	}
	return UINT32_MAX;
}

static uint32_t pllDecodeN(uint32_t NDEC)
{
	return NDEC == 0x302U ? 1U : NDEC == 0x202U ? 2U : TestPllDecode(NDEC, 0x100U, 0x80U, 0x3FFU);
}

static uint32_t pllDecodeP(uint32_t PDEC)
{
	return PDEC == 0x62U ? 1U : PDEC == 0x42U ? 2U : TestPllDecode(PDEC, 0x20U, 0x10U, 0x7FU);
}

static uint32_t pllDecodeM(uint32_t MDEC)
{
	return MDEC == 0x18003U ? 1U : MDEC == 0x10003U ? 2U : TestPllDecode(MDEC, 0x8000U, 0x4000U, 0x1FFFFU);
}

static volatile uint32_t *VdStatus(void)
{
	return (volatile uint32_t *)0x40020054UL;
}

static Setting_t Decode(void)
{
	Setting_t s;

	assert(SYSCON->AUDPLLNDEC & SYSCON_AUDPLLNDEC_NREQ_MASK);
	assert(SYSCON->AUDPLLPDEC & SYSCON_AUDPLLPDEC_PREQ_MASK);
	assert(SYSCON->AUDPLLMDEC & SYSCON_AUDPLLMDEC_MREQ_MASK);
	s.N = pllDecodeN(SYSCON->AUDPLLNDEC & SYSCON_AUDPLLNDEC_NDEC_MASK);
	s.P = pllDecodeP(SYSCON->AUDPLLPDEC & SYSCON_AUDPLLPDEC_PDEC_MASK);
	s.M = pllDecodeM(SYSCON->AUDPLLMDEC & SYSCON_AUDPLLMDEC_MDEC_MASK);
	assert(s.N >= 1 && s.N <= 256 && s.P >= 1 && s.P <= 32 && s.M >= 1 && s.M <= 32768);

	return s;
}

// Lowest distance from Freq of any output, and the lowest and highest outputs
static void Search(uint64_t Fin, uint64_t Freq, uint64_t *pBest, uint64_t *pLo, uint64_t *pHi)
{
	*pBest = UINT64_MAX;
	*pLo = UINT64_MAX;
	*pHi = 0;
	for (uint64_t p = 1; p <= 32; p++)
	{
		for (uint64_t n = 1; n <= 256 && Fin / n >= REF_MIN; n++)
		{
			for (uint64_t m = CCO_MIN * n / (2 * Fin); m <= 32768; m++)
			{
				uint64_t cco2 = Fin * 2 * m;	// CCO x n

				if (cco2 < CCO_MIN * n)
				{
					continue;
				}
				if (cco2 > CCO_MAX * n)
				{
					break;
				}

				uint64_t f = cco2 / n / (2 * p);
				uint64_t d = f > Freq ? f - Freq : Freq - f;

				*pBest = d < *pBest ? d : *pBest;
				*pLo = f < *pLo ? f : *pLo;
				*pHi = f > *pHi ? f : *pHi;
			}
		}
	}
}

// The registers of a started PLL
static void CheckSetting(uint32_t Fin, uint32_t ClkSel, uint32_t Out)
{
	Setting_t s = Decode();
	uint64_t cco2 = (uint64_t)Fin * 2 * s.M;

	assert(Out != 0);
	assert(cco2 >= CCO_MIN * s.N && cco2 <= CCO_MAX * s.N);
	assert(Fin / s.N >= REF_MIN);
	assert(Out == cco2 / s.N / (2 * s.P));
	assert(SYSCON->AUDPLLCTRL == Lpc546xxPllCtrl(s.M, false));
	assert((SYSCON->AUDPLLCTRL & (SYSCON_AUDPLLCTRL_DIRECTO_MASK | SYSCON_AUDPLLCTRL_DIRECTI_MASK |
								  SYSCON_AUDPLLCTRL_BYPASS_MASK | SYSCON_AUDPLLCTRL_UPLIMOFF_MASK)) == 0);
	assert(SYSCON->AUDPLLCLKSEL == ClkSel);
	assert(SYSCON->AUDPLLFRAC == SYSCON_AUDPLLFRAC_SEL_EXT_MASK);
	assert(SYSCON->PDRUNCFGCLR[0] == SYSCON_PDRUNCFG_PDEN_VD3_MASK);
	assert(SYSCON->PDRUNCFGCLR[1] == AUD_PD && SYSCON->PDRUNCFGSET[1] == AUD_PD);
	assert(Lpc546xxAudioPllFreq() == Out);
}


// Every SYSCON word but the audio PLL ones and the power controls unchanged
static void Snapshot(void)
{
	memcpy(s_Before, (const void *)MAP_BASE, MAP_SIZE);
}

static void CheckOthers(void)
{
	static const size_t own[] = {
		offsetof(SYSCON_Type, AUDPLLCLKSEL), offsetof(SYSCON_Type, AUDPLLCTRL), offsetof(SYSCON_Type, AUDPLLNDEC),
		offsetof(SYSCON_Type, AUDPLLPDEC), offsetof(SYSCON_Type, AUDPLLMDEC), offsetof(SYSCON_Type, AUDPLLFRAC),
		offsetof(SYSCON_Type, PDRUNCFGCLR[0]), offsetof(SYSCON_Type, PDRUNCFGCLR[1]),
		offsetof(SYSCON_Type, PDRUNCFGSET[1]),
	};

	for (size_t o = 0; o < MAP_SIZE; o += 4)
	{
		bool skip = false;

		for (size_t i = 0; i < sizeof(own) / sizeof(own[0]); i++)
		{
			skip |= o == own[i];
		}
		if (!skip && memcmp(s_Before + o, (const uint8_t *)MAP_BASE + o, 4) != 0)
		{
			fprintf(stderr, "SYSCON offset 0x%zx changed\n", o);
			assert(0);
		}
	}
}

static void Fresh(void)
{
	memset((void *)MAP_BASE, 0, MAP_SIZE);
	// Values that must stay
	SYSCON->SYSPLLCTRL = 0x12345;
	SYSCON->MAINCLKSELA = 3;
	SYSCON->PDRUNCFG[1] = 0x55;
	SYSCON->FCLKSEL[6] = 7;
	*VdStatus() = VD3_RDY;
	SYSCON->AUDPLLSTAT = SYSCON_AUDPLLSTAT_LOCK_MASK;
	g_McuOsc.CoreOsc.Type = OSC_TYPE_RC;
	g_McuOsc.CoreOsc.Freq = 12000000;
	Lpc546xxAudioPllStop();
	SYSCON->PDRUNCFGSET[1] = 0;
	Snapshot();
}

// The PLL frequencies the I2S driver asks: 256 x Fs x K, 12 MHz or more
static void TestAudioRates(void)
{
	static const uint32_t fs[] = { 8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000,
								   64000, 88200, 96000, 176400, 192000, 15625, 1000, 100 };
	static const struct { OSC_TYPE Type; uint32_t Freq, ClkSel; } osc[] = {
		{ OSC_TYPE_RC, 12000000, 0 }, { OSC_TYPE_XTAL, 12000000, 1 }, { OSC_TYPE_XTAL, 16000000, 1 },
		{ OSC_TYPE_XTAL, 24000000, 1 }, { OSC_TYPE_XTAL, 24576000, 1 },
	};

	for (size_t o = 0; o < sizeof(osc) / sizeof(osc[0]); o++)
	{
		for (size_t i = 0; i < sizeof(fs) / sizeof(fs[0]); i++)
		{
			uint32_t mclk = fs[i] * 256;
			uint32_t k = (12000000 + mclk - 1) / mclk;
			uint32_t want = mclk * (k > 256 ? 256 : k);

			Fresh();
			g_McuOsc.CoreOsc.Type = osc[o].Type;
			g_McuOsc.CoreOsc.Freq = osc[o].Freq;
			Snapshot();

			uint32_t out = Lpc546xxAudioPllStart(want);

			if (out != want)
			{
				fprintf(stderr, "Fin %u: asked %u, got %u\n", osc[o].Freq, want, out);
			}
			assert(out == want);
			CheckSetting(osc[o].Freq, osc[o].ClkSel, out);
			CheckOthers();
		}
	}
	printf("audio rates: PASS\n");
}

// Outputs that are not exact: the closest, the ends of the range
static void TestClosest(void)
{
	// 140671875 is exact only with N 256
	static const uint32_t req[] = { 1, 65536, 4000000, 4300000, 12345678, 22222222, 100000001, 140671875,
									274999999, 275000000, 300000000, 0xFFFFFFFFU };

	for (size_t i = 0; i < sizeof(req) / sizeof(req[0]); i++)
	{
		uint64_t best, lo, hi;

		Fresh();
		Search(12000000, req[i], &best, &lo, &hi);

		uint32_t out = Lpc546xxAudioPllStart(req[i]);
		uint64_t d = out > req[i] ? out - req[i] : req[i] - out;

		if (d != best)
		{
			fprintf(stderr, "asked %u, got %u, best distance %llu\n", req[i], out, (unsigned long long)best);
		}
		assert(d == best);
		if (req[i] < lo)
		{
			assert(out == lo);
		}
		if (req[i] > hi)
		{
			assert(out == hi);
		}
		CheckSetting(12000000, 0, out);
		CheckOthers();
	}
	printf("closest: PASS\n");
}


static void *Watcher(void *pArg)
{
	(void)pArg;
	s_Watched = false;
	for (long i = 0; i < 2000000000L && SYSCON->PDRUNCFGCLR[1] != AUD_PD; i++);
	if (SYSCON->PDRUNCFGCLR[1] == AUD_PD && SYSCON->PDRUNCFGSET[1] == AUD_PD)
	{
		SYSCON->PDRUNCFGSET[1] = 0;
		s_Watched = true;
	}

	return NULL;
}

static void TestFailures(void)
{
	// Freq 0: off
	Fresh();
	assert(Lpc546xxAudioPllStart(48000 * 256) == 48000 * 256);
	SYSCON->PDRUNCFGSET[1] = 0;
	assert(Lpc546xxAudioPllStart(0) == 0 && Lpc546xxAudioPllFreq() == 0 && SYSCON->PDRUNCFGSET[1] == AUD_PD);

	// VD3 not ready: no PLL register written, the PLL off
	Fresh();
	assert(Lpc546xxAudioPllStart(12288000) == 12288000);
	*VdStatus() = 0;
	SYSCON->AUDPLLCTRL = 0xA5A5;
	SYSCON->AUDPLLMDEC = 0x5A5A;
	SYSCON->PDRUNCFGSET[1] = 0;
	SYSCON->PDRUNCFGCLR[1] = 0;
	assert(Lpc546xxAudioPllStart(12288000) == 0 && Lpc546xxAudioPllFreq() == 0);
	assert(SYSCON->AUDPLLCTRL == 0xA5A5 && SYSCON->AUDPLLMDEC == 0x5A5A);
	assert(SYSCON->PDRUNCFGSET[1] == AUD_PD && SYSCON->PDRUNCFGCLR[1] == 0);
	assert(SYSCON->PDRUNCFGCLR[0] == SYSCON_PDRUNCFG_PDEN_VD3_MASK);

	// No lock: powered down again. The watcher clears the power down of the
	// first Stop once the PLL is powered, during the lock wait.
	Fresh();
	SYSCON->AUDPLLSTAT = 0;
	SYSCON->PDRUNCFGCLR[1] = 0;
	pthread_t th;

	assert(pthread_create(&th, NULL, Watcher, NULL) == 0);
	assert(Lpc546xxAudioPllStart(22579200) == 0 && Lpc546xxAudioPllFreq() == 0);
	assert(pthread_join(th, NULL) == 0 && s_Watched);
	assert(SYSCON->PDRUNCFGSET[1] == AUD_PD && SYSCON->PDRUNCFGCLR[1] == AUD_PD);
	// Lock again
	SYSCON->AUDPLLSTAT = SYSCON_AUDPLLSTAT_LOCK_MASK;
	assert(Lpc546xxAudioPllStart(22579200) == 22579200);
	CheckSetting(12000000, 0, 22579200);
	CheckOthers();

	// Stop
	SYSCON->PDRUNCFGSET[1] = 0;
	Lpc546xxAudioPllStop();
	assert(Lpc546xxAudioPllFreq() == 0 && SYSCON->PDRUNCFGSET[1] == AUD_PD);
	CheckOthers();

	// A clock input of 300 MHz, out of the clk_in range: N 1 gives no M in
	// the CCO range
	Fresh();
	g_McuOsc.CoreOsc.Type = OSC_TYPE_TCXO;
	g_McuOsc.CoreOsc.Freq = 300000000;
	assert(Lpc546xxAudioPllStart(150000000) == 150000000);
	CheckSetting(300000000, 1, 150000000);
	assert(Lpc546xxAudioPllStart(1) != 0);
	CheckSetting(300000000, 1, Lpc546xxAudioPllFreq());
	// 300 MHz from N 1 and M 1 is a CCO of 600 MHz: not used
	assert(Lpc546xxAudioPllStart(300000000) != 0);
	CheckSetting(300000000, 1, Lpc546xxAudioPllFreq());

	// A clock input below 10 kHz x 1: no setting
	Fresh();
	g_McuOsc.CoreOsc.Type = OSC_TYPE_XTAL;
	g_McuOsc.CoreOsc.Freq = 9999;
	assert(Lpc546xxAudioPllStart(12288000) == 0 && Lpc546xxAudioPllFreq() == 0);
	printf("failures: PASS\n");
}

static bool s_Crystal;
static unsigned s_MeasurePolls;

void ModelDelayUs(uint32_t Us)
{
	assert(g_IrqMasked == 0);
	assert(INPUTMUX->FREQMEAS_REF == 1U);
	if (INPUTMUX->FREQMEAS_TARGET == 1U)
	{
		SYSCON->FREQMECTRL = 2U;
		return;
	}
	assert(INPUTMUX->FREQMEAS_TARGET == 4U && Us == 100U);
	assert((RTC->CTRL & (RTC_CTRL_RTC_OSC_PD_MASK | RTC_CTRL_SWRESET_MASK)) == 0U);
	assert(SYSCON->RTCOSCCTRL == 1U);
	s_MeasurePolls++;
	if (s_Crystal && s_MeasurePolls == 14U)
	{
		SYSCON->FREQMECTRL = 8U;
	}
	else if (s_Crystal && s_MeasurePolls >= 15U)
	{
		SYSCON->FREQMECTRL = 47U;
	}
}

static void TestLowClock(void)
{
	unsigned polls;

	Fresh();
	INPUTMUX->FREQMEAS_REF = 7U;
	INPUTMUX->FREQMEAS_TARGET = 6U;
	RTC->CTRL = RTC_CTRL_SWRESET_MASK | RTC_CTRL_RTC_OSC_PD_MASK;
	RTC->COUNT = 1234U;
	RTC->MATCH = 1300U;
	RTC->WAKE = 512U;
	RTC->GPREG[0] = 123U;
	s_Crystal = false;
	assert(!SystemLowFreqClockEnable() && !s_LfUsers);
	assert(s_MeasurePolls == 20000U && (RTC->CTRL & RTC_CTRL_RTC_OSC_PD_MASK));
	assert(SYSCON->RTCOSCCTRL == 0U && INPUTMUX->FREQMEAS_REF == 7U && INPUTMUX->FREQMEAS_TARGET == 6U);
	s_Crystal = true;
	s_MeasurePolls = 0;
	assert(SystemLowFreqClockEnable() && SystemLowFreqClockStartTime() == 1500U);
	polls = s_MeasurePolls;
	assert(SystemLowFreqClockEnable() && SystemLowFreqClockStartTime() == 0U);
	assert(s_MeasurePolls == polls);
	SystemLowFreqClockDisable();
	assert(SYSCON->RTCOSCCTRL == 1U && !(RTC->CTRL & RTC_CTRL_RTC_OSC_PD_MASK));
	SystemLowFreqClockDisable();
	SystemLowFreqClockDisable();
	assert(SYSCON->RTCOSCCTRL == 0U && (RTC->CTRL & RTC_CTRL_RTC_OSC_PD_MASK));
	RTC->CTRL = RTC_CTRL_RTC_EN_MASK | RTC_CTRL_ALARM1HZ_MASK | RTC_CTRL_WAKE1KHZ_MASK;
	SYSCON->RTCOSCCTRL = 1U;
	assert(SystemLowFreqClockEnable());
	SystemLowFreqClockDisable();
	assert(RTC->CTRL == (RTC_CTRL_RTC_EN_MASK | RTC_CTRL_ALARM1HZ_MASK | RTC_CTRL_WAKE1KHZ_MASK));
	assert(SYSCON->RTCOSCCTRL == 1U && RTC->COUNT == 1234U && RTC->MATCH == 1300U && RTC->WAKE == 512U);
	assert(RTC->GPREG[0] == 123U);
	SYSCON->FREQMECTRL = SYSCON_FREQMECTRL_PROG_MASK;
	assert(!SystemLowFreqClockEnable());
	assert(INPUTMUX->FREQMEAS_REF == 7U && INPUTMUX->FREQMEAS_TARGET == 6U);
	printf("shared LF clock, missing crystal, retry and retained RTC: PASS\n");
}

// Startup core clock: the PLL at the closest frequency to the device limit,
// the 12 MHz FRO when the PLL does not lock. The CPU clock is the stored main
// clock divided by AHBCLKDIV, the PLL registers are not read.
static void TestCoreClock(void)
{
	Fresh();
	SYSCON->AHBCLKCTRL[0] = SYSCON_AHBCLKCTRL_RTC_MASK | SYSCON_AHBCLKCTRL_GPIO0_MASK;
	SYSCON->AHBCLKCTRL[1] = SYSCON_AHBCLKCTRL_CTIMER0_MASK;
	SYSCON->SYSPLLSTAT = SYSCON_SYSPLLSTAT_LOCK_MASK;
	assert(Lpc546xxCoreClockSelect(OSC_TYPE_RC, CLK_FRO_12MHZ, 0));
	assert(SystemCoreClock > 210000000U && SystemCoreClock <= SYSTEM_CORE_CLOCK_MAX);
	assert(Lpc546xxMainClock() == SystemCoreClock);
	assert(SystemMicroSecLoopCnt == UsDelayFactor(27480698U));
	assert(SystemnsDelayFactor == NsDelayFactor(73272706U));
	// Peripheral clocks of the application are not checked or changed
	assert(SYSCON->AHBCLKCTRL[0] == (SYSCON_AHBCLKCTRL_RTC_MASK | SYSCON_AHBCLKCTRL_GPIO0_MASK));
	assert(SYSCON->AHBCLKCTRL[1] == SYSCON_AHBCLKCTRL_CTIMER0_MASK);
	assert(SystemPeriphClockGet(0) == SystemCoreClock && SystemPeriphClockGet(1) == CLK_FRO_12MHZ);
	assert(SystemPeriphClockSet(0, 1000000) == SystemCoreClock);
	assert(SystemPeriphClockSet(1, 1000000) == CLK_FRO_12MHZ);
	assert(SystemPeriphClockSet(2, 1000000) == 220000000U);
	assert(SystemPeriphClockSet(3, 1000000) == 0U);
	SYSCON->SYSPLLSTAT = 0;
	SYSCON->MAINCLKSELB = 0;
	assert(SystemCoreClockGet() == CLK_FRO_12MHZ);
	SYSCON->MAINCLKSELB = LPC546XX_MAINCLKSELB_PLL;
	assert(SystemCoreClockGet() == 220000000U);
	SystemCoreClockUpdate();
	assert(SystemCoreClock == Lpc546xxMainClock());
	for (uint32_t div = 0; div < 256; div++)
	{
		SYSCON->AHBCLKDIV = div;
		SystemCoreClockUpdate();
		assert(SystemCoreClock == Lpc546xxMainClock() / (div + 1U));
	}
	SYSCON->AHBCLKDIV = 0;
	SystemCoreClockUpdate();

	// Shared HF requests keep the CPU oscillator running.
	SystemHighFreqClockDisable();
	assert(SystemHighFreqClockEnable());
	assert(SystemHighFreqClockEnable());
	SystemHighFreqClockDisable();
	SystemHighFreqClockDisable();
	assert(SystemHighFreqClockEnable());
	SystemHighFreqClockDisable();
	assert(SystemHighFreqClockStartTime() == 0);


	// LOW_POWER halves the AHB clock with the flash access time for it, the
	// core voltage stays. PERFORMANCE restores both.
	{
		uint32_t perf = SystemCoreClock;
		uint32_t flash = SYSCON->FLASHCFG;
		uint32_t vd[6];

		memcpy(vd, (const void *)LPC546XX_VD_LEVEL, sizeof(vd));
		assert(SystemPowerModeGet() == SYSTEM_POWER_MODE_PERFORMANCE);
		assert(SystemPowerModeSet(SYSTEM_POWER_MODE_PERFORMANCE));
		assert(SystemCoreClock == perf && SYSCON->AHBCLKDIV == 0);
		assert(SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER));
		assert(SystemPowerModeGet() == SYSTEM_POWER_MODE_LOW_POWER);
		assert(SYSCON->AHBCLKDIV == 1 && SystemCoreClock == perf / 2U);
		assert(SystemPeriphClockGet(0) == perf / 2U);
		assert(SystemMicroSecLoopCnt == UsDelayFactor(13742447U));
		assert(SystemnsDelayFactor == NsDelayFactor(36636353U));
		assert((SYSCON->FLASHCFG & SYSCON_FLASHCFG_FLASHTIM_MASK) < (flash & SYSCON_FLASHCFG_FLASHTIM_MASK));
		assert(memcmp(vd, (const void *)LPC546XX_VD_LEVEL, sizeof(vd)) == 0);
		assert(SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER));
		assert(SYSCON->AHBCLKDIV == 1);
		assert(SystemPowerModeSet(SYSTEM_POWER_MODE_PERFORMANCE));
		assert(SystemPowerModeGet() == SYSTEM_POWER_MODE_PERFORMANCE);
		assert(SYSCON->AHBCLKDIV == 0 && SystemCoreClock == perf);
		assert(SYSCON->FLASHCFG == flash);
		assert(!SystemPowerModeSet((SYSTEM_POWER_MODE)2));
		assert(SystemPowerModeGet() == SYSTEM_POWER_MODE_PERFORMANCE && SYSCON->AHBCLKDIV == 0);
	}

	SYSCON->SYSPLLSTAT = 0;
	assert(!Lpc546xxCoreClockSelect(OSC_TYPE_RC, CLK_FRO_12MHZ, 0));
	assert(SystemCoreClock == CLK_FRO_12MHZ && Lpc546xxMainClock() == CLK_FRO_12MHZ);
	assert(SYSCON->AHBCLKDIV == 0);
	Snapshot();
	assert(!Lpc546xxCoreClockSelect(OSC_TYPE_RC, 11999999, 0));
	assert(!Lpc546xxCoreClockSelect(OSC_TYPE_XTAL, 999999, 0));
	assert(!Lpc546xxCoreClockSelect(OSC_TYPE_XTAL, 25000001, 0));
	assert(!Lpc546xxCoreClockSelect((OSC_TYPE)99, 12000000, 0));
	assert(memcmp(s_Before, (const void *)MAP_BASE, MAP_SIZE) == 0);
	printf("core clock setup, clock requests, running modes and failure: PASS\n");
}

// CPU frequency the core clock setup picks for a wanted frequency, by an
// exhaustive search of the PLL dividers: the closest rate on either side of the request
static uint32_t RefCoreFreq(uint32_t Fin, uint32_t Want)
{
	uint32_t best = 0;
	uint32_t error = UINT32_MAX;
	uint32_t pmax = PVALMAX;

	if (Want == 0 || Want > SYSTEM_CORE_CLOCK_MAX)
	{
		Want = SYSTEM_CORE_CLOCK_MAX;
	}
	for (uint32_t p = 0; p <= pmax; p++)
	{
		uint32_t div = p == 0 ? 1U : 2U * p;

		for (uint32_t n = 1; n <= 256 && Fin / n >= 1000000U; n++)
		{
			for (uint32_t m = 1; m <= 32768; m++)
			{
				uint64_t cco = ((uint64_t)Fin * 2U * m) / n;
				uint32_t f;

				if (cco > LPC546XX_PLL_CCO_MAX)
				{
					break;
				}
				if (cco < LPC546XX_PLL_CCO_MIN)
				{
					continue;
				}
				f = (uint32_t)(cco / div);
				uint32_t diff = f > Want ? f - Want : Want - f;
				if (cco <= (uint64_t)SYSTEM_CORE_CLOCK_MAX * div &&
					(diff < error || (diff == error && f < best)))
				{
					best = f;
					error = diff;
				}
			}
		}
	}

	return best;
}

static uint32_t RefFlashTim(uint32_t Freq)
{
	uint32_t tim = 0;

	if (Freq > LPC546XX_VD_FREQ_HIGH)
	{
		return LPC546XX_FLASHTIM_VD_HIGH;
	}
	while (tim < sizeof(s_FlashTimFreq) / sizeof(s_FlashTimFreq[0]) - 1U && Freq > s_FlashTimFreq[tim])
	{
		tim++;
	}

	return tim;
}

static void CheckCoreFreq(OSC_TYPE Type, uint32_t Fin, uint32_t Want)
{
	uint32_t f = RefCoreFreq(Fin, Want);
	uint32_t n, m, p, out;
	uint32_t vd = f > LPC546XX_VD_FREQ_HIGH ? LPC546XX_VD_1V40 :
				  (f > LPC546XX_VD_FREQ_MID ? LPC546XX_VD_1V30 : LPC546XX_VD_1V20);

	Fresh();
	SYSCON->SYSPLLSTAT = SYSCON_SYSPLLSTAT_LOCK_MASK;
	assert(Lpc546xxCoreClockSelect(Type, Fin, Want));
	assert(f != 0 && SystemCoreClock == f && Lpc546xxMainClock() == f);
	assert(SYSCON->AHBCLKDIV == 0);
	assert(SYSCON->SYSPLLCLKSEL == (Type == OSC_TYPE_RC ? 0U : 1U));
	assert(SYSCON->MAINCLKSELB == LPC546XX_MAINCLKSELB_PLL);
	// The registers decode to the frequency
	n = pllDecodeN(SYSCON->SYSPLLNDEC & SYSCON_SYSPLLNDEC_NDEC_MASK);
	m = pllDecodeM(SYSCON->SYSPLLMDEC & SYSCON_SYSPLLMDEC_MDEC_MASK);
	p = (SYSCON->SYSPLLCTRL & SYSCON_SYSPLLCTRL_DIRECTO_MASK) != 0 ? 0U :
		pllDecodeP(SYSCON->SYSPLLPDEC & SYSCON_SYSPLLPDEC_PDEC_MASK);
	out = (uint32_t)((((uint64_t)Fin * 2U * m) / n) / (p == 0 ? 1U : 2U * p));
	assert(out == f);
	// Core voltage and flash access time follow the CPU frequency
	assert(LPC546XX_VD_LEVEL[0] == vd && LPC546XX_VD_LEVEL[3] == vd);
	assert(LPC546XX_VD_LEVEL[1] == LPC546XX_VD_1V25 && LPC546XX_VD_LEVEL[2] == LPC546XX_VD_1V20);
	assert((SYSCON->FLASHCFG & SYSCON_FLASHCFG_FLASHTIM_MASK) == SYSCON_FLASHCFG_FLASHTIM(RefFlashTim(f)));
}

// g_McuOsc.CoreFreq: the closest legal PLL output
static void TestCoreFreq(void)
{
	static const uint32_t want[] = {
		0, 1, 1000000, 4296874, 4296875, 4300000, 12000000, 12000001, 24000000, 48000000, 50000000, 96000000,
		100000000, 100000001, 120000000, 150000000, 180000000, 180000001, 200000000, 219999999,
		220000000, 220000001, UINT32_MAX,
	};
	static const struct { OSC_TYPE Type; uint32_t Freq; } osc[] = {
		{ OSC_TYPE_RC, 12000000 }, { OSC_TYPE_XTAL, 12000000 }, { OSC_TYPE_XTAL, 16000000 },
		{ OSC_TYPE_XTAL, 24000000 }, { OSC_TYPE_TCXO, 25000000 }, { OSC_TYPE_XTAL, 1000000 },
	};

	for (size_t o = 0; o < sizeof(osc) / sizeof(osc[0]); o++)
	{
		for (size_t i = 0; i < sizeof(want) / sizeof(want[0]); i++)
		{
			CheckCoreFreq(osc[o].Type, osc[o].Freq, want[i]);
		}
	}
	// Named results with the FRO
	Fresh();
	SYSCON->SYSPLLSTAT = SYSCON_SYSPLLSTAT_LOCK_MASK;
	assert(Lpc546xxCoreClockSelect(OSC_TYPE_RC, CLK_FRO_12MHZ, 100000000));
	assert(SystemCoreClock == 100000000 && LPC546XX_VD_LEVEL[0] == LPC546XX_VD_1V20);
	assert(Lpc546xxCoreClockSelect(OSC_TYPE_RC, CLK_FRO_12MHZ, 102000000));
	assert(SystemCoreClock > 100000000 && SystemCoreClock <= 102000000 && LPC546XX_VD_LEVEL[0] == LPC546XX_VD_1V30);
	assert(Lpc546xxCoreClockSelect(OSC_TYPE_RC, CLK_FRO_12MHZ, 180000000));
	assert(SystemCoreClock == 180000000 && LPC546XX_VD_LEVEL[0] == LPC546XX_VD_1V30);
	assert(Lpc546xxCoreClockSelect(OSC_TYPE_RC, CLK_FRO_12MHZ, 0));
	assert(SystemCoreClock > 210000000U && LPC546XX_VD_LEVEL[0] == LPC546XX_VD_1V40);
	// The lock failure keeps the FRO whatever the wanted frequency
	SYSCON->SYSPLLSTAT = 0;
	assert(!Lpc546xxCoreClockSelect(OSC_TYPE_RC, CLK_FRO_12MHZ, 100000000));
	assert(SystemCoreClock == CLK_FRO_12MHZ && SYSCON->AHBCLKDIV == 0);
	// SystemInit with the board descriptor
	SYSCON->SYSPLLSTAT = SYSCON_SYSPLLSTAT_LOCK_MASK;
	g_McuOsc.CoreFreq = 60000000;
	SystemInit();
	assert(SystemCoreClock == RefCoreFreq(12000000, 60000000) && SystemCoreClock <= 60000000);
	g_McuOsc.CoreFreq = 0;
	SystemInit();
	assert(SystemCoreClock == RefCoreFreq(12000000, 0));
	// An unusable crystal falls back to the FRO, keeping the wanted frequency
	g_McuOsc.CoreOsc.Type = OSC_TYPE_XTAL;
	g_McuOsc.CoreOsc.Freq = 999999;
	g_McuOsc.CoreFreq = 60000000;
	SystemInit();
	assert(SystemCoreClock == RefCoreFreq(12000000, 60000000));
	g_McuOsc.CoreFreq = 0;
	printf("core frequency selection: PASS\n");
}

int main(void)
{
	setvbuf(stdout, NULL, _IONBF, 0);
	assert(mmap((void *)MAP_BASE, MAP_SIZE, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0) ==
		   (void *)MAP_BASE);
	TestLowClock();
	TestCoreClock();
	TestCoreFreq();
	TestAudioRates();
	TestClosest();
	TestFailures();
	printf("audio pll: PASS\n");

	return 0;
}
