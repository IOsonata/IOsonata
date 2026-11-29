// Host test of math_int64.h and of the timer and delay factor conversions
// using it, against the 64-bit C operations they replace. The Makefile builds
// it as is and with __ARM_ARCH_ISA_THUMB 1, the 32-bit operations of the
// Cortex-M0 and M0+.
#include <cassert>
#include <cstdint>
#include <cstdio>

#include "math_int64.h"
#include "coredev/timer.h"
#include "coredev/system_core_clock.h"

static uint64_t s_Lcg = 0x0123456789ABCDEFULL;
static uint64_t s_TrigNs;

static uint64_t Rand64()
{
	s_Lcg = s_Lcg * 6364136223846793005ULL + 1442695040888963407ULL;

	return s_Lcg ^ (s_Lcg >> 29);
}

// Random value of random magnitude
static uint64_t RandMag()
{
	return Rand64() >> (Rand64() % 64);
}

// The formulas before math_int64.h
static uint64_t RefTickToTime(uint32_t Freq, uint64_t Count, uint32_t UnitPerSec)
{
	uint64_t f = Freq;

	if (f == 0)
	{
		return 0;
	}

	return (Count / f) * UnitPerSec + (Count % f) * UnitPerSec / f;
}

static uint64_t RefNanosecondToTick(uint32_t Freq, uint64_t nsTime)
{
	uint64_t f = Freq;

	return (nsTime / 1000000000ULL) * f + ((nsTime % 1000000000ULL) * f + 500000000ULL) / 1000000000ULL;
}

static uint32_t RefDelayFactor(uint32_t CpuHz, uint32_t LowHz, uint32_t LowFactor,
	uint32_t HighHz, uint32_t HighFactor)
{
	uint32_t span;

	if (CpuHz <= LowHz || HighHz <= LowHz)
	{
		if (LowHz == 0U)
		{
			return LowFactor;
		}
		return (uint32_t)(((uint64_t)LowFactor * CpuHz + LowHz / 2U) / LowHz);
	}
	if (CpuHz >= HighHz)
	{
		return (uint32_t)(((uint64_t)HighFactor * CpuHz + HighHz / 2U) / HighHz);
	}
	span = HighHz - LowHz;

	return (uint32_t)(((uint64_t)LowFactor * (HighHz - CpuHz) +
		(uint64_t)HighFactor * (CpuHz - LowHz) + span / 2U) / span);
}

static uint64_t TestTrigger(TimerDev_t * const, int, uint64_t nsPeriod, TIMER_TRIG_TYPE,
	TimerTrigEvtHandler_t const, void * const)
{
	return nsPeriod + s_TrigNs;
}

static void CheckDiv(uint64_t N, uint32_t D)
{
	uint32_t rem = 0xA5A5A5A5U;
	uint64_t q = Div64By32(N, D, &rem);

	if (q != N / D || rem != N % D)
	{
		printf("Div64By32 %llx / %x: %llx %x\n", (unsigned long long)N, D,
			(unsigned long long)q, rem);
		assert(false);
	}
	assert(Div64By32(N, D, NULL) == q);
	assert(NextMultiple64By32(N, D) == (N / D + 1U) * D);
}

static void CheckDiv64(uint64_t N, uint64_t D)
{
	uint64_t rem = 0xA5A5A5A5A5A5A5A5ULL;
	uint64_t q = Div64(N, D, &rem);

	if (q != N / D || rem != N % D)
	{
		printf("Div64 %llx / %llx: %llx %llx\n", (unsigned long long)N, (unsigned long long)D,
			(unsigned long long)q, (unsigned long long)rem);
		assert(false);
	}
	assert(Div64(N, D, NULL) == q);
	assert(NextMultiple64(N, D) == (N / D + 1U) * D);
}

static void CheckTimer(uint32_t Freq, uint64_t Value)
{
	TimerDev_t timer = {};

	timer.Freq = Freq;
	assert(TimerTickToTime(&timer, Value, 1000U) == RefTickToTime(Freq, Value, 1000U));
	assert(TimerTickToTime(&timer, Value, 1000000U) == RefTickToTime(Freq, Value, 1000000U));
	assert(TimerTickToTime(&timer, Value, 1000000000U) == RefTickToTime(Freq, Value, 1000000000U));
	assert(TimerNanosecondToTick(&timer, Value) == RefNanosecondToTick(Freq, Value));
}

int main()
{
	static const uint32_t divs[] = {
		1, 2, 3, 10, 1000, 32768, 1000000, 1000000000U, 0x7FFFFFFFU, 0x80000000U,
		0x80000001U, 0xFFFFFFFEU, 0xFFFFFFFFU
	};
	static const uint64_t nums[] = {
		0, 1, 0xFFFFFFFFULL, 0x100000000ULL, 0x1FFFFFFFFULL, 0x7FFFFFFFFFFFFFFFULL,
		0x8000000000000000ULL, 0xFFFFFFFF00000000ULL, 0xFFFFFFFFFFFFFFFFULL
	};
	static const uint64_t divs64[] = {
		0x100000000ULL, 0x1FFFFFFFFULL, 0x1000000FFULL, 0xFF00000000ULL, 0x1FF00000000ULL,
		0x10000FFFF0000ULL, 0x7FFFFFFF80000000ULL, 0xFFFFFFFFFFFFFFFFULL
	};
	static const uint32_t freqs[] = {
		1, 3, 32, 1000, 32768, 1000000, 16000000, 48000000, 64000000, 480000000U,
		1000000000U, 0xFFFFFFFFU
	};
	TimerDev_t timer = {};
	uint32_t a;
	uint32_t b;
	uint32_t d;
	uint32_t cpu;
	uint32_t low;
	uint32_t high;
	uint32_t lowf;
	uint32_t highf;
	uint64_t x;
	uint64_t y;

	assert(Mul32To64(0xFFFFFFFFU, 0xFFFFFFFFU) == 0xFFFFFFFE00000001ULL);
	assert(Mul64(0xFFFFFFFFFFFFFFFFULL, 0xFFFFFFFFFFFFFFFFULL) == 1U);
	for (int i = 0; i < 1000000; i++)
	{
		a = (uint32_t)RandMag();
		b = (uint32_t)RandMag();
		x = RandMag();
		y = RandMag();
		assert(Mul32To64(a, b) == (uint64_t)a * b);
		assert(Mul64(x, y) == x * y);
		assert(Mul64(x, b) == x * b);
	}

	for (uint32_t dv : divs)
	{
		for (uint64_t n : nums)
		{
			CheckDiv(n, dv);
			CheckDiv(n - 1, dv);
		}
		CheckDiv((uint64_t)dv << 32, dv);
		CheckDiv(((uint64_t)dv << 32) - 1, dv);
		CheckDiv((uint64_t)(dv - 1) << 32, dv);
	}
	for (int i = 0; i < 1000000; i++)
	{
		d = (uint32_t)RandMag();
		if (d != 0)
		{
			CheckDiv(RandMag(), d);
		}
	}

	for (uint64_t n : nums)
	{
		for (uint64_t dv : nums)
		{
			if (dv != 0)
			{
				CheckDiv64(n, dv);
				CheckDiv64(n, dv - 1 != 0 ? dv - 1 : 1);
			}
		}
		CheckDiv64(n, 0x100000001ULL);
		CheckDiv64(n, 0x8000000000000001ULL);
	}
	// Quotients of 1 to 32 bits around each alignment of the divisor
	for (uint64_t dv : divs64)
	{
		for (int k = 0; k < 32; k++)
		{
			for (int j = -1; j <= 1; j++)
			{
				uint64_t q = (1ULL << k) + (uint64_t)(int64_t)j;

				if (q != 0 && q <= 0xFFFFFFFFFFFFFFFFULL / dv)
				{
					CheckDiv64(q * dv, dv);
					CheckDiv64(q * dv - 1U, dv);
					if (q * dv + (dv - 1U) >= q * dv)
					{
						CheckDiv64(q * dv + (dv - 1U), dv);
					}
				}
			}
		}
	}
	for (int i = 0; i < 1000000; i++)
	{
		y = RandMag();
		if (y != 0)
		{
			CheckDiv64(RandMag(), y);
		}
	}

	for (uint32_t f : freqs)
	{
		for (uint64_t n : nums)
		{
			CheckTimer(f, n);
		}
		for (int i = 0; i < 20000; i++)
		{
			CheckTimer(f, RandMag());
		}
	}
	timer.Freq = 0;
	assert(TimerTickToTime(&timer, 12345, 1000U) == 0);

	// The msec trigger, converted to nsec and back
	timer.Freq = 32768;
	timer.EnableTrigger = TestTrigger;
	for (int i = 0; i < 100000; i++)
	{
		a = (uint32_t)RandMag();
		s_TrigNs = RandMag();
		x = Mul32To64(a, 1000000U) + s_TrigNs;
		assert(msTimerEnableTrigger(&timer, 0, a, TIMER_TRIG_TYPE_SINGLE, NULL, NULL) ==
			(uint32_t)(x / 1000000ULL));
	}

	for (int i = 0; i < 1000000; i++)
	{
		cpu = (uint32_t)RandMag();
		low = (uint32_t)RandMag();
		high = (uint32_t)RandMag();
		lowf = (uint32_t)RandMag();
		highf = (uint32_t)RandMag();
		assert(CalcDelayFactor(cpu, low, lowf, high, highf) ==
			RefDelayFactor(cpu, low, lowf, high, highf));
	}
	assert(CalcDelayFactor(24000000U, 24000000U, 1844990U, 48000000U, 3691125U) == 1844990U);
	assert(CalcDelayFactor(48000000U, 24000000U, 1844990U, 48000000U, 3691125U) == 3691125U);
	assert(CalcDelayFactor(0U, 0U, 77U, 48000000U, 3691125U) == 77U);

	printf("math_int64.h and the timer and delay factor conversions: PASS\n");

	return 0;
}
