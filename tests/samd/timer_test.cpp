// Timer core model: register operations are supplied by counter stand-ins.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "coredev/interrupt.h"
#include "coredev/iopincfg.h"
#include "coredev/timer.h"

typedef int IRQn_Type;
#define TCC0_CC_NUM 4
#define TCC0_SIZE 24
#define RTC_IRQn 3
#define TC1_IRQn 18
#define TC2_IRQn 19
#define TCC0_IRQn 17
#define PM_APBAMASK_RTC_Msk 1
static struct { uint32_t PM_APBCMASK, PM_APBAMASK; } s_Pm;
#define PM_REGS (&s_Pm)
static int s_LastDisabledChannel = -1;
static bool SamdGclkChannelDisable(uint8_t channel)
{
	s_LastDisabledChannel = channel;
	return true;
}
#define PM_APBCMASK_TC1_Msk 1
#define PM_APBCMASK_TC2_Msk 2
#define PM_APBCMASK_TCC0_Msk 4
#define GCLK_CLKCTRL_ID_RTC_Val 1
#define GCLK_CLKCTRL_ID_TC1_TC2_Val 2
#define GCLK_CLKCTRL_ID_TCC0_Val 3
#define EIC_EXTINT_NUM 16
#define SAMD_GCLK_MAIN 0
#define SAMD_GCLK_LF 1

static struct { uint32_t COUNT16; } s_Tc[2];
static uint32_t s_Tcc;
#define TC1_REGS (&s_Tc[0])
#define TC2_REGS (&s_Tc[1])
#define TCC0_REGS (&s_Tcc)
#include "timer_private.h"
#include "evsys_private.h"

struct CounterModel {
	uint32_t Count;
	bool Overflow;
	unsigned Matched;
};
static CounterModel s_Count[4];
static unsigned s_Events[4][4];
static unsigned s_OverflowEvents;
static unsigned s_Opens;
static unsigned s_Closes;
static bool s_CancelNext;
static bool s_ResetInHandler;
static uint32_t s_Pending;
static bool s_SysTickRunning;
bool SysTickTimerEnabled(void) { return s_SysTickRunning; }
bool SysTickTimerPowerOff(TimerDev_t *timer)
{
	s_SysTickRunning = false;
	timer->PowerOff = nullptr;
	timer->DevNo = -1;
	return true;
}
static uint32_t s_MainFreq = 48000000;
static uint32_t s_LfFreq = 32768;
static bool s_SetupFail;
static bool s_StopFail;
static bool s_StartFail;
static bool s_ResetFail;
static bool s_RtcWaitFail;
static bool s_RtcCompareSyncBusy;
static int s_RtcRunSyncFail = -1;
bool SysTickTimerInit(TimerDev_t *pTimer, const TimerCfg_t *pCfg);
static uint32_t SystemPeriphClockGet(int);
static unsigned GetLowFreqOscType();
static unsigned SamdIrqPrio(int);
static void NVIC_EnableIRQ(int);
static void NVIC_DisableIRQ(int);
static void NVIC_SetPriority(int, unsigned);
static unsigned NVIC_GetPriority(int);
static void NVIC_SetPendingIRQ(int);
static void NVIC_ClearPendingIRQ(int);
static unsigned s_TestHfUsers;
static unsigned s_TestLfUsers;
extern "C" bool SystemHighFreqClockEnable() { ++s_TestHfUsers; return true; }
extern "C" bool SystemLowFreqClockEnable() { ++s_TestLfUsers; return true; }
extern "C" void SystemHighFreqClockDisable() { assert(s_TestHfUsers); --s_TestHfUsers; }
extern "C" void SystemLowFreqClockDisable() { assert(s_TestLfUsers); --s_TestLfUsers; }
static uint32_t s_TestStartUs;
extern "C" uint32_t SystemHighFreqClockStartTime() { return s_TestStartUs; }
extern "C" uint32_t SystemLowFreqClockStartTime() { return s_TestStartUs; }
#define IRQ_PRIO_LOW 5
static void __WFI();
#include "timer_driver.h"
#include "sdelay_driver.h"

static void StopSysTick(TimerDev_t *)
{
	s_SysTickRunning = false;
}

bool SysTickTimerInit(TimerDev_t *pTimer, const TimerCfg_t *)
{
	pTimer->DevNo = 0;
	pTimer->Disable = StopSysTick;
	s_SysTickRunning = true;
	pTimer->Freq = 48000000;

	return true;
}

static uint32_t SystemPeriphClockGet(int Id) { return Id == SAMD_GCLK_LF ? s_LfFreq : s_MainFreq; }
static unsigned GetLowFreqOscType() { return 0; }
static unsigned SamdIrqPrio(int Prio) { return (unsigned)Prio; }
static void NVIC_EnableIRQ(int) {}
static void NVIC_DisableIRQ(int) {}
static void NVIC_SetPriority(int, unsigned) {}
static unsigned NVIC_GetPriority(int) { return 1; }
static void NVIC_SetPendingIRQ(int Irq) { s_Pending |= 1U << Irq; }
static void NVIC_ClearPendingIRQ(int Irq) { s_Pending &= ~(1U << Irq); }

static bool ModelSetup(SamdTimerData_t *) { return !s_SetupFail; }
static bool ModelRun(SamdTimerData_t *d, bool Run)
{
	if (d->pTimer->DevNo == 0 && (int)Run == s_RtcRunSyncFail)
	{
		s_RtcWaitFail = true;
	}

	return Run ? !s_StartFail : !s_StopFail;
}
static bool ModelReset(SamdTimerData_t *d)
{
	if (s_ResetFail)
	{
		return false;
	}

	s_Count[d->pTimer->DevNo] = {};
	return true;
}
static bool ModelRead(SamdTimerData_t *d, uint32_t *count)
{
	*count = s_Count[d->pTimer->DevNo].Count;
	return true;
}
static bool ModelOverflow(SamdTimerData_t *d)
{
	bool flag = s_Count[d->pTimer->DevNo].Overflow;
	s_Count[d->pTimer->DevNo].Overflow = false;
	return flag;
}
static bool ModelArm(SamdTimerData_t *d, int n, bool enable)
{
	if (enable && d->pTimer->DevNo == 0)
	{
		s_RtcCompareSyncBusy = true;
	}
	s_Count[d->pTimer->DevNo].Matched &= ~(1U << n);
	return true;
}
static bool ModelMatched(SamdTimerData_t *d, int n)
{
	bool flag = (s_Count[d->pTimer->DevNo].Matched & (1U << n)) != 0;
	s_Count[d->pTimer->DevNo].Matched &= ~(1U << n);
	return flag;
}
#define COUNTER_OPS(Name) \
	bool Name##Setup(SamdTimerData_t *d) { return ModelSetup(d); } \
	bool Name##Run(SamdTimerData_t *d, bool r) { return ModelRun(d, r); } \
	bool Name##Reset(SamdTimerData_t *d) { return ModelReset(d); } \
	bool Name##Read(SamdTimerData_t *d, uint32_t *c) { return ModelRead(d, c); } \
	bool Name##Overflow(SamdTimerData_t *d) { return ModelOverflow(d); } \
	bool Name##Arm(SamdTimerData_t *d, int n, bool e) { return ModelArm(d, n, e); } \
	bool Name##Matched(SamdTimerData_t *d, int n) { return ModelMatched(d, n); }
COUNTER_OPS(SamdRtc)
COUNTER_OPS(SamdTc)
COUNTER_OPS(SamdTcc)
bool SamdRtcWait(SamdTimerData_t *, bool)
{
	s_RtcCompareSyncBusy = false;
	return !s_RtcWaitFail;
}
void SamdRtcResume(SamdTimerData_t *)
{
	if (s_RtcCompareSyncBusy)
	{
		NVIC_SetPendingIRQ(RTC_IRQn);
	}
}
bool SamdRtcEvent(SamdTimerData_t *d)
{
	return s_Count[d->pTimer->DevNo].Matched != 0 || s_Count[d->pTimer->DevNo].Overflow;
}
uint32_t SamdRtcTickGen(SamdTimerData_t *d) { return d->bTick ? 4 : 0; }
uint32_t SamdRtcLag(SamdTimerData_t *) { return 0; }
bool SamdTcCapture(SamdTimerData_t *, bool) { return true; }
bool SamdTccCapture(SamdTimerData_t *, bool) { return true; }
bool SamdTcCaptured(SamdTimerData_t *, uint32_t *) { return false; }
bool SamdTccCaptured(SamdTimerData_t *, uint32_t *) { return false; }
int SamdEvsysOpen(int, int, int, int, SamdEvsysHandler_t, void *, int)
{
	s_Opens++;
	return 0;
}
void SamdEvsysClose(int, int) { s_Closes++; }
bool SamdEicEvent(int, IOPINSENSE) { return true; }

static void Event(TimerDev_t *timer, uint32_t event)
{
	if (event & TIMER_EVT_COUNTER_OVR)
	{
		s_OverflowEvents++;
	}
	for (int i = 0; i < 4; i++)
	{
		if (event & TIMER_EVT_TRIGGER(i))
		{
			s_Events[timer->DevNo][i]++;
			if (s_CancelNext && i == 0)
			{
				TimerDisableTrigger(timer, 1);
			}
			if (s_ResetInHandler)
			{
				TimerReset(timer);
			}
		}
	}
}
static void Advance(int DevNo, uint64_t Ticks)
{
	SamdTimerData_t *d = s_SamdTimerData[DevNo];
	uint64_t next = s_Count[DevNo].Count + Ticks;
	uint64_t span = (uint64_t)d->CountMask + 1U;

	s_Count[DevNo].Overflow = next >= span;
	s_Count[DevNo].Count = (uint32_t)(next & (span - 1));
	s_Count[DevNo].Matched = (1U << d->NbTrig) - 1;
	SamdTimerIrq(DevNo);
}
// The sDelay timer reaches its trigger during the wait
static int s_WfiDevNo = -1;
static uint64_t s_WfiTicks;
static void __WFI()
{
	s_WfiDevNo = s_SDelayTimer.DevNo;
	s_WfiTicks = s_SamdTimerData[s_SDelayTimer.DevNo]->pTrig[0].Ticks;
	Advance(s_SDelayTimer.DevNo, s_WfiTicks);
}
// The 64-bit formulas SamdTimerPeriod and SamdTimerNextDeadline replace
static void RefPeriod(uint32_t Freq, uint64_t nsPeriod, uint32_t *pTicks, uint64_t *pActual)
{
	uint64_t ticks = UINT32_MAX;

	if (nsPeriod <= (UINT32_MAX * 1000000000ULL) / Freq)
	{
		ticks = (nsPeriod * Freq + 500000000ULL) / 1000000000ULL;
	}
	if (ticks < SAMD_TIMER_MIN_TICKS)
	{
		ticks = SAMD_TIMER_MIN_TICKS;
	}
	*pTicks = (uint32_t)ticks;
	*pActual = (ticks * 1000000000ULL + Freq / 2) / Freq;
}

static uint64_t s_Lcg = 0x123456789ABCDEFULL;

static uint64_t Rand64()
{
	s_Lcg = s_Lcg * 6364136223846793005ULL + 1442695040888963407ULL;

	return s_Lcg ^ (s_Lcg >> 29);
}

static void CheckPeriod(uint32_t Freq, uint64_t nsPeriod)
{
	uint32_t ticks;
	uint32_t refTicks;
	uint64_t actual;
	uint64_t refActual;

	assert(SamdTimerPeriod(Freq, nsPeriod, &ticks, &actual));
	RefPeriod(Freq, nsPeriod, &refTicks, &refActual);
	if (ticks != refTicks || actual != refActual)
	{
		printf("Period %u Hz %llu ns: %u %llu, expected %u %llu\n", Freq,
			   (unsigned long long)nsPeriod, ticks, (unsigned long long)actual,
			   refTicks, (unsigned long long)refActual);
		assert(false);
	}
}

static void CheckDeadline(uint64_t Deadline, uint32_t Ticks, uint64_t Late)
{
	uint64_t now = Deadline + Late;
	uint64_t res = SamdTimerNextDeadline(Deadline, Ticks, now);

	assert(res == Deadline + (Late / Ticks + 1) * Ticks);
	assert(res > now && res - now <= Ticks);
}

// Timer period and deadline computations against the 64-bit formulas
static void MathCheck()
{
	static const uint32_t freqs[] = {
		1, 3, 32, 1000, 1024, 32768, 46875, 1000000, 1000001, 8000000,
		47999999, 48000000, 96000000, 999999999, 1000000000, 0x7FFFFFFFU,
		0x80000000U, 0xFFFFFFFFU
	};
	static const uint32_t ticks[] = {
		SAMD_TIMER_MIN_TICKS, 5, 255, 1000, 65535, 65536, 1000003, 0x7FFFFFFFU,
		0x80000000U, 0xFFFFFFFEU, 0xFFFFFFFFU
	};
	uint64_t limit;
	uint64_t period[15];
	uint64_t late[8];
	uint32_t t;

	assert(SamdTimerMul(0xFFFFFFFFU, 0xFFFFFFFFU) == 0xFFFFFFFE00000001ULL);
	for (int i = 0; i < 100000; i++)
	{
		uint32_t a = (uint32_t)Rand64();
		uint32_t b = (uint32_t)Rand64();

		assert(SamdTimerMul(a, b) == (uint64_t)a * b);
	}

	for (uint32_t f : freqs)
	{
		limit = (UINT32_MAX * 1000000000ULL) / f;
		period[0] = 1;
		period[1] = 2;
		period[2] = 999;
		period[3] = 1000;
		period[4] = 999999999;
		period[5] = 1000000000;
		period[6] = 1000000001;
		period[7] = 0xFFFFFFFFULL;
		period[8] = 0x100000000ULL;
		period[9] = limit - 1;
		period[10] = limit;
		period[11] = limit + 1;
		period[12] = 1000000000ULL << 32;
		period[13] = (1000000000ULL << 32) - 1;
		period[14] = ~0ULL;
		for (uint64_t p : period)
		{
			if (p != 0)
			{
				CheckPeriod(f, p);
			}
		}
		for (int i = 0; i < 20000; i++)
		{
			uint64_t p = Rand64() >> (Rand64() % 64);

			if (p != 0)
			{
				CheckPeriod(f, p);
			}
		}
	}

	for (uint32_t tk : ticks)
	{
		late[0] = tk;
		late[1] = (uint64_t)tk + 1;
		late[2] = 2ULL * tk - 1;
		late[3] = 2ULL * tk;
		late[4] = 0xFFFFFFFFULL;
		late[5] = 0x100000000ULL;
		late[6] = (uint64_t)tk << 32;
		late[7] = ((uint64_t)tk << 32) + tk - 1;
		for (uint64_t l : late)
		{
			if (l >= tk)
			{
				CheckDeadline(0x0000123400005678ULL, tk, l);
			}
		}
		for (int i = 0; i < 20000; i++)
		{
			CheckDeadline(Rand64() >> 2, tk, tk + (Rand64() >> (Rand64() % 62 + 2)));
		}
	}
	for (int i = 0; i < 20000; i++)
	{
		t = (uint32_t)Rand64();
		if (t >= SAMD_TIMER_MIN_TICKS)
		{
			CheckDeadline(Rand64() >> 2, t, t + (Rand64() >> (Rand64() % 62 + 2)));
		}
	}
}

int main()
{
	TimerDev_t timer = {};
	TimerCfg_t cfg = { .DevNo = 0, .IntPrio = 1, .EvtHandler = Event };

	MathCheck();

	// A long compare followed immediately by WFI must have no pending
	// synchronization interrupt. Only advancing to the deadline fires it.
	cfg.Freq = 1024;
	assert(TimerInit(&timer, &cfg));
	assert(nsTimerEnableTrigger(&timer, 0, 1000000000ULL, TIMER_TRIG_TYPE_SINGLE, nullptr, nullptr));
	assert((s_Pending & (1U << RTC_IRQn)) == 0);
	Advance(0, 1024);
	assert(s_Events[0][0] == 1);
	assert(TimerPowerOff(&timer));
	cfg.Freq = 0;
	assert(sDelay(0));
	assert(sDelay(1));
	// The low power timer, the RTC, released at the end
	assert(s_WfiDevNo == 0 && s_SamdTimerData[0] == nullptr);
	assert(s_TestLfUsers == 0 && s_TestHfUsers == 0);
	// The clock start time is part of the delay
	uint64_t fullTicks = s_WfiTicks;
	s_TestStartUs = 250000;
	assert(sDelay(1));
	assert(s_WfiTicks < fullTicks && s_WfiTicks * 4 > fullTicks * 3 - 4);
	s_TestStartUs = 2000000;
	s_WfiDevNo = -1;
	assert(sDelay(1) && s_WfiDevNo == -1);
	s_TestStartUs = 0;
	// The RTC held by the application, sDelay takes a free TC and leaves the RTC
	assert(TimerInit(&timer, &cfg));
	TimerDisable(&timer);
	assert(sDelay(1));
	assert(s_WfiDevNo == TimerGetHighFreqDevNo());
	assert(s_SamdTimerData[0] != nullptr && s_SamdTimerData[0]->pTimer == &timer);
	assert(s_SamdTimerData[s_WfiDevNo] == nullptr);
	assert(TimerPowerOff(&timer));
	s_Events[0][0] = 0;
	for (int dev = 0; dev < 4; dev++)
	{
		if (dev > 0) TimerDisable(&timer);
		cfg.DevNo = dev;
		assert(TimerInit(&timer, &cfg));
		assert(!TimerInit(&timer, &cfg));
		// A disabled timer stays with its Timer object until PowerOff
		TimerDev_t other = {};
		TimerDisable(&timer);
		assert(!TimerInit(&other, &cfg));
		assert(TimerPowerOff(&timer));
		assert(!TimerEnable(&timer));
		assert(TimerInit(&other, &cfg));
		assert(TimerPowerOff(&other));
		assert(TimerInit(&timer, &cfg));
		assert(s_SamdTimerData[dev]->pOps == (dev == 0 ? &s_SamdRtcOps : dev < 3 ? &s_SamdTcOps : &s_SamdTccOps));
		assert(s_SamdTimerData[dev]->pTickOps == nullptr);
		assert(TimerGetMaxTrigger(&timer) == (dev == 0 ? 1 : dev < 3 ? 2 : 4));
		assert(nsTimerEnableTrigger(&timer, 0, 1000000, TIMER_TRIG_TYPE_CONTINUOUS, nullptr, nullptr));
		uint32_t ticks = s_SamdTimerData[dev]->pTrig[0].Ticks;
		Advance(dev, ticks);
		assert(s_Events[dev][0] == 1);
		Advance(dev, ticks * 3);
		assert(s_Events[dev][0] == 2);
		assert(s_SamdTimerData[dev]->pTrig[0].Deadline == (uint64_t)ticks * 5);
		TimerDisableTrigger(&timer, 0);
		assert(nsTimerEnableTrigger(&timer, 0, 1000000, TIMER_TRIG_TYPE_SINGLE, nullptr, nullptr));
		Advance(dev, ticks);
		assert(!s_SamdTimerData[dev]->pTrig[0].bActive);
		assert(s_Events[dev][0] == 3);
		TimerReset(&timer);
		s_Count[dev].Count = s_SamdTimerData[dev]->CountMask - 1U;
		uint64_t before = TimerGetTickCount(&timer);
		Advance(dev, 4);
		assert(TimerGetTickCount(&timer) == before + 4);
		TimerDisable(&timer);
		assert(!s_SamdTimerData[dev]->bRunning);
		assert(TimerEnable(&timer));
		// A changed source needs a new frequency selection before restart.
		assert(nsTimerEnableTrigger(&timer, 0, 1000000000, TIMER_TRIG_TYPE_CONTINUOUS, nullptr, nullptr));
		TimerDisable(&timer);
		uint32_t &source = dev == 0 ? s_LfFreq : s_MainFreq;
		uint32_t original = source;
		uint32_t requested = timer.Freq;

		source /= 2;
		assert(!TimerEnable(&timer));
		assert(!s_SamdTimerData[dev]->bRunning);
		uint32_t actual = timer.SetFrequency(&timer, requested);

		assert(actual != 0 && s_SamdTimerData[dev]->BaseFreq == source);
		assert(s_SamdTimerData[dev]->bRunning && TimerGetTickCount(&timer) == 0);
		assert(s_SamdTimerData[dev]->pTrig[0].Ticks == actual);
		assert(s_SamdTimerData[dev]->pTrig[0].Info.nsPeriod == 1000000000);
		TimerDisable(&timer);
		source = 0;
		assert(!TimerEnable(&timer));
		assert(timer.SetFrequency(&timer, requested) == 0);
		assert(!s_SamdTimerData[dev]->bRunning);
		assert(s_SamdTimerData[dev]->BaseFreq == original / 2);
		source = original;
		s_SetupFail = true;
		assert(timer.SetFrequency(&timer, requested) == 0);
		assert(s_SamdTimerData[dev]->BaseFreq == 0);
		assert(!TimerEnable(&timer) && !s_SamdTimerData[dev]->bRunning);
		s_SetupFail = false;
		assert(timer.SetFrequency(&timer, requested) != 0);
		// Each hardware failure must prevent Enable on an unchanged source.
		bool *failures[] = { &s_StopFail, &s_SetupFail, &s_ResetFail, &s_StartFail };

		for (bool *failure : failures)
		{
			*failure = true;
			assert(timer.SetFrequency(&timer, requested) == 0);
			assert(s_SamdTimerData[dev]->BaseFreq == 0);
			*failure = false;
			assert(!TimerEnable(&timer));
			assert(timer.SetFrequency(&timer, requested) != 0);
			assert(s_SamdTimerData[dev]->BaseFreq == source);
			assert(s_SamdTimerData[dev]->bRunning);
		}
		if (dev == 0)
		{
			for (int run = 0; run < 2; run++)
			{
				TimerDisable(&timer);
				s_RtcRunSyncFail = run;
				if (run)
				{
					assert(!TimerEnable(&timer));
				}
				else
				{
					TimerDisable(&timer);
				}
				assert(!s_SamdTimerData[dev]->bRunning);
				assert(s_SamdTimerData[dev]->BaseFreq == 0);
				s_RtcRunSyncFail = -1;
				s_RtcWaitFail = false;
				assert(!TimerEnable(&timer));
				assert(timer.SetFrequency(&timer, requested) != 0);
			}
		}
	}
	assert(s_OverflowEvents == 4);
	// Capture routing is released before moving the same handle to RTC.
	assert(TimerEnableExtTrigger(&timer, 2, TIMER_EXTTRIG_SENSE_TOGGLE));
	assert(s_Opens == 1);
	cfg.DevNo = 0;
	cfg.bTickInt = true;
	TimerDisable(&timer);
	assert(TimerInit(&timer, &cfg));
	assert(s_Closes == 1 && s_Opens == 2);
	assert(!TimerEnableExtTrigger(&timer, 2, TIMER_EXTTRIG_SENSE_TOGGLE));
	assert(TimerEnableExtTrigger(&timer, 2, TIMER_EXTTRIG_SENSE_DISABLE));
	cfg.bTickInt = false;
	TimerDisable(&timer);
	assert(TimerInit(&timer, &cfg));
	assert(s_Closes == 2 && s_Opens == 2);
	// A callback changing another due trigger suppresses its old event.
	cfg.DevNo = 1;
	TimerDisable(&timer);
	assert(TimerInit(&timer, &cfg));
	for (int i = 0; i < 2; i++)
	{
		assert(nsTimerEnableTrigger(&timer, i, 1000000, TIMER_TRIG_TYPE_CONTINUOUS, nullptr, nullptr));
	}
	s_CancelNext = true;
	Advance(1, s_SamdTimerData[1]->pTrig[0].Ticks);
	assert(s_Events[1][1] == 0);
	s_CancelNext = false;
	s_ResetInHandler = true;
	Advance(1, s_SamdTimerData[1]->pTrig[0].Ticks);
	assert(TimerGetTickCount(&timer) == 0);
	// SysTick follows the existing hardware device numbers.
	assert(TimerGetLowFreqDevCount() == 1);
	assert(TimerGetHighFreqDevCount() == 4);
	cfg.DevNo = SAMD_SYSTICK_TIMER_DEVNO;
	TimerDisable(&timer);
	assert(cfg.DevNo == 4 && TimerInit(&timer, &cfg));
	assert(timer.DevNo == 4 && timer.Freq == 48000000);
	assert(s_SamdTimerData[1] == nullptr);
	TimerDev_t other = {};
	assert(!TimerInit(&other, &cfg));
	TimerDisable(&timer);
	assert(TimerInit(&timer, &cfg));
	assert(SysTickTimerEnabled());
	cfg.bTickInt = true;
	assert(!TimerInit(&timer, &cfg));
	assert(SysTickTimerEnabled());
	cfg.bTickInt = false;
	cfg.DevNo = 2;
	TimerDisable(&timer);
	assert(TimerInit(&timer, &cfg));
	assert(!SysTickTimerEnabled() && s_SamdSysTickOwner == nullptr);
	cfg.DevNo = 4;
	assert(TimerInit(&other, &cfg));
	cfg.DevNo = 5;
	assert(!TimerInit(&timer, &cfg));
	assert(TimerPowerOff(&other));
	assert(!TimerPowerOff(&other));
	assert(!SysTickTimerEnabled());
	cfg.DevNo = 1;
	assert(TimerInit(&other, &cfg));
	s_Pm.PM_APBCMASK = PM_APBCMASK_TC1_Msk | PM_APBCMASK_TC2_Msk;
	s_LastDisabledChannel = -1;
	assert(TimerPowerOff(&other));
	assert(s_LastDisabledChannel == -1);
	assert(s_Pm.PM_APBCMASK == PM_APBCMASK_TC2_Msk);
	assert(TimerPowerOff(&timer));
	assert(s_LastDisabledChannel == GCLK_CLKCTRL_ID_TC1_TC2_Val);
	assert(s_Pm.PM_APBCMASK == 0U);
	puts("SAMD timer family selection, rollover, triggers, routing and reinitialization: PASS");
}
