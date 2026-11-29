// Each hardware alarm is a separately owned timer on the shared 1 MHz counter.
#include "rp2.h"
#include "hardware/regs/timer.h"
#include "coredev/interrupt.h"
#include "coredev/timer.h"
#include "coredev/system_core_clock.h"
#ifndef __riscv
#include "timer_systick.h"
#endif
#ifdef RP2350
#define RP_TIMER_COUNT 8
#else
#define RP_TIMER_COUNT 4
#endif

struct RpAlarm {
	TimerDev_t *Owner;
	uint64_t Base;
	uint64_t Start;
	uint32_t Deadline;
	uint32_t Period;
	bool Running;
	union {
		TimerTrig_t Trigger;
		struct {
			void (*Handler)(void *);
			void *Ctx;
			int *Handle;
		} OneShot;
	};
};

static RpAlarm s_Alarm[RP_TIMER_COUNT];
#ifndef __riscv
static TimerDev_t *s_SysTick;
#endif
#ifdef RP2040
// Measured on Pico at 125 MHz, indexed by virtual timer number (alarms, then SysTick).
static const uint32_t s_TimerSetupNs[] = {149280, 30144, 30176, 30272, 71000};
#elif defined(RP2350) && defined(__riscv)
// Pico 2 Hazard3 at 150 MHz, in DevNo order (TIMER0 alarms, then TIMER1).
static const uint32_t s_TimerSetupNs[RP_TIMER_COUNT] = {
	30750, 16750, 16500, 16250,
	16750, 16000, 16000, 16000
};
#elif defined(RP2350)
// Pico 2 Cortex-M33 at 150 MHz: TIMER0 alarms, TIMER1 alarms, SysTick.
static const uint32_t s_TimerSetupNs[RP_TIMER_COUNT + 1] = {
	32427, 16033, 14773, 14527,
	14673, 14260, 14260, 14260,
	26000
};
#endif

static uintptr_t RpTimerBase(unsigned dev)
{
#ifdef RP2350
	return dev < 4 ? TIMER0_BASE : TIMER1_BASE;
#else
	(void)dev;
	return TIMER_BASE;
#endif
}

static uint64_t RpTime(unsigned dev)
{
	uintptr_t base = RpTimerBase(dev);
	uint32_t hi, lo;

	do {
		hi = RP_REG(base, TIMER_TIMERAWH_OFFSET);
		lo = RP_REG(base, TIMER_TIMERAWL_OFFSET);
	} while (hi != RP_REG(base, TIMER_TIMERAWH_OFFSET));
	return ((uint64_t)hi << 32) | lo;
}

static void RpDisarm(unsigned dev)
{
	uintptr_t base = RpTimerBase(dev);
	uint32_t mask = 1U << (dev % 4);
	RP_CLR(base, TIMER_INTE_OFFSET) = mask;
	RP_CLR(base, TIMER_INTF_OFFSET) = mask;
	RP_REG(base, TIMER_ARMED_OFFSET) = mask;
	RP_REG(base, TIMER_INTR_OFFSET) = mask;
}

static void RpArm(unsigned dev)
{
	RpAlarm &a = s_Alarm[dev];
	uintptr_t base = RpTimerBase(dev);
	uint32_t mask = 1U << (dev % 4);

	RP_SET(base, TIMER_INTE_OFFSET) = mask;
	RP_REG(base, TIMER_ALARM0_OFFSET + 4 * (dev % 4)) = a.Deadline;
	// A short deadline can pass between reading the counter and arming it.
	if ((int32_t)(RP_REG(base, TIMER_TIMERAWL_OFFSET) - a.Deadline) >= 0)
	{
		RP_SET(base, TIMER_INTF_OFFSET) = mask;
	}
}

static uint64_t RpCount(TimerDev_t *t)
{
	uint32_t state = DisableInterrupt();
	RpAlarm &a = s_Alarm[t->DevNo];
	uint64_t ticks = a.Owner == t ? a.Base : 0;
	if (a.Owner == t && a.Running)
	{
		ticks += RpTime(t->DevNo) - a.Start;
	}
	EnableInterrupt(state);
	return ticks;
}

static bool RpEnable(TimerDev_t *t)
{
	RpAlarm &a = s_Alarm[t->DevNo];
	uint32_t state = DisableInterrupt();
	bool ok = a.Owner == t;
	if (ok && !a.Running)
	{
		ok = t->DevNo < TimerGetLowFreqDevCount() ? SystemLowFreqClockEnable() : SystemHighFreqClockEnable();
		if (ok)
		{
			a.Start = RpTime(t->DevNo);
			a.Running = true;
			if (a.Period)
			{
				a.Deadline = (uint32_t)a.Start + a.Period;
				RpArm(t->DevNo);
			}
		}
	}
	EnableInterrupt(state);
	return ok;
}

static void RpDisable(TimerDev_t *t)
{
	RpAlarm &a = s_Alarm[t->DevNo];
	uint32_t state = DisableInterrupt();
	if (a.Owner == t && a.Running)
	{
		a.Base = RpCount(t);
		RpDisarm(t->DevNo);
		a.Running = false;
		if (t->DevNo < TimerGetLowFreqDevCount()) SystemLowFreqClockDisable();
		else SystemHighFreqClockDisable();
	}
	EnableInterrupt(state);
}

static bool RpPowerOff(TimerDev_t *t)
{
	RpAlarm &a = s_Alarm[t->DevNo];
	uint32_t state = DisableInterrupt();
	bool ok = a.Owner == t;
	if (ok)
	{
		RpDisable(t);
		a = {};
		t->PowerOff = nullptr;
	}
	EnableInterrupt(state);
	return ok;
}

static void RpReset(TimerDev_t *t)
{
	uint32_t state = DisableInterrupt();
	RpAlarm &a = s_Alarm[t->DevNo];
	if (a.Owner != t)
	{
		EnableInterrupt(state);
		return;
	}
	a.Base = 0;
	a.Start = RpTime(t->DevNo);
	EnableInterrupt(state);
}
static int RpMax(TimerDev_t *) { return 1; }
static int RpAvail(TimerDev_t *t) { return s_Alarm[t->DevNo].Period ? -1 : 0; }
static uint32_t RpFreq(TimerDev_t *t, uint32_t) { return t->Freq; }

static void RpDisableTrigger(TimerDev_t *t, int trigger)
{
	if (trigger == 0 && s_Alarm[t->DevNo].Owner == t)
	{
		uint32_t state = DisableInterrupt();
		RpDisarm(t->DevNo);
		s_Alarm[t->DevNo].Period = 0;
		EnableInterrupt(state);
	}
}

static uint64_t RpTrigger(TimerDev_t *t, int trigger, uint64_t ns, TIMER_TRIG_TYPE type,
	TimerTrigEvtHandler_t cb, void *ctx)
{
	RpAlarm &a = s_Alarm[t->DevNo];
	uint64_t ticks;
	uint32_t rem;
	uint32_t state;
	if (a.Owner != t || trigger || !ns || (type != TIMER_TRIG_TYPE_SINGLE && type != TIMER_TRIG_TYPE_CONTINUOUS))
	{
		return 0;
	}
	// nsPeriod is 1000000000 / Freq, it fits 32 bits
#ifdef __riscv
	ticks = Div64By32(ns, (uint32_t)t->nsPeriod, &rem) + (rem >= t->nsPeriod / 2U);
#else
	ticks = Div64By32(ns, 1000U, &rem) + (rem >= 500U);
#endif
	state = DisableInterrupt();
	RpDisarm(t->DevNo);
	a.Period = ticks < 1 ? 1 : ticks > INT32_MAX ? INT32_MAX : (uint32_t)ticks;
	ns = Mul64(a.Period, t->nsPeriod);
	a.Trigger = {type, ns, cb, ctx};
	if (a.Running)
	{
		a.Deadline = (uint32_t)RpTime(t->DevNo) + a.Period;
		RpArm(t->DevNo);
	}
	EnableInterrupt(state);
	return ns;
}

void RpAlarmAfterUs(int *handle, int priority, uint32_t us, void (*handler)(void *), void *ctx)
{
	for (int dev = TimerGetLowFreqDevCount() - 1; dev >= 0; dev--)
	{
		RpAlarm &a = s_Alarm[dev];

		if (a.Owner || a.Running) continue;
		if (!SystemLowFreqClockEnable()) break;
#ifdef RP2350
		RpReleaseReset(dev < 4 ? RESETS_RESET_TIMER0_BITS : RESETS_RESET_TIMER1_BITS);
#else
		RpReleaseReset(RESETS_RESET_TIMER_BITS);
#endif
		RpDisarm(dev);
		a.Running = true;
		a.OneShot = {handler, ctx, handle};
		*handle = dev + 1;
		a.Deadline = (uint32_t)RpTime(dev) + us;
		RpEnableIrq(dev, priority);
		RpArm(dev);
		return;
	}
}

void RpAlarmCancel(int handle)
{
	if (handle <= 0 || handle > TimerGetLowFreqDevCount()) return;
	RpAlarm &a = s_Alarm[handle - 1];

	if (!a.Owner && a.Running)
	{
		RpDisarm(handle - 1);
		*a.OneShot.Handle = 0;
		a = {};
		SystemLowFreqClockDisable();
	}
}

extern "C" void RpTimerIrq(void)
{
	unsigned dev = RpCurrentIrq();
	RpAlarm &a = s_Alarm[dev];
	TimerTrig_t trig;
	uint32_t state = DisableInterrupt();
	TimerDev_t *owner = a.Owner;
	int32_t late;

	if (!(RP_REG(RpTimerBase(dev), TIMER_INTS_OFFSET) & (1U << (dev % 4U))))
	{
		EnableInterrupt(state);
		return;
	}
	if (!owner && a.Running)
	{
		auto shot = a.OneShot;

		RpAlarmCancel(dev + 1);
		EnableInterrupt(state);
		shot.Handler(shot.Ctx);
		return;
	}
	RpDisarm(dev);
	if (!owner || !a.Period)
	{
		EnableInterrupt(state);
		return;
	}
	trig = a.Trigger;
	if (trig.Type == TIMER_TRIG_TYPE_CONTINUOUS)
	{
		late = (int32_t)((uint32_t)RpTime(dev) - a.Deadline);
		a.Deadline += a.Period;
		if (late >= (int32_t)a.Period)
		{
			a.Deadline += ((uint32_t)late / a.Period) * a.Period;
		}
		RpArm(dev);
	}
	else
	{
		a.Period = 0;
	}
	EnableInterrupt(state);
	if (trig.Handler)
	{
		trig.Handler(owner, 0, trig.pContext);
	}
	if (a.Owner == owner && owner->EvtHandler)
	{
		owner->EvtHandler(owner, TIMER_EVT_TRIGGER(0));
	}
}

#ifndef __riscv
static bool RpSysTickOff(TimerDev_t *t)
{
	if (s_SysTick != t || !SysTickTimerPowerOff(t))
	{
		return false;
	}
	s_SysTick = nullptr;
	return true;
}

int TimerGetLowFreqDevCount(void) { return RP_TIMER_COUNT; }
int TimerGetHighFreqDevCount(void) { return 1; }
int TimerGetHighFreqDevNo(void) { return RP_TIMER_COUNT; }

#else
int TimerGetLowFreqDevCount(void) { return 4; }
int TimerGetHighFreqDevCount(void) { return 4; }
int TimerGetHighFreqDevNo(void) { return 4; }
#endif

bool TimerInit(TimerDev_t *t, const TimerCfg_t *cfg)
{
	int dev;
	uint32_t state;
	bool ok;
	if (!t || !cfg || cfg->DevNo < 0 || cfg->DevNo >= TimerGetLowFreqDevCount() + TimerGetHighFreqDevCount() || cfg->bTickInt)
	{
		return false;
	}
	dev = cfg->DevNo;
	state = DisableInterrupt();
	if (dev < RP_TIMER_COUNT && (s_Alarm[dev].Owner || s_Alarm[dev].Running) && s_Alarm[dev].Owner != t)
	{
		EnableInterrupt(state);
		return false;
	}
	for (int i = 0; i < RP_TIMER_COUNT; i++)
	{
		if (s_Alarm[i].Owner == t && s_Alarm[i].Running)
		{
			EnableInterrupt(state);
			return false;
		}
	}
#ifndef __riscv
	if ((dev == RP_TIMER_COUNT && s_SysTick && s_SysTick != t) ||
		(s_SysTick == t && SysTickTimerEnabled()))
	{
		EnableInterrupt(state);
		return false;
	}
#endif
	for (int i = 0; i < RP_TIMER_COUNT; i++)
	{
		if (s_Alarm[i].Owner == t)
		{
			RpPowerOff(t);
		}
	}
#ifndef __riscv
	if (s_SysTick == t)
	{
		RpSysTickOff(t);
	}
	if (dev == RP_TIMER_COUNT)
	{
		ok = SysTickTimerInit(t, cfg);
		if (ok)
		{
			s_SysTick = t;
			t->DevNo = dev;
			t->PowerOff = RpSysTickOff;
			t->Enable = SysTickTimerResume;
		}
	}
	else
#endif
	{
#ifdef RP2350
		RpReleaseReset(dev < 4 ? RESETS_RESET_TIMER0_BITS : RESETS_RESET_TIMER1_BITS);
#else
		RpReleaseReset(RESETS_RESET_TIMER_BITS);
#endif
		t->Rollover = 0;
		t->LastCount = 0;
		t->GetTaskEndpoint = nullptr;
		t->ExecuteTask = nullptr;
		t->DevNo = dev;
		t->Freq = 1000000U;
#ifdef __riscv
		if (dev >= 4) t->Freq = 4000000U;
#endif
		t->nsPeriod = 1000000000U / t->Freq;
		t->EvtHandler = cfg->EvtHandler;
		t->Disable = RpDisable;
		t->Enable = RpEnable;
		t->PowerOff = RpPowerOff;
		t->Reset = RpReset;
		t->GetTickCount = RpCount;
		t->SetFrequency = RpFreq;
		t->GetMaxTrigger = RpMax;
		t->FindAvailTrigger = RpAvail;
		t->DisableTrigger = RpDisableTrigger;
		t->EnableTrigger = RpTrigger;
		s_Alarm[dev].Owner = t;
		RpDisarm(dev);
		RpEnableIrq(dev, cfg->IntPrio);
		ok = RpEnable(t);
	}
	if (ok)
	{
#if defined(RP2040) || defined(RP2350)
		t->nsSetup = s_TimerSetupNs[dev];
#else
		t->nsSetup = 0;
#endif
	}
	EnableInterrupt(state);
	return ok;
}

// No external trigger on the timers and SysTick
bool TimerEnableExtTrigger(TimerDev_t *, int, TIMER_EXTTRIG_SENSE) { return false; }
void TimerDisableExtTrigger(TimerDev_t *) {}
