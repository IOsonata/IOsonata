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
	TimerTrig_t Trigger;
};

// Each UART can have one outstanding stop-bit check on the 1 MHz counter.
struct RpUartAlarm {
	void (*Handler)(void *);
	void *Ctx;
	uint32_t Deadline;
	bool Forced;  // INTF was set for a late UART compare.
};

static const unsigned s_FirstUartAlarm = 2;
static RpUartAlarm s_UartAlarm[2];
static RpAlarm s_Alarm[RP_TIMER_COUNT];
#ifndef __riscv
static TimerDev_t *s_SysTick;
#endif
#ifdef RP2040
// Measured on Pico at 125 MHz, indexed by virtual timer number (alarms, then SysTick).
static const uint32_t s_TimerSetupNs[] = {86984, 30440, 30328, 29296, 123000};
#elif defined(RP2350) && defined(__riscv)
// Pico 2 Hazard3 at 150 MHz, in DevNo order (TIMER0 alarms, then TIMER1).
static const uint32_t s_TimerSetupNs[RP_TIMER_COUNT] = {
	30750, 16750, 16500, 16250,
	16750, 16000, 16000, 16000
};
#elif defined(RP2350)
// Pico 2 Cortex-M33 at 150 MHz: TIMER0 alarms, TIMER1 alarms, SysTick.
static const uint32_t s_TimerSetupNs[RP_TIMER_COUNT + 1] = {
	24560, 17273, 15739, 15174,
	14366, 15287, 14807, 14460,
	37000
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
	uint32_t now;
	uint32_t deadline = a.Deadline;
	bool active = a.Running && a.Period;
	RpUartAlarm *uart = nullptr;
	bool uartFirst = false;

	if (dev >= s_FirstUartAlarm && dev < s_FirstUartAlarm + 2)
	{
		uart = &s_UartAlarm[dev - s_FirstUartAlarm];
		if (uart->Handler)
		{
			now = RP_REG(base, TIMER_TIMERAWL_OFFSET);
			uartFirst = !active || (int32_t)(uart->Deadline - now) < (int32_t)(deadline - now);
		}
		if (uartFirst)
		{
			deadline = uart->Deadline;
		}
		uart->Forced = false;
	}
	if (!active && !uartFirst)
	{
		return;
	}
	RP_SET(base, TIMER_INTE_OFFSET) = mask;
	RP_REG(base, TIMER_ALARM0_OFFSET + 4 * (dev % 4)) = deadline;
	if ((int32_t)(RP_REG(base, TIMER_TIMERAWL_OFFSET) - deadline) >= 0)
	{
		if (uartFirst)
		{
			uart->Forced = true;
		}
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
		RpArm(t->DevNo);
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
		RpArm(t->DevNo);
		EnableInterrupt(state);
	}
}

static uint64_t RpTrigger(TimerDev_t *t, int trigger, uint64_t ns, TIMER_TRIG_TYPE type,
	TimerTrigEvtHandler_t cb, void *ctx)
{
	RpAlarm &a = s_Alarm[t->DevNo];
	uint64_t ticks;
	uint32_t state;
	if (a.Owner != t || trigger || !ns || (type != TIMER_TRIG_TYPE_SINGLE && type != TIMER_TRIG_TYPE_CONTINUOUS))
	{
		return 0;
	}
#ifdef __riscv
	ticks = ns / t->nsPeriod + (ns % t->nsPeriod >= t->nsPeriod / 2U);
#else
	ticks = ns / 1000U + (ns % 1000U >= 500U);
#endif
	state = DisableInterrupt();
	RpDisarm(t->DevNo);
	a.Period = ticks < 1 ? 1 : ticks > INT32_MAX ? INT32_MAX : (uint32_t)ticks;
	ns = (uint64_t)a.Period * t->nsPeriod;
	a.Trigger = {type, ns, cb, ctx};
	if (a.Running)
	{
		a.Deadline = (uint32_t)RpTime(t->DevNo) + a.Period;
	}
	RpArm(t->DevNo);
	EnableInterrupt(state);
	return ns;
}

bool RpAlarmClockEnable(void)
{
	if (!SystemLowFreqClockEnable())
	{
		return false;
	}
#ifdef RP2350
	RpReleaseReset(RESETS_RESET_TIMER0_BITS);
#else
	RpReleaseReset(RESETS_RESET_TIMER_BITS);
#endif
	return true;
}

void RpAlarmAfterUs(unsigned uart, int priority, uint32_t us, void (*handler)(void *), void *ctx)
{
	unsigned dev = s_FirstUartAlarm + uart;
	RpUartAlarm &shot = s_UartAlarm[uart];
	uintptr_t base = RpTimerBase(dev);

	if (shot.Handler)
	{
		return;
	}
	shot.Handler = handler;
	shot.Ctx = ctx;
	shot.Deadline = RP_REG(base, TIMER_TIMERAWL_OFFSET) + us;
	if (!s_Alarm[dev].Owner)
	{
		RpEnableIrq(dev, priority);
	}
	// A pending application interrupt will program the next compare on exit.
	if (!(RP_REG(base, TIMER_INTS_OFFSET) & (1U << dev)))
	{
		RpArm(dev);
	}
}

void RpAlarmCancel(unsigned uart)
{
	unsigned dev = s_FirstUartAlarm + uart;
	uintptr_t base = RpTimerBase(dev);
	RpUartAlarm &shot = s_UartAlarm[uart];

	if (shot.Handler)
	{
		shot.Handler = nullptr;
		if (s_Alarm[dev].Owner && (RP_REG(base, TIMER_INTS_OFFSET) & (1U << dev)))
		{
			// Leave a pending application event for its handler.
			return;
		}
		RpDisarm(dev);
		RpArm(dev);
	}
}

extern "C" void RpTimerIrq(void)
{
	unsigned dev = RpCurrentIrq();
	RpAlarm &a = s_Alarm[dev];
	uintptr_t base = RpTimerBase(dev);
	uint32_t mask = 1U << (dev % 4U);
	uint32_t state = DisableInterrupt();
	TimerDev_t *owner = a.Owner;
	TimerTrig_t trig = {};
	void (*handler)(void *) = nullptr;
	void *ctx = nullptr;
	bool forced;
	bool trigger;
	uint32_t now;
	int32_t late;

	if (!(RP_REG(base, TIMER_INTS_OFFSET) & mask))
	{
		EnableInterrupt(state);
		return;
	}
	now = RP_REG(base, TIMER_TIMERAWL_OFFSET);
	forced = (RP_REG(base, TIMER_INTF_OFFSET) & mask) != 0;
	if (dev >= s_FirstUartAlarm && dev < s_FirstUartAlarm + 2)
	{
		RpUartAlarm &shot = s_UartAlarm[dev - s_FirstUartAlarm];

		forced = forced && !shot.Forced;
		if (shot.Handler && (int32_t)(now - shot.Deadline) >= 0)
		{
			handler = shot.Handler;
			ctx = shot.Ctx;
			shot.Handler = nullptr;
		}
	}
	late = (int32_t)(now - a.Deadline);
	trigger = owner && a.Period && (forced || (a.Running && late >= 0));
	RpDisarm(dev);
	if (trigger)
	{
		trig = a.Trigger;
		if (trig.Type == TIMER_TRIG_TYPE_CONTINUOUS)
		{
			a.Deadline += a.Period;
			if (late >= (int32_t)a.Period)
			{
				a.Deadline += ((uint32_t)late / a.Period) * a.Period;
			}
		}
		else
		{
			a.Period = 0;
		}
	}
	RpArm(dev);
	EnableInterrupt(state);
	if (trigger && trig.Handler)
	{
		trig.Handler(owner, 0, trig.pContext);
	}
	if (trigger && a.Owner == owner && owner->EvtHandler)
	{
		owner->EvtHandler(owner, TIMER_EVT_TRIGGER(0));
	}
	if (handler)
	{
		handler(ctx);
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
		RpArm(dev);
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
