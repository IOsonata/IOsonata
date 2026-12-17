/**-------------------------------------------------------------------------
@file	wifi_timer_esp32c6.cpp

@brief	ESP32-C6 Wi-Fi software timers on the IOsonata Timer interface.

@author	Hoang Nguyen Hoan
@date	Dec. 17, 2026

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

#include "coredev/interrupt.h"
#include "coredev/timer.h"
#include "net/wifi.h"
#include "wifi_osi_esp32c6.h"

// ESP-IDF v5.5.1 ETSTimer layout. As in ets_timer_legacy.c, Expire holds
// the initialized marker and Arg holds the private timer, not the callback
// argument. Repeated setfn retains the first callback until done.
typedef struct {
	void *pNext;
	uint32_t Expire;
	uint32_t Period;
	void (*Function)(void *);
	void *pArg;
} WifiEtsTimer_t;

typedef struct WifiTimer {
	WifiEtsTimer_t *pOwner;
	struct WifiTimer *pNext;
	uint64_t Deadline;
	uint64_t Period;
	void (*Handler)(void *);
	void *pArg;
} WifiTimer_t;

#define WIFI_TIMER_INITIALIZED 0x12121212UL
#define WIFI_TIMER_MIN_PERIOD_US 50ULL
#define WIFI_TIMER_DISPATCH_MAX 32

static TimerDev_t s_Clock;
static WifiTimer_t s_Timers[ESP32_WIFI_TIMER_COUNT];
static WifiTimer_t *s_pFirst;
static volatile bool s_Ready;
static volatile bool s_Pending;
static volatile bool s_Queued;
static bool s_Processing;
static int32_t s_Error;
static bool (*s_IsFromIsr)(void);

static void Run(uint32_t, void *);

static_assert(sizeof(WifiEtsTimer_t) == 20, "C6 ETSTimer ABI");
static_assert(offsetof(Esp32WifiOsi_t, _timer_arm) == 224, "C6 timer ABI");
static_assert(offsetof(Esp32WifiOsi_t, _esp_timer_get_time) == 264, "C6 clock ABI");

static void Fault(int32_t Error)
{
	if (!s_Error)
	{
		s_Error = Error;
	}
}

static int64_t Time(void)
{
	return s_Ready ? TimerTickToTime(&s_Clock, TimerGetTickCount(&s_Clock), 1000000) : 0;
}

static WifiTimer_t *Find(void *pTimer)
{
	WifiEtsTimer_t *ets = (WifiEtsTimer_t *)pTimer;
	uintptr_t first = (uintptr_t)s_Timers;
	uintptr_t address;
	WifiTimer_t *timer;

	if (!s_Ready || !ets || ets->Expire != WIFI_TIMER_INITIALIZED)
	{
		return nullptr;
	}
	address = (uintptr_t)ets->pArg;
	if (address < first || address >= first + sizeof(s_Timers) ||
		(address - first) % sizeof(WifiTimer_t))
	{
		return nullptr;
	}
	timer = (WifiTimer_t *)ets->pArg;
	return timer->pOwner == ets ? timer : nullptr;
}

// The archive's arm/disarm callbacks may run in MAC interrupt context.
// Their 64-bit deadlines and active-list links are shared with the foreground
// dispatcher. Call these two list helpers with the previous MIE saved and
// interrupts disabled. No radio callback or hardware programming runs here.
static void Remove(WifiTimer_t *pTimer)
{
	WifiTimer_t **link = &s_pFirst;

	while (*link && *link != pTimer)
	{
		link = &(*link)->pNext;
	}
	if (*link)
	{
		*link = pTimer->pNext;
	}
	pTimer->pNext = nullptr;
}

static void Insert(WifiTimer_t *pTimer)
{
	WifiTimer_t **link = &s_pFirst;

	// Equal deadlines retain insertion order, as in esp_timer.c.
	while (*link && (*link)->Deadline <= pTimer->Deadline)
	{
		link = &(*link)->pNext;
	}
	pTimer->pNext = *link;
	*link = pTimer;
}

void Esp32WifiTimerCheckStatus(void)
{
	uintptr_t state;
	bool request = false;

	if (!s_Ready || !s_Pending || s_Queued)
	{
		return;
	}
	// IRQ and foreground producers reserve one deferred dispatch together.
	state = DisableInterrupt();
	if (s_Pending && !s_Queued)
	{
		s_Queued = true;
		request = true;
	}
	EnableInterrupt(state);
	if (request && !WifiEvtQue(0, nullptr, Run))
	{
		// Pending remains set. WifiCheckStatus retries after the queue drains.
		s_Queued = false;
	}
}

static void Expired(TimerDev_t *, int, void *)
{
	s_Pending = true;
	Esp32WifiTimerCheckStatus();
}

static void SetFunction(void *pTimer, void *pFunction, void *pArg)
{
	WifiEtsTimer_t *ets = (WifiEtsTimer_t *)pTimer;
	WifiTimer_t *timer;
	uint32_t i;

	if (!s_Ready || !ets || !pFunction || s_IsFromIsr())
	{
		Fault(-2);
		return;
	}
	// Only the foreground owner creates/deletes timer records. A new timer
	// is not exposed to radio producers until setfn returns.
	timer = Find(ets);
	if (!timer)
	{
		for (i = 0; i < ESP32_WIFI_TIMER_COUNT; i++)
		{
			if (!s_Timers[i].pOwner)
			{
				timer = &s_Timers[i];
				*timer = { ets, nullptr, 0, 0, (void (*)(void *))pFunction, pArg };
				*ets = { nullptr, WIFI_TIMER_INITIALIZED, 0, nullptr, timer };
				break;
			}
		}
		if (!timer)
		{
			Fault(-3);
		}
	}
}

static void Arm(void *pTimer, uint64_t Microseconds, bool Repeat)
{
	WifiTimer_t *timer;
	WifiTimer_t *first;
	uintptr_t state;
	uint64_t now = Time();
	uint64_t deadline;

	// Match the pinned esp_timer implementation's periodic minimum, including
	// a zero request. Single-shot zero expires on the next foreground dispatch.
	if (Repeat && Microseconds < WIFI_TIMER_MIN_PERIOD_US)
	{
		Microseconds = WIFI_TIMER_MIN_PERIOD_US;
	}
	state = DisableInterrupt();
	timer = Find(pTimer);
	if (timer)
	{
		first = s_pFirst;
		deadline = first ? first->Deadline : 0;
		Remove(timer);
		timer->Deadline = now + Microseconds;
		timer->Period = Repeat ? Microseconds : 0;
		Insert(timer);
		if (s_pFirst != first || s_pFirst->Deadline != deadline)
		{
			s_Pending = true;
		}
	}
	else
	{
		Fault(-2);
	}
	EnableInterrupt(state);
	Esp32WifiTimerCheckStatus();
}

static void ArmMilliseconds(void *pTimer, uint32_t Milliseconds, bool Repeat)
{
	Arm(pTimer, (uint64_t)Milliseconds * 1000, Repeat);
}

static void ArmMicroseconds(void *pTimer, uint32_t Microseconds, bool Repeat)
{
	Arm(pTimer, Microseconds, Repeat);
}

static void Disarm(void *pTimer)
{
	WifiTimer_t *timer;
	uintptr_t state;

	state = DisableInterrupt();
	timer = Find(pTimer);
	if (timer)
	{
		if (timer == s_pFirst)
		{
			s_Pending = true;
		}
		Remove(timer);
	}
	EnableInterrupt(state);
	Esp32WifiTimerCheckStatus();
}

static void Done(void *pTimer)
{
	WifiTimer_t *timer;
	uintptr_t state;

	if (!s_Ready || s_IsFromIsr())
	{
		Fault(-2);
		return;
	}
	state = DisableInterrupt();
	timer = Find(pTimer);
	if (timer)
	{
		if (timer == s_pFirst)
		{
			s_Pending = true;
		}
		Remove(timer);
		timer->pOwner->Expire = 0;
		timer->pOwner->pArg = nullptr;
		*timer = {};
	}
	EnableInterrupt(state);
	Esp32WifiTimerCheckStatus();
}

void Esp32WifiTimerProcess(void)
{
	WifiTimer_t *timer;
	uintptr_t state;
	uint64_t now;
	uint64_t deadline = 0;
	bool alarm = false;
	void (*handler)(void *);
	void *arg;
	uint32_t count;

	if (!s_Ready || !s_Pending || s_Processing)
	{
		return;
	}
	s_Processing = true;
	// Work is recorded in the active list. Consume the notification before
	// reading that list; any subsequent IRQ leaves another notification set.
	s_Pending = false;
	TimerDisableTrigger(&s_Clock, 0);
	for (count = 0; count < WIFI_TIMER_DISPATCH_MAX; count++)
	{
		now = Time();
		state = DisableInterrupt();
		timer = s_pFirst;
		if (!timer || timer->Deadline > now)
		{
			EnableInterrupt(state);
			break;
		}
		Remove(timer);
		if (timer->Period)
		{
			// The legacy API does not skip overdue periods. Catch up in bounded
			// foreground batches, retaining phase instead of using now + period.
			timer->Deadline += timer->Period;
			Insert(timer);
		}
		handler = timer->Handler;
		arg = timer->pArg;
		EnableInterrupt(state);
		handler(arg);
	}
	state = DisableInterrupt();
	if (s_pFirst)
	{
		deadline = s_pFirst->Deadline;
		alarm = true;
	}
	EnableInterrupt(state);
	if (alarm)
	{
		now = Time();
		if (deadline <= now)
		{
			s_Pending = true;
		}
		else if (!nsTimerEnableTrigger(&s_Clock, 0, (deadline - now) * 1000,
			TIMER_TRIG_TYPE_SINGLE, Expired, nullptr))
		{
			Fault(-4);
		}
	}
	// An interrupt may have changed the list while the alarm was programmed.
	// Its pending request is retained and will replace this alarm in foreground.
	s_Processing = false;
	Esp32WifiTimerCheckStatus();
}

static void Run(uint32_t, void *)
{
	Esp32WifiTimerProcess();
	s_Queued = false;
	Esp32WifiTimerCheckStatus();
}

bool Esp32WifiTimerInit(Esp32WifiOsi_t *pOsi, const TimerCfg_t *pCfg)
{
	if (!pOsi || !pCfg || !pOsi->_is_from_isr || s_Ready ||
		pOsi->_is_from_isr() || pCfg->EvtHandler || pCfg->bTickInt)
	{
		return false;
	}
	if (!TimerInit(&s_Clock, pCfg))
	{
		return false;
	}
	s_IsFromIsr = pOsi->_is_from_isr;
	s_Error = 0;
	s_Ready = true;
	pOsi->_timer_arm = ArmMilliseconds;
	pOsi->_timer_arm_us = ArmMicroseconds;
	pOsi->_timer_disarm = Disarm;
	pOsi->_timer_done = Done;
	pOsi->_timer_setfn = SetFunction;
	pOsi->_esp_timer_get_time = Time;
	return true;
}

bool Esp32WifiTimerShutdown(void)
{
	uint32_t i;

	// The station has stopped the radio before releasing its clock and timers.
	if (!s_Ready || s_Processing || s_IsFromIsr())
	{
		return false;
	}
	if (!TimerPowerOff(&s_Clock))
	{
		return false;
	}
	s_Ready = false;
	s_Pending = false;
	s_pFirst = nullptr;
	for (i = 0; i < ESP32_WIFI_TIMER_COUNT; i++)
	{
		s_Timers[i] = {};
	}
	// A queued Run contains no timer pointers. Retain its reservation until
	// the owner consumes it, even when the station is initialized again.
	return true;
}

int32_t Esp32WifiTimerStatus(void)
{
	return s_Ready ? s_Error : -1;
}
