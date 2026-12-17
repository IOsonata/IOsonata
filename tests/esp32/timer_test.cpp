/**-------------------------------------------------------------------------
@file timer_test.cpp
@brief Exercise the production Timer Group driver and IRQ routing with host MMIO.
@license MIT License
Copyright (c) 2026 I-SYST inc. All rights reserved.
----------------------------------------------------------------------------*/
#include <cassert>
#include <cstdint>
#include <map>
#include <sys/mman.h>
#include "esp32xx.h"
#include "coredev/timer.h"

struct TimerCallbackData {
	TimerDev_t *pNext;
	const TimerCfg_t *pCfg;
};

static void (*s_InterruptProbe)(void);
static void (*s_BeforeMaskProbe)(void);
static TimerDev_t *s_InitializingTimer;
static const TimerCfg_t *s_InitializingCfg;
static TimerDev_t *s_InterruptedTimer;
static TimerCallbackData s_InterruptedCallback;

#define __INTERRUPT_H__
static uintptr_t s_Masked;
static unsigned s_HfRequests;
static bool s_HfAvailable = true;
#if defined(ESP32C2)
static void TimerWait(void);
#endif
#if defined(ESP32C2)
McuOsc_t g_McuOsc = {
	.CoreOsc = { .Type = OSC_TYPE_XTAL, .Freq = 40000000U },
};
#endif
bool SystemHighFreqClockEnable(void)
{
	if (!s_HfAvailable)
	{
		return false;
	}
	s_HfRequests++;
	return true;
}
void SystemHighFreqClockDisable(void)
{
	assert(s_HfRequests > 0);
	s_HfRequests--;
}
#if defined(ESP32C3)
static uint32_t s_ApbClock = 80000000UL;

uint32_t SystemPeriphClockGet(int Idx)
{
	return Idx == 0 ? s_ApbClock : 0U;
}
#endif
static uintptr_t DisableInterrupt()
{
	uintptr_t previous;
	void (*probe)(void);

	previous = s_Masked;
	probe = s_BeforeMaskProbe;
	if (previous == 0 && probe != nullptr)
	{
		// Deliver a pending IRQ just before the caller masks interrupts.
		s_BeforeMaskProbe = nullptr;
		s_Masked = 1;
		probe();
	}
	s_Masked = 1;
	return previous;
}
static void EnableInterrupt(uintptr_t Previous)
{
	s_Masked = Previous;
}

static std::map<uintptr_t, uint32_t> s_Regs;
static bool s_Started;
struct Register {
	uintptr_t Address;
	operator uint32_t() const
	{
		return s_Regs[Address];
	}
	void operator=(uint32_t Value)
	{
		uintptr_t base;
		unsigned offset;

		assert(Address >= 0x1000);
		s_Regs[Address] = Value;
		base = Address & ~uintptr_t(0xFFF);
		offset = Address - base;
#if defined(ESP32C2)
		if (base == ESP32_SYSTIMER_BASE)
		{
			if (offset == 0x08)
			{
				s_Regs[Address] |= 1U << 29;
			}
			if (offset == 0x60)
			{
				s_Regs[base + 0x48] = s_Regs[base + 0x14];
				s_Regs[base + 0x4C] = s_Regs[base + 0x18];
			}
			if (offset == 0x6C)
			{
				s_Regs[base + 0x68] &= ~Value;
				s_Regs[base + 0x70] &= ~Value;
			}
			return;
		}
#endif
		if (base != ESP32_TIMG0_BASE
#ifdef ESP32_TIMG1_BASE
			&& base != ESP32_TIMG1_BASE
#endif
		)
		{
			return;
		}
		if (offset == 0x0C)
		{
			s_Regs[Address] = 0;
		}
		if (offset == 0x20)
		{
			s_Regs[base + 4] = s_Regs[base + 0x18];
			s_Regs[base + 8] = s_Regs[base + 0x1C];
		}
		if (offset == 0x7C)
		{
			s_Regs[base + 0x78] &= ~Value;
		}
		if (offset == 0 && (Value & (1U << 31)))
		{
			s_Started = true;
		}
	}
	void operator|=(uint64_t Value)
	{
		*this = uint32_t(*this) | Value;
	}
	void operator&=(uint64_t Value)
	{
		*this = uint32_t(*this) & Value;
	}
};
#define ESP32_REG32(addr) Register{uintptr_t(addr)}
#include "../../RISCV/Espressif/src/timer_esp32.cpp"
#define Esp32EnableSourceIrq Esp32EnableSourceIrqHardware
#include "../../RISCV/Espressif/src/interrupt_esp32.c"
#undef Esp32EnableSourceIrq

bool Esp32EnableSourceIrq(uint32_t Source, uint32_t CpuInt,
	uint32_t Priority, Esp32IrqHandler Handler)
{
	bool success;
	void (*probe)(void);
	uintptr_t state;

	success = Esp32EnableSourceIrqHardware(Source, CpuInt, Priority, Handler);
	probe = s_InterruptProbe;
	if (success && probe != nullptr)
	{
		// The production helper enables MIE before returning to TimerInit.
		s_InterruptProbe = nullptr;
		state = s_Masked;
		s_Masked = 1;
		probe();
		s_Masked = state;
	}
	return success;
}
#if defined(ESP32C2) || defined(ESP32C5) || defined(ESP32C61)
#include "../../RISCV/Espressif/src/Vectors_esp32.c"
#else
static Esp32IrqHandler s_HostHandlers[32];
void Esp32C3SetCpuIrqHandler(uint32_t Cpu, Esp32IrqHandler Handler)
{
	assert(s_Masked);
	s_HostHandlers[Cpu] = Handler;
}
void Esp32C3ClearCpuIrqHandler(uint32_t Cpu)
{
	s_HostHandlers[Cpu] = nullptr;
}
void Esp32C3SetSourceIrqHandler(uint32_t Source, Esp32IrqHandler Handler)
{
	(void)Source;
	(void)Handler;
}
void Esp32C3ClearSourceIrqHandler(uint32_t Source)
{
	(void)Source;
}
void Esp32C3IntMtxDispatch(void) {}
#endif

#if defined(ESP32C2)
bool SystemLowFreqClockEnable(void) { return false; }
void SystemLowFreqClockDisable(void) {}
uint32_t SystemHighFreqClockStartTime(void) { return 0; }
uint32_t SystemLowFreqClockStartTime(void) { return 0; }
#define IRQ_PRIO_LOW 1
#define __IDELAY_H__
#define __WFI TimerWait
#include "../../src/sdelay.cpp"
#include "../../src/coredev/timer.cpp"
#endif

static unsigned s_Events;
static unsigned s_Triggers;
static bool s_ExpectTrigger;
static void Event(TimerDev_t *pDev, uint32_t Events)
{
	assert(pDev != nullptr);
	assert(Events == TIMER_EVT_TRIGGER(0));
	if (s_ExpectTrigger)
	{
		assert(s_Triggers == s_Events);
	}
	s_Events++;
}
static void Trigger(TimerDev_t *pDev, int TriggerNo, void *pContext)
{
	assert(pDev != nullptr && TriggerNo == 0 && pContext == &s_Triggers);
	s_Triggers++;
}
static void SetCount(unsigned DevNo, uint64_t Count)
{
	s_Regs[s_TimerBases[DevNo] + 4] = uint32_t(Count);
	s_Regs[s_TimerBases[DevNo] + 8] = uint32_t(Count >> 32);
}

static void ProbeInitializingTimer(void)
{
	TimerDev_t other = {};

	assert(!TimerInit(&other, s_InitializingCfg));
	assert(!TimerInit(s_InitializingTimer, s_InitializingCfg));
	assert(!TimerPowerOff(s_InitializingTimer));
	assert(!TimerEnable(s_InitializingTimer));
	TimerDisable(s_InitializingTimer);
	TimerReset(s_InitializingTimer);
	assert(TimerGetTickCount(s_InitializingTimer) == 0);
	assert(TimerSetFrequency(s_InitializingTimer, 2000000) == 0);
	TimerDisableTrigger(s_InitializingTimer, 0);
	assert(nsTimerEnableTrigger(s_InitializingTimer, 0, 1000000,
		TIMER_TRIG_TYPE_SINGLE, nullptr, nullptr) == 0);
	assert(s_HfRequests == 1);
}

static void TestInitOwnership(int DevNo)
{
	TimerDev_t timer = {};
	TimerCfg_t cfg = {};

	cfg.DevNo = DevNo;
	cfg.Freq = 1000000;
	// A refused IRQ route must release the timer reservation and HF clock.
	ESP32_INTMTX_SOURCE_MAP_REG(0) = ESP32_TIMER_CPUINT + DevNo + ESP32_INTMTX_CPU_OFFSET;
	assert(!TimerInit(&timer, &cfg));
	assert(!TimerPowerOff(&timer) && s_HfRequests == 0);
	assert(ESP32_INTMTX_SOURCE_MAP_REG(0) == ESP32_TIMER_CPUINT + DevNo + ESP32_INTMTX_CPU_OFFSET);
	ESP32_INTMTX_SOURCE_MAP_REG(0) = ESP32_INTMTX_DISABLED_MAP;
	assert(TimerInit(&timer, &cfg));
	assert(TimerPowerOff(&timer));
	s_InitializingTimer = &timer;
	s_InitializingCfg = &cfg;
	s_InterruptProbe = ProbeInitializingTimer;
	assert(TimerInit(&timer, &cfg));
	assert(s_InterruptProbe == nullptr && s_HfRequests == 1);
	assert(TimerGetTickCount(&timer) == 0);
	assert(TimerEnable(&timer));
	assert(TimerPowerOff(&timer));
	assert(s_HfRequests == 0);
	s_InitializingTimer = nullptr;
	s_InitializingCfg = nullptr;
}

static void PowerOffFromTrigger(TimerDev_t *pTimer, int TrigNo, void *pContext)
{
	TimerCallbackData *pData = static_cast<TimerCallbackData *>(pContext);

	assert(TrigNo == 0);
	assert(TimerPowerOff(pTimer));
	if (pData->pNext != nullptr)
	{
		assert(TimerInit(pData->pNext, pData->pCfg));
	}
}

static void TestTriggerPowerOff(void)
{
	TimerDev_t timer = {};
	TimerDev_t other = {};
	TimerCfg_t cfg = {};
	TimerCallbackData data = {};
	unsigned events;
	uintptr_t state;
	int dev;
	int reopen;
	int type;

	cfg.Freq = 1000000;
	cfg.EvtHandler = Event;
	data.pCfg = &cfg;
	for (dev = 0; dev < ESP32_TIMG_COUNT; dev++)
	{
		cfg.DevNo = dev;
		for (type = TIMER_TRIG_TYPE_SINGLE; type <= TIMER_TRIG_TYPE_CONTINUOUS; type++)
		{
			for (reopen = 0; reopen < 3; reopen++)
			{
				data.pNext = reopen == 0 ? nullptr : reopen == 1 ? &timer : &other;
				assert(TimerInit(&timer, &cfg));
				events = s_Events;
				assert(nsTimerEnableTrigger(&timer, 0, 1000000, static_cast<TIMER_TRIG_TYPE>(type),
					PowerOffFromTrigger, &data) == 1000000);
				SetCount(dev, 1000);
				state = DisableInterrupt();
				s_TimerHandlers[dev]();
				EnableInterrupt(state);
				assert(s_Events == events);
				if (data.pNext != nullptr)
				{
					assert(s_HfRequests == 1);
					assert(TimerGetTickCount(data.pNext) == 0);
					assert(nsTimerEnableTrigger(data.pNext, 0, 1000000,
						TIMER_TRIG_TYPE_SINGLE, nullptr, nullptr) == 1000000);
					SetCount(dev, 1000);
					s_TimerHandlers[dev]();
					assert(s_Events == events + 1);
					assert(TimerPowerOff(data.pNext));
				}
				s_TimerHandlers[dev]();
				assert(s_HfRequests == 0);
			}
		}
	}
}

static void PowerOffBeforeMask(void)
{
	assert(TimerPowerOff(s_InterruptedTimer));
	if (s_InterruptedCallback.pNext != nullptr)
	{
		assert(TimerInit(s_InterruptedCallback.pNext, s_InterruptedCallback.pCfg));
		SetCount(s_InterruptedCallback.pCfg->DevNo, 123);
		assert(nsTimerEnableTrigger(s_InterruptedCallback.pNext, 0, 1000000,
			TIMER_TRIG_TYPE_SINGLE, nullptr, nullptr) == 1000000);
	}
}

static void TestInterruptedOperations(void)
{
	TimerDev_t timer = {};
	TimerDev_t other = {};
	TimerCfg_t cfg = {};
	int dev;
	int reopen;
	int operation;

	cfg.Freq = 1000000;
	s_InterruptedTimer = &timer;
	s_InterruptedCallback.pCfg = &cfg;
	for (dev = 0; dev < ESP32_TIMG_COUNT; dev++)
	{
		cfg.DevNo = dev;
		for (reopen = 0; reopen < 2; reopen++)
		{
			s_InterruptedCallback.pNext = reopen != 0 ? &other : nullptr;
			for (operation = 0; operation < 7; operation++)
			{
				assert(TimerInit(&timer, &cfg));
				s_BeforeMaskProbe = PowerOffBeforeMask;
				switch (operation)
				{
					case 0:
						assert(TimerGetTickCount(&timer) == 0);
						break;
					case 1:
						TimerReset(&timer);
						break;
					case 2:
						TimerDisable(&timer);
						break;
					case 3:
						assert(!TimerEnable(&timer));
						break;
					case 4:
						assert(TimerSetFrequency(&timer, 2000000) == 0);
						break;
					case 5:
						TimerDisableTrigger(&timer, 0);
						break;
					case 6:
						assert(nsTimerEnableTrigger(&timer, 0, 2000000,
							TIMER_TRIG_TYPE_SINGLE, nullptr, nullptr) == 0);
						break;
				}
				assert(s_BeforeMaskProbe == nullptr && s_Masked == 0);
				if (reopen != 0)
				{
					assert(s_HfRequests == 1);
					assert(TimerGetTickCount(&other) == 123 && other.Freq == 1000000);
					assert(other.FindAvailTrigger(&other) == -1);
					assert(TimerPowerOff(&other));
				}
				assert(s_HfRequests == 0);
			}
		}
	}
	s_InterruptedTimer = nullptr;
	s_InterruptedCallback = {};
}

#if defined(ESP32C2)
static void SetSysCount(uint64_t Count)
{
	s_Regs[ESP32_SYSTIMER_BASE + 0x48] = uint32_t(Count >> 32) & 0xFFFFFU;
	s_Regs[ESP32_SYSTIMER_BASE + 0x4C] = uint32_t(Count);
}

static void FireSysTimer(void)
{
	uintptr_t state;

	state = DisableInterrupt();
	s_Regs[ESP32_SYSTIMER_BASE + 0x70] |= 4U;
	assert(Esp32DispatchCpuIrq(0x8000000BU));
	EnableInterrupt(state);
}

static void ReopenFromTrigger(TimerDev_t *pTimer, int TrigNo, void *pContext)
{
	TimerCfg_t *pCfg = static_cast<TimerCfg_t *>(pContext);

	assert(TrigNo == 0);
	assert(TimerPowerOff(pTimer));
	assert(TimerInit(pTimer, pCfg));
}

static void TimerWait(void)
{
	uint64_t elapsed;
	uint64_t count;

	assert(s_Masked && s_SDelayTimer.Freq != 0U);
	if (s_SDelayTimer.DevNo == 1)
	{
		assert(s_SysTimer.Running && s_SysTimer.TriggerActive);
		elapsed = s_SysTimer.TriggerTicks * 1000000ULL / s_SDelayTimer.Freq;
		SetSysCount(s_SysTimer.Deadline);
		if (s_Timer[0].Running)
		{
			count = Esp32Count(s_Timer[0].pTimer);
			SetCount(0, count + elapsed * s_Timer[0].pTimer->Freq / 1000000U);
		}
		FireSysTimer();
	}
	else
	{
		assert(s_SDelayTimer.DevNo == 0 && s_Timer[0].TriggerActive);
		elapsed = s_Timer[0].TriggerTicks * 1000000ULL / s_SDelayTimer.Freq;
		SetCount(0, s_Timer[0].Deadline);
		if (s_SysTimer.Running)
		{
			count = TimerGetTickCount(s_SysTimer.pTimer);
			SetSysCount(count + elapsed * s_SysTimer.pTimer->Freq / 1000000U);
		}
		Esp32Tg0Handler();
	}
}

static void TestSysTimer(void)
{
	const uint32_t preserved[] = { 0x4U, 0xCU, 0x10U, 0x1CU, 0x20U, 0x24U, 0x28U,
		0x34U, 0x38U, 0x40U, 0x44U, 0x50U, 0x54U, 0x5CU };
	TimerDev_t timer = {};
	TimerDev_t other = {};
	TimerDev_t saved;
	TimerDev_t reference = {};
	Timer cppTimer;
	TimerCfg_t cfg = {};
	std::map<uintptr_t, uint32_t> registers;
	uint64_t count;
	uint64_t actual;
	uint32_t events;
	uint32_t conf;
	uintptr_t addr;
	int i;

	// System Core owns unit 0. Preserve it and the other two comparators.
	conf = (1U << 31) | (1U << 30) | (1U << 28) | (3U << 23);
	s_Regs[ESP32_SYSTIMER_BASE] = conf;
	for (addr = 4; addr <= 0x70; addr += 4)
	{
		s_Regs[ESP32_SYSTIMER_BASE + addr] = 0x01234567U + addr;
	}
	s_Regs[ESP32_SYSTIMER_BASE + 0x64] = 3U;
	s_Regs[ESP32_SYSTIMER_BASE + 0x70] = 3U;
	registers = s_Regs;
	cfg.DevNo = 1;
	cfg.Freq = 1000000;
	cfg.EvtHandler = Event;
	assert(TimerInit(&timer, &cfg));
	assert(timer.Freq == 16000000 && timer.nsPeriod == 63 && timer.nsSetup == 0);
	assert(TimerGetHighFreqDevCount() == 2 && TimerGetMaxTrigger(&timer) == 1);
	assert(timer.FindAvailTrigger(&timer) == 0);
	assert(s_Regs[ESP32_INTMTX_BASE + 28 * 4] == 11);
	assert(TimerGetTickCount(&timer) == 0 && s_HfRequests == 1);
	saved = timer;
	registers = s_Regs;
	assert(!TimerInit(&other, &cfg));
	assert(!TimerInit(&timer, &cfg));
	assert(s_Regs == registers && memcmp(&timer, &saved, sizeof(timer)) == 0);
	cfg.DevNo = 0;
	assert(!TimerInit(&timer, &cfg));
	assert(TimerInit(&reference, &cfg));
	cfg.DevNo = 1;
	assert(!TimerInit(&reference, &cfg));
	assert(TimerPowerOff(&reference));

	SetSysCount((1ULL << 32) + 42);
	assert(TimerGetTickCount(&timer) == (1ULL << 32) + 42);
	SetSysCount((1ULL << 52) - 2);
	assert(TimerGetTickCount(&timer) == (1ULL << 52) - 2);
	SetSysCount(3);
	assert(TimerGetTickCount(&timer) == (1ULL << 52) + 3);
	TimerReset(&timer);
	assert(TimerGetTickCount(&timer) == 0);
	assert(TimerSetFrequency(&timer, 1) == 16000000);
	assert(TimerSetFrequency(&timer, UINT32_MAX) == 16000000);
	assert(TimerSetFrequency(&timer, 0) == 16000000);
	assert(nsTimerEnableTrigger(&timer, 1, 1000, TIMER_TRIG_TYPE_SINGLE, nullptr, nullptr) == 0);
	assert(nsTimerEnableTrigger(&timer, 0, 0, TIMER_TRIG_TYPE_SINGLE, nullptr, nullptr) == 0);
	assert(nsTimerEnableTrigger(&timer, 0, 1, TIMER_TRIG_TYPE_SINGLE, nullptr, nullptr) == 250);
	TimerDisableTrigger(&timer, 0);
	actual = nsTimerEnableTrigger(&timer, 0, UINT64_MAX, TIMER_TRIG_TYPE_SINGLE, nullptr, nullptr);
	assert(actual > 0 && actual < UINT64_MAX);
	assert(s_SysTimer.TriggerTicks < (1ULL << 51));
	TimerDisableTrigger(&timer, 0);

	events = s_Events;
	assert(nsTimerEnableTrigger(&timer, 0, 10000000, TIMER_TRIG_TYPE_SINGLE, Trigger, &s_Triggers) == 10000000);
	assert(timer.FindAvailTrigger(&timer) == -1);
	assert(s_Regs[ESP32_SYSTIMER_BASE + 0x3C] == 1U << 31);
	SetSysCount(160000);
	FireSysTimer();
	FireSysTimer();
	assert(s_Events == events + 1 && !s_SysTimer.TriggerActive);
	assert(!(s_Regs[ESP32_SYSTIMER_BASE] & (1U << 22)));
	assert(timer.FindAvailTrigger(&timer) == 0);
	assert(nsTimerEnableTrigger(&timer, 0, 10000000, TIMER_TRIG_TYPE_CONTINUOUS, nullptr, nullptr) == 10000000);
	SetSysCount(320000);
	FireSysTimer();
	assert(s_Events == events + 2 && s_SysTimer.Deadline == 480000);
	SetSysCount(900000);
	FireSysTimer();
	assert(s_Events == events + 3 && s_SysTimer.Deadline == 960000);
	TimerDisableTrigger(&timer, 0);
	FireSysTimer();
	assert(s_Events == events + 3);

	TimerDisable(&timer);
	TimerDisable(&timer);
	assert(s_HfRequests == 0);
	assert((s_Regs[ESP32_SYSTIMER_BASE] & ((1U << 29) | (1U << 22))) == 0);
	assert(!TimerInit(&other, &cfg));
	assert(nsTimerEnableTrigger(&timer, 0, 10000000, TIMER_TRIG_TYPE_CONTINUOUS, nullptr, nullptr) == 10000000);
	assert((s_Regs[ESP32_SYSTIMER_BASE] & (1U << 22)) == 0);
	assert(TimerSetFrequency(&timer, 1000000) == 16000000 && s_HfRequests == 0);
	assert(TimerGetTickCount(&timer) == 0);
	assert(TimerEnable(&timer));
	assert(TimerEnable(&timer) && s_HfRequests == 1);
	SetSysCount(160000);
	FireSysTimer();
	assert(s_Events == events + 4);
	TimerDisable(&timer);
	assert(TimerInit(&timer, &cfg));
	assert(s_HfRequests == 1 && TimerGetTickCount(&timer) == 0);
	assert(timer.FindAvailTrigger(&timer) == 0);

	// A trigger callback may close and reopen the same Timer object.
	events = s_Events;
	assert(nsTimerEnableTrigger(&timer, 0, 10000000, TIMER_TRIG_TYPE_SINGLE, ReopenFromTrigger, &cfg) == 10000000);
	SetSysCount(160000);
	FireSysTimer();
	assert(s_Events == events && TimerGetTickCount(&timer) == 0);
	assert(TimerPowerOff(&timer));
	assert(!TimerPowerOff(&timer) && !TimerEnable(&timer));
	assert(s_HfRequests == 0);
	assert(s_Regs[ESP32_SYSTIMER_BASE] == conf);
	assert(s_Regs[ESP32_SYSTIMER_BASE + 0x64] == 3U);
	assert(s_Regs[ESP32_SYSTIMER_BASE + 0x70] == 3U);
	for (i = 0; i < int(sizeof(preserved) / sizeof(preserved[0])); i++)
	{
		addr = preserved[i];
		assert(s_Regs[ESP32_SYSTIMER_BASE + addr] == 0x01234567U + addr);
	}

	// Refuse an active hardware user or a CPU input routed to another source.
	for (i = 0; i < 3; i++)
	{
		if (i < 2)
		{
			s_Regs[ESP32_SYSTIMER_BASE] = conf | (1U << (i == 0 ? 29 : 22));
		}
		else
		{
			s_Regs[ESP32_SYSTIMER_BASE + 0x64] |= 4U;
		}
		registers = s_Regs;
		assert(!TimerInit(&timer, &cfg) && s_Regs == registers);
		s_Regs[ESP32_SYSTIMER_BASE] = conf;
		s_Regs[ESP32_SYSTIMER_BASE + 0x64] = 3U;
	}
	s_Regs[ESP32_INTMTX_BASE + 20 * 4] = 11U;
	registers = s_Regs;
	assert(!TimerInit(&timer, &cfg));
	assert(s_HfRequests == 0 && s_SysTimer.pTimer == nullptr && s_Regs == registers);
	s_Regs[ESP32_INTMTX_BASE + 20 * 4] = ESP32_INTMTX_DISABLED_MAP;
	s_HfAvailable = false;
	registers = s_Regs;
	assert(!TimerInit(&timer, &cfg) && s_HfRequests == 0 && s_Regs == registers);
	s_HfAvailable = true;
	g_McuOsc.CoreOsc.Freq = 0;
	assert(!TimerInit(&timer, &cfg) && s_HfRequests == 0);
	g_McuOsc.CoreOsc.Freq = 26000000;
	assert(TimerInit(&timer, &cfg) && timer.Freq == 10400000);
	SetSysCount(10400000);
	assert(TimerGetMicrosecond(&timer) == 1000000);
	TimerDisable(&timer);
	g_McuOsc.CoreOsc.Freq = 40000000;
	assert(!TimerEnable(&timer) && s_HfRequests == 0);
	assert(TimerPowerOff(&timer));

	// A released handle cannot control the next owner.
	assert(TimerInit(&other, &cfg));
	registers = s_Regs;
	TimerDisable(&timer);
	TimerReset(&timer);
	assert(!TimerEnable(&timer) && TimerGetTickCount(&timer) == 0);
	assert(TimerSetFrequency(&timer, 1000) == 0);
	assert(nsTimerEnableTrigger(&timer, 0, 1000, TIMER_TRIG_TYPE_SINGLE, nullptr, nullptr) == 0);
	assert(s_Regs == registers && s_HfRequests == 1);
	assert(TimerPowerOff(&other));
	assert(cppTimer.Init(cfg));
	assert(cppTimer.Frequency() == 16000000);
	assert(cppTimer.EnableTimerTrigger(0, uint32_t(100), TIMER_TRIG_TYPE_CONTINUOUS) == 100);
	events = s_Events;
	SetSysCount(1600000);
	FireSysTimer();
	assert(s_Events == events + 1);
	cppTimer.Disable();
	s_HfAvailable = false;
	assert(!cppTimer.Enable() && s_HfRequests == 0);
	s_HfAvailable = true;
	assert(cppTimer.Enable());
	assert(cppTimer.PowerOff());

	// Run the production sDelay with each timer held as the reference.
	for (i = 0; i < 2; i++)
	{
		cfg.DevNo = i;
		assert(TimerInit(&reference, &cfg));
		count = TimerGetMicrosecond(&reference);
		assert(sDelay(1));
		assert(TimerGetMicrosecond(&reference) - count >= 999999);
		assert(TimerGetMicrosecond(&reference) - count <= 1000001);
		count = TimerGetMicrosecond(&reference);
		assert(sDelay(65));
		assert(TimerGetMicrosecond(&reference) - count >= 64999998);
		assert(TimerGetMicrosecond(&reference) - count <= 65000002);
		assert(s_HfRequests == 1);
		assert(TimerPowerOff(&reference));
		assert(s_HfRequests == 0);
	}
	assert(s_Masked == 0);
}
#endif

int main()
{
#if defined(ESP32C3)
	uint32_t apbDivider = 0;

	s_ApbClock = 40000000UL;
	assert(Esp32ClockSelect(1000000, &apbDivider) == 1000000 && apbDivider == 40);
	s_ApbClock = 17500000UL;
	assert(Esp32ClockSelect(1000000, &apbDivider) == 972222 && apbDivider == 18);
	s_ApbClock = 0;
	assert(Esp32ClockSelect(1000000, &apbDivider) == 0);
	s_ApbClock = 80000000UL;
#endif
	TimerDev_t timers[ESP32_TIMG_COUNT] = {};
	TimerDev_t duplicate = {};
	TimerCfg_t cfg = {};
	uint64_t actual;
	uint64_t ticks;
	uint32_t base;
	uint32_t divider;
	unsigned source;
	int dev;
#if defined(ESP32C5) || defined(ESP32C61)
	void *mapped;

	mapped = mmap(reinterpret_cast<void *>(ESP32_CLIC_BASE), 8192,
		PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
	assert(mapped == reinterpret_cast<void *>(ESP32_CLIC_BASE));
#endif
#if defined(ESP32C2)
	assert(ESP32_TIMG_COUNT == 1 && s_TimerSources[0] == 23);
	assert(ESP32_TIMER_APB_HZ == 40000000);
#elif defined(ESP32C3)
	assert(s_TimerSources[0] == 32 && s_TimerSources[1] == 34);
#elif defined(ESP32C5)
	assert(s_TimerSources[0] == 57 && s_TimerSources[1] == 59);
	assert(ESP32_TIMER_PCR_OFFSET == 0x54 && ESP32_TIMER_PCR_SEL == 2);
#elif defined(ESP32C6)
	assert(s_TimerSources[0] == 51 && s_TimerSources[1] == 54);
	assert(ESP32_TIMER_PCR_OFFSET == 0x3C && ESP32_TIMER_PCR_SEL == 1);
#elif defined(ESP32C61)
	assert(s_TimerSources[0] == 46 && s_TimerSources[1] == 49);
	assert(ESP32_TIMER_PCR_OFFSET == 0x40 && ESP32_TIMER_PCR_SEL == 2);
#endif
	for (source = 0; source < ESP32_INTMTX_NUM_SOURCES; source++)
	{
		ESP32_INTMTX_SOURCE_MAP_REG(source) = ESP32_INTMTX_DISABLED_MAP;
	}
	assert(TimerGetHighFreqDevCount() == ESP32_TIMER_DEV_COUNT);
	assert(TimerGetLowFreqDevCount() == 0 && TimerGetHighFreqDevNo() == 0);
	assert(!TimerInit(nullptr, &cfg));
	cfg.DevNo = ESP32_TIMER_DEV_COUNT;
	assert(!TimerInit(&duplicate, &cfg));
	cfg.Freq = 1000000;
	cfg.EvtHandler = Event;
	for (dev = 0; dev < ESP32_TIMG_COUNT; dev++)
	{
		cfg.DevNo = dev;
		assert(TimerInit(&timers[dev], &cfg));
		assert(!TimerInit(&duplicate, &cfg));
		assert(timers[dev].Freq == 1000000);
		assert(timers[dev].ExecuteTask == nullptr);
		assert(s_Regs[ESP32_INTMTX_BASE + s_TimerSources[dev] * 4] ==
			ESP32_TIMER_CPUINT + dev + ESP32_INTMTX_CPU_OFFSET);
		base = s_TimerBases[dev];
#if defined(ESP32C2) || defined(ESP32C3)
		assert(s_Regs[ESP32_SYSTEM_BASE + 0x10] & (1U << (dev == 0 ? 13 : 15)));
		assert(s_Regs[base + 0xFC] & (1U << 30));
#else
		assert((s_Regs[ESP32_PCR_BASE + ESP32_TIMER_PCR_OFFSET + dev * 12 + 4]
			& (3U << 20)) == (ESP32_TIMER_PCR_SEL << 20));
#endif
		assert(nsTimerEnableTrigger(&timers[dev], 0, 100000000,
			TIMER_TRIG_TYPE_CONTINUOUS, nullptr, nullptr) == 100000000);
		SetCount(dev, 100000);
		s_TimerHandlers[dev]();
		assert(s_Events == unsigned(dev + 1));
		assert(s_Timer[dev].Deadline == 200000);
		SetCount(dev, 550000);
		s_TimerHandlers[dev]();
		assert(s_Timer[dev].Deadline == 600000);
		s_Events--;
		TimerDisable(&timers[dev]);
		s_Started = false;
		assert(TimerSetFrequency(&timers[dev], 2000000) == 2000000);
		assert(!s_Started);
		assert(TimerGetTickCount(&timers[dev]) == 0);
		assert(TimerEnable(&timers[dev]));
		assert(s_Started);
		TimerDisableTrigger(&timers[dev], 0);
		assert(nsTimerEnableTrigger(&timers[dev], 0, 120000000,
			TIMER_TRIG_TYPE_SINGLE, Trigger, &s_Triggers) == 120000000);
		s_ExpectTrigger = true;
		SetCount(dev, 240000);
		s_TimerHandlers[dev]();
		s_TimerHandlers[dev]();
		assert(s_Triggers == unsigned(dev + 1));
		assert(!s_Timer[dev].TriggerActive);
		assert(s_Events == unsigned(dev + 2));
		s_Events--;
		s_ExpectTrigger = false;
		SetCount(dev, (1ULL << 32) + 42);
		assert(TimerGetTickCount(&timers[dev]) == (1ULL << 32) + 42);
	}
	assert(s_HfRequests == ESP32_TIMG_COUNT);
	for (int i = 0; i < ESP32_TIMG_COUNT; i++)
	{
		TimerDisable(&timers[i]);
		TimerDisable(&timers[i]);
	}
	assert(s_HfRequests == 0);
	assert(TimerEnable(&timers[0]));
	assert(TimerEnable(&timers[0]));
	assert(s_HfRequests == 1);
	TimerDisable(&timers[0]);
	assert(Esp32ClockSelect(UINT32_MAX, &divider) == ESP32_TIMER_APB_HZ / 2);
	assert(divider == 2);
	assert(Esp32ClockSelect(0, &divider) == ESP32_TIMER_APB_HZ / 2);
	assert(Esp32ClockSelect(1, &divider) == ESP32_TIMER_APB_HZ / ESP32_TIMER_MAX_DIV);
	// 80 MHz / 2 = 40 MHz, / 3 = 26.67 MHz: 33 MHz must choose / 3.
#if !defined(ESP32C2)
	assert(Esp32ClockSelect(33000000, &divider) == 26666666);
#endif
	actual = Esp32PeriodToTicks(1000, UINT64_MAX, &ticks);
	assert(actual > UINT64_MAX - 1000000);
	assert(ticks <= ESP32_TIMER_MAX_TICKS);
	TimerDisable(&timers[0]);
	s_Started = false;
	TimerSetFrequency(&timers[0], 1);
	assert((s_Regs[s_TimerBases[0]] & ESP32_T0_DIV_MASK) == 0);
	assert(!s_Started);
	for (dev = 0; dev < ESP32_TIMG_COUNT; dev++)
	{
		cfg.DevNo = dev;
		assert(TimerPowerOff(&timers[dev]));
		assert(!TimerPowerOff(&timers[dev]));
		assert(TimerInit(&duplicate, &cfg));
		assert(TimerPowerOff(&duplicate));
	}
	assert(s_HfRequests == 0);
	assert(s_Masked == 0);
#if defined(ESP32C2)
	TestSysTimer();
#endif
	TestTriggerPowerOff();
	TestInterruptedOperations();
	for (dev = 0; dev < ESP32_TIMER_DEV_COUNT; dev++)
	{
		TestInitOwnership(dev);
	}
}
