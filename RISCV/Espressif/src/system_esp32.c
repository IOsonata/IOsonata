/**-------------------------------------------------------------------------
@file system_esp32.c
@brief C2/C5/C61 startup after the generic RISC-V RAM initialization.

Uses the shared SYSTEM/PCR clock helpers and interrupt matrix vectors.
The CPU divider follows the board frequency on the ROM-selected root.
C5/C61 enable the standard cycle counter for delays.

@license MIT License
Copyright (c) 2026 I-SYST inc. All rights reserved.
----------------------------------------------------------------------------*/
#include "coredev/clock_rate_select.h"
#include <stdint.h>
#include "interrupt_esp32.h"
#include "coredev/interrupt.h"
#include "coredev/system_core_clock.h"

#define ESP32_CLK_REG(Addr) (*(volatile uint32_t *)(Addr))
#if defined(ESP32C2)
#define ESP32_CPU_REG ESP32_CLK_REG(0x600C0008UL)
#define ESP32_PLL_SELECTED ((ESP32_CLK_REG(0x600C0058UL) >> 10 & 3U) == 1U)
#elif defined(ESP32C5)
#define ESP32_CPU_REG ESP32_CLK_REG(0x60096118UL)
#define ESP32_AHB_REG ESP32_CLK_REG(0x6009611CUL)
#define ESP32_BUS_UPDATE ESP32_CLK_REG(0x60096144UL)
#else
#define ESP32_CPU_REG ESP32_CLK_REG(0x600960F0UL)
#define ESP32_AHB_REG ESP32_CLK_REG(0x600960F4UL)
#define ESP32_BUS_UPDATE ESP32_CLK_REG(0x60096120UL)
#endif

static uint32_t s_PerformanceDiv;
static uint32_t s_LowDiv;
static uint32_t s_HfUsers;
static uint32_t s_LfUsers;

void Esp32RomClockUpdate(uint32_t CpuMHz);


#if defined(ESP32C2)
extern void Esp32SystemInit(void);
#elif defined(ESP32C5) || defined(ESP32C61)
extern void Esp32PcrSystemInit(uint32_t CpuHz);
#else
#error "Use the chip-specific startup for this target"
#endif

// Change only the CPU tap. Flash, AHB, APB and their source stay clocked.
static __attribute__((section(".iram.text.esp32_cpu"), noinline))
void Esp32CpuDividerSet(uint32_t Divider)
{
#if defined(ESP32C2)
	ESP32_CPU_REG = (ESP32_CPU_REG & ~3U) | Divider;
#else
	ESP32_CPU_REG = (ESP32_CPU_REG & ~0xFFU) | Divider;
	ESP32_BUS_UPDATE = 1U;
	while (ESP32_BUS_UPDATE & 1U)
	{
	}
#endif
	Esp32RomClockUpdate((SystemCoreClockGet() + 500000U) / 1000000U);
}

void SystemInit(void)
{
#if !defined(ESP32C2)
	uint32_t ahbDiv;
	uint32_t root;
	uint32_t best = 1U;
	uint32_t div;
#endif

	__asm volatile("csrci mstatus, 8" : : : "memory");
	Esp32InitVectors();
#if defined(ESP32C2)
	Esp32SystemInit();
#else
	Esp32PcrSystemInit(0);
	// C5/C61 implement mcycle/cycle. Clear only the cycle inhibit bit.
	__asm volatile("csrci 0x320, 1" : : : "memory");
#endif
	// Keep the ROM-selected root. On PCR chips CPU must be an integer
	// multiple of AHB. The slowest legal CPU divider is the AHB divider.
#if defined(ESP32C2)
	s_PerformanceDiv = ESP32_CPU_REG & 3U;
	s_LowDiv = s_PerformanceDiv;
	if (ESP32_PLL_SELECTED)
	{
		s_PerformanceDiv = g_McuOsc.CoreFreq && g_McuOsc.CoreFreq <= 100000000U ? 0U : 1U;
		s_LowDiv = 0U;
		Esp32CpuDividerSet(s_PerformanceDiv);
	}
#else
	ahbDiv = (ESP32_AHB_REG & 0xFFU) + 1U;
	root = SystemCoreClockGet() * ((ESP32_CPU_REG & 0xFFU) + 1U);

	for (div = 2U; div <= ahbDiv; div++)
	{
		if (ahbDiv % div == 0U && ClockRateCloser(root / div, root / best, g_McuOsc.CoreFreq))
		{
			best = div;
		}
	}
	s_PerformanceDiv = best - 1U;
	s_LowDiv = ahbDiv - 1U;
	Esp32CpuDividerSet(s_PerformanceDiv);
#endif
}

bool SystemPowerModeSet(SYSTEM_POWER_MODE Mode)
{
	uintptr_t state;
	uint32_t div;

	if (Mode == SYSTEM_POWER_MODE_PERFORMANCE)
	{
		div = s_PerformanceDiv;
	}
	else if (Mode == SYSTEM_POWER_MODE_LOW_POWER && s_PerformanceDiv != s_LowDiv)
	{
		div = s_LowDiv;
	}
	else
	{
		return false;
	}
	state = DisableInterrupt();
#if defined(ESP32C2)
	if (ESP32_PLL_SELECTED)
#endif
	{
		Esp32CpuDividerSet(div);
	}
	EnableInterrupt(state);

	return SystemPowerModeGet() == Mode;
}

SYSTEM_POWER_MODE SystemPowerModeGet(void)
{
#if defined(ESP32C2)
	uint32_t div = ESP32_CPU_REG & 3U;
#else
	uint32_t div = ESP32_CPU_REG & 0xFFU;
#endif
	return div == s_PerformanceDiv ? SYSTEM_POWER_MODE_PERFORMANCE : SYSTEM_POWER_MODE_LOW_POWER;
}

uint32_t SystemPowerCapabilitiesGet(void)
{
	uint32_t caps = SYSTEM_POWER_CAP_SLEEP | SYSTEM_POWER_CAP_WAKE_PIN | SYSTEM_POWER_CAP_TIMER_WAKE;

	if (s_PerformanceDiv != s_LowDiv)
	{
		caps |= SYSTEM_POWER_CAP_LOW_POWER;
	}
	return caps;
}

// The ROM-selected roots remain running during interrupt-resumable sleep.
bool SystemHighFreqClockEnable(void)
{
	uintptr_t state = DisableInterrupt();
	bool ok = s_HfUsers != UINT32_MAX && SystemCoreClockGet() != 0U;

	if (ok)
	{
		s_HfUsers++;
	}
	EnableInterrupt(state);
	return ok;
}

void SystemHighFreqClockDisable(void)
{
	uintptr_t state = DisableInterrupt();

	if (s_HfUsers)
	{
		s_HfUsers--;
	}
	EnableInterrupt(state);
}

uint32_t SystemHighFreqClockStartTime(void)
{
	return 0;
}

bool SystemLowFreqClockEnable(void)
{
	uintptr_t state = DisableInterrupt();
	bool ok = s_LfUsers != UINT32_MAX;

	if (ok)
	{
		s_LfUsers++;
	}
	EnableInterrupt(state);
	return ok;
}

void SystemLowFreqClockDisable(void)
{
	uintptr_t state = DisableInterrupt();

	if (s_LfUsers)
	{
		s_LfUsers--;
	}
	EnableInterrupt(state);
}

uint32_t SystemLowFreqClockStartTime(void)
{
	return 0;
}
