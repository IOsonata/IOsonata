/**-------------------------------------------------------------------------
@file	system_power_esp32.c

@brief	ESP32-C reset reporting and sleep entry.

SystemSleep requests a resumable RTC/PMU sleep with an armed GPIO wake
source. Unsupported configurations use interrupt-resumable CPU WFI.
SystemPowerOff enters reset-on-wake sleep with a dedicated RTC/LP GPIO
wake source. The caller controls peripheral suspend and resume.
Reset codes follow Espressif ESP-IDF v5.5.1.

@license MIT
Copyright (c) 2026, I-SYST inc., all rights reserved.
----------------------------------------------------------------------------*/
#include <stdint.h>
#include <stddef.h>

#include "coredev/system_core_clock.h"
#include "coredev/interrupt.h"
#include "esp32xx.h"

#if defined(ESP32C3)
#define ESP32_RESET_CAUSE_REG (*(volatile uint32_t *)0x60008038UL)
#define ESP32_RESET_CAUSE_MASK 0x3FU
#define ESP32_RETAINED_RAM_SIZE 0x2000U
#define ESP32_RTC_MEMORY_POWER_REG (*(volatile uint32_t *)0x60008088UL)
#define ESP32_WAKE_CAUSE_REG (*(volatile uint32_t *)0x600080F8UL)
#define ESP32_WAKE_PIN_MASK (1UL << 2)
#define ESP32_WAKE_TIMER_MASK (1UL << 3)
#elif defined(ESP32C6)
#define ESP32_RESET_CAUSE_REG (*(volatile uint32_t *)(ESP32_LP_CLKRST_BASE + 0x10U))
#define ESP32_RESET_CAUSE_MASK 0x1FU
#define ESP32_RETAINED_RAM_SIZE 0x4000U
#define ESP32_WAKE_CAUSE_REG (*(volatile uint32_t *)0x600B0140UL)
#define ESP32_WAKE_PIN_MASK ((1UL << 0) | (1UL << 1) | (1UL << 2))
#define ESP32_WAKE_TIMER_MASK (1UL << 4)
#elif defined(ESP32C2)
#define ESP32_RESET_CAUSE_REG (*(volatile uint32_t *)0x60008030UL)
#define ESP32_RESET_CAUSE_MASK 0x3FU
#elif defined(ESP32C5) || defined(ESP32C61)
#define ESP32_RESET_CAUSE_REG (*(volatile uint32_t *)(ESP32_LP_CLKRST_BASE + 0x10U))
#define ESP32_RESET_CAUSE_MASK 0x1FU
#else
#error "Unsupported ESP32 reset controller"
#endif

bool Esp32PowerSleep(void);
void Esp32PowerDeepSleep(void);
bool Esp32LightWakePrepare(void);
void Esp32LightWakeRestore(void);
bool Esp32ClockSleepAllowed(void);

uint32_t SystemResetReason(void)
{
	// The status records the last reset. Reading it does not clear it.
	switch (ESP32_RESET_CAUSE_REG & ESP32_RESET_CAUSE_MASK)
	{
		case 0x01U:
		case 0x0FU:
#if defined(ESP32C3)
		case 0x17U:
#endif
			return SYSTEM_RESET_POWERON;
		case 0x03U:
		case 0x0CU:
			return SYSTEM_RESET_SOFT;
#if defined(ESP32_WAKE_CAUSE_REG)
		case 0x05U:
		{
			uint32_t wake = ESP32_WAKE_CAUSE_REG;
			uint32_t reason = 0;

			if (wake & ESP32_WAKE_PIN_MASK)
			{
				reason |= SYSTEM_RESET_WAKE_PIN;
			}
			if (wake & ESP32_WAKE_TIMER_MASK)
			{
				reason |= SYSTEM_RESET_WAKE_TIMER;
			}
			return reason;
		}
#endif
		case 0x07U:
		case 0x08U:
		case 0x09U:
		case 0x0BU:
		case 0x0DU:
		case 0x10U:
		case 0x11U:
		case 0x12U:
			return SYSTEM_RESET_WDT;
		case 0x15U:	// Host reset through USB Serial/JTAG serial interface.
		case 0x16U:
#if defined(ESP32C6)
		case 0x18U:
#endif
			return SYSTEM_RESET_DEBUG;
		default:
			return 0;
	}
}

void SystemSleep(void)
{
#if defined(ESP32C3) || defined(ESP32C6)
	uintptr_t state;

	state = DisableInterrupt();
	if (Esp32ClockSleepAllowed() && Esp32LightWakePrepare())
	{
		(void)Esp32PowerSleep();
		Esp32LightWakeRestore();
	}
	else
	{
		__WFI();
	}
	EnableInterrupt(state);
#else
	__WFI();
#endif
}

void SystemPowerOff(void)
{
#if defined(ESP32C3) || defined(ESP32C6)
	// The RTC/PMU may reject entry if no usable low-power GPIO is armed.
	// Either way the application must restart after this call.
	(void)DisableInterrupt();
	Esp32PowerDeepSleep();
	for (;;)
	{
		__WFI();
	}
#endif
}

int SystemRetRegCount(void)
{
	// RTC scratch registers are used by ROM boot and clock calibration.
	return 0;
}

uint32_t SystemRetRegRead(int Idx)
{
	(void)Idx;
	return 0;
}

bool SystemRetRegWrite(int Idx, uint32_t Val)
{
	(void)Idx;
	(void)Val;
	return false;
}

bool SystemRamRetain(uintptr_t Addr, uint32_t Size, bool bRetain)
{
#if defined(ESP32_RETAINED_RAM_SIZE)
	// RTC/LP SRAM remains powered in Deep-sleep. HP SRAM cannot be kept.
	// These targets do not provide independent power-off of RTC/LP SRAM.
	if (!bRetain || Size == 0U || Addr < 0x50000000UL ||
		Addr - 0x50000000UL >= ESP32_RETAINED_RAM_SIZE ||
		Size > ESP32_RETAINED_RAM_SIZE - (Addr - 0x50000000UL))
	{
		return false;
	}
#if defined(ESP32C3)
	uintptr_t state = DisableInterrupt();
	uint32_t value = ESP32_RTC_MEMORY_POWER_REG;
	// Follow rtc_sleep_init: keep RTC fast memory powered in sleep.
	value = (value | (1UL << 16)) & ~(1UL << 15);
	ESP32_RTC_MEMORY_POWER_REG = value;
	bool ready = (ESP32_RTC_MEMORY_POWER_REG & (3UL << 15)) == (1UL << 16);
	EnableInterrupt(state);
	return ready;
#else
	// The PMU sleep sequence puts LP SRAM into its content-retaining
	// deep-sleep state, then restores access on wake. No HP bank is kept.
	return true;
#endif
#else
	(void)Addr;
	(void)Size;
	(void)bRetain;
	return false;
#endif
}
