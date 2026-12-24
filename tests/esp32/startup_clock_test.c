/**-------------------------------------------------------------------------
@file startup_clock_test.c
@brief C3/C5/C61 boot watchdog, clock decoding and C5 crystal checks with host
MMIO.
@license MIT License
Copyright (c) 2026 I-SYST inc. All rights reserved.
----------------------------------------------------------------------------*/
#include <assert.h>
#include <stdint.h>
#include <sys/mman.h>
#include <stdio.h>

#if defined(ESP32C3)
#include "RISCV/Espressif/src/system_esp32_system.c"
#else
#include "RISCV/Espressif/src/system_esp32_pcr.c"
#endif
#if defined(ESP32C5) || defined(ESP32C61)
// ESP-IDF v5.5.1 per-chip hal/lpwdt_ll.h: LP_WDT_SWD_WKEY_VALUE.
_Static_assert(LP_SWD_WPROTECT_MAGIC == 0x50D83AA1UL,
	"PCR super watchdog unlock key must match the hardware");
#endif
unsigned long __data_start__;
#if defined(ESP32C3)
static uint32_t s_RomMHz;
static unsigned s_RomUpdates;
static uint32_t s_RomDelayUs;
static uint32_t s_DelayPwc;
static uint32_t s_DelayClk;
#endif
#define REG(a) (*(volatile uint32_t *)(uintptr_t)(a))

#if defined(ESP32C3)
void Esp32RomClockUpdate(uint32_t CpuMHz)
{
	s_RomMHz = CpuMHz;
	s_RomUpdates++;
}

// Records the radio power and clock state seen during the settle time.
void Esp32RomDelayUs(uint32_t Us)
{
	s_RomDelayUs += Us;
	s_DelayPwc = REG(0x60008088);
	s_DelayClk = REG(0x60026014);
}

// Radio domain power up order and the restore of every borrowed field.
static void TestModemClock(void)
{
	const uint32_t pd = (1U << 17) | (1U << 11);
	const uint32_t iso = (1U << 28) | (1U << 22);
	const uint32_t clk = 0x78078FU | (1U << 11) | (3U << 16);

	REG(0x60008088) = pd | 1U;
	REG(0x6000808C) = iso | 2U;
	REG(0x60026014) = 0x80000001U;
	REG(0x60026018) = 0x3E09U;
	REG(0x600C0020) = 255U;
	REG(0x600C0024) = 1U << 25;
	Esp32ModemClockEnable();
	assert(s_RomDelayUs == 10U && s_DelayPwc == 1U && s_DelayClk == 0x80000001U);
	assert(REG(0x60008088) == 1U && REG(0x6000808C) == 2U);
	assert(REG(0x60026014) == (0x80000001U | clk) && REG(0x60026018) == 1U);
	// The Bluetooth controller selects its low power clock.
	REG(0x600C0020) = 40U;
	REG(0x600C0024) = 1U << 24;
	Esp32ModemClockDisable();
	assert(REG(0x60008088) == (pd | 1U) && REG(0x6000808C) == (iso | 2U));
	assert(REG(0x60026014) == 0x80000001U && REG(0x60026018) == 0x3E09U);
	assert(REG(0x600C0020) == 255U && REG(0x600C0024) == (1U << 25));
}
#endif

int main(void)
{
	void *mem;
	uint32_t root;
	uint32_t cpu;
	uint32_t timer;

	mem = mmap((void *)0x60000000, 0xD0000, PROT_READ | PROT_WRITE,
		MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
	assert(mem != MAP_FAILED);
#if defined(ESP32C3)
	REG(0x600C0058) = 1U << 10;
	REG(0x600C0008) = 1;
	assert(SystemCoreClockGet() == 160000000U);
	assert(SystemPeriphClockGet(0) == 80000000U);
	assert(SystemPeriphClockGet(-1) == 0);
	assert(SystemPeriphClockGet(1) == 0);
	REG(0x600C0058) = 3;
	assert(SystemCoreClockGet() == 10000000U);
	assert(SystemPeriphClockGet(0) == 10000000U);
	assert(SystemPeriphClockSet(0, 20000000U) == 10000000U);
	assert(REG(0x600C0058) == 3U);
	assert(SystemPeriphClockSet(1, 20000000U) == 0U);
	REG(0x600C0058) = (2U << 10) | 1U;
	assert(SystemCoreClockGet() == 8750000U);
	REG(0x600C0058) = 3U << 10;
	assert(SystemCoreClockGet() == 0);
	assert(SystemnsCycleFactor == 0 && SystemusCycleFactor == 0 && SystemmsCycleCnt == 0);
	REG(0x600C0058) = 1U << 10;
	REG(0x600C0008) = 2;
	assert(SystemCoreClockGet() == 0);
	REG(0x600C0008) = 1;
	REG(0x60008090) = (1U << 31) | (1U << 12);
	REG(0x6001F048) = (1U << 31) | (1U << 14);
	REG(0x60020048) = (1U << 31) | (1U << 14);
	// Reset-enabled peripherals must not appear owned before driver init.
	REG(0x600C0010) = 0xFFFFFFEFU;
	REG(0x600C0014) = 0x5FEU;
	REG(0x6000803C) = 12U << 15;
	Esp32SystemInit();
	assert(REG(0x600C0010) == ((1U << 0) | (1U << 1) | (1U << 2) |
		(1U << 3) | (1U << 13) | (1U << 14) | (1U << 15) |
		(1U << 23) | (1U << 24) | (1U << 29)));
	assert(REG(0x600C0014) == 0);
	assert(REG(0x6000803C) == 0);

	assert(SystemCoreClock == 160000000U);
	assert(s_RomMHz == 160U);
	assert(s_RomUpdates == 1U);
	assert(REG(0x60008090) == 0);
	assert(REG(0x600080A8) == 0);
	assert(REG(0x600080AC) == (1U << 30));
	assert(REG(0x600080B0) == 0);
	assert(REG(0x6001F048) == 0);
	assert(REG(0x60020048) == 0);
	// Non-PLL entry must not select an uninitialized PLL or alter dividers.
	REG(0x600C0058) = 3U;
	REG(0x600C0008) = 0xA5A5A5A5U;
	Esp32SystemInit();
	assert(REG(0x600C0058) == 3U);
	assert(REG(0x600C0008) == 0xA5A5A5A5U);
	assert(SystemCoreClock == 10000000U && s_RomMHz == 10U);
	assert(SystemCoreClockPeriodus == 10U);
	assert(SystemnsCycleFactor == 42949673U && SystemusCycleFactor == 655360U &&
		SystemmsCycleCnt == 10000U);
	REG(0x600C0058) = (2U << 10) | 1U;
	Esp32SystemInit();
	assert(REG(0x600C0058) == ((2U << 10) | 1U));
	assert(SystemCoreClock == 8750000U && s_RomMHz == 9U);
	REG(0x600C0058) = 3U << 10;
	Esp32SystemInit();
	assert(REG(0x600C0058) == (3U << 10));
	assert(SystemCoreClock == 0 && s_RomUpdates == 3U);
	TestModemClock();
	puts("C3 clock and startup MMIO PASS");
	return 0;
#else
#if defined(ESP32C5)
	root = 0x60096110;
	timer = 0x6009606C;
	REG(root) = 3U << 16;
	SystemCoreClockUpdate();
	assert(SystemCoreClock == 240000000U);
#else
	root = 0x600960E8;
	timer = 0x60096058;
#endif
	cpu = root + 8;
	REG(root) = 2U << 16;
	REG(cpu) = 1;
	SystemCoreClockUpdate();
	assert(SystemCoreClock == 80000000U);
	REG(cpu) = 0;
	SystemCoreClockUpdate();
	assert(SystemCoreClock == 160000000U);
	REG(root + 12) = 3;
	REG(root + 16) = 1U << 8;
	assert(SystemPeriphClockGet(0) == 20000000U);
	assert(SystemPeriphClockGet(1) == 0);
	REG(root) = 0;
	REG(cpu) = 1;
	SystemCoreClockUpdate();
	assert(SystemCoreClock == 20000000U);
	REG(0x600B1C00) = (1U << 31) | (1U << 12);
	REG(0x60008048) = (1U << 31) | (1U << 14);
	REG(0x60009048) = (1U << 31) | (1U << 14);
	REG(timer) = 2;
	REG(0x60005000) = 0x12345678;
	Esp32PcrSystemInit(0);
	assert(REG(root) == 0);
	assert(REG(cpu) == 1);
	assert(REG(timer) == 1);
	assert(REG(0x60005000) == 0x12345678);
	assert(REG(0x6000A000) == ((1U << 31) | (1U << 30)));
	assert(REG(0x600B1C00) == 0);
	assert(REG(0x600B1C18) == 0);
	assert(REG(0x600B1C1C) == (1U << 30));
	assert(REG(0x600B1C20) == 0);
	assert(REG(0x60009048) == 0);
#if defined(ESP32C5)
	// The library crystal descriptor takes the crystal the chip detected
	// (PCR_SYSCLK_CONF bits 30:24, 40 or 48 MHz); an application one is kept.
#if defined(TEST_APP_OSC)
	const uint32_t xtal48 = 40000000U;
#else
	const uint32_t xtal48 = 48000000U;
#endif
	assert(g_McuOsc.CoreOsc.Freq == 40000000U);
	REG(root) = 48U << 24;
	Esp32PcrSystemInit(0);
	assert(g_McuOsc.CoreOsc.Freq == xtal48);
	SystemCoreClockUpdate();
	assert(SystemCoreClock == xtal48 / 2U);
	REG(root) = 32U << 24;
	Esp32PcrSystemInit(0);
	assert(g_McuOsc.CoreOsc.Freq == xtal48);
	REG(root) = 40U << 24;
	Esp32PcrSystemInit(0);
	assert(g_McuOsc.CoreOsc.Freq == 40000000U);
	REG(root) = 0;
	SystemCoreClockUpdate();
#endif
	timer = 0x60008000;
#endif
	assert(REG(timer + 0x48) == 0);
	assert(REG(timer + 0x64) == 0);
	assert(SystemCoreClockPeriodus == 20);
	assert(SystemnsCycleFactor == 85899346U && SystemusCycleFactor == 1310720U &&
		SystemmsCycleCnt == 20000U);
#if defined(TEST_APP_OSC)
	puts("Startup watchdog/clock MMIO with an application crystal PASS");
#else
	puts("Startup watchdog/clock MMIO PASS");
#endif
	return 0;
}
