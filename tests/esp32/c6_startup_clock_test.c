/**-------------------------------------------------------------------------
@file	c6_startup_clock_test.c
@brief	Host MMIO checks for C6 clock decoding and startup register selection.
@license MIT
Copyright (c) 2026, I-SYST inc., all rights reserved.
----------------------------------------------------------------------------*/
#include <assert.h>
#include <stdint.h>
#include <sys/mman.h>
#include <stdio.h>
#define ESP32C6
#include "RISCV/Espressif/src/system_esp32_pcr.c"
// ESP-IDF v5.5.1 esp32c6/hal/lpwdt_ll.h: LP_WDT_SWD_WKEY_VALUE.
_Static_assert(LP_SWD_WPROTECT_MAGIC == 0x50D83AA1UL,
	"C6 super watchdog unlock key must match the hardware");
unsigned long __data_start__;
static uint32_t s_RomMHz;
static unsigned s_RomUpdates;
#define REG(a) (*(volatile uint32_t *)(uintptr_t)(a))

static const struct {
	uint32_t Revision;
	uint32_t Request;
	uint32_t Rate;
	uint32_t Divider;
} s_ModemTimerCases[] = {
	{0, 1U, 9765U, 4096U},
	{0, 100000U, 100000U, 400U},
	{0, 28000000U, 20000000U, 2U},
	{0, 29999999U, 20000000U, 2U},
	{0, 30000000U, 40000000U, 1U},
	{0, 30000001U, 40000000U, 1U},
	{0, 40000000U, 40000000U, 1U},
	{0, 40000001U, 40000000U, 1U},
	{0, UINT32_MAX, 40000000U, 1U},
	{1, 1U, 122U, 4096U},
	{1, 100000U, 100000U, 5U},
	{1, 350000U, 250000U, 2U},
	{1, 374999U, 250000U, 2U},
	{1, 375000U, 500000U, 1U},
	{1, 375001U, 500000U, 1U},
	{1, 500000U, 500000U, 1U},
	{1, 500001U, 500000U, 1U},
	{1, UINT32_MAX, 500000U, 1U},
};

void Esp32RomClockUpdate(uint32_t CpuMHz)
{
	s_RomMHz = CpuMHz;
	s_RomUpdates++;
}

static void TestModemRam(void)
{
	const uintptr_t start = 0x40812000U;
	const uint32_t size = 0x6000U;

	REG(0x600990C4U) = 15U;
	REG(0x60099000U) = 1U;
	REG(0x60099008U) = UINT32_MAX;
	REG(0x60099014U) = UINT32_MAX;
	REG(0x60098010U) = 3U;
	assert(!Esp32C6ModemRamEnable(start, 0));
	assert(!Esp32C6ModemRamEnable(start, UINT32_MAX));
	assert(!Esp32C6ModemRamEnable(0x40808000U, size));
	REG(0x6009804CU) = 1U;
	assert(!Esp32C6ModemRamEnable(start, size));
	assert(REG(0x60098010U) == 3U && REG(0x60099000U) == 1U);
	REG(0x6009804CU) = 3U;
	assert(Esp32C6ModemRamEnable(start, size));
	assert(Esp32C6ModemRamEnable(start, size));
	assert(!Esp32C6ModemRamEnable(start, size + 1U));
	assert(REG(0x60098010U) == 1U && REG(0x60099000U) == 3U);
	assert(REG(0x60099010U) == start && REG(0x60099014U) == start + size - 1U);
	assert(REG(0x60099018U) == 6U && REG(0x6009900CU) == 0U);
	Esp32C6ModemRamDisable();
	assert(REG(0x60098010U) == 3U && REG(0x60099000U) == 1U);
	assert(REG(0x60099010U) == 0U && REG(0x60099014U) == UINT32_MAX);
	assert(REG(0x60099018U) == 0U && REG(0x600990C4U) == 15U);
}

static void TestModemTimerClock(void)
{
	uint32_t timer;
	unsigned i;

	for (i = 0; i < sizeof(s_ModemTimerCases) / sizeof(s_ModemTimerCases[0]); i++)
	{
		REG(0x600B0850) = s_ModemTimerCases[i].Revision << 18;
		REG(0x600AF004) = 0xA5000000U;
		REG(0x600AF018) = 0x40U;
		REG(0x600AF020) = 0x80U;
		Esp32ModemClockEnable();
		Esp32C6ModemCalibrationEnd();
		assert(SystemPeriphClockSet(ESP32_PCLK_MODEM_TIMER, s_ModemTimerCases[i].Request) ==
			s_ModemTimerCases[i].Rate);
		assert(SystemPeriphClockGet(ESP32_PCLK_MODEM_TIMER) == s_ModemTimerCases[i].Rate);
		timer = 0xA5000004U | ((s_ModemTimerCases[i].Divider - 1U) << 4);
		assert(REG(0x600AF004) == timer);
		assert(REG(0x600AF018) == (s_ModemTimerCases[i].Revision ? 0x4FU : 0x4EU));
		assert(SystemPeriphClockSet(ESP32_PCLK_MODEM_TIMER, 0) == 0);
		assert(REG(0x600AF004) == timer);
		assert(SystemPeriphClockGet(ESP32_PCLK_MODEM_TIMER) == s_ModemTimerCases[i].Rate);
		Esp32ModemClockDisable();
		assert(REG(0x600AF004) == 0xA5000000U);
		assert(REG(0x600AF018) == 0x40U && REG(0x600AF020) == 0x80U);
		assert(SystemPeriphClockGet(0) == 20000000U);
		assert(REG(0x60096118) == (1U << 16));
		assert(REG(0x6009611C) == (3U << 8));
		assert(REG(0x60096120) == (1U << 8));
	}
}

int main(void)
{
	void *mem = mmap((void *)0x60000000, 0xC0000, PROT_READ | PROT_WRITE,
		MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
	assert(mem != MAP_FAILED);
	TestModemRam();
	REG(0x60096110) = 2U << 8;
	REG(0x60096118) = 0;
	SystemCoreClockUpdate();
	assert(SystemCoreClock == 40000000U);
	REG(0x60096118) = 1;
	SystemCoreClockUpdate();
	assert(SystemCoreClock == 20000000U);
	REG(0x60096110) = (1U << 16) | (2U << 8);
	REG(0x60096118) = 1U << 8;
	SystemCoreClockUpdate();
	assert(SystemCoreClock == 80000000U);
	REG(0x60096118) = 0;
	SystemCoreClockUpdate();
	assert(SystemCoreClock == 160000000U);
	REG(0x60096118) = 1U << 16;
	SystemCoreClockUpdate();
	assert(SystemCoreClock == 120000000U);
	assert(SystemCoreClockPeriodus == 120U);
	assert(SystemnsCycleFactor == 515396076U && SystemusCycleFactor == 7864320U &&
		SystemmsCycleCnt == 120000U);
	REG(0x6009611C) = 3U << 8;
	REG(0x60096120) = 0;
	assert(SystemPeriphClockGet(0) == 40000000U);
	REG(0x60096120) = 1U << 8;
	assert(SystemPeriphClockGet(0) == 20000000U);
	assert(SystemPeriphClockSet(0, 40000000U) == 20000000U);
	assert(REG(0x60096120) == (1U << 8));
	assert(SystemPeriphClockSet(2, 40000000U) == 0U);
	assert(SystemPeriphClockGet(-1) == 0);
	assert(SystemPeriphClockGet(2) == 0);
	assert(SystemPeriphClockGet(ESP32_PCLK_MODEM_TIMER) == 0);
	REG(0x600AF004) = 0xA5000000U;
	REG(0x600AF018) = 0x40U;
	REG(0x600A9814) = 0x55U;
	Esp32ModemClockEnable();
	Esp32C6ModemCalibrationEnd();
	assert((REG(0x600A9814) & 0x1FFU) == 0x55U);
	assert(SystemPeriphClockSet(ESP32_PCLK_MODEM_TIMER, 100000U) == 100000U);
	assert(REG(0x600AF004) == (0xA5000004U | (399U << 4)));
	assert(REG(0x600AF018) == 0x4EU);
	Esp32ModemClockDisable();
	assert(REG(0x600AF018) == 0x40U && REG(0x600AF004) == 0xA5000000U);
	REG(0x600B0850) = 1U << 18;
	Esp32ModemClockEnable();
	Esp32C6ModemCalibrationEnd();
	assert(SystemPeriphClockSet(ESP32_PCLK_MODEM_TIMER, 100000U) == 100000U);
	assert(REG(0x600AF004) == 0xA5000044U && REG(0x600AF018) == 0x4FU);
	assert(REG(0x600AF020) & (1U << 18));
	assert(SystemPeriphClockSet(ESP32_PCLK_MODEM_TIMER, 0) == 0);
	assert(SystemPeriphClockGet(ESP32_PCLK_MODEM_TIMER) == 100000U);
	REG(0x600AF018) |= 0x80U;
	Esp32ModemClockDisable();
	assert(REG(0x600AF018) == 0xC0U && REG(0x600AF020) == 0);
	assert(REG(0x600A9814) == 0x55U && REG(0x600B000C) == 0);
	assert(SystemPeriphClockGet(0) == 20000000U);
	TestModemTimerClock();
	Esp32PcrSystemInit(160000000U);
	assert(SystemCoreClock == 160000000U && s_RomMHz == 160U);
	assert(REG(0x60096118) == 0);
	assert(REG(0x6009611C) == (3U << 8));
	assert(REG(0x60096120) == (1U << 8));
	assert(SystemCoreClockGet() == 160000000U);
	Esp32PcrSystemInit(80000000U);
	assert(SystemCoreClock == 80000000U && s_RomMHz == 80U);
	assert(SystemCoreClockGet() == 80000000U);
	Esp32PcrSystemInit(120000000U);
	assert(SystemCoreClock == 120000000U && s_RomMHz == 120U);
	assert(SystemCoreClockGet() == 120000000U);
	Esp32PcrSystemInit(1U);
	assert(SystemCoreClockGet() == 40000000U);
	REG(0x60096110) = 2U << 16;
	REG(0x60096118) = 1;
	REG(0x6009611C) = 3;
	assert(SystemCoreClockGet() == 10000000U);
	assert(SystemPeriphClockGet(0) == 2500000U);
	Esp32PcrSystemInit(160000000U);
	assert(REG(0x60096110) == (2U << 16));
	assert(REG(0x60096118) == 1);
	assert(SystemCoreClock == 10000000U && s_RomMHz == 10U);
	REG(0x60096110) = 3U << 16;
	assert(SystemCoreClockGet() == 0);
	assert(SystemnsCycleFactor == 0 && SystemusCycleFactor == 0 && SystemmsCycleCnt == 0);
	assert(SystemPeriphClockGet(0) == 0);
	Esp32PcrSystemInit(160000000U);
	assert(SystemCoreClock == 0 && s_RomUpdates == 5U);
	// TG0 starts in flash-boot protection; TG1 also has normal WDT enabled.
	// Keep the reset pulse-length fields unchanged when disabling both.
	REG(0x60008048) = (1U << 14) | (1U << 15);
	REG(0x60009048) = (1U << 31) | (1U << 14) | (1U << 18);
	REG(0x600B1C1C) = 0x12C00000U;
	REG(0x600B1C00) = (1U << 31) | (1U << 12);
	REG(0x60096054) = 2;
	REG(0x60096000) = 0x12345678;
	REG(0x60096004) = 0x87654321;
	REG(0x60096064) = 0x11223344;
	Esp32PcrSystemInit(0);
	assert(REG(0x60008048) == (1U << 15));
	assert(REG(0x60009048) == (1U << 18));
	assert(REG(0x60008064) == 0);
	assert(REG(0x60009064) == 0);
	assert(REG(0x600B1C00) == 0);
	assert(REG(0x600B1C1C) == (0x12C00000U | (1U << 30)));
	assert(REG(0x600B1C18) == 0);
	assert(REG(0x600B1C20) == 0);
	assert(REG(0x60096054) == 1);
	assert(REG(0x60096000) == 0x12345678);
	assert(REG(0x60096004) == 0x87654321);
	assert(REG(0x60096064) == 0x11223344);
	puts("C6 clock and startup MMIO checks PASS");
}
