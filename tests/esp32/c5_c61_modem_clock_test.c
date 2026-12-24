/**-------------------------------------------------------------------------
@file	c5_c61_modem_clock_test.c
@brief	Host MMIO checks for the C5 and C61 modem clocks, reset, timer and DMA window.

Expected values follow ESP-IDF v5.5.1 esp32c5 and esp32c61
modem_syscon_struct.h, modem_lpcon_struct.h, tee_reg.h, hp_apm_reg.h and
apm_defs.h. Build with -DESP32C5 or -DESP32C61.

@license MIT
Copyright (c) 2026, I-SYST inc., all rights reserved.
----------------------------------------------------------------------------*/
#include <assert.h>
#include <stdint.h>
#include <sys/mman.h>
#include <stdio.h>
#include "RISCV/Espressif/src/system_esp32_pcr.c"
unsigned long __data_start__;
#define REG(a) (*(volatile uint32_t *)(uintptr_t)(a))

// Modem syscon at 0x600A9C00, modem lpcon at 0x600AF000
#define SYSCON_CLK_CONF		0x600A9C04U
#define SYSCON_POWER_ST		0x600A9C0CU
#define SYSCON_RST_CONF		0x600A9C10U
#define SYSCON_CLK_CONF1	0x600A9C14U
#define LPCON_LP_TIMER		0x600AF004U
#define LPCON_SRC_CLK		0x600AF010U
#define LPCON_CLK_CONF		0x600AF018U
#define LPCON_POWER_ST		0x600AF020U
#define PMU_ACTIVE_ICG_MODEM	0x600B000CU
#define LPPERI_CLK_EN		0x600B2800U

// clk_conf: etm 22, modem_sec_ecb 25, ccm 26, bah 27, apb 28, sec 29, ble_timer 30
#define BT_CLOCKS	((1U << 22) | (1U << 25) | (1U << 26) | (1U << 27) | (1U << 28) | (1U << 29) | (1U << 30))
// clk_conf: clk_i2c_mst_sel_160m 12
#define I2C_160M	(1U << 12)
// clk_conf1: bt_apb 16, btbb 17, btmac 18
#define BT_BB_CLOCKS	((1U << 16) | (1U << 17) | (1U << 18))
// clk_conf1: fe_80m 13, fe_160m 14, fe_apb 15, fe_pwdet_adc 19, fe_adc 20,
// fe_dac 21, PHY calibration wifibb_44m 2 and wifi_apb 10
#define FE_CLOCKS	((1U << 13) | (1U << 14) | (1U << 15) | (1U << 19) | (1U << 20) | \
	(1U << 21) | (1U << 2) | (1U << 10))

#if defined(ESP32C5)
// 384 KB SRAM; master 7 is outside APM_MASTER_MASK_ALL 0x03CE017F
#define SRAM_END		0x40860000U
#define NOT_MASTER_MODE	0x6009801CU
#elif defined(ESP32C61)
// 320 KB SRAM; master 25 is outside APM_MASTER_MASK_ALL 0x018E0175
#define SRAM_END		0x40850000U
#define NOT_MASTER_MODE	0x60098064U
#else
#error "Build with -DESP32C5 or -DESP32C61"
#endif

static const struct {
	uint32_t Request;
	uint32_t Rate;
	uint32_t Divider;
} s_ModemTimerCases[] = {
	{1U, 9765U, 4096U},
	{100000U, 100000U, 400U},
	{28000000U, 20000000U, 2U},
	{29999999U, 20000000U, 2U},
	{30000000U, 40000000U, 1U},
	{40000000U, 40000000U, 1U},
	{UINT32_MAX, 40000000U, 1U},
};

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
	// Below the RAM region, past the SRAM end and across it
	assert(!Esp32C6ModemRamEnable(0x40800000U, size));
	assert(!Esp32C6ModemRamEnable(SRAM_END, size));
	assert(!Esp32C6ModemRamEnable(SRAM_END - size + 0x1000U, size));
	// Master 24 (GDMA ADC) in REE0, inside APM_MASTER_MASK_ALL
	REG(0x60098060U) = 1U;
	assert(!Esp32C6ModemRamEnable(start, size));
	assert(REG(0x60098010U) == 3U && REG(0x60099000U) == 1U);
	REG(0x60098060U) = 3U;
#if defined(ESP32C5)
	// Master 25 is a C5 master, not a C61 one
	REG(0x60098064U) = 1U;
	assert(!Esp32C6ModemRamEnable(start, size));
	REG(0x60098064U) = 3U;
#endif
	// A master outside the mask is ignored
	REG(NOT_MASTER_MODE) = 1U;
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
	REG(NOT_MASTER_MODE) = 0;
	// The last SRAM block is accepted
	assert(Esp32C6ModemRamEnable(SRAM_END - size, size));
	Esp32C6ModemRamDisable();
}

static void TestModemClocks(void)
{
	REG(SYSCON_CLK_CONF) = 0x5U;
	REG(SYSCON_CLK_CONF1) = 0x1U;
	REG(SYSCON_POWER_ST) = 0x11U;
	REG(LPCON_LP_TIMER) = 0xA5000000U;
	REG(LPCON_SRC_CLK) = 0x2U;
	REG(LPCON_CLK_CONF) = 0x40U;
	REG(LPCON_POWER_ST) = 0x80U;
	REG(PMU_ACTIVE_ICG_MODEM) = 0x1234U;
	REG(LPPERI_CLK_EN) = 0;
	Esp32ModemClockEnable();
	assert(REG(SYSCON_CLK_CONF) == (0x5U | BT_CLOCKS | I2C_160M));
	assert(REG(SYSCON_CLK_CONF1) == (0x1U | BT_BB_CLOCKS | FE_CLOCKS));
	assert(REG(SYSCON_POWER_ST) == (0x11U | 0x44444000U));
	assert(REG(LPCON_CLK_CONF) == 0x46U);
	assert(REG(LPCON_POWER_ST) == (0x80U | 0x44400000U));
	assert(REG(PMU_ACTIVE_ICG_MODEM) == (0x1234U | (2U << 30)));
	assert(REG(LPPERI_CLK_EN) == (1U << 24));
	// The modem source clock register is not the analog I2C select
	assert(REG(LPCON_SRC_CLK) == 0x2U);
	// The PHY calibration clocks stay on with the front end
	Esp32C6ModemCalibrationEnd();
	assert(REG(SYSCON_CLK_CONF1) == (0x1U | BT_BB_CLOCKS | FE_CLOCKS));
	assert(SystemPeriphClockSet(ESP32_PCLK_MODEM_TIMER, 100000U) == 100000U);
	assert(REG(LPCON_LP_TIMER) == (0xA5000004U | (399U << 4)));
	assert(REG(LPCON_CLK_CONF) == 0x4EU);
	// No WIFIPWR path on C5 and C61
	assert(!(REG(LPCON_POWER_ST) & (1U << 18)));
	assert(SystemPeriphClockGet(ESP32_PCLK_MODEM_TIMER) == 100000U);
	Esp32ModemClockDisable();
	assert(REG(SYSCON_CLK_CONF) == 0x5U && REG(SYSCON_CLK_CONF1) == 0x1U);
	assert(REG(SYSCON_POWER_ST) == 0x11U);
	assert(REG(LPCON_LP_TIMER) == 0xA5000000U);
	assert(REG(LPCON_CLK_CONF) == 0x40U && REG(LPCON_POWER_ST) == 0x80U);
	assert(REG(PMU_ACTIVE_ICG_MODEM) == 0x1234U && REG(LPPERI_CLK_EN) == 0);
	assert(SystemPeriphClockGet(ESP32_PCLK_MODEM_TIMER) == 0);
}

static void TestModemTimerClock(void)
{
	uint32_t timer;
	unsigned i;

	for (i = 0; i < sizeof(s_ModemTimerCases) / sizeof(s_ModemTimerCases[0]); i++)
	{
		REG(LPCON_LP_TIMER) = 0xA5000000U;
		REG(LPCON_CLK_CONF) = 0x40U;
		REG(LPCON_POWER_ST) = 0x80U;
		Esp32ModemClockEnable();
		Esp32C6ModemCalibrationEnd();
		assert(SystemPeriphClockSet(ESP32_PCLK_MODEM_TIMER, s_ModemTimerCases[i].Request) ==
			s_ModemTimerCases[i].Rate);
		assert(SystemPeriphClockGet(ESP32_PCLK_MODEM_TIMER) == s_ModemTimerCases[i].Rate);
		timer = 0xA5000004U | ((s_ModemTimerCases[i].Divider - 1U) << 4);
		assert(REG(LPCON_LP_TIMER) == timer);
		assert(REG(LPCON_CLK_CONF) == 0x4EU);
		assert(SystemPeriphClockSet(ESP32_PCLK_MODEM_TIMER, 0) == 0);
		assert(REG(LPCON_LP_TIMER) == timer);
		Esp32ModemClockDisable();
		assert(REG(LPCON_LP_TIMER) == 0xA5000000U);
		assert(REG(LPCON_CLK_CONF) == 0x40U && REG(LPCON_POWER_ST) == 0x80U);
	}
	// The divider follows the board crystal: 48 MHz / 480
	g_McuOsc.CoreOsc.Freq = 48000000U;
	Esp32ModemClockEnable();
	assert(SystemPeriphClockSet(ESP32_PCLK_MODEM_TIMER, 100000U) == 100000U);
	assert(REG(LPCON_LP_TIMER) == (0xA5000004U | (479U << 4)));
	Esp32ModemClockDisable();
	g_McuOsc.CoreOsc.Freq = 40000000U;
}

// Each reset bit is set then cleared. On plain memory only the clear is seen.
static void TestModemReset(void)
{
	// rst_btmac_apb 15, rst_btmac 16, rst_modem_sec 29, rst_ble_timer 30
	REG(SYSCON_RST_CONF) = UINT32_MAX;
	Esp32C6ModemReset(true);
	assert(REG(SYSCON_RST_CONF) == ~((3U << 15) | (3U << 29)));
	// rst_btmac 16, rst_btbb 18
	REG(SYSCON_RST_CONF) = UINT32_MAX;
	Esp32C6ModemReset(false);
	assert(REG(SYSCON_RST_CONF) == ~((1U << 16) | (1U << 18)));
}

int main(void)
{
	void *mem = mmap((void *)0x60000000, 0xC0000, PROT_READ | PROT_WRITE,
		MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
	assert(mem != MAP_FAILED);
	TestModemRam();
	TestModemClocks();
	TestModemTimerClock();
	TestModemReset();
#if defined(ESP32C5)
	puts("c5 modem clock test passed");
#else
	puts("c61 modem clock test passed");
#endif
	return 0;
}
