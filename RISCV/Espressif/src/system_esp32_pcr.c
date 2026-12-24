/**-------------------------------------------------------------------------
@file	system_esp32_pcr.c

@brief	Shared system initialisation for Espressif RISC-V chips with PCR

C6 and C5/C61 use different PCR CPU clock fields. C5/C61 retain the ROM
clock setup and decode the selected root and divider. Their SYSTIMER and
watchdog registers follow ESP-IDF v5.5.1 per-chip register definitions.
The older H2/H4 branches have not been validated by this bring-up.

Chip startup calls Esp32PcrSystemInit() for watchdog and SYSTIMER setup,
then installs the target trap entry. Generic ResetEntry calls
SystemCoreClockUpdate() before entering the application.

@author	Hoang Nguyen Hoan
@date	Mar. 5, 2026

@license

MIT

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
#include <stdint.h>
#include <stdbool.h>

#include "coredev/system_core_clock.h"
#include "idelay.h"
#if defined(ESP32C5) || defined(ESP32C6) || defined(ESP32C61)
#include "esp32xx.h"
#include "system_modem_esp32c6.h"
#endif

/*---------------------------------------------------------------------------
 * PCR - Peripheral Clock / Reset controller
 * Base address identical across C5, C6, H2, H4.
 *---------------------------------------------------------------------------*/
#define PCR_BASE                    0x60096000UL
#if defined(ESP32C5) || defined(ESP32C61)
#if defined(ESP32C5)
#define PCR_SYSCLK_OFFSET           0x110U
#define PCR_SYSTIMER_OFFSET         0x06CU
#else
#define PCR_SYSCLK_OFFSET           0x0E8U
#define PCR_SYSTIMER_OFFSET         0x058U
#endif
#define PCR_SYSCLK_CONF_REG         (*(volatile uint32_t *)(PCR_BASE + PCR_SYSCLK_OFFSET))
#define PCR_CPU_FREQ_CONF_REG       (*(volatile uint32_t *)(PCR_BASE + PCR_SYSCLK_OFFSET + 8U))
#define PCR_AHB_FREQ_CONF_REG       (*(volatile uint32_t *)(PCR_BASE + PCR_SYSCLK_OFFSET + 12U))
#define PCR_APB_FREQ_CONF_REG       (*(volatile uint32_t *)(PCR_BASE + PCR_SYSCLK_OFFSET + 16U))
#define PCR_SYSTIMER_CONF_REG       (*(volatile uint32_t *)(PCR_BASE + PCR_SYSTIMER_OFFSET))
#define PCR_SOC_CLK_SEL_Pos         16U
#elif defined(ESP32C6)
#define PCR_SYSCLK_CONF_REG         (*(volatile uint32_t *)(PCR_BASE + 0x110U))
#define PCR_CPU_FREQ_CONF_REG       (*(volatile uint32_t *)(PCR_BASE + 0x118U))
#define PCR_AHB_FREQ_CONF_REG       (*(volatile uint32_t *)(PCR_BASE + 0x11CU))
#define PCR_APB_FREQ_CONF_REG       (*(volatile uint32_t *)(PCR_BASE + 0x120U))
#define PCR_SYSTIMER_CONF_REG       (*(volatile uint32_t *)(PCR_BASE + 0x054U))
#define PCR_SOC_CLK_SEL_Pos         (16U)
#else
#define PCR_SYSCLK_CONF_REG         (*(volatile uint32_t *)(PCR_BASE + 0x000U))
#define PCR_CPU_FREQ_CONF_REG       (*(volatile uint32_t *)(PCR_BASE + 0x004U))
#define PCR_SYSTIMER_CONF_REG       (*(volatile uint32_t *)(PCR_BASE + 0x064U))

#define PCR_SOC_CLK_SEL_Pos         (20U)
#endif
#define PCR_SOC_CLK_SEL_Msk         (0x3UL << PCR_SOC_CLK_SEL_Pos)
#define PCR_SOC_CLK_XTAL            (0x0UL << PCR_SOC_CLK_SEL_Pos)
#define PCR_SOC_CLK_PLL             (0x1UL << PCR_SOC_CLK_SEL_Pos)
#define PCR_SOC_CLK_FOSC            (0x2UL << PCR_SOC_CLK_SEL_Pos)

/* CPU clock divider: field encodes (divisor - 1) */
#define PCR_CPU_HS_DIV_NUM_Pos      (8U)
#define PCR_CPU_HS_DIV_NUM_Msk      (0xFFUL << PCR_CPU_HS_DIV_NUM_Pos)

#if defined(ESP32C5) || defined(ESP32C6) || defined(ESP32C61)
#define PCR_SYSTIMER_CLK_EN         (1UL << 0)
#define PCR_SYSTIMER_RST_EN         (1UL << 1)
#else
#define PCR_SYSTIMER_CLK_EN         (1UL << 1)
#define PCR_SYSTIMER_RST_EN         (1UL << 0)
#endif

/*---------------------------------------------------------------------------
 * SYSTIMER - fixed 16 MHz, same base on C5/C6/H2/H4
 *---------------------------------------------------------------------------*/
#if defined(ESP32C5) || defined(ESP32C61)
#define SYSTIMER_BASE               0x6000A000UL
#else
#define SYSTIMER_BASE               0x60005000UL
#endif
#define SYSTIMER_CONF_REG           (*(volatile uint32_t *)(SYSTIMER_BASE + 0x000U))
#define SYSTIMER_TIMER_UNIT0_WORK_EN  (1UL << 30)
#define SYSTIMER_CLK_EN               (1UL << 31)

/*---------------------------------------------------------------------------
 * Timer Group WDTs - same base addresses on C5/C6/H2/H4
 *---------------------------------------------------------------------------*/
#define TIMG0_BASE                  0x60008000UL
#define TIMG0_WDTCONFIG0_REG        (*(volatile uint32_t *)(TIMG0_BASE + 0x0048U))
#define TIMG0_WDTFEED_REG           (*(volatile uint32_t *)(TIMG0_BASE + 0x0060U))
#define TIMG0_WDTWPROTECT_REG       (*(volatile uint32_t *)(TIMG0_BASE + 0x0064U))

#define TIMG1_BASE                  0x60009000UL
#define TIMG1_WDTCONFIG0_REG        (*(volatile uint32_t *)(TIMG1_BASE + 0x0048U))
#define TIMG1_WDTFEED_REG           (*(volatile uint32_t *)(TIMG1_BASE + 0x0060U))
#define TIMG1_WDTWPROTECT_REG       (*(volatile uint32_t *)(TIMG1_BASE + 0x0064U))

#define TIMG_WDT_WPROTECT_MAGIC     0x50D83AA1UL
#define TIMG_WDT_EN                 (1UL << 31)
#if defined(ESP32C5) || defined(ESP32C6) || defined(ESP32C61)
#define TIMG_WDT_FLASHBOOT_MOD_EN   (1UL << 14)
#else
#define TIMG_WDT_FLASHBOOT_MOD_EN   (1UL << 10)
#endif

/*---------------------------------------------------------------------------
 * LP Watchdog - RTC WDT and Super WDT
 *---------------------------------------------------------------------------*/
#define LP_WDT_BASE                 0x600B1C00UL
#define LP_WDT_RWDT_CONFIG0_REG     (*(volatile uint32_t *)(LP_WDT_BASE + 0x0000U))
#if defined(ESP32C5) || defined(ESP32C6) || defined(ESP32C61)
#define LP_WDT_RWDT_WPROTECT_REG    (*(volatile uint32_t *)(LP_WDT_BASE + 0x0018U))
#define LP_WDT_SWD_CONFIG_REG       (*(volatile uint32_t *)(LP_WDT_BASE + 0x001CU))
#define LP_WDT_SWD_WPROTECT_REG     (*(volatile uint32_t *)(LP_WDT_BASE + 0x0020U))
#define LP_WDT_SWD_DISABLE          (1UL << 30)
// LP watchdog key from the per-chip ESP-IDF v5.5.1 hal/lpwdt_ll.h.
#define LP_SWD_WPROTECT_MAGIC       0x50D83AA1UL
#else
#define LP_WDT_RWDT_WPROTECT_REG    (*(volatile uint32_t *)(LP_WDT_BASE + 0x001CU))
#define LP_WDT_SWD_CONFIG_REG       (*(volatile uint32_t *)(LP_WDT_BASE + 0x0020U))
#define LP_WDT_SWD_WPROTECT_REG     (*(volatile uint32_t *)(LP_WDT_BASE + 0x002CU))

#define LP_WDT_SWD_DISABLE          (1UL << 31)
#define LP_SWD_WPROTECT_MAGIC       0x50D83AA1UL
#endif

#define LP_WDT_WPROTECT_MAGIC       0x50D83AA1UL
#define LP_WDT_RWDT_EN              (1UL << 31)
#define LP_WDT_RWDT_FLASHBOOT_EN    (1UL << 12)

#if defined(ESP32C5) || defined(ESP32C6) || defined(ESP32C61)
#define MODEM_REG(Addr) (*(volatile uint32_t *)(uintptr_t)(Addr))
#if defined(ESP32C6)
#define MODEM_CLK_CONF MODEM_REG(0x600A9804U)
#define MODEM_CLK_MAP MODEM_REG(0x600A980CU)
#define MODEM_RESET MODEM_REG(0x600A9810U)
#define MODEM_CLK_CONF1 MODEM_REG(0x600A9814U)
#define MODEM_I2C_CLK MODEM_REG(0x600AF010U)
#define MODEM_I2C_160M 1U
#define MODEM_CAL_CLOCKS 0x1FFU
#else
// ESP-IDF v5.5.1 esp32c61 modem_syscon_reg.h and modem_clock.c. The analog
// I2C 160 MHz select is in the syscon clock register. FE 80M, 160M, APB,
// power detect, ADC and DAC with the PHY calibration Wi-Fi APB and BB 44M
// clocks are held with the shared front end, as ESP-IDF keeps them on.
// The C5 modem syscon, LP control and clock HAL are the same as the C61.
#define MODEM_CLK_CONF MODEM_REG(0x600A9C04U)
#define MODEM_CLK_MAP MODEM_REG(0x600A9C0CU)
#define MODEM_RESET MODEM_REG(0x600A9C10U)
#define MODEM_CLK_CONF1 MODEM_REG(0x600A9C14U)
#define MODEM_I2C_CLK MODEM_CLK_CONF
#define MODEM_I2C_160M (1U << 12)
#define MODEM_CAL_CLOCKS 0U
#endif
#define MODEM_LP_TIMER MODEM_REG(0x600AF004U)
#define MODEM_LP_CLOCK MODEM_REG(0x600AF018U)
#define MODEM_LP_CLOCK_MAP MODEM_REG(0x600AF020U)
#define MODEM_PMU_ACTIVE MODEM_REG(ESP32_PMU_BASE + 0x0CU)
#define MODEM_WIFIPWR_ACTIVE (1U << 18)
#define MODEM_WIFIPWR_EN (1U << 0)
#define MODEM_LP_TIMER_EN (1U << 3)
#define MODEM_LP_TIMER_XTAL (1U << 2)

/* C6 TRM chapter 16. The modem (master 4) fetches descriptors and packet
 * buffers through HP_APM M1. Direct boot leaves the default deny region
 * enabled. Reserve REE0 and region 1 for the modem's static SRAM only. */
// The C5 and C61 TEE and HP_APM registers used here have the C6 offsets
// and attribute bits (ESP-IDF v5.5.1 tee_reg.h, hp_apm_reg.h).
#define MODEM_MASTER_MODE MODEM_REG(ESP32_TEE_BASE + 0x10U)
#define HP_APM_FILTER MODEM_REG(ESP32_HP_APM_BASE)
#define HP_APM_REGION_START MODEM_REG(ESP32_HP_APM_BASE + 0x10U)
#define HP_APM_REGION_END MODEM_REG(ESP32_HP_APM_BASE + 0x14U)
#define HP_APM_REGION_ATTR MODEM_REG(ESP32_HP_APM_BASE + 0x18U)
#define HP_APM_PATHS MODEM_REG(ESP32_HP_APM_BASE + 0xC4U)
#define HP_APM_REGION1 (1U << 1)
#define HP_APM_REE0_RW 6U
#define MODEM_REE0 1U
#define MODEM_REE2 3U
#if defined(ESP32C6)
// ESP32-C6 soc/apm_defs.h, APM_MASTER_MASK_ALL
#define MODEM_SRAM_START 0x40810000U
#define MODEM_SRAM_END 0x40880000U
#define MODEM_APM_MASTERS 0x03CD007FU
#define MODEM_APM_MASTER_COUNT 26U
#elif defined(ESP32C5)
// ESP32-C5 soc/apm_defs.h, APM_MASTER_MASK_ALL
#define MODEM_SRAM_START 0x40808000U
#define MODEM_SRAM_END 0x40860000U
#define MODEM_APM_MASTERS 0x03CE017FU
#define MODEM_APM_MASTER_COUNT 26U
#else
// ESP32-C61 soc/apm_defs.h, APM_MASTER_MASK_ALL
#define MODEM_SRAM_START 0x40808000U
#define MODEM_SRAM_END 0x40850000U
#define MODEM_APM_MASTERS 0x018E0175U
#define MODEM_APM_MASTER_COUNT 25U
#endif

static bool s_ModemRam;

/* Restore only fields borrowed by the modem. A failed cold start must leave
 * the previous PMU policy and any already enabled clock gates intact. */
static struct {
	uint32_t Active;
	uint32_t Map;
	uint32_t LpMap;
	uint32_t I2c;
	uint32_t Lp;
	uint32_t Clk;
	uint32_t Clk1;
	uint32_t Rng;
	uint32_t Timer;
} s_Modem;

#define MODEM_RNG_CLOCK MODEM_REG(ESP32_LPPERI_BASE)
#define MODEM_RNG_ENABLE (1U << 24)
#define MODEM_ACTIVE_MAP 0x44444000U
#define MODEM_LP_ACTIVE_MAP 0x44400000U
#define MODEM_BT_CLOCKS 0x7E400000U
#if defined(ESP32C6)
#define MODEM_SHARED_FE_CLOCKS 0x1E000U
#define MODEM_BT_BB_CLOCKS 0x60000U
#else
#define MODEM_SHARED_FE_CLOCKS 0x38E404U
#define MODEM_BT_BB_CLOCKS 0x70000U
#endif
#if defined(ESP32C6)
#define MODEM_WIFI_CLOCKS 0x7FFU
#define MODEM_WIFI_RESET (1U << 10)
#else
// ESP-IDF v5.5.1 esp32c61 and esp32c5 modem_syscon_ll.h: Wi-Fi baseband 0x1FB,
// MAC and APB. The front end holds the baseband 44M (bit 2) and APB (bit 10)
// clocks.
#define MODEM_WIFI_CLOCKS 0x3FBU
#define MODEM_WIFI_RESET (1U << 9)
#endif
#define MODEM_CLIENT_BT 1U
#define MODEM_CLIENT_WIFI_PHY 2U
#define MODEM_CLIENT_WIFI_MAC 4U

static uint32_t s_ModemClients;
static uint32_t s_ModemCalibration;

#endif

/*---------------------------------------------------------------------------
 * IOsonata global clock state
 *---------------------------------------------------------------------------*/

uint32_t SystemCoreClock __attribute__((used)) = 80000000UL;
uint64_t SystemCoreClockPeriodus __attribute__((used)) = 80ULL;

// Delay factors of idelay.h for the 80 MHz default, IOsonataRiscvDelaySet
uint32_t SystemnsCycleFactor = 343597384UL;
uint32_t SystemusCycleFactor = 5242880UL;
uint32_t SystemmsCycleCnt = 80000UL;

/**
 * Default oscillator descriptor for 40 MHz XTAL targets (C6, C61). On the C5
 * it takes the 40 or 48 MHz crystal the chip detected at reset, at startup.
 * Override g_McuOsc in the application for H2 (32 MHz XTAL) or any
 * board that does not use the standard 40 MHz crystal.
 */
#if defined(ESP32C5)
// The default g_McuOsc is a weak alias of s_Esp32McuOsc. Startup sets the
// detected crystal in s_Esp32McuOsc, so an application g_McuOsc is kept. The
// assembler name keeps the alias valid where this file is built as C++.
static McuOsc_t s_Esp32McuOsc __asm__("s_Esp32McuOsc") = {
#else
__attribute__((weak))
McuOsc_t g_McuOsc = {
#endif
	.CoreOsc = {
		.Type     = OSC_TYPE_XTAL,
		.Freq     = 40000000UL,
		.Accuracy = 30,
		.LoadCap  = 0,
	},
	.LowPwrOsc = {
		.Type     = OSC_TYPE_RC,
#if defined(ESP32C6)
		.Freq     = 136000UL,
#else
		.Freq     = 32000UL,
#endif
		.Accuracy = 5000,
		.LoadCap  = 0,
	},
	.bUSBClk = false,
};
#if defined(ESP32C5)
extern McuOsc_t g_McuOsc __attribute__((weak, alias("s_Esp32McuOsc")));

// PCR_SYSCLK_CONF clk_xtal_freq [30:24]: the crystal in MHz, from
// EFUSE_XTAL_48M_SEL (ESP-IDF v5.5.1 esp32c5 clk_tree_ll.h)
static void Esp32XtalDefault(void)
{
	uint32_t mhz = (PCR_SYSCLK_CONF_REG >> 24) & 0x7FU;

	if (mhz == 40U || mhz == 48U)
	{
		s_Esp32McuOsc.CoreOsc.Freq = mhz * 1000000UL;
	}
}
#endif

extern unsigned long __data_start__;
void SystemCoreClockUpdate(void);
#if defined(ESP32C6)
// ROM entry is supplied by gcc_esp32c6.ld.
void Esp32RomClockUpdate(uint32_t CpuMHz);
#endif

/*---------------------------------------------------------------------------
 * Internal helpers
 *---------------------------------------------------------------------------*/

// The delay implementation uses the counter enabled by this port's startup.
uint32_t IOsonataRiscvCycle32(void)
{
	uint32_t count = 0U;
#if defined(__riscv)
	__asm volatile ("csrr %0, " RISCV_CYCLE_CSR : "=r"(count));
#endif
	return count;
}

static void DisableTimg0Wdt(void)
{
	TIMG0_WDTWPROTECT_REG = TIMG_WDT_WPROTECT_MAGIC;
	TIMG0_WDTFEED_REG     = 1U;
	TIMG0_WDTCONFIG0_REG &= ~(TIMG_WDT_EN | TIMG_WDT_FLASHBOOT_MOD_EN);
	TIMG0_WDTWPROTECT_REG = 0U;
}

static void DisableTimg1Wdt(void)
{
	TIMG1_WDTWPROTECT_REG = TIMG_WDT_WPROTECT_MAGIC;
	TIMG1_WDTFEED_REG     = 1U;
	TIMG1_WDTCONFIG0_REG &= ~(TIMG_WDT_EN | TIMG_WDT_FLASHBOOT_MOD_EN);
	TIMG1_WDTWPROTECT_REG = 0U;
}

static void DisableLpRtcWdt(void)
{
	LP_WDT_RWDT_WPROTECT_REG = LP_WDT_WPROTECT_MAGIC;
	LP_WDT_RWDT_CONFIG0_REG &= ~(LP_WDT_RWDT_EN | LP_WDT_RWDT_FLASHBOOT_EN);
	LP_WDT_RWDT_WPROTECT_REG = 0U;
}

static void DisableSuperWdt(void)
{
	LP_WDT_SWD_WPROTECT_REG = LP_SWD_WPROTECT_MAGIC;
	LP_WDT_SWD_CONFIG_REG  |= LP_WDT_SWD_DISABLE;
	LP_WDT_SWD_WPROTECT_REG = 0U;
}

static void EnableSysTimer(void)
{
	PCR_SYSTIMER_CONF_REG |=  PCR_SYSTIMER_CLK_EN;
	PCR_SYSTIMER_CONF_REG &= ~PCR_SYSTIMER_RST_EN;
	SYSTIMER_CONF_REG     |= (SYSTIMER_CLK_EN | SYSTIMER_TIMER_UNIT0_WORK_EN);
}

/*---------------------------------------------------------------------------
 * Esp32PcrSystemInit
 *
 * Shared boot sequence: disable WDTs, optionally switch CPU frequency,
 * enable SYSTIMER.  Does NOT touch mtvec.
 *
 * @param CpuHz  Target CPU frequency in Hz. C6 changes the CPU divider only
 *               when ROM left PLL selected. Other legacy PCR targets require
 *               ESP32_PLL_FREQ. Pass 0 to preserve the ROM clock setup.
 *---------------------------------------------------------------------------*/
void Esp32PcrSystemInit(uint32_t CpuHz)
{
#if defined(ESP32C6)
	uint32_t divider;
	uint32_t force;
#elif defined(ESP32_PLL_FREQ) && !defined(ESP32C5) && !defined(ESP32C61)
	uint32_t divisor;
	uint32_t r;
#endif

	DisableTimg0Wdt();
	DisableTimg1Wdt();
	DisableLpRtcWdt();
	DisableSuperWdt();
#if defined(ESP32C5)
	Esp32XtalDefault();
#endif

#if defined(ESP32C6)
	// Change only the CPU divider of an already running PLL. The ROM owns
	// PLL initialization; preserve the AHB, APB and flash clock settings.
	if (CpuHz != 0U && (PCR_SYSCLK_CONF_REG & PCR_SOC_CLK_SEL_Msk) == PCR_SOC_CLK_PLL)
	{
		if (CpuHz <= 60000000U)
		{
			divider = 3U;
			force = 0U;
		}
		else if (CpuHz <= 100000000U)
		{
			divider = 1U;
			force = 0U;
		}
		else
		{
			divider = 0U;
			force = CpuHz <= 140000000U ? 1UL << 16 : 0U;
		}
		PCR_CPU_FREQ_CONF_REG = (PCR_CPU_FREQ_CONF_REG &
			~(PCR_CPU_HS_DIV_NUM_Msk | (1UL << 16))) | (divider << 8) | force;
	}
#elif defined(ESP32_PLL_FREQ) && !defined(ESP32C5) && !defined(ESP32C61)
	if (CpuHz != 0U)
	{
		divisor = ESP32_PLL_FREQ / CpuHz;
		if (divisor < 1U)
		{
			divisor = 1U;
		}

		r = PCR_CPU_FREQ_CONF_REG & ~PCR_CPU_HS_DIV_NUM_Msk;
		PCR_CPU_FREQ_CONF_REG = r | (((divisor - 1U) << PCR_CPU_HS_DIV_NUM_Pos)
									 & PCR_CPU_HS_DIV_NUM_Msk);

		r = PCR_SYSCLK_CONF_REG & ~PCR_SOC_CLK_SEL_Msk;
		PCR_SYSCLK_CONF_REG = r | PCR_SOC_CLK_PLL;
	}
#else
	(void)CpuHz;
#endif

	EnableSysTimer();
#if defined(ESP32C6)
	SystemCoreClockUpdate();
	if (SystemCoreClockPeriodus != 0U)
	{
		Esp32RomClockUpdate((uint32_t)SystemCoreClockPeriodus);
	}
#endif
}

/*---------------------------------------------------------------------------
 * SystemCoreClockUpdate - reads PCR to determine actual running frequency.
 *---------------------------------------------------------------------------*/
#if defined(ESP32C5) || defined(ESP32C61)
static uint32_t Esp32PcrRootClock(void)
{
	uint32_t source;

	source = (PCR_SYSCLK_CONF_REG >> 16) & 3U;
	switch (source)
	{
		case 0:
			return g_McuOsc.CoreOsc.Freq;
		case 1:
			return 17500000UL;
		case 2:
			return 160000000UL;
#if defined(ESP32C5)
		case 3:
			return 240000000UL;
#endif
		default:
			return 0;
	}
}
#endif

void SystemCoreClockUpdate(void)
{
#if defined(ESP32C5) || defined(ESP32C61)
	SystemCoreClock = Esp32PcrRootClock() / ((PCR_CPU_FREQ_CONF_REG & 0xFFU) + 1U);
	SystemCoreClockPeriodus = (SystemCoreClock + 500000U) / 1000000U;
#elif defined(ESP32C6)
	uint32_t root = PCR_SYSCLK_CONF_REG;
	uint32_t cpu = PCR_CPU_FREQ_CONF_REG;
	uint32_t sel = (root & PCR_SOC_CLK_SEL_Msk) >> PCR_SOC_CLK_SEL_Pos;
	uint32_t divisor;
	uint32_t rc = g_McuOsc.CoreOsc.Type == OSC_TYPE_RC ?
		g_McuOsc.CoreOsc.Freq : 20000000UL;

	if (sel == 1U)
	{
		divisor = (((root >> 8) & 0xFFU) + 1U) * (((cpu >> 8) & 0xFFU) + 1U);
		if ((cpu & PCR_CPU_HS_DIV_NUM_Msk) == 0U && (cpu & (1UL << 16)) != 0U)
		{
			divisor = 4U;
		}
		SystemCoreClock = 480000000UL / divisor;
	}
	else
	{
		divisor = ((root & 0xFFU) + 1U) * ((cpu & 0xFFU) + 1U);
		SystemCoreClock = sel == 3U ? 0U :
			(sel == 2U ? rc : 40000000UL) / divisor;
	}
	SystemCoreClockPeriodus = (SystemCoreClock + 500000U) / 1000000U;
#else
	uint32_t sel = (PCR_SYSCLK_CONF_REG & PCR_SOC_CLK_SEL_Msk) >> PCR_SOC_CLK_SEL_Pos;
	uint32_t div_n;

	switch (sel)
	{
		case 0U: /* XTAL */
			SystemCoreClock = g_McuOsc.CoreOsc.Freq;
			break;

		case 1U: /* PLL */
		{
			div_n = (PCR_CPU_FREQ_CONF_REG & PCR_CPU_HS_DIV_NUM_Msk)
							  >> PCR_CPU_HS_DIV_NUM_Pos;
#if defined(ESP32_PLL_FREQ)
			SystemCoreClock = (uint32_t)(ESP32_PLL_FREQ / (div_n + 1U));
#else
			SystemCoreClock = 480000000UL / (div_n + 1U);   /* C5/C6 safe default */
#endif
			break;
		}

		case 2U: /* FOSC internal RC ~17.5 MHz */
			SystemCoreClock = 17500000UL;
			break;

		default:
			SystemCoreClock = 80000000UL;
			break;
	}

	SystemCoreClockPeriodus = (SystemCoreClock + 500000U) / 1000000U;
#endif
	IOsonataRiscvDelaySet(SystemCoreClock);
}

/*---------------------------------------------------------------------------
 * IOsonata system_core_clock.h stubs
 *---------------------------------------------------------------------------*/

uint32_t SystemCoreClockGet(void)
{
	SystemCoreClockUpdate();
	return SystemCoreClock;
}

#if defined(ESP32C5) || defined(ESP32C6) || defined(ESP32C61)
void Esp32C6ModemRamDisable(void)
{
	if (s_ModemRam)
	{
		HP_APM_FILTER &= ~HP_APM_REGION1;
		MODEM_MASTER_MODE = MODEM_REE2;
		HP_APM_REGION_ATTR = 0;
		HP_APM_REGION_START = 0;
		HP_APM_REGION_END = UINT32_MAX;
		s_ModemRam = false;
	}
}

bool Esp32C6ModemRamEnable(uintptr_t Start, uint32_t Size)
{
	uint32_t end;
	unsigned i;

	if (!Size || Start < MODEM_SRAM_START || Start >= MODEM_SRAM_END || Size > MODEM_SRAM_END - Start)
	{
		return false;
	}
	end = Start + Size - 1U;
	/* A previous boot stage may already permit modem DMA. */
	if (!(HP_APM_PATHS & (1U << 1)) || MODEM_MASTER_MODE == 0)
	{
		return true;
	}
	if (MODEM_MASTER_MODE == MODEM_REE0 && (HP_APM_FILTER & HP_APM_REGION1) &&
		HP_APM_REGION_START == Start && HP_APM_REGION_END == end &&
		HP_APM_REGION_ATTR == HP_APM_REE0_RW)
	{
		return true;
	}
	/* Never repurpose another user's region or grant access to a master
	 * already using REE0. Only configure the reset policy. */
	if (MODEM_MASTER_MODE != MODEM_REE2 || HP_APM_FILTER != 1U ||
		MODEM_REG(ESP32_HP_APM_BASE + 0x0CU) || HP_APM_REGION_ATTR ||
		HP_APM_REGION_START || HP_APM_REGION_END != UINT32_MAX)
	{
		return false;
	}
	for (i = 0; i < MODEM_APM_MASTER_COUNT; i++)
	{
		if ((MODEM_APM_MASTERS & (1U << i)) && MODEM_REG(ESP32_TEE_BASE + 4U * i) == MODEM_REE0)
		{
			return false;
		}
	}
	HP_APM_REGION_START = Start;
	HP_APM_REGION_END = end;
	HP_APM_REGION_ATTR = HP_APM_REE0_RW;
	s_ModemRam = true;
	if (HP_APM_REGION_START == Start && HP_APM_REGION_END == end &&
		HP_APM_REGION_ATTR == HP_APM_REE0_RW)
	{
		MODEM_MASTER_MODE = MODEM_REE0;
		HP_APM_FILTER |= HP_APM_REGION1;
		if (MODEM_MASTER_MODE == MODEM_REE0 && (HP_APM_FILTER & HP_APM_REGION1))
		{
			return true;
		}
	}
	Esp32C6ModemRamDisable();
	return false;
}

#if defined(ESP32C6)
uint32_t Esp32C6Revision(void)
{
	uint32_t rev = MODEM_REG(ESP32_EFUSE_BASE + 0x50U);

	return ((rev >> 22) & 3U) * 100U + ((rev >> 18) & 15U);
}
#endif

static void ModemFieldSet(volatile uint32_t *pReg, uint32_t Mask, uint32_t Value)
{
	*pReg = (*pReg & ~Mask) | (Value & Mask);
}

static void ModemPmuUpdate(void)
{
	MODEM_REG(ESP32_PMU_BASE + 0xDCU) = 1U << 31;
	MODEM_REG(ESP32_PMU_BASE + 0xD0U) = 1U << 28;
}

static void ModemClockEnable(uint32_t Client)
{
	if (s_ModemClients)
	{
		s_ModemClients |= Client;
		return;
	}
	s_ModemClients = Client;
	s_Modem.Active = MODEM_PMU_ACTIVE;
	s_Modem.Map = MODEM_CLK_MAP;
	s_Modem.LpMap = MODEM_LP_CLOCK_MAP;
	s_Modem.I2c = MODEM_I2C_CLK;
	s_Modem.Lp = MODEM_LP_CLOCK;
	s_Modem.Clk = MODEM_CLK_CONF;
	s_Modem.Clk1 = MODEM_CLK_CONF1;
	s_Modem.Rng = MODEM_RNG_CLOCK;
	s_Modem.Timer = MODEM_LP_TIMER;

	/* PMU code 2 selects the active state. Preserve sleep policies. */
	ModemFieldSet(&MODEM_PMU_ACTIVE, 3U << 30, 2U << 30);
	MODEM_CLK_MAP |= MODEM_ACTIVE_MAP;
	MODEM_LP_CLOCK_MAP |= MODEM_LP_ACTIVE_MAP;
	ModemPmuUpdate();

	/* Shared analog I2C, coexistence and radio front end. */
	MODEM_I2C_CLK |= MODEM_I2C_160M;
	MODEM_LP_CLOCK |= 6U;
	MODEM_CLK_CONF1 |= MODEM_SHARED_FE_CLOCKS;
	MODEM_RNG_CLOCK |= MODEM_RNG_ENABLE;
}

static void ModemCalibrationEnd(uint32_t Client)
{
	uint32_t clocks;

	s_ModemCalibration &= ~Client;
	clocks = s_Modem.Clk1;
	if (s_ModemCalibration || (s_ModemClients & MODEM_CLIENT_WIFI_MAC))
	{
		clocks |= MODEM_CAL_CLOCKS;
	}
	ModemFieldSet(&MODEM_CLK_CONF1, MODEM_CAL_CLOCKS, clocks);
}

static void ModemClockDisable(uint32_t Client)
{
	s_ModemClients &= ~Client;
	if (s_ModemClients)
	{
		return;
	}
	ModemFieldSet(&MODEM_RNG_CLOCK, MODEM_RNG_ENABLE, s_Modem.Rng);
	ModemFieldSet(&MODEM_CLK_CONF1, MODEM_SHARED_FE_CLOCKS, s_Modem.Clk1);
	ModemFieldSet(&MODEM_LP_CLOCK, 6U | MODEM_WIFIPWR_EN, s_Modem.Lp);
	ModemFieldSet(&MODEM_I2C_CLK, MODEM_I2C_160M, s_Modem.I2c);
	ModemFieldSet(&MODEM_LP_CLOCK_MAP, MODEM_LP_ACTIVE_MAP | MODEM_WIFIPWR_ACTIVE, s_Modem.LpMap);
	ModemFieldSet(&MODEM_CLK_MAP, MODEM_ACTIVE_MAP, s_Modem.Map);
	ModemFieldSet(&MODEM_PMU_ACTIVE, 3U << 30, s_Modem.Active);
	ModemPmuUpdate();
}

void Esp32ModemClockEnable(void)
{
	ModemClockEnable(MODEM_CLIENT_BT);
	s_ModemCalibration |= MODEM_CLIENT_BT;
	MODEM_CLK_CONF |= MODEM_BT_CLOCKS;
	MODEM_CLK_CONF1 |= MODEM_BT_BB_CLOCKS | MODEM_CAL_CLOCKS;
}

void Esp32C6ModemCalibrationEnd(void)
{
	ModemCalibrationEnd(MODEM_CLIENT_BT);
}

void Esp32ModemClockDisable(void)
{
	if (!(s_ModemClients & MODEM_CLIENT_BT))
	{
		return;
	}
	ModemCalibrationEnd(MODEM_CLIENT_BT);
	ModemFieldSet(&MODEM_LP_TIMER, 0xFFFFU, s_Modem.Timer);
	ModemFieldSet(&MODEM_CLK_CONF, MODEM_BT_CLOCKS, s_Modem.Clk);
	ModemFieldSet(&MODEM_CLK_CONF1, MODEM_BT_BB_CLOCKS, s_Modem.Clk1);
	ModemFieldSet(&MODEM_LP_CLOCK, MODEM_LP_TIMER_EN, s_Modem.Lp);
	if (!(s_ModemClients & (MODEM_CLIENT_WIFI_MAC | MODEM_CLIENT_WIFI_PHY)))
	{
		ModemFieldSet(&MODEM_LP_CLOCK, MODEM_WIFIPWR_EN, s_Modem.Lp);
		ModemFieldSet(&MODEM_LP_CLOCK_MAP, MODEM_WIFIPWR_ACTIVE, s_Modem.LpMap);
	}
	ModemClockDisable(MODEM_CLIENT_BT);
}

#if defined(ESP32C6) || defined(ESP32C61) || defined(ESP32C5)
void Esp32C6WifiPhyClockEnable(void)
{
	ModemClockEnable(MODEM_CLIENT_WIFI_PHY);
	s_ModemCalibration |= MODEM_CLIENT_WIFI_PHY;
	MODEM_CLK_CONF1 |= MODEM_CAL_CLOCKS;
}

void Esp32C6WifiPhyCalibrationEnd(void)
{
	ModemCalibrationEnd(MODEM_CLIENT_WIFI_PHY);
}

void Esp32C6WifiPhyClockDisable(void)
{
	if (s_ModemClients & MODEM_CLIENT_WIFI_PHY)
	{
		ModemCalibrationEnd(MODEM_CLIENT_WIFI_PHY);
		ModemClockDisable(MODEM_CLIENT_WIFI_PHY);
	}
}

void Esp32C6WifiClockEnable(void)
{
	ModemClockEnable(MODEM_CLIENT_WIFI_MAC);
	/* ESP-IDF enables WIFIPWR separately during system startup. Direct
	 * Boot must supply it with the Wi-Fi MAC/BB clocks. ECO1 also shares
	 * this gate with the Bluetooth timer path. */
	MODEM_LP_CLOCK_MAP |= MODEM_WIFIPWR_ACTIVE;
	MODEM_LP_CLOCK |= MODEM_WIFIPWR_EN;
	MODEM_CLK_CONF1 |= MODEM_WIFI_CLOCKS;
}

void Esp32C6WifiClockDisable(void)
{
	uint32_t clocks;

	if (!(s_ModemClients & MODEM_CLIENT_WIFI_MAC))
	{
		return;
	}
	clocks = s_Modem.Clk1;
	if (s_ModemCalibration)
	{
		clocks |= MODEM_CAL_CLOCKS;
	}
	ModemFieldSet(&MODEM_CLK_CONF1, MODEM_WIFI_CLOCKS, clocks);
	ModemClockDisable(MODEM_CLIENT_WIFI_MAC);
}

void Esp32C6WifiReset(void)
{
	MODEM_RESET |= MODEM_WIFI_RESET;
	MODEM_RESET &= ~MODEM_WIFI_RESET;
}
#endif

void Esp32C6ModemReset(bool ColdStart)
{
	uint32_t mask = ColdStart ? (3U << 15) | (3U << 29) : (1U << 16) | (1U << 18);

	MODEM_RESET |= mask;
	MODEM_RESET &= ~mask;
}

// ESP-IDF v5.5.1 esp_bt_rtc_slow_clk_select. C6 ECO0, C61 and C5 take XTAL
// directly. Later C6 revisions use the 500 kHz WIFIPWR path behind the
// XTAL selector. ESP-IDF divides 48 MHz on the C5; the divider here comes
// from the board crystal (40 or 48 MHz).
static uint32_t ModemTimerClockGet(void)
{
	uint32_t cfg = MODEM_LP_TIMER;
	uint32_t source = Esp32XtalClockGet();

	if (!(MODEM_LP_CLOCK & MODEM_LP_TIMER_EN) || (cfg & 15U) != MODEM_LP_TIMER_XTAL)
	{
		return 0;
	}
#if defined(ESP32C6)
	if (Esp32C6Revision())
	{
		if (!(MODEM_LP_CLOCK & MODEM_WIFIPWR_EN) || !(MODEM_LP_CLOCK_MAP & MODEM_WIFIPWR_ACTIVE))
		{
			return 0;
		}
		source = 500000U;
	}
#endif
	return source / (((cfg >> 4) & 0xFFFU) + 1U);
}

static uint32_t ModemTimerClockSet(uint32_t Freq)
{
#if defined(ESP32C6)
	bool wifiPwr = Esp32C6Revision() != 0;
#else
	bool wifiPwr = false;
#endif
	uint32_t source = wifiPwr ? 500000U : Esp32XtalClockGet();
	uint32_t divider;
	uint64_t above;
	uint64_t below;

	if (!Freq || !source)
	{
		return 0;
	}
	divider = source / Freq;
	if (divider == 0U)
	{
		divider = 1U;
	}
	else if (divider >= 4096U)
	{
		divider = 4096U;
	}
	else
	{
		// Compare output-frequency errors of the two adjacent dividers.
		// Cross multiplication keeps fractional Hz; a tie uses the higher rate.
		above = source - (uint64_t)Freq * divider;
		below = (uint64_t)Freq * (divider + 1U) - source;
		if (above * (divider + 1U) > below * divider)
		{
			divider++;
		}
	}
	if (wifiPwr)
	{
		MODEM_LP_CLOCK_MAP |= MODEM_WIFIPWR_ACTIVE;
		MODEM_LP_CLOCK |= MODEM_WIFIPWR_EN;
	}
	MODEM_LP_TIMER = (MODEM_LP_TIMER & ~0xFFFFU) | ((divider - 1U) << 4) | MODEM_LP_TIMER_XTAL;
	MODEM_LP_CLOCK |= MODEM_LP_TIMER_EN;
	return ModemTimerClockGet();
}
#endif

uint32_t SystemPeriphClockGet(int Idx)
{
#if defined(ESP32C5) || defined(ESP32C61)
	if (Idx == ESP32_PCLK_MODEM_TIMER)
	{
		return ModemTimerClockGet();
	}
	if (Idx != 0)
	{
		return 0;
	}
	return Esp32PcrRootClock() / ((PCR_AHB_FREQ_CONF_REG & 0xFFU) + 1U) /
		(((PCR_APB_FREQ_CONF_REG >> 8) & 0xFFU) + 1U);
#elif defined(ESP32C6)
	uint32_t root;
	uint32_t source;
	uint32_t divisor;
	uint32_t ahb;
	uint32_t rc;

	if (Idx == ESP32_PCLK_MODEM_TIMER)
	{
		return ModemTimerClockGet();
	}
	if (Idx != 0)
	{
		return 0;
	}
	root = PCR_SYSCLK_CONF_REG;
	source = (root & PCR_SOC_CLK_SEL_Msk) >> PCR_SOC_CLK_SEL_Pos;
	ahb = PCR_AHB_FREQ_CONF_REG;
	if (source == 1U)
	{
		divisor = (((root >> 8) & 0xFFU) + 1U) * (((ahb >> 8) & 0xFFU) + 1U);
		root = 480000000UL;
	}
	else if (source == 0U || source == 2U)
	{
		divisor = ((root & 0xFFU) + 1U) * ((ahb & 0xFFU) + 1U);
		rc = g_McuOsc.CoreOsc.Type == OSC_TYPE_RC ?
			g_McuOsc.CoreOsc.Freq : 20000000UL;
		root = source == 0U ? 40000000UL : rc;
	}
	else
	{
		return 0;
	}
	return root / divisor / (((PCR_APB_FREQ_CONF_REG >> 8) & 0xFFU) + 1U);
#else
	(void)Idx;
	return SystemCoreClock;
#endif
}

// APB feeds several devices. A request reports the current bus rate.
uint32_t SystemPeriphClockSet(int Idx, uint32_t Freq)
{
#if defined(ESP32C5) || defined(ESP32C6) || defined(ESP32C61)
	if (Idx == ESP32_PCLK_MODEM_TIMER)
	{
		return ModemTimerClockSet(Freq);
	}
#endif
	return Freq == 0U ? 0U : SystemPeriphClockGet(Idx);
}

#if !defined(ESP32C6)
bool SystemCoreClockSelect(OSC_TYPE ClkSrc, uint32_t OscFreq)
{
	(void)ClkSrc;
	(void)OscFreq;
	return false;
}

bool SystemLowFreqClockSelect(OSC_TYPE ClkSrc, uint32_t OscFreq)
{
	(void)ClkSrc;
	(void)OscFreq;
	return false;
}

void SystemOscInit(void)
{
}
#endif

void *SystemRamStart(void)
{
	return (void *)&__data_start__;
}
