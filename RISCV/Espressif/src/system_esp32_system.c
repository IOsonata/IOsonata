/**-------------------------------------------------------------------------
@file	system_esp32_system.c

@brief	Shared system initialisation for Espressif RISC-V chips with SYSTEM
        peripheral clock controller

Covers Espressif RISC-V targets that use the legacy SYSTEM (not PCR)
peripheral for clock and reset control:

    ESP32-C3

Clock architecture (ESP32-C3 TRM Rev 0.4 section 7, verified against ESP-IDF
v5.3 hal/esp32c3 clk_tree_ll.h):
  XTAL  :  40 MHz
  PLL   : 480 MHz raw, divided to 80 MHz or 160 MHz at the CPU mux
  FOSC  :  ~17.5 MHz internal RC ("RC_FAST")

CPU clock is selected by TWO independent register fields:

  SYSCLK_CONF.SOC_CLK_SEL    (offset 0x058, bits [11:10]) - source family
       0 = XTAL       1 = PLL       2 = RC_FAST       3 = (invalid)

  CPU_PER_CONF.CPUPERIOD_SEL (offset 0x008, bits  [1:0])  - PLL tap
       0 = 80 MHz     1 = 160 MHz   (only meaningful when SOC_CLK_SEL = 1)

Startup sets the CPU tap only when SOC_CLK_SEL already selects PLL. It leaves
the source, XTAL/RC divider and peripheral clocks unchanged.

C3 startup selects its performance frequency from g_McuOsc.
C3 selects the 80 MHz CPU tap by default or 160 MHz when requested, provided
ROM left the PLL selected. Other root-clock selections and their dividers are
preserved.

Chip-specific system_espXXXX.c files call Esp32SystemInit() then install
the trap handler into mtvec.

NOT used by ESP32-C5, ESP32-C6, ESP32-H2, ESP32-H4 - those use PCR and
call Esp32PcrSystemInit() from system_esp32_pcr.c.

@author	Hoang Nguyen Hoan
@date	Mar. 6, 2026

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
#include "esp32xx.h"
#include "system_modem_esp32.h"

/*---------------------------------------------------------------------------
 * SYSTEM - Clock and reset controller for CLINT-based ESP32 targets
 * ESP32-C3 TRM Rev 0.4, section 7 (System Configuration)
 * Base address: 0x600C0000
 *---------------------------------------------------------------------------*/
#define SYSTEM_BASE                 0x600C0000UL
#define SYSTEM_CPU_PER_CONF_REG     (*(volatile uint32_t *)(SYSTEM_BASE + 0x008U))
#define SYSTEM_SYSCLK_CONF_REG      (*(volatile uint32_t *)(SYSTEM_BASE + 0x058U))

/* SYSCLK_CONF.SOC_CLK_SEL [11:10] - clock SOURCE FAMILY only (verified
 * against ESP-IDF v5.3 components/hal/esp32c3/include/hal/clk_tree_ll.h
 * clk_ll_cpu_set_src).  Value 2 is RC_FAST (~17.5 MHz), NOT 160 MHz PLL.
 * Value 3 is reserved/invalid. */
#define SYSTEM_SOC_CLK_SEL_Pos      (10U)
#define SYSTEM_SOC_CLK_SEL_Msk      (0x3UL << SYSTEM_SOC_CLK_SEL_Pos)
#define SYSTEM_SOC_CLK_SEL_XTAL     (0x0UL << SYSTEM_SOC_CLK_SEL_Pos)  /* 40 MHz XTAL      */
#define SYSTEM_SOC_CLK_SEL_PLL      (0x1UL << SYSTEM_SOC_CLK_SEL_Pos)  /* PLL (80 or 160) */
#define SYSTEM_SOC_CLK_SEL_RC_FAST  (0x2UL << SYSTEM_SOC_CLK_SEL_Pos)  /* ~17.5 MHz RC     */

/* CPU_PER_CONF.CPUPERIOD_SEL [1:0] - selects the PLL tap when source is PLL.
 * 0 -> 80 MHz, 1 -> 160 MHz.  Independent of SOC_CLK_SEL.  Per IDF
 * clk_ll_cpu_set_freq_mhz_from_pll. */
#define SYSTEM_CPUPERIOD_SEL_Pos    (0U)
#define SYSTEM_CPUPERIOD_SEL_Msk    (0x3UL << SYSTEM_CPUPERIOD_SEL_Pos)
#define SYSTEM_CPUPERIOD_SEL_80M    (0x0UL << SYSTEM_CPUPERIOD_SEL_Pos)
#define SYSTEM_CPUPERIOD_SEL_160M   (0x1UL << SYSTEM_CPUPERIOD_SEL_Pos)

/*---------------------------------------------------------------------------
 * SYSTIMER - 16 MHz free-running counter
 * ESP32-C3 TRM, section 22  Base: 0x60023000
 *---------------------------------------------------------------------------*/
#define SYSTIMER_BASE               0x60023000UL
#define SYSTIMER_CONF_REG           (*(volatile uint32_t *)(SYSTIMER_BASE + 0x000U))
#define SYSTIMER_TIMER_UNIT0_WORK_EN  (1UL << 30)
#define SYSTIMER_CLK_EN               (1UL << 31)
#define SYSTIMER_UNIT0_OP_REG			(*(volatile uint32_t *)(SYSTIMER_BASE + 0x004U))
#define SYSTIMER_TIMER_UNIT0_VALUE_VALID	(1UL << 29)
#define SYSTIMER_TIMER_UNIT0_UPDATE		(1UL << 30)
#define SYSTIMER_UNIT0_VALUE_HI_REG		(*(volatile uint32_t *)(SYSTIMER_BASE + 0x040U))
#define SYSTIMER_UNIT0_VALUE_LO_REG		(*(volatile uint32_t *)(SYSTIMER_BASE + 0x044U))

/*---------------------------------------------------------------------------
 * Timer Group WDTs
 * ESP32-C3 TRM, section 24
 * TIMG0: 0x6001F000   TIMG1: 0x60020000
 *---------------------------------------------------------------------------*/
#define TIMG0_BASE                  0x6001F000UL
#define TIMG0_WDTCONFIG0_REG        (*(volatile uint32_t *)(TIMG0_BASE + 0x0048U))
#define TIMG0_WDTFEED_REG           (*(volatile uint32_t *)(TIMG0_BASE + 0x0060U))
#define TIMG0_WDTWPROTECT_REG       (*(volatile uint32_t *)(TIMG0_BASE + 0x0064U))

#define TIMG1_BASE                  0x60020000UL
#define TIMG1_WDTCONFIG0_REG        (*(volatile uint32_t *)(TIMG1_BASE + 0x0048U))
#define TIMG1_WDTFEED_REG           (*(volatile uint32_t *)(TIMG1_BASE + 0x0060U))
#define TIMG1_WDTWPROTECT_REG       (*(volatile uint32_t *)(TIMG1_BASE + 0x0064U))

#define TIMG_WDT_WPROTECT_MAGIC     0x50D83AA1UL
#define TIMG_WDT_EN                 (1UL << 31)
#define TIMG_WDT_FLASHBOOT_MOD_EN   (1UL << 14)   /* C3 TRM: bitpos [14], default 1 at reset */

/*---------------------------------------------------------------------------
 * RTC_CNTL - RTC watchdog and super watchdog
 * ESP32-C3 TRM, section 8  Base: 0x60008000
 * NOTE: C3 uses RTC_CNTL instead of the LP_WDT found on PCR-based chips.
 *
 * Register offsets verified against ESP-IDF C3 register file
 * (components/soc/esp32c3/register/soc/rtc_cntl_reg.h).  The previous
 * revision of this file had all five RTC CNTL offsets shifted, the
 * SWD using the wrong write-protect key, and SWD_DISABLE on the wrong
 * bit (31 vs 30).  Net effect was that the RTC WDT and the Super WDT
 * were never actually disabled - both fired at their default timeouts
 * (~9 s and ~3 s respectively) and reset the chip in a loop.  Symptom
 * was masked when a) the chip didn't reach user code anyway because of
 * an upstream IOcomposer wrap bug, or b) the WS2812 LED happened to
 * latch its last colour through each reset, looking like continuous
 * dim flicker rather than a 9-second reset cycle.
 *---------------------------------------------------------------------*/
#define RTC_CNTL_BASE               0x60008000UL
#define RTC_CNTL_WDTCONFIG0_REG    (*(volatile uint32_t *)(RTC_CNTL_BASE + 0x0090U))
#define RTC_CNTL_WDTFEED_REG       (*(volatile uint32_t *)(RTC_CNTL_BASE + 0x00A4U))
#define RTC_CNTL_WDTWPROTECT_REG   (*(volatile uint32_t *)(RTC_CNTL_BASE + 0x00A8U))
#define RTC_CNTL_SWD_CONF_REG      (*(volatile uint32_t *)(RTC_CNTL_BASE + 0x00ACU))
#define RTC_CNTL_SWD_WPROTECT_REG  (*(volatile uint32_t *)(RTC_CNTL_BASE + 0x00B0U))

#define RTC_WDT_WPROTECT_MAGIC      0x50D83AA1UL    /* RTC_CNTL_WDT_WKEY */
#define RTC_SWD_WPROTECT_MAGIC      0x8F1D312AUL    /* RTC_CNTL_SWD_WKEY - different! */
#define RTC_WDT_EN                  (1UL << 31)
#define RTC_WDT_FLASHBOOT_EN        (1UL << 12)
#define RTC_SWD_DISABLE             (1UL << 30)     /* bit 30 - bit 31 is SWD_AUTO_FEED_EN */

#if defined(ESP32C3)
// Radio domain: power and isolation in RTC_CNTL DIG_PWC and DIG_ISO, shared
// modem clocks and Bluetooth resets in SYSCON WIFI_CLK_EN and WIFI_RST_EN,
// Bluetooth low power clock in SYSTEM BT_LPCK_DIV_INT and BT_LPCK_DIV_FRAC.
#define RTC_CNTL_DIG_PWC_REG		(*(volatile uint32_t *)(RTC_CNTL_BASE + 0x0088U))
#define RTC_CNTL_DIG_ISO_REG		(*(volatile uint32_t *)(RTC_CNTL_BASE + 0x008CU))
#define SYSCON_WIFI_CLK_EN_REG		(*(volatile uint32_t *)(ESP32_SYSCON_BASE + 0x0014U))
#define SYSCON_WIFI_RST_EN_REG		(*(volatile uint32_t *)(ESP32_SYSCON_BASE + 0x0018U))
#define SYSTEM_BT_LPCK_DIV_INT_REG	(*(volatile uint32_t *)(SYSTEM_BASE + 0x0020U))
#define SYSTEM_BT_LPCK_DIV_FRAC_REG	(*(volatile uint32_t *)(SYSTEM_BASE + 0x0024U))

// WIFI_FORCE_PD and BT_FORCE_PD, WIFI_FORCE_ISO and BT_FORCE_ISO
#define MODEM_FORCE_PD				((1UL << 17) | (1UL << 11))
#define MODEM_FORCE_ISO				((1UL << 28) | (1UL << 22))
// Clocks shared by Wi-Fi and Bluetooth (ESP-IDF SYSTEM_WIFI_CLK_WIFI_BT_COMMON_M):
// the C3 Wi-Fi MAC has no clock of its own (SYSTEM_WIFI_CLK_WIFI_EN_M is empty)
#define MODEM_COMMON_CLK			0x78078FUL
// Bluetooth baseband and link controller
#define MODEM_BT_CLK				((1UL << 11) | (3UL << 16))
#define MODEM_CLK_EN				(MODEM_COMMON_CLK | MODEM_BT_CLK)
// BTBB, RW_BTMAC, RW_BTLP and their registers only
#define MODEM_BT_RST				0x3E08UL
// Wi-Fi MAC reset (SYSTEM_WIFIMAC_RST), ESP-IDF periph_module_reset of the
// Wi-Fi module
#define MODEM_WIFI_RST				(1UL << 2)
// Radio domain users
#define MODEM_CLIENT_BT				1U
#define MODEM_CLIENT_WIFI_MAC		2U
#define MODEM_CLIENT_WIFI_PHY		4U
#endif

/*---------------------------------------------------------------------------
 * IOsonata global clock state
 *---------------------------------------------------------------------------*/
uint32_t SystemCoreClock __attribute__((used)) = 80000000UL;

/* Clock period: Periodus = cycles/us. */
uint64_t SystemCoreClockPeriodus __attribute__((used)) = 80ULL;        /* 80 MHz default */

// Delay factors of idelay.h for the 80 MHz default, IOsonataRiscvDelaySet
uint32_t SystemnsCycleFactor = 343597384UL;
uint32_t SystemusCycleFactor = 5242880UL;
uint32_t SystemmsCycleCnt = 80000UL;

__attribute__((weak))
McuOsc_t g_McuOsc = {
	.CoreOsc = {
		.Type     = OSC_TYPE_XTAL,
		.Freq     = 40000000UL,
		.Accuracy = 30,
		.LoadCap  = 0,
	},
	.LowPwrOsc = {
		.Type     = OSC_TYPE_RC,
#if defined(ESP32C3)
		.Freq     = 136000UL,
#else
		.Freq     = 32000UL,
#endif
		.Accuracy = 5000,
		.LoadCap  = 0,
	},
	.bUSBClk = false,
};

#if defined(ESP32C3)
// Radio domain fields saved by its first user
static struct {
	uint32_t Power;
	uint32_t Iso;
	uint32_t Clk;
	uint32_t Rst;
	uint32_t LpDiv;
	uint32_t LpFrac;
} s_Modem;
static uint32_t s_ModemClients;
#endif

extern unsigned long __data_start__;
void SystemCoreClockUpdate(void);
#if defined(ESP32C3)
// ROM entries are supplied by gcc_esp32c3.ld.
void Esp32RomClockUpdate(uint32_t CpuMHz);
// Timed from the CPU clock given to Esp32RomClockUpdate.
void Esp32RomDelayUs(uint32_t Us);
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

static void DisableRtcWdt(void)
{
	RTC_CNTL_WDTWPROTECT_REG = RTC_WDT_WPROTECT_MAGIC;
	RTC_CNTL_WDTFEED_REG     = 1U;
	RTC_CNTL_WDTCONFIG0_REG &= ~(RTC_WDT_EN | RTC_WDT_FLASHBOOT_EN);
	RTC_CNTL_WDTWPROTECT_REG = 0U;
}

static void DisableSuperWdt(void)
{
	RTC_CNTL_SWD_WPROTECT_REG = RTC_SWD_WPROTECT_MAGIC;
	RTC_CNTL_SWD_CONF_REG    |= RTC_SWD_DISABLE;
	RTC_CNTL_SWD_WPROTECT_REG = 0U;
}

static void EnableSysTimer(void)
{
	SYSTIMER_CONF_REG |= (SYSTIMER_CLK_EN | SYSTIMER_TIMER_UNIT0_WORK_EN);
}

// SYSTIMER unit 0 count, 52 bits, enabled by Esp32SystemInit. It counts from
// the crystal, 16 MHz on C3, whatever the CPU clock. A reader that
// interrupts between the two value reads takes a newer capture, so the high
// word is read again and the pair is taken only when it did not change.
uint64_t Esp32SysTimerCount(void)
{
	uint32_t hi;
	uint32_t lo;

	SYSTIMER_UNIT0_OP_REG = SYSTIMER_TIMER_UNIT0_UPDATE;
	while ((SYSTIMER_UNIT0_OP_REG & SYSTIMER_TIMER_UNIT0_VALUE_VALID) == 0U)
	{
	}
	do
	{
		hi = SYSTIMER_UNIT0_VALUE_HI_REG;
		lo = SYSTIMER_UNIT0_VALUE_LO_REG;
	} while (hi != SYSTIMER_UNIT0_VALUE_HI_REG);

	return ((uint64_t)(hi & 0xFFFFFU) << 32) | lo;
}

/*---------------------------------------------------------------------------
 * Enable the Espressif RISC-V Machine Performance Counter so that the
 * MPCCR (CSR 0x7E2) increments once per CPU cycle.  IOsonataRiscvCycle32()
 * reads this CSR - without this setup, MPCCR stays at 0 and
 * usDelay/nsDelay's rdcycle path spins forever.
 *
 * The C3/C6/H2 do NOT implement the standard `cycle` / `mcycle` CSRs
 * (0xC00 / 0xB00).  Reading those raises an illegal-instruction trap.
 * Espressif provides this custom mpcer/mpcmr/mpccr trio at 0x7E0..0x7E2
 * in the user-reserved CSR range instead.
 *
 *   mpcer (0x7E0): event selector - bit 0 (CYCLE) selects per-cycle increment
 *   mpcmr (0x7E1): bit 0 (COUNT_EN) starts the counter
 *   mpccr (0x7E2): the running 32-bit count (R/W)
 *---------------------------------------------------------------------------*/
static void Esp32EnablePerfCounter(void)
{
#if defined(__riscv)
	__asm volatile ("csrw 0x7E0, %0" :: "r"(1U));   /* mpcer = CYCLE event   */
	__asm volatile ("csrw 0x7E2, %0" :: "r"(0U));   /* mpccr = 0 (clear)     */
	__asm volatile ("csrw 0x7E1, %0" :: "r"(1U));   /* mpcmr = COUNT_EN      */
#endif
}

/*---------------------------------------------------------------------------
 * Esp32SystemInit
 *
 * Shared boot sequence for SYSTEM-peripheral chips:
 *   1. Disable all hardware watchdogs.
 *   2. Preserve the ROM clock until chip-specific oscillator setup.
 *   3. Enable SYSTIMER.
 *
 * Does NOT touch mtvec - that is done in the chip-specific SystemInit().
 *---------------------------------------------------------------------------*/
void Esp32SystemInit(void)
{
	DisableTimg0Wdt();
	DisableTimg1Wdt();
	DisableRtcWdt();
	DisableSuperWdt();

#if defined(ESP32C3)
	// Reset enables unused peripheral clocks. Drivers enable their own gates.
	// Preserve flash, UART0, timer infrastructure, eFuse and USB Serial/JTAG.
	*(volatile uint32_t *)(SYSTEM_BASE + 0x10U) &=
		~((1UL << 5) | (1UL << 6) | (1UL << 7) | (1UL << 8) |
		(1UL << 9) | (1UL << 10) | (1UL << 11) | (1UL << 12) |
		(1UL << 16) | (1UL << 17) | (1UL << 18) | (1UL << 19) |
		(1UL << 20) | (1UL << 21) | (1UL << 22) | (1UL << 25) |
		(1UL << 26) | (1UL << 27) | (1UL << 28) | (1UL << 30) |
		(1UL << 31));
	// Crypto, DMA and sensor clocks are also acquired by their drivers.
	*(volatile uint32_t *)(SYSTEM_BASE + 0x14U) &= ~0x5FEUL;

	// Sleep entry arms wake sources when requested by the application.
	*(volatile uint32_t *)0x6000803CUL &= ~(0x1FFFFUL << 15);

#endif

	EnableSysTimer();
	Esp32EnablePerfCounter();
	SystemCoreClockUpdate();
#if defined(ESP32C3)
	if (SystemCoreClockPeriodus != 0U)
	{
		Esp32RomClockUpdate((uint32_t)SystemCoreClockPeriodus);
	}
#endif
}

/*---------------------------------------------------------------------------
 * SystemCoreClockUpdate - reads SYSTEM peripheral for actual running freq.
 *---------------------------------------------------------------------------*/
void SystemCoreClockUpdate(void)
{
	uint32_t sel = (SYSTEM_SYSCLK_CONF_REG & SYSTEM_SOC_CLK_SEL_Msk)
	               >> SYSTEM_SOC_CLK_SEL_Pos;

	switch (sel)
	{
		case 0U: /* XTAL */
#if defined(ESP32C3)
			SystemCoreClock = 40000000UL;
#else
			SystemCoreClock = g_McuOsc.CoreOsc.Freq;
#endif
			break;
		case 1U: /* PLL - actual freq depends on CPUPERIOD_SEL */
		{
			uint32_t per = (SYSTEM_CPU_PER_CONF_REG & SYSTEM_CPUPERIOD_SEL_Msk)
			               >> SYSTEM_CPUPERIOD_SEL_Pos;
			SystemCoreClock = per < 2U ? (per == 1U ? 160000000UL : 80000000UL) : 0U;
			break;
		}
		case 2U: /* RC_FAST ~17.5 MHz */
			#if defined(ESP32C3)
			SystemCoreClock = g_McuOsc.CoreOsc.Type == OSC_TYPE_RC ?
				g_McuOsc.CoreOsc.Freq : 17500000UL;
#else
			SystemCoreClock = 17500000UL;
#endif
			break;
		default: /* Reserved source */
			SystemCoreClock = 0U;
			break;
	}

#if defined(ESP32C3)
	if (sel == 0U || sel == 2U)
	{
		SystemCoreClock /= (SYSTEM_SYSCLK_CONF_REG & 0x3FFU) + 1U;
	}
#endif
	/* Update the clock period used by ROM timing and clock queries. */
	SystemCoreClockPeriodus = (SystemCoreClock + 500000U) / 1000000U;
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

uint32_t SystemPeriphClockGet(int Idx)
{
	if (Idx != 0)
	{
		return 0;
	}
	SystemCoreClockUpdate();
	return SystemCoreClock > 80000000U ? 80000000U : SystemCoreClock;
}

// APB feeds several devices. A request reports the current bus rate.
uint32_t SystemPeriphClockSet(int Idx, uint32_t Freq)
{
	return Freq == 0U ? 0U : SystemPeriphClockGet(Idx);
}

#if !defined(ESP32C3)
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

#if defined(ESP32C3)
// The first radio user saves the radio domain fields
static void ModemSave(void)
{
	s_Modem.Power = RTC_CNTL_DIG_PWC_REG & MODEM_FORCE_PD;
	s_Modem.Iso = RTC_CNTL_DIG_ISO_REG & MODEM_FORCE_ISO;
	s_Modem.Clk = SYSCON_WIFI_CLK_EN_REG & MODEM_CLK_EN;
	s_Modem.Rst = SYSCON_WIFI_RST_EN_REG & MODEM_BT_RST;
}

// The last radio user restores them
static void ModemRestore(void)
{
	SYSCON_WIFI_RST_EN_REG = (SYSCON_WIFI_RST_EN_REG & ~MODEM_BT_RST) | s_Modem.Rst;
	SYSCON_WIFI_CLK_EN_REG = (SYSCON_WIFI_CLK_EN_REG & ~MODEM_CLK_EN) | s_Modem.Clk;
	RTC_CNTL_DIG_ISO_REG = (RTC_CNTL_DIG_ISO_REG & ~MODEM_FORCE_ISO) | s_Modem.Iso;
	RTC_CNTL_DIG_PWC_REG = (RTC_CNTL_DIG_PWC_REG & ~MODEM_FORCE_PD) | s_Modem.Power;
}

// The radio domain stays powered and clocked until Esp32ModemClockDisable.
// Only the fields used by the radio are changed.
void Esp32ModemClockEnable(void)
{
	if (!s_ModemClients)
	{
		ModemSave();
	}
	s_Modem.LpDiv = SYSTEM_BT_LPCK_DIV_INT_REG;
	s_Modem.LpFrac = SYSTEM_BT_LPCK_DIV_FRAC_REG;

	RTC_CNTL_DIG_PWC_REG &= ~MODEM_FORCE_PD;
	Esp32RomDelayUs(10);
	SYSCON_WIFI_CLK_EN_REG |= MODEM_CLK_EN;
	SYSCON_WIFI_RST_EN_REG |= MODEM_BT_RST;
	SYSCON_WIFI_RST_EN_REG &= ~MODEM_BT_RST;
	RTC_CNTL_DIG_ISO_REG &= ~MODEM_FORCE_ISO;
	s_ModemClients |= MODEM_CLIENT_BT;
}

// The Bluetooth controller programs the low power clock, restore it as well.
void Esp32ModemClockDisable(void)
{
	SYSTEM_BT_LPCK_DIV_INT_REG = s_Modem.LpDiv;
	SYSTEM_BT_LPCK_DIV_FRAC_REG = s_Modem.LpFrac;
	s_ModemClients &= ~MODEM_CLIENT_BT;
	if (!s_ModemClients)
	{
		ModemRestore();
	}
	else
	{
		// Wi-Fi keeps the shared clocks, only the Bluetooth ones go back
		SYSCON_WIFI_CLK_EN_REG = (SYSCON_WIFI_CLK_EN_REG & ~MODEM_BT_CLK) | (s_Modem.Clk & MODEM_BT_CLK);
	}
}

// Wi-Fi powers the radio domain and its shared clocks, as ESP-IDF
// esp_wifi_power_domain_on and wifi_bt_common_module_enable
static void ModemWifiEnable(uint32_t Client)
{
	if (!s_ModemClients)
	{
		ModemSave();
		RTC_CNTL_DIG_PWC_REG &= ~MODEM_FORCE_PD;
		Esp32RomDelayUs(10);
		SYSCON_WIFI_CLK_EN_REG |= MODEM_COMMON_CLK;
		RTC_CNTL_DIG_ISO_REG &= ~MODEM_FORCE_ISO;
	}
	s_ModemClients |= Client;
}

static void ModemWifiDisable(uint32_t Client)
{
	if (!(s_ModemClients & Client))
	{
		return;
	}
	s_ModemClients &= ~Client;
	if (!s_ModemClients)
	{
		ModemRestore();
	}
}

void Esp32WifiPhyClockEnable(void)
{
	ModemWifiEnable(MODEM_CLIENT_WIFI_PHY);
}

void Esp32WifiPhyClockDisable(void)
{
	ModemWifiDisable(MODEM_CLIENT_WIFI_PHY);
}

void Esp32WifiClockEnable(void)
{
	ModemWifiEnable(MODEM_CLIENT_WIFI_MAC);
}

void Esp32WifiClockDisable(void)
{
	ModemWifiDisable(MODEM_CLIENT_WIFI_MAC);
}

void Esp32WifiReset(void)
{
	SYSCON_WIFI_RST_EN_REG |= MODEM_WIFI_RST;
	SYSCON_WIFI_RST_EN_REG &= ~MODEM_WIFI_RST;
}
#endif
