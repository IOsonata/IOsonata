/**-------------------------------------------------------------------------
@file	bt_phy_esp32.cpp

@brief	ESP32-C3 and ESP32-C6 RF calibration and Bluetooth baseband startup.

@author	IOsonata contributors
@date	Dec. 2026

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
#include <stdbool.h>
#include <stdint.h>
#include "esp32xx.h"
#include "esp32_bt_phy.h"
#include "bt_phy_init_esp32.h"
#if defined(ESP32C6)
#include "bt_esp32c6_private.h"
#include "system_modem_esp32c6.h"
#include "phy_esp32c6.h"
#else
#include "bt_esp32c3_private.h"
#endif
#include "coredev/system_core_clock.h"

/* ESP-IDF v5.5.1 esp_phy_init.h and esp_private/phy.h */
#define PHY_RF_CAL_FULL 2
#define ESP_CAL_DATA_CHECK_FAIL 1

#define REG32(Addr) (*(volatile uint32_t *)(Addr))
#define EFUSE_MAC_LOW	REG32(ESP32_EFUSE_BASE + 0x44U)
#define EFUSE_MAC_HIGH	REG32(ESP32_EFUSE_BASE + 0x48U)

typedef struct {
	uint8_t Version[4];
	uint8_t Mac[6];
	uint8_t Calibration[1894];
} Esp32PhyCalibration_t;

extern "C" {
extern void phy_init_param_set(uint8_t mode);
extern void phy_bbpll_en_usb(bool enable);
extern int register_chipv7_phy(const uint8_t *init, Esp32PhyCalibration_t *cal, int mode);
extern void bt_bb_v2_init_cmplx(int print_version);
extern char *get_phy_version_str(void);
}

static Esp32PhyCalibration_t s_Calibration __attribute__((aligned(4)));
static unsigned s_PhyUsers;

#if defined(ESP32C3)

#define RTC_MODEM_POWER	REG32(ESP32_LP_MGNT_BASE + 0x88U)
#define RTC_MODEM_ISO	REG32(ESP32_LP_MGNT_BASE + 0x8CU)
#define MODEM_CLOCK	REG32(ESP32_SYSCON_BASE + 0x14U)
#define MODEM_RESET	REG32(ESP32_SYSCON_BASE + 0x18U)
#define BT_LP_DIV	REG32(ESP32_SYSTEM_BASE + 0x20U)
#define BT_LP_SOURCE	REG32(ESP32_SYSTEM_BASE + 0x24U)

extern "C" void esp_rom_delay_us(uint32_t us);

extern "C" void phy_close_rf(void);

// C3 SYSCON shared modem clocks, Bluetooth baseband and link controller.
// Reset only BTBB, RW_BTMAC, RW_BTLP and their registers.
#define BT_CLOCK_MASK (0x78078FU | (1U << 11) | (3U << 16))
#define BT_RESET_MASK 0x3E08U
#define BT_POWER_MASK ((1U << 17) | (1U << 11))
#define BT_ISO_MASK ((1U << 28) | (1U << 22))

static uint32_t s_Power;
static uint32_t s_Iso;
static uint32_t s_Clock;
static uint32_t s_Reset;
static uint32_t s_LpDiv;
static uint32_t s_LpSource;

bool Esp32C3PhyEnable(void)
{
	if (!SystemHighFreqClockEnable())
	{
		return false;
	}

	s_Power = RTC_MODEM_POWER & BT_POWER_MASK;
	s_Iso = RTC_MODEM_ISO & BT_ISO_MASK;
	s_Clock = MODEM_CLOCK & BT_CLOCK_MASK;
	s_Reset = MODEM_RESET & BT_RESET_MASK;
	s_LpDiv = BT_LP_DIV;
	s_LpSource = BT_LP_SOURCE;
	RTC_MODEM_POWER &= ~BT_POWER_MASK;
	esp_rom_delay_us(10);
	MODEM_CLOCK |= BT_CLOCK_MASK;
	MODEM_RESET |= BT_RESET_MASK;
	MODEM_RESET &= ~BT_RESET_MASK;
	RTC_MODEM_ISO &= ~BT_ISO_MASK;
	return true;
}

void Esp32C3PhyDisable(void)
{
	if (s_PhyUsers)
	{
		phy_close_rf();
		s_PhyUsers = 0;
	}
	BT_LP_DIV = s_LpDiv;
	BT_LP_SOURCE = s_LpSource;
	MODEM_RESET = (MODEM_RESET & ~BT_RESET_MASK) | s_Reset;
	MODEM_CLOCK = (MODEM_CLOCK & ~BT_CLOCK_MASK) | s_Clock;
	RTC_MODEM_ISO = (RTC_MODEM_ISO & ~BT_ISO_MASK) | s_Iso;
	RTC_MODEM_POWER = (RTC_MODEM_POWER & ~BT_POWER_MASK) | s_Power;
	SystemHighFreqClockDisable();
}

// The C3 callback follows esp_read_mac byte order.
int Esp32C3BtAddress(uint8_t *pAddr)
{
	uint32_t lo = EFUSE_MAC_LOW;
	uint32_t hi = EFUSE_MAC_HIGH;

	pAddr[0] = hi >> 8;
	pAddr[1] = hi;
	pAddr[2] = lo >> 24;
	pAddr[3] = lo >> 16;
	pAddr[4] = lo >> 8;
	pAddr[5] = lo + 2U;
	return 0;
}

#elif defined(ESP32C6)

/* The C6 allocates the Bluetooth address at factory MAC + 2.
 * The controller consumes the six bytes least significant first. */
void Esp32BtPhyAddress(uint8_t *pAddr)
{
	uint32_t lo = EFUSE_MAC_LOW;
	uint32_t hi = EFUSE_MAC_HIGH;

	pAddr[0] = lo + 2U;
	pAddr[1] = lo >> 8;
	pAddr[2] = lo >> 16;
	pAddr[3] = lo >> 24;
	pAddr[4] = hi;
	pAddr[5] = hi >> 8;
}

void Esp32BtPhyDisable(void)
{
	if (!s_PhyUsers)
	{
		return;
	}
	s_PhyUsers--;
	if (s_PhyUsers == 0)
	{
		Esp32C6ModemClockDisable();
		SystemHighFreqClockDisable();
	}
}
#else
#error Unsupported ESP32 BLE PHY
#endif

const char *Esp32BtPhyVersion(void)
{
	return get_phy_version_str();
}

int Esp32BtPhyInit(void)
{
	uint32_t lo;
	uint32_t hi;
	int status;

	if (s_PhyUsers)
	{
#if defined(ESP32C6)
		s_PhyUsers++;
#endif
		return 0;
	}
	lo = EFUSE_MAC_LOW;
	hi = EFUSE_MAC_HIGH;
	s_Calibration.Mac[0] = hi >> 8;
	s_Calibration.Mac[1] = hi;
	s_Calibration.Mac[2] = lo >> 24;
	s_Calibration.Mac[3] = lo >> 16;
	s_Calibration.Mac[4] = lo >> 8;
	s_Calibration.Mac[5] = lo;

#if defined(ESP32C6)
	if (!SystemHighFreqClockEnable())
	{
		return -8;
	}
	if (!rtc_clk_xtal_freq_get())
	{
		SystemHighFreqClockDisable();
		return -8;
	}
	Esp32C6ModemClockEnable();
#endif
	phy_init_param_set(1);
	phy_bbpll_en_usb(true);
	status = register_chipv7_phy(s_PhyInit, &s_Calibration, PHY_RF_CAL_FULL);
#if defined(ESP32C6)
	Esp32C6ModemCalibrationEnd();
#endif
	/* The check applies to the input calibration record. On cold boot
	 * we supply no saved record and full calibration produces a new one. */
	if (status != 0 && status != ESP_CAL_DATA_CHECK_FAIL)
	{
#if defined(ESP32C6)
		Esp32C6ModemClockDisable();
		SystemHighFreqClockDisable();
#endif
		return status;
	}

#if defined(ESP32C6)
	// C3 performs this inside btdm_controller_enable.
	bt_bb_v2_init_cmplx(0);
#endif
	s_PhyUsers = 1;
	return 0;
}
