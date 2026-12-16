/**-------------------------------------------------------------------------
@file	bt_phy_esp32.cpp

@brief	ESP32 radio PHY power, RF calibration and Bluetooth address.

The radio domain power and clocks belong to each chip's System Core. The
controller port selects when to calibrate: the C3 controller must be
initialized first, the C6 controller after.

@author	Hoang Nguyen Hoan
@date	Dec. 14, 2026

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
#include "coredev/system_core_clock.h"
#include "system_modem_esp32.h"
#include "phy_esp32.h"
#include "esp32_bt_phy.h"
#include "bt_phy_esp32.h"
#include "bt_phy_init_esp32.h"

// ESP-IDF v5.5.1 esp_phy_init.h and esp_private/phy.h
#define PHY_RF_CAL_FULL				2
#define ESP_CAL_DATA_CHECK_FAIL		1

#define REG32(Addr)		(*(volatile uint32_t *)(Addr))
#define EFUSE_MAC_LOW	REG32(ESP32_EFUSE_BASE + 0x44U)
#define EFUSE_MAC_HIGH	REG32(ESP32_EFUSE_BASE + 0x48U)

typedef struct {
	uint8_t Version[4];
	uint8_t Mac[6];
	uint8_t Calibration[1894];
} Esp32PhyCalibration_t;

extern "C" void phy_init_param_set(uint8_t mode);
extern "C" void phy_bbpll_en_usb(bool enable);
extern "C" int register_chipv7_phy(const uint8_t *init, Esp32PhyCalibration_t *cal, int mode);
extern "C" void phy_close_rf(void);
extern "C" char *get_phy_version_str(void);

static Esp32PhyCalibration_t s_Calibration __attribute__((aligned(4)));
static unsigned s_PhyUsers;
static bool s_Calibrated;

bool Esp32BtPhyEnable(void)
{
	if (s_PhyUsers)
	{
		s_PhyUsers++;
		return true;
	}
	if (!SystemHighFreqClockEnable())
	{
		return false;
	}
	// The RF synthesizer and the controller clocks are derived from the crystal.
	if (!rtc_clk_xtal_freq_get())
	{
		SystemHighFreqClockDisable();
		return false;
	}
	Esp32ModemClockEnable();
	s_PhyUsers = 1;

	return true;
}

int Esp32BtPhyCalibrate(void)
{
	uint32_t lo = EFUSE_MAC_LOW;
	uint32_t hi = EFUSE_MAC_HIGH;
	int status;

	if (s_Calibrated)
	{
		return 0;
	}
	s_Calibration.Mac[0] = hi >> 8;
	s_Calibration.Mac[1] = hi;
	s_Calibration.Mac[2] = lo >> 24;
	s_Calibration.Mac[3] = lo >> 16;
	s_Calibration.Mac[4] = lo >> 8;
	s_Calibration.Mac[5] = lo;

	phy_init_param_set(1);
	phy_bbpll_en_usb(true);
	status = register_chipv7_phy(s_PhyInit, &s_Calibration, PHY_RF_CAL_FULL);
	// The check applies to the input calibration record. On cold boot no
	// saved record is supplied and full calibration produces a new one.
	if (status != 0 && status != ESP_CAL_DATA_CHECK_FAIL)
	{
		return status;
	}
	s_Calibrated = true;

	return 0;
}

void Esp32BtPhyDisable(void)
{
	if (!s_PhyUsers)
	{
		return;
	}
	s_PhyUsers--;
	if (s_PhyUsers)
	{
		return;
	}
	if (s_Calibrated)
	{
		phy_close_rf();
		s_Calibrated = false;
	}
	Esp32ModemClockDisable();
	SystemHighFreqClockDisable();
}

// Bluetooth address at factory MAC + 2, least significant byte first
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

const char *Esp32BtPhyVersion(void)
{
	return get_phy_version_str();
}
