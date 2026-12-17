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
#include "bt_phy_esp32.h"

#define REG32(Addr)		(*(volatile uint32_t *)(Addr))
#define EFUSE_MAC_LOW	REG32(ESP32_EFUSE_BASE + 0x44U)
#define EFUSE_MAC_HIGH	REG32(ESP32_EFUSE_BASE + 0x48U)

extern "C" char *get_phy_version_str(void);

static unsigned s_PhyUsers;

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
	Esp32PhyEnable();
	s_PhyUsers = 1;

	return true;
}

int Esp32BtPhyCalibrate(void)
{
	return Esp32PhyCalibrate();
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
	Esp32PhyDisable();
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
