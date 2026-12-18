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
#include "coredev/system_core_clock.h"
#include "system_modem_esp32.h"
#include "phy_esp32.h"
#include "bt_phy_esp32.h"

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
	uint8_t mac[6];

	Esp32PhyMac(mac);
	pAddr[0] = mac[5] + 2U;
	pAddr[1] = mac[4];
	pAddr[2] = mac[3];
	pAddr[3] = mac[2];
	pAddr[4] = mac[1];
	pAddr[5] = mac[0];
}

const char *Esp32BtPhyVersion(void)
{
	return get_phy_version_str();
}
