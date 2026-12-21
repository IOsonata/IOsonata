/**-------------------------------------------------------------------------
@file	wifi_phy_esp32c6.cpp

@brief	ESP32-C6 Wi-Fi PHY and MAC clock callbacks.

@author	Hoang Nguyen Hoan
@date	Dec. 18, 2026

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

#include "coredev/system_core_clock.h"
#include "system_modem_esp32c6.h"
#include "phy_esp32.h"
#include "wifi_osi_esp32c6.h"

extern "C" {
void phy_wifi_enable_set(uint8_t Enable);
}

static_assert(offsetof(Esp32WifiOsi_t, _phy_disable) == 208, "C6 Wi-Fi PHY ABI");
static_assert(offsetof(Esp32WifiOsi_t, _wifi_reset_mac) == 244, "C6 Wi-Fi clock ABI");

static bool s_PhyEnabled;
static unsigned s_ClockUsers;
static int32_t s_Status = -1;

static bool WifiClockRequest(void)
{
	if (!SystemHighFreqClockEnable())
	{
		s_Status = -2;
		return false;
	}
	if (rtc_clk_xtal_freq_get() == 0)
	{
		SystemHighFreqClockDisable();
		s_Status = -2;
		return false;
	}

	return true;
}

static void WifiPhyEnable(void)
{
	int status;

	if (s_Status != 0 || s_PhyEnabled)
	{
		return;
	}
	if (!WifiClockRequest())
	{
		return;
	}
	Esp32C6WifiPhyClockEnable();
	Esp32PhyEnable();
	status = Esp32PhyCalibrate();
	Esp32C6WifiPhyCalibrationEnd();
	if (status != 0)
	{
		Esp32PhyDisable();
		Esp32C6WifiPhyClockDisable();
		SystemHighFreqClockDisable();
		s_Status = -3;
		return;
	}
	phy_wifi_enable_set(1);
	s_PhyEnabled = true;
}

static void WifiPhyDisable(void)
{
	if (!s_PhyEnabled)
	{
		return;
	}
	phy_wifi_enable_set(0);
	Esp32PhyDisable();
	Esp32C6WifiPhyClockDisable();
	SystemHighFreqClockDisable();
	s_PhyEnabled = false;
}

static int WifiPhyCountry(const char *pCountry)
{
	(void)pCountry;
	// Match esp_phy_update_country_info with MULTIPLE_INIT_DATA_BIN off.
	// This build has one compiled PHY table; station channel/TX-power limits
	// are configured separately by the vendor's regulatory country API.
	return 0;
}

static void WifiClockEnable(void)
{
	if (s_Status != 0)
	{
		return;
	}
	if (s_ClockUsers == 0)
	{
		if (!WifiClockRequest())
		{
			return;
		}
		Esp32C6WifiClockEnable();
	}
	s_ClockUsers++;
}

static void WifiClockDisable(void)
{
	if (s_ClockUsers == 0)
	{
		return;
	}
	s_ClockUsers--;
	if (s_ClockUsers == 0)
	{
		Esp32C6WifiClockDisable();
		SystemHighFreqClockDisable();
	}
}

static void WifiReset(void)
{
	if (s_Status == 0)
	{
		Esp32C6WifiReset();
	}
}

bool Esp32WifiRadioInit(Esp32WifiOsi_t *pOsi)
{
	if (pOsi == nullptr || s_PhyEnabled || s_ClockUsers)
	{
		return false;
	}
	s_Status = 0;
	pOsi->_phy_enable = WifiPhyEnable;
	pOsi->_phy_disable = WifiPhyDisable;
	pOsi->_phy_update_country_info = WifiPhyCountry;
	pOsi->_wifi_clock_enable = WifiClockEnable;
	pOsi->_wifi_clock_disable = WifiClockDisable;
	pOsi->_wifi_reset_mac = WifiReset;

	return true;
}

int32_t Esp32WifiRadioStatus(void)
{
	return s_Status;
}

void Esp32WifiRadioShutdown(void)
{
	// The station has stopped the vendor radio and all callbacks. Release
	// any outstanding clock request left by a failed vendor startup.
	WifiPhyDisable();
	if (s_ClockUsers)
	{
		s_ClockUsers = 1;
		WifiClockDisable();
	}
	s_Status = -1;
}
