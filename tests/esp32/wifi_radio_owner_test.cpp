/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Wi-Fi side of the shared C6 radio for run_wifi_phy.py: the System Core and
 * shared PHY calls of the packet engine (wifi_mac_packet_esp32c6.cpp), in its
 * order. MacPacketInit takes the HF root and the MAC clocks, resets the MAC,
 * then takes the PHY and calibrates it; WifiMacPacketChannel turns Wi-Fi
 * reception on; WifiMacPacketPowerOff gives them back in the reverse order.
 * The MAC registers, the modem SRAM request and the delays are left out: they
 * do not change the ownership of the clocks and of the PHY.
 */
#include "coredev/system_core_clock.h"
#include "phy_esp32.h"
#include "system_modem_esp32.h"
#include "system_modem_esp32c6.h"

extern "C" {
void phy_wifi_enable_set(uint8_t Enable);
bool TestWifiOn(void);
void TestWifiOff(void);
}

static bool s_bClocks;
static bool s_bPhy;

// MacPacketInit, then the reception enable of WifiMacPacketChannel. False
// leaves what was taken for TestWifiOff, as the engine leaves it for
// WifiMacPacketPowerOff.
bool TestWifiOn(void)
{
	int status;

	if (s_bClocks)
	{
		return false;
	}
	if (!SystemHighFreqClockEnable())
	{
		return false;
	}
	if (rtc_clk_xtal_freq_get() != 40)
	{
		SystemHighFreqClockDisable();
		return false;
	}
	Esp32WifiClockEnable();
	s_bClocks = true;
	Esp32WifiReset();
	Esp32WifiPhyClockEnable();
	Esp32PhyEnable();
	s_bPhy = true;
	status = Esp32PhyCalibrate();
	Esp32C6WifiPhyCalibrationEnd();
	if (status != 0)
	{
		return false;
	}
	phy_wifi_enable_set(1);

	return true;
}

// WifiMacPacketPowerOff
void TestWifiOff(void)
{
	if (!s_bClocks)
	{
		return;
	}
	Esp32WifiReset();
	if (s_bPhy)
	{
		phy_wifi_enable_set(0);
		Esp32PhyDisable();
		Esp32WifiPhyClockDisable();
		s_bPhy = false;
	}
	Esp32WifiClockDisable();
	SystemHighFreqClockDisable();
	s_bClocks = false;
}
