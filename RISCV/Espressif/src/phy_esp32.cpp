/**-------------------------------------------------------------------------
@file	phy_esp32.cpp

@brief	Shared ESP32 radio RF calibration, lifetime and crystal reference.

@author	Hoang Nguyen Hoan
@date	Dec. 16, 2026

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

#include "esp32xx.h"
#include "coredev/system_core_clock.h"
#include "phy_init_esp32.h"
#include "phy_esp32.h"

// ESP-IDF v5.5.1 esp_phy_init.h and esp_private/phy.h
#define PHY_RF_CAL_FULL				2
#define ESP_CAL_DATA_CHECK_FAIL		1

#define PHY_REG32(Addr)		(*(volatile uint32_t *)(Addr))
#define PHY_MAC_LOW	PHY_REG32(ESP32_EFUSE_BASE + 0x44U)
#define PHY_MAC_HIGH	PHY_REG32(ESP32_EFUSE_BASE + 0x48U)
#if defined(ESP32C5)
// PCR_SYSCLK_CONF clk_xtal_freq [30:24]: the 40 or 48 MHz crystal the C5
// detected at reset (ESP-IDF v5.5.1 esp32c5 pcr_reg.h, clk_tree_ll.h)
#define PHY_XTAL_MHZ	((PHY_REG32(ESP32_PCR_BASE + 0x110U) >> 24) & 0x7FU)
#endif

typedef struct {
	uint8_t Version[4];
	uint8_t Mac[6];
	uint8_t Calibration[1894];
} Esp32PhyCalibration_t;

extern "C" {
#if !defined(ESP32C5)
void phy_init_param_set(uint8_t mode);
#endif
void phy_bbpll_en_usb(bool enable);
int register_chipv7_phy(const uint8_t *init, Esp32PhyCalibration_t *cal, int mode);
void phy_close_rf(void);
}

static Esp32PhyCalibration_t s_Calibration __attribute__((aligned(4)));
static unsigned s_RfUsers;
static bool s_Calibrated;

// phy_get_xtal_freq uses whole MHz to select the crystal setting and
// programs PCR_XTAL_TICK_NUM with MHz - 1. Reject RC before radio startup.
// On the C5 the board crystal must also match the one the chip detected.
int rtc_clk_xtal_freq_get(void)
{
	const OscDesc_t *osc = GetHighFreqOscDesc();

	if ((osc->Type != OSC_TYPE_XTAL && osc->Type != OSC_TYPE_TCXO) ||
		osc->Freq % 1000000U != 0U)
	{
		return 0;
	}
#if defined(ESP32C5)
	if (osc->Freq / 1000000U != PHY_XTAL_MHZ)
	{
		return 0;
	}
#endif

	return osc->Freq / 1000000U;
}

// Controllers hold their own System Core clocks before joining the shared RF.
void Esp32PhyEnable(void)
{
	s_RfUsers++;
}

void Esp32PhyMac(uint8_t *pMac)
{
	uint32_t lo = PHY_MAC_LOW;
	uint32_t hi = PHY_MAC_HIGH;

	pMac[0] = hi >> 8;
	pMac[1] = hi;
	pMac[2] = lo >> 24;
	pMac[3] = lo >> 16;
	pMac[4] = lo >> 8;
	pMac[5] = lo;
}

int Esp32PhyCalibrate(void)
{
	int status;

	if (s_Calibrated)
	{
		return 0;
	}
	Esp32PhyMac(s_Calibration.Mac);

#if !defined(ESP32C5)
	// ESP-IDF sets the combo mode on the combo PHY chips only; the C5 PHY
	// archive has no such entry.
	phy_init_param_set(1);
#endif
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

bool Esp32PhyRunning(void)
{
	return s_RfUsers != 0 && s_Calibrated;
}

void Esp32PhyDisable(void)
{
	if (!s_RfUsers)
	{
		return;
	}
	s_RfUsers--;
	if (!s_RfUsers && s_Calibrated)
	{
		phy_close_rf();
		s_Calibrated = false;
	}
}
