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
#include "coredev/system_core_clock.h"
#endif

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

extern "C" void esp_rom_delay_us(uint32_t us);

static void Esp32BtPhyClockEnable(void)
{
	const uint32_t reset = 0x2A1FU; /* BB, FE, MAC and their registers */

	RTC_MODEM_POWER &= ~((1U << 17) | (1U << 11));
	esp_rom_delay_us(10);
	MODEM_CLOCK |= 0x00FB9FCFU;
	MODEM_RESET |= reset;
	MODEM_RESET &= ~reset;
	RTC_MODEM_ISO &= ~((1U << 28) | (1U << 22));
}

#elif defined(ESP32C6)

/* ROM PHY callback, in MHz. */
extern "C" int rtc_clk_xtal_freq_get(void)
{
	return Esp32XtalClockGet() / 1000000U;
}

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
	Esp32C6ModemClockEnable();
#else
	Esp32BtPhyClockEnable();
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

	bt_bb_v2_init_cmplx(0);
	s_PhyUsers = 1;
	return 0;
}
