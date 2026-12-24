/**-------------------------------------------------------------------------
@file	wifi_sys_esp32c6.cpp

@brief	ESP32-C6 Wi-Fi identity, time, random and clock callbacks.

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

#include "phy_esp32.h"
#if defined(ESP32C3)
#include "rng_esp32c3.h"
#else
#include "rng_esp32c6.h"
#endif
#include "wifi_osi_esp32c6.h"

// LP_AON_STORE1 (RTC_CNTL_STORE1 on the C3) holds the Q19 microsecond period
// written by SystemOscInit. The pinned C6 Wi-Fi ABI consumes the same period
// with 12 fractional bits. The C3 RNG data is in SYSCON and its clock is bit
// 15 of SYSCON WIFI_CLK_EN (ESP-IDF SYSTEM_WIFI_CLK_RNG_EN).
#if defined(ESP32C3)
#define WIFI_LF_PERIOD (*(volatile uint32_t *)0x60008054U)
#define WIFI_RNG_CLOCK (*(volatile uint32_t *)0x60026014U)
#define WIFI_RNG_CLOCK_EN (1U << 15)
#define WIFI_RNG_BYTE() ((uint8_t)Esp32C3RngWord())
#else
#define WIFI_LF_PERIOD (*(volatile uint32_t *)0x600B1004U)
#define WIFI_RNG_CLOCK (*(volatile uint32_t *)0x600B2800U)
#define WIFI_RNG_CLOCK_EN (1U << 24)
#define WIFI_RNG_BYTE() Esp32C6RngByte()
#endif
#define WIFI_TIME_MASK ((1ULL << 48) - 1U)

// ESP-IDF v5.5.1 components/wpa_supplicant/port/include/os.h:
// os_time_t is uint64_t; suseconds_t is a signed 32-bit long on RV32.
typedef struct {
	uint64_t Sec;
	int32_t Usec;
} WifiOsTime_t;

static_assert(sizeof(WifiOsTime_t) == 16, "C6 Wi-Fi time ABI");
static_assert(offsetof(WifiOsTime_t, Usec) == 8, "C6 Wi-Fi time ABI");
static_assert(offsetof(Esp32WifiOsi_t, _read_mac) == 220, "C6 Wi-Fi MAC ABI");
static_assert(offsetof(Esp32WifiOsi_t, _get_time) == 320, "C6 Wi-Fi time ABI");
static_assert(offsetof(Esp32WifiOsi_t, _log_timestamp) == 340, "C6 Wi-Fi log time ABI");
static_assert(offsetof(Esp32WifiOsi_t, _rand) == 188, "C6 Wi-Fi random ABI");
static_assert(offsetof(Esp32WifiOsi_t, _get_random) == 316, "C6 Wi-Fi random ABI");
static_assert(offsetof(Esp32WifiOsi_t, _slowclk_cal_get) == 328, "C6 Wi-Fi slow clock ABI");

static uint32_t WifiSlowClockPeriod(void)
{
	return WIFI_LF_PERIOD >> 7;
}

static int WifiGetRandom(uint8_t *pData, size_t Size)
{
	uint32_t clock;
	uint64_t start;
	size_t i;

	if (Size && pData == nullptr)
	{
		return -1;
	}
	if (Size == 0)
	{
		return 0;
	}
	clock = WIFI_RNG_CLOCK & WIFI_RNG_CLOCK_EN;
	WIFI_RNG_CLOCK |= WIFI_RNG_CLOCK_EN;
	// C6 provides one new random byte per sample. Match the radio adapter's
	// 16 us minimum interval, measured by the running SYSTIMER. The PHY must
	// be active for RF entropy; do not enable the SAR entropy source while
	// Wi-Fi owns the analog hardware. No ADC, timer device or IRQ is changed.
	for (i = 0; i < Size; i++)
	{
		start = Esp32WifiTime();
		while ((((uint64_t)Esp32WifiTime() - start) & WIFI_TIME_MASK) < 16U)
		{
		}
		pData[i] = WIFI_RNG_BYTE();
	}
	WIFI_RNG_CLOCK = (WIFI_RNG_CLOCK & ~WIFI_RNG_CLOCK_EN) | clock;

	return 0;
}

static uint32_t WifiRandom(void)
{
	uint8_t data[4];

	WifiGetRandom(data, sizeof(data));

	return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
		((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static unsigned long WifiRandomLong(void)
{
	return WifiRandom();
}

static bool WifiIsChip(void)
{
	return true;
}

static void WifiNoOp(void)
{
	// The pinned C6 adapter also leaves its DPORT stall and RTC isolation
	// callbacks empty. APB requests are empty with CONFIG_PM_ENABLE off;
	// this initial station port is always awake. Radio power and clocks use
	// their separate callbacks. This does not request an 80 MHz APB on C6.
}

static int WifiReadMac(uint8_t *pMac, unsigned Type)
{
	if (pMac == nullptr)
	{
		return 0x102;	// ESP_ERR_INVALID_ARG
	}
	if (Type > 1U)
	{
		return 0x106;	// ESP_ERR_NOT_SUPPORTED
	}
	Esp32PhyMac(pMac);
	// wifi_init_process requests both addresses. Match the C6 four-address
	// allocation: station uses the factory MAC, SoftAP increments byte 5.
	// This does not enable SoftAP or alter the Bluetooth factory MAC + 2.
	pMac[5] += Type;

	return 0;
}

static int WifiGetTime(void *pTime)
{
	WifiOsTime_t *time = (WifiOsTime_t *)pTime;
	uint64_t now;

	if (time == nullptr)
	{
		return -1;
	}
	now = Esp32WifiTime();
	time->Sec = now / 1000000U;
	time->Usec = now % 1000000U;

	return 0;
}

static uint32_t WifiLogTimestamp(void)
{
	return (uint64_t)Esp32WifiTime() / 1000U;
}

bool Esp32WifiSystemInit(Esp32WifiOsi_t *pOsi)
{
	if (pOsi == nullptr)
	{
		return false;
	}
	pOsi->_env_is_chip = WifiIsChip;
	pOsi->_rand = WifiRandom;
	pOsi->_get_random = WifiGetRandom;
	pOsi->_random = WifiRandomLong;
	pOsi->_slowclk_cal_get = WifiSlowClockPeriod;
	pOsi->_wifi_apb80m_request = WifiNoOp;
	pOsi->_wifi_apb80m_release = WifiNoOp;
	pOsi->_dport_access_stall_other_cpu_start_wrap = WifiNoOp;
	pOsi->_dport_access_stall_other_cpu_end_wrap = WifiNoOp;
	pOsi->_read_mac = WifiReadMac;
	pOsi->_wifi_rtc_enable_iso = WifiNoOp;
	pOsi->_wifi_rtc_disable_iso = WifiNoOp;
	pOsi->_esp_timer_get_time = Esp32WifiTime;
	pOsi->_get_time = WifiGetTime;
	pOsi->_log_timestamp = WifiLogTimestamp;

	return true;
}
