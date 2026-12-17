/**-------------------------------------------------------------------------
@file	wifi_sys_esp32c6.cpp

@brief	ESP32-C6 Wi-Fi identity and elapsed-time callbacks.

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

#include "esp32xx.h"
#include "wifi_osi_esp32c6.h"

#define WIFI_EFUSE_MAC_LOW (*(volatile uint32_t *)(ESP32_EFUSE_BASE + 0x44UL))
#define WIFI_EFUSE_MAC_HIGH (*(volatile uint32_t *)(ESP32_EFUSE_BASE + 0x48UL))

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

static bool WifiIsChip(void)
{
	return true;
}

static void WifiNoOp(void)
{
	// The pinned C6 adapter also leaves its DPORT stall and RTC isolation
	// callbacks empty. Radio power and clocks use their separate callbacks.
}

static int WifiReadMac(uint8_t *pMac, unsigned Type)
{
	uint32_t lo;
	uint32_t hi;

	if (pMac == nullptr)
	{
		return 0x102;	// ESP_ERR_INVALID_ARG
	}
	if (Type > 1U)
	{
		return 0x106;	// ESP_ERR_NOT_SUPPORTED
	}
	lo = WIFI_EFUSE_MAC_LOW;
	hi = WIFI_EFUSE_MAC_HIGH;
	pMac[0] = hi >> 8;
	pMac[1] = hi;
	pMac[2] = lo >> 24;
	pMac[3] = lo >> 16;
	pMac[4] = lo >> 8;
	// wifi_init_process requests both addresses. Match the C6 four-address
	// allocation: station uses the factory MAC, SoftAP increments byte 5.
	// This does not enable SoftAP or alter the Bluetooth factory MAC + 2.
	pMac[5] = lo + Type;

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
