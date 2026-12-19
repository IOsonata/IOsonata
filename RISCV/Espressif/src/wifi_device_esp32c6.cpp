/**-------------------------------------------------------------------------
@file	wifi_device_esp32c6.cpp

@brief	ESP32-C6 implementation of the portable Wi-Fi station interface.

@author	Hoang Nguyen Hoan
@date	Dec. 19, 2026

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

#include <string.h>
#include "net/wifi.h"
#include "syslog.h"
#include "wifi_station_esp32c6.h"
extern "C" {
#include "esp_wifi.h"
}

static WifiDev_t *s_pDev;
static WifiEvtHandler_t s_Handler;
static void *s_pContext;
static int32_t s_Error;
static bool s_InCall;
static bool s_InNotify;

static_assert(sizeof(wifi_event_sta_scan_done_t) == 8, "C6 scan event ABI");
static_assert(sizeof(wifi_event_sta_connected_t) == 48, "C6 connection event ABI");
static_assert(sizeof(wifi_event_sta_disconnected_t) == 41, "C6 disconnection event ABI");

static void Notify(int32_t Event, const void *pData, size_t Size, void *)
{
	WifiEvtData_t data = {};
	WIFI_EVT event;
	wifi_event_sta_scan_done_t scan;
	wifi_event_sta_connected_t connected;
	wifi_event_sta_disconnected_t disconnected;
	size_t length;

	if (!s_Handler || !s_pDev)
	{
		return;
	}
	switch (Event)
	{
		case ESP32_WIFI_EVT_STA_START:
			event = WIFI_EVT_STARTED;
			break;
		case ESP32_WIFI_EVT_STA_STOP:
			event = WIFI_EVT_STOPPED;
			break;
		case ESP32_WIFI_EVT_SCAN_DONE:
			if (!pData || Size != sizeof(scan))
			{
				return;
			}
			memcpy(&scan, pData, sizeof(scan));
			event = WIFI_EVT_SCAN_DONE;
			data.Status = scan.status;
			data.Count = scan.number;
			break;
		case ESP32_WIFI_EVT_CONNECTED:
			if (!pData || Size != sizeof(connected))
			{
				return;
			}
			memcpy(&connected, pData, sizeof(connected));
			event = WIFI_EVT_CONNECTED;
			length = connected.ssid_len <= 32 ? connected.ssid_len : 32;
			memcpy(data.Ssid, connected.ssid, length);
			memcpy(data.Bssid, connected.bssid, sizeof(data.Bssid));
			data.Channel = connected.channel;
			data.Security = Esp32WifiSecurity(connected.authmode);
			break;
		case ESP32_WIFI_EVT_DISCONNECTED:
			if (!pData || Size != sizeof(disconnected))
			{
				return;
			}
			memcpy(&disconnected, pData, sizeof(disconnected));
			event = WIFI_EVT_DISCONNECTED;
			length = disconnected.ssid_len <= 32 ? disconnected.ssid_len : 32;
			memcpy(data.Ssid, disconnected.ssid, length);
			memcpy(data.Bssid, disconnected.bssid, sizeof(data.Bssid));
			data.Reason = disconnected.reason;
			break;
		default:
			return;
	}
	s_InNotify = true;
	s_Handler(s_pDev, event, &data, s_pContext);
	s_InNotify = false;
}

static void PowerOff(DevIntrf_t *pDev)
{
	if (s_pDev && pDev == &s_pDev->DevIntrf)
	{
		WifiClose(s_pDev);
	}
}

static bool Begin(WifiDev_t *pDev)
{
	if (!pDev || pDev != s_pDev || s_InCall || s_InNotify ||
		!Esp32WifiStationStatus().bReady)
	{
		return false;
	}
	s_InCall = true;
	return true;
}

static bool Complete(const char *pName, int Result)
{
	s_Error = Result;
	s_InCall = false;
	if (Result)
	{
		SysLogPrintf(SysLogGet(), "Wi-Fi %s refused: %d\r\n", pName, Result);
	}
	return Result == 0;
}

bool WifiInit(WifiDev_t *pDev, const WifiCfg_t *pCfg)
{
	Esp32WifiMemPool_t pools[ESP32_WIFI_MEM_POOL_MAX];
	Esp32WifiStationCfg_t cfg = {};
	uint32_t i;
	bool result;

	if (!pDev || !pCfg || pCfg->DevNo != 0 || !pCfg->pPools || !pCfg->PoolCount ||
		pCfg->PoolCount > ESP32_WIFI_MEM_POOL_MAX || s_InCall || s_InNotify ||
		Esp32WifiStationStatus().bOwned)
	{
		return false;
	}
	for (i = 0; i < pCfg->PoolCount; i++)
	{
		pools[i] = {pCfg->pPools[i].pMem, pCfg->pPools[i].BlockSize, pCfg->pPools[i].Count};
	}
	cfg.pPools = pools;
	cfg.PoolCount = pCfg->PoolCount;
	cfg.pTimerCfg = pCfg->pTimerCfg;
	memcpy(cfg.Country, pCfg->Country, sizeof(cfg.Country));
	cfg.EvtCB = pCfg->EvtCB;
	cfg.Notify = Notify;
	s_pDev = pDev;
	s_Handler = pCfg->WifiEvtCB;
	s_pContext = pCfg->pContext;
	s_Error = 0;
	s_InCall = true;
	result = Esp32WifiStationInit(pDev, &cfg);
	if (result)
	{
		pDev->DevIntrf.PowerOff = PowerOff;
	}
	s_InCall = false;
	return result;
}

bool WifiClose(WifiDev_t *pDev)
{
	bool result;

	if (!pDev || pDev != s_pDev || s_InCall || s_InNotify)
	{
		return false;
	}
	if (!Esp32WifiStationStatus().bOwned)
	{
		return true;
	}
	s_InCall = true;
	result = Esp32WifiStationShutdown(pDev);
	if (result)
	{
		s_Handler = nullptr;
		s_pContext = nullptr;
	}
	s_InCall = false;
	return result;
}

WifiStatus_t WifiStatus(WifiDev_t *pDev)
{
	WifiStatus_t result = {};
	Esp32WifiStationStatus_t status;

	if (pDev && pDev == s_pDev)
	{
		status = Esp32WifiStationStatus();
		result.bReady = status.bReady;
		result.bOwned = status.bOwned;
		result.bConnected = status.bReady && NetIntrfLinkUp(pDev);
		result.Error = status.Error ? status.Error : s_Error;
		result.CloseError = status.CleanupError;
	}
	return result;
}

bool WifiConnect(WifiDev_t *pDev, const WifiNetworkCfg_t *pCfg)
{
	Esp32WifiNetworkCfg_t cfg = {};
	volatile uint8_t *wipe = (volatile uint8_t *)&cfg;
	size_t i;
	int result;

	if (!Begin(pDev))
	{
		return false;
	}
	if (!pCfg || pCfg->Security != WIFI_SECURITY_WPA2_PSK)
	{
		return Complete("connect", 0x102);
	}
	memcpy(cfg.Ssid, pCfg->Ssid, sizeof(cfg.Ssid));
	memcpy(cfg.Password, pCfg->Password, sizeof(cfg.Password));
	memcpy(cfg.Bssid, pCfg->Bssid, sizeof(cfg.Bssid));
	cfg.Channel = pCfg->Channel;
	cfg.bBssid = pCfg->bBssid;
	cfg.bPmfRequired = pCfg->bPmfRequired;
	result = Esp32WifiStationConnect(pDev, &cfg);
	for (i = 0; i < sizeof(cfg); i++)
	{
		wipe[i] = 0;
	}
	return Complete("connect", result);
}

bool WifiDisconnect(WifiDev_t *pDev)
{
	if (!Begin(pDev))
	{
		return false;
	}
	return Complete("disconnect", Esp32WifiStationDisconnect(pDev));
}

bool WifiScan(WifiDev_t *pDev)
{
	if (!Begin(pDev))
	{
		return false;
	}
	return Complete("scan", Esp32WifiStationScan(pDev));
}

bool WifiScanResults(WifiDev_t *pDev, WifiScanResult_t *pRecords, uint16_t *pCount)
{
	int result;

	if (!Begin(pDev))
	{
		if (pCount)
		{
			*pCount = 0;
		}
		return false;
	}
	result = Esp32WifiStationScanResults(pDev, pRecords, pCount);
	if (result && pCount)
	{
		*pCount = 0;
	}
	return Complete("scan results", result);
}
