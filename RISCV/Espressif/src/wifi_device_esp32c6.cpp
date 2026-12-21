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

static WifiDev_t *s_pDev;
static WifiEvtHandler_t s_Handler;
static void *s_pContext;
static int32_t s_Error;
static bool s_InCall;
static bool s_InNotify;

// Error reported for a network description WifiConnect refuses
#define WIFI_ERROR_INVALID 0x102

static void Notify(int32_t Event, const void *pData, size_t Size, void *)
{
	WifiEvtData_t data = {};
	WIFI_EVT event = (WIFI_EVT)Event;

	if (!s_Handler || !s_pDev || Event < WIFI_EVT_STARTED || Event > WIFI_EVT_DISCONNECTED)
	{
		return;
	}
	if (event != WIFI_EVT_STARTED && event != WIFI_EVT_STOPPED)
	{
		// These events come with the event data the station filled
		if (!pData || Size != sizeof(data))
		{
			return;
		}
		memcpy(&data, pData, sizeof(data));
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
	bool result;

	if (!pDev || !pCfg || pCfg->DevNo != 0 || s_InCall || s_InNotify ||
		Esp32WifiStationStatus().bOwned)
	{
		return false;
	}
	s_pDev = pDev;
	s_Handler = pCfg->WifiEvtCB;
	s_pContext = pCfg->pContext;
	s_Error = 0;
	s_InCall = true;
	result = Esp32WifiStationInit(pDev, pCfg, Notify);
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
	size_t ssidLen;
	size_t passwordLen;
	size_t i;
	uint8_t any = 0;
	char c;
	bool valid;

	if (!Begin(pDev))
	{
		return false;
	}
	valid = pCfg && pCfg->Security == WIFI_SECURITY_WPA2_PSK && pCfg->Channel <= 11;
	if (valid)
	{
		ssidLen = strnlen(pCfg->Ssid, sizeof(pCfg->Ssid));
		passwordLen = strnlen(pCfg->Password, sizeof(pCfg->Password));
		valid = ssidLen >= 1 && ssidLen <= 32 && passwordLen >= 8 && passwordLen <= 64;
		for (i = 0; valid && i < passwordLen; i++)
		{
			// 64 characters are the PMK in hex, fewer are a printable passphrase
			c = pCfg->Password[i];
			if (passwordLen == 64)
			{
				valid = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
			}
			else
			{
				valid = c >= 32 && c <= 126;
			}
		}
		if (valid && pCfg->bBssid)
		{
			for (i = 0; i < sizeof(pCfg->Bssid); i++)
			{
				any |= pCfg->Bssid[i];
			}
			valid = any != 0 && (pCfg->Bssid[0] & 1) == 0;
		}
	}
	if (!valid)
	{
		return Complete("connect", WIFI_ERROR_INVALID);
	}

	// The station copies the description; the caller may wipe its own
	return Complete("connect", Esp32WifiStationConnect(pDev, pCfg));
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
