/**-------------------------------------------------------------------------
@file	wifi_request_esp32c6.cpp

@brief	ESP32-C6 station scan and connection requests.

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
#include "wifi_sta_esp32c6.h"
#include "wifi_wpa_esp32c6.h"
extern "C" {
#include "esp_wifi.h"
}

WIFI_SECURITY Esp32WifiSecurity(int AuthMode)
{
	switch (AuthMode)
	{
		case WIFI_AUTH_OPEN: return WIFI_SECURITY_OPEN;
		case WIFI_AUTH_WEP: return WIFI_SECURITY_WEP;
		case WIFI_AUTH_WPA_PSK: return WIFI_SECURITY_WPA_PSK;
		case WIFI_AUTH_WPA2_PSK: return WIFI_SECURITY_WPA2_PSK;
		case WIFI_AUTH_WPA_WPA2_PSK: return WIFI_SECURITY_WPA_WPA2_PSK;
		case WIFI_AUTH_WPA3_PSK:
		case WIFI_AUTH_WPA3_EXT_PSK:
		case WIFI_AUTH_WPA3_EXT_PSK_MIXED_MODE:
			return WIFI_SECURITY_WPA3_PSK;
		case WIFI_AUTH_WPA2_WPA3_PSK:
			return WIFI_SECURITY_WPA2_WPA3_PSK;
		case WIFI_AUTH_ENTERPRISE:
		case WIFI_AUTH_WPA_ENTERPRISE:
		case WIFI_AUTH_WPA3_ENTERPRISE:
		case WIFI_AUTH_WPA2_WPA3_ENTERPRISE:
		case WIFI_AUTH_WPA3_ENT_192:
			return WIFI_SECURITY_ENTERPRISE;
		case WIFI_AUTH_OWE: return WIFI_SECURITY_OWE;
		default: return WIFI_SECURITY_UNKNOWN;
	}
}

int Esp32WifiRequestConnect(const Esp32WifiNetworkCfg_t *pCfg)
{
	size_t ssidLen;
	size_t passwordLen;
	size_t i;
	uint8_t any = 0;
	char c;

	if (!pCfg)
	{
		return ESP_ERR_INVALID_ARG;
	}
	ssidLen = strnlen(pCfg->Ssid, sizeof(pCfg->Ssid));
	passwordLen = strnlen(pCfg->Password, sizeof(pCfg->Password));
	if (!ssidLen || ssidLen > 32 || passwordLen < 8 || passwordLen > 64 || pCfg->Channel > 11)
	{
		return ESP_ERR_INVALID_ARG;
	}
	for (i = 0; i < passwordLen; i++)
	{
		c = pCfg->Password[i];
		if ((passwordLen == 64 && !((c >= '0' && c <= '9') ||
			(c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))) ||
			(passwordLen < 64 && (c < 32 || c > 126)))
		{
			return ESP_ERR_INVALID_ARG;
		}
	}
	if (pCfg->bBssid)
	{
		for (i = 0; i < sizeof(pCfg->Bssid); i++)
		{
			any |= pCfg->Bssid[i];
		}
		if (!any || (pCfg->Bssid[0] & 1))
		{
			return ESP_ERR_INVALID_ARG;
		}
	}
	return Esp32WifiStaBegin(pCfg);
}

int Esp32WifiRequestScan(void)
{
	return Esp32WifiStaScan();
}

int Esp32WifiRequestScanResults(Esp32WifiAccessPoint_t *pRecords, uint16_t *pCount)
{
	return Esp32WifiStaScanResults(pRecords, pCount);
}
