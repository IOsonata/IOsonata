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
#include "wifi_station_esp32c6.h"
#include "wifi_wpa_esp32c6.h"
extern "C" {
#include "esp_wifi.h"
int esp_wifi_set_config(wifi_interface_t Interface, wifi_config_t *pConfig);
int esp_wifi_connect_internal(void);
int esp_wifi_disconnect_internal(void);
int esp_wifi_scan_start(const wifi_scan_config_t *pConfig, bool Block);
int esp_wifi_scan_get_ap_num(uint16_t *pCount);
int esp_wifi_scan_get_ap_record(wifi_ap_record_t *pRecord);
int esp_wifi_clear_ap_list(void);
}

static_assert(sizeof(wifi_config_t) == 184, "C6 station config ABI");
static_assert(offsetof(wifi_sta_config_t, threshold) == 116, "C6 security threshold ABI");
static_assert(offsetof(wifi_sta_config_t, pmf_cfg) == 128, "C6 PMF config ABI");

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

static void Wipe(void *pData, size_t Length)
{
	volatile uint8_t *p = (volatile uint8_t *)pData;

	while (Length--)
	{
		*p++ = 0;
	}
}

int Esp32WifiRequestConnect(const Esp32WifiNetworkCfg_t *pCfg)
{
	wifi_config_t config = {};
	size_t ssidLen;
	size_t passwordLen;
	size_t i;
	uint8_t any = 0;
	char c;
	int result;

	if (!pCfg)
	{
		return ESP_ERR_INVALID_ARG;
	}
	ssidLen = strnlen(pCfg->Ssid, sizeof(pCfg->Ssid));
	passwordLen = strnlen(pCfg->Password, sizeof(pCfg->Password));
	if (!ssidLen || ssidLen > 32 || passwordLen < 8 || passwordLen > 64 || pCfg->Channel > 14)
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
		memcpy(config.sta.bssid, pCfg->Bssid, sizeof(config.sta.bssid));
	}
	memcpy(config.sta.ssid, pCfg->Ssid, ssidLen);
	memcpy(config.sta.password, pCfg->Password, passwordLen);
	config.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
	config.sta.bssid_set = pCfg->bBssid;
	config.sta.channel = pCfg->Channel;
	config.sta.threshold.rssi = -127;
	config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
	config.sta.pmf_cfg = {true, pCfg->bPmfRequired};
	result = esp_wifi_set_config(WIFI_IF_STA, &config);
	Wipe(&config, sizeof(config));
	if (!result)
	{
		result = esp_wifi_connect_internal();
	}
	return result;
}

int Esp32WifiRequestDisconnect(void)
{
	return esp_wifi_disconnect_internal();
}

int Esp32WifiRequestScan(void)
{
	return esp_wifi_scan_start(nullptr, false);
}

int Esp32WifiRequestScanResults(Esp32WifiAccessPoint_t *pRecords, uint16_t *pCount)
{
	wifi_ap_record_t record;
	uint16_t capacity;
	uint16_t total = 0;
	uint16_t count = 0;
	int result;
	int release;

	if (!pCount || (!pRecords && *pCount))
	{
		return ESP_ERR_INVALID_ARG;
	}
	capacity = *pCount;
	*pCount = 0;
	result = esp_wifi_scan_get_ap_num(&total);
	while (!result && count < total && count < capacity)
	{
		result = esp_wifi_scan_get_ap_record(&record);
		if (!result)
		{
			memcpy(pRecords[count].Ssid, record.ssid, sizeof(pRecords[count].Ssid));
			pRecords[count].Ssid[32] = 0;
			memcpy(pRecords[count].Bssid, record.bssid, sizeof(record.bssid));
			pRecords[count].Channel = record.primary;
			pRecords[count].Rssi = record.rssi;
			pRecords[count].Security = Esp32WifiSecurity(record.authmode);
			count++;
		}
	}
	release = esp_wifi_clear_ap_list();
	*pCount = count;
	return result ? result : release;
}
