// SPDX-License-Identifier: MIT
// Copyright (c) 2026 I-SYST inc.
// Capture requests at the pinned vendor ABI; no radio behavior is simulated.
#include <string.h>
#include "wifi_station_esp32c6.h"
#include "wifi_wpa_esp32c6.h"
extern "C" {
#include "esp_wifi.h"

Esp32WifiNetworkCfg_t test_network;
Esp32WifiAccessPoint_t test_records[2];
wifi_config_t test_request_config;
unsigned test_request_calls[6];
unsigned test_request_error;
unsigned test_scan_error;
unsigned test_scan_count;
unsigned test_scan_read;
uint16_t test_record_count;

int esp_wifi_set_config(wifi_interface_t Interface, wifi_config_t *pConfig)
{
	if (Interface != WIFI_IF_STA)
	{
		__builtin_trap();
	}
	test_request_calls[0]++;
	test_request_config = *pConfig;
	return test_request_error;
}

int esp_wifi_connect_internal(void)
{
	test_request_calls[1]++;
	return 0;
}

int esp_wifi_disconnect_internal(void)
{
	test_request_calls[2]++;
	return test_request_error;
}

int esp_wifi_scan_start(const wifi_scan_config_t *pConfig, bool Block)
{
	if (pConfig || Block)
	{
		__builtin_trap();
	}
	test_request_calls[3]++;
	return test_request_error;
}

int esp_wifi_scan_get_ap_num(uint16_t *pCount)
{
	*pCount = test_scan_count;
	test_request_calls[4]++;
	return test_request_error;
}

int esp_wifi_scan_get_ap_record(wifi_ap_record_t *pRecord)
{
	if (test_scan_error && test_scan_read == 1)
	{
		return test_scan_error;
	}
	*pRecord = {};
	memset(pRecord->ssid, 'A' + test_scan_read, sizeof(pRecord->ssid));
	pRecord->bssid[0] = 2;
	pRecord->bssid[5] = test_scan_read;
	pRecord->primary = 1 + test_scan_read;
	pRecord->rssi = -40 - test_scan_read;
	pRecord->authmode = WIFI_AUTH_WPA2_PSK;
	test_scan_read++;
	return 0;
}

int esp_wifi_clear_ap_list(void)
{
	test_request_calls[5]++;
	test_scan_count = 0;
	return 0;
}

void test_request_prepare(void)
{
	test_network = {};
	memcpy(test_network.Ssid, "IEEE", 4);
	memcpy(test_network.Password, "password", 8);
	test_network.Bssid[0] = 2;
	test_network.Bssid[5] = 7;
	test_network.bBssid = true;
	test_network.Channel = 11;
	test_network.bPmfRequired = true;
	test_scan_count = 3;
	test_record_count = 2;
}

int test_request(unsigned Which)
{
	switch (Which)
	{
		case 0:
			return Esp32WifiRequestConnect(&test_network);
		case 1:
			return Esp32WifiRequestDisconnect();
		case 2:
			return Esp32WifiRequestScan();
		case 3:
			return Esp32WifiRequestScanResults(test_records, &test_record_count);
		case 4:
			return Esp32WifiRequestConnect(nullptr);
	}
	return -1;
}
}
