/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Compile this caller as C: no target or C++ headers are required.
 */
#include <assert.h>
#include <string.h>
#include "net/wifi.h"

void WifiDeviceCCheck(const WifiCfg_t *pCfg)
{
	WifiDev_t dev = {0};
	WifiNetworkCfg_t network = {0};
	WifiScanResult_t record;
	uint16_t count = 1;

	memcpy(network.Ssid, "test", 5);
	memcpy(network.Password, "password", 9);
	network.Security = WIFI_SECURITY_WPA2_PSK;
	assert(WifiInit(&dev, pCfg));
	assert(WifiStatus(&dev).bReady);
	assert(WifiScan(&dev));
	assert(WifiScanResults(&dev, &record, &count));
	assert(count == 1 && record.Security == WIFI_SECURITY_WPA2_PSK);
	assert(WifiConnect(&dev, &network));
	assert(WifiDisconnect(&dev));
	assert(WifiClose(&dev));
	assert(!WifiStatus(&dev).bOwned);
}
