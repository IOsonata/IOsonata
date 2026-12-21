/**-------------------------------------------------------------------------
@file	wifi_station_esp32c6.h

@brief	ESP32-C6 private station startup and resource ownership.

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

#ifndef __WIFI_STATION_ESP32C6_H__
#define __WIFI_STATION_ESP32C6_H__

#include "coredev/timer.h"
#include "net/wifi.h"
#include "wifi_esp32c6.h"
#include "wifi_osi_esp32c6.h"

typedef struct {
	int32_t Error;
	int32_t CleanupError;
	bool bReady;
	bool bOwned;
} Esp32WifiStationStatus_t;



// Station commands on the same foreground owner as Init. Return zero
// when accepted, positive argument errors, or negative ownership/state
// and adapter errors. Disconnect returns zero when already disconnected.
// Connect is asynchronous; only CONNECTED brings NetIntrf up. The configuration
// is copied to station RAM. Caller may wipe its password after this call.
// SSID is a terminated string (1..32 bytes); password is 8..63 printable ASCII
// characters or 64 hex PMK digits. Only WPA2-Personal with CCMP is supported.
// Channel 0 scans 1..11; nonzero selects one of those channels.
int Esp32WifiStationConnect(NetIntrfDev_t *pDev, const WifiNetworkCfg_t *pCfg);
int Esp32WifiStationDisconnect(NetIntrfDev_t *pDev);
int Esp32WifiStationScan(NetIntrfDev_t *pDev);

// Read after SCAN_DONE on the foreground owner, outside the notification
// callback. Count is capacity on entry and records copied on return. Releases
// the fixed scan list, including results exceeding capacity.
int Esp32WifiStationScanResults(NetIntrfDev_t *pDev, WifiScanResult_t *pRecords, uint16_t *pCount);

// One foreground station owner, using the independent packet engine and the
// existing NetIntrf attach pattern. Requires a 40 MHz XTAL reference, caller
// pools and configured SysLog. No dedicated Timer device is claimed.
// Pool buffers/device must remain alive while Status.bOwned is true. Pool
// descriptions and configuration are copied; callbacks must outlive the owner.
// WPA2-Personal/CCMP only, with optional/required PMF. No IP is started here.
// Notification handlers queue lifecycle requests instead of calling inline.
// Queue one station event for the notification receiver. pData is nullptr
// for an event without data.
bool Esp32WifiNotifyPost(int32_t Event, const WifiEvtData_t *pData);
bool Esp32WifiStationInit(NetIntrfDev_t *pDev, const WifiCfg_t *pCfg, Esp32WifiNotifyHandler_t Notify);

// Stop IP and finish interface transfers first. Reset DMA before releasing
// frame/key/pool storage. A failed cleanup that still owns resources reports
// bOwned; packet guard/clock verification can fail after hardware is released.
// Drain already queued notifications before restarting.
bool Esp32WifiStationShutdown(NetIntrfDev_t *pDev);

// Inspect on the foreground owner. -1 setup, -3 attach, -6 notification,
// -7 outstanding pool blocks, -8 Crypto setup, -100 packet engine,
// -700 supplicant/deadline processing. Startup/runtime errors and CleanupError
// are separate; errors persist for diagnosis until the next initialization.
Esp32WifiStationStatus_t Esp32WifiStationStatus(void);

#endif
