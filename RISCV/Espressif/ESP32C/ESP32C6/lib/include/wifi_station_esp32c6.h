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
#include "wifi_esp32c6.h"
#include "wifi_crypto_esp32c6.h"

typedef struct {
	const Esp32WifiMemPool_t *pPools;
	uint32_t PoolCount;
	const TimerCfg_t *pTimerCfg;
	const Esp32WifiCrypto_t *pCrypto;	//!< nullptr selects the IOsonata Crypto adapter.
	char Country[3];
	DevIntrfEvtHandler_t EvtCB;
	Esp32WifiNotifyHandler_t Notify;
	void *pContext;
} Esp32WifiStationCfg_t;

enum ESP32_WIFI_START_STAGE {
	ESP32_WIFI_START_NONE,
	ESP32_WIFI_START_CONFIG,
	ESP32_WIFI_START_MEMORY,
	ESP32_WIFI_START_INTERRUPT,
	ESP32_WIFI_START_SYSTEM,
	ESP32_WIFI_START_CLOCK,
	ESP32_WIFI_START_EVENT,
	ESP32_WIFI_START_CONTROL,
	ESP32_WIFI_START_TIMER,
	ESP32_WIFI_START_RADIO,
	ESP32_WIFI_START_NOTIFY,
	ESP32_WIFI_START_VENDOR,
	ESP32_WIFI_START_STORAGE,
	ESP32_WIFI_START_MODE,
	ESP32_WIFI_START_COUNTRY,
	ESP32_WIFI_START_POWER,
	ESP32_WIFI_START_RADIO_START,
	ESP32_WIFI_START_ATTACH,
	ESP32_WIFI_START_READY,
	ESP32_WIFI_START_CRYPTO,
};

typedef struct {
	ESP32_WIFI_START_STAGE Stage;
	int32_t Error;
	int32_t CleanupError;
	bool bReady;
	bool bOwned;
} Esp32WifiStationStatus_t;

// Internal initialization for one foreground station owner, following the
// existing controller-start / NetIntrf attach pattern. Requires calibrated LF,
// XTAL radio reference, caller-owned pools and an unused protocol Timer device.
// Pool buffers and the device must remain alive while Status.bOwned is true,
// including after a failed start whose cleanup could not complete. Config and
// pool descriptions are copied; callbacks/context must outlive the station.
// Starts station mode with RAM storage, caller-selected country and PS_NONE.
// No SSID, scan, connection, WPA supplicant or IP session is started here.
// Init/Shutdown and deferred Wi-Fi/IP processing use the same foreground owner.
// Notification handlers must queue lifecycle requests, not call them inline.
bool Esp32WifiStationInit(NetIntrfDev_t *pDev, const Esp32WifiStationCfg_t *pCfg);

// Stop IP and finish transfers first. A failed stop/deinit retains resources
// for retry; never release memory/interrupts underneath a live vendor radio.
// Already queued notifications must drain before starting another session.
bool Esp32WifiStationShutdown(NetIntrfDev_t *pDev);

// Check on the foreground owner. Positive errors are vendor status codes.
// Negative adapter errors: -100 + IRQ status, -200 + control status,
// -300 + timer status, -400 + radio status, -500 + notification status;
// -600 means an unsupported queue/event-group/retention callback was used.
// Other negative errors: -1 adapter setup, -2 LF calibration/root, -3 attach,
// -4 detach, -5 timer release, -6 notifications, -7 outstanding pool blocks,
// -8 crypto initialization.
// The first startup error survives cleanup. CleanupError is separate. Errors
// also go through the already configured SysLog; no driver logging is changed.
Esp32WifiStationStatus_t Esp32WifiStationStatus(void);

#endif
