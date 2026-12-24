/**-------------------------------------------------------------------------
@file	wifi.h

@brief	Wi-Fi station frame interface and foreground event scheduling.

@author	Hoang Nguyen Hoan
@date	Dec. 17, 2026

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

#ifndef __WIFI_H__
#define __WIFI_H__

#include <stdint.h>
#include <stdbool.h>
#include "net/net_intrf.h"

/// Deferred Wi-Fi work. The owner calls Handler with the queued values.
typedef void (*WifiEvtQueHandler_t)(uint32_t EvtId, void *pCtx);

#define WIFI_SSID_SIZE 33
#define WIFI_PASSWORD_SIZE 65

typedef NetIntrfDev_t WifiDev_t;

/// Security reported by scan/connection events; independent of vendor values.
typedef enum {
	WIFI_SECURITY_UNKNOWN,
	WIFI_SECURITY_OPEN,
	WIFI_SECURITY_WEP,
	WIFI_SECURITY_WPA_PSK,
	WIFI_SECURITY_WPA2_PSK,
	WIFI_SECURITY_WPA_WPA2_PSK,
	WIFI_SECURITY_WPA3_PSK,
	WIFI_SECURITY_WPA2_WPA3_PSK,
	WIFI_SECURITY_ENTERPRISE,
	WIFI_SECURITY_OWE,
} WIFI_SECURITY;

typedef enum {
	WIFI_EVT_STARTED,
	WIFI_EVT_STOPPED,
	WIFI_EVT_SCAN_DONE,
	WIFI_EVT_CONNECTED,
	WIFI_EVT_DISCONNECTED,
} WIFI_EVT;

typedef struct {
	int32_t Status;		//!< Scan result: zero success, nonzero failure.
	uint16_t Count;		//!< Number reported by scan completion.
	uint16_t Reason;		//!< IEEE 802.11 or target disconnection reason.
	char Ssid[WIFI_SSID_SIZE];
	uint8_t Bssid[NET_INTRF_ADDR_SIZE];
	uint8_t Channel;
	WIFI_SECURITY Security;
} WifiEvtData_t;

/// Foreground notification. Data is valid only during the callback. Queue
/// station commands until after this callback returns. IP uses DevIntrf.EvtCB
/// independently; attaching IP does not replace this station notification.
typedef void (*WifiEvtHandler_t)(WifiDev_t *pDev, WIFI_EVT Event,
								const WifiEvtData_t *pData, void *pContext);

typedef struct {
	char Ssid[WIFI_SSID_SIZE];
	char Password[WIFI_PASSWORD_SIZE];
	uint8_t Bssid[NET_INTRF_ADDR_SIZE];
	uint8_t Channel;		//!< Zero for no hint; subject to country rules.
	bool bBssid;
	bool bPmfRequired;
	WIFI_SECURITY Security;
} WifiNetworkCfg_t;

typedef struct {
	int DevNo;
	char Country[3];				//!< Two-letter country code, terminated.
	DevIntrfEvtHandler_t EvtCB;
	WifiEvtHandler_t WifiEvtCB;
	void *pContext;
	WifiNetworkCfg_t Network;		//!< Access point the station joins, empty Ssid for none
} WifiCfg_t;

typedef struct __Wifi_Scan_Result {
	char Ssid[WIFI_SSID_SIZE];
	uint8_t Bssid[NET_INTRF_ADDR_SIZE];
	uint8_t Channel;
	int8_t Rssi;
	WIFI_SECURITY Security;
} WifiScanResult_t;

typedef struct {
	bool bReady;
	bool bOwned;
	bool bConnected;
	int32_t Error;		//!< Target error; startup faults take precedence.
	int32_t CloseError;	//!< Separate resource-release error, retry Close.
} WifiStatus_t;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief	Queue Wi-Fi work for its foreground owner.
 *
 * Called from radio interrupts and from the foreground. The weak default
 * queues through AppEvtHandlerQue for AppRun or the application's own loop.
 * An application may override this function to send the three values to
 * its Wi-Fi worker. The override must accept concurrent interrupt and
 * foreground producers, preserve FIFO order, and return without running
 * Handler. The worker calls Handler(EvtId, pCtx) after removing the entry.
 *
 * All station operations and deferred handlers belong to that same owner.
 * If Wi-Fi and IP share a network interface, keep their processing and
 * socket operations on that owner as well.
 *
 * @return	true - queued
 * 			false - refused; the caller retains the work for retry
 */
bool WifiEvtQue(uint32_t EvtId, void *pCtx, WifiEvtQueHandler_t Handler);

/// Retry Wi-Fi work refused by the event queue. This only queues work; it
/// does not run radio handlers. The default AppCheckStatus calls it when
/// linked. A custom AppCheckStatus must include it for Wi-Fi. An application
/// using its own Wi-Fi queue calls it on the owner after draining that queue
/// and before waiting. Startup and shutdown are serialized with that owner.
void WifiCheckStatus(void);

/// Initialize station mode without starting IP. With an access point in
/// Network, which follows the WifiConnect rules, the station joins it, as an
/// Ethernet driver negotiates its link after Init. NetIntrf PollLink, which IP
/// calls in the foreground, joins it again after a failure or a loss, and
/// starts the station again after an error that stops it. Each failure
/// doubles the wait before the next attempt, from 2 s up to 60 s. Rate() is
/// the data rate of the station, 0 while the link is down. Reset closes the
/// station and initializes it again, keeping the event callback. Without an
/// access point the application calls WifiConnect. The device must remain
/// alive while Status.bOwned is true, including after a failed Init or Close.
/// The configuration is copied, credentials included, until WifiClose.
/// Callback context must outlive the station. Operations share one foreground
/// owner. The target port defines the valid DevNo. No heap and no implicit
/// task are created.
bool WifiInit(WifiDev_t *pDev, const WifiCfg_t *pCfg);

/// Stop IP and finish frame transfers before Close. False retains resources;
/// retry before releasing the device. Drain queued events
/// before restarting. PowerOff uses the same operation; Close reports errors.
/// Clears the copy of the configuration.
bool WifiClose(WifiDev_t *pDev);
WifiStatus_t WifiStatus(WifiDev_t *pDev);

/// Nonblocking scan/connect requests. True means accepted, not connected.
/// Connection/disconnection is reported by WifiEvtCB and NetIntrf link state.
/// The target port defines the security profiles it accepts and returns
/// false for the others. For WPA2-Personal the SSID is 1..32 bytes,
/// terminated, and the password is 8..63 printable ASCII characters or 64
/// hexadecimal PMK digits. The caller may wipe credentials after return.
/// With an access point in WifiCfg_t, PollLink joins it again after any
/// disconnection, also one asked for.
bool WifiConnect(WifiDev_t *pDev, const WifiNetworkCfg_t *pCfg);
bool WifiDisconnect(WifiDev_t *pDev);
bool WifiScan(WifiDev_t *pDev);

/// Call after SCAN_DONE, outside its callback. Count is capacity on entry and
/// records copied on success, zero on failure. Releases the entire scan list,
/// including excess results. Zero capacity/null Records discards it. Inspect
/// Status.Error on failure. Records belong to the caller.
bool WifiScanResults(WifiDev_t *pDev, WifiScanResult_t *pRecords, uint16_t *pCount);

#ifdef __cplusplus
}

class Wifi : public NetIntrf {
public:
	Wifi() = default;
	// As for caller-owned C handles, close successfully before destroying a
	// live device. A destructor cannot extend its storage after failed cleanup.
	virtual ~Wifi()
	{
		WifiClose(&vDevData);
	}

	bool Init(const WifiCfg_t &Cfg)
	{
		return WifiInit(&vDevData, &Cfg);
	}

	bool Close(void)
	{
		return WifiClose(&vDevData);
	}

	WifiStatus_t Status(void)
	{
		return WifiStatus(&vDevData);
	}

	bool Connect(const WifiNetworkCfg_t &Cfg)
	{
		return WifiConnect(&vDevData, &Cfg);
	}

	bool Disconnect(void)
	{
		return WifiDisconnect(&vDevData);
	}

	bool Scan(void)
	{
		return WifiScan(&vDevData);
	}

	bool ScanResults(WifiScanResult_t *pRecords, uint16_t *pCount)
	{
		return WifiScanResults(&vDevData, pRecords, pCount);
	}
};
#endif

#endif
