/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Portable Wi-Fi interface checks. The private station owner is a fixture;
 * run_wifi_native.py checks that owner, requests, WPA and IP together.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "net/wifi.h"
#include "syslog.h"
#include "wifi_station_esp32c6.h"
extern "C" {
void WifiDeviceCCheck(const WifiCfg_t *);
}

static Esp32WifiStationStatus_t s_Status;
static WifiCfg_t s_Config;
static Esp32WifiNotifyHandler_t s_Notify;
static WifiNetworkCfg_t s_Network;
static NetIntrfDev_t *s_Device;
static int s_InitError;
static int s_CloseError;
static int s_CommandError;
static bool s_RetainOnFailure;
static bool s_Link;
static unsigned s_Commands;
static unsigned s_Events;
static WifiEvtData_t s_EventData;
static WIFI_EVT s_Event;
static int s_Context;
static Wifi s_Wifi;

static bool Link(NetIntrfDev_t *pDev)
{
	assert(pDev == s_Device);
	return s_Link;
}

bool Esp32WifiStationInit(NetIntrfDev_t *pDev, const WifiCfg_t *pCfg, Esp32WifiNotifyHandler_t Notify)
{
	assert(!s_Status.bOwned);
	assert(pCfg);
	if (memcmp(pCfg->Country, "CA", 3) != 0)
	{
		// The station refuses a country it does not know
		return false;
	}
	s_Device = pDev;
	s_Config = *pCfg;
	s_Notify = Notify;
	pDev->LinkUp = Link;
	pDev->DevIntrf.EvtCB = pCfg->EvtCB;
	s_Status = {s_InitError, 0, s_InitError == 0,
		s_InitError == 0 || s_RetainOnFailure};
	return s_InitError == 0;
}

bool Esp32WifiStationShutdown(NetIntrfDev_t *pDev)
{
	assert(pDev == s_Device && s_Status.bOwned);
	s_Status.bReady = false;
	s_Status.CleanupError = s_CloseError;
	if (s_CloseError)
	{
		return false;
	}
	s_Status.bOwned = false;
	s_Link = false;
	return true;
}

Esp32WifiStationStatus_t Esp32WifiStationStatus(void)
{
	return s_Status;
}

int Esp32WifiStationConnect(NetIntrfDev_t *pDev, const WifiNetworkCfg_t *pCfg)
{
	assert(pDev == s_Device && s_Status.bReady);
	s_Network = *pCfg;
	s_Commands++;
	return s_CommandError;
}

int Esp32WifiStationDisconnect(NetIntrfDev_t *pDev)
{
	assert(pDev == s_Device && s_Status.bReady);
	s_Commands++;
	return s_CommandError;
}

int Esp32WifiStationScan(NetIntrfDev_t *pDev)
{
	assert(pDev == s_Device && s_Status.bReady);
	s_Commands++;
	return s_CommandError;
}

int Esp32WifiStationScanResults(NetIntrfDev_t *pDev, WifiScanResult_t *pRecords, uint16_t *pCount)
{
	assert(pDev == s_Device && s_Status.bReady);
	s_Commands++;
	assert(pCount);
	if (*pCount)
	{
		assert(pRecords);
		*pRecords = {};
		pRecords->Security = WIFI_SECURITY_WPA2_PSK;
		*pCount = 1;
	}
	return s_CommandError;
}

SysLog_t *SysLogGet(void)
{
	return nullptr;
}

int SysLogPrintf(SysLog_t *, const char *, ...)
{
	return 0;
}

static void Event(WifiDev_t *pDev, WIFI_EVT Event, const WifiEvtData_t *pData, void *pContext)
{
	unsigned commands = s_Commands;

	assert(pDev == s_Device && pContext == &s_Context);
	assert(!WifiScan(pDev));
	assert(!WifiClose(pDev));
	assert(s_Commands == commands);
	s_Event = Event;
	s_EventData = *pData;
	s_Events++;
}

int main()
{
	WifiCfg_t cfg = {0, "CA", nullptr, Event, &s_Context};
	WifiCfg_t invalid;
	WifiDev_t other = {};
	WifiNetworkCfg_t network = {};
	WifiEvtData_t connected = {};
	WifiEvtData_t disconnected = {};
	WifiEvtData_t scan = {};
	uint8_t unaligned[sizeof(connected) + 1];
	DeviceIntrf *base = &s_Wifi;
	WifiStatus_t status;
	WifiScanResult_t record;
	unsigned events;
	unsigned commands;
	uint16_t count;

	assert(!WifiInit(nullptr, &cfg));
	assert(!s_Wifi.Init({}));
	invalid = cfg;
	invalid.DevNo = 1;
	assert(!s_Wifi.Init(invalid));
	assert(!s_Wifi.Status().bOwned);
	assert(s_Wifi.Init(cfg));
	assert((DevIntrf_t *)*base == &((WifiDev_t *)s_Wifi)->DevIntrf);
	assert(!WifiInit(&other, &cfg) && !WifiScan(&other));
	assert(!s_Wifi.Init(cfg));
	memcpy(network.Ssid, "example", 8);
	memcpy(network.Password, "password", 9);
	network.Channel = 6;
	network.Security = WIFI_SECURITY_WPA3_PSK;
	commands = s_Commands;
	assert(!s_Wifi.Connect(network));
	assert(s_Commands == commands && s_Wifi.Status().Error == 0x102);
	network.Security = WIFI_SECURITY_WPA2_PSK;
	// Descriptions WifiConnect refuses before the station sees them
	network.Channel = 12;
	assert(!s_Wifi.Connect(network) && s_Commands == commands && s_Wifi.Status().Error == 0x102);
	network.Channel = 6;
	memcpy(network.Password, "1234567", 8);
	assert(!s_Wifi.Connect(network) && s_Commands == commands);
	memcpy(network.Password, "pass\x01word", 10);
	assert(!s_Wifi.Connect(network) && s_Commands == commands);
	memset(network.Password, 'a', 64);
	network.Password[10] = 'g';
	assert(!s_Wifi.Connect(network) && s_Commands == commands);
	memset(network.Password, 0, sizeof(network.Password));
	memcpy(network.Password, "password", 9);
	network.Ssid[0] = 0;
	assert(!s_Wifi.Connect(network) && s_Commands == commands);
	memcpy(network.Ssid, "example", 8);
	network.bBssid = true;
	assert(!s_Wifi.Connect(network) && s_Commands == commands);
	network.Bssid[0] = 1;
	assert(!s_Wifi.Connect(network) && s_Commands == commands);
	network.Bssid[0] = 2;
	assert(s_Wifi.Connect(network));
	memset(&network, 0, sizeof(network));
	assert(strcmp(s_Network.Password, "password") == 0 && s_Network.Channel == 6);
	assert(s_Wifi.Status().Error == 0 && !s_Wifi.Status().bConnected);

	memset(connected.Ssid, 'A', 32);
	connected.Channel = 11;
	connected.Security = WIFI_SECURITY_WPA2_PSK;
	memset(connected.Bssid, 0x12, sizeof(connected.Bssid));
	memcpy(unaligned + 1, &connected, sizeof(connected));
	s_Link = true;
	s_Notify(WIFI_EVT_CONNECTED, unaligned + 1, sizeof(connected), nullptr);
	assert(s_Event == WIFI_EVT_CONNECTED && s_EventData.Security == WIFI_SECURITY_WPA2_PSK);
	assert(s_EventData.Ssid[32] == 0 && strlen(s_EventData.Ssid) == 32);
	assert(s_EventData.Channel == 11 && s_EventData.Bssid[5] == 0x12);
	assert(s_Wifi.LinkUp() && s_Wifi.Status().bConnected);
	events = s_Events;
	s_Notify(WIFI_EVT_CONNECTED, &connected, sizeof(connected) - 1, nullptr);
	s_Notify(WIFI_EVT_CONNECTED, nullptr, sizeof(connected), nullptr);
	s_Notify(0x7fff, &connected, sizeof(connected), nullptr);
	assert(s_Events == events);
	disconnected.Reason = 15;
	s_Link = false;
	s_Notify(WIFI_EVT_DISCONNECTED, &disconnected, sizeof(disconnected), nullptr);
	assert(s_Event == WIFI_EVT_DISCONNECTED && s_EventData.Reason == 15);
	assert(!s_Wifi.Status().bConnected);
	scan.Count = 20;
	scan.Status = 2;
	s_Notify(WIFI_EVT_SCAN_DONE, &scan, sizeof(scan), nullptr);
	assert(s_Event == WIFI_EVT_SCAN_DONE && s_EventData.Count == 20 && s_EventData.Status == 2);
	count = 0;
	assert(s_Wifi.ScanResults(nullptr, &count) && count == 0);
	s_Notify(WIFI_EVT_STARTED, nullptr, 0, nullptr);
	assert(s_Event == WIFI_EVT_STARTED);
	s_Notify(WIFI_EVT_STOPPED, nullptr, 0, nullptr);
	assert(s_Event == WIFI_EVT_STOPPED);

	s_CommandError = 0x3006;
	assert(!s_Wifi.Scan() && s_Wifi.Status().Error == s_CommandError);
	count = 1;
	assert(!s_Wifi.ScanResults(&record, &count) && count == 0);
	s_CommandError = 0;
	assert(s_Wifi.Disconnect() && s_Wifi.Status().Error == 0);
	s_CloseError = 17;
	assert(!s_Wifi.Close());
	status = s_Wifi.Status();
	assert(status.bOwned && !status.bReady && status.CloseError == 17);
	assert(!WifiInit(&other, &cfg));
	s_CloseError = 0;
	assert(s_Wifi.Close() && !s_Wifi.Status().bOwned);
	events = s_Events;
	s_Notify(WIFI_EVT_STARTED, nullptr, 0, nullptr);
	assert(s_Events == events);
	assert(s_Wifi.Close());
	count = 8;
	assert(!s_Wifi.ScanResults(nullptr, &count) && count == 0);
	s_InitError = 23;
	assert(!s_Wifi.Init(cfg));
	assert(s_Wifi.Status().Error == 23 && !s_Wifi.Status().bOwned);
	s_RetainOnFailure = true;
	assert(!s_Wifi.Init(cfg));
	assert(s_Wifi.Status().bOwned && s_Wifi.Status().Error == 23);
	assert(!WifiInit(&other, &cfg));
	assert(s_Wifi.Close());
	s_InitError = 0;
	s_RetainOnFailure = false;
	assert(s_Wifi.Init(cfg));
	base->PowerOff();
	assert(!s_Wifi.Status().bOwned);
	WifiDeviceCCheck(&cfg);
	puts("Portable Wi-Fi C/C++ API, events, ownership and failure checks PASS");
	return 0;
}
