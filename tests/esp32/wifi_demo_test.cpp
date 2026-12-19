/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Real application setup, with public station/IP/socket and clock boundaries.
 * This checks application decisions, not MCU drivers or RF timing.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include "net/wifi.h"
#include "net/ip.h"
#include "net/sock_intrf.h"
#include "syslog.h"
#include "net_demo.h"
#include "wifi_net_demo.h"
#include "wifi_config.h"

static TimerDev_t s_Clock;
static WifiDev_t *s_Station;
static WifiEvtHandler_t s_Event;
static SockIntrfDev_t *s_Endpoint;
static WifiStatus_t s_Status;
static uint32_t s_Now = 0xfffff000U;
static unsigned s_Inits;
static unsigned s_Connects;
static unsigned s_Closes;
static unsigned s_IpCloses;
static bool s_InEvent;
static bool s_Ip;
static bool s_Address;
static bool s_InitWorks = true;
static bool s_IpWorks = true;
static bool s_ConnectWorks = true;
static bool s_CloseWorks = true;
static bool s_OpenWorks = true;
static bool s_LossOnOpen;
static std::string s_Log;
static std::string s_Order;

static void Event(WIFI_EVT Evt)
{
	WifiEvtData_t data = {};

	data.Reason = 200;
	data.Channel = 6;
	if (Evt == WIFI_EVT_CONNECTED)
	{
		s_Status.bConnected = true;
	}
	else if (Evt == WIFI_EVT_DISCONNECTED || Evt == WIFI_EVT_STOPPED)
	{
		s_Status.bConnected = false;
		s_Address = false;
		if (s_Endpoint)
		{
			s_Endpoint->bConnected = false;
		}
	}
	assert(s_Event);
	s_InEvent = true;
	s_Event(s_Station, Evt, &data, nullptr);
	s_InEvent = false;
}

uint32_t NetDemoNow()
{
	return s_Now;
}

bool WifiInit(WifiDev_t *pDev, const WifiCfg_t *pCfg)
{
	unsigned i;
	size_t bytes = 0;

	assert(!s_InEvent && !s_Status.bOwned && !s_Ip);
	assert(pCfg->DevNo == 0 && pCfg->pTimerCfg->DevNo == 0);
	assert(pCfg->WifiEvtCB && !pCfg->EvtCB && pCfg->PoolCount == 7);
	for (i = 0; i < pCfg->PoolCount; i++)
	{
		assert((uintptr_t)pCfg->pPools[i].pMem % 8 == 0);
		bytes += pCfg->pPools[i].BlockSize * pCfg->pPools[i].Count;
	}
	assert(bytes == 161792);
	s_Station = pDev;
	s_Event = pCfg->WifiEvtCB;
	s_Inits++;
	s_Now += 700;
	s_Status = {s_InitWorks, true, false, s_InitWorks ? 0 : -17, 0};
	return s_InitWorks;
}

WifiStatus_t WifiStatus(WifiDev_t *)
{
	return s_Status;
}

bool WifiClose(WifiDev_t *)
{
	assert(!s_InEvent && !s_Ip && !s_Endpoint);
	if (!s_Status.bOwned)
	{
		return true;
	}
	s_Closes++;
	s_Order += "W";
	s_Now += 500;
	s_Status.bReady = false;
	s_Status.bConnected = false;
	if (!s_CloseWorks)
	{
		s_Status.CloseError = -21;
		return false;
	}
	s_Status = {};
	s_Event = nullptr;
	return true;
}

bool WifiConnect(WifiDev_t *pDev, const WifiNetworkCfg_t *pCfg)
{
	assert(!s_InEvent && pDev == s_Station && s_Status.bReady && !s_Status.bConnected);
	assert(strcmp(pCfg->Ssid, WIFI_DEMO_SSID) == 0);
	assert(strcmp(pCfg->Password, WIFI_DEMO_PASSWORD) == 0);
	assert(pCfg->Security == WIFI_SECURITY_WPA2_PSK);
	s_Connects++;
	s_Now += 900;
	s_Status.Error = s_ConnectWorks ? 0 : -18;
	return s_ConnectWorks;
}

bool IpInit(const IpCfg_t *pCfg, NetIntrfDev_t *pDev, TimerDev_t *pTimer, int TrigNo)
{
	assert(!s_InEvent && !s_Ip && pCfg->bDhcp);
	assert(pDev == s_Station && pTimer == &s_Clock && TrigNo == 0);
	s_Ip = s_IpWorks;
	s_Address = false;
	return s_IpWorks;
}

void IpClose()
{
	assert(!s_InEvent && s_Ip && !s_Endpoint);
	s_IpCloses++;
	s_Order += "I";
	s_Ip = false;
	s_Address = false;
}

void IpProcess()
{
	assert(!s_InEvent && s_Ip);
}

bool IpReady()
{
	return s_Ip && s_Address && s_Status.bConnected;
}

bool IpAddress(uint8_t Addr[4])
{
	const uint8_t address[] = {192, 168, 1, 44};

	memcpy(Addr, address, sizeof(address));
	return IpReady();
}

bool SockIntrfInit(SockIntrfDev_t *pDev, const SockIntrfCfg_t *pCfg)
{
	assert(!s_InEvent && !s_Endpoint && IpReady());
	assert(pCfg->Timeout == 10000 && pCfg->SecTag == -1 && !pCfg->EvtCB);
	assert(strcmp(pCfg->pHost, "server.test") == 0 && pCfg->Port == 1234);
	s_Endpoint = pDev;
	pDev->Hdl = 1;
	pDev->Proto = pCfg->Proto;
	pDev->bConnected = s_OpenWorks;
	s_Now += 900;
	if (s_LossOnOpen)
	{
		s_Address = false;
		pDev->bConnected = false;
	}
	return pDev->bConnected;
}

void SockIntrfClose(SockIntrfDev_t *pDev)
{
	assert(!s_InEvent);
	if (s_Endpoint == pDev)
	{
		s_Order += "S";
		s_Endpoint = nullptr;
	}
	pDev->Hdl = -1;
	pDev->bConnected = false;
}

SysLog_t *SysLogGet()
{
	return nullptr;
}

int SysLogPrintf(SysLog_t *, const char *pFormat, ...)
{
	char text[256];
	va_list args;
	int count;

	va_start(args, pFormat);
	count = vsnprintf(text, sizeof(text), pFormat, args);
	va_end(args);
	assert(count >= 0 && (size_t)count < sizeof(text));
	s_Log += text;
	return count;
}

static void Process(unsigned Elapsed = 0)
{
	s_Now += Elapsed;
	NetDemoCustomProcess(s_Now);
}

static void Address()
{
	Event(WIFI_EVT_CONNECTED);
	assert(!NetDemoCustomReady());
	s_Address = true;
	Process();
	assert(NetDemoCustomReady());
}

static void Open(bool Datagram)
{
	assert(NetDemoCustomOpen(Datagram, "server.test", 1234));
	assert(NetDemoCustomConnected());
	assert(s_Endpoint->Proto == (Datagram ? SOCKINTRF_PROTO_UDP : SOCKINTRF_PROTO_TCP));
	assert(!NetDemoCustomOpen(Datagram, "server.test", 1234));
}

int main()
{
	unsigned inits;
	unsigned connects;
	DevIntrf_t *old;

	assert(!NetDemoCustomInit(nullptr));
	if (!WIFI_DEMO_SSID[0])
	{
		assert(!NetDemoCustomInit(&s_Clock) && s_Inits == 0);
		assert(s_Log.find("Set Wi-Fi SSID/password") != std::string::npos);
		puts("Wi-Fi application: empty configuration leaves radio stopped PASS");
		return 0;
	}
	assert(WifiNetDemoRng()->Enable());
	assert(NetDemoCustomInit(&s_Clock));
	assert(!NetDemoCustomReady() && !NetDemoCustomConnected());
	assert(!NetDemoCustomOpen(false, "server.test", 1234));
	Process();
	assert(s_Connects == 1);
	Address();
	assert(!NetDemoCustomOpen(false, nullptr, 1234));
	assert(!NetDemoCustomOpen(false, "server.test", 0));
	Open(false);
	old = &s_Endpoint->DevIntrf;
	inits = s_Inits;
	connects = s_Connects;
	Event(WIFI_EVT_DISCONNECTED);
	assert(!NetDemoCustomReady() && !NetDemoCustomConnected());
	assert(s_Inits == inits && s_Connects == connects); // Callback issued no commands.
	NetDemoCustomClose();
	Process();
	Process(29999);
	assert(s_Connects == connects);
	Process(1);
	assert(s_Connects == connects + 1 && s_Inits == inits); // AP reconnect retains station.
	Address();
	assert(!NetDemoCustomConnected());
	Open(true);
	assert(old == &s_Endpoint->DevIntrf); // Same static storage, fresh socket.
	NetDemoCustomClose();

	// Failed DNS/TCP open and link loss during a blocking open leave no endpoint.
	s_OpenWorks = false;
	assert(!NetDemoCustomOpen(false, "server.test", 1234) && !s_Endpoint);
	s_OpenWorks = true;
	s_LossOnOpen = true;
	assert(!NetDemoCustomOpen(false, "server.test", 1234) && !s_Endpoint);
	s_LossOnOpen = false;
	Process();
	Process(29999);
	assert(s_Status.bOwned);
	Process(1);
	assert(!s_Status.bOwned && s_Log.find("DHCP timeout") != std::string::npos);
	Process(29999);
	assert(s_Inits == inits);
	Process(1);
	assert(s_Inits == ++inits);
	Process();

	// Association timeout starts after Connect returns, including clock wrap.
	Process(29999);
	assert(s_Status.bOwned);
	Process(1);
	assert(!s_Status.bOwned && s_Log.find("connection timeout") != std::string::npos);
	Process(30000);
	Process();
	Address();
	Open(false);

	// A brief disconnect/reconnect before the pump cannot preserve the session.
	s_Order.clear();
	Event(WIFI_EVT_DISCONNECTED);
	Event(WIFI_EVT_CONNECTED);
	s_Address = true;
	assert(!NetDemoCustomConnected() && !NetDemoCustomReady());
	Process();
	assert(s_Order == "SIW" && !s_Status.bOwned);
	Process(30000);
	Process();
	Address();
	Open(false);

	// Runtime fault: close socket and IP first. Failed radio cleanup retains
	// static storage, retries at 30 s, then waits before reinitialization.
	s_Order.clear();
	s_CloseWorks = false;
	s_Status.Error = -22;
	inits = s_Inits;
	Process();
	assert(s_Order == "SIW" && s_Status.bOwned && !NetDemoCustomConnected());
	Process(29999);
	assert(s_Inits == inits && s_Order == "SIW");
	Process(1);
	assert(s_Inits == inits && s_Order == "SIWW");
	s_CloseWorks = true;
	Process(30000);
	assert(!s_Status.bOwned && s_Inits == inits);
	Process(29999);
	assert(s_Inits == inits);
	Process(1);
	assert(s_Inits == inits + 1);
	Process();
	Address();

	// A stopped station needs initialization, not only another association.
	inits = s_Inits;
	Event(WIFI_EVT_STOPPED);
	Process();
	assert(!s_Status.bOwned && !s_Ip);
	Process(30000);
	assert(s_Inits == inits + 1);
	Process();
	Address();

	// Failed IP acquisition is unwound, and initialization may retain the radio.
	s_Status.Error = -22;
	Process();
	s_IpWorks = false;
	Process(30000);
	assert(!s_Status.bOwned && !s_Ip && !NetDemoCustomReady());
	s_IpWorks = true;
	s_InitWorks = false;
	s_CloseWorks = false;
	Process(30000);
	assert(s_Status.bOwned && !s_Ip);
	s_InitWorks = true;
	s_CloseWorks = true;
	Process(30000);
	assert(!s_Status.bOwned);
	Process(30000);
	s_ConnectWorks = false;
	Process();
	assert(!s_Status.bOwned && s_Log.find("connect failed") != std::string::npos);
	s_ConnectWorks = true;
	Process(30000);
	Process();
	Address();
	Open(true);
	assert(s_Log.find("Wi-Fi IPv4 192.168.1.44") != std::string::npos);
	assert(s_Log.find("reason=200") != std::string::npos);
	assert(s_Log.find("storage retained") != std::string::npos);
	s_Status.Error = -22;
	Process(); // Release resources before static destructors.
	assert(!s_Status.bOwned && !s_Ip && !s_Endpoint);
	puts("Wi-Fi application: TCP/UDP setup, AP recovery, deadlines, retained cleanup and failure logs PASS");
	return 0;
}
