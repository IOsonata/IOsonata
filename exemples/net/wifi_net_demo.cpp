/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Application Wi-Fi setup for the existing NetDemoCustom hooks.
 */
#include "crypto/crypto.h"
#include "net/wifi.h"
#include "net/ip.h"
#include "net/sock_intrf.h"
#include "syslog.h"
#include "net_demo.h"
#include "wifi_net_demo.h"
#include "board.h"
#include "wifi_config.h"

#define WIFI_DEMO_WAIT_MS 30000U

static_assert(WIFI_TIMER_DEVNO != NET_DEMO_TIMER_DEVNO,
	"Wi-Fi owns its protocol timer; IP and application processing share another timer");

enum WifiDemoState {
	WIFI_DEMO_IDLE,
	WIFI_DEMO_CONNECT,
	WIFI_DEMO_ASSOCIATING,
	WIFI_DEMO_DHCP,
	WIFI_DEMO_ONLINE,
	WIFI_DEMO_RETRY,
	WIFI_DEMO_RESTART,
};

static void StationEvent(WifiDev_t *, WIFI_EVT, const WifiEvtData_t *, void *);
static const TimerCfg_t s_WifiTimerCfg = {
	.DevNo = WIFI_TIMER_DEVNO,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 1000000,
	.IntPrio = NET_DEMO_INT_PRIO,
};
// Initial C6 pool profile. Verify its high-water demand on the board before
// reducing it. All radio and supplicant allocations use these fixed buffers.
alignas(8) static uint8_t s_Pool64[64 * 32];
alignas(8) static uint8_t s_Pool128[128 * 32];
alignas(8) static uint8_t s_Pool256[256 * 32];
alignas(8) static uint8_t s_Pool512[512 * 32];
alignas(8) static uint8_t s_Pool2048[2048 * 32];
alignas(8) static uint8_t s_Pool8192[8192 * 4];
alignas(8) static uint8_t s_Pool16384[16384 * 2];
static const WifiMemPoolCfg_t s_Pools[] = {
	{s_Pool64, 64, 32},
	{s_Pool128, 128, 32},
	{s_Pool256, 256, 32},
	{s_Pool512, 512, 32},
	{s_Pool2048, 2048, 32},
	{s_Pool8192, 8192, 4},
	{s_Pool16384, 16384, 2},
};
static const WifiCfg_t s_WifiCfg = {
	.DevNo = WIFI_DEVNO,
	.pPools = s_Pools,
	.PoolCount = sizeof(s_Pools) / sizeof(s_Pools[0]),
	.pTimerCfg = &s_WifiTimerCfg,
	.Country = WIFI_DEMO_COUNTRY,
	.WifiEvtCB = StationEvent,
};
static const IpCfg_t s_IpCfg = {.bDhcp = true};
static Crypto s_Crypto;
static Wifi s_Wifi;
static SockIntrf s_Socket;
static TimerDev_t *s_pTimer;
static WifiDemoState s_State;
static uint32_t s_Since;
static bool s_IpStarted;
static bool s_LinkLost;
static bool s_StationStopped;
static bool s_EndpointOpen;
static bool s_EndpointLost;

RngEngine *WifiNetDemoRng()
{
	return &s_Crypto;
}

static void Failure(const char *pOperation)
{
	WifiStatus_t status = s_Wifi.Status();

	SysLogPrintf(SysLogGet(), "Wi-Fi %s failed: error=%ld close=%ld owned=%u\r\n",
		pOperation, (long)status.Error, (long)status.CloseError, status.bOwned);
}

void NetDemoCustomClose()
{
	s_Socket.Close();
	s_EndpointOpen = false;
	// Only a successful Open clears endpoint loss. Protocol reset may still
	// refer to the static DeviceIntrf after this close.
}

static void Restart()
{
	// Invalidate the session before releasing IP or station resources. All
	// calls run on AppRun, after the station notification has returned.
	s_State = WIFI_DEMO_RESTART;
	s_EndpointLost = true;
	NetDemoCustomClose();
	if (s_IpStarted)
	{
		IpClose();
		s_IpStarted = false;
	}
	if (s_Wifi.Status().bOwned && !s_Wifi.Close())
	{
		Failure("close; storage retained");
	}
	s_LinkLost = false;
	s_Since = NetDemoNow();
	SysLogPrintf(SysLogGet(), "Wi-Fi restart in 30 s\r\n");
}

bool NetDemoCustomInit(TimerDev_t *pTimer)
{
	const char *ssid = WIFI_DEMO_SSID;

	if (!pTimer || !ssid[0])
	{
		SysLogPrintf(SysLogGet(), "Set Wi-Fi SSID/password in wifi_config.h\r\n");
		return false;
	}
	s_pTimer = pTimer;
	// A failed Close retains ownership. Retry it without overwriting the
	// device or pools, and allow queued work to drain before another Init.
	if (s_Wifi.Status().bOwned)
	{
		Restart();
		return false;
	}
	s_State = WIFI_DEMO_IDLE;
	s_LinkLost = false;
	s_StationStopped = false;
	if (!s_Wifi.Init(s_WifiCfg))
	{
		Failure("initialization");
		Restart();
		return false;
	}
	if (!IpInit(&s_IpCfg, (WifiDev_t *)s_Wifi, pTimer, 0))
	{
		SysLogPrintf(SysLogGet(), "Wi-Fi IP initialization failed\r\n");
		Restart();
		return false;
	}
	s_IpStarted = true;
	s_State = WIFI_DEMO_CONNECT;
	return true;
}

static void Connect()
{
	WifiNetworkCfg_t cfg = {
		.Ssid = WIFI_DEMO_SSID,
		.Password = WIFI_DEMO_PASSWORD,
		.Security = WIFI_SECURITY_WPA2_PSK,
	};
	volatile uint8_t *wipe = (volatile uint8_t *)&cfg;
	bool accepted;
	size_t i;

	accepted = s_Wifi.Connect(cfg);
	for (i = 0; i < sizeof(cfg); i++)
	{
		wipe[i] = 0;
	}
	if (!accepted)
	{
		Failure("connect");
		Restart();
		return;
	}
	s_State = WIFI_DEMO_ASSOCIATING;
	s_Since = NetDemoNow();
	SysLogPrintf(SysLogGet(), "Wi-Fi connecting to %s\r\n", WIFI_DEMO_SSID);
}

static void StationEvent(WifiDev_t *, WIFI_EVT Event, const WifiEvtData_t *pData, void *)
{
	switch (Event)
	{
		case WIFI_EVT_CONNECTED:
			if (s_State == WIFI_DEMO_ASSOCIATING)
			{
				s_State = WIFI_DEMO_DHCP;
				s_Since = NetDemoNow();
				SysLogPrintf(SysLogGet(), "Wi-Fi connected: channel=%u; waiting for DHCP\r\n",
					pData->Channel);
			}
			break;
		case WIFI_EVT_DISCONNECTED:
			SysLogPrintf(SysLogGet(), "Wi-Fi disconnected: reason=%u\r\n", pData->Reason);
			s_EndpointLost = true;
			s_LinkLost = true;
			break;
		case WIFI_EVT_STOPPED:
			s_StationStopped = true;
			SysLogPrintf(SysLogGet(), "Wi-Fi station stopped\r\n");
			s_EndpointLost = true;
			s_LinkLost = true;
			break;
		default:
			break;
	}
}

bool NetDemoCustomReady()
{
	return s_State == WIFI_DEMO_ONLINE && !s_LinkLost && s_IpStarted && IpReady();
}

bool NetDemoCustomConnected()
{
	return s_EndpointOpen && !s_EndpointLost && NetDemoCustomReady() && s_Socket.Connected();
}

DeviceIntrf *NetDemoCustomOpen(bool Datagram, const char *pHost, uint16_t Port)
{
	SockIntrfCfg_t cfg = {
		.Proto = Datagram ? SOCKINTRF_PROTO_UDP : SOCKINTRF_PROTO_TCP,
		.pHost = pHost,
		.Port = Port,
		.SecTag = -1,
		.Timeout = 10000,
	};

	if (s_EndpointOpen || !NetDemoCustomReady() || !pHost || !pHost[0] || !Port)
	{
		return nullptr;
	}
	s_EndpointLost = false;
	if (!s_Socket.Init(cfg) || !s_Socket.Connected() || s_EndpointLost || !NetDemoCustomReady())
	{
		s_Socket.Close();
		SysLogPrintf(SysLogGet(), "Wi-Fi %s open failed: %s:%u\r\n",
			Datagram ? "UDP" : "TCP", pHost, Port);
		return nullptr;
	}
	s_EndpointOpen = true;
	return &s_Socket;
}

void NetDemoCustomProcess(uint32_t Now)
{
	WifiStatus_t status;
	uint8_t address[4];

	if (s_State == WIFI_DEMO_RESTART)
	{
		if ((uint32_t)(Now - s_Since) >= WIFI_DEMO_WAIT_MS)
		{
			NetDemoCustomInit(s_pTimer);
		}
		return;
	}
	status = s_Wifi.Status();
	if (!status.bReady || status.Error || s_StationStopped)
	{
		if (!s_StationStopped)
		{
			Failure("station");
		}
		Restart();
		return;
	}
	if (s_LinkLost)
	{
		s_LinkLost = false;
		// A disconnect/connection pair must not preserve an old session.
		if (status.bConnected)
		{
			Restart();
			return;
		}
		s_State = WIFI_DEMO_RETRY;
		s_Since = Now;
		SysLogPrintf(SysLogGet(), "Wi-Fi reconnect in 30 s\r\n");
	}
	if (s_State == WIFI_DEMO_CONNECT ||
		(s_State == WIFI_DEMO_RETRY && (uint32_t)(Now - s_Since) >= WIFI_DEMO_WAIT_MS))
	{
		Connect();
		return;
	}
	if (s_State == WIFI_DEMO_RETRY)
	{
		return;
	}
	// The shared IP service also queues its own foreground work. Like the
	// Ethernet setup, service it here before checking application readiness.
	IpProcess();
	Now = NetDemoNow();
	if (s_State == WIFI_DEMO_DHCP && IpReady())
	{
		s_State = WIFI_DEMO_ONLINE;
		if (IpAddress(address))
		{
			SysLogPrintf(SysLogGet(), "Wi-Fi IPv4 %u.%u.%u.%u\r\n",
				address[0], address[1], address[2], address[3]);
		}
	}
	else if (s_State == WIFI_DEMO_ONLINE && !IpReady())
	{
		s_EndpointLost = true;
		s_State = WIFI_DEMO_DHCP;
		s_Since = Now;
		SysLogPrintf(SysLogGet(), "Wi-Fi IP down; waiting for DHCP\r\n");
	}
	if ((s_State == WIFI_DEMO_ASSOCIATING || s_State == WIFI_DEMO_DHCP) &&
		(uint32_t)(Now - s_Since) >= WIFI_DEMO_WAIT_MS)
	{
		SysLogPrintf(SysLogGet(), "Wi-Fi %s timeout after 30 s\r\n",
			s_State == WIFI_DEMO_ASSOCIATING ? "connection" : "DHCP");
		Restart();
	}
}
