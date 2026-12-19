// SPDX-License-Identifier: MIT
// Copyright (c) 2026 I-SYST inc.
// Radio frames and clock boundary for the real C6 station, frame driver and IP.
#include <string.h>
#include "net/wifi.h"
#include "net/ip.h"
#include "net/sock_intrf.h"
#include "app_evt_handler.h"
#include "wifi_station_esp32c6.h"

static TimerDev_t s_Clock;
static TimerTrigEvtHandler_t s_Tick;
uint64_t g_NetTestMs;
static SockIntrfDev_t s_Udp;
static SockIntrfDev_t s_Tcp;
static AppEvtHandler_t s_Run;
static void *s_pRunArg;
static uint32_t s_RunEvent;

extern "C" {
extern NetIntrfDev_t test_dev;
extern Esp32WifiMemPool_t test_pool;
extern TimerCfg_t test_timer;
extern int (*test_rx)(void *, uint16_t, void *);
extern int (*test_tx_handler)(void *, uint16_t);
void test_drain(void);
int test_post(unsigned);
uint8_t test_ip_packet[1514];
uint8_t test_ip_tx[16][1514];
uint32_t test_ip_lengths[16];
uint32_t test_ip_count;
uint32_t test_ip_events[5];
uint8_t test_ip_data[1514];
uint8_t test_ip_radio_frames[16][1514];
uint32_t test_ip_radio_lengths[16];
uint32_t test_ip_radio_count;
__attribute__((noinline)) void test_ip_tx_hook(void)
{
	asm volatile("" ::: "memory");
}
}

static int Transmit(void *pData, uint16_t Size)
{
	if (test_ip_count == 16 || Size > sizeof(test_ip_tx[0]))
	{
		__builtin_trap();
	}
	memcpy(test_ip_tx[test_ip_count], pData, Size);
	test_ip_lengths[test_ip_count++] = Size;
	test_ip_tx_hook();
	return 0;
}

// Boundary of the already-tested bounded radio processor. Packets remain
// pending until it runs; the peer never injects replies directly into lwIP.
bool Esp32WifiProcess(void)
{
	uint32_t count = test_ip_radio_count;
	uint32_t i;

	test_ip_radio_count = 0;
	for (i = 0; i < count; i++)
	{
		test_rx(test_ip_radio_frames[i], test_ip_radio_lengths[i], test_ip_radio_frames[i]);
	}
	return false;
}

static uint64_t Tick(TimerDev_t *)
{
	return g_NetTestMs;
}

static int Triggers(TimerDev_t *)
{
	return 2;
}

static uint64_t Trigger(TimerDev_t *, int, uint64_t Period, TIMER_TRIG_TYPE,
		TimerTrigEvtHandler_t Handler, void *)
{
	s_Tick = Handler;
	return Period;
}

static void TriggerOff(TimerDev_t *, int)
{
	s_Tick = nullptr;
}

static void Event(WifiDev_t *, WIFI_EVT EventId, const WifiEvtData_t *, void *)
{
	if ((unsigned)EventId >= 5)
	{
		__builtin_trap();
	}
	test_ip_events[EventId]++;
}

bool AppEvtHandlerQue(uint32_t EventId, void *pArg, AppEvtHandler_t Handler)
{
	if (s_Run)
	{
		return false;
	}
	s_Run = Handler;
	s_RunEvent = EventId;
	s_pRunArg = pArg;
	return true;
}

static void Drain(void)
{
	AppEvtHandler_t handler;
	unsigned i;

	test_drain();
	for (i = 0; i < 32 && s_Run; i++)
	{
		handler = s_Run;
		s_Run = nullptr;
		handler(s_RunEvent, s_pRunArg);
	}
	if (s_Run)
	{
		__builtin_trap();
	}
}

extern "C" {
int test_ip_start(void)
{
	WifiMemPoolCfg_t pool = {test_pool.pMem, test_pool.BlockSize, test_pool.Count};
	WifiCfg_t cfg = {
		.pPools = &pool,
		.PoolCount = 1,
		.pTimerCfg = &test_timer,
		.Country = {'C', 'A', 0},
		.WifiEvtCB = Event,
	};
	IpCfg_t ip = {.bDhcp = true};

	test_tx_handler = Transmit;
	s_Clock = {};
	s_Clock.Freq = 1000;
	s_Clock.GetTickCount = Tick;
	s_Clock.GetMaxTrigger = Triggers;
	s_Clock.EnableTrigger = Trigger;
	s_Clock.DisableTrigger = TriggerOff;
	if (!WifiInit(&test_dev, &cfg) || !IpInit(&ip, &test_dev, &s_Clock, 0))
	{
		return 0;
	}
	Drain();
	return 1;
}

void test_ip_tick(unsigned Milliseconds)
{
	g_NetTestMs += Milliseconds;
	if (s_Tick)
	{
		s_Tick(&s_Clock, 0, nullptr);
	}
	Drain();
}

int test_ip_link(unsigned Up)
{
	int result = test_post(Up ? 4 : 5);

	Drain();
	return result;
}

int test_ip_receive(unsigned Size)
{
	int result = test_rx(test_ip_packet, Size, test_ip_packet);

	Drain();
	return result;
}

unsigned test_ip_state(void)
{
	WifiStatus_t state = WifiStatus(&test_dev);

	return (IpReady() ? 1 : 0) | (NetIntrfLinkUp(&test_dev) ? 2 : 0) |
		(state.bReady ? 4 : 0) | (state.bOwned ? 8 : 0) |
		(state.bConnected ? 16 : 0);
}

int test_ip_address(void)
{
	return IpAddress(test_ip_data);
}

int test_ip_udp_open(void)
{
	SockIntrfCfg_t cfg = {
		.Proto = SOCKINTRF_PROTO_UDP,
		.pHost = "192.168.1.10",
		.Port = 2469,
	};

	SockIntrfClose(&s_Udp);
	return SockIntrfInit(&s_Udp, &cfg);
}

int test_ip_udp_send(unsigned Size)
{
	return SockIntrfTx(&s_Udp, test_ip_packet, Size);
}

int test_ip_udp_read(void)
{
	return SockIntrfRx(&s_Udp, test_ip_data, sizeof(test_ip_data));
}

int test_ip_udp_connected(void)
{
	return SockIntrfConnected(&s_Udp);
}

int test_ip_tcp_open(unsigned Dns)
{
	SockIntrfCfg_t cfg = {
		.Proto = SOCKINTRF_PROTO_TCP,
		.pHost = Dns ? "wifi-peer.test" : "192.168.1.10",
		.Port = 2469,
		.Timeout = 100,
	};

	SockIntrfClose(&s_Tcp);
	return SockIntrfInit(&s_Tcp, &cfg);
}

int test_ip_tcp_send(unsigned Size)
{
	return SockIntrfTx(&s_Tcp, test_ip_packet, Size);
}

int test_ip_tcp_read(void)
{
	return SockIntrfRx(&s_Tcp, test_ip_data, sizeof(test_ip_data));
}

int test_ip_close(void)
{
	SockIntrfClose(&s_Udp);
	SockIntrfClose(&s_Tcp);
	IpClose();
	Drain();
	return WifiClose(&test_dev);
}
}
