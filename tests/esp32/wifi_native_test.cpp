// SPDX-License-Identifier: MIT
// Copyright (c) 2026 I-SYST inc.
// Packet-engine/entropy fixtures; station, WPA, crypto, queues and IP-facing
// DeviceIntrf are production. No driver changes or conditional test paths.
#include <string.h>
#include <stdio.h>
#include "syslog.h"
#include "wifi_sta_esp32c6.h"
#include "phy_esp32.h"
#include "net/ip.h"
#include "net/sock_intrf.h"
#include "app_evt_handler.h"

namespace std {
__attribute__((noreturn)) void __glibcxx_assert_fail(const char *, int, const char *, const char *) noexcept
{
	__builtin_trap();
}
}
alignas(4) static uint8_t s_Events[APPEVT_HANDLER_QUE_MEMSIZE(32)];
static WifiDev_t s_Dev;
static WifiMacPacketCfg_t s_Packet;
static WifiMacPacketStats_t s_Stats;
static Esp32WifiOsi_t *s_pOsi;
static bool s_Busy;
static bool s_Owned;
static unsigned s_Random;
static const uint8_t s_Mac[6] = {2, 0, 0, 0, 0, 1};
alignas(8) static uint8_t s_Pool64[64 * 32];
alignas(8) static uint8_t s_Pool256[256 * 32];
alignas(8) static uint8_t s_Pool2048[2048 * 16];
static const WifiMemPoolCfg_t s_Pools[] = {
	{s_Pool64, 64, 32}, {s_Pool256, 256, 32}, {s_Pool2048, 2048, 16},
};

static TimerDev_t s_IpClock;
static TimerTrigEvtHandler_t s_IpTick;
static SockIntrfDev_t s_Udp;
static SockIntrfDev_t s_Tcp;
uint64_t g_NetTestMs;

extern "C" {
void *__dso_handle;
unsigned test_radio_auto;
unsigned test_radio_len;
uint8_t test_radio_rx[2048];
__attribute__((noinline)) void test_radio_tx_hook(void)
{
	asm volatile("" ::: "memory");
}
unsigned test_heap;
unsigned test_crypto_calls;
unsigned test_logs;
unsigned test_log_len;
char test_log_text[8192];
unsigned test_tx_len;
unsigned test_tx_count;
unsigned test_channel;
unsigned test_connected;
unsigned test_disconnected;
unsigned test_scan_done;
unsigned test_reason;
unsigned test_fail_tx;
unsigned test_rx_len;
uint8_t test_packet[2048];
uint8_t test_tx[2048];
uint8_t test_rx_frame[1600];
WifiNetworkCfg_t test_network;
void *_sbrk(int)
{
	test_heap++;
	return (void *)-1;
}
SysLog_t *SysLogGet(void)
{
	return nullptr;
}
int SysLogVPrintf(SysLog_t *, const char *pFormat, va_list Args)
{
	int size;

	test_logs++;
	size = vsnprintf(test_log_text + test_log_len, sizeof(test_log_text) - test_log_len, pFormat, Args);
	if (size > 0 && (unsigned)size < sizeof(test_log_text) - test_log_len)
	{
		test_log_len += size;
	}
	return size;
}
int SysLogPrintf(SysLog_t *pLog, const char *pFormat, ...)
{
	va_list args;
	int count;

	va_start(args, pFormat);
	count = SysLogVPrintf(pLog, pFormat, args);
	va_end(args);
	return count;
}
}
static int Random(uint8_t *pData, size_t Length)
{
	size_t i;

	for (i = 0; i < Length; i++)
	{
		pData[i] = ++s_Random;
	}
	return 0;
}
bool Esp32WifiSystemInit(Esp32WifiOsi_t *pOsi)
{
	s_pOsi = pOsi;
	pOsi->_esp_timer_get_time = Esp32WifiTime;
	pOsi->_get_random = Random;
	return true;
}
void Esp32PhyMac(uint8_t *pMac)
{
	memcpy(pMac, s_Mac, 6);
}
bool WifiMacPacketInit(const WifiMacPacketCfg_t *pCfg)
{
	s_Owned = true;
	s_Packet = *pCfg;
	return true;
}
bool WifiMacPacketChannel(uint8_t Channel)
{
	test_channel = Channel;
	return !s_Busy;
}
bool WifiMacPacketStation(const uint8_t *)
{
	return !s_Busy;
}
bool WifiMacPacketTx(const uint8_t *pFrame, size_t Length, bool)
{
	if (s_Busy || Length > sizeof(test_tx))
	{
		return false;
	}
	memcpy(test_tx, pFrame, Length);
	test_tx_len = Length;
	test_tx_count++;
	s_Busy = true;
	test_radio_tx_hook();
	return true;
}
bool WifiMacPacketOwned(void)
{
	return s_Owned;
}
bool WifiMacPacketBusy(void)
{
	return s_Busy;
}
void WifiMacPacketProcess(void)
{
	WifiMacRxView_t view;

	if (test_radio_auto && s_Busy)
	{
		s_Busy = false;
		s_Packet.Tx(0, true);
	}
	if (test_radio_len)
	{
		view = {test_radio_rx, test_radio_len, -50, 0};
		test_radio_len = 0;
		s_Packet.Rx(&view);
	}
}
void WifiMacPacketCheckStatus(void)
{
}
void WifiMacPacketReceiveReport(void)
{
}
bool WifiMacPacketPowerOff(void)
{
	s_Owned = false;
	s_Busy = false;
	return true;
}
const WifiMacPacketStats_t *WifiMacPacketStats(void)
{
	return &s_Stats;
}
static void Event(WifiDev_t *, WIFI_EVT Event, const WifiEvtData_t *pData, void *)
{
	if (Event == WIFI_EVT_CONNECTED)
	{
		test_connected++;
	}
	if (Event == WIFI_EVT_DISCONNECTED)
	{
		test_disconnected++;
		test_reason = pData->Reason;
	}
	if (Event == WIFI_EVT_SCAN_DONE)
	{
		test_scan_done++;
	}
}
extern "C" {
void test_prepare(void)
{
	AppEvtHandlerInit(s_Events, sizeof(s_Events));
	test_network = {};
	memcpy(test_network.Ssid, "IEEE", 5);
	memcpy(test_network.Password, "f42c6fc52df0ebef9ebb4b90b38a5f902e83fe1b135a70e23aed762e9710a12e", 65);
	test_network.Security = WIFI_SECURITY_WPA2_PSK;
	test_network.Channel = 1;
}
int test_init(void)
{
	WifiCfg_t cfg = {0, s_Pools, 3, nullptr, {'C', 'A', 0}, nullptr, Event, nullptr};

	return WifiInit(&s_Dev, &cfg);
}
int test_connect(void)
{
	return WifiConnect(&s_Dev, &test_network);
}
void test_pump(void)
{
	WifiCheckStatus();
	AppEvtHandlerExec();
	Esp32WifiProcess();
	AppEvtHandlerExec();
}
void test_done(unsigned Failed)
{
	s_Busy = false;
	s_Packet.Tx(Failed ? 0x1000 : 0, true);
	test_pump();
}
void test_receive(unsigned Length)
{
	WifiMacRxView_t view = {test_packet, Length, -50, 0};

	s_Packet.Rx(&view);
	test_pump();
}
int test_link(void)
{
	return NetIntrfLinkUp(&s_Dev);
}
int test_send(unsigned Length)
{
	int result;

	if (!DeviceIntrfStartTx(&s_Dev.DevIntrf, 0))
	{
		return 0;
	}
	result = s_Dev.DevIntrf.TxData(&s_Dev.DevIntrf, test_packet, Length);
	DeviceIntrfStopTx(&s_Dev.DevIntrf);
	test_pump();
	return result;
}
int test_read(void)
{
	int count;

	if (!DeviceIntrfStartRx(&s_Dev.DevIntrf, 0))
	{
		return 0;
	}
	count = s_Dev.DevIntrf.RxData(&s_Dev.DevIntrf, test_rx_frame, sizeof(test_rx_frame));
	DeviceIntrfStopRx(&s_Dev.DevIntrf);
	return count;
}
int test_disconnect(void)
{
	return WifiDisconnect(&s_Dev);
}
int test_stop(void)
{
	return WifiClose(&s_Dev);
}
unsigned test_free(void)
{
	return s_pOsi->_get_free_heap_size();
}
int test_scan(void)
{
	return WifiScan(&s_Dev);
}
}

static uint64_t IpTicks(TimerDev_t *)
{
	return g_NetTestMs;
}
static int IpTriggers(TimerDev_t *)
{
	return 2;
}
static uint64_t IpTrigger(TimerDev_t *, int, uint64_t Period, TIMER_TRIG_TYPE,
	TimerTrigEvtHandler_t Handler, void *)
{
	s_IpTick = Handler;
	return Period;
}
static void IpTriggerOff(TimerDev_t *, int)
{
	s_IpTick = nullptr;
}
extern "C" {
uint8_t test_ip_data[1514];
int test_ip_start(void)
{
	IpCfg_t cfg = {.bDhcp = true};

	s_IpClock = {};
	s_IpClock.Freq = 1000;
	s_IpClock.GetTickCount = IpTicks;
	s_IpClock.GetMaxTrigger = IpTriggers;
	s_IpClock.EnableTrigger = IpTrigger;
	s_IpClock.DisableTrigger = IpTriggerOff;
	test_radio_auto = 1;
	return IpInit(&cfg, &s_Dev, &s_IpClock, 0);
}
void test_ip_tick(unsigned Milliseconds)
{
	g_NetTestMs += Milliseconds;
	if (s_IpTick)
	{
		s_IpTick(&s_IpClock, 0, nullptr);
	}
	test_pump();
}
int test_ip_ready(void)
{
	return IpReady();
}
int test_ip_address(void)
{
	return IpAddress(test_ip_data);
}
int test_ip_udp_open(void)
{
	SockIntrfCfg_t cfg = {.Proto = SOCKINTRF_PROTO_UDP, .pHost = "192.168.1.10", .Port = 2469};

	return SockIntrfInit(&s_Udp, &cfg);
}
int test_ip_tcp_open(unsigned Dns)
{
	SockIntrfCfg_t cfg = {.Proto = SOCKINTRF_PROTO_TCP,
		.pHost = Dns ? "wifi-peer.test" : "192.168.1.10", .Port = 2469, .Timeout = 1000};

	SockIntrfClose(&s_Tcp);
	return SockIntrfInit(&s_Tcp, &cfg);
}
int test_ip_udp_send(unsigned Length)
{
	return SockIntrfTx(&s_Udp, test_packet, Length);
}
int test_ip_tcp_send(unsigned Length)
{
	return SockIntrfTx(&s_Tcp, test_packet, Length);
}
int test_ip_udp_read(void)
{
	return SockIntrfRx(&s_Udp, test_ip_data, sizeof(test_ip_data));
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
	return test_stop();
}
}
