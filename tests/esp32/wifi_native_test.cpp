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
static bool s_Busy;
static bool s_Owned;
static bool s_ExpectBa;		// The transmission is answered with a block ack
static bool s_BaValid;
static uint16_t s_BaSsn;
static uint64_t s_BaBitmap;
static unsigned s_Random;
static const uint8_t s_Mac[6] = {2, 0, 0, 0, 0, 1};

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
unsigned test_tx_ccmp;
unsigned test_rx_ccmp;
unsigned test_rx_match = 1;
unsigned test_rx_state;
unsigned test_key_mask;
unsigned test_key_pending;
unsigned test_key_installs;
uint8_t test_keys[5][16];
uint8_t test_newkeys[5][16];
__attribute__((noinline)) void test_radio_crypto_tx_hook(void)
{
	asm volatile("" ::: "memory");
}
__attribute__((noinline)) void test_radio_crypto_rx_hook(void)
{
	asm volatile("" ::: "memory");
}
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
unsigned test_tx_rate;
unsigned test_tx_backoff;
unsigned test_tx_aifsn;
// Protection of the engine: 0x100 | RTS rate when on, 0 when off
unsigned test_protect;
// Block ack agreements of the MAC: bit n for entry n, and what entry n holds
unsigned test_ba_mask;
unsigned test_ba_starts;
unsigned test_ba_fail;
unsigned test_ba_tid[4];
unsigned test_ba_ssn[4];
uint8_t test_ba_peer[4][6];
// A-MPDU sent by the station: its MPDUs one after the other as the MAC sent
// them (after CCMP), their lengths and sequence numbers
unsigned test_ampdu_count;
unsigned test_ampdu_sends;
unsigned test_ampdu_spacing;
unsigned test_ampdu_len[8];
unsigned test_ampdu_seq[8];
uint8_t test_ampdu[8 * 1640];
// Transmit memory of the packet engine: the station keeps its queue there
alignas(4) uint8_t test_tx_memory[WIFI_MAC_TX_QUEUE_BYTES];
// DEVINTRF_EVT_TX_FIFO_EMPTY and DEVINTRF_EVT_RX_DATA reports of the Wi-Fi
// interface
unsigned test_tx_empty;
unsigned test_rx_events;
// Block ack of the AP for the next completion of an A-MPDU or block ack
// request; with test_radio_auto, one that acknowledges every MPDU
unsigned test_tx_ba_valid;
unsigned test_tx_ba_ssn;
unsigned test_tx_ba_low;
unsigned test_tx_ba_high;
unsigned test_channel;
unsigned test_connected;
unsigned test_disconnected;
unsigned test_scan_done;
int test_rx_rssi = -50;
int8_t test_scan_rssi[32];
uint8_t test_scan_bssid[32][6];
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
	WifiMacPacketKeysClear();
	test_channel = Channel;
	return !s_Busy;
}
bool WifiMacPacketStation(const uint8_t *)
{
	return !s_Busy;
}
bool WifiMacPacketKey(bool Pairwise, unsigned Index, const uint8_t *pKey, const uint8_t *)
{
	unsigned slot = Pairwise ? 4 : Index;

	memcpy(test_newkeys[slot], pKey, 16);
	test_key_pending |= 1U << slot;
	return true;
}
bool WifiMacPacketKeysReady(void)
{
	return (test_key_mask & 16) && !test_key_pending;
}
void WifiMacPacketKeysClear(void)
{
	memset(test_keys, 0, sizeof(test_keys));
	memset(test_newkeys, 0, sizeof(test_newkeys));
	test_key_mask = 0;
	test_key_pending = 0;
}
uint8_t *WifiMacPacketTxMemory(size_t *pSize)
{
	if (pSize)
	{
		*pSize = sizeof(test_tx_memory);
	}
	return test_tx_memory;
}
// As the C6 packet engine: a frame in the transmit memory, with its DMA header
// and the FCS or MIC room around it
static bool InPlace(const uint8_t *pFrame, size_t Length)
{
	uintptr_t start = (uintptr_t)test_tx_memory;
	uintptr_t address = (uintptr_t)pFrame;

	return !(address & 3U) && address >= start + WIFI_MAC_TX_HEAD &&
		address + Length + WIFI_MAC_TX_TAIL <= start + sizeof(test_tx_memory);
}
bool WifiMacPacketTx(uint8_t *pFrame, size_t Length, bool, bool Ccmp, WIFI_MAC_RATE Rate,
	unsigned Backoff, unsigned Aifsn)
{
	bool bar = pFrame[0] == 0x84;

	// The duration field must match the rate, as for the C6 MAC. A block ack
	// request is answered with a block ack.
	if (s_Busy || Length > sizeof(test_tx) || !WifiMacRateValid(Rate) || Backoff > 1023 ||
		Aifsn < 1 || Aifsn > 15 || (bar && (Length != 20 || Ccmp)) ||
		((uint16_t)pFrame[2] | ((uint16_t)pFrame[3] << 8)) !=
			(bar ? WifiMacBlockAckDuration(Rate) : WifiMacAckDuration(Rate)))
	{
		return false;
	}
	s_ExpectBa = bar;
	s_BaValid = false;
	memcpy(test_tx, pFrame, Length);
	test_tx_len = Length;
	test_tx_count++;
	test_tx_rate = Rate;
	test_tx_backoff = Backoff;
	test_tx_aifsn = Aifsn;
	test_tx_ccmp = Ccmp;
	s_Busy = true;
	test_radio_crypto_tx_hook();
	test_radio_tx_hook();
	return true;
}
bool WifiMacPacketTxAmpdu(const WifiMacMpdu_t *pMpdu, unsigned Count, bool Ccmp, WIFI_MAC_RATE Rate,
	unsigned Backoff, unsigned Aifsn, unsigned Spacing)
{
	const uint8_t *frame;
	size_t offset = 0;
	unsigned i;

	// As the C6 packet engine: QoS data of one TID to one receiver, each with
	// the duration of a block ack at the rate, no longer than the vendor
	// sends at the rate
	if (s_Busy || Count < 2 || Count > WIFI_MAC_AMPDU_COUNT || !WifiMacRateHt(Rate) ||
		Backoff > 1023 || Aifsn < 1 || Aifsn > 15 || (Spacing & 3) ||
		WifiMacAmpduLength(pMpdu, Count, Ccmp, Spacing) > WifiMacAmpduLimit(Rate))
	{
		return false;
	}
	for (i = 0; i < Count; i++)
	{
		frame = pMpdu[i].pFrame;
		if (pMpdu[i].Length > 1640 - 8 || !InPlace(frame, pMpdu[i].Length) || frame[0] != 0x88 ||
			(frame[24] & 0x6F) != (pMpdu[0].pFrame[24] & 0x0F) ||
			memcmp(frame + 4, pMpdu[0].pFrame + 4, 6) ||
			((uint16_t)frame[2] | ((uint16_t)frame[3] << 8)) != WifiMacBlockAckDuration(Rate))
		{
			return false;
		}
	}
	test_ampdu_count = Count;
	test_ampdu_spacing = Spacing;
	test_ampdu_sends++;
	test_tx_count++;
	test_tx_rate = Rate;
	test_tx_backoff = Backoff;
	test_tx_aifsn = Aifsn;
	for (i = 0; i < Count; i++)
	{
		frame = pMpdu[i].pFrame;
		memcpy(test_tx, frame, pMpdu[i].Length);
		test_tx_len = pMpdu[i].Length;
		test_tx_ccmp = Ccmp;
		test_radio_crypto_tx_hook();
		test_radio_tx_hook();
		memcpy(test_ampdu + offset, test_tx, test_tx_len);
		test_ampdu_len[i] = test_tx_len;
		test_ampdu_seq[i] = (frame[22] >> 4) | (frame[23] << 4);
		offset += test_tx_len;
	}
	s_ExpectBa = true;
	s_BaValid = false;
	s_Busy = true;
	return true;
}
bool WifiMacPacketBlockAck(uint16_t *pSsn, uint64_t *pBitmap)
{
	if (!s_BaValid || s_Busy)
	{
		return false;
	}
	*pSsn = s_BaSsn;
	*pBitmap = s_BaBitmap;
	return true;
}
// Completion of the transmission with the MAC result: a block ack when one is
// expected, the result is 0 and the test gives one
static void Complete(uint32_t Result)
{
	unsigned i;

	s_Busy = false;
	s_BaValid = s_ExpectBa && !((Result >> 12) & 15U) && (test_tx_ba_valid || test_radio_auto);
	if (s_BaValid && test_tx_ba_valid)
	{
		s_BaSsn = test_tx_ba_ssn;
		s_BaBitmap = test_tx_ba_low | ((uint64_t)test_tx_ba_high << 32);
	}
	else if (s_BaValid && test_tx[0] == 0x84)
	{
		s_BaSsn = (test_tx[18] >> 4) | (test_tx[19] << 4);
		s_BaBitmap = 0;
	}
	else if (s_BaValid)
	{
		s_BaSsn = test_ampdu_seq[0];
		s_BaBitmap = 0;
		for (i = 0; i < test_ampdu_count; i++)
		{
			s_BaBitmap |= 1ULL << ((test_ampdu_seq[i] - s_BaSsn) & 0xFFF);
		}
	}
	test_tx_ba_valid = 0;
	s_ExpectBa = false;
	s_Packet.Tx(Result, true);
}
bool WifiMacPacketBlockAckStart(unsigned Index, const uint8_t *pPeer, unsigned Tid, uint16_t Ssn)
{
	if (test_ba_fail || Index >= 4 || Tid > 15)
	{
		return false;
	}
	test_ba_mask |= 1U << Index;
	test_ba_starts++;
	test_ba_tid[Index] = Tid;
	test_ba_ssn[Index] = Ssn;
	memcpy(test_ba_peer[Index], pPeer, 6);
	return true;
}
void WifiMacPacketBlockAckEnd(unsigned Index)
{
	if (Index < 4)
	{
		test_ba_mask &= ~(1U << Index);
	}
}
bool WifiMacPacketOwned(void)
{
	return s_Owned;
}
bool WifiMacPacketBusy(void)
{
	return s_Busy;
}
bool WifiMacPacketProtection(bool bOn, WIFI_MAC_RATE Rate)
{
	bool valid = WifiMacRateValid(Rate) && (unsigned)Rate <= (unsigned)WIFI_MAC_RATE_11M_SHORT;

	test_protect = bOn && valid ? 0x100U | (unsigned)Rate : 0U;

	return valid;
}
void WifiMacPacketProcess(void)
{
	WifiMacRxView_t view;
	unsigned slot;

	if (test_radio_auto && s_Busy)
	{
		Complete(0);
	}
	if (!s_Busy)
	{
		for (slot = 0; slot < 5; slot++)
		{
			if (test_key_pending & (1U << slot))
			{
				memcpy(test_keys[slot], test_newkeys[slot], 16);
				test_key_mask |= 1U << slot;
				test_key_installs++;
			}
		}
		test_key_pending = 0;
		memset(test_newkeys, 0, sizeof(test_newkeys));
	}
	if (test_radio_len)
	{
		test_radio_crypto_rx_hook();
		view = {test_radio_rx, test_radio_len, -50, (uint8_t)test_rx_state,
			(uint8_t)test_rx_match, 0, test_rx_ccmp != 0};
		test_radio_len = 0;
		s_Packet.Rx(&view);
	}
}
void WifiMacPacketCheckStatus(void)
{
}
bool WifiMacPacketPowerOff(void)
{
	WifiMacPacketKeysClear();
	s_Owned = false;
	s_Busy = false;
	return true;
}
const WifiMacPacketStats_t *WifiMacPacketStats(void)
{
	return &s_Stats;
}
static int DevEvent(DevIntrf_t *, DEVINTRF_EVT Event, uint8_t *, int)
{
	if (Event == DEVINTRF_EVT_TX_FIFO_EMPTY)
	{
		test_tx_empty++;
	}
	if (Event == DEVINTRF_EVT_RX_DATA)
	{
		test_rx_events++;
	}
	return 0;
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
	WifiCfg_t cfg = {0, {'C', 'A', 0}, DevEvent, Event, nullptr};

	return WifiInit(&s_Dev, &cfg);
}
int test_connect(void)
{
	return WifiConnect(&s_Dev, &test_network);
}
int test_key(unsigned Pairwise, unsigned Index)
{
	return Esp32WifiFrameKey(Pairwise != 0, Index, test_packet, nullptr, 0);
}
void test_pump(void)
{
	WifiCheckStatus();
	AppEvtHandlerExec();
	Esp32WifiProcess();
	AppEvtHandlerExec();
}
// The frame handed to the station with no foreground pass after it: it goes to
// the MAC at once when the MAC is free
int test_send_now(unsigned Length)
{
	int result;

	if (!DeviceIntrfStartTx(&s_Dev.DevIntrf, 0))
	{
		return 0;
	}
	result = s_Dev.DevIntrf.TxData(&s_Dev.DevIntrf, test_packet, Length);
	DeviceIntrfStopTx(&s_Dev.DevIntrf);
	return result;
}
// Completion with no foreground pass after it: the station sends the next
// frame from the completion
void test_complete(unsigned Result)
{
	Complete(Result);
}
// Transmitter of the Wi-Fi interface: 1 when free
unsigned test_tx_ready(void)
{
	return s_Dev.DevIntrf.bTxReady;
}
// Station counters (Esp32WifiFrameStats), in the order of STAT in
// run_wifi_native.py
unsigned test_frame_stat(unsigned Which)
{
	const Esp32WifiFrameStats_t *stats = Esp32WifiFrameStats();
	const uint32_t values[] = {stats->Refused, stats->RxHeld, stats->TxWait, stats->TxWaitFull,
		stats->AmpduLong, stats->AmpduLongFull, stats->TxData, stats->AloneEnd};

	return Which < sizeof(values) / sizeof(values[0]) ? values[Which] : 0;
}
void test_done(unsigned Failed)
{
	Complete(Failed ? 0x1000 : 0);
	test_pump();
}
// Completion with a given MAC result word
void test_tx_result(unsigned Result)
{
	Complete(Result);
	test_pump();
}
void test_receive(unsigned Length)
{
	WifiMacRxView_t view = {test_packet, Length, (int8_t)test_rx_rssi, (uint8_t)test_rx_state,
		(uint8_t)test_rx_match, 0, test_rx_ccmp != 0};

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
int test_scan(void)
{
	return WifiScan(&s_Dev);
}
// Number of scan results, their RSSI and BSSID in test_scan_rssi and test_scan_bssid
int test_scan_results(void)
{
	WifiScanResult_t records[32];
	uint16_t count = 32;
	unsigned i;

	if (!WifiScanResults(&s_Dev, records, &count))
	{
		return -1;
	}
	for (i = 0; i < count; i++)
	{
		test_scan_rssi[i] = records[i].Rssi;
		memcpy(test_scan_bssid[i], records[i].Bssid, 6);
	}
	return count;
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
