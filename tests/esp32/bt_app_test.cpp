/**-------------------------------------------------------------------------
@file	bt_app_test.cpp

@brief	ESP32 Bluetooth application startup and simulated BLE connections.

@author	IOsonata contributors
@date	Dec. 2026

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
#include <cassert>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include "bluetooth/bt_app.h"
#include "bluetooth/bt_hci.h"
#include "bluetooth/bt_peer.h"
#if defined(TEST_SECURITY)
#include "bluetooth/bt_smp.h"
#endif
#if defined(ESP32C3)
#include "bluetooth/bt_hci_h4.h"
#endif
#include "bluetooth/bt_hcievt.h"
#include "bluetooth/bt_hci_ctlr.h"
#include "coredev/iopincfg.h"
#include "syslog.h"

#if defined(ESP32C3)
struct Callbacks {
	void (*Ready)(void);
	int (*Receive)(uint8_t *, uint16_t);
};
static const Callbacks *s_Callbacks;
#else
struct os_mbuf {
	uint8_t Data[32];
	uint16_t Len;
};
static os_mbuf s_Tx;
static int (*s_Acl)(os_mbuf *, void *);
static uint8_t s_Cmd[258];
static int (*s_Event)(uint8_t *, void *);

static bool s_Connected[2];
#if defined(TEST_CENTRAL)
static bool s_Scanning;
static bool s_Initiating;
static uint32_t s_CentralMs;
static unsigned s_Cancels;
static unsigned s_ConnectFailures;
static unsigned s_Discoveries;
static char s_LinkTiming[96];
static uint16_t s_Timeout;
static const uint8_t s_Address[] = { 1, 2, 3, 4, 5, 6 };
#else
static unsigned s_Reads;
#endif
static void *s_CtlrCtx;
static bool s_Aborted;
static bool s_FailBuffers;
static bool s_FailMask;
#endif

static bool s_Ready;
static bool s_Reset;
static bool s_Buffers;
static bool s_Data;
static bool s_Advertising;
static BtEvtQueHandler_t s_Pending;
static void *s_QueueCtx;
static uint32_t s_QueueId;
static uint8_t s_Reply[22] = { BT_HCI_EVT_COMMAND_COMPLETE, 4, 1 };

#if defined(TEST_SECURITY)
bool g_TestBusyNvm;
static bool s_SecurityRequest[2];
static bool s_KeySent[2];
static bool s_KeyRejected;
static unsigned s_Secured[2];
static uint8_t s_ExpectedKey[2];
void TestFlash();
void TestBond();
void TestOfflineDelete();
void TestBondClear();
void EncryptBlock(const uint8_t *pParam, uint8_t *pReply);
#endif

static void Command(const uint8_t *pkt)
{
	uint16_t op = pkt[0] | (pkt[1] << 8);

	assert(s_Reset || op == BT_HCI_CMD_BASEBAND_RESET);
	s_Reply[1] = 4;
	s_Reply[3] = pkt[0];
	s_Reply[4] = pkt[1];
	s_Reply[5] = 0;
	switch (op)
	{
		case BT_HCI_CMD_BASEBAND_RESET:
			assert(!s_Reset);
			s_Reset = true;
			break;
		case BT_HCI_CMD_CTLR_READ_BUFF_SIZE:
			s_Reply[1] += 3;
			s_Reply[6] = 251;
			s_Reply[7] = 0;
			s_Reply[8] = 4;
			s_Buffers = true;
			break;
#if defined(TEST_SECURITY)
		case BT_HCI_CMD_CTLR_LONGTERM_KEY_REQUEST_NEG_REPLY:
			assert(pkt[2] == 2 && pkt[3] == 1 && !pkt[4]);
			s_KeyRejected = true;
			s_Reply[1] += 2;
			s_Reply[6] = pkt[3];
			s_Reply[7] = 0;
			break;
		case BT_HCI_CMD_CTLR_LONGTERM_KEY_REQUEST_REPLY:
			assert(pkt[2] == 18 && pkt[3] < 2 && !pkt[4]);
			assert(!s_KeySent[pkt[3]] && s_ExpectedKey[pkt[3]]);
			for (int i = 5; i < 21; i++)
			{
				assert(pkt[i] == s_ExpectedKey[pkt[3]]);
			}
			s_KeySent[pkt[3]] = true;
			s_Reply[1] += 2;
			s_Reply[6] = pkt[3];
			s_Reply[7] = 0;
			break;
		case BT_HCI_CMD_CTLR_ENCRYPT:
			assert(pkt[2] == 32);
			EncryptBlock(pkt + 3, s_Reply + 6);
			s_Reply[1] += 16;
			break;
		case BT_HCI_CMD_CTLR_RAND:
			memset(s_Reply + 6, 0x35, 8);
			s_Reply[1] += 8;
			break;
		case BT_HCI_CMD_VS_ISYST_CRYPTO_SUPPORTED:
#endif
		case BT_HCI_CMD_VS_ISYST_READ_STATIC_ADDR:
		case BT_HCI_CMD_CTLR_READ_MAX_DATA_LEN:
			s_Reply[5] = BT_HCI_ERR_UNKNOWN_COMMAND;
			break;
		case BT_HCI_CMD_INFO_READ_BD_ADDR:
			s_Reply[1] += 6;
			memcpy(s_Reply + 6, "ABCDEF", 6);
			break;
#if defined(TEST_CENTRAL)
		case BT_HCI_CMD_CTLR_SET_EXT_SCAN_PARAM:
			assert(pkt[2] == 8 && pkt[5] == 1 && pkt[6] == 1);
			assert(pkt[7] == 160 && pkt[8] == 0 && pkt[9] == 160 && pkt[10] == 0);
			break;
		case BT_HCI_CMD_CTLR_SET_EXT_SCAN_ENABLE:
			assert(pkt[2] == 6 && !s_Initiating);
			s_Scanning = pkt[3] != 0;
			break;
		case BT_HCI_CMD_CTLR_CREATE_CONN_CANCEL:
			assert(s_Initiating && pkt[2] == 0);
			s_Cancels++;
			// Acknowledgment does not finish the procedure. The test supplies
			// the separate LE Connection Complete event after this command.
			break;
		case BT_HCI_CMD_CTLR_EXT_CREATE_CONN:
			assert(!s_Scanning && !s_Initiating && pkt[2] == 26);
			assert(!memcmp(pkt + 6, s_Address, sizeof(s_Address)));
			assert(pkt[12] == 1);
			assert(pkt[13] == 160 && pkt[14] == 0 && pkt[15] == 160 && pkt[16] == 0);
			assert((pkt[23] | pkt[24] << 8) == s_Timeout / 10);
			s_Initiating = true;
			break;
#endif
		case BT_HCI_CMD_CTLR_SET_EXT_ADV_PARAM:

#if defined(ESP32C6)
			assert(pkt[4] == 0x13 && pkt[5] == 0);
#endif
			++s_Reply[1];
			s_Reply[6] = 0;
			break;
		case BT_HCI_CMD_CTLR_SET_EXT_ADV_DATA:
			assert(pkt[2] > 4);
			s_Data = true;
			break;
		case BT_HCI_CMD_CTLR_SET_EXT_ADV_ENABLE:
			assert(s_Data && s_Buffers);
			s_Advertising = pkt[3] != 0;
			break;
		case BT_HCI_CMD_CTLR_SET_EVENT_MASK:
		case BT_HCI_CMD_BASEBAND_SET_EVENT_MASK:
		case BT_HCI_CMD_BASEBAND_SET_EVENT_MASK_PAGE2:
		case BT_HCI_CMD_CTLR_SET_EXT_SCAN_RESP_DATA:
		case BT_HCI_CMD_CTLR_SET_ADV_SET_RAND_ADDR:
			break;
		default:
			assert(false);
	}
}

#if defined(ESP32C3)
extern "C" bool btdm_controller_is_enabled(void);
void TestC3ColdStart(void);

extern "C" bool API_vhci_host_check_send_available(void)
{
	return true;
}

extern "C" int API_vhci_host_register_callback(const Callbacks *cb)
{
	assert(s_Ready && btdm_controller_is_enabled());
	s_Callbacks = cb;
	return 0;
}

extern "C" void API_vhci_host_send_packet(uint8_t *pkt, uint16_t len)
{
	uint8_t frame[1 + sizeof(s_Reply)] = { BT_HCI_H4_PKT_EVT };

	assert(pkt[0] == BT_HCI_H4_PKT_CMD && len == pkt[3] + 4);
	Command(pkt + 1);
	memcpy(frame + 1, s_Reply, s_Reply[1] + 2);
	assert(s_Callbacks->Receive(frame, s_Reply[1] + 3) == 0);
	s_Callbacks->Ready();
}
#else
void BtAppInitUserServices(void)
{
	assert(BtAppConnInit());
}

void BtAppEvtConnected(uint16_t Handle)
{
	assert(Handle < 2 && !s_Connected[Handle]);
	s_Connected[Handle] = true;
#if defined(TEST_CENTRAL)
	assert(BtPeerRole(Handle) == BT_CONN_ROLE_CENTRAL);
	assert(BtAppDiscoverDevice(BtPeerFindByHdl(Handle)));
#endif
}

void BtAppEvtDisconnected(uint16_t Handle)
{
	assert(Handle < 2 && s_Connected[Handle]);
	s_Connected[Handle] = false;
#if defined(TEST_CENTRAL)
	BtAppScan();
#endif
}

extern "C" bool r_ble_ll_ctrl_is_inited_check(void)
{
	return false;
}

int Esp32C6OsiInit(uint8_t links, uint8_t buffers, uint16_t len, int8_t power)
{
#if defined(TEST_CENTRAL)
	assert(links == 1);
#else
	assert(links == 2);
#endif
	assert(buffers == 10 && len == 251 && power == 0);
	if (s_Aborted)
	{
		return -17;
	}
	return s_Ready ? 0 : -11;
}
int32_t BtHciCtlrMemPoolSizeNeeded(void)
{
	return 27120;
}

void Esp32C6OsiAbort(void)
{
	assert(!s_Aborted && s_Reset);
	s_Aborted = true;
}

void Esp32C6OsiCheckStatus(void)
{
}

extern "C" void r_ble_hci_trans_cfg_hs(int (*evt)(uint8_t *, void *), void *pEvtCtx,
	int (*acl)(os_mbuf *, void *), void *pAclCtx)
{
	assert(pEvtCtx && pEvtCtx == pAclCtx);
	s_CtlrCtx = pEvtCtx;
	assert(s_Ready);
	s_Event = evt;
	s_Acl = acl;
}

extern "C" uint8_t *r_ble_hci_trans_buf_alloc(int type)
{
	assert(type == 3);
	return s_Cmd;
}

extern "C" int r_ble_hci_trans_hs_cmd_tx(uint8_t *pkt)
{
#if defined(TEST_CENTRAL)
	uint8_t status[] = { BT_HCI_EVT_COMMAND_STATUS, 4, 0, 1, pkt[0], pkt[1] };
#endif

	uint16_t op = pkt[0] | (pkt[1] << 8);

	Command(pkt);
	if ((s_FailBuffers && op == BT_HCI_CMD_CTLR_READ_BUFF_SIZE) ||
		(s_FailMask && op == BT_HCI_CMD_BASEBAND_SET_EVENT_MASK_PAGE2))
	{
		// Leave a packet queued when the command fails.
		uint8_t evt[] = { BT_HCI_EVT_DISCONN_COMPLETE, 4, 0, 0, 0, 0x13 };

		assert(s_Event(evt, s_CtlrCtx) == 0);
		s_Reply[5] = BT_HCI_ERR_HARDWARE_FAILURE;
	}
#if defined(TEST_CENTRAL)
	if (s_Initiating)
	{
		return s_Event(status, s_CtlrCtx);
	}
#endif
	return s_Event(s_Reply, s_CtlrCtx);
}

extern "C" void r_ble_hci_trans_buf_free(uint8_t *pkt)
{
	assert(pkt);
}

extern "C" os_mbuf *r_os_msys_get_pkthdr(uint16_t Len, uint16_t Space)
{
	assert(Len <= sizeof(s_Tx.Data) && Space == 4);
	return &s_Tx;
}

extern "C" int r_os_mbuf_append(os_mbuf *pBuf, const void *pData, uint16_t Len)
{
	assert(pBuf == &s_Tx && Len <= sizeof(s_Tx.Data));
	memcpy(pBuf->Data, pData, Len);
	return 0;
}

extern "C" int r_ble_hci_trans_hs_acl_tx(os_mbuf *pBuf)
{
#if defined(TEST_CENTRAL)
	if (pBuf->Data[8] == 2)
	{
		assert(pBuf->Data[9] == 247 && pBuf->Data[10] == 0);
		return 0;
	}
	// ATT Read By Group Type request for primary services on handle zero.
	assert(pBuf->Data[0] == 0 && pBuf->Data[6] == 4 && pBuf->Data[8] == 0x10);
	assert(pBuf->Data[13] == 0 && pBuf->Data[14] == 0x28);
	s_Discoveries++;
#else
#if defined(TEST_SECURITY)
	if (pBuf->Data[6] == 6)
	{
		assert(pBuf->Data[8] == 0x0b && (pBuf->Data[9] & 0x0d) == 0x0d);
		assert(pBuf->Data[0] < 2);
		s_SecurityRequest[pBuf->Data[0]] = true;
		return 0;
	}
#endif
	// ATT Read By Type response, one handle and the GAP device name
	assert(pBuf->Data[0] == 1 && pBuf->Data[6] == 4);
	assert(pBuf->Data[8] == 9 && pBuf->Data[9] == 10);
	assert(memcmp(pBuf->Data + 12, "IOsonata", 8) == 0);
	s_Reads++;
#endif
	return 0;
}
extern "C" uint16_t r_os_mbuf_len(const os_mbuf *buf)
{
	return buf->Len;
}

extern "C" int r_os_mbuf_copydata(const os_mbuf *buf, int off, int len, void *dst)
{
	assert(off == 0 && len == buf->Len);
	memcpy(dst, buf->Data, len);
	return 0;
}
extern "C" int r_os_mbuf_free_chain(os_mbuf *)
{
	return 0;
}

#endif

bool BtEvtQue(uint32_t Id, void *pCtx, BtEvtQueHandler_t handler)
{
	assert(!s_Pending);
	s_QueueId = Id;
	s_Pending = handler;
	s_QueueCtx = pCtx;
	return true;
}

SysLog_t *SysLogGet(void)
{
	return nullptr;
}

int SysLogPrintf(SysLog_t * const, const char *Format, ...)
{
#if defined(TEST_CENTRAL)
	va_list args;

	if (strncmp(Format, "HCI link ", 9) == 0)
	{
		va_start(args, Format);
		vsnprintf(s_LinkTiming, sizeof(s_LinkTiming), Format, args);
		va_end(args);
	}
#else
	(void)Format;
#endif
	return 0;
}

void IOPinConfig(int, int, int, IOPINDIR, IOPINRES, IOPINTYPE)
{
	assert(false);
}

void Dispatch()
{
	BtEvtQueHandler_t handler;

	assert(s_Pending);
	while (s_Pending)
	{
		handler = s_Pending;
		s_Pending = nullptr;
		handler(s_QueueId, s_QueueCtx);
	}
}

#if defined(TEST_CENTRAL)
uint32_t BtGattMsTick(void)
{
	return s_CentralMs;
}

void BtAppEvtConnectFailed(void)
{
	s_ConnectFailures++;
	BtAppScan();
}

bool BtAppScanReport(int8_t Rssi, uint8_t Type, uint8_t Addr[6], size_t Len, uint8_t *pData)
{
	BtGapPeerAddr_t peer = {};
	BtGapConnParams_t params = {};

	assert(s_Scanning && Rssi == -40 && Type == 0);
	assert(Len == 10 && !memcmp(pData + 2, "UARTDemo", 8));
	peer.Type = Type;
	memcpy(peer.Addr, Addr, sizeof(peer.Addr));
	params.IntervalMin = 15;
	params.IntervalMax = 30;
	params.Timeout = s_Timeout;
	BtAppScanStop();
	assert(BtGapConnect(&peer, &params));
	return false;
}

static unsigned s_Notifications;

void BtGattClientNotified(uint16_t ConnHdl, uint16_t ValHdl, uint8_t *pData, uint16_t Len)
{
	assert(ConnHdl == 0 && ValHdl == 0x0010);
	assert(Len == 5 && !memcmp(pData, "Hello", 5));
	s_Notifications++;
}

static void TestCentral()
{
	BtGapScanCfg_t scan = {};
	uint8_t report[] = {
		0x3e, 36, 0x0d, 1, 0x13, 0, 0, 1, 2, 3, 4, 5, 6,
		1, 0, 0xff, 0x7f, 0xd8, 0, 0, 0, 0, 0, 0, 0, 0, 0,
		10, 9, 9, 'U', 'A', 'R', 'T', 'D', 'e', 'm', 'o'
	};
	uint8_t connected[] = {
		0x3e, 19, 1, 0, 0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 24, 0, 0, 0, 144, 1, 0
	};
	uint8_t enhanced[] = {
		0x3e, 31, 0x0a, 0, 0, 0, 0, 0, 1, 2, 3, 4, 5, 6,
		0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 24, 0, 0, 0, 144, 1, 0
	};
	uint8_t updated[] = { 0x3e, 10, 3, 0, 0, 0, 12, 0, 0, 0, 100, 0 };
	uint8_t disconnected[] = { 5, 4, 0, 0, 0, 0x13 };
	os_mbuf mtu = { { 0, 0x20, 7, 0, 3, 0, 4, 0, 3, 247, 0 }, 11 };
	os_mbuf notification = { { 0, 0x20, 12, 0, 8, 0, 4, 0, 0x1b, 0x10, 0,
		'H', 'e', 'l', 'l', 'o' }, 16 };
	unsigned i;

	scan.Type = BTSCAN_TYPE_ACTIVE;
	scan.Param.Interval = BT_GAP_SCAN_INTERVAL;
	scan.Param.Duration = BT_GAP_SCAN_WINDOW;
	assert(BtAppScanInit(&scan));
	BtAppScan();
	// Reuse the only link after repeated supervision timeouts and a clean disconnect.
	for (i = 0; i < 6; i++)
	{
		s_Timeout = i ? 1000 : 4000;
		s_LinkTiming[0] = 0;
		disconnected[5] = i == 4 ? 0x13 : 0x08;
		assert(s_Scanning && !s_Advertising);
		assert(!s_Event(report, s_CtlrCtx));
		Dispatch();
		assert(s_Initiating && !s_Scanning);
		s_Initiating = false;
		assert(!s_Event(i % 2 ? enhanced : connected, s_CtlrCtx));
		Dispatch();
		assert(s_Connected[0] && s_Discoveries == i);
		// Simulate a 4 s completion even when the request was for 1 s.
		assert(strstr(s_LinkTiming, "interval_us=30000 latency=0 timeout_ms=4000"));
		updated[3] = 1;
		assert(!s_Event(updated, s_CtlrCtx));
		Dispatch();
		assert(strstr(s_LinkTiming, "timeout_ms=4000"));
		updated[3] = 0;
		assert(!s_Event(updated, s_CtlrCtx));
		Dispatch();
		assert(strstr(s_LinkTiming, "interval_us=15000 latency=0 timeout_ms=1000"));
		mtu.Data[9] = i ? 23 : 247;
		assert(!s_Acl(&mtu, s_CtlrCtx));
		Dispatch();
		assert(s_Discoveries == i + 1);
		assert(!s_Acl(&notification, s_CtlrCtx));
		Dispatch();
		assert(s_Notifications == i + 1);
		assert(!s_Event(disconnected, s_CtlrCtx));
		Dispatch();
		assert(!s_Connected[0] && s_Scanning && !s_Advertising);
	}

	// The production application status path must drive GAP cancellation.
	// Scan can resume only after the controller's terminal failure callback.
	BtAppScanStop();
	scan.Param.Timeout = 1;
	assert(BtAppScanInit(&scan));
	BtAppScan();
	assert(!s_Event(report, s_CtlrCtx));
	Dispatch();
	assert(s_Initiating && !s_Scanning);
	s_CentralMs = 999;
	BtAppCheckStatus();
	assert(s_Cancels == 0);
	s_CentralMs = 1000;
	BtAppCheckStatus();
	assert(s_Cancels == 1 && s_ConnectFailures == 0 && !s_Scanning);
	s_CentralMs = 2000;
	BtAppCheckStatus();
	assert(s_Cancels == 1 && s_Initiating);
	connected[3] = 2;
	s_Initiating = false;
	assert(!s_Event(connected, s_CtlrCtx));
	Dispatch();
	assert(s_ConnectFailures == 1 && s_Scanning && !s_Connected[0]);
	assert(!s_Event(report, s_CtlrCtx));
	Dispatch();
	assert(s_Initiating);
	connected[3] = 0;
	s_Initiating = false;
	assert(!s_Event(connected, s_CtlrCtx));
	Dispatch();
	assert(s_Connected[0]);
	assert(!s_Event(disconnected, s_CtlrCtx));
	Dispatch();
	assert(s_Scanning && !s_Connected[0]);
}
#elif defined(ESP32C6)
static void Connect(uint8_t Handle, uint8_t Peer)
{
	static uint8_t connected[] = {
		0x3e, 19, 1, 0, 1, 0, 1, 0, 1, 2, 3, 4, 5, 6, 24, 0, 0, 0, 144, 1, 0
	};
	static uint8_t terminated[] = { 0x3e, 6, 0x12, 0, 0, 0, 0, 1 };

	assert(s_Advertising);
	s_Advertising = false;
	connected[4] = Handle;
	connected[8] = Peer;
	terminated[5] = Handle;
	assert(!s_Event(connected, s_CtlrCtx));
	Dispatch();
	assert(s_Connected[Handle]);
	assert(!s_Event(terminated, s_CtlrCtx));
	Dispatch();
}

static void Disconnect(uint8_t Handle)
{
	static uint8_t disconnected[] = { 5, 4, 0, 1, 0, 0x13 };

	disconnected[3] = Handle;
	assert(!s_Event(disconnected, s_CtlrCtx));
	Dispatch();
	assert(!s_Connected[Handle] && s_Advertising);
}

#if defined(TEST_SECURITY)
void BtAppEvtSecured(uint16_t Handle)
{
	assert(Handle < 2);
	s_Secured[Handle]++;
}

static void Reconnect(uint8_t Handle, uint8_t Peer, uint8_t Key)
{
	uint8_t request[15] = { 0x3e, 13, 5, Handle };
	uint8_t encrypted[] = { 8, 4, 0, Handle, 0, 1 };
	BtConnSec_t sec = {};

	s_SecurityRequest[Handle] = false;
	s_ExpectedKey[Handle] = Key;
	Connect(Handle, Peer);
	assert(s_SecurityRequest[Handle] && !s_Secured[Handle]);
	assert(!s_Event(request, s_CtlrCtx));
	Dispatch();
	assert(s_KeySent[Handle] && !s_Secured[Handle]);
	assert(!s_Event(encrypted, s_CtlrCtx));
	Dispatch();
	assert(BtGapConnSecGet(Handle, &sec));
	assert(sec.Level == BT_GAP_SEC_LEVEL_LESC_AUTH && sec.KeySize == 16);
	assert(sec.Flags & BT_GAP_SEC_FLAG_BONDED);
	assert(s_Secured[Handle] == 1);
	assert(!s_Event(encrypted, s_CtlrCtx));
	Dispatch();
	assert(s_Secured[Handle] == 1);
}

static void TestMissingKey()
{
	uint8_t request[15] = { 0x3e, 13, 5, 1 };
	BtConnSec_t sec = {};

	Connect(1, 0);
	assert(!s_Advertising);
	assert(!s_Event(request, s_CtlrCtx));
	Dispatch();
	assert(s_KeyRejected && !s_KeySent[1] && !s_Secured[1]);
	Disconnect(1);
	assert(s_Connected[0] && s_Advertising);
	assert(BtGapConnSecGet(0, &sec));
	assert(sec.Level == BT_GAP_SEC_LEVEL_LESC_AUTH);
	assert(sec.Flags & BT_GAP_SEC_FLAG_BONDED);
}
#else
static void TestLink()
{
	static const uint8_t readName[] = {
		1, 0x20, 11, 0, 7, 0, 4, 0, 8, 1, 0, 0xff, 0xff, 0, 0x2a
	};
	os_mbuf rx = {};
	unsigned i;

	rx.Len = sizeof(readName);
	memcpy(rx.Data, readName, rx.Len);
	for (i = 0; i < 3; i++)
	{
		Connect(1, 1);
		assert(s_Advertising);
		Connect(0, 0);
		assert(!s_Advertising);
		Disconnect(1);
		assert(s_Connected[0]);
		Connect(1, 1);
		assert(!s_Advertising);
		Disconnect(0);
		assert(s_Connected[1]);
		assert(!s_Acl(&rx, s_CtlrCtx));
		Dispatch();
		assert(s_Reads == i + 1);
		Disconnect(1);
	}
}
#endif
#endif

int main([[maybe_unused]] int argc, [[maybe_unused]] char **argv)
{
	static BtAppCfg_t cfg = {};

#if defined(TEST_SECURITY)
	BtSmpKeys_t forgotten = {};
	BtHciCtlrDev_t *dev;

	if (argc == 2)
	{
		s_FailBuffers = !strcmp(argv[1], "buffers");
		s_FailMask = !strcmp(argv[1], "mask");
		g_TestBusyNvm = !strcmp(argv[1], "busy");
		assert(s_FailBuffers || s_FailMask || g_TestBusyNvm);
	}

	TestFlash();
	cfg.SecType = BTGAP_SECTYPE_LESC_MITM;
	cfg.SecExchg = BTAPP_SECEXCHG_DISPLAY | BTAPP_SECEXCHG_YESNO;
#endif
	cfg.pDevName = "IOsonata";
	cfg.AdvInterval = 100;
	cfg.ConnLedPort = -1;
	cfg.ConnLedPin = -1;
#if defined(ESP32C6)
#if defined(TEST_CENTRAL)
	cfg.Role = BTAPP_ROLE_CENTRAL;
	cfg.MaxMtu = 247;
	assert(!BtAppInit(&cfg));
	assert(BtHciCtlrErrorGet() == BT_HCI_CTLR_ERROR_CFG_SET);
	cfg.PeriphDevMax = 3;
	assert(!BtAppInit(&cfg));
	assert(BtHciCtlrErrorGet() == BT_HCI_CTLR_ERROR_CFG_SET);
	cfg.PeriphDevMax = 1;
#else
	cfg.Role = BTAPP_ROLE_PERIPHERAL;
	cfg.CentralDevMax = 2;
#endif
	cfg.ConnIntervalMin = 15;
	cfg.ConnIntervalMax = 30;
#else
	cfg.Role = BTAPP_ROLE_BROADCASTER;
#endif
	assert(!BtAppInit(&cfg));
	assert(!s_Reset && !s_Pending);
#if defined(ESP32C3)
	TestC3ColdStart();
#endif
	s_Ready = true;
#if defined(TEST_SECURITY)
	if (argc == 2)
	{
		assert(!BtAppInit(&cfg));
		assert(s_Reset && s_Aborted && !s_Advertising && !BtInitialized());
		dev = (BtHciCtlrDev_t *)s_CtlrCtx;
		assert(dev && !dev->Send && !dev->SendCommand);
		assert(!dev->Receive && !dev->hRxFifo);
		assert(!atomic_load(&dev->DevIntrf.EnCnt));
		if (s_FailBuffers || s_FailMask)
		{
			Dispatch();
			assert(!s_Pending && !s_Advertising);
		}
		// The C6 archive requires reset after a partial start.
		assert(!BtAppInit(&cfg));
		assert(BtHciCtlrErrorValueGet() == -17);
		assert(!dev->Send && !dev->SendCommand && !s_Advertising);
		assert(!dev->Receive && !dev->hRxFifo && !dev->RxHandler);
		assert(!atomic_load(&dev->DevIntrf.EnCnt));
		return 0;
	}
#endif
	assert(BtAppInit(&cfg));
#if defined(TEST_SECURITY)
	dev = (BtHciCtlrDev_t *)s_CtlrCtx;
	assert(!BtAppInit(&cfg));
	assert(BtInitialized() && !s_Aborted && dev->Receive && dev->hRxFifo);
#endif
#if defined(TEST_CENTRAL)
	assert(!s_Advertising && !s_Pending);
	TestCentral();
#elif defined(TEST_SECURITY)
	Connect(0, 0);
	Connect(1, 1);
	assert(s_SecurityRequest[0] && s_SecurityRequest[1]);
	TestBond();
	assert(BtSmpBondKeysLookup(0, 0, 0, &forgotten));
	Disconnect(0);
	Disconnect(1);
	assert(!BtSmpBondDelete(0));
	TestOfflineDelete();

	// Reverse the handles to check that key selection follows peer identity.
	Reconnect(0, 1, 0xa5);
	TestMissingKey();
	Connect(1, 0);
	assert(BtSmpBondAdd(1, &forgotten));
	Dispatch();
	Disconnect(1);
	Reconnect(1, 0, 128);
	TestBondClear();
	Disconnect(0);
	Disconnect(1);
#elif defined(ESP32C3)
	assert(s_Advertising && !s_Pending);
#else
	assert(s_Advertising && !s_Pending);
	TestLink();
#endif
	return 0;
}
