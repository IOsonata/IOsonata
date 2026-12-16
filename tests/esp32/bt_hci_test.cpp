/**-------------------------------------------------------------------------
@file	bt_hci_test.cpp

@brief	ESP32 controller tests for command, ACL and event queue handling.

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
#include <cstring>
#include "bluetooth/bt_app.h"
#include "bluetooth/bt_hci.h"
#include "bluetooth/bt_hcievt.h"
#include "bluetooth/bt_hci_ctlr.h"
#if defined(ESP32C3)
#include "bluetooth/bt_hci_h4.h"
#endif
#include "crypto/crypto_uecc.h"
#include "syslog.h"

#if defined(ESP32C3)
struct vhci_host_callback {
	void (*ready)(void);
	int (*recv)(uint8_t *, uint16_t);
};

static const vhci_host_callback *s_Callbacks;
static const uint8_t *s_InFlight;
#else
struct os_mbuf {
	uint16_t len;
	uint8_t first[4];
	uint8_t rest[BT_HCI_CTLR_MTU_MAX];
};

static int (*s_EvtCb)(uint8_t *, void *);
static int (*s_AclCb)(os_mbuf *, void *);
static uint8_t s_Cmd[258];
static os_mbuf s_Buf;
static unsigned s_FreedEvt;
static unsigned s_FreedAcl;
static bool s_AppendError;
static bool s_Aborted;
static bool s_Foreign;
static void *s_CtlrCtx;
#endif

static unsigned s_RxCount;
static unsigned s_RspCount;
static unsigned s_NotifyCount;
static unsigned s_SubmitCount;
static bool s_Refuse;
static uint8_t s_Acl[] = { 1, 0x20, 2, 0, 0xA1, 0xA2 };
static const uint8_t s_Reset[] = { 3, 0x0C, 0 };
static uint8_t s_Complete[] = { 0x0E, 4, 1, 3, 0x0C, 0 };

static BtHciDevice_t s_Hci;
static BtHciCtlrDev_t s_Ctlr;
static BtEvtQueHandler_t s_Queued;
static void *s_QueueCtx;
static uint32_t s_QueueId;
static bool s_Ready;
static bool s_Full;

static void Respond(void);
static int ReceiveAcl(void);

#if defined(ESP32C3)
BtHciDevice_t *BtAppHciDevice(void)
{
	return &s_Hci;
}
#endif

bool BtEvtQue(uint32_t Id, void *pCtx, BtEvtQueHandler_t handler)
{
	if (s_Full || s_Queued)
	{
		return false;
	}
	s_QueueId = Id;
	s_Queued = handler;
	s_QueueCtx = pCtx;
	++s_NotifyCount;
	return true;
}

static void Dispatch(void)
{
	BtEvtQueHandler_t handler = s_Queued;

	assert(handler);
	s_Queued = nullptr;
	handler(s_QueueId, s_QueueCtx);
}

static void Receive(BtHciCtlrDev_t *dev, bool event, uint8_t *pkt)
{
	assert(dev == &s_Ctlr);
	if (event)
	{
		assert(memcmp(pkt, s_Complete, sizeof(s_Complete)) == 0);
		BtHciProcessEvent(&s_Hci, (BtHciEvtPacket_t *)pkt);
		++s_RspCount;
		return;
	}
	assert(memcmp(pkt, s_Acl, sizeof(s_Acl)) == 0);
	++s_RxCount;
}

CryptoUecc *CryptoUeccCreate(void *, size_t, RngEngine *)
{
	return nullptr;
}

RngEngine *BtCryptoCtlrRng(void)
{
	return nullptr;
}

SysLog_t *SysLogGet(void)
{
	return nullptr;
}

int SysLogPrintf(SysLog_t * const, const char *, ...)
{
	return 0;
}

#if defined(ESP32C3)
extern "C" bool btdm_controller_is_enabled(void);
void TestC3ColdStart(void);
void TestC3Stopped(void);
void TestC3Irq(bool Run);
void TestC3Command(void (*Handler)(void));
void TestC3DispatchOrder(void);

extern "C" int API_vhci_host_register_callback(const vhci_host_callback *cb)
{
	assert(s_Ready && btdm_controller_is_enabled());
	if (s_Refuse)
	{
		return -1;
	}
	s_Callbacks = cb;
	return 0;
}

extern "C" bool API_vhci_host_check_send_available(void)
{
	return !s_Refuse;
}

extern "C" void API_vhci_host_send_packet(uint8_t *pkt, uint16_t len)
{
	s_InFlight = pkt;
	s_SubmitCount++;
	if (pkt[0] == BT_HCI_H4_PKT_CMD)
	{
		assert(len == 1 + sizeof(s_Reset));
		assert(memcmp(pkt + 1, s_Reset, sizeof(s_Reset)) == 0);
		TestC3Command(Respond);
	}
}

static int ReceiveAcl()
{
	uint8_t buf[1 + sizeof(s_Acl)] = { BT_HCI_H4_PKT_ACL };

	memcpy(buf + 1, s_Acl, sizeof(s_Acl));
	return s_Callbacks->recv(buf, sizeof(buf));
}

// Delivers a packet through the controller's receive callback
static int Deliver(uint8_t Type, const uint8_t *pData, uint16_t Len)
{
	uint8_t buf[1 + BT_HCI_CTLR_MTU_MAX] = { Type };

	memcpy(buf + 1, pData, Len);
	return s_Callbacks->recv(buf, Len + 1);
}

#else
extern "C" bool r_ble_ll_ctrl_is_inited_check(void)
{
	return s_Foreign;
}

int Esp32C6OsiInit(uint8_t links, uint8_t buffers, uint16_t len, int8_t power)
{
	assert(links == 0 && buffers == 4 && len == 251 && power == 0);
	return s_Ready ? 0 : -11;
}
int32_t BtHciCtlrMemPoolSizeNeeded(void)
{
	return 27120;
}

void Esp32C6OsiAbort(void)
{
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
	s_EvtCb = evt;
	s_AclCb = acl;
}

extern "C" uint8_t *r_ble_hci_trans_buf_alloc(int type)
{
	assert(type == 3);
	return s_Refuse ? nullptr : s_Cmd;
}

extern "C" void r_ble_hci_trans_buf_free(uint8_t *pkt)
{
	assert(pkt == s_Complete);
	s_FreedEvt++;
}

extern "C" int r_ble_hci_trans_hs_cmd_tx(uint8_t *pkt)
{
	assert(pkt == s_Cmd && memcmp(pkt, s_Reset, sizeof(s_Reset)) == 0);
	s_SubmitCount++;
	Respond();
	return 0;
}

extern "C" os_mbuf *r_os_msys_get_pkthdr(uint16_t len, uint16_t space)
{
	assert(len == sizeof(s_Acl) && space == 4);
	return s_Refuse ? nullptr : &s_Buf;
}

extern "C" int r_os_mbuf_append(os_mbuf *buf, const void *pkt, uint16_t len)
{
	assert(buf == &s_Buf && len == sizeof(s_Acl));
	assert(memcmp(pkt, s_Acl, len) == 0);
	return s_AppendError ? -1 : 0;
}

extern "C" int r_ble_hci_trans_hs_acl_tx(os_mbuf *buf)
{
	assert(buf == &s_Buf);
	s_SubmitCount++;
	return 0;
}

extern "C" uint16_t r_os_mbuf_len(const os_mbuf *buf)
{
	return buf->len;
}

extern "C" int r_os_mbuf_copydata(const os_mbuf *buf, int off, int len, void *data)
{
	assert(off == 0 && len == sizeof(s_Acl));
	memcpy(data, buf->first, 4);
	memcpy((uint8_t *)data + 4, buf->rest, len - 4);
	return 0;
}

extern "C" int r_os_mbuf_free_chain(os_mbuf *)
{
	s_FreedAcl++;
	return 0;
}

static int ReceiveAcl()
{
	os_mbuf buf = {};

	buf.len = sizeof(s_Acl);
	memcpy(buf.first, s_Acl, 4);
	memcpy(buf.rest, s_Acl + 4, sizeof(s_Acl) - 4);
	return s_AclCb(&buf, s_CtlrCtx);
}
#endif

// Only the vendor side is simulated. The host must
// consume Command Complete before the application starts running events.
static void Respond(void)
{
#if defined(ESP32C3)
	uint8_t rsp[1 + sizeof(s_Complete)] = { BT_HCI_H4_PKT_EVT };

	memcpy(rsp + 1, s_Complete, sizeof(s_Complete));
	assert(s_Callbacks->recv(rsp, sizeof(rsp)) == 0);
	s_Callbacks->ready();
#else
	assert(s_EvtCb(s_Complete, s_CtlrCtx) == 0);
#endif
}

// The first packet is still queued. Neither a repeat call nor a second
// device may take the controller or reinitialize the live interface.
static void TestControllerOwnership(const BtHciCtlrCfg_t *pCfg)
{
	BtHciCtlrDev_t other = {};
	BtHciCtlrCfg_t cfg = *pCfg;
	DevIntrf_t *intrf = &s_Ctlr.DevIntrf;
	hCFifo_t fifo = s_Ctlr.hRxFifo;
	auto receive = s_Ctlr.Receive;
	auto send = s_Ctlr.Send;
	auto command = s_Ctlr.SendCommand;
	auto powerOff = intrf->PowerOff;

	DeviceIntrfEnable(intrf);
	assert(atomic_load(&intrf->EnCnt) == 2);
	assert(DeviceIntrfStartTx(intrf, 0));
	assert(!BtHciCtlrEnable(&s_Ctlr, &cfg));
	assert(!BtHciCtlrEnable(&other, &cfg));
	assert(!other.Send && !other.Receive && !other.hRxFifo);
	assert(!atomic_load(&other.DevIntrf.EnCnt));
	assert(!BtHciCtlrInit(&s_Ctlr, &cfg));
	// A port start with a separately prepared device must also be harmless.
	other.RxHandler = Receive;
	assert(!BtHciCtlrStart(&other, &cfg));
	assert(!other.Send);
	assert(!DeviceIntrfStartTx(intrf, 0));
	DeviceIntrfStopTx(intrf);
	assert(atomic_load(&intrf->EnCnt) == 2);
	DeviceIntrfDisable(intrf);
	assert(atomic_load(&intrf->EnCnt) == 1);
	assert(intrf->PowerOff == powerOff);
	assert(s_Ctlr.Send == send && s_Ctlr.SendCommand == command);
	assert(s_Ctlr.Receive == receive && s_Ctlr.hRxFifo == fifo);
	assert(s_Ctlr.RxHandler == Receive);
}

int main()
{
	BtHciCtlrCfg_t cfg = {};
	alignas(CFifo_t) static uint8_t rxmem[BTHCICTLR_PKT_CFIFO_TOTAL_MEMSIZE(2, BT_HCI_CTLR_MTU_MAX)];
#if defined(ESP32C3)
	uint8_t malformed[] = { 0x0E, 4, 1 };
	const unsigned depth = 2;
	const unsigned initial = 1;
	const unsigned burst = 2;
#else
	const unsigned initial = 0;
	const unsigned burst = 2;
	const unsigned depth = 2;
#endif
	unsigned i;

	cfg.RxHandler = Receive;
	cfg.pRxFifoMem = rxmem;
	cfg.RxFifoMemSize = sizeof(rxmem);
	s_Hci.Command = BtHciCtlrCommand;
#if defined(ESP32C3)
	cfg.Role = BT_GAP_ROLE_BROADCASTER;
	assert(!s_Callbacks);
#else
	cfg.Role = BT_GAP_ROLE_CENTRAL;
	assert(!BtHciCtlrEnable(&s_Ctlr, &cfg));
	assert(BtHciCtlrErrorGet() == BT_HCI_CTLR_ERROR_CENTRAL_SUPPORT);
	cfg.Role = BT_GAP_ROLE_PERIPHERAL;
	cfg.CentralDevMax = 3;
	BtHciCtlrPeripheralSupport();
	BtHciCtlrLinkSupport();
	assert(!BtHciCtlrEnable(&s_Ctlr, &cfg));
	assert(BtHciCtlrErrorGet() == BT_HCI_CTLR_ERROR_CFG_SET);
	cfg.Role = BT_GAP_ROLE_BROADCASTER;
	cfg.CentralDevMax = 1;
#endif
	assert(!BtHciCtlrEnable(&s_Ctlr, &cfg));
	assert(!s_SubmitCount);
#if defined(ESP32C3)
	assert(BtHciCtlrErrorGet() == BT_HCI_CTLR_ERROR_CTLR_ENABLE);
#else
	assert(BtHciCtlrErrorGet() == BT_HCI_CTLR_ERROR_CTLR_INIT);
	assert(BtHciCtlrErrorValueGet() == -11);
#endif
#if defined(ESP32C3)
	TestC3ColdStart();
#endif
	s_Ready = true;
#if !defined(ESP32C3)
	s_Foreign = true;
	assert(!BtHciCtlrEnable(&s_Ctlr, &cfg));
	assert(!s_EvtCb && !s_AclCb && !s_SubmitCount);
	s_Foreign = false;
#endif
#if defined(ESP32C3)
	s_Refuse = true;
	assert(!BtHciCtlrEnable(&s_Ctlr, &cfg));
	assert(BtHciCtlrErrorGet() == BT_HCI_CTLR_ERROR_CTLR_INIT);
	assert(BtHciCtlrErrorValueGet() == -1);
	TestC3Stopped();
	s_Refuse = false;
	s_Complete[5] = BT_HCI_ERR_HARDWARE_FAILURE;
	assert(!BtHciCtlrEnable(&s_Ctlr, &cfg));
	assert(BtHciCtlrErrorValueGet() == BT_HCI_ERR_HARDWARE_FAILURE);
	TestC3Stopped();
	Dispatch();
	s_Complete[5] = 0;
	s_RspCount = 0;
	s_NotifyCount = 0;
	s_SubmitCount = 0;
#else
	s_Refuse = true;
	assert(!BtHciCtlrEnable(&s_Ctlr, &cfg));
	assert(s_Aborted && !s_Ctlr.Send && !s_Ctlr.SendCommand);
	assert(BtHciCtlrErrorGet() == BT_HCI_CTLR_ERROR_CTLR_ENABLE);
#endif
	s_Refuse = false;
	assert(BtHciCtlrEnable(&s_Ctlr, &cfg));
	assert(BtHciCtlrErrorGet() == BT_HCI_CTLR_ERROR_NONE);
	assert(s_Ctlr.hRxFifo == (hCFifo_t)rxmem);
	assert(s_SubmitCount == 1 && s_NotifyCount == initial && s_RspCount == 1);
	assert(s_Hci.CmdCredit == 1);
#if defined(ESP32C3)
	Dispatch();
	assert(Deliver(BT_HCI_H4_PKT_EVT, malformed, sizeof(malformed)) != 0);
	assert(Deliver(BT_HCI_H4_PKT_CMD, s_Reset, sizeof(s_Reset)) != 0);
	assert(s_Callbacks->recv(malformed, 1) != 0);
#endif
	assert(s_NotifyCount == initial);

	s_Full = true;
	for (i = 0; i < depth; i++)
	{
		assert(ReceiveAcl() == 0);
		if (i == 0)
		{
			TestControllerOwnership(&cfg);
		}
	}
	assert(ReceiveAcl() != 0);
	assert(!s_Queued && !s_RxCount);
	s_Full = false;
	BtHciCtlrCheckStatus();
	BtHciCtlrCheckStatus();
	assert(s_NotifyCount == initial + 1);
	Dispatch();
	assert(s_RxCount == burst);
	while (s_Queued)
	{
		Dispatch();
	}
	assert(s_RxCount == depth);
	assert(ReceiveAcl() == 0);
	Dispatch();
	assert(s_RxCount == depth + 1);

	s_Refuse = true;
	assert(!s_Ctlr.Send(&s_Ctlr, s_Acl, sizeof(s_Acl)));
	assert(s_SubmitCount == 1);
	s_Refuse = false;
	assert(s_Ctlr.Send(&s_Ctlr, s_Acl, sizeof(s_Acl)) == sizeof(s_Acl));
	assert(s_SubmitCount == 2);
#if defined(ESP32C3)
	// The copy stays in use until the controller reports the send done.
	assert(!s_Ctlr.Send(&s_Ctlr, s_Acl, sizeof(s_Acl)) && s_SubmitCount == 2);
	assert(s_InFlight[0] == BT_HCI_H4_PKT_ACL);
	assert(memcmp(s_InFlight + 1, s_Acl, sizeof(s_Acl)) == 0);
	s_Callbacks->ready();
	assert(s_Ctlr.Send(&s_Ctlr, s_Acl, sizeof(s_Acl)) == sizeof(s_Acl) && s_SubmitCount == 3);
	s_Callbacks->ready();
	s_Full = true;
	TestC3Irq(true);
	assert(!s_Queued);
	s_Full = false;
	BtHciCtlrCheckStatus();
	Dispatch();
	TestC3Irq(false);
	TestC3DispatchOrder();
	Dispatch();
	DeviceIntrfPowerOff(&s_Ctlr.DevIntrf);
	TestC3Stopped();
#else
	assert(s_FreedEvt == 1);
	assert(s_FreedAcl == (unsigned)depth + 2);
	s_AppendError = true;
	assert(!s_Ctlr.Send(&s_Ctlr, s_Acl, sizeof(s_Acl)));
	assert(s_FreedAcl == (unsigned)depth + 3 && s_SubmitCount == 2);
	s_Aborted = false;
	DeviceIntrfPowerOff(&s_Ctlr.DevIntrf);
	assert(s_Aborted && !s_Ctlr.Send && !s_Ctlr.Receive);
#endif
	return 0;
}
