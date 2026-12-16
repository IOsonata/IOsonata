/**-------------------------------------------------------------------------
@file	bt_hci_ctlr_esp32c6.cpp

@brief	ESP32-C6 HCI controller interface for the IOsonata Bluetooth host.

@author	Hoang Nguyen Hoan
@date	Dec. 14, 2026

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
#include <string.h>
#include "bluetooth/bt_app.h"
#include "bluetooth/bt_hci.h"
#include "bluetooth/bt_hcievt.h"
#include "bluetooth/bt_hci_ctlr.h"
#include "bluetooth/bt_smp.h"
#include "crypto/crypto_uecc.h"
#include "coredev/interrupt.h"

#define ESP32_BT_CMD_POOL		3
#define ESP32_BT_MAX_LINKS		2
#define ESP32_BT_MAX_BUFFERS	10
#define ESP32_BT_MAX_DATA_LEN	251

// Only applications that use the generic scan module resolve this reference.
extern "C" __attribute__((weak)) void (* const g_pBtHciCtlrCentralSupport)(void);

// libble_app.a host side transport, ESP-IDF v5.5.1
extern "C" {
struct os_mbuf;
extern void r_ble_hci_trans_cfg_hs(int (*evt)(uint8_t *, void *), void *evt_arg,
								   int (*acl)(struct os_mbuf *, void *), void *acl_arg);
extern uint8_t *r_ble_hci_trans_buf_alloc(int type);
extern void r_ble_hci_trans_buf_free(uint8_t *buf);
extern int r_ble_hci_trans_hs_cmd_tx(uint8_t *cmd);
extern int r_ble_hci_trans_hs_acl_tx(struct os_mbuf *om);
extern struct os_mbuf *r_os_msys_get_pkthdr(uint16_t size, uint16_t user_hdr_len);
extern int r_os_mbuf_append(struct os_mbuf *om, const void *data, uint16_t len);
extern int r_os_mbuf_copydata(const struct os_mbuf *om, int off, int len, void *dst);
extern uint16_t r_os_mbuf_len(const struct os_mbuf *om);
extern int r_os_mbuf_free_chain(struct os_mbuf *om);
}

// Controller callbacks, bt_osi_esp32c6.cpp
void Esp32C6OsiAbort(void);
int Esp32C6OsiInit(uint8_t Links, uint8_t Buffers, uint16_t DataLen, int8_t Power);
void Esp32C6OsiCheckStatus(void);

static BtHciCtlrDev_t *s_pBtHciCtlr;
static bool s_Peripheral;
static bool s_Link;
static bool s_Queued;
static volatile bool s_RxRetry;
static uint8_t s_ResetStatus;
alignas(uint64_t) static uint8_t s_KeyAgreeMem[CRYPTO_UECC_MEMSIZE];

static void ReceivePending(uint32_t EvtId, void *pCtx);
static int ReceiveEvent(uint8_t *pEvt, void *pCtx);
static int ReceiveAcl(os_mbuf *pAcl, void *pCtx);
static size_t SendAcl(BtHciCtlrDev_t * const pDev, void * const pData, size_t Len);
static size_t SendCommand(BtHciCtlrDev_t * const pDev, void * const pData, size_t Len);

bool BtHciCtlrInUse(void)
{
	return s_pBtHciCtlr != nullptr;
}

static void QueueReceive(void)
{
	uintptr_t state = DisableInterrupt();

	if (s_pBtHciCtlr && !s_Queued && CFifoPeek(s_pBtHciCtlr->hRxFifo))
	{
		s_Queued = BtEvtQue(0, s_pBtHciCtlr, ReceivePending);
		s_RxRetry = !s_Queued;
	}
	EnableInterrupt(state);
}

void BtHciCtlrProcess(BtHciCtlrDev_t * const pDev)
{
	BtHciCtlrPkt_t *pkt;
	unsigned count;
	unsigned i;

	if (!pDev || pDev != s_pBtHciCtlr)
	{
		return;
	}
	// Process only packets already present when dispatch starts.
	count = CFifoUsed(pDev->hRxFifo);
	for (i = 0; i < count; i++)
	{
		pkt = (BtHciCtlrPkt_t *)CFifoPeek(pDev->hRxFifo);
		if (!pkt)
		{
			break;
		}
		pDev->RxHandler(pDev, pkt->ValHdl != 0, pkt->Data);
		CFifoGet(pDev->hRxFifo);
	}
}

static void ReceivePending(uint32_t, void *pCtx)
{
	BtHciCtlrProcess((BtHciCtlrDev_t *)pCtx);
	s_Queued = false;
	QueueReceive();
}

void BtHciCtlrCheckStatus(void)
{
	Esp32C6OsiCheckStatus();
	if (s_RxRetry)
	{
		QueueReceive();
	}
}

static int Receive(BtHciCtlrDev_t *pDev, bool bEvent, uint8_t *pData, size_t Len)
{
	uintptr_t state;
	size_t count;

	if (!pDev || Len > pDev->PacketSize - BTHCICTLR_PKTHDR_LEN)
	{
		return -1;
	}
	// MAC and controller callbacks can produce packets in different contexts.
	state = DisableInterrupt();
	count = pDev->Receive(pDev, bEvent, pData, Len);
	EnableInterrupt(state);
	if (count != Len)
	{
		return -1;
	}
	QueueReceive();
	if (pDev->OnWake)
	{
		pDev->OnWake();
	}
	return 0;
}

static int ReceiveEvent(uint8_t *pEvt, void *pCtx)
{
	BtHciCtlrDev_t *pDev = (BtHciCtlrDev_t *)pCtx;
	BtHciEvtPacket_t *evt = (BtHciEvtPacket_t *)pEvt;
	BtHciEvtCmdComplete_t *complete = (BtHciEvtCmdComplete_t *)evt->Data;
	int res = 0;

	// Only command responses run synchronously, before the command returns.
	if (!pDev || pDev != s_pBtHciCtlr)
	{
		res = -1;
	}
	else if (evt->Hdr.Evt == BT_HCI_EVT_COMMAND_COMPLETE || evt->Hdr.Evt == BT_HCI_EVT_COMMAND_STATUS)
	{
		if (evt->Hdr.Evt == BT_HCI_EVT_COMMAND_COMPLETE && evt->Hdr.Len >= sizeof(*complete) &&
			complete->CmdCode == BT_HCI_CMD_BASEBAND_RESET)
		{
			s_ResetStatus = complete->RetParam[0];
		}
		pDev->RxHandler(pDev, true, pEvt);
	}
	else
	{
		res = Receive(pDev, true, pEvt, evt->Hdr.Len + sizeof(evt->Hdr));
	}
	r_ble_hci_trans_buf_free(pEvt);
	return res;
}

static int ReceiveAcl(os_mbuf *pAcl, void *pCtx)
{
	BtHciCtlrDev_t *pDev = (BtHciCtlrDev_t *)pCtx;
	uint8_t data[BT_HCI_CTLR_MTU_MAX];
	uint16_t len = r_os_mbuf_len(pAcl);
	int res = -1;

	if (pDev && pDev == s_pBtHciCtlr && len >= 4 && len <= sizeof(data) &&
		!r_os_mbuf_copydata(pAcl, 0, len, data) &&
		len == 4U + data[2] + (data[3] << 8))
	{
		res = Receive(pDev, false, data, len);
	}
	r_os_mbuf_free_chain(pAcl);
	return res;
}

static size_t SendAcl(BtHciCtlrDev_t * const pDev, void * const pData, size_t Len)
{
	const uint8_t *data = (const uint8_t *)pData;
	os_mbuf *acl;

	if (!pDev || pDev != s_pBtHciCtlr || !data || Len < 4 || Len > BT_HCI_CTLR_MTU_MAX ||
		Len != 4U + data[2] + (data[3] << 8))
	{
		return 0;
	}
	acl = r_os_msys_get_pkthdr(Len, 4);
	if (!acl)
	{
		return 0;
	}
	if (r_os_mbuf_append(acl, data, Len))
	{
		r_os_mbuf_free_chain(acl);
		return 0;
	}
	return r_ble_hci_trans_hs_acl_tx(acl) == 0 ? Len : 0;
}

static size_t SendCommand(BtHciCtlrDev_t * const pDev, void * const pData, size_t Len)
{
	uint8_t *cmd;

	if (!pDev || pDev != s_pBtHciCtlr || !pData || Len < BTHCICTLR_CMD_HDR_LEN ||
		Len - BTHCICTLR_CMD_HDR_LEN != ((uint8_t *)pData)[2])
	{
		return 0;
	}
	cmd = r_ble_hci_trans_buf_alloc(ESP32_BT_CMD_POOL);
	if (!cmd)
	{
		return 0;
	}
	memcpy(cmd, pData, Len);
	return r_ble_hci_trans_hs_cmd_tx(cmd) == 0 ? Len : 0;
}

uint8_t BtHciCtlrCommand(BtHciDevice_t * const pDev, uint16_t OpCode, const void *pParam,
						 uint8_t ParamLen, void *pRet, uint8_t RetLen)
{
	uint8_t status = BT_HCI_ERR_HARDWARE_FAILURE;

	if (!s_pBtHciCtlr || !pDev || !OpCode || (ParamLen && !pParam))
	{
		return BT_HCI_ERR_INVALID_COMMAND_PARAM;
	}
	if (pDev->CmdOpCode || !pDev->CmdCredit)
	{
		return BT_HCI_ERR_COMMAND_DISALLOWED;
	}
	pDev->CmdOpCode = OpCode;
	pDev->CmdStatus = 0;
	pDev->CmdDone = false;
	pDev->pCmdRet = (uint8_t *)pRet;
	pDev->CmdRetLen = pRet ? RetLen : 0;
	pDev->CmdCredit = 0;
	if (BtHciCtlrSendCommand(s_pBtHciCtlr, OpCode, pParam, ParamLen) && pDev->CmdDone)
	{
		status = pDev->CmdStatus;
	}
	else
	{
		pDev->CmdCredit = 1;
	}
	pDev->CmdOpCode = 0;
	pDev->pCmdRet = nullptr;
	pDev->CmdRetLen = 0;
	return status;
}

static void DetachController(BtHciCtlrDev_t *pDev)
{
	pDev->Send = nullptr;
	pDev->SendCommand = nullptr;
	pDev->Receive = nullptr;
	pDev->hRxFifo = nullptr;
	pDev->RxHandler = nullptr;
	pDev->OnWake = nullptr;
	pDev->DevIntrf.EnCnt = 0;
}

// The archive cannot restart after a partial start. Disconnect host
// callbacks before releasing the interrupt routes, modem RAM and PHY.
static void ControllerPowerOff(DevIntrf_t * const pIntrf)
{
	BtHciCtlrDev_t *dev = (BtHciCtlrDev_t *)pIntrf->pDevData;
	uintptr_t state = DisableInterrupt();

	if (dev && dev == s_pBtHciCtlr)
	{
		s_pBtHciCtlr = nullptr;
		s_Queued = false;
		s_RxRetry = false;
		DetachController(dev);
		Esp32C6OsiAbort();
	}
	EnableInterrupt(state);
}

bool BtHciCtlrStart(BtHciCtlrDev_t * const pDev, const BtHciCtlrCfg_t *pCfg)
{
	uint16_t links;
	uint8_t buffers;
	int status;

	if (!pDev || !pCfg || !pDev->RxHandler || BtHciCtlrInUse())
	{
		return false;
	}
	BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_NONE, 0);
	if (!pCfg->Role || (pCfg->Role & ~(BT_GAP_ROLE_BROADCASTER | BT_GAP_ROLE_PERIPHERAL |
									 BT_GAP_ROLE_OBSERVER | BT_GAP_ROLE_CENTRAL)))
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CENTRAL_SUPPORT, pCfg->Role);
		return false;
	}
	links = (pCfg->Role & BT_GAP_ROLE_PERIPHERAL) ? pCfg->CentralDevMax : 0;
	if ((pCfg->Role & BT_GAP_ROLE_PERIPHERAL) && (!s_Peripheral || !s_Link || !links))
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_PERIPHERAL_SUPPORT, pCfg->Role);
		return false;
	}
	if (pCfg->Role & (BT_GAP_ROLE_CENTRAL | BT_GAP_ROLE_OBSERVER))
	{
		if (&g_pBtHciCtlrCentralSupport == nullptr)
		{
			BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CENTRAL_SUPPORT, pCfg->Role);
			return false;
		}
		g_pBtHciCtlrCentralSupport();
	}

	// BtGapConnect starts link support on demand. Reserve the controller
	// memory for outgoing connections before scanning starts.
	if (pCfg->Role & BT_GAP_ROLE_CENTRAL)
	{
		if (!pCfg->PeriphDevMax)
		{
			BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, 0);
			return false;
		}
		links += pCfg->PeriphDevMax;
	}
	else if (pCfg->PeriphDevMax)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, pCfg->PeriphDevMax);
		return false;
	}
	buffers = pCfg->TxPktCount > pCfg->RxPktCount ? pCfg->TxPktCount : pCfg->RxPktCount;
	if (links > ESP32_BT_MAX_LINKS ||
		pCfg->PeriodicAdvCount || pCfg->PeriodicSyncCount || pCfg->PawrAdvCount || pCfg->PawrSyncCount ||
		buffers > ESP32_BT_MAX_BUFFERS || pCfg->MaxDataLen > ESP32_BT_MAX_DATA_LEN)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, links);
		return false;
	}
	if (!BtHciCtlrRxFifoInit(pDev))
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_MEM_POOL, pDev->PacketSize);
		return false;
	}
	status = Esp32C6OsiInit((uint8_t)links, buffers ? buffers : 4,
							 pCfg->MaxDataLen ? pCfg->MaxDataLen : ESP32_BT_MAX_DATA_LEN, pCfg->TxPower);
	if (status)
	{
		// OsiInit already released its resources on failure. It reports a
		// short memory pool itself.
		DetachController(pDev);
		if (BtHciCtlrErrorGet() == BT_HCI_CTLR_ERROR_NONE)
		{
			BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CTLR_INIT, status);
		}
		return false;
	}
	pDev->DevIntrf.PowerOff = ControllerPowerOff;
	s_pBtHciCtlr = pDev;
	pDev->Send = SendAcl;
	pDev->SendCommand = SendCommand;
	r_ble_hci_trans_cfg_hs(ReceiveEvent, pDev, ReceiveAcl, pDev);

	// Reset completes inline. RxHandler delivers the initial command credit.
	s_ResetStatus = BT_HCI_ERR_HARDWARE_FAILURE;
	if (!BtHciCtlrSendCommand(pDev, BT_HCI_CMD_BASEBAND_RESET, nullptr, 0) || s_ResetStatus)
	{
		DeviceIntrfPowerOff(&pDev->DevIntrf);
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CTLR_ENABLE, s_ResetStatus);
		return false;
	}
	return true;
}

void BtHciCtlrPeripheralSupport(void)
{
	s_Peripheral = true;
}

void BtHciCtlrLinkSupport(void)
{
	s_Link = true;
}

void BtHciCtlrPeriodicAdvSupport(void)
{
}

KeyAgreeEngine *BtHciCtlrKeyAgreeEngine(void)
{
	return CryptoUeccCreate(s_KeyAgreeMem, sizeof(s_KeyAgreeMem), BtCryptoCtlrRng());
}
