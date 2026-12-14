/* SPDX-License-Identifier: MIT */
/* In-image ESP32-C6 controller for the IOsonata HCI host. */
#include <string.h>
#include "bluetooth/bt_app.h"
#include "bluetooth/bt_hci.h"
#include "bluetooth/bt_hcievt.h"
#include "bluetooth/bt_hci_ctlr.h"
#include "bluetooth/bt_smp.h"
#include "crypto/crypto_uecc.h"
#include "coredev/interrupt.h"
#include "bt_esp32c6_private.h"

BtHciDevice_t *BtAppHciDevice(void);

static BtHciCtlrDev_t *s_Ctlr;
static bool s_Peripheral;
static bool s_Link;
static bool s_Queued;

static void ReceivePending(uint32_t, void *);

static void QueueReceive(void)
{
	uintptr_t state = DisableInterrupt();

	if (s_Ctlr && !s_Queued && CFifoPeek(s_Ctlr->hRxFifo))
	{
		s_Queued = BtEvtQue(0, nullptr, ReceivePending);
	}
	EnableInterrupt(state);
}

void BtHciCtlrProcess(BtHciCtlrDev_t * const pDev)
{
	BtHciCtlrPkt_t *pkt;
	unsigned i;

	if (!pDev || pDev != s_Ctlr)
	{
		return;
	}
	for (i = 0; i < 4; i++)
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

static void ReceivePending(uint32_t, void *)
{
	BtHciCtlrProcess(s_Ctlr);
	s_Queued = false;
	QueueReceive();
}

void BtHciCtlrCheckStatus(void)
{
	Esp32C6OsiCheckStatus();
	QueueReceive();
}

static int Receive(bool Event, uint8_t *pData, size_t Len)
{
	uintptr_t state;
	size_t count;

	if (!s_Ctlr || Len > s_Ctlr->PacketSize - BTHCICTLR_PKTHDR_LEN)
	{
		return -1;
	}
	// MAC and controller callbacks can produce packets in different contexts.
	state = DisableInterrupt();
	count = s_Ctlr->Receive(s_Ctlr, Event, pData, Len);
	EnableInterrupt(state);
	if (count != Len)
	{
		return -1;
	}
	QueueReceive();
	if (s_Ctlr->OnWake)
	{
		s_Ctlr->OnWake();
	}
	return 0;
}

static int ReceiveEvent(uint8_t *pEvt, void *)
{
	int res = 0;

	// Only command responses run synchronously, before the command returns.
	if (!s_Ctlr)
	{
		res = -1;
	}
	else if (pEvt[0] == BT_HCI_EVT_COMMAND_COMPLETE || pEvt[0] == BT_HCI_EVT_COMMAND_STATUS)
	{
		s_Ctlr->RxHandler(s_Ctlr, true, pEvt);
	}
	else
	{
		res = Receive(true, pEvt, pEvt[1] + 2U);
	}
	r_ble_hci_trans_buf_free(pEvt);
	return res;
}

static int ReceiveAcl(os_mbuf *pAcl, void *)
{
	uint8_t data[BT_HCI_CTLR_MTU_MAX];
	uint16_t len = r_os_mbuf_len(pAcl);
	int res = -1;

	if (len >= 4 && len <= sizeof(data) && !r_os_mbuf_copydata(pAcl, 0, len, data) &&
		len == 4U + data[2] + (data[3] << 8))
	{
		res = Receive(false, data, len);
	}
	r_os_mbuf_free_chain(pAcl);
	return res;
}

static size_t SendAcl(BtHciCtlrDev_t * const, void * const pData, size_t Len)
{
	const uint8_t *data = (const uint8_t *)pData;
	os_mbuf *acl;

	if (!data || Len < 4 || Len > BT_HCI_CTLR_MTU_MAX ||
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

static size_t SendCommand(BtHciCtlrDev_t * const, void * const pData, size_t Len)
{
	const int commandPool = 3;
	uint8_t *cmd;

	if (!pData || Len < 3 || Len != 3U + ((uint8_t *)pData)[2])
	{
		return 0;
	}
	cmd = r_ble_hci_trans_buf_alloc(commandPool);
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

	if (!s_Ctlr || !pDev || !OpCode || (ParamLen && !pParam))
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
	if (BtHciCtlrSendCommand(s_Ctlr, OpCode, pParam, ParamLen) && pDev->CmdDone)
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

bool BtHciCtlrStart(BtHciCtlrDev_t * const pDev, const BtHciCtlrCfg_t *pCfg)
{
	BtHciDevice_t *hci = BtAppHciDevice();
	uint8_t links;
	uint8_t buffers;
	int status;

	if (!pDev || !pCfg || !pDev->RxHandler || !hci || s_Ctlr)
	{
		return false;
	}
	BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_NONE, 0);
	if (!pCfg->Role || (pCfg->Role & ~(BT_GAP_ROLE_BROADCASTER | BT_GAP_ROLE_PERIPHERAL)))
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
	buffers = pCfg->TxPktCount > pCfg->RxPktCount ? pCfg->TxPktCount : pCfg->RxPktCount;
	if (links > 2 || pCfg->PeriphDevMax || pCfg->PeriodicAdvCount || pCfg->PeriodicSyncCount ||
		pCfg->PawrAdvCount || pCfg->PawrSyncCount || buffers > 10 || pCfg->MaxDataLen > 251)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, links);
		return false;
	}
	if (!BtHciCtlrRxFifoInit(pDev))
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_MEM_POOL, pDev->PacketSize);
		return false;
	}
	status = Esp32C6OsiInit(links, buffers ? buffers : 4,
							 pCfg->MaxDataLen ? pCfg->MaxDataLen : 251, pCfg->TxPower);
	if (status)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CTLR_INIT, status);
		return false;
	}
	s_Ctlr = pDev;
	pDev->Send = SendAcl;
	pDev->SendCommand = SendCommand;
	r_ble_hci_trans_cfg_hs(ReceiveEvent, nullptr, ReceiveAcl, nullptr);
	hci->CmdCredit = 1;
	status = BtHciCommand(hci, BT_HCI_CMD_BASEBAND_RESET, nullptr, 0, nullptr, 0);
	if (status)
	{
		s_Ctlr = nullptr;
		pDev->Send = nullptr;
		pDev->SendCommand = nullptr;
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CTLR_ENABLE, status);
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

// Unsupported role requests are diagnosed in BtHciCtlrStart.
void BtHciCtlrCentralSupport(void) {}
void BtHciCtlrPeriodicAdvSupport(void) {}

KeyAgreeEngine *BtHciCtlrKeyAgreeEngine(void)
{
	alignas(uint64_t) static uint8_t mem[CRYPTO_UECC_MEMSIZE];

	return CryptoUeccCreate(mem, sizeof(mem), BtCryptoCtlrRng());
}
