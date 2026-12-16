/**-------------------------------------------------------------------------
@file	bt_hci_ctlr_esp32.cpp

@brief	ESP32 HCI controller interface for the IOsonata Bluetooth host.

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

#include "bt_hci_esp32.h"
#include "idelay.h"

extern "C" __attribute__((weak)) void (* const g_pBtHciCtlrCentralSupport)(void);

static BtHciCtlrDev_t *s_pBtHciCtlr;
static bool s_Peripheral;
static bool s_Link;
static bool s_Queued;
static volatile bool s_RxRetry;
static uint8_t s_ResetStatus;
static bool s_ResetDone;
static uint32_t s_RxTicket;
alignas(uint64_t) static uint8_t s_KeyAgreeMem[CRYPTO_UECC_MEMSIZE];

static void ReceivePending(uint32_t EvtId, void *pCtx);
static void CommandWait(const volatile bool *pDone);
static size_t SendAcl(BtHciCtlrDev_t * const pDev, void * const pData, size_t Len);
static size_t SendCommand(BtHciCtlrDev_t * const pDev, void * const pData, size_t Len);

bool BtHciCtlrInUse(void)
{
	return s_pBtHciCtlr != nullptr || Esp32BtControllerInUse();
}

static void QueueReceive(void)
{
	uintptr_t state = DisableInterrupt();

	if (s_pBtHciCtlr && !s_Queued && CFifoPeek(s_pBtHciCtlr->hRxFifo))
	{
		s_RxTicket++;
		s_Queued = BtEvtQue(s_RxTicket, s_pBtHciCtlr, ReceivePending);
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

static void ReceivePending(uint32_t Ticket, void *pCtx)
{
	if (Ticket != s_RxTicket || pCtx != s_pBtHciCtlr)
	{
		return;
	}
	BtHciCtlrProcess((BtHciCtlrDev_t *)pCtx);
	s_Queued = false;
	QueueReceive();
}

void BtHciCtlrCheckStatus(void)
{
	Esp32BtControllerCheckStatus();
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

int Esp32BtHciReceive(bool bEvent, uint8_t *pData, size_t Len)
{
	BtHciCtlrDev_t *dev = s_pBtHciCtlr;
	uint16_t opcode;

	if (!dev || !pData)
	{
		return -1;
	}
	if (bEvent)
	{
		if (Len < 2 || Len != (size_t)pData[1] + 2U)
		{
			return -1;
		}
		if (pData[0] == BT_HCI_EVT_COMMAND_COMPLETE || pData[0] == BT_HCI_EVT_COMMAND_STATUS)
		{
			if (Len < (pData[0] == BT_HCI_EVT_COMMAND_COMPLETE ? 5U : 6U))
			{
				return -1;
			}
			if (pData[0] == BT_HCI_EVT_COMMAND_COMPLETE && Len >= 6)
			{
				opcode = pData[3] | (pData[4] << 8);
				if (opcode == BT_HCI_CMD_BASEBAND_RESET)
				{
					s_ResetStatus = pData[5];
					s_ResetDone = true;
				}
			}
			dev->RxHandler(dev, true, pData);
			return 0;
		}
	}
	else if (Len < 4 || Len != 4U + pData[2] + (pData[3] << 8))
	{
		return -1;
	}
	return Receive(dev, bEvent, pData, Len);
}

static size_t SendAcl(BtHciCtlrDev_t * const pDev, void * const pData, size_t Len)
{
	const uint8_t *data = (const uint8_t *)pData;

	if (!pDev || pDev != s_pBtHciCtlr || !data || Len < 4 || Len > BT_HCI_CTLR_MTU_MAX ||
		Len != 4U + data[2] + (data[3] << 8))
	{
		return 0;
	}
	return Esp32BtControllerSend(false, data, Len);
}

static size_t SendCommand(BtHciCtlrDev_t * const pDev, void * const pData, size_t Len)
{
	if (!pDev || pDev != s_pBtHciCtlr || !pData || Len < BTHCICTLR_CMD_HDR_LEN ||
		Len > BTHCICTLR_CMD_HDR_LEN + BTHCICTLR_CMD_PARAM_MAX ||
		Len - BTHCICTLR_CMD_HDR_LEN != ((uint8_t *)pData)[2])
	{
		return 0;
	}
	return Esp32BtControllerSend(true, (const uint8_t *)pData, Len);
}

// Synchronous HCI commands also work before the application event loop.
// Radio work after startup is queued by the chip implementation.
static void CommandWait(const volatile bool *pDone)
{
	unsigned i;

	for (i = 0; !*pDone && i < 10000; i++)
	{
		Esp32BtControllerProcess();
		if (!*pDone)
		{
			usDelay(100);
		}
	}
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
	if (BtHciCtlrSendCommand(s_pBtHciCtlr, OpCode, pParam, ParamLen))
	{
		CommandWait(&pDev->CmdDone);
		if (pDev->CmdDone)
		{
			status = pDev->CmdStatus;
		}
	}
	if (!pDev->CmdDone)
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

static void ControllerPowerOff(DevIntrf_t * const pIntrf)
{
	BtHciCtlrDev_t *dev = (BtHciCtlrDev_t *)pIntrf->pDevData;
	uintptr_t state = DisableInterrupt();
	bool stop = dev && dev == s_pBtHciCtlr;

	if (stop)
	{
		s_pBtHciCtlr = nullptr;
		s_RxTicket++;
		s_Queued = false;
		s_RxRetry = false;
		DetachController(dev);
	}
	EnableInterrupt(state);
	if (stop)
	{
		Esp32BtControllerStop();
	}
}

bool BtHciCtlrStart(BtHciCtlrDev_t * const pDev, const BtHciCtlrCfg_t *pCfg)
{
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
	if ((pCfg->Role & BT_GAP_ROLE_PERIPHERAL) && (!s_Peripheral || !s_Link || !pCfg->CentralDevMax))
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

	if (!BtHciCtlrRxFifoInit(pDev))
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_MEM_POOL, pDev->PacketSize);
		return false;
	}
	status = Esp32BtControllerStart(pDev, pCfg);
	if (status)
	{
		// The chip implementation releases resources acquired by a failed start.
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

	// RxHandler delivers the initial command credit from HCI Reset.
	s_ResetStatus = BT_HCI_ERR_HARDWARE_FAILURE;
	s_ResetDone = false;
	if (BtHciCtlrSendCommand(pDev, BT_HCI_CMD_BASEBAND_RESET, nullptr, 0))
	{
		CommandWait(&s_ResetDone);
	}
	if (!s_ResetDone || s_ResetStatus)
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
