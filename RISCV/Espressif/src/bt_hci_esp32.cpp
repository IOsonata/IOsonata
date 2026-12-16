/**-------------------------------------------------------------------------
@file	bt_hci_esp32.cpp

@brief	ESP32-C3 VHCI packet transfer over the IOsonata H4 interface.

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
#include <string.h>
#include "bluetooth/bt_hci_ctlr.h"
#include "bluetooth/bt_hci_h4_ctlr.h"
#include "coredev/interrupt.h"
#include "esp32_bt_hci.h"
#include "bt_esp32c3_private.h"

typedef struct {
	uint16_t Len;
	uint8_t Data[1 + BT_HCI_H4_PKT_MAXLEN];
} Esp32BtRxPkt_t;

static BtHciH4Dev_t s_H4;
static DevIntrf_t s_Intrf;
static hCFifo_t s_Rx;
alignas(CFifo_t) static uint8_t s_RxMem[CFIFO_TOTAL_MEMSIZE(BT_HCI_H4_CTLR_PKT_COUNT, sizeof(Esp32BtRxPkt_t))];

bool BtHciCtlrInUse(void)
{
	return s_Rx != nullptr;
}

int Esp32BtHciReceive(uint8_t Type, const uint8_t *pData, uint16_t Len)
{
	Esp32BtRxPkt_t *pkt;
	uintptr_t state;

	if (!s_Rx || !pData || (Type != BT_HCI_H4_PKT_EVT && Type != BT_HCI_H4_PKT_ACL) ||
		!BtHciH4PktCheck(Type, pData, Len, BT_HCI_H4_PKT_MAXLEN))
	{
		return -1;
	}

	// The controller can deliver events and ACL from separate callbacks.
	state = DisableInterrupt();
	pkt = (Esp32BtRxPkt_t *)CFifoResv(s_Rx);
	if (pkt != nullptr)
	{
		pkt->Len = Len + 1;
		pkt->Data[0] = Type;
		memcpy(pkt->Data + 1, pData, Len);
		CFifoPut(s_Rx);
	}
	EnableInterrupt(state);

	if (pkt == nullptr)
	{
		return -1;
	}
	BtHciH4RxNotify(&s_H4);
	return 0;
}

static bool Esp32BtStart(DevIntrf_t *, uint32_t)
{
	return true;
}

static void Esp32BtStop(DevIntrf_t *)
{
}

static int Esp32BtRead(DevIntrf_t *, uint8_t *pBuff, int BuffLen)
{
	const Esp32BtRxPkt_t *pkt;
	int len;

	// Also services synchronous HCI commands before AppRun starts.
	Esp32C3ControllerProcess();
	pkt = (const Esp32BtRxPkt_t *)CFifoPeek(s_Rx);

	if (pkt == nullptr || BuffLen < pkt->Len)
	{
		return 0;
	}

	len = pkt->Len;
	memcpy(pBuff, pkt->Data, len);
	CFifoGet(s_Rx);
	return len;
}

static int Esp32BtWrite(DevIntrf_t *, const uint8_t *pBuff, int Len)
{
	if (Len < 2 || (pBuff[0] != BT_HCI_H4_PKT_CMD && pBuff[0] != BT_HCI_H4_PKT_ACL) ||
		!BtHciH4PktCheck(pBuff[0], pBuff + 1, Len - 1, BT_HCI_H4_PKT_MAXLEN))
	{
		return 0;
	}

	return Esp32BtHciSend(pBuff, (uint16_t)Len) ? Len : 0;
}

static int Esp32BtTxRoom(BtHciH4Dev_t *)
{
	return Esp32BtHciTxReady() ? BT_HCI_H4_TXROOM_MIN : 0;
}

static void Esp32BtRx(BtHciH4Dev_t *, uint8_t Type, uint8_t *pPkt, uint16_t Len)
{
	BtHciH4CtlrRx(Type, pPkt, Len);
}

static void Esp32BtCmdRsp(BtHciH4Dev_t *, uint8_t Type, uint8_t *pPkt, uint16_t Len)
{
	BtHciH4CtlrCmdRsp(Type, pPkt, Len);
}

static void Esp32BtRxReady(BtHciH4Dev_t *)
{
	BtHciH4CtlrRxReady();
}

BtHciH4Dev_t *BtHciCtlrH4Open(uint8_t *pPktMem, uint32_t PktMemSize)
{
	BtHciH4Cfg_t cfg = {};

	if (BtHciCtlrInUse())
	{
		return nullptr;
	}

	BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_NONE, 0);
	cfg.pPhyIntrf = &s_Intrf;
	cfg.pPktMem = pPktMem;
	cfg.PktMemSize = PktMemSize;
	cfg.RxHandler = Esp32BtRx;
	cfg.CmdRspHandler = Esp32BtCmdRsp;
	cfg.RxReady = Esp32BtRxReady;
	cfg.TxRoom = Esp32BtTxRoom;
	cfg.bPktPhy = true;

	if (!BtHciH4Init(&s_H4, &cfg))
	{
		return nullptr;
	}

	s_Intrf.Type = DEVINTRF_TYPE_BT;
	s_Intrf.StartRx = Esp32BtStart;
	s_Intrf.StopRx = Esp32BtStop;
	s_Intrf.RxData = Esp32BtRead;
	s_Intrf.StartTx = Esp32BtStart;
	s_Intrf.StopTx = Esp32BtStop;
	s_Intrf.TxData = Esp32BtWrite;
	s_Intrf.EnCnt = 1;
	atomic_flag_clear(&s_Intrf.bBusy);

	s_Rx = CFifoInit(s_RxMem, sizeof(s_RxMem), sizeof(Esp32BtRxPkt_t), true);
	if (s_Rx == nullptr || !Esp32BtHciRegister())
	{
		s_Rx = nullptr;
		return nullptr;
	}
	return &s_H4;
}

void BtHciCtlrH4Close(BtHciH4Dev_t *pLink)
{
	if (pLink == &s_H4 && s_Rx)
	{
		s_Rx = nullptr;
		Esp32C3ControllerStop();
	}
}
