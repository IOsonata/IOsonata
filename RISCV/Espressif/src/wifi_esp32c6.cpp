/**-------------------------------------------------------------------------
@file	wifi_esp32c6.cpp

@brief	ESP32-C6 Wi-Fi station frame transfers.

@author	Hoang Nguyen Hoan
@date	Dec. 16, 2026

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
#include "cfifo.h"
#include "wifi_esp32c6.h"
#include "wifi_sta_esp32c6.h"
#include "phy_esp32.h"

// Frames waiting for IP. One receive batch of the MAC can bring 8 frames, one
// per receive buffer, as an A-MPDU does; a block ack window can add the
// frames it kept.
#define WIFI_RX_COUNT 8
#define WIFI_HEADER_SIZE 14
// Longest wait of a frame from IP for room in the transmit queue: about the
// longest exchange that frees a block, an A-MPDU of up to about 4 ms
// (WifiMacAmpduLimit) after RTS/CTS at a DSSS rate, then its block ack
#define WIFI_TX_WAIT_US 5000U

typedef struct {
	uint16_t Len;
	uint8_t Data[NET_INTRF_FRAME_SIZE];
} WifiFrame_t;

alignas(CFifo_t) static uint8_t s_RxMem[CFIFO_TOTAL_MEMSIZE(WIFI_RX_COUNT, sizeof(WifiFrame_t))];
static hCFifo_t s_Rx;
static NetIntrfDev_t *s_pSta;
static atomic_bool s_TxReady{true};		// Transmitter when no device is attached
// The frame at the head of s_Rx waits for room for its reply in the transmit
// queue. Read in the MAC interrupt (Esp32WifiTxFreed).
static atomic_bool s_RxHeld{false};
static bool s_Associated;
static bool s_Enabled;

static bool WifiLinkUp(NetIntrfDev_t *pDev)
{
	return pDev && pDev == s_pSta && s_Enabled && s_Associated;
}

static void WifiNotify(DEVINTRF_EVT Evt)
{
	DevIntrf_t *dev = &s_pSta->DevIntrf;

	if (dev->EvtCB)
	{
		dev->EvtCB(dev, Evt, nullptr, 0);
	}
}

static void WifiState(bool bEnabled, bool bAssociated)
{
	bool up = WifiLinkUp(s_pSta);

	s_Enabled = bEnabled;
	s_Associated = bAssociated;
	if (up != WifiLinkUp(s_pSta))
	{
		if (up)
		{
			CFifoFlush(s_Rx);
			atomic_store_explicit(&s_RxHeld, false, memory_order_relaxed);
		}
		WifiNotify(DEVINTRF_EVT_STATECHG);
	}
}

void Esp32WifiLink(NetIntrfDev_t *pDev, bool bAssociated)
{
	if (pDev && pDev == s_pSta)
	{
		WifiState(s_Enabled, bAssociated);
	}
}

static void *WifiHandle(DevIntrf_t *pDev)
{
	return s_pSta && pDev == &s_pSta->DevIntrf ? s_pSta : nullptr;
}

static void WifiDisable(DevIntrf_t *pDev)
{
	if (WifiHandle(pDev))
	{
		WifiState(false, s_Associated);
	}
}

static void WifiEnable(DevIntrf_t *pDev)
{
	if (WifiHandle(pDev))
	{
		WifiState(true, s_Associated);
	}
}

static void WifiReset(DevIntrf_t *pDev)
{
	if (WifiHandle(pDev))
	{
		CFifoFlush(s_Rx);
		atomic_store_explicit(&s_RxHeld, false, memory_order_relaxed);
	}
}

static void WifiPowerOff(DevIntrf_t *pDev)
{
	if (WifiHandle(pDev))
	{
		Esp32WifiDetach(s_pSta);
	}
}

// Data rate of the station while the link is up, as Ethernet gives its
// negotiated rate
static uint32_t WifiRate(DevIntrf_t *pDev)
{
	return WifiHandle(pDev) && WifiLinkUp(s_pSta) ? Esp32WifiFrameRate() : 0;
}

static uint32_t WifiSetRate(DevIntrf_t *pDev, uint32_t)
{
	return WifiRate(pDev);
}

static bool WifiStart(DevIntrf_t *pDev, uint32_t)
{
	return WifiHandle(pDev) && WifiLinkUp(s_pSta);
}

static void WifiStop(DevIntrf_t *)
{
}

static int WifiTx(DevIntrf_t *pDev, const uint8_t *pData, int Len)
{
	bool accepted;

	if (!WifiStart(pDev, 0) || !pData || Len < WIFI_HEADER_SIZE || Len > NET_INTRF_FRAME_SIZE)
	{
		return 0;
	}

	// The transmit queue drains from the completion in the MAC interrupt, as
	// the UART and USB transmit FIFOs do. A full queue gets a block back at
	// the end of the exchange in the MAC: the frame waits for it, up to
	// WIFI_TX_WAIT_US, and is refused after that.
	(void)Esp32WifiFrameTxWait(WIFI_TX_WAIT_US);
	// The copying transmit entry point releases the caller's data on return.
	accepted = Esp32WifiFrameSend(pData, Len, false) == 0;
	return accepted ? Len : 0;
}

static int WifiRx(DevIntrf_t *pDev, uint8_t *pData, int Len)
{
	WifiFrame_t *frame;
	int count = 0;

	if (!WifiStart(pDev, 0))
	{
		return 0;
	}
	frame = (WifiFrame_t *)CFifoPeek(s_Rx);
	if (!frame || !Esp32WifiFrameTxRoom())
	{
		// DNS/TCP waits service IP on this same foreground owner. Advance
		// pending radio work when the FIFO is empty so RX replies can arrive,
		// or when the transmit queue is full so frames that wait for the
		// foreground (EAPOL result, keys) can leave it.
		// This existing processor is bounded and guards nested dispatch;
		// it never drains the shared application event queue.
		Esp32WifiProcess();
		if (!WifiStart(pDev, 0))
		{
			return 0;
		}
		frame = (WifiFrame_t *)CFifoPeek(s_Rx);
	}
	if (!frame)
	{
		return 0;
	}
	// The reply IP may send for the frame needs room in the transmit queue:
	// without it the frame stays here until the MAC interrupt frees a block
	// and reports it again (Esp32WifiTxFreed). Set before the room is read,
	// with an exchange that the reading cannot move ahead of: a block freed
	// after that reading finds it set.
	(void)atomic_exchange_explicit(&s_RxHeld, true, memory_order_seq_cst);
	if (!Esp32WifiFrameTxRoom())
	{
		return 0;
	}
	atomic_store_explicit(&s_RxHeld, false, memory_order_relaxed);
	if (pData && Len >= frame->Len)
	{
		count = frame->Len;
		memcpy(pData, frame->Data, count);
	}
	CFifoRelease(s_Rx, 1);

	return count;
}

// Single foreground producer. The station owns and authenticates the frame.
// The Ethernet frame is put together in the FIFO slot.
void Esp32WifiReceive(const uint8_t *pDa, const uint8_t *pSa, const uint8_t *pData, uint16_t Len)
{
	WifiFrame_t *frame = nullptr;

	if (WifiLinkUp(s_pSta) && pDa && pSa && pData && Len >= WIFI_HEADER_SIZE - 12 &&
		Len <= NET_INTRF_FRAME_SIZE - 12)
	{
		frame = (WifiFrame_t *)CFifoResv(s_Rx);
		if (frame)
		{
			frame->Len = Len + 12;
			memcpy(frame->Data, pDa, 6);
			memcpy(frame->Data + 6, pSa, 6);
			memcpy(frame->Data + 12, pData, Len);
			CFifoPut(s_Rx);
		}
	}
	if (frame)
	{
		WifiNotify(DEVINTRF_EVT_RX_DATA);
	}

}

static atomic_bool *WifiTxReady(void)
{
	return s_pSta ? &s_pSta->DevIntrf.bTxReady : &s_TxReady;
}

bool Esp32WifiTxTake(void)
{
	return atomic_exchange_explicit(WifiTxReady(), false, memory_order_acquire);
}

void Esp32WifiTxIdle(bool bEmpty)
{
	atomic_store_explicit(WifiTxReady(), true, memory_order_release);
	if (bEmpty && s_pSta)
	{
		WifiNotify(DEVINTRF_EVT_TX_FIFO_EMPTY);
	}
}

void Esp32WifiTxFreed(void)
{
	// IP takes the kept frame at its next pass (WifiRx)
	if (s_pSta && atomic_load_explicit(&s_RxHeld, memory_order_relaxed) && Esp32WifiFrameTxRoom())
	{
		WifiNotify(DEVINTRF_EVT_RX_DATA);
	}
}

bool Esp32WifiAttach(NetIntrfDev_t *pDev, DevIntrfEvtHandler_t EvtCB)
{
	uint8_t mac[NET_INTRF_ADDR_SIZE];
	DevIntrf_t *dev;

	if (!pDev || s_pSta || pDev->DevIntrf.pDevData)
	{
		return false;
	}
	s_Rx = CFifoInit(s_RxMem, sizeof(s_RxMem), sizeof(WifiFrame_t), true);
	if (!s_Rx)
	{
		return false;
	}
	Esp32PhyMac(mac);
	memcpy(pDev->MacAddr, mac, sizeof(mac));
	pDev->LinkUp = WifiLinkUp;
	pDev->PollLink = nullptr;
	dev = &pDev->DevIntrf;
	dev->Type = DEVINTRF_TYPE_WIFI;
	dev->pDevData = pDev;
	dev->EvtCB = EvtCB;
	dev->GetHandle = WifiHandle;
	dev->Enable = WifiEnable;
	dev->Disable = WifiDisable;
	dev->GetRate = WifiRate;
	dev->SetRate = WifiSetRate;
	dev->StartRx = WifiStart;
	dev->RxData = WifiRx;
	dev->StopRx = WifiStop;
	dev->StartTx = WifiStart;
	dev->TxData = WifiTx;
	dev->TxSrData = WifiTx;
	dev->StopTx = WifiStop;
	dev->Reset = WifiReset;
	dev->PowerOff = WifiPowerOff;
	dev->MaxRetry = 0;
	dev->EnCnt = 1;
	dev->bTxReady = true;
	dev->bNoStop = false;
	dev->bDma = false;
	dev->bIntEn = true;
	atomic_flag_clear(&dev->bBusy);
	s_Associated = false;
	s_Enabled = true;
	s_pSta = pDev;

	return true;
}

bool Esp32WifiDetach(NetIntrfDev_t *pDev)
{
	if (!pDev || pDev != s_pSta)
	{
		return false;
	}
	s_pSta = nullptr;
	pDev->DevIntrf.EvtCB = nullptr;
	pDev->DevIntrf.pDevData = nullptr;
	pDev->DevIntrf.EnCnt = 0;
	CFifoFlush(s_Rx);

	return true;
}
