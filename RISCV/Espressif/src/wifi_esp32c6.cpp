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
#include "syslog.h"
#include "cfifo.h"
#include "wifi_esp32c6.h"
#include "wifi_sta_esp32c6.h"
#include "phy_esp32.h"

#define WIFI_RX_COUNT 4
#define WIFI_HEADER_SIZE 14

typedef struct {
	uint16_t Len;
	uint8_t Data[NET_INTRF_FRAME_SIZE];
} WifiFrame_t;

alignas(CFifo_t) static uint8_t s_RxMem[CFIFO_TOTAL_MEMSIZE(WIFI_RX_COUNT, sizeof(WifiFrame_t))];
static hCFifo_t s_Rx;
static NetIntrfDev_t *s_pSta;
static bool s_Associated;
static bool s_Enabled;
static uint32_t s_RxQueued;
static uint32_t s_RxDelivered;
static uint32_t s_RxDropped;
static uint32_t s_DhcpTx;
static uint32_t s_DhcpRx;

static unsigned ReadBe16(const uint8_t *pData)
{
	return ((unsigned)pData[0] << 8) | pData[1];
}

// Observe only complete IPv4/UDP DHCP messages. Never log packet contents,
// credentials or keys, and never change packet admission based on this trace.
static unsigned DhcpType(const uint8_t *pData, size_t Length)
{
	const uint8_t *ip;
	const uint8_t *udp;
	const uint8_t *bootp;
	size_t header;
	size_t total;
	size_t size;
	size_t pos;
	unsigned option;
	unsigned count;
	static const uint8_t cookie[] = {99, 130, 83, 99};

	if (Length < 34 || pData[12] != 8 || pData[13] != 0)
	{
		return 0;
	}
	ip = pData + 14;
	header = (ip[0] & 15U) * 4U;
	total = ReadBe16(ip + 2);
	if ((ip[0] >> 4) != 4 || header < 20 || total > Length - 14 ||
		total < header + 248 || ip[9] != 17 || (ReadBe16(ip + 6) & 0x3FFF))
	{
		return 0;
	}
	udp = ip + header;
	size = ReadBe16(udp + 4);
	if (size < 248 || size > total - header ||
		!((ReadBe16(udp) == 68 && ReadBe16(udp + 2) == 67) ||
		(ReadBe16(udp) == 67 && ReadBe16(udp + 2) == 68)))
	{
		return 0;
	}
	bootp = udp + 8;
	size -= 8;
	if (memcmp(bootp + 236, cookie, sizeof(cookie)))
	{
		return 0;
	}
	pos = 240;
	while (pos < size)
	{
		option = bootp[pos++];
		if (option == 255 || (option && pos == size))
		{
			break;
		}
		if (!option)
		{
			continue;
		}
		count = bootp[pos++];
		if (count > size - pos)
		{
			break;
		}
		if (option == 53 && count == 1)
		{
			return bootp[pos];
		}
		pos += count;
	}
	return 0;
}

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
		}
		else
		{
			s_RxQueued = 0;
			s_RxDelivered = 0;
			s_RxDropped = 0;
			s_DhcpTx = 0;
			s_DhcpRx = 0;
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
	}
}

static void WifiPowerOff(DevIntrf_t *pDev)
{
	if (WifiHandle(pDev))
	{
		Esp32WifiDetach(s_pSta);
	}
}

static uint32_t WifiRate(DevIntrf_t *)
{
	return 0;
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
	unsigned dhcp;
	bool accepted;

	if (!WifiStart(pDev, 0) || !pData || Len < WIFI_HEADER_SIZE || Len > NET_INTRF_FRAME_SIZE)
	{
		return 0;
	}

	// The copying transmit entry point releases the caller's data on return.
	accepted = Esp32WifiFrameSend(pData, Len, false) == 0;
	dhcp = DhcpType(pData, Len);
	if (dhcp && ++s_DhcpTx <= 8)
	{
		SysLogPrintf(SysLogGet(), "Wi-Fi DHCP TX type=%u bytes=%d accepted=%u\r\n",
			dhcp, Len, accepted);
	}
	return accepted ? Len : 0;
}

static int WifiRx(DevIntrf_t *pDev, uint8_t *pData, int Len)
{
	WifiFrame_t *frame;
	int count = 0;
	unsigned dhcp;

	if (!WifiStart(pDev, 0))
	{
		return 0;
	}
	frame = (WifiFrame_t *)CFifoPeek(s_Rx);
	if (!frame)
	{
		// DNS/TCP waits service IP on this same foreground owner. Advance
		// pending radio work when the FIFO is empty so RX replies can arrive.
		// This existing processor is bounded and guards nested dispatch;
		// it never drains the shared application event queue.
		Esp32WifiProcess();
		if (!WifiStart(pDev, 0))
		{
			return 0;
		}
		frame = (WifiFrame_t *)CFifoPeek(s_Rx);
	}
	if (frame)
	{
		if (pData && Len >= frame->Len)
		{
			count = frame->Len;
			memcpy(pData, frame->Data, count);
			s_RxDelivered++;
			dhcp = DhcpType(pData, count);
			if (dhcp && ++s_DhcpRx <= 8)
			{
				SysLogPrintf(SysLogGet(), "Wi-Fi DHCP RX type=%u bytes=%d delivered to IP\r\n",
					dhcp, count);
			}
		}
		else
		{
			s_RxDropped++;
		}
		CFifoRelease(s_Rx, 1);
	}

	return count;
}

// Single foreground producer. The station owns and authenticates the frame.
void Esp32WifiReceive(const uint8_t *pData, uint16_t Len)
{
	WifiFrame_t *frame = nullptr;

	if (WifiLinkUp(s_pSta) && pData && Len >= WIFI_HEADER_SIZE && Len <= NET_INTRF_FRAME_SIZE)
	{
		frame = (WifiFrame_t *)CFifoResv(s_Rx);
		if (frame)
		{
			frame->Len = Len;
			memcpy(frame->Data, pData, Len);
			CFifoPut(s_Rx);
			s_RxQueued++;
		}
		else
		{
			s_RxDropped++;
		}
	}
	if (frame)
	{
		WifiNotify(DEVINTRF_EVT_RX_DATA);
	}

}

void Esp32WifiReceiveReport(void)
{
	SysLogPrintf(SysLogGet(), "Wi-Fi Ethernet RX queued=%lu delivered=%lu dropped=%lu DHCP TX=%lu RX=%lu\r\n",
		(unsigned long)s_RxQueued, (unsigned long)s_RxDelivered,
		(unsigned long)s_RxDropped, (unsigned long)s_DhcpTx, (unsigned long)s_DhcpRx);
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
