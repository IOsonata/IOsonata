/**-------------------------------------------------------------------------
@file	wifi_frame_nrf71.cpp

@brief	nRF71 Wi-Fi Ethernet frames and EAPOL transfers.

@author	Hoang Nguyen Hoan
@date	Jan. 2, 2027

@license

MIT License

Copyright (c) 2027, I-SYST inc., all rights reserved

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
#if __has_include(<common/fw_if/nrf71_wifi_ctrl.h>)

#include <string.h>
#include "cfifo.h"
#include "wifi_nrf71.h"
#include <common/fw_if/nrf71_wifi_ctrl.h>

#define WIFI_ETH_HEADER			14U
#define WIFI_EAPOL				0x888EU
#define WIFI_TX_HEADROOM		64U
#define WIFI_TX_DATA_MASK		(((1UL << WIFI_TX_COUNT) - 1U) & ~1UL)

typedef struct {
	uint16_t Len;
	uint8_t Data[NET_INTRF_FRAME_SIZE];
} WifiFrame_t;

static_assert(WIFI_TX_HEADROOM >= TX_BUF_HEADROOM);
static_assert(WIFI_TX_HEADROOM + NET_INTRF_FRAME_SIZE <= WIFI_TX_SIZE);

static WifiDev_t *s_pDev;
static WifiWpaDev_t *s_pWpa;
static const uint8_t *s_pBssid;
static uint32_t s_Rate;
static uint32_t s_TxMask;
static uint8_t s_Eapol[WIFI_WPA_FRAME_SIZE];
static uint16_t s_EapolLen;
alignas(CFifo_t) static uint8_t s_RxMem[CFIFO_TOTAL_MEMSIZE(WIFI_RX_COUNT, sizeof(WifiFrame_t))];
static hCFifo_t s_Rx;

void nRF71WifiFrameNotify(DEVINTRF_EVT Event)
{
	DevIntrf_t *pDev = &s_pDev->DevIntrf;

	if (pDev->EvtCB)
	{
		pDev->EvtCB(pDev, Event, nullptr, 0);
	}
}

static bool Start(DevIntrf_t *pDev, uint32_t DevAddr)
{
	return s_pDev && pDev == &s_pDev->DevIntrf && NetIntrfLinkUp(s_pDev);
}

static void Stop(DevIntrf_t *pDev)
{
}

static uint32_t Rate(DevIntrf_t *pDev)
{
	return Start(pDev, 0) ? s_Rate : 0;
}

static uint32_t SetRate(DevIntrf_t *pDev, uint32_t Requested)
{
	return Rate(pDev);
}

// Descriptor zero is reserved for EAPOL. Firmware owns the frame until
// TX_BUFF_DONE, independently of its acknowledgement of the IPC command.
static bool Transmit(unsigned int Id, uint16_t Len)
{
	alignas(4) uint8_t cmd[sizeof(host_rpu_msg) + sizeof(nrf_wifi_tx_buff) + sizeof(nrf_wifi_tx_buff_info)] = {};
	host_rpu_msg *pMsg = (host_rpu_msg *)cmd;
	nrf_wifi_tx_buff *pTx = (nrf_wifi_tx_buff *)(cmd + sizeof(*pMsg));
	uint8_t *pFrame = g_nRF71WifiMem.Frame[Id] + WIFI_TX_HEADROOM;

	pMsg->hdr.len = sizeof(cmd);
	pMsg->type = NRF_WIFI_HOST_RPU_MSG_TYPE_DATA;
	pTx->umac_head.cmd = NRF_WIFI_CMD_TX_BUFF;
	pTx->umac_head.len = sizeof(cmd) - sizeof(*pMsg);
	pTx->tx_desc_num = Id;
	memcpy(pTx->mac_hdr_info.dest, pFrame, NET_INTRF_ADDR_SIZE);
	memcpy(pTx->mac_hdr_info.src, pFrame + NET_INTRF_ADDR_SIZE, NET_INTRF_ADDR_SIZE);
	pTx->mac_hdr_info.etype = (pFrame[12] << 8) | pFrame[13];
	pTx->mac_hdr_info.eosp = 1;
	pTx->num_tx_pkts = 1;
	pTx->tx_buff_info[0].pkt_length = Len;
	pTx->tx_buff_info[0].ddr_ptr = (uint32_t)pFrame;
	if (!nRF71WifiIpcSend(cmd, sizeof(cmd)))
	{
		return false;
	}
	s_TxMask |= 1UL << Id;
	if ((s_TxMask & WIFI_TX_DATA_MASK) == WIFI_TX_DATA_MASK)
	{
		atomic_store(&s_pDev->DevIntrf.bTxReady, false);
	}
	return true;
}

bool nRF71WifiFrameTx(WifiWpaDev_t *pWpa, const uint8_t *pData, size_t Len)
{
	uint8_t *pFrame = g_nRF71WifiMem.Frame[0] + WIFI_TX_HEADROOM;

	if (pWpa != s_pWpa || !pData || !Len || Len > sizeof(s_Eapol) || (s_TxMask & 1U))
	{
		return false;
	}
	memcpy(pFrame, s_pBssid, NET_INTRF_ADDR_SIZE);
	memcpy(pFrame + NET_INTRF_ADDR_SIZE, s_pDev->MacAddr, NET_INTRF_ADDR_SIZE);
	pFrame[12] = WIFI_EAPOL >> 8;
	pFrame[13] = WIFI_EAPOL & 0xFF;
	memcpy(pFrame + WIFI_ETH_HEADER, pData, Len);
	if (!Transmit(0, Len + WIFI_ETH_HEADER))
	{
		return false;
	}
	memcpy(s_Eapol, pData, Len);
	s_EapolLen = Len;

	return true;
}

bool nRF71WifiFrameDone(const uint8_t *pData, uint32_t Len)
{
	const nrf_wifi_tx_buff_done *pDone = (const nrf_wifi_tx_buff_done *)pData;
	unsigned int id;
	bool ack;

	if (Len < sizeof(*pDone) + 1 || pDone->num_tx_status_code != 1)
	{
		return false;
	}
	id = pDone->tx_desc_num;
	if (id >= WIFI_TX_COUNT || !(s_TxMask & (1UL << id)))
	{
		return false;
	}
	s_TxMask &= ~(1UL << id);
	ack = pDone->tx_status_code[0] == NRF_WIFI_TX_STATUS_SUCCESS;
	if (ack && pDone->tx_rate_kbps && pDone->tx_rate_kbps <= UINT32_MAX / 1000U)
	{
		s_Rate = pDone->tx_rate_kbps * 1000U;
	}
	if (id == 0 && s_EapolLen)
	{
		WifiWpaTxDone(s_pWpa, s_Eapol, s_EapolLen, ack);
		CryptoSecureWipe(s_Eapol, sizeof(s_Eapol));
		s_EapolLen = 0;
		nRF71WifiWpaStatus();
	}
	if (id)
	{
		atomic_store(&s_pDev->DevIntrf.bTxReady, true);
		if (!(s_TxMask & WIFI_TX_DATA_MASK))
		{
			nRF71WifiFrameNotify(DEVINTRF_EVT_TX_FIFO_EMPTY);
		}
		if (CFifoPeek(s_Rx))
		{
			nRF71WifiFrameNotify(DEVINTRF_EVT_RX_DATA);
		}
	}
	return true;
}

static int Tx(DevIntrf_t *pDev, const uint8_t *pData, int Len)
{
	unsigned int i;

	if (!Start(pDev, 0) || !pData || Len < (int)WIFI_ETH_HEADER || Len > NET_INTRF_FRAME_SIZE ||
		memcmp(pData + NET_INTRF_ADDR_SIZE, s_pDev->MacAddr, NET_INTRF_ADDR_SIZE) ||
		((pData[12] << 8) | pData[13]) == WIFI_EAPOL)
	{
		return 0;
	}
	for (i = 1; i < WIFI_TX_COUNT; i++)
	{
		if (!(s_TxMask & (1UL << i)))
		{
			memcpy(g_nRF71WifiMem.Frame[i] + WIFI_TX_HEADROOM, pData, Len);
			return Transmit(i, Len) ? Len : 0;
		}
	}
	return 0;
}

static int Rx(DevIntrf_t *pDev, uint8_t *pData, int Len)
{
	WifiFrame_t *pFrame;
	int count = 0;

	if (!Start(pDev, 0))
	{
		return 0;
	}
	if (!CFifoPeek(s_Rx) || !atomic_load(&pDev->bTxReady))
	{
		nRF71WifiIpcService();
	}
	if (!Start(pDev, 0) || !atomic_load(&pDev->bTxReady))
	{
		return 0;
	}
	pFrame = (WifiFrame_t *)CFifoPeek(s_Rx);
	if (pFrame)
	{
		if (pData && Len >= pFrame->Len)
		{
			count = pFrame->Len;
			memcpy(pData, pFrame->Data, count);
		}
		CFifoRelease(s_Rx, 1);
	}
	return count;
}

// Firmware supplies MPDUs and individual A-MSDU subframes. Copy each
// Ethernet frame before returning its receive descriptor to the radio.
void nRF71WifiFrameRx(uint32_t Id, uint32_t Len, uint8_t Type, uint8_t HeaderLen)
{
	const uint8_t *pData = g_nRF71WifiMem.Packet[Id];
	const uint8_t *pDest;
	const uint8_t *pSrc;
	uint16_t protocol;
	uint16_t size;
	WifiFrame_t *pFrame;

	if (!s_pDev || !s_pDev->DevIntrf.EnCnt || s_pWpa->State == WIFI_WPA_STATE_IDLE)
	{
		return;
	}
	if (Type != PKT_TYPE_MSDU)
	{
		if (HeaderLen < 24 || HeaderLen > Len || (pData[0] & 0x0C) != 8 ||
			(pData[1] & 3U) != 2 || memcmp(pData + 10, s_pBssid, NET_INTRF_ADDR_SIZE))
		{
			return;
		}
		pDest = pData + 4;
		pSrc = pData + 16;
		pData += HeaderLen;
		Len -= HeaderLen;
	}
	if (Type == PKT_TYPE_MSDU || Type == PKT_TYPE_MSDU_WITH_MAC)
	{
		if (Len < WIFI_ETH_HEADER)
		{
			return;
		}
		pDest = pData;
		pSrc = pData + NET_INTRF_ADDR_SIZE;
		size = (pData[12] << 8) | pData[13];
		if (size > Len - WIFI_ETH_HEADER)
		{
			return;
		}
		pData += WIFI_ETH_HEADER;
		Len = size;
	}
	else if (Type != PKT_TYPE_MPDU)
	{
		return;
	}
	if (Len < 8 || Len > NET_INTRF_FRAME_SIZE - 6 ||
		(!(pDest[0] & 1) && memcmp(pDest, s_pDev->MacAddr, NET_INTRF_ADDR_SIZE)) ||
		(pSrc[0] & 1) || memcmp(pData, "\xAA\xAA\x03\x00\x00\x00", 6))
	{
		return;
	}

	protocol = (pData[6] << 8) | pData[7];
	if (protocol == WIFI_EAPOL)
	{
		if (!memcmp(pSrc, s_pBssid, NET_INTRF_ADDR_SIZE) && !(pDest[0] & 1))
		{
			WifiWpaRx(s_pWpa, pData + 8, Len - 8);
			nRF71WifiWpaStatus();
		}
		return;
	}
	if (protocol < 0x600 || !NetIntrfLinkUp(s_pDev))
	{
		return;
	}
	pFrame = (WifiFrame_t *)CFifoResv(s_Rx);
	if (pFrame)
	{
		pFrame->Len = Len + 6;
		memcpy(pFrame->Data, pDest, NET_INTRF_ADDR_SIZE);
		memcpy(pFrame->Data + NET_INTRF_ADDR_SIZE, pSrc, NET_INTRF_ADDR_SIZE);
		memcpy(pFrame->Data + 12, pData + 6, Len - 6);
		CFifoPut(s_Rx);
		nRF71WifiFrameNotify(DEVINTRF_EVT_RX_DATA);
	}
}

bool nRF71WifiFrameInit(WifiDev_t *pDev, WifiWpaDev_t *pWpa, const uint8_t *pBssid)
{
	DevIntrf_t *p = &pDev->DevIntrf;

	s_Rx = CFifoInit(s_RxMem, sizeof(s_RxMem), sizeof(WifiFrame_t), true);
	if (!s_Rx)
	{
		return false;
	}
	s_pDev = pDev;
	s_pWpa = pWpa;
	s_pBssid = pBssid;
	s_TxMask = 0;
	s_Rate = 0;
	p->StartRx = Start;
	p->RxData = Rx;
	p->StopRx = Stop;
	p->StartTx = Start;
	p->TxData = Tx;
	p->TxSrData = Tx;
	p->StopTx = Stop;
	p->GetRate = Rate;
	p->SetRate = SetRate;
	atomic_store(&p->bTxReady, true);

	return true;
}

void nRF71WifiFrameStop(void)
{
	s_EapolLen = 0;
	CryptoSecureWipe(s_Eapol, sizeof(s_Eapol));
	if (s_Rx)
	{
		CFifoFlush(s_Rx);
	}
}

#endif
