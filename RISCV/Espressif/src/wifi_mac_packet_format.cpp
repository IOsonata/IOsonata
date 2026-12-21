/**-------------------------------------------------------------------------
@file	wifi_mac_packet_format.cpp

@brief	C6 packet bounds and 802.11 discovery frame format.

@author	Hoang Nguyen Hoan
@date	Dec. 20, 2026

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
#include "wifi_mac_packet_format.h"

static uint16_t Read16(const uint8_t *pData)
{
	return (uint16_t)pData[0] | ((uint16_t)pData[1] << 8);
}

bool WifiMacRxView(const uint8_t *pData, size_t Length, WifiMacRxView_t *pView,
	bool bCcmpEnabled)
{
	const uint8_t *frame;
	size_t csi;
	size_t offset;
	size_t frameLen;
	size_t header;

	if (pData == nullptr || pView == nullptr || Length < 92)
	{
		return false;
	}
	// C6 wdev_csi_len_align returns this ten-bit field directly. The
	// eight-byte frame trailer follows the 84-byte metadata and CSI.
	csi = pData[33] | ((size_t)(pData[34] & 3U) << 8);
	offset = 84 + csi;
	if (offset > Length - 8)
	{
		return false;
	}
	frameLen = Read16(pData + offset) & 0x3FFFU;
	// sig_len includes the on-air FCS, but C6 DMA omits those four bytes.
	// The captured 360/460/404-byte packets contain 268/368/309 frame bytes;
	// the last also has three alignment bytes which are not frame data.
	if (frameLen < 4)
	{
		return false;
	}
	frameLen -= 4;
	frame = pData + offset + 8;
	if (bCcmpEnabled && Length - offset - 8 >= 2 &&
		(pData[3] & 0x10U) && (frame[1] & 0x40U))
	{
		// Matched CCMP RX retains the IV but strips the eight-byte MIC.
		// sig_len still counts both MIC and FCS. C6 board captures have
		// sig_len=98/282 and DMA=180/364: 86/270 frame bytes plus padding.
		header = (frame[0] & 0x8CU) == 0x88U ? 26 : 24;
		if (frameLen < header + 16)
		{
			return false;
		}
		frameLen -= 8;
	}
	if (frameLen == 0 || frameLen > Length - offset - 8)
	{
		return false;
	}
	pView->pFrame = frame;
	pView->Length = frameLen;
	pView->Rssi = (int8_t)pData[0];
	pView->State = pData[offset + 4];
	pView->Match = pData[3] >> 4;
	pView->EndState = pData[8];
	pView->bCcmp = false;
	return true;
}

WifiMacFrameResult_t WifiMacAdvertisement(const uint8_t *pFrame, size_t Length,
	WifiMacAdvertisement_t *pInfo)
{
	size_t pos;
	size_t end;
	uint8_t id;
	uint8_t len;
	bool ssidSeen;
	bool channelSeen;

	if (pFrame == nullptr || pInfo == nullptr || Length < 2)
	{
		return WIFI_MAC_FRAME_BAD_BOUNDS;
	}
	if (pFrame[0] != 0x80 && pFrame[0] != 0x50)
	{
		return WIFI_MAC_FRAME_OTHER;
	}
	if (Length < 36 || (pFrame[1] & 0x47U) || (pFrame[22] & 15U))
	{
		return WIFI_MAC_FRAME_BAD_BOUNDS;
	}
	// MacRxProcess admits hardware RX state zero before invoking the bench.
	// No software CRC check is possible: the C6 does not deliver the FCS.
	end = Length;
	memset(pInfo, 0, sizeof(*pInfo));
	memcpy(pInfo->Receiver, pFrame + 4, 6);
	memcpy(pInfo->Bssid, pFrame + 16, 6);
	pInfo->bProbeResponse = pFrame[0] == 0x50;
	ssidSeen = false;
	channelSeen = false;
	pos = 36;
	while (pos < end)
	{
		if (end - pos < 2)
		{
			return WIFI_MAC_FRAME_BAD_IE;
		}
		id = pFrame[pos];
		len = pFrame[pos + 1];
		pos += 2;
		if (len > end - pos)
		{
			return WIFI_MAC_FRAME_BAD_IE;
		}
		if (id == 0)
		{
			if (ssidSeen || len > sizeof(pInfo->Ssid))
			{
				return WIFI_MAC_FRAME_BAD_IE;
			}
			ssidSeen = true;
			pInfo->SsidLength = len;
			memcpy(pInfo->Ssid, pFrame + pos, len);
		}
		if (id == 3)
		{
			if (channelSeen || len != 1 || pFrame[pos] < 1 || pFrame[pos] > 14)
			{
				return WIFI_MAC_FRAME_BAD_IE;
			}
			channelSeen = true;
			pInfo->Channel = pFrame[pos];
		}
		pos += len;
	}
	return ssidSeen ? WIFI_MAC_FRAME_VALID : WIFI_MAC_FRAME_BAD_IE;
}

size_t WifiMacProbeRequest(uint8_t *pFrame, size_t Capacity,
	const uint8_t *pMac, const uint8_t *pBssid, const uint8_t *pSsid,
	size_t SsidLength, uint16_t Sequence, bool bDirected)
{
	static const uint8_t rates[] = {1, 8, 0x82, 0x84, 0x8B, 0x96, 12, 18, 24, 36,
		50, 4, 48, 72, 96, 108};
	size_t length;

	length = 26 + SsidLength + sizeof(rates);
	if (pFrame == nullptr || pMac == nullptr || (bDirected && pBssid == nullptr) ||
		(SsidLength && pSsid == nullptr) || SsidLength > 32 || Capacity < length)
	{
		return 0;
	}
	memset(pFrame, 0, length);
	pFrame[0] = 0x40;
	if (bDirected)
	{
		// SIFS (10 us) plus a 1 Mbps ACK with long preamble (304 us).
		pFrame[2] = 314 & 255;
		pFrame[3] = 314 >> 8;
		memcpy(pFrame + 4, pBssid, 6);
		memcpy(pFrame + 16, pBssid, 6);
	}
	else
	{
		memset(pFrame + 4, 255, 6);
		memset(pFrame + 16, 255, 6);
	}
	memcpy(pFrame + 10, pMac, 6);
	pFrame[22] = (uint8_t)(Sequence << 4);
	pFrame[23] = (uint8_t)(Sequence >> 4);
	pFrame[25] = (uint8_t)SsidLength;
	if (SsidLength)
	{
		memcpy(pFrame + 26, pSsid, SsidLength);
	}
	memcpy(pFrame + 26 + SsidLength, rates, sizeof(rates));
	return length;
}
