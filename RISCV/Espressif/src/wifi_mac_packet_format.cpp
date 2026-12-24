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

// Receive metadata before the frame trailer: 84 bytes on the C6 (Wi-Fi MAC
// version 2), 56 bytes on the C61 and C5 (version 3, ESP-IDF
// esp_wifi_rxctrl_t and the vendor wDev_Indicate* functions). The trailer
// has the frame length (14 bits) in its first word and the RX state in byte
// 4. The C3 metadata is the ESP-IDF wifi_pkt_rx_ctrl_t without HE: 44
// bytes, then a 4-byte trailer with the frame length in bits 11:0 and the RX
// state in byte 3 (wDev_ProcessRxSucData).
#if defined(ESP32C61) || defined(ESP32C5)
#define RX_META_BYTES				56U
#elif defined(ESP32C3)
#define RX_META_BYTES				44U
#else
#define RX_META_BYTES				84U
#endif
#if defined(ESP32C3)
#define RX_TRAILER_BYTES			4U
#define RX_STATE_BYTE				3U
#define RX_LENGTH_MASK				0xFFFU
#else
#define RX_TRAILER_BYTES			8U
#define RX_STATE_BYTE				4U
#define RX_LENGTH_MASK				0x3FFFU
#endif

// ACK: 14 bytes with FCS
#define ACK_BITS					112U
// Compressed block ack: 32 bytes with FCS
#define BLOCK_ACK_BITS				256U
// SIFS of the 2.4 GHz band
#define SIFS_US						10U
// DSSS preamble and header, long and short
#define DSSS_LONG_US				192U
#define DSSS_SHORT_US				96U
// OFDM preamble and SIGNAL, and the ERP signal extension
#define OFDM_HEADER_US				20U
#define ERP_EXTENSION_US			6U
// OFDM SERVICE and tail bits
#define OFDM_EXTRA_BITS				22U

// HT MCS 0 to 7 in kb/s, long guard interval
static const uint32_t s_HtRate[] = {6500, 13000, 19500, 26000, 39000, 52000, 58500, 65000};
// Longest A-MPDU at MCS 0 to 7, either guard interval: C6 rx11NRate2AMPDULimit
// gives 6490, 9600, 19200, 25600, 43200, 50000, 57600 and 65535 bytes, and the
// vendor stops an A-MPDU for an HT receiver at half of it.
static const uint16_t s_AmpduLimit[] = {3245, 4800, 9600, 12800, 21600, 25000, 28800, 32767};

static uint16_t Read16(const uint8_t *pData)
{
	return (uint16_t)pData[0] | ((uint16_t)pData[1] << 8);
}

// MCS of an HT rate code, 8 for other codes
static unsigned Mcs(WIFI_MAC_RATE Rate)
{
	if (WifiMacRateShortGi(Rate))
	{
		return Rate - WIFI_MAC_RATE_MCS0_SGI;
	}

	return WifiMacRateHt(Rate) ? Rate - WIFI_MAC_RATE_MCS0 : 8;
}

// SIFS and a control response of Bits at the response rate of Rate
static uint16_t ResponseDuration(WIFI_MAC_RATE Rate, unsigned Bits)
{
	unsigned kbits;

	switch (WifiMacResponseRate(Rate))
	{
		case WIFI_MAC_RATE_2M:
			return SIFS_US + DSSS_LONG_US + Bits / 2;
		case WIFI_MAC_RATE_2M_SHORT:
			return SIFS_US + DSSS_SHORT_US + Bits / 2;
		case WIFI_MAC_RATE_6M:
			kbits = 24;
			break;
		case WIFI_MAC_RATE_12M:
			kbits = 48;
			break;
		case WIFI_MAC_RATE_24M:
			kbits = 96;
			break;
		default:
			return SIFS_US + DSSS_LONG_US + Bits;
	}

	// Data bits per 4 us OFDM symbol
	return SIFS_US + OFDM_HEADER_US + ERP_EXTENSION_US +
		4U * ((Bits + OFDM_EXTRA_BITS + kbits - 1) / kbits);
}

bool WifiMacRateValid(WIFI_MAC_RATE Rate)
{
	return ((unsigned)Rate <= WIFI_MAC_RATE_MCS7 && Rate != 4) || WifiMacRateShortGi(Rate);
}

bool WifiMacRateHt(WIFI_MAC_RATE Rate)
{
	return (Rate >= WIFI_MAC_RATE_MCS0 && Rate <= WIFI_MAC_RATE_MCS7) || WifiMacRateShortGi(Rate);
}

bool WifiMacRateShortGi(WIFI_MAC_RATE Rate)
{
	return Rate >= WIFI_MAC_RATE_MCS0_SGI && Rate <= WIFI_MAC_RATE_MCS7_SGI;
}

bool WifiMacRateFromUnits(uint8_t Units, WIFI_MAC_RATE *pRate)
{
	WIFI_MAC_RATE rate;

	switch (Units)
	{
		case 2:		rate = WIFI_MAC_RATE_1M; break;
		case 4:		rate = WIFI_MAC_RATE_2M; break;
		case 11:	rate = WIFI_MAC_RATE_5M5; break;
		case 22:	rate = WIFI_MAC_RATE_11M; break;
		case 12:	rate = WIFI_MAC_RATE_6M; break;
		case 18:	rate = WIFI_MAC_RATE_9M; break;
		case 24:	rate = WIFI_MAC_RATE_12M; break;
		case 36:	rate = WIFI_MAC_RATE_18M; break;
		case 48:	rate = WIFI_MAC_RATE_24M; break;
		case 72:	rate = WIFI_MAC_RATE_36M; break;
		case 96:	rate = WIFI_MAC_RATE_48M; break;
		case 108:	rate = WIFI_MAC_RATE_54M; break;
		default:	return false;
	}
	if (pRate == nullptr)
	{
		return false;
	}
	*pRate = rate;

	return true;
}

uint32_t WifiMacRateBps(WIFI_MAC_RATE Rate)
{
	static const uint32_t ht[] = {6500000, 13000000, 19500000, 26000000, 39000000, 52000000,
		58500000, 65000000};

	switch (Rate)
	{
		case WIFI_MAC_RATE_1M:			return 1000000;
		case WIFI_MAC_RATE_2M:
		case WIFI_MAC_RATE_2M_SHORT:	return 2000000;
		case WIFI_MAC_RATE_5M5:
		case WIFI_MAC_RATE_5M5_SHORT:	return 5500000;
		case WIFI_MAC_RATE_11M:
		case WIFI_MAC_RATE_11M_SHORT:	return 11000000;
		case WIFI_MAC_RATE_6M:			return 6000000;
		case WIFI_MAC_RATE_9M:			return 9000000;
		case WIFI_MAC_RATE_12M:			return 12000000;
		case WIFI_MAC_RATE_18M:			return 18000000;
		case WIFI_MAC_RATE_24M:			return 24000000;
		case WIFI_MAC_RATE_36M:			return 36000000;
		case WIFI_MAC_RATE_48M:			return 48000000;
		case WIFI_MAC_RATE_54M:			return 54000000;
		default:						break;
	}
	if (Rate >= WIFI_MAC_RATE_MCS0 && Rate <= WIFI_MAC_RATE_MCS7)
	{
		return ht[Rate - WIFI_MAC_RATE_MCS0];
	}
	if (WifiMacRateShortGi(Rate))
	{
		return (uint32_t)((uint64_t)ht[Rate - WIFI_MAC_RATE_MCS0_SGI] * 10U / 9U);
	}

	return 0;
}

WIFI_MAC_RATE WifiMacResponseRate(WIFI_MAC_RATE Rate)
{
	switch (Rate)
	{
		case WIFI_MAC_RATE_2M:
		case WIFI_MAC_RATE_5M5:
		case WIFI_MAC_RATE_11M:
			return WIFI_MAC_RATE_2M;
		case WIFI_MAC_RATE_2M_SHORT:
		case WIFI_MAC_RATE_5M5_SHORT:
		case WIFI_MAC_RATE_11M_SHORT:
			return WIFI_MAC_RATE_2M_SHORT;
		case WIFI_MAC_RATE_6M:
		case WIFI_MAC_RATE_9M:
		case WIFI_MAC_RATE_MCS0:
		case WIFI_MAC_RATE_MCS0_SGI:
			return WIFI_MAC_RATE_6M;
		case WIFI_MAC_RATE_12M:
		case WIFI_MAC_RATE_18M:
		case WIFI_MAC_RATE_MCS1:
		case WIFI_MAC_RATE_MCS2:
		case WIFI_MAC_RATE_MCS1_SGI:
		case WIFI_MAC_RATE_MCS2_SGI:
			return WIFI_MAC_RATE_12M;
		case WIFI_MAC_RATE_24M:
		case WIFI_MAC_RATE_36M:
		case WIFI_MAC_RATE_48M:
		case WIFI_MAC_RATE_54M:
		case WIFI_MAC_RATE_MCS3:
		case WIFI_MAC_RATE_MCS4:
		case WIFI_MAC_RATE_MCS5:
		case WIFI_MAC_RATE_MCS6:
		case WIFI_MAC_RATE_MCS7:
		case WIFI_MAC_RATE_MCS3_SGI:
		case WIFI_MAC_RATE_MCS4_SGI:
		case WIFI_MAC_RATE_MCS5_SGI:
		case WIFI_MAC_RATE_MCS6_SGI:
		case WIFI_MAC_RATE_MCS7_SGI:
			return WIFI_MAC_RATE_24M;
		default:
			return WIFI_MAC_RATE_1M;
	}
}

uint16_t WifiMacAckDuration(WIFI_MAC_RATE Rate)
{
	return ResponseDuration(Rate, ACK_BITS);
}

uint16_t WifiMacBlockAckDuration(WIFI_MAC_RATE Rate)
{
	return ResponseDuration(Rate, BLOCK_ACK_BITS);
}

unsigned WifiMacAmpduSpacing(WIFI_MAC_RATE Rate, unsigned Spacing)
{
	uint32_t kbps;
	uint32_t ns;
	uint32_t bytes;
	unsigned mcs = Mcs(Rate);

	if (mcs > 7 || Spacing == 0 || Spacing > 7)
	{
		return 0;
	}
	// 250 ns for code 1, doubled at each code after it
	ns = 125U << Spacing;
	kbps = s_HtRate[mcs];
	if (WifiMacRateShortGi(Rate))
	{
		// The short guard interval sends the same symbols in 3.6 us, not 4
		kbps = (kbps * 10 + 8) / 9;
	}
	// Bytes sent in the spacing, rounded up, then to a multiple of four
	bytes = (ns * kbps + 7999999U) / 8000000U;

	return (bytes + 3) & ~3U;
}

size_t WifiMacAmpduLimit(WIFI_MAC_RATE Rate)
{
	unsigned mcs = Mcs(Rate);

	return mcs > 7 ? 0 : s_AmpduLimit[mcs];
}

unsigned WifiMacAmpduEmpty(size_t WireLength, unsigned Spacing)
{
	size_t subframe = 4 + ((WireLength + 3) & ~(size_t)3);

	return subframe < Spacing ? (unsigned)((Spacing - subframe + 3) / 4) : 0;
}

size_t WifiMacAmpduLength(const WifiMacMpdu_t *pMpdu, unsigned Count, bool bCcmp, unsigned Spacing)
{
	size_t length = 0;
	size_t wire;
	unsigned i;

	if (pMpdu == nullptr)
	{
		return 0;
	}
	// C6 ppCalTxAMPDULength adds ppCalSubFrameLength of each MPDU, then
	// takes away the padding and empty delimiters of the last one
	for (i = 0; i < Count; i++)
	{
		wire = pMpdu[i].Length + (bCcmp ? 12U : 4U);
		length += 4 + wire;
		if (i + 1 < Count)
		{
			length += ((4 - (wire & 3)) & 3) + 4 * WifiMacAmpduEmpty(wire, Spacing);
		}
	}

	return length;
}

bool WifiMacRxView(const uint8_t *pData, size_t Length, WifiMacRxView_t *pView,
	bool bCcmpEnabled)
{
	const uint8_t *frame;
	size_t sublen;
	size_t offset;
	size_t frameLen;
	size_t header;

	if (pData == nullptr || pView == nullptr || Length < RX_META_BYTES + RX_TRAILER_BYTES)
	{
		return false;
	}
#if defined(ESP32C61) || defined(ESP32C5)
	// C61 and C5 get_sublen_offset: HE-SIG-B data of an HE MU frame follows the
	// metadata, rounded up to four bytes. The CSI only counts with the CSI
	// capture enable (MAC 0x098 bit 23), which the engine keeps clear.
	offset = RX_META_BYTES;
	if (pData[43] & 0x80U)
	{
		sublen = (pData[43] & 0x7FU) + ((pData[42] >> 5) != 0);
		offset += (sublen + 3U) & ~(size_t)3U;
	}
#elif defined(ESP32C3)
	// C3 wdev_csi_len_align: the CSI length in bits 17:8 of the word at 28,
	// rounded up to four bytes. The engine keeps the CSI capture off.
	sublen = pData[29] | ((size_t)(pData[30] & 3U) << 8);
	offset = RX_META_BYTES + ((sublen + 3U) & ~(size_t)3U);
#else
	// C6 wdev_csi_len_align returns this ten-bit field directly. The
	// eight-byte frame trailer follows the 84-byte metadata and CSI.
	sublen = pData[33] | ((size_t)(pData[34] & 3U) << 8);
	offset = RX_META_BYTES + sublen;
#endif
	if (offset > Length - RX_TRAILER_BYTES)
	{
		return false;
	}
	frameLen = Read16(pData + offset) & RX_LENGTH_MASK;
	// sig_len includes the on-air FCS, but C6 DMA omits those four bytes.
	// The captured 360/460/404-byte packets contain 268/368/309 frame bytes;
	// the last also has three alignment bytes which are not frame data.
	if (frameLen < 4)
	{
		return false;
	}
	frameLen -= 4;
	frame = pData + offset + RX_TRAILER_BYTES;
	if (bCcmpEnabled && Length - offset - RX_TRAILER_BYTES >= 2 &&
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
	if (frameLen == 0 || frameLen > Length - offset - RX_TRAILER_BYTES)
	{
		return false;
	}
	pView->pFrame = frame;
	pView->Length = frameLen;
	pView->Rssi = (int8_t)pData[0];
	pView->State = pData[offset + RX_STATE_BYTE];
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
	uint16_t duration;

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
		duration = WifiMacAckDuration(WIFI_MAC_RATE_1M);
		pFrame[2] = (uint8_t)duration;
		pFrame[3] = (uint8_t)(duration >> 8);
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
