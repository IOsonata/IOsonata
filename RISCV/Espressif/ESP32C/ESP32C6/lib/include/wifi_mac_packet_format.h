/**-------------------------------------------------------------------------
@file	wifi_mac_packet_format.h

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

#ifndef __WIFI_MAC_PACKET_FORMAT_H__
#define __WIFI_MAC_PACKET_FORMAT_H__

#include <stdint.h>
#include <stddef.h>

// Private to the C6 station and packet acceptance test. No vendor descriptor or stack ABI is exposed.
typedef struct {
	const uint8_t *pFrame;
	size_t Length;                 // Excludes FCS, hardware-stripped MIC and DMA padding.
	int8_t Rssi;
	uint8_t State;
	uint8_t Match;                // C6 interface match bits from RX metadata.
	uint8_t EndState;
	bool bCcmp;                  // Set only by the MAC after hardware authentication.
} WifiMacRxView_t;

typedef struct {
	uint8_t Receiver[6];
	uint8_t Bssid[6];
	uint8_t Ssid[32];
	uint8_t SsidLength;
	uint8_t Channel;               // Zero if the DS parameter is absent.
	bool bProbeResponse;
} WifiMacAdvertisement_t;

typedef enum {
	WIFI_MAC_FRAME_OTHER,
	WIFI_MAC_FRAME_VALID,
	WIFI_MAC_FRAME_BAD_BOUNDS,
	WIFI_MAC_FRAME_BAD_IE,
} WifiMacFrameResult_t;

// Transmit rate codes of the PLCP rate field, as ESP-IDF wifi_phy_rate_t.
// OFDM codes are the RATE bits of the OFDM SIGNAL field. HT codes are one
// spatial stream, 20 MHz: 0x10 to 0x17 with the long guard interval, 0x1A to
// 0x21 with the short one (C6 also has 0x18, 0x19, 0x22 and 0x23 for MCS 8
// and 9, not used here).
typedef enum {
	WIFI_MAC_RATE_1M = 0x00,		// DSSS, long preamble
	WIFI_MAC_RATE_2M = 0x01,
	WIFI_MAC_RATE_5M5 = 0x02,
	WIFI_MAC_RATE_11M = 0x03,
	WIFI_MAC_RATE_2M_SHORT = 0x05,	// DSSS/CCK, short preamble
	WIFI_MAC_RATE_5M5_SHORT = 0x06,
	WIFI_MAC_RATE_11M_SHORT = 0x07,
	WIFI_MAC_RATE_48M = 0x08,		// OFDM
	WIFI_MAC_RATE_24M = 0x09,
	WIFI_MAC_RATE_12M = 0x0A,
	WIFI_MAC_RATE_6M = 0x0B,
	WIFI_MAC_RATE_54M = 0x0C,
	WIFI_MAC_RATE_36M = 0x0D,
	WIFI_MAC_RATE_18M = 0x0E,
	WIFI_MAC_RATE_9M = 0x0F,
	WIFI_MAC_RATE_MCS0 = 0x10,		// HT, 6.5 Mbps
	WIFI_MAC_RATE_MCS1 = 0x11,		// 13
	WIFI_MAC_RATE_MCS2 = 0x12,		// 19.5
	WIFI_MAC_RATE_MCS3 = 0x13,		// 26
	WIFI_MAC_RATE_MCS4 = 0x14,		// 39
	WIFI_MAC_RATE_MCS5 = 0x15,		// 52
	WIFI_MAC_RATE_MCS6 = 0x16,		// 58.5
	WIFI_MAC_RATE_MCS7 = 0x17,		// 65
	WIFI_MAC_RATE_MCS0_SGI = 0x1A,	// HT, short guard interval, 7.2 Mbps
	WIFI_MAC_RATE_MCS1_SGI = 0x1B,	// 14.4
	WIFI_MAC_RATE_MCS2_SGI = 0x1C,	// 21.7
	WIFI_MAC_RATE_MCS3_SGI = 0x1D,	// 28.9
	WIFI_MAC_RATE_MCS4_SGI = 0x1E,	// 43.3
	WIFI_MAC_RATE_MCS5_SGI = 0x1F,	// 57.8
	WIFI_MAC_RATE_MCS6_SGI = 0x20,	// 65
	WIFI_MAC_RATE_MCS7_SGI = 0x21,	// 72.2
} WIFI_MAC_RATE;

// One MPDU of an A-MPDU: a frame as the C6 packet engine takes it to send,
// CCMP input with the IV and without the MIC
typedef struct {
	uint8_t *pFrame;
	size_t Length;				// Without the FCS
} WifiMacMpdu_t;

// Enable the CCMP DMA layout only when the owning MAC has enabled that cipher.
// Parsing never authenticates a frame; the MAC must check status and key state.
bool WifiMacRxView(const uint8_t *pData, size_t Length, WifiMacRxView_t *pView,
	bool bCcmpEnabled = false);
// Frame excludes FCS. The caller must reject nonzero hardware RX state first.
WifiMacFrameResult_t WifiMacAdvertisement(const uint8_t *pFrame, size_t Length,
	WifiMacAdvertisement_t *pInfo);
// True for a DSSS, CCK, OFDM or HT MCS 0 to 7 rate code, either guard interval
bool WifiMacRateValid(WIFI_MAC_RATE Rate);
// True for an HT rate code
bool WifiMacRateHt(WIFI_MAC_RATE Rate);
// True for an HT rate code with the short guard interval
bool WifiMacRateShortGi(WIFI_MAC_RATE Rate);
// Rate code of a value of the Supported Rates or Extended Supported Rates
// element, in units of 500 kb/s without the basic bit 7. DSSS and CCK rates
// are given with the long preamble. False for any other value.
bool WifiMacRateFromUnits(uint8_t Units, WIFI_MAC_RATE *pRate);
// Data rate of a rate code in bits per second, 0 for an invalid code. HT
// rates with the short guard interval are 10/9 of the long one, rounded down.
uint32_t WifiMacRateBps(WIFI_MAC_RATE Rate);
// Rate of the control response (ACK) to a frame sent at Rate: the highest
// mandatory rate of the same modulation not above Rate, as C6
// mac_tx_get_rts_rate. Short preamble answers with short preamble. An HT
// frame is answered in OFDM: 6 Mbps for MCS 0, 12 for MCS 1 and 2, 24 above,
// whatever its guard interval.
WIFI_MAC_RATE WifiMacResponseRate(WIFI_MAC_RATE Rate);
// Duration field of a directed frame sent at Rate: SIFS and the ACK at the
// response rate, in microseconds. ERP-OFDM includes the 6 us signal extension.
uint16_t WifiMacAckDuration(WIFI_MAC_RATE Rate);
// Duration field of a frame answered with a block ack (an A-MPDU or a block
// ack request) sent at Rate: SIFS and the compressed block ack, 32 bytes, at
// the response rate, in microseconds.
uint16_t WifiMacBlockAckDuration(WIFI_MAC_RATE Rate);
// Smallest A-MPDU subframe, in bytes and a multiple of four, that keeps the
// minimum MPDU start spacing of the receiver at an HT Rate. Spacing is the
// code of its A-MPDU parameters, bits 4:2: 0 none, then 1/4, 1/2, 1, 2, 4, 8
// and 16 us. Zero for no spacing or a rate other than HT.
unsigned WifiMacAmpduSpacing(WIFI_MAC_RATE Rate, unsigned Spacing);
// Longest A-MPDU sent at an HT Rate, in bytes, about 4 ms on the air: half
// the C6 rx11NRate2AMPDULimit value, as the vendor does for an HT receiver.
// Zero for a rate other than HT.
size_t WifiMacAmpduLimit(WIFI_MAC_RATE Rate);
// Empty delimiters, four bytes each, after an MPDU of WireLength bytes on the
// air (MIC and FCS included) that make its subframe at least Spacing bytes, as
// C6 ppProcTxSecFrame
unsigned WifiMacAmpduEmpty(size_t WireLength, unsigned Spacing);
// Length of an A-MPDU of Count MPDUs: for each, the MPDU delimiter and the
// MPDU with its MIC (bCcmp) and FCS, padded to four bytes and followed by its
// empty delimiters (WifiMacAmpduEmpty), except the last one. As C6
// ppCalTxAMPDULength; the HT-SIG length of the A-MPDU.
size_t WifiMacAmpduLength(const WifiMacMpdu_t *pMpdu, unsigned Count, bool bCcmp, unsigned Spacing);
// Output excludes FCS. The C6 TX path reserves four bytes for hardware FCS.
// The duration field of a directed request is that of a 1 Mbps transfer.
size_t WifiMacProbeRequest(uint8_t *pFrame, size_t Capacity,
	const uint8_t *pMac, const uint8_t *pBssid, const uint8_t *pSsid,
	size_t SsidLength, uint16_t Sequence, bool bDirected);

#endif
