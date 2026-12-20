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

// Enable the CCMP DMA layout only when the owning MAC has enabled that cipher.
// Parsing never authenticates a frame; the MAC must check status and key state.
bool WifiMacRxView(const uint8_t *pData, size_t Length, WifiMacRxView_t *pView,
	bool bCcmpEnabled = false);
// Frame excludes FCS. The caller must reject nonzero hardware RX state first.
WifiMacFrameResult_t WifiMacAdvertisement(const uint8_t *pFrame, size_t Length,
	WifiMacAdvertisement_t *pInfo);
// Output excludes FCS. The C6 TX path reserves four bytes for hardware FCS.
size_t WifiMacProbeRequest(uint8_t *pFrame, size_t Capacity,
	const uint8_t *pMac, const uint8_t *pBssid, const uint8_t *pSsid,
	size_t SsidLength, uint16_t Sequence, bool bDirected);

#endif
