/**-------------------------------------------------------------------------
@file	wifi_mac_packet_format_test.cpp

@brief	Discovery-frame and C6 metadata parser tests; no hardware model.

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

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "wifi_mac_packet_format.h"

static const uint8_t s_Beacon[] = {0x80, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x64, 0x00, 0x01, 0x00, 0x00, 0x03, 0x41, 0x50, 0x36, 0x03, 0x01, 0x06};
static const uint8_t s_Broadcast[] = {0x40, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x02, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x30, 0x12, 0x00, 0x03, 0x41, 0x50, 0x36, 0x01, 0x08, 0x82, 0x84, 0x8B, 0x96, 0x0C, 0x12, 0x18, 0x24, 0x32, 0x04, 0x30, 0x48, 0x60, 0x6C};
static const uint8_t s_Directed[] = {0x40, 0x00, 0x3A, 0x01, 0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x02, 0x12, 0x34, 0x56, 0x78, 0x9A, 0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x30, 0x12, 0x00, 0x03, 0x41, 0x50, 0x36, 0x01, 0x08, 0x82, 0x84, 0x8B, 0x96, 0x0C, 0x12, 0x18, 0x24, 0x32, 0x04, 0x30, 0x48, 0x60, 0x6C};

// First 96 bytes and DMA lengths captured on the C6 after cd8588b4.
// The rest of each frame was not logged; these vectors check metadata only.
static const struct {
	size_t DmaLength;
	size_t FrameLength;
	uint8_t Prefix[96];
} s_CapturedRx[] = {
	{360, 268, {
		0xAA, 0x20, 0x10, 0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xB2, 0x57, 0xB0, 0x01, 0x00,
		0xD2, 0x01, 0x19, 0x0B, 0xA0, 0xAA, 0x00, 0x4F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x70, 0x54, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x10, 0x01, 0x14, 0x01, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00,
	}},
	{460, 368, {
		0xAC, 0x00, 0x74, 0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xA0, 0x08, 0x42, 0x02, 0x00,
		0xA5, 0xFD, 0x19, 0x0B, 0xA0, 0xAC, 0x00, 0x4F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x10, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x74, 0x01, 0x78, 0x01, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00,
	}},
	{404, 309, {
		0xA5, 0x20, 0x39, 0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xBD, 0x57, 0x6E, 0x02, 0x00,
		0xA7, 0xFD, 0x32, 0x03, 0xA0, 0xA5, 0x00, 0x4F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x50, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x39, 0x01, 0x3D, 0x01, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00,
	}},
};

// First 96 bytes and DMA lengths from the C6 hardware-CCMP board run
// following f7b812f. Unlogged payload bytes below are synthetic. These
// vectors check the physical bounds only; they do not establish authentication.
static const struct {
	size_t DmaLength;
	size_t FrameLength;
	uint8_t Prefix[96];
} s_CapturedCcmp[] = {
	{180, 86, {
		0xC0, 0x00, 0x62, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xA5, 0x07, 0xFE, 0xC1, 0x04,
		0x84, 0xFD, 0x05, 0x20, 0x9F, 0xC0, 0x00, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x10, 0x4A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x62, 0x00, 0x5E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x42, 0x00, 0x00,
	}},
	{180, 86, {
		0xBF, 0x00, 0x62, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xB0, 0xE8, 0x1D, 0xC5, 0x04,
		0x82, 0xFD, 0x05, 0x20, 0x9F, 0xBF, 0x00, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x10, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x62, 0x00, 0x5E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x42, 0x00, 0x00,
	}},
	{364, 270, {
		0xBE, 0x20, 0x1A, 0x11, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xBF, 0xFC, 0x5D, 0xCB, 0x04,
		0x86, 0xFD, 0x06, 0x20, 0x9F, 0xBE, 0x00, 0x3E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x20, 0x6F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x1A, 0x01, 0x16, 0x01, 0x00, 0x00, 0x00, 0x00, 0x08, 0x42, 0x00, 0x00,
	}},
};

int main(void)
{
	static const unsigned csiLengths[] = {0, 1, 3, 4, 255, 256, 1023};
#if defined(ESP32C61) || defined(ESP32C5)
	// Byte 42, byte 43, expected bytes before the frame trailer
	static const uint8_t sigbCases[][3] = {
		{0, 0, 0}, {0xE0, 0x7F, 0}, {0, 0x80, 0}, {0, 0x81, 4}, {0x20, 0x80, 4},
		{0x20, 0x83, 4}, {0x20, 0x84, 8}, {0xE0, 0x85, 8}, {0, 0xFF, 128}, {0x20, 0xFF, 128},
	};
#endif
	static const unsigned truncated[] = {0, 1, 23, 35, 36, 37, 38, 39, 40, 42, 43};
	static const uint8_t mac[] = {2, 0x12, 0x34, 0x56, 0x78, 0x9A};
	static const uint8_t bssid[] = {2, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE};
	uint8_t data[2048];
	uint8_t frame[128];
	WifiMacRxView_t view;
	WifiMacAdvertisement_t info;
	WifiMacFrameResult_t result;
	size_t total;
	size_t offset;
	size_t i;
	size_t j;
	uint32_t random;
	unsigned round;

	// Independently encoded beacon with the hardware-stripped FCS absent.
	assert(WifiMacAdvertisement(s_Beacon, sizeof(s_Beacon), &info) == WIFI_MAC_FRAME_VALID);
	assert(info.Channel == 6 && info.SsidLength == 3 && !info.bProbeResponse);
	assert(memcmp(info.Ssid, "AP6", 3) == 0 && memcmp(info.Bssid, bssid, 6) == 0);
	for (i = 0; i < sizeof(truncated) / sizeof(truncated[0]); i++)
	{
		assert(WifiMacAdvertisement(s_Beacon, truncated[i], &info) != WIFI_MAC_FRAME_VALID);
	}
	// A complete SSID with no optional DS parameter is still a valid beacon.
	assert(WifiMacAdvertisement(s_Beacon, 41, &info) == WIFI_MAC_FRAME_VALID);
	assert(info.Channel == 0);
	memcpy(frame, s_Beacon, sizeof(s_Beacon));
	frame[0] = 0x50;
	assert(WifiMacAdvertisement(frame, sizeof(s_Beacon), &info) == WIFI_MAC_FRAME_VALID);
	assert(info.bProbeResponse);

	// Hardware RX success must not rescue malformed IEs or fragments.
	memcpy(frame, s_Beacon, sizeof(s_Beacon));
	frame[37] = 33;
	assert(WifiMacAdvertisement(frame, sizeof(s_Beacon), &info) == WIFI_MAC_FRAME_BAD_IE);
	memcpy(frame, s_Beacon, sizeof(s_Beacon));
	frame[42] = 2;
	assert(WifiMacAdvertisement(frame, sizeof(s_Beacon), &info) == WIFI_MAC_FRAME_BAD_IE);
	memcpy(frame, s_Beacon, sizeof(s_Beacon));
	frame[43] = 0;
	assert(WifiMacAdvertisement(frame, sizeof(s_Beacon), &info) == WIFI_MAC_FRAME_BAD_IE);
	memcpy(frame, s_Beacon, sizeof(s_Beacon));
	frame[41] = 0; // Duplicate SSID element.
	assert(WifiMacAdvertisement(frame, sizeof(s_Beacon), &info) == WIFI_MAC_FRAME_BAD_IE);
	memcpy(frame, s_Beacon, sizeof(s_Beacon));
	frame[1] = 4;
	assert(WifiMacAdvertisement(frame, sizeof(s_Beacon), &info) == WIFI_MAC_FRAME_BAD_BOUNDS);

#if defined(ESP32C61) || defined(ESP32C5)
	// C61 and C5 (MAC version 3): 56-byte metadata. With CSI capture off, the CSI
	// length field (bytes 38/39) is not counted. HE-SIG-B data (byte 43 bit 7,
	// length byte 43 bits 6:0 plus one when byte 42 bits 7:5 are not zero)
	// comes first, rounded up to four bytes (vendor get_sublen_offset).
	for (i = 0; i < sizeof(sigbCases) / sizeof(sigbCases[0]); i++)
	{
		memset(data, 0, sizeof(data));
		data[0] = (uint8_t)-47;
		data[3] = 0x10;
		data[38] = 0xFF;
		data[39] = 0xFF;
		data[42] = sigbCases[i][0];
		data[43] = sigbCases[i][1];
		offset = 56 + sigbCases[i][2];
		total = offset + 8 + sizeof(s_Beacon);
		data[offset] = sizeof(s_Beacon) + 4;
		data[offset + 1] = 0xC0;
		memcpy(data + offset + 8, s_Beacon, sizeof(s_Beacon));
		assert(WifiMacRxView(data, total, &view));
		assert(view.Rssi == -47 && view.Length == sizeof(s_Beacon) && view.State == 0);
		assert(view.Match == 1 && view.EndState == 0 && !view.bCcmp);
		assert(view.pFrame == data + offset + 8);
		for (j = 0; j < total; j++)
		{
			assert(!WifiMacRxView(data, j, &view));
		}
		data[offset + 4] = 245;
		assert(WifiMacRxView(data, total, &view) && view.State == 245);
		for (j = 0; j <= 4; j++)
		{
			data[offset] = j;
			assert(!WifiMacRxView(data, total, &view));
		}
	}
	(void)csiLengths;
#elif defined(ESP32C3)
	// C3 (first MAC generation): 44-byte metadata, the CSI length in bits
	// 17:8 of the word at 28 rounded up to four bytes (vendor
	// wdev_csi_len_align), then a four-byte trailer: frame length in bits
	// 11:0, RX state in byte 3 (vendor wDev_ProcessRxSucData).
	for (i = 0; i < sizeof(csiLengths) / sizeof(csiLengths[0]); i++)
	{
		memset(data, 0, sizeof(data));
		data[0] = (uint8_t)-47;
		data[3] = 0x10;
		data[28] = 0xFF;
		data[29] = csiLengths[i];
		data[30] = (csiLengths[i] >> 8) | 0xFC;
		data[31] = 0xFF;
		offset = 44 + ((csiLengths[i] + 3) & ~3U);
		total = offset + 4 + sizeof(s_Beacon);
		data[offset] = sizeof(s_Beacon) + 4; // On-air length still counts FCS.
		data[offset + 1] = 0xF0; // Bits 15:12 are not length.
		memcpy(data + offset + 4, s_Beacon, sizeof(s_Beacon));
		assert(WifiMacRxView(data, total, &view));
		assert(view.Rssi == -47 && view.Length == sizeof(s_Beacon) && view.State == 0);
		assert(view.Match == 1 && view.EndState == 0 && !view.bCcmp);
		assert(view.pFrame == data + offset + 4);
		for (j = 0; j < total; j++)
		{
			assert(!WifiMacRxView(data, j, &view));
		}
		data[offset + 3] = 245;
		assert(WifiMacRxView(data, total, &view) && view.State == 245);
		for (j = 0; j <= 4; j++)
		{
			data[offset] = j;
			assert(!WifiMacRxView(data, total, &view));
		}
		data[offset] = 0xFF;
		data[offset + 1] = 0xFF;
		assert(!WifiMacRxView(data, total, &view));
	}
#else
	// C6 CSI length is a byte count, including values not divisible by four.
	for (i = 0; i < sizeof(csiLengths) / sizeof(csiLengths[0]); i++)
	{
		memset(data, 0, sizeof(data));
		data[0] = (uint8_t)-47;
		data[3] = 0x10;
		data[33] = csiLengths[i];
		data[34] = (csiLengths[i] >> 8) | 0xFC;
		offset = 84 + csiLengths[i];
		total = offset + 8 + sizeof(s_Beacon);
		data[offset] = sizeof(s_Beacon) + 4; // On-air length still counts FCS.
		data[offset + 1] = 0xC0; // Non-length flags must not alter length.
		memcpy(data + offset + 8, s_Beacon, sizeof(s_Beacon));
		assert(WifiMacRxView(data, total, &view));
		assert(view.Rssi == -47 && view.Length == sizeof(s_Beacon) && view.State == 0);
		assert(view.Match == 1 && view.EndState == 0 && !view.bCcmp);
		assert(view.pFrame == data + offset + 8);
		for (j = 0; j < total; j++)
		{
			assert(!WifiMacRxView(data, j, &view));
		}
		data[offset + 4] = 245;
		assert(WifiMacRxView(data, total, &view) && view.State == 245);
		for (j = 0; j <= 4; j++)
		{
			data[offset] = j;
			assert(!WifiMacRxView(data, total, &view));
		}
		data[offset] = 0xFF;
		data[offset + 1] = 0xFF;
		assert(!WifiMacRxView(data, total, &view));
	}

	// Replay all three real prefixes. Padding is never exposed as frame data.
	for (i = 0; i < sizeof(s_CapturedRx) / sizeof(s_CapturedRx[0]); i++)
	{
		memset(data, 0xA5, sizeof(data));
		memcpy(data, s_CapturedRx[i].Prefix, sizeof(s_CapturedRx[i].Prefix));
		assert(WifiMacRxView(data, s_CapturedRx[i].DmaLength, &view));
		assert(view.pFrame == data + 92 && view.Length == s_CapturedRx[i].FrameLength);
		assert(view.Rssi == (int8_t)s_CapturedRx[i].Prefix[0] && view.State == 0);
		assert(view.Match == 8 && view.EndState == 0 && !view.bCcmp);
		for (j = 0; j < 92 + s_CapturedRx[i].FrameLength; j++)
		{
			assert(!WifiMacRxView(data, j, &view));
		}
	}

	// The MIC is absent in captured DMA while the on-air length counts it.
	// Cipher-disabled, unmatched and truncated frames do not get a shorter
	// bound; the parser never sets the MAC authentication result itself.
	for (i = 0; i < sizeof(s_CapturedCcmp) / sizeof(s_CapturedCcmp[0]); i++)
	{
		memset(data, 0xA5, sizeof(data));
		memcpy(data, s_CapturedCcmp[i].Prefix, sizeof(s_CapturedCcmp[i].Prefix));
		assert(!WifiMacRxView(data, s_CapturedCcmp[i].DmaLength, &view));
		assert(WifiMacRxView(data, s_CapturedCcmp[i].DmaLength, &view, true));
		assert(view.pFrame == data + 92 && view.Length == s_CapturedCcmp[i].FrameLength);
		assert(view.Match == 1 && view.State == 0 && view.EndState == 0 && !view.bCcmp);
		for (j = 0; j < 92 + s_CapturedCcmp[i].FrameLength; j++)
		{
			assert(!WifiMacRxView(data, j, &view, true));
		}
		data[3] &= ~0x10;
		assert(!WifiMacRxView(data, s_CapturedCcmp[i].DmaLength, &view, true));
		data[3] |= 0x10;
		data[93] &= ~0x40;
		assert(!WifiMacRxView(data, s_CapturedCcmp[i].DmaLength, &view, true));
	}
#endif

	// Compare the entire transmitted management frame to independent bytes.
	assert(WifiMacProbeRequest(frame, sizeof(frame), mac, bssid,
		(const uint8_t *)"AP6", 3, 0x123, false) == sizeof(s_Broadcast));
	assert(memcmp(frame, s_Broadcast, sizeof(s_Broadcast)) == 0);
	assert(WifiMacProbeRequest(frame, sizeof(frame), mac, bssid,
		(const uint8_t *)"AP6", 3, 0x123, true) == sizeof(s_Directed));
	assert(memcmp(frame, s_Directed, sizeof(s_Directed)) == 0);
	assert(!WifiMacProbeRequest(frame, sizeof(s_Directed) - 1, mac, bssid,
		(const uint8_t *)"AP6", 3, 0, true));
	assert(!WifiMacProbeRequest(frame, sizeof(frame), mac, bssid, frame, 33, 0, true));
	assert(!WifiMacProbeRequest(frame, sizeof(frame), mac, nullptr, frame, 0, 0, true));
	assert(WifiMacProbeRequest(frame, sizeof(frame), mac, nullptr, nullptr, 0, 0, false) == 42);

	// Response rates as C6 mac_tx_get_rts_rate. Durations: SIFS 10 us, ACK of
	// 112 bits; DSSS 192 or 96 us preamble; ERP-OFDM 20 us header, 6 us
	// signal extension, 22 extra bits, 4 us symbols. HT MCS 0 to 7 are
	// answered at 6, 12, 12, then 24 Mbps, with either guard interval (codes
	// 16 to 23 and 26 to 33).
	{
		static const uint8_t response[34] = {0, 1, 1, 1, 0, 5, 5, 5, 9, 9, 10, 11, 9, 9, 10, 11,
			11, 10, 10, 9, 9, 9, 9, 9, 0, 0, 11, 10, 10, 9, 9, 9, 9, 9};
		static const uint16_t duration[34] = {314, 258, 258, 258, 0, 162, 162, 162,
			44, 44, 48, 60, 44, 44, 48, 60, 60, 48, 48, 44, 44, 44, 44, 44, 0, 0,
			60, 48, 48, 44, 44, 44, 44, 44};
		unsigned code;
		bool valid;
		bool sgi;

		for (code = 0; code < 64; code++)
		{
			sgi = code >= 26 && code < 34;
			valid = (code < 24 && code != 4) || sgi;
			assert(WifiMacRateValid((WIFI_MAC_RATE)code) == valid);
			assert(WifiMacRateHt((WIFI_MAC_RATE)code) == ((code >= 16 && code < 24) || sgi));
			assert(WifiMacRateShortGi((WIFI_MAC_RATE)code) == sgi);
			if (valid)
			{
				assert(WifiMacResponseRate((WIFI_MAC_RATE)code) == response[code]);
				assert(WifiMacAckDuration((WIFI_MAC_RATE)code) == duration[code]);
			}
		}
	}
	// Block ack (256 bits) answering an A-MPDU or block ack request, at the
	// response rate: SIFS, then 192 + 256 us at 1 Mbps, 192 or 96 + 128 us
	// at 2 Mbps, 20 + 6 us and 12, 6 or 3 symbols at 6, 12 or 24 Mbps
	{
		static const uint16_t duration[34] = {458, 330, 330, 330, 0, 234, 234, 234,
			48, 48, 60, 84, 48, 48, 60, 84, 84, 60, 60, 48, 48, 48, 48, 48, 0, 0,
			84, 60, 60, 48, 48, 48, 48, 48};
		unsigned code;

		for (code = 0; code < 34; code++)
		{
			if (WifiMacRateValid((WIFI_MAC_RATE)code))
			{
				assert(WifiMacBlockAckDuration((WIFI_MAC_RATE)code) == duration[code]);
			}
		}
	}
	// A-MPDU. Smallest subframe for the MPDU start spacing: at MCS 7 with the
	// short guard interval, the 20, 40, 76 and 148 bytes the vendor uses for
	// 2, 4, 8 and 16 us (rcUpdateAMPDUParam); exact below 2 us and at the
	// lower rates. Longest A-MPDU per MCS: half of rx11NRate2AMPDULimit.
	{
		static const uint16_t limit[8] = {3245, 4800, 9600, 12800, 21600, 25000, 28800, 32767};
		static const uint8_t mcs7Sgi[8] = {0, 4, 8, 12, 20, 40, 76, 148};
		static const uint8_t mcs0[8] = {0, 4, 4, 4, 4, 4, 8, 16};
		static const uint8_t mcs7[8] = {0, 4, 8, 12, 20, 36, 68, 132};
		WifiMacMpdu_t mpdu[3];
		uint8_t frames[3][1400];
		unsigned code;

		for (code = 0; code < 8; code++)
		{
			assert(WifiMacAmpduSpacing(WIFI_MAC_RATE_MCS7_SGI, code) == mcs7Sgi[code]);
			assert(WifiMacAmpduSpacing(WIFI_MAC_RATE_MCS0, code) == mcs0[code]);
			assert(WifiMacAmpduSpacing(WIFI_MAC_RATE_MCS7, code) == mcs7[code]);
			assert(WifiMacAmpduSpacing(WIFI_MAC_RATE_54M, code) == 0);
			assert(WifiMacAmpduLimit((WIFI_MAC_RATE)(WIFI_MAC_RATE_MCS0 + code)) == limit[code]);
			assert(WifiMacAmpduLimit((WIFI_MAC_RATE)(WIFI_MAC_RATE_MCS0_SGI + code)) == limit[code]);
		}
		assert(WifiMacAmpduSpacing(WIFI_MAC_RATE_MCS7, 8) == 0);
		assert(WifiMacAmpduLimit(WIFI_MAC_RATE_54M) == 0 && WifiMacAmpduLimit(WIFI_MAC_RATE_1M) == 0);
		// Empty delimiters after an MPDU of its length on the air
		assert(WifiMacAmpduEmpty(64, 148) == 20 && WifiMacAmpduEmpty(1404, 148) == 0);
		assert(WifiMacAmpduEmpty(5, 16) == 1 && WifiMacAmpduEmpty(5, 12) == 0 && WifiMacAmpduEmpty(5, 0) == 0);
		// Subframes of 4 + 64, 4 + 1404 and 4 + 37 bytes (MPDU and FCS), the
		// last one not padded; with CCMP, 8 bytes of MIC more each; with a
		// spacing of 148 bytes, 20 empty delimiters after the first one
		mpdu[0] = {frames[0], 60};
		mpdu[1] = {frames[1], 1400};
		mpdu[2] = {frames[2], 33};
		assert(WifiMacAmpduLength(mpdu, 3, false, 20) == 68 + 1408 + 41);
		assert(WifiMacAmpduLength(mpdu, 3, true, 20) == 76 + 1416 + 49);
		assert(WifiMacAmpduLength(mpdu, 3, false, 148) == 148 + 1408 + 41);
		assert(WifiMacAmpduLength(mpdu, 2, false, 0) == 68 + 1408);
		assert(WifiMacAmpduLength(mpdu, 0, false, 0) == 0 && WifiMacAmpduLength(nullptr, 3, false, 0) == 0);
		mpdu[0].Length = 1;
		assert(WifiMacAmpduLength(mpdu, 2, false, 16) == 16 + 1408);
	}
	// Rate element values, 500 kb/s units, to rate codes
	{
		// Units, rate code
		static const uint8_t pairs[12][2] = {
			{2, 0x00}, {4, 0x01}, {11, 0x02}, {22, 0x03}, {12, 0x0B}, {18, 0x0F},
			{24, 0x0A}, {36, 0x0E}, {48, 0x09}, {72, 0x0D}, {96, 0x08}, {108, 0x0C},
		};
		WIFI_MAC_RATE rate;
		unsigned units;
		unsigned k;

		for (units = 0; units < 256; units++)
		{
			// Never returned: rates are given with the long preamble
			rate = WIFI_MAC_RATE_11M_SHORT;
			for (k = 0; k < 12 && pairs[k][0] != units; k++)
			{
			}
			if (k < 12)
			{
				assert(WifiMacRateFromUnits((uint8_t)units, &rate) && rate == pairs[k][1]);
				assert(!WifiMacRateFromUnits((uint8_t)units, nullptr));
			}
			else
			{
				assert(!WifiMacRateFromUnits((uint8_t)units, &rate) && rate == WIFI_MAC_RATE_11M_SHORT);
			}
		}
		// Data rate of each code: the element units of the legacy rates, both
		// preambles, then the HT MCS with either guard interval
		for (k = 0; k < 12; k++)
		{
			assert(WifiMacRateBps((WIFI_MAC_RATE)pairs[k][1]) == pairs[k][0] * 500000U);
		}
		assert(WifiMacRateBps(WIFI_MAC_RATE_2M_SHORT) == 2000000U);
		assert(WifiMacRateBps(WIFI_MAC_RATE_5M5_SHORT) == 5500000U);
		assert(WifiMacRateBps(WIFI_MAC_RATE_11M_SHORT) == 11000000U);
		assert(WifiMacRateBps(WIFI_MAC_RATE_MCS0) == 6500000U);
		assert(WifiMacRateBps(WIFI_MAC_RATE_MCS7) == 65000000U);
		assert(WifiMacRateBps(WIFI_MAC_RATE_MCS0_SGI) == 7222222U);
		assert(WifiMacRateBps(WIFI_MAC_RATE_MCS6_SGI) == 65000000U);
		assert(WifiMacRateBps(WIFI_MAC_RATE_MCS7_SGI) == 72222222U);
		for (units = 0; units < 256; units++)
		{
			assert((WifiMacRateBps((WIFI_MAC_RATE)units) != 0) == WifiMacRateValid((WIFI_MAC_RATE)units));
		}
		for (units = 0; units < 8; units++)
		{
			assert(WifiMacRateBps((WIFI_MAC_RATE)(WIFI_MAC_RATE_MCS0 + units)) <
				WifiMacRateBps((WIFI_MAC_RATE)(WIFI_MAC_RATE_MCS0_SGI + units)));
		}
	}
	assert(!WifiMacRxView(nullptr, 100, &view));
	assert(!WifiMacRxView(data, sizeof(data), nullptr));

	// Bounded malformed-input sweep under ASan/UBSan. No driver or MMIO mock.
	random = 0x12345678;
	for (round = 0; round < 20000; round++)
	{
		random = random * 1664525U + 1013904223U;
		total = random % sizeof(data);
		for (i = 0; i < total; i++)
		{
			random = random * 1664525U + 1013904223U;
			data[i] = random >> 24;
		}
		if (WifiMacRxView(data, total, &view))
		{
			assert(view.pFrame >= data && view.pFrame + view.Length <= data + total);
			(void)WifiMacAdvertisement(view.pFrame, view.Length, &info);
		}
		if (WifiMacRxView(data, total, &view, true))
		{
			assert(view.pFrame >= data && view.pFrame + view.Length <= data + total);
		}
		result = WifiMacAdvertisement(data, total, &info);
		assert(result >= WIFI_MAC_FRAME_OTHER && result <= WIFI_MAC_FRAME_BAD_IE);
	}
#if defined(ESP32C61) || defined(ESP32C5)
	puts("PASS packet format: MAC version 3 metadata, HE-SIG-B offset, unused CSI field, stripped FCS, truncation, malformed IE, TX bytes and 20000 malformed inputs");
#elif defined(ESP32C3)
	puts("PASS packet format: C3 metadata and four-byte trailer, CSI offset, stripped FCS, truncation, malformed IE, TX bytes and 20000 malformed inputs");
#else
	puts("PASS packet format: known frames, captured CCMP MIC removal, stripped FCS, truncation, CSI, malformed IE, TX bytes and 20000 malformed inputs");
#endif
	return 0;
}
