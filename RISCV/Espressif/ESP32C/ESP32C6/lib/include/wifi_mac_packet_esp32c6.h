/**-------------------------------------------------------------------------
@file	wifi_mac_packet_esp32c6.h

@brief	Private C6 packet engine used by the station and hardware acceptance test.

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

#ifndef __WIFI_MAC_PACKET_ESP32C6_H__
#define __WIFI_MAC_PACKET_ESP32C6_H__

#include "wifi_mac_packet_format.h"

// Local queue outcomes are distinct from the hardware completion word, with
// bits15:12 nonzero so existing completion callers report transfer failure.
#define WIFI_MAC_TX_LIFETIME  0x8000F001U
#define WIFI_MAC_TX_COLLISION 0x8000F002U

// A-MPDU: up to WIFI_MAC_AMPDU_COUNT MPDUs, no longer (WifiMacAmpduLength)
// than the vendor sends at its rate (WifiMacAmpduLimit)
#define WIFI_MAC_AMPDU_COUNT  8

// Transmit memory: the caller keeps its transmit queue there, in the DMA
// region of the MAC (WifiMacPacketTxMemory). A frame in it is sent in place.
// The MAC reads it from WIFI_MAC_TX_HEAD bytes before the frame, which the
// engine writes, and the engine clears up to WIFI_MAC_TX_TAIL bytes after it
// (FCS or MIC, then padding to four bytes). The frame starts on a 4-byte
// boundary and stays as it is until its completion.
#define WIFI_MAC_TX_HEAD		8
#define WIFI_MAC_TX_TAIL		16
#define WIFI_MAC_TX_QUEUE_BYTES	13312U

// One foreground owner for configuration and RX: the RX callback runs on the
// existing application queue, and its view expires on return. The TX callback
// runs in the MAC interrupt and may submit the next frame from there, as a
// UART or USB transmit interrupt drains its FIFO.
typedef struct {
	void (*Rx)(const WifiMacRxView_t *pView);
	void (*Tx)(uint32_t Result, bool bAckRequested);
	void (*Fault)(const char *pReason);
} WifiMacPacketCfg_t;

typedef struct {
	volatile uint32_t RxIrqs;
	volatile uint32_t TxIrqs;
	uint32_t RxFrames;
	uint32_t RxBadHeader;
	uint32_t RxBadState;
	uint32_t RxOversize;
	uint32_t RxRecycled;
	uint32_t RxExhaustions;
	uint32_t RxReloads;
	uint32_t TxSubmitted;
	uint32_t TxCompleted;
	uint32_t TxFailed;
	uint32_t QueueRetries;
	uint32_t RxRestarts;
} WifiMacPacketStats_t;

bool WifiMacPacketInit(const WifiMacPacketCfg_t *pCfg);
bool WifiMacPacketChannel(uint8_t Channel);
// CCMP input includes the IV and plaintext, but excludes the hardware MIC/FCS.
// Raw packet-test frames retain the existing complete-MPDU form. Rate is a
// DSSS, CCK, OFDM or HT MCS 0 to 7 code, either guard interval (HT: one frame
// without A-MPDU, 20 MHz); the frame's duration field must match it
// (WifiMacAckDuration).
// Aifsn: slots waited after SIFS once the medium is free, 1 to 15 (2 for
// DCF, the WMM value of the access category otherwise). Backoff: slots waited
// after that, 0 to 1023; the caller draws it from its contention window. The
// MAC sends the frame once. A frame without ACK is reported as failed,
// completion reason 5 in bits 15:12 of the result, and the caller sends it
// again. A block ack request (20 bytes, frame control 0x84) is answered with
// a block ack (WifiMacPacketBlockAck). A frame in the transmit memory is sent
// in place; any other frame is copied, up to 2048 bytes with the FCS or MIC.
bool WifiMacPacketTx(uint8_t *pFrame, size_t Length, bool bAckRequested, bool bCcmp,
	WIFI_MAC_RATE Rate, unsigned Backoff, unsigned Aifsn);
// Sends Count MPDUs, 2 to WIFI_MAC_AMPDU_COUNT, as one A-MPDU at an HT Rate:
// QoS data of one TID with normal ack policy, to one receiver that has a
// block ack agreement for them, in sequence number order, all with CCMP by
// the MAC or all without it, no longer than WifiMacAmpduLimit(Rate)
// (WifiMacAmpduLength). Each duration field holds
// WifiMacBlockAckDuration(Rate). Spacing: smallest subframe of the receiver
// at Rate (WifiMacAmpduSpacing). Backoff and Aifsn as WifiMacPacketTx. The
// receiver answers with a block ack: result 0 when it came, then
// WifiMacPacketBlockAck. A missing block ack is reported as a missing ACK,
// completion reason 5. The MPDUs are sent in place from the transmit memory.
bool WifiMacPacketTxAmpdu(const WifiMacMpdu_t *pMpdu, unsigned Count, bool bCcmp, WIFI_MAC_RATE Rate,
	unsigned Backoff, unsigned Aifsn, unsigned Spacing);
// Block ack that answered the last A-MPDU or block ack request, read when its
// completion reported result 0: starting sequence number, and bit n set when
// the MPDU of sequence number Ssn + n was received. False if the last
// transmission was not answered with a block ack.
bool WifiMacPacketBlockAck(uint16_t *pSsn, uint64_t *pBitmap);
// The transmit memory and its size, WIFI_MAC_TX_QUEUE_BYTES, 4-byte aligned
uint8_t *WifiMacPacketTxMemory(size_t *pSize);
// Protection, as asked by the ERP element of the AP: with bOn, each frame or
// A-MPDU at an OFDM or HT rate goes after an RTS at Rate and the CTS of the
// receiver, so that DSSS stations hear the exchange. Rate: a DSSS or CCK code
// (0 to 7). False, and protection off, for any other rate. Off at the start
// of the engine.
bool WifiMacPacketProtection(bool bOn, WIFI_MAC_RATE Rate);
// Stage keys on interface 0. The foreground MAC owner installs them between
// transfers, discards old RX DMA data and reports readiness after readback.
bool WifiMacPacketKey(bool bPairwise, unsigned Index, const uint8_t *pKey, const uint8_t *pBssid);
bool WifiMacPacketKeysReady(void);
void WifiMacPacketKeysClear(void);
void WifiMacPacketCheckStatus(void);
void WifiMacPacketProcess(void);
bool WifiMacPacketBusy(void);
bool WifiMacPacketOwned(void);
bool WifiMacPacketStation(const uint8_t *pBssid);
// Block ack agreement Index, 0 to 3, for received QoS data of TID from pPeer,
// window from sequence number Ssn. The MAC then answers the A-MPDUs and block
// ack requests of the agreement with a block ack; the frames still arrive one
// by one, in the order received. Starting a started agreement replaces it.
bool WifiMacPacketBlockAckStart(unsigned Index, const uint8_t *pPeer, unsigned Tid, uint16_t Ssn);
void WifiMacPacketBlockAckEnd(unsigned Index);
void WifiMacPacketHoldRx(bool bHold);
bool WifiMacPacketPowerOff(void);
void WifiMacPacketDump(const char *pStage);
const WifiMacPacketStats_t *WifiMacPacketStats(void);
uint32_t WifiMacPacketCycles(void);

#endif
