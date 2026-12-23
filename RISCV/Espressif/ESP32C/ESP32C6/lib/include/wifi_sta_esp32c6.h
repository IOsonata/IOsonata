/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026, I-SYST inc.
 * Private cooperating parts of the C6 station. One foreground owner.
 */
#ifndef __WIFI_STA_ESP32C6_H__
#define __WIFI_STA_ESP32C6_H__
#include "crypto/icrypto.h"
#include "wifi_station_esp32c6.h"
#include "wifi_mac_packet_esp32c6.h"

bool Esp32WifiCountry(const char *pCountry);
void Esp32WifiStaProcess(void);
bool Esp32WifiStaPending(void);
void Esp32WifiStaFail(uint16_t Reason);
bool Esp32WifiStaAuthorized(void);
bool Esp32WifiStaAssociated(void);
void Esp32WifiStaManagement(const uint8_t *pFrame, size_t Length, bool Protected);
void Esp32WifiStaUnprotected(void);
void Esp32WifiStaEapol(const uint8_t *pData, size_t Length);
void Esp32WifiStaEapolDone(const uint8_t *pData, size_t Length, bool Failed);

// Rates and BasicRates: rates of the AP, bit (1 << WIFI_MAC_RATE). ShortPreamble:
// short preamble bit of the AP capability. Erp: ERP element of the AP, zero if
// none. With Use_Protection (bit 1) OFDM and HT frames go after an RTS at the
// highest DSSS or CCK basic rate; with Barker_Preamble_Mode (bit 2) DSSS and
// CCK use the long preamble.
void Esp32WifiFrameInit(MacEngine *pMacEngine, const uint8_t *pMac, const uint8_t *pBssid, bool Pmf,
	uint16_t Rates, uint16_t BasicRates, bool ShortPreamble, uint8_t Erp);
// Association accepted. Qos: WMM, data frames are QoS data. HtMcs: MCS 0 to
// 7 of the AP (bit n for MCS n) for an HT association, zero otherwise; HT
// needs Qos. Data frames then use these MCS in place of the OFDM rates.
// ShortGi: the AP receives the short guard interval at 20 MHz; the MCS then
// use it. AmpduParams: A-MPDU parameters of the AP HT Capabilities element,
// the longest A-MPDU it receives in bits 1:0 and its minimum MPDU start
// spacing in bits 4:2.
void Esp32WifiFrameAssociated(bool Qos, uint8_t HtMcs, bool ShortGi, uint8_t AmpduParams);
// WMM Parameter element of the AP, at least 24 bytes after the element ID
// and length, from the association response or a beacon. On a WMM
// association, data frames take its AC_BE AIFSN and contention window and
// management frames its AC_VO ones.
void Esp32WifiFrameWmm(const uint8_t *pElement);
// ERP element of a beacon of the AP
void Esp32WifiFrameErp(uint8_t Erp);
// Block ack agreement asked by the AP for its QoS data of TID 0 to 7, from
// sequence number Ssn, buffer size Size (zero: any). Returns the buffer size
// of the agreement, zero when refused: no HT association, or no agreement
// free. An agreement already made for the TID is replaced.
unsigned Esp32WifiFrameBlockAck(unsigned Tid, uint16_t Ssn, unsigned Size);
// End of the agreement of TID: its kept frames go to the station first.
// False if there is none.
bool Esp32WifiFrameBlockAckEnd(unsigned Tid);
// ADDBA response of the AP to the request of the station for its QoS data:
// dialog token, status and block ack parameters. Returns the buffer size of
// the agreement, 0 if refused, -1 if the response is not for the request of
// the station.
int Esp32WifiFrameBlockAckReply(uint8_t Token, uint16_t Status, uint16_t Params);
// The AP ends the agreement for the QoS data of TID that the station sends.
// False if there is none.
bool Esp32WifiFrameBlockAckSentEnd(unsigned Tid);
// Counters of the station from the association, for the console.
// Detail: the first ESP32_WIFI_AMPDU_DETAIL A-MPDUs, filled at completion.
#define ESP32_WIFI_AMPDU_DETAIL 6
// A-MPDUs longer than this are counted for the console check of long
// A-MPDUs: the longest the station sent before it took the vendor limit at
// the rate (WifiMacAmpduLimit)
#define ESP32_WIFI_AMPDU_CHECK 8000
typedef struct {
	uint16_t Start;			// Sequence number of the first MPDU
	uint16_t Count;			// MPDUs, zero until the A-MPDU completed
	uint32_t Result;		// Completion result of the MAC
	uint16_t Ssn;			// Block ack: starting sequence number
	bool bAnswered;			// A block ack came
	uint64_t Bitmap;		// Block ack: bit n for Ssn + n
} Esp32WifiAmpduDetail_t;
typedef struct {
	uint32_t Sent;			// Transmissions of one frame, block ack requests excluded
	uint32_t Refused;		// Frames refused, transmit queue full
	uint32_t Ampdu;			// A-MPDUs sent
	uint32_t AmpduMpdu;		// MPDUs in them
	uint32_t AmpduAcked;	// MPDUs in a block ack
	uint32_t AmpduMissed;	// A-MPDUs without a block ack
	uint32_t Bar;			// Block ack requests sent
	uint32_t GivenUp;		// Frames given up after their last transmission
	// Two or more data frames waiting on the agreement, sent alone because:
	uint32_t AloneRate;		// the rate of the first one is not HT
	uint32_t AloneWindow;	// the first one is outside the agreement window
	uint32_t AloneEnd;		// the first one is the last block of the queue memory
	uint32_t AloneOther;	// the second one cannot join (kind, window or length)
	uint32_t TxData;		// Frames taken from the IP layer
	uint32_t RxData;		// Frames given to the IP layer
	uint32_t RxOld;			// QoS data before the receive window, dropped
	uint32_t RxRepeat;		// QoS data already kept in the window, dropped
	uint32_t RxReplay;		// Packet number not above the last one, dropped
	uint32_t RxHeld;		// Frames for IP kept while the queue had no room for a reply
	uint32_t TxWait;		// Frames from IP that waited for room in the queue
	uint32_t TxWaitFull;	// Of them, no room at the end of the wait: refused
	uint32_t AmpduLong;		// A-MPDUs longer than ESP32_WIFI_AMPDU_CHECK
	uint32_t AmpduLongFull;	// Of them, every MPDU in the block ack
	uint16_t Window;		// Window start and sequence number of the first frame,
	uint16_t First;			// at the last AloneWindow
	uint8_t Rate;			// WIFI_MAC_RATE of the last data frame sent
	Esp32WifiAmpduDetail_t Detail[ESP32_WIFI_AMPDU_DETAIL];
} Esp32WifiFrameStats_t;
const Esp32WifiFrameStats_t *Esp32WifiFrameStats(void);
void Esp32WifiFrameClear(void);
void Esp32WifiFrameRx(const WifiMacRxView_t *pView);
void Esp32WifiFrameTxDone(uint32_t Result, bool Ack);
void Esp32WifiFrameProcess(void);
bool Esp32WifiFramePending(void);
bool Esp32WifiFrameKeysReady(void);
int Esp32WifiFrameKey(bool Pairwise, unsigned Index, const uint8_t *pKey,
	const uint8_t *pSeq, size_t SeqLen);
int Esp32WifiFrameIgtk(unsigned Index, const uint8_t *pKey, const uint8_t *pSeq);
int Esp32WifiFrameSend(const uint8_t *pData, size_t Length, bool Eapol);
// Room in the transmit queue for a data frame from IP. Data frames leave the
// last block for EAPOL.
bool Esp32WifiFrameTxRoom(void);
// Waits up to TimeoutUs for room for a data frame while a transmission is in
// the MAC: its completion in the MAC interrupt frees blocks. Returns at once
// when nothing is in the MAC, as when the frames wait for keys or for the
// supplicant. True when there is room.
bool Esp32WifiFrameTxWait(uint32_t TimeoutUs);
// A frame for IP is kept by the interface until a data frame fits in the
// transmit queue: counted once per frame
void Esp32WifiFrameRxHeld(void);
bool Esp32WifiFrameManagement(uint8_t Subtype, const uint8_t *pBody, size_t Length,
	bool Protect);
// One frame for IP: destination and source addresses, then Length bytes of
// EtherType and data
void Esp32WifiReceive(const uint8_t *pDa, const uint8_t *pSa, const uint8_t *pData, uint16_t Length);
// Transmitter of the Wi-Fi interface, DevIntrf_t::bTxReady, taken and given
// back as UsbIntrf does. Esp32WifiTxTake: true when the caller now owns it.
// Esp32WifiTxIdle: the owner gives it back; with bEmpty the transmit queue is
// empty and DEVINTRF_EVT_TX_FIFO_EMPTY is reported. Both may run in the MAC
// interrupt.
bool Esp32WifiTxTake(void);
void Esp32WifiTxIdle(bool bEmpty);
// Frames left the transmit queue, also in the MAC interrupt: a frame kept for
// IP while the queue had no room is reported again with DEVINTRF_EVT_RX_DATA
void Esp32WifiTxFreed(void);

#endif
