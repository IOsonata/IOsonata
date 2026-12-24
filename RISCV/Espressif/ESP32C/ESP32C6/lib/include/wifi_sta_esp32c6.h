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
// Rate of the data frames the station sends now, in bits per second
uint32_t Esp32WifiFrameRate(void);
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
