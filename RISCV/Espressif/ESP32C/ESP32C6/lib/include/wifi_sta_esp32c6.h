/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026, I-SYST inc.
 * Private cooperating parts of the C6 station. One foreground owner.
 */
#ifndef __WIFI_STA_ESP32C6_H__
#define __WIFI_STA_ESP32C6_H__
#include "wifi_station_esp32c6.h"
#include "wifi_wpa_esp32c6.h"
#include "wifi_mac_packet_esp32c6.h"

bool Esp32WifiCountry(const char *pCountry);
void Esp32WifiStaProcess(void);
bool Esp32WifiStaPending(void);
bool Esp32WifiTimerDue(void);
void Esp32WifiStaFail(uint16_t Reason);
bool Esp32WifiStaAuthorized(void);
bool Esp32WifiStaAssociated(void);
bool Esp32WifiStaAuthorize(void);
void Esp32WifiStaManagement(const uint8_t *pFrame, size_t Length, bool Protected);
void Esp32WifiStaUnprotected(void);
int Esp32WifiStaBegin(const Esp32WifiNetworkCfg_t *pCfg);
int Esp32WifiStaScan(void);
int Esp32WifiStaScanResults(WifiScanResult_t *pRecords, uint16_t *pCount);

void Esp32WifiFrameInit(const Esp32WifiOsi_t *pOsi, const Esp32WifiCrypto_t *pCrypto,
	const uint8_t *pMac, const uint8_t *pBssid, bool Pmf);
void Esp32WifiFrameClear(void);
void Esp32WifiFrameRx(const WifiMacRxView_t *pView);
void Esp32WifiFrameTxDone(uint32_t Result, bool Ack);
void Esp32WifiFrameProcess(void);
void Esp32WifiFrameReport(void);
bool Esp32WifiFramePending(void);
bool Esp32WifiFrameKeysReady(void);
int Esp32WifiFrameKey(bool Pairwise, unsigned Index, const uint8_t *pKey,
	const uint8_t *pSeq, size_t SeqLen);
int Esp32WifiFrameIgtk(unsigned Index, const uint8_t *pKey, const uint8_t *pSeq);
int Esp32WifiFrameSend(const uint8_t *pData, size_t Length, bool Eapol);
bool Esp32WifiFrameManagement(uint8_t Subtype, const uint8_t *pBody, size_t Length,
	bool Protect);
void Esp32WifiReceive(const uint8_t *pData, uint16_t Length);
void Esp32WifiReceiveReport(void);

void Esp32WifiSupplicantOwner(const Esp32WifiOsi_t *pOsi);
bool Esp32WifiSupplicantBegin(const Esp32WifiOsi_t *pOsi,
	const Esp32WifiNetworkCfg_t *pCfg, const uint8_t *pBssid,
	const uint8_t *pRsn, size_t Length, bool Pmf, bool Sha256);
void Esp32WifiSupplicantDisconnect(uint8_t Reason);
void Esp32WifiSupplicantRx(const uint8_t *pSource, const uint8_t *pData, size_t Length);
void Esp32WifiSupplicantTx(uint8_t *pData, size_t Length, bool Failed);
void Esp32WifiSupplicantAssociated(const uint8_t *pBssid, const uint8_t *pBody, size_t Length);
const uint8_t *Esp32WifiSupplicantIe(size_t *pLength);
#endif
