/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026, I-SYST inc.
 * Private C6 WPA2 station integration. One foreground owner, as for Wi-Fi.
 */
#ifndef __WIFI_WPA_ESP32C6_H__
#define __WIFI_WPA_ESP32C6_H__

#include "wifi_crypto_esp32c6.h"

// Bind the existing foreground/pool/crypto services before association.
// The native driver adapter owns the callback table allocated by this module.
// Shutdown runs after radio producers stop and releases supplicant allocations.
int Esp32WifiWpaInit(const Esp32WifiOsi_t *pOsi, const Esp32WifiCrypto_t *pCrypto);
int Esp32WifiWpaShutdown(void);
int Esp32WifiWpaStatus(void);

// Internal cooperating adapters. No application or shared driver uses these.
bool Esp32WpaOsInit(const Esp32WifiOsi_t *pOsi);
bool Esp32WpaOsShutdown(void);
bool Esp32WpaCryptoInit(const Esp32WifiCrypto_t *pCrypto);
void Esp32WpaCryptoShutdown(void);
void Esp32WpaFault(int Error);

struct __Esp32_Wifi_Network;
struct __Wifi_Scan_Result;
int Esp32WifiRequestConnect(const struct __Esp32_Wifi_Network *pCfg);
int Esp32WifiRequestScan(void);
int Esp32WifiRequestScanResults(struct __Wifi_Scan_Result *pRecords, uint16_t *pCount);

#endif
