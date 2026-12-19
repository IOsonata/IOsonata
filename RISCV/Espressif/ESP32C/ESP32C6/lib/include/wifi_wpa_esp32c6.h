/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026, I-SYST inc.
 * Private C6 WPA2 station integration. One foreground owner, as for Wi-Fi.
 */
#ifndef __WIFI_WPA_ESP32C6_H__
#define __WIFI_WPA_ESP32C6_H__

#include "wifi_crypto_esp32c6.h"

// Initialize after the vendor core, before station mode/start. The pinned
// archive owns and frees the callback table through the existing OS pools.
// Shutdown runs after radio stop, before vendor deinit. A failure retains
// callbacks and storage for retry. Neither function creates a task or timer.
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
struct __Esp32_Wifi_AccessPoint;
int Esp32WifiRequestConnect(const struct __Esp32_Wifi_Network *pCfg);
int Esp32WifiRequestDisconnect(void);
int Esp32WifiRequestScan(void);
int Esp32WifiRequestScanResults(struct __Esp32_Wifi_AccessPoint *pRecords, uint16_t *pCount);

#endif
