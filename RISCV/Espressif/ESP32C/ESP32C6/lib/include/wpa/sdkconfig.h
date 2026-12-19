/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026, I-SYST inc.
 * Private build selection for the pinned WPA2-Personal supplicant sources.
 * This is not an application configuration or a Kconfig-generated file.
 */
#ifndef IOSONATA_WPA_CONFIG_H
#define IOSONATA_WPA_CONFIG_H
#define ESP_PLATFORM 1
#define ESP_SUPPLICANT 1
#define ESPRESSIF_USE 1
#define CONFIG_SOC_WIFI_ENABLED 1
#define CONFIG_IDF_TARGET_ESP32C6 1
#define CONFIG_SHA256 1
#define IEEE8021X_EAPOL 1
#define CONFIG_IEEE80211W 1
#define CONFIG_NEWLIB_NANO_FORMAT 1
#define CONFIG_ESP_WIFI_DEBUG_PRINT 1
#include "wpa_port.h"
#endif
