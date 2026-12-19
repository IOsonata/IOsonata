/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026, I-SYST inc.
 * Private declarations for the pinned C6 WPA source folder.
 */
#ifndef IOSONATA_WPA_WIFI_H
#define IOSONATA_WPA_WIFI_H
#include "esp_err.h"
#include "esp_wifi_types.h"
esp_err_t esp_wifi_get_config(wifi_interface_t Interface, wifi_config_t *pConfig);
esp_err_t esp_wifi_internal_tx(wifi_interface_t Interface, void *pBuffer, uint16_t Length);
#endif
