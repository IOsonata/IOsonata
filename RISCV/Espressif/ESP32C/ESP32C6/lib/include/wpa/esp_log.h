/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026, I-SYST inc.
 * Vendor logging declarations for the private WPA source folder.
 */
#ifndef IOSONATA_WPA_LOG_H
#define IOSONATA_WPA_LOG_H
#define ESP_LOG_ERROR 1
#define ESP_LOG_WARN 2
#define ESP_LOG_INFO 3
#define ESP_LOG_DEBUG 4
#define ESP_LOG_VERBOSE 5
void Esp32WpaLog(int Level, const char *pFormat, ...);
#define ESP_LOG_LEVEL_LOCAL(level, tag, fmt, ...) do { if ((level) <= ESP_LOG_INFO) Esp32WpaLog(level, fmt, ##__VA_ARGS__); } while (0)
#define ESP_LOGE(tag, fmt, ...) ESP_LOG_LEVEL_LOCAL(ESP_LOG_ERROR, tag, fmt, ##__VA_ARGS__)
#endif
