/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026, I-SYST inc.
 * Supplicant diagnostics use the station logger. No packet or key dumps.
 */
#ifndef WPA_DEBUG_H
#define WPA_DEBUG_H
#include "esp_log.h"
#define MSG_ERROR ESP_LOG_ERROR
#define MSG_WARNING ESP_LOG_WARN
#define MSG_INFO ESP_LOG_INFO
#define MSG_DEBUG ESP_LOG_DEBUG
#define MSG_MSGDUMP ESP_LOG_VERBOSE
#define MSG_EXCESSIVE ESP_LOG_VERBOSE
#define wpa_printf(level, fmt, ...) ESP_LOG_LEVEL_LOCAL(level, "wpa", fmt, ##__VA_ARGS__)
#define wpa_dbg(ctx, level, fmt, ...) wpa_printf(level, fmt, ##__VA_ARGS__)
#define wpa_msg(ctx, level, fmt, ...) wpa_printf(level, fmt, ##__VA_ARGS__)
#define wpa_hexdump(...) do {} while (0)
#define wpa_hexdump_key(...) do {} while (0)
#define wpa_hexdump_ascii(...) do {} while (0)
#define wpa_hexdump_ascii_key(...) do {} while (0)
#define wpa_hexdump_buf(...) do {} while (0)
#define wpa_hexdump_buf_key(...) do {} while (0)
#define wpa_dump_mem(...) do {} while (0)
#define wpa_auth_logger(...) do {} while (0)
#define wpa_auth_vlogger(...) do {} while (0)
#endif
