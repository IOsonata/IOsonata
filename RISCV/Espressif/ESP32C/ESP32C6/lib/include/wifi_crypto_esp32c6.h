/**-------------------------------------------------------------------------
@file	wifi_crypto_esp32c6.h

@brief	ESP32-C6 Wi-Fi crypto callback adapter.

@author	Hoang Nguyen Hoan
@date	Dec. 19, 2026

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

#ifndef __WIFI_CRYPTO_ESP32C6_H__
#define __WIFI_CRYPTO_ESP32C6_H__

#include "wifi_osi_esp32c6.h"

// Private vendor ABI, not the public Wi-Fi configuration. ESP-IDF v5.5.1
// esp_wifi_crypto_types.h, Copyright 2015-2025 Espressif Systems (Shanghai)
// CO LTD, Apache-2.0; see RISCV/Espressif/LICENSE-wifi-osi.txt.
typedef struct {
	uint32_t Size;
	uint32_t Version;
	int (*HmacSha256)(const uint8_t *, int, int, const uint8_t *[], const int *, uint8_t *);
	int (*Pbkdf2Sha1)(const char *, const char *, unsigned, int, uint8_t *, unsigned);
	int (*AesEncrypt)(const uint8_t *, const uint8_t *, uint8_t *, int);
	int (*AesDecrypt)(const uint8_t *, const uint8_t *, uint8_t *, int);
	int (*Omac)(const uint8_t *, const uint8_t *, size_t, uint8_t *);
	uint8_t *(*CcmpDecrypt)(const uint8_t *, const uint8_t *, const uint8_t *, size_t, size_t *, bool);
	uint8_t *(*CcmpEncrypt)(const uint8_t *, uint8_t *, size_t, size_t, uint8_t *, int, size_t *);
	int (*Gmac)(const uint8_t *, size_t, const uint8_t *, size_t, const uint8_t *, size_t, uint8_t *);
	int (*Sha256)(size_t, const uint8_t *[], const size_t *, uint8_t *);
} Esp32WifiCrypto_t;

// One foreground owner. Uses the normal Crypto object and the station's fixed
// memory pools. No entropy or timer ownership is acquired here. OS callbacks
// and pool storage must remain alive until the vendor stops and releases all
// returned CCMP buffers through the same OS free callback.
bool Esp32WifiCryptoInit(Esp32WifiCrypto_t *pFuncs, const Esp32WifiOsi_t *pOsi);
void Esp32WifiCryptoShutdown(void);

// AES callbacks use AES-128 CBC in place, leaving the caller's IV unchanged.
// GMAC supports AES-128 with a 12-byte nonce. CCMP uses an 8-byte MIC; ESP-NOW
// and protocol-version-1 frames are unsupported. Replay/PN management belongs
// to the vendor MAC/supplicant, not to these primitive callbacks.
// CcmpEncrypt follows the pinned vendor ABI: Frame has an 8-byte reserved gap
// after HdrLen, and Len excludes that gap. Its returned frame includes it and
// the MIC. PN is six bytes, most significant first. CcmpDecrypt receives the
// complete 802.11 header separately and Data = CCMP header + ciphertext + MIC.

#endif
