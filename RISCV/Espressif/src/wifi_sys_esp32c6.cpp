/**-------------------------------------------------------------------------
@file	wifi_sys_esp32c6.cpp

@brief	ESP32-C6 Wi-Fi radio random bytes.

@author	Hoang Nguyen Hoan
@date	Dec. 18, 2026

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

#if defined(ESP32C3)
#include "rng_esp32c3.h"
#else
#include "rng_esp32c6.h"
#endif
#include "wifi_osi_esp32c6.h"

// The C3 RNG data is in SYSCON and its clock is bit 15 of SYSCON WIFI_CLK_EN
// (ESP-IDF SYSTEM_WIFI_CLK_RNG_EN).
#if defined(ESP32C3)
#define WIFI_RNG_CLOCK (*(volatile uint32_t *)0x60026014U)
#define WIFI_RNG_CLOCK_EN (1U << 15)
#define WIFI_RNG_BYTE() ((uint8_t)Esp32C3RngWord())
#else
#define WIFI_RNG_CLOCK (*(volatile uint32_t *)0x600B2800U)
#define WIFI_RNG_CLOCK_EN (1U << 24)
#define WIFI_RNG_BYTE() Esp32C6RngByte()
#endif
#define WIFI_TIME_MASK ((1ULL << 48) - 1U)

int Esp32WifiRandom(uint8_t *pData, size_t Size)
{
	uint32_t clock;
	uint64_t start;
	size_t i;

	if (Size && pData == nullptr)
	{
		return -1;
	}
	if (Size == 0)
	{
		return 0;
	}
	clock = WIFI_RNG_CLOCK & WIFI_RNG_CLOCK_EN;
	WIFI_RNG_CLOCK |= WIFI_RNG_CLOCK_EN;
	// C6 provides one new random byte per sample. Match the radio adapter's
	// 16 us minimum interval, measured by the running SYSTIMER. The PHY must
	// be active for RF entropy; do not enable the SAR entropy source while
	// Wi-Fi owns the analog hardware. No ADC, timer device or IRQ is changed.
	for (i = 0; i < Size; i++)
	{
		start = Esp32WifiTime();
		while ((((uint64_t)Esp32WifiTime() - start) & WIFI_TIME_MASK) < 16U)
		{
		}
		pData[i] = WIFI_RNG_BYTE();
	}
	WIFI_RNG_CLOCK = (WIFI_RNG_CLOCK & ~WIFI_RNG_CLOCK_EN) | clock;

	return 0;
}
