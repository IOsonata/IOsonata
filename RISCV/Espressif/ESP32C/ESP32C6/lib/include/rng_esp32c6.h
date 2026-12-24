/**-------------------------------------------------------------------------
@file	rng_esp32c6.h

@brief	ESP32-C6, ESP32-C61 and ESP32-C5 RNG byte access shared by the radio and SAR entropy sources.

@author	Hoang Nguyen Hoan
@date	Dec. 14, 2026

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
#ifndef __RNG_ESP32C6_H__
#define __RNG_ESP32C6_H__

#include <stdint.h>

#ifndef ESP32_RNG_REG
#define ESP32_RNG_REG(Addr) (*(volatile uint32_t *)(uintptr_t)(Addr))
#endif
// ESP-IDF v5.5.1 wdev_reg.h: the C61 and C5 read the synchronized RNG data register.
#if defined(ESP32C61) || defined(ESP32C5)
#define RNG_DATA 0x600B2828U
#else
#define RNG_DATA 0x600B2808U
#endif

// The radio and SAR entropy sources use different sample intervals.
// Read only the new byte. The caller supplies the required pacing.
static inline uint8_t Esp32C6RngByte(void)
{
	return (uint8_t)ESP32_RNG_REG(RNG_DATA);
}

#endif // __RNG_ESP32C6_H__
