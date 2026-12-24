/**-------------------------------------------------------------------------
@file	system_modem_esp32c6.h

@brief	ESP32-C6 family (C6, C61, C5) System Core modem clock, reset and SRAM access functions.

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
#ifndef __SYSTEM_MODEM_ESP32C6_H__
#define __SYSTEM_MODEM_ESP32C6_H__

#include <stdint.h>
#include <stdbool.h>
#include "system_modem_esp32.h"

#ifdef __cplusplus
extern "C" {
#endif

// C6 System Core services used during foreground modem startup.
uint32_t Esp32C6Revision(void);
bool Esp32C6ModemRamEnable(uintptr_t Start, uint32_t Size);
void Esp32C6ModemRamDisable(void);
void Esp32C6ModemCalibrationEnd(void);
void Esp32C6ModemReset(bool ColdStart);

// Wi-Fi has separate MAC/baseband and PHY requests. Shared modem clocks
// remain held until Bluetooth and both Wi-Fi requests have been released.
// The MAC request includes WIFIPWR; it does not start a timeout timer.
// Calls are serialized by the foreground radio owner; no IRQ masking is used.
void Esp32C6WifiPhyClockEnable(void);
void Esp32C6WifiPhyClockDisable(void);
void Esp32C6WifiPhyCalibrationEnd(void);
void Esp32C6WifiClockEnable(void);
void Esp32C6WifiClockDisable(void);
void Esp32C6WifiReset(void);

#ifdef __cplusplus
}
#endif

#endif // __SYSTEM_MODEM_ESP32C6_H__
