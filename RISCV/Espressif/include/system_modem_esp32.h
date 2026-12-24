/**-------------------------------------------------------------------------
@file	system_modem_esp32.h

@brief	ESP32 System Core radio domain power and clock functions.

@author	Hoang Nguyen Hoan
@date	Dec. 16, 2026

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
#ifndef __SYSTEM_MODEM_ESP32_H__
#define __SYSTEM_MODEM_ESP32_H__

#ifdef __cplusplus
extern "C" {
#endif

// Radio domain power, clocks and reset, implemented by each chip's System
// Core. The PHY is the caller and counts its users, so the two calls come
// in pairs. Disable restores the state saved by Enable.
void Esp32ModemClockEnable(void);
void Esp32ModemClockDisable(void);
// Wi-Fi has separate MAC/baseband and PHY requests. Shared modem clocks
// remain held until Bluetooth and both Wi-Fi requests have been released.
// Calls are serialized by the foreground radio owner; no IRQ masking is used.
void Esp32WifiPhyClockEnable(void);
void Esp32WifiPhyClockDisable(void);
void Esp32WifiClockEnable(void);
void Esp32WifiClockDisable(void);
void Esp32WifiReset(void);

#ifdef __cplusplus
}
#endif

#endif // __SYSTEM_MODEM_ESP32_H__
