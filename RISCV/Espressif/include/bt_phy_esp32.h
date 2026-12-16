/**-------------------------------------------------------------------------
@file	bt_phy_esp32.h

@brief	ESP32 Bluetooth radio PHY power, calibration, address and version.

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
#ifndef __BT_PHY_ESP32_H__
#define __BT_PHY_ESP32_H__

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Power and clock the radio. Counted, each call pairs with Esp32BtPhyDisable.
bool Esp32BtPhyEnable(void);
// Calibrate the RF once after power up. 0 on success.
int Esp32BtPhyCalibrate(void);
void Esp32BtPhyDisable(void);
// Bluetooth public address, least significant byte first.
void Esp32BtPhyAddress(uint8_t *pAddr);
// Version string of the Espressif PHY library
const char *Esp32BtPhyVersion(void);

#ifdef __cplusplus
}
#endif

#endif // __BT_PHY_ESP32_H__
