/**-------------------------------------------------------------------------
@file	phy_esp32.h

@brief	Shared ESP32 radio RF calibration, lifetime and crystal reference.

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

#ifndef __PHY_ESP32_H__
#define __PHY_ESP32_H__

#include <stdint.h>

// Crystal frequency in MHz from the configured oscillator, 0 when the high
// frequency source is not a crystal. The C6 libphy.a calls it by this name.
extern "C" int rtc_clk_xtal_freq_get(void);

// The controller holds its System Core radio clocks before Enable and until
// after Disable. All radio startup/shutdown calls share the foreground owner.
// Calibrate once while any controller holds the RF. The last Disable closes
// the RF before that controller releases its clocks.
void Esp32PhyEnable(void);
int Esp32PhyCalibrate(void);
void Esp32PhyDisable(void);

// True while a controller holds the RF and the PHY is calibrated. The radio
// random number sampler gives RF entropy only then.
bool Esp32PhyRunning(void);

// Factory MAC from eFuse, most significant byte first. The Bluetooth and
// Wi-Fi addresses are derived from it.
void Esp32PhyMac(uint8_t *pMac);

#endif // __PHY_ESP32_H__
