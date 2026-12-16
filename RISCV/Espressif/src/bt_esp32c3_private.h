/**-------------------------------------------------------------------------
@file	bt_esp32c3_private.h

@brief	ESP32-C3 Bluetooth controller and PHY startup.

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

#ifndef IOSONATA_BT_ESP32C3_PRIVATE_H
#define IOSONATA_BT_ESP32C3_PRIVATE_H

#include <stdint.h>

bool Esp32C3ControllerStart(void);
void Esp32C3ControllerStop(void);
void Esp32C3ControllerProcess(void);
bool Esp32C3PhyEnable(void);
void Esp32C3PhyDisable(void);
int Esp32BtPhyInit(void);
int Esp32C3BtAddress(uint8_t *pAddr);

#endif
