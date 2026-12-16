/**-------------------------------------------------------------------------
@file	bt_hci_esp32.h

@brief	ESP32 controller transport functions shared by the C3 and C6 ports.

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
#ifndef __BT_HCI_ESP32_H__
#define __BT_HCI_ESP32_H__

#include "bluetooth/bt_hci_ctlr.h"

// One chip implementation is selected by the managed library project.
// These functions keep the vendor transport below the common controller.
bool Esp32BtControllerInUse(void);
int Esp32BtControllerStart(BtHciCtlrDev_t *pDev, const BtHciCtlrCfg_t *pCfg);
void Esp32BtControllerStop(void);
size_t Esp32BtControllerSend(bool bCommand, const uint8_t *pData, size_t Len);
void Esp32BtControllerProcess(void);
void Esp32BtControllerCheckStatus(void);

// Vendor callbacks deliver complete HCI packets without the H4 type byte.
int Esp32BtHciReceive(bool bEvent, uint8_t *pData, size_t Len);

#endif // __BT_HCI_ESP32_H__
