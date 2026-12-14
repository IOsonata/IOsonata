/**-------------------------------------------------------------------------
@file	esp32_bt_hci.h

@brief	Packet transfer between the ESP32-C3 VHCI callbacks and IOsonata H4.

@author	IOsonata contributors
@date	Dec. 2026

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
#ifndef IOSONATA_ESP32_BT_HCI_H
#define IOSONATA_ESP32_BT_HCI_H

#include "bluetooth/bt_hci_h4.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Controller callbacks deliver one complete event or ACL packet, excluding
 * its H4 type byte. The caller owns pData and may release it on return. */
int Esp32BtHciReceive(uint8_t Type, const uint8_t *pData, uint16_t Len);

/* Implemented by the selected chip's controller transport. */
bool Esp32BtHciRegister(void);
bool Esp32BtHciTxReady(void);
bool Esp32BtHciSend(const uint8_t *pPacket, uint16_t Len);

#ifdef __cplusplus
}
#endif

#endif
