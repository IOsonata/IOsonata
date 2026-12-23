/**-------------------------------------------------------------------------
@file	wifi_esp32c6.h

@brief	ESP32-C6 Wi-Fi station frame transfers.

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

#ifndef __WIFI_ESP32C6_H__
#define __WIFI_ESP32C6_H__

#include "net/net_intrf.h"

// Private to the station driver. Use a zero-initialized device.
// Attach after radio startup, before IpInit. The RX callback is the only
// producer. Serialize it with link transitions, reset and enable changes.
// Serialize association changes and shutdown with foreground IP processing.
// Stop IP and quiesce radio callbacks before detaching the frame interface.
// EvtCB gets DEVINTRF_EVT_STATECHG in the foreground, DEVINTRF_EVT_RX_DATA in
// the foreground for a received frame and in the MAC interrupt for a frame
// kept while the transmit queue had no room, and DEVINTRF_EVT_TX_FIFO_EMPTY in
// the MAC interrupt. Read and send frames from the foreground.
bool Esp32WifiAttach(NetIntrfDev_t *pDev, DevIntrfEvtHandler_t EvtCB);
void Esp32WifiLink(NetIntrfDev_t *pDev, bool bAssociated);
bool Esp32WifiDetach(NetIntrfDev_t *pDev);

#endif
