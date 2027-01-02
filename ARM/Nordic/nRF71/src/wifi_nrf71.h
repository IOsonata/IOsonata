/**-------------------------------------------------------------------------
@file	wifi_nrf71.h

@brief	nRF71 station and frame transfer functions.

@author	Hoang Nguyen Hoan
@date	Jan. 2, 2027

@license

MIT License

Copyright (c) 2027, I-SYST inc., all rights reserved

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
#ifndef __WIFI_NRF71_H__
#define __WIFI_NRF71_H__

#include "net/wifi.h"
#include "net/wifi_wpa.h"
#include "wifi_ipc_nrf71.h"

bool nRF71WifiKeyLoad(WIFI_WPA_KEY_TYPE Type, uint8_t Id, const uint8_t *pKey);
bool nRF71WifiFrameInit(WifiDev_t *pDev, WifiWpaDev_t *pWpa, const uint8_t *pBssid);
void nRF71WifiFrameStop(void);
void nRF71WifiFrameNotify(DEVINTRF_EVT Event);
bool nRF71WifiFrameTx(WifiWpaDev_t *pWpa, const uint8_t *pData, size_t Len);
bool nRF71WifiFrameDone(const uint8_t *pData, uint32_t Len);
void nRF71WifiFrameRx(uint32_t Id, uint32_t Len, uint8_t Type, uint8_t HeaderLen);
void nRF71WifiWpaStatus(void);

#endif // __WIFI_NRF71_H__
