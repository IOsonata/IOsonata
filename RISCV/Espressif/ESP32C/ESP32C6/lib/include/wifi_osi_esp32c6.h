/**-------------------------------------------------------------------------
@file	wifi_osi_esp32c6.h

@brief	ESP32-C6 Wi-Fi station time, random bytes, notifications and processing.

@author	Hoang Nguyen Hoan
@date	Dec. 17, 2026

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

#ifndef __WIFI_OSI_ESP32C6_H__
#define __WIFI_OSI_ESP32C6_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Read microseconds from the SYSTIMER counter already running after SystemInit.
// No Timer device, trigger or interrupt is allocated for elapsed-time checks.
int64_t Esp32WifiTime(void);

// Size random bytes of the radio, the key exchange nonces among them: the RNG
// data register sampled once every 16 us, timed with SYSTIMER. The RNG clock
// is turned on for the sampling, its prior state and the other clock bits
// kept. The PHY must be running for RF entropy; the SAR entropy source is not
// used. Returns 0, or -1 for a null buffer with a nonzero Size. No timer,
// radio or interrupt is claimed.
int Esp32WifiRandom(uint8_t *pData, size_t Size);

typedef void (*Esp32WifiNotifyHandler_t)(int32_t Event, const void *pData,
										 size_t Size, void *pContext);

// Bind the station's notification receiver. Esp32WifiNotifyPost, declared in
// wifi_station_esp32c6.h with the event data type, copies the
// event data into one of eight fixed records and queues delivery through
// WifiEvtQue. Posting and delivery belong to the same foreground owner, never
// an interrupt. No handler runs within the post call. Event is a WIFI_EVT.
// Data is a WifiEvtData_t, or nullptr for an event without data, and is valid
// only during Handler.
bool Esp32WifiNotifyInit(Esp32WifiNotifyHandler_t Handler, void *pContext);

// The station checks for lost events: 0 = ready, -1 = uninitialized,
// -3 = notification storage exhausted.
// Faults stay recorded until shutdown and initialization.
int32_t Esp32WifiNotifyStatus(void);

// Run only after station calls have returned. Deliver at most the records
// present on entry; true means more remain. The handler owns station state
// and calls Esp32WifiLink as needed.
bool Esp32WifiNotifyProcess(void);
void Esp32WifiNotifyCheckStatus(void);

// After stopping the station, discard pending notifications. Refuse while a
// handler runs. A queued delivery must drain before reinitializing; it
// becomes harmless after shutdown and does not retain the old context.
bool Esp32WifiNotifyShutdown(void);

// Run bounded MAC and station work on the foreground owner.
// Returns whether another dispatch is needed. Called by WifiCheckStatus and
// by the frame interface during synchronous IP socket waits. It never drains
// unrelated application events or delivers public station notifications inline.
bool Esp32WifiProcess(void);

#endif // __WIFI_OSI_ESP32C6_H__
