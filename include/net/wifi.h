/**-------------------------------------------------------------------------
@file	wifi.h

@brief	Wi-Fi foreground event scheduling.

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

#ifndef __WIFI_H__
#define __WIFI_H__

#include <stdint.h>
#include <stdbool.h>

/// Deferred Wi-Fi work. The owner calls Handler with the queued values.
typedef void (*WifiEvtQueHandler_t)(uint32_t EvtId, void *pCtx);

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief	Queue Wi-Fi work for its foreground owner.
 *
 * Called from radio interrupts and from the foreground. The weak default
 * queues through AppEvtHandlerQue for AppRun or the application's own loop.
 * An application may override this function to send the three values to
 * its Wi-Fi worker. The override must accept concurrent interrupt and
 * foreground producers, preserve FIFO order, and return without running
 * Handler. The worker calls Handler(EvtId, pCtx) after removing the entry.
 *
 * All station operations and deferred handlers belong to that same owner.
 * If Wi-Fi and IP share a network interface, keep their processing and
 * socket operations on that owner as well.
 *
 * @return	true - queued
 * 			false - refused; the caller retains the work for retry
 */
bool WifiEvtQue(uint32_t EvtId, void *pCtx, WifiEvtQueHandler_t Handler);

/// Retry Wi-Fi work refused by the event queue. This only queues work; it
/// does not run radio handlers. The default AppCheckStatus calls it when
/// linked. A custom AppCheckStatus must include it for Wi-Fi. An application
/// using its own Wi-Fi queue calls it on the owner after draining that queue
/// and before waiting. Startup and shutdown are serialized with that owner.
void WifiCheckStatus(void);

#ifdef __cplusplus
}
#endif

#endif
