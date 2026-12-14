/**-------------------------------------------------------------------------
@file	app_run.cpp

@brief	Bare metal main loop

AppRun runs the application event queue, checks subsystem status, and waits
for the next interrupt when no event remains. Every subsystem hands its
deferred work to that queue, so one loop serves all of them, first in first out.

@author	Hoang Nguyen Hoan
@date	Oct. 3, 2026

@license

MIT License

Copyright (c) 2026, I-SYST inc., all rights reserved

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is furnished
to do so, subject to the following conditions:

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
#include "app_evt_handler.h"

// Optional subsystem checks. Weak references do not pull an unused stack
// into an application that only needs the event queue. Mach-O requires
// weak_import for optional symbols that need not be defined at link time.
#if defined(__APPLE__)
#define APP_OPTIONAL_SYMBOL __attribute__((weak_import))
#else
#define APP_OPTIONAL_SYMBOL __attribute__((weak))
#endif

extern "C" void UsbCheckStatus(void) APP_OPTIONAL_SYMBOL;
extern "C" void BtAppCheckStatus(void) APP_OPTIONAL_SYMBOL;
extern "C" void LteCheckStatus(void) APP_OPTIONAL_SYMBOL;
extern "C" void GnssCheckStatus(void) APP_OPTIONAL_SYMBOL;
extern "C" void IpCheckStatus(void) APP_OPTIONAL_SYMBOL;
extern "C" void Nrf70WorkCheckStatus(void) APP_OPTIONAL_SYMBOL;
extern "C" void Nrf70TaskletCheckStatus(void) APP_OPTIONAL_SYMBOL;
extern "C" bool Nrf70TaskletPending(void) APP_OPTIONAL_SYMBOL;
extern "C" bool Nrf70WorkPending(void) APP_OPTIONAL_SYMBOL;

#if defined(ESP32C3) || defined(ESP32C6)
extern "C" void Esp32BtWorkerPoll(void) APP_OPTIONAL_SYMBOL;
extern "C" bool Esp32BtWorkerPending(void) APP_OPTIONAL_SYMBOL;
#endif

#undef APP_OPTIONAL_SYMBOL

__attribute__((weak)) bool AppCheckStatus(void)
{
	if (UsbCheckStatus != nullptr)
	{
		UsbCheckStatus();
	}
	if (BtAppCheckStatus != nullptr)
	{
		BtAppCheckStatus();
	}
	if (LteCheckStatus != nullptr)
	{
		LteCheckStatus();
	}
	if (GnssCheckStatus != nullptr)
	{
		GnssCheckStatus();
	}
	if (IpCheckStatus != nullptr)
	{
		IpCheckStatus();
	}

	if (Nrf70WorkCheckStatus != nullptr)
	{
		Nrf70WorkCheckStatus();
	}
	if (Nrf70TaskletCheckStatus != nullptr)
	{
		Nrf70TaskletCheckStatus();
	}

	return !AppEvtHandlerPending() &&
#if defined(ESP32C3) || defined(ESP32C6)
		(!Esp32BtWorkerPending || !Esp32BtWorkerPending()) &&
#endif
		(Nrf70TaskletPending == nullptr || !Nrf70TaskletPending()) &&
		(Nrf70WorkPending == nullptr || !Nrf70WorkPending());
}

void AppRun(void)
{
	while (1)
	{
#if defined(ESP32C3) || defined(ESP32C6)
		if (Esp32BtWorkerPoll)
		{
			Esp32BtWorkerPoll();
		}
#endif
		if (AppEvtHandlerExec())
		{
			continue;
		}
		const bool idle = AppCheckStatus();

		// AppWait returns on any interrupt, including one that queued an event
		// after the queue was found empty.
		if (idle && AppEvtHandlerPending() == false)
		{
			AppWait();
		}
	}
}
