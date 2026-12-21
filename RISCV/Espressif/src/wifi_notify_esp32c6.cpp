/**-------------------------------------------------------------------------
@file	wifi_notify_esp32c6.cpp

@brief	ESP32-C6 Wi-Fi station notification delivery.

@author	Hoang Nguyen Hoan
@date	Dec. 18, 2026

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

#include <string.h>
#include "cfifo.h"
#include "wifi_station_esp32c6.h"

#define WIFI_NOTIFY_COUNT 8

typedef struct {
	int32_t Event;
	uint32_t Size;
	WifiEvtData_t Data;
} WifiNotification_t;

alignas(CFifo_t) static uint8_t s_Memory[CFIFO_TOTAL_MEMSIZE(WIFI_NOTIFY_COUNT, sizeof(WifiNotification_t))];
static hCFifo_t s_Queue;
static Esp32WifiNotifyHandler_t s_Handler;
static void *s_pContext;
static bool (*s_IsFromIsr)(void);
static bool s_Ready;
static bool s_Queued;
static bool s_Processing;
static int32_t s_Error;

static void Run(uint32_t, void *);

static void Fault(int32_t Error)
{
	if (!s_Error)
	{
		s_Error = Error;
	}
}

void Esp32WifiNotifyCheckStatus(void)
{
	if (!s_Ready || s_Queued || s_IsFromIsr() || !CFifoUsed(s_Queue))
	{
		return;
	}
	s_Queued = true;
	if (!WifiEvtQue(0, nullptr, Run))
	{
		// Records stay owned here until the station owner can dispatch them.
		s_Queued = false;
	}
}

bool Esp32WifiNotifyPost(int32_t Event, const WifiEvtData_t *pData)
{
	WifiNotification_t *record;

	if (!s_Ready)
	{
		return false;
	}
	if (s_IsFromIsr())
	{
		Fault(-2);
		return false;
	}
	record = (WifiNotification_t *)CFifoResv(s_Queue);
	if (record == nullptr)
	{
		// The owner delivers queued notifications after the station call
		// returns, so waiting here cannot free a record.
		Fault(-3);
		return false;
	}
	record->Event = Event;
	record->Size = pData ? sizeof(WifiEvtData_t) : 0;
	if (pData)
	{
		record->Data = *pData;
	}
	CFifoPut(s_Queue);
	Esp32WifiNotifyCheckStatus();

	return true;
}

bool Esp32WifiNotifyProcess(void)
{
	WifiNotification_t record;
	const WifiNotification_t *queued;
	unsigned count;
	unsigned i;

	if (!s_Ready || s_IsFromIsr() || s_Processing)
	{
		return false;
	}
	s_Processing = true;
	count = CFifoUsed(s_Queue);
	for (i = 0; i < count; i++)
	{
		queued = (const WifiNotification_t *)CFifoPeek(s_Queue);
		if (queued == nullptr)
		{
			break;
		}
		record = *queued;
		CFifoRelease(s_Queue, 1);
		// Release before invoking the owner: it may issue a command which
		// posts another event. The local copy stays valid until it returns.
		s_Handler(record.Event, record.Size ? &record.Data : nullptr,
				  record.Size, s_pContext);
	}
	s_Processing = false;
	Esp32WifiNotifyCheckStatus();

	return CFifoUsed(s_Queue) != 0;
}

static void Run(uint32_t, void *)
{
	Esp32WifiNotifyProcess();
	s_Queued = false;
	Esp32WifiNotifyCheckStatus();
}

bool Esp32WifiNotifyInit(Esp32WifiOsi_t *pOsi, Esp32WifiNotifyHandler_t Handler,
					   void *pContext)
{
	if (!pOsi || !Handler || !pOsi->_is_from_isr || pOsi->_is_from_isr() ||
		s_Ready || s_Queued || s_Processing)
	{
		return false;
	}
	s_Queue = CFifoInit(s_Memory, sizeof(s_Memory), sizeof(WifiNotification_t), true);
	s_Handler = Handler;
	s_pContext = pContext;
	s_IsFromIsr = pOsi->_is_from_isr;
	s_Error = 0;
	s_Ready = true;

	return true;
}

int32_t Esp32WifiNotifyStatus(void)
{
	return s_Ready ? s_Error : -1;
}

bool Esp32WifiNotifyShutdown(void)
{
	if (s_Processing || (s_Ready && s_IsFromIsr()))
	{
		return false;
	}
	s_Ready = false;
	s_Handler = nullptr;
	s_pContext = nullptr;
	CFifoFlush(s_Queue);
	// An already queued Run is harmless and must be consumed before a new
	// binding. It cannot call the old handler or deliver new-session events.

	return true;
}
