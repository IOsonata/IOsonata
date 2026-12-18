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
#include "net/wifi.h"
#include "wifi_osi_esp32c6.h"

// Pinned ESP-IDF event-base ABI: an externally visible const pointer, not
// a character array. libnet80211's wifi_event_post loads this pointer.
extern "C" const char * const WIFI_EVENT = "WIFI_EVENT";

#define WIFI_NOTIFY_COUNT 8
#define WIFI_NOTIFY_DATA_SIZE 48

typedef struct {
	int32_t Event;
	uint32_t Size;
	uint8_t Data[WIFI_NOTIFY_DATA_SIZE];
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

static_assert(offsetof(Esp32WifiOsi_t, _event_post) == 180, "C6 Wi-Fi event ABI");

static void Fault(int32_t Error)
{
	if (!s_Error)
	{
		s_Error = Error;
	}
}

// ESP-IDF v5.5.1 esp_wifi_types_generic.h; sizes also used by the pinned
// scan_done, cnx_auth_done, cnx_do_handoff and chm_set_home_channel callers.
// These station events contain only inline data. Pointer-bearing events
// (FTM, NAN, neighbor reports, DPP) require their own ownership handling.
static int EventSize(int32_t Event)
{
	switch (Event)
	{
		case ESP32_WIFI_EVT_READY:
		case ESP32_WIFI_EVT_STA_START:
		case ESP32_WIFI_EVT_STA_STOP:
		case ESP32_WIFI_EVT_BEACON_TIMEOUT:
			return 0;
		case ESP32_WIFI_EVT_SCAN_DONE:
		case ESP32_WIFI_EVT_AUTHMODE_CHANGE:
			return 8;
		case ESP32_WIFI_EVT_CONNECTED:
			return 48;
		case ESP32_WIFI_EVT_DISCONNECTED:
			return 41;
		case ESP32_WIFI_EVT_RSSI_LOW:
		case ESP32_WIFI_EVT_BEACON_OFFSET:
			return 4;
		case ESP32_WIFI_EVT_CHANNEL_CHANGE:
			return 16;
		default:
			return -1;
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

static int32_t Post(const char *pBase, int32_t Event, void *pData,
					size_t Size, uint32_t Wait)
{
	WifiNotification_t *record;
	int size;

	(void)Wait;
	if (!s_Ready)
	{
		return 0x103;	// ESP_ERR_INVALID_STATE
	}
	if (s_IsFromIsr() || pBase != WIFI_EVENT || (Size && pData == nullptr))
	{
		Fault(-2);
		return 0x102;	// ESP_ERR_INVALID_ARG
	}
	size = EventSize(Event);
	if (size < 0)
	{
		Fault(-4);
		return 0x106;	// ESP_ERR_NOT_SUPPORTED
	}
	if (Size != (size_t)size)
	{
		Fault(-2);
		return 0x102;
	}
	record = (WifiNotification_t *)CFifoResv(s_Queue);
	if (record == nullptr)
	{
		// The same owner must return from the vendor call before delivering
		// notifications. Waiting here cannot free storage. Report capacity
		// exhaustion, as the vendor event API does on allocation failure.
		Fault(-3);
		return 0x101;	// ESP_ERR_NO_MEM
	}
	record->Event = Event;
	record->Size = Size;
	if (Size)
	{
		memcpy(record->Data, pData, Size);
	}
	CFifoPut(s_Queue);
	Esp32WifiNotifyCheckStatus();

	return 0;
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
		s_Handler(record.Event, record.Size ? record.Data : nullptr,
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
	pOsi->_event_post = Post;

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
