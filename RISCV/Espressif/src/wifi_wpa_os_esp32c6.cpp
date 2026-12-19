/**-------------------------------------------------------------------------
@file	wifi_wpa_os_esp32c6.cpp

@brief	ESP32-C6 WPA fixed-pool storage and foreground timeouts.

@author	Hoang Nguyen Hoan
@date	Dec. 19, 2026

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
#include <stdarg.h>
#include <limits.h>
#include "syslog.h"
#include "wifi_wpa_esp32c6.h"
extern "C" {
#include "utils/includes.h"
#include "utils/common.h"
#include "utils/eloop.h"
}

typedef struct {
	alignas(8) size_t Size;
} WpaAllocation_t;

typedef struct {
	Esp32WifiEtsTimer_t Timer;
	eloop_timeout_handler Handler;
	void *pContext;
	void *pUser;
	int64_t Deadline;
} WpaTimeout_t;

static const Esp32WifiOsi_t *s_pOsi;
static WpaTimeout_t s_Timeouts[16];
static uint32_t s_Allocations;

static void Wipe(void *pMem, size_t Size)
{
	volatile uint8_t *p = (volatile uint8_t *)pMem;

	while (Size--)
	{
		*p++ = 0;
	}
}

static bool Ready(void)
{
	return s_pOsi && !s_pOsi->_is_from_isr();
}

extern "C" void *Esp32WpaAlloc(size_t Size)
{
	WpaAllocation_t *allocation;

	if (!Ready() || Size > SIZE_MAX - sizeof(*allocation))
	{
		return nullptr;
	}
	allocation = (WpaAllocation_t *)s_pOsi->_malloc(Size + sizeof(*allocation));
	if (!allocation)
	{
		return nullptr;
	}
	allocation->Size = Size;
	s_Allocations++;
	return allocation + 1;
}

extern "C" void *Esp32WpaZalloc(size_t Size)
{
	void *p = Esp32WpaAlloc(Size);

	if (p)
	{
		memset(p, 0, Size);
	}
	return p;
}

extern "C" void *Esp32WpaCalloc(size_t Count, size_t Size)
{
	if (Size && Count > SIZE_MAX / Size)
	{
		return nullptr;
	}
	return Esp32WpaZalloc(Count * Size);
}

extern "C" void Esp32WpaFree(void *pMem)
{
	WpaAllocation_t *allocation;

	if (!pMem)
	{
		return;
	}
	if (!Ready())
	{
		Esp32WpaFault(-1);
		return;
	}
	allocation = (WpaAllocation_t *)pMem - 1;
	Wipe(allocation, sizeof(*allocation) + allocation->Size);
	s_pOsi->_free(allocation);
	s_Allocations--;
}

extern "C" void *Esp32WpaRealloc(void *pMem, size_t Size)
{
	WpaAllocation_t *allocation;
	void *p;
	size_t count;

	if (!pMem)
	{
		return Esp32WpaAlloc(Size);
	}
	if (!Size)
	{
		Esp32WpaFree(pMem);
		return nullptr;
	}
	p = Esp32WpaAlloc(Size);
	if (p)
	{
		allocation = (WpaAllocation_t *)pMem - 1;
		count = allocation->Size < Size ? allocation->Size : Size;
		memcpy(p, pMem, count);
		Esp32WpaFree(pMem);
	}
	return p;
}

extern "C" char *Esp32WpaStrdup(const char *pStr)
{
	char *p;
	size_t len;

	if (!pStr)
	{
		return nullptr;
	}
	len = strlen(pStr) + 1;
	p = (char *)Esp32WpaAlloc(len);
	if (p)
	{
		memcpy(p, pStr, len);
	}
	return p;
}

extern "C" int Esp32WpaCompare(const void *pA, const void *pB, size_t Size)
{
	const volatile uint8_t *a = (const volatile uint8_t *)pA;
	const volatile uint8_t *b = (const volatile uint8_t *)pB;
	uint8_t diff = 0;

	while (Size--)
	{
		diff |= *a++ ^ *b++;
	}
	return diff;
}

extern "C" int os_get_time(struct os_time *pTime)
{
	int64_t time;

	if (!Ready() || !pTime)
	{
		return -1;
	}
	time = s_pOsi->_esp_timer_get_time();
	if (time < 0)
	{
		return -1;
	}
	pTime->sec = time / 1000000;
	pTime->usec = time % 1000000;
	return 0;
}

extern "C" int os_get_random(unsigned char *pData, size_t Size)
{
	if (!Ready() || (!pData && Size))
	{
		Esp32WpaFault(-3);
		return -1;
	}
	if (s_pOsi->_get_random(pData, Size))
	{
		Esp32WpaFault(-3);
		return -1;
	}
	return 0;
}

static bool Arm(WpaTimeout_t *pTimeout)
{
	int64_t remain = pTimeout->Deadline - s_pOsi->_esp_timer_get_time();
	uint32_t period = remain <= 0 ? 1 : remain > UINT32_MAX ? UINT32_MAX : (uint32_t)remain;

	s_pOsi->_timer_arm_us(&pTimeout->Timer, period, false);
	if (Esp32WifiTimerStatus())
	{
		Esp32WpaFault(-6);
		return false;
	}
	return true;
}

static void Timeout(void *pContext)
{
	WpaTimeout_t *timeout = (WpaTimeout_t *)pContext;
	eloop_timeout_handler handler = timeout->Handler;
	void *context = timeout->pContext;
	void *user = timeout->pUser;

	if (!handler)
	{
		return;
	}
	if (s_pOsi->_esp_timer_get_time() < timeout->Deadline)
	{
		Arm(timeout);
		return;
	}
	s_pOsi->_timer_done(&timeout->Timer);
	*timeout = {};
	handler(context, user);
}

extern "C" int eloop_register_timeout(unsigned int Sec, unsigned int Usec,
		eloop_timeout_handler Handler, void *pContext, void *pUser)
{
	WpaTimeout_t *timeout;
	int64_t now;
	uint64_t delay = (uint64_t)Sec * 1000000 + Usec;
	unsigned i;

	if (!Ready() || !Handler)
	{
		return -1;
	}
	now = s_pOsi->_esp_timer_get_time();
	if (now < 0 || delay > (uint64_t)(INT64_MAX - now))
	{
		Esp32WpaFault(-6);
		return -1;
	}
	for (i = 0; i < sizeof(s_Timeouts) / sizeof(s_Timeouts[0]); i++)
	{
		timeout = &s_Timeouts[i];
		if (!timeout->Handler)
		{
			*timeout = { {}, Handler, pContext, pUser, now + (int64_t)delay };
			s_pOsi->_timer_setfn(&timeout->Timer, (void *)Timeout, timeout);
			if (Arm(timeout))
			{
				return 0;
			}
			s_pOsi->_timer_done(&timeout->Timer);
			*timeout = {};
			return -1;
		}
	}
	Esp32WpaFault(-6);
	return -1;
}

extern "C" int eloop_cancel_timeout(eloop_timeout_handler Handler, void *pContext, void *pUser)
{
	WpaTimeout_t *timeout;
	unsigned i;
	int count = 0;

	if (!Ready())
	{
		return 0;
	}
	for (i = 0; i < sizeof(s_Timeouts) / sizeof(s_Timeouts[0]); i++)
	{
		timeout = &s_Timeouts[i];
		if (timeout->Handler == Handler &&
			(pContext == ELOOP_ALL_CTX || pContext == timeout->pContext) &&
			(pUser == ELOOP_ALL_CTX || pUser == timeout->pUser))
		{
			s_pOsi->_timer_done(&timeout->Timer);
			*timeout = {};
			count++;
		}
	}
	return count;
}

extern "C" void Esp32WpaLog(int Level, const char *pFormat, ...)
{
	va_list args;

	if (s_pOsi && Level <= ESP_LOG_INFO)
	{
		va_start(args, pFormat);
		s_pOsi->_log_writev(Level, "wpa", pFormat, args);
		va_end(args);
		SysLogPrintf(SysLogGet(), "\r\n");
	}
}

bool Esp32WpaOsInit(const Esp32WifiOsi_t *pOsi)
{
	if (s_pOsi || !pOsi || !pOsi->_malloc || !pOsi->_free ||
		!pOsi->_esp_timer_get_time || !pOsi->_get_random || !pOsi->_log_writev ||
		!pOsi->_timer_setfn || !pOsi->_timer_arm_us || !pOsi->_timer_done ||
		!pOsi->_is_from_isr || pOsi->_is_from_isr())
	{
		return false;
	}
	s_pOsi = pOsi;
	return true;
}

bool Esp32WpaOsShutdown(void)
{
	unsigned i;

	if (!Ready())
	{
		return false;
	}
	for (i = 0; i < sizeof(s_Timeouts) / sizeof(s_Timeouts[0]); i++)
	{
		if (s_Timeouts[i].Handler)
		{
			s_pOsi->_timer_done(&s_Timeouts[i].Timer);
			s_Timeouts[i] = {};
		}
	}
	if (s_Allocations)
	{
		Esp32WpaFault(-2);
		return false;
	}
	s_pOsi = nullptr;
	return true;
}

extern "C" void os_sleep(os_time_t Sec, os_time_t Usec)
{
	int64_t now;
	int64_t deadline;
	uint64_t delay;

	if (!Ready() || Sec > (uint64_t)INT64_MAX / 1000000 || Usec > (uint64_t)INT64_MAX - Sec * 1000000)
	{
		Esp32WpaFault(-1);
		return;
	}
	delay = Sec * 1000000 + Usec;
	now = s_pOsi->_esp_timer_get_time();
	if (now < 0 || delay > (uint64_t)(INT64_MAX - now))
	{
		Esp32WpaFault(-1);
		return;
	}
	deadline = now + (int64_t)delay;
	while (s_pOsi->_esp_timer_get_time() < deadline)
	{
		Esp32WifiProcess();
	}
}

extern "C" int wpa_snprintf_hex(char *pOut, size_t Size, const uint8_t *pData, size_t Length)
{
	static const char digits[] = "0123456789abcdef";
	size_t count;
	size_t i;

	if (!pOut || !Size || (!pData && Length))
	{
		return 0;
	}
	count = (Size - 1) / 2;
	if (count > Length)
	{
		count = Length;
	}
	if (count > INT_MAX / 2)
	{
		count = INT_MAX / 2;
	}
	for (i = 0; i < count; i++)
	{
		pOut[2 * i] = digits[pData[i] >> 4];
		pOut[2 * i + 1] = digits[pData[i] & 15];
	}
	pOut[2 * count] = 0;
	return (int)(2 * count);
}
