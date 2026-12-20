/**-------------------------------------------------------------------------
@file	wifi_evt_esp32c6.cpp

@brief	ESP32-C6 native Wi-Fi foreground processing and elapsed time.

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

#include "wifi_sta_esp32c6.h"
#include "esp32xx.h"
#include "wifi_mac_packet_esp32c6.h"

static bool s_Queued;
static bool s_Processing;

int64_t Esp32WifiTime(void)
{
	uint32_t hi;
	uint32_t lo;
	volatile uint32_t *op = (volatile uint32_t *)(ESP32_SYSTIMER_BASE + 0x004U);
	volatile uint32_t *high = (volatile uint32_t *)(ESP32_SYSTIMER_BASE + 0x040U);
	volatile uint32_t *low = (volatile uint32_t *)(ESP32_SYSTIMER_BASE + 0x044U);

	*op = 1U << 30;
	while (!(*op & (1U << 29)))
	{
	}
	do
	{
		hi = *high;
		lo = *low;
	} while (hi != *high);
	return (((uint64_t)(hi & 0xFFFFFU) << 32) | lo) >> 4;
}

bool Esp32WifiProcess(void)
{
	if (s_Processing || !Esp32WifiStationStatus().bOwned)
	{
		return false;
	}
	s_Processing = true;
	WifiMacPacketProcess();
	WifiMacPacketCheckStatus();
	Esp32WifiTimerProcess();
	Esp32WifiStaProcess();
	s_Processing = false;
	return Esp32WifiStaPending();
}

static void Run(uint32_t, void *)
{
	s_Queued = false;
	Esp32WifiProcess();
}

void WifiCheckStatus(void)
{
	WifiMacPacketCheckStatus();
	Esp32WifiNotifyCheckStatus();
	// Keep the existing foreground queue active while the station is running.
	// This also detects a silent AP when no radio IRQ or IP tick arrives.
	// This initial always-awake station has no low-power idle policy and owns
	// no Timer device, alarm ISR, or alternate worker.
	if (!s_Queued && (Esp32WifiStaPending() || Esp32WifiTimerDue()))
	{
		s_Queued = true;
		if (!WifiEvtQue(0, nullptr, Run))
		{
			s_Queued = false;
		}
	}
}
