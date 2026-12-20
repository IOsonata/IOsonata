/**-------------------------------------------------------------------------
@file	wifi_timer_esp32c6.cpp

@brief	Foreground WPA deadlines on the existing C6 SYSTIMER count.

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

// Upstream eloop uses this private ABI. Every caller is the same foreground
// owner; no radio ISR calls timer functions in the independent MAC.
typedef struct {
	void *pOwner;
	void (*Handler)(void *);
	void *pArg;
	uint64_t Deadline;
	uint64_t Period;
	bool bArmed;
} WifiDeadline_t;

static WifiDeadline_t s_Deadlines[ESP32_WIFI_TIMER_COUNT];
static bool s_Ready;
static int32_t s_Error;

static WifiDeadline_t *Find(void *pOwner)
{
	unsigned i;

	for (i = 0; i < ESP32_WIFI_TIMER_COUNT; i++)
	{
		if (pOwner && s_Deadlines[i].pOwner == pOwner)
		{
			return &s_Deadlines[i];
		}
	}
	return nullptr;
}

static void SetFunction(void *pOwner, void *pHandler, void *pArg)
{
	WifiDeadline_t *item = Find(pOwner);
	unsigned i;

	if (!s_Ready || !pOwner || !pHandler)
	{
		s_Error = -1;
		return;
	}
	if (item)
	{
		return;
	}
	for (i = 0; i < ESP32_WIFI_TIMER_COUNT; i++)
	{
		if (!s_Deadlines[i].pOwner)
		{
			item = &s_Deadlines[i];
			item->pOwner = pOwner;
			item->Handler = (void (*)(void *))pHandler;
			item->pArg = pArg;
			return;
		}
	}
	s_Error = -2;
}

static void Arm(void *pOwner, uint32_t Period, bool Repeat)
{
	WifiDeadline_t *item = Find(pOwner);

	if (!item || !s_Ready)
	{
		s_Error = -3;
		return;
	}
	item->Deadline = (uint64_t)Esp32WifiTime() + Period;
	item->Period = Repeat ? (Period ? Period : 1) : 0;
	item->bArmed = true;
}

static void ArmMs(void *pOwner, uint32_t Period, bool Repeat)
{
	WifiDeadline_t *item = Find(pOwner);

	Arm(pOwner, 0, Repeat);
	if (item)
	{
		item->Deadline = (uint64_t)Esp32WifiTime() + (uint64_t)Period * 1000;
		item->Period = Repeat ? (Period ? (uint64_t)Period * 1000 : 1) : 0;
	}
}

static void Disarm(void *pOwner)
{
	WifiDeadline_t *item = Find(pOwner);

	if (item)
	{
		item->bArmed = false;
	}
}

static void Done(void *pOwner)
{
	WifiDeadline_t *item = Find(pOwner);

	if (item)
	{
		*item = {};
	}
}

bool Esp32WifiTimerDue(void)
{
	unsigned i;
	uint64_t now = Esp32WifiTime();

	if (!s_Ready)
	{
		return false;
	}
	for (i = 0; i < ESP32_WIFI_TIMER_COUNT; i++)
	{
		if (s_Deadlines[i].bArmed && s_Deadlines[i].Deadline <= now)
		{
			return true;
		}
	}
	return false;
}

void Esp32WifiTimerProcess(void)
{
	WifiDeadline_t *item;
	void (*handler)(void *);
	void *arg;
	uint64_t now = Esp32WifiTime();
	unsigned i;

	if (!s_Ready)
	{
		return;
	}
	for (i = 0; i < ESP32_WIFI_TIMER_COUNT; i++)
	{
		item = &s_Deadlines[i];
		if (!item->bArmed || item->Deadline > now)
		{
			continue;
		}
		item->bArmed = item->Period != 0;
		item->Deadline = now + item->Period;
		handler = item->Handler;
		arg = item->pArg;
		handler(arg);
	}
}

bool Esp32WifiTimerInit(Esp32WifiOsi_t *pOsi, const TimerCfg_t *)
{
	if (!pOsi || s_Ready)
	{
		return false;
	}
	s_Error = 0;
	s_Ready = true;
	pOsi->_timer_setfn = SetFunction;
	pOsi->_timer_arm_us = Arm;
	pOsi->_timer_arm = ArmMs;
	pOsi->_timer_disarm = Disarm;
	pOsi->_timer_done = Done;
	return true;
}

bool Esp32WifiTimerShutdown(void)
{
	unsigned i;

	for (i = 0; i < ESP32_WIFI_TIMER_COUNT; i++)
	{
		s_Deadlines[i] = {};
	}
	s_Ready = false;
	return true;
}

int32_t Esp32WifiTimerStatus(void)
{
	return s_Ready ? s_Error : -1;
}
