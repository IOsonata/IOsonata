/**-------------------------------------------------------------------------
@file	bt_nvm_esp32c6.cpp

@brief	ESP32-C6 BLE arbitration of synchronous boot flash operations.

@author	IOsonata contributors
@date	Dec. 2026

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
#include <errno.h>
#include <string.h>
#include "esp32xx_intmtx.h"
#include "bt_esp32c6_private.h"
#include "nvm_esp32c6.h"

// Keep NVM out of radio-only applications.
extern bool Esp32C6NvmClaim(int (*Arbiter)(void *)) __attribute__((weak));
extern void Esp32C6NvmRelease(int (*Arbiter)(void *)) __attribute__((weak));

extern "C" {
const void *r_ble_lll_sched_get_first_item(void);
const void *r_ble_lll_sched_get_cur_entry(void);
uint32_t r_ble_lll_timer_current_tick_get(void);
uint32_t r_os_cputime_usecs_to_ticks(uint32_t Us);
}

// Controller 898f73c compares the start at byte 44 with the MAC counter
// in r_ble_lll_sched_check_overlap. The RTC alarm runs at a different rate.
#define BT_SCHED_START_OFFSET	44U
#define BT_FLASH_PROGRAM_US	5000U

static bool s_NvmOwned;

// The C6 NVM driver holds the interrupt mask from selection through Run.
// A sector erase has no bounded suspend point. Require an empty schedule.
// Reads are the driver's short ROM transfers, including record scans and
// verification. A transient refusal there would invalidate a mounted store.
static int BtNvmRun(void *pRequest)
{
	Esp32C6NvmRequest_t *req = (Esp32C6NvmRequest_t *)pRequest;
	const uint8_t *first;
	uint32_t start;
	uint32_t budget;
	uint32_t ticks;

	if (req->Write)
	{
		budget = req->pData ? BT_FLASH_PROGRAM_US : 0U;
		if (r_ble_lll_sched_get_cur_entry() || Esp32C6BtAlarmPending(budget))
		{
			return -EBUSY;
		}
		first = (const uint8_t *)r_ble_lll_sched_get_first_item();
		if (first)
		{
			if (!budget)
			{
				return -EBUSY;
			}
			memcpy(&start, first + BT_SCHED_START_OFFSET, sizeof(start));
			ticks = r_os_cputime_usecs_to_ticks(budget);
			if ((int32_t)(start - r_ble_lll_timer_current_tick_get()) <= (int32_t)ticks)
			{
				return -EBUSY;
			}
		}
		if (ESP32_INTMTX_INTR_STATUS_0_REG & ((1U << BT_MAC_SOURCE) | (1U << BT_RTC_SOURCE)))
		{
			return -EBUSY;
		}
	}

	return req->Run(req->Offset, req->pData, req->Len, req->Write);
}

bool Esp32C6BtNvmEnable(void)
{
	if (!Esp32C6NvmClaim && !Esp32C6NvmRelease)
	{
		return true;
	}
	if (!s_NvmOwned && Esp32C6NvmClaim && Esp32C6NvmRelease)
	{
		s_NvmOwned = Esp32C6NvmClaim(BtNvmRun);
	}

	return s_NvmOwned;
}

void Esp32C6BtNvmDisable(void)
{
	if (s_NvmOwned)
	{
		Esp32C6NvmRelease(BtNvmRun);
		s_NvmOwned = false;
	}
}
