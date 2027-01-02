/**-------------------------------------------------------------------------
@file	usb_nrf71.cpp

@brief	nRF7120 and nRF7120E USBHS regulator and PHY clock.

VREGUSB detects the cable and reports when the 3.3 V supply has settled.
The USBHS interrupt and endpoint transfers are shared with nRF54LM20x.

@author	Hoang Nguyen Hoan
@date	January 2, 2027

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
#include "nrf.h"
#include "hal/nrf_vregusb.h"
#include "lib/nrfx_coredep.h"

// A 24 MHz clock request is independent of the radio HFCLK request.
#define USB_XO24M_WAIT_LOOPS		2000000UL

static bool s_UsbXo24mRequested;
static volatile bool s_UsbVbusLost;

static bool UsbSupplyReady(void)
{
	const uint32_t ready = VREGUSB_STATUS_VBUSDET_Msk | VREGUSB_STATUS_SETTLED3V3_Msk;

	return (nrf_vregusb_status_get(NRF_VREGUSB) & ready) == ready;
}

static bool UsbSupplyStable(void)
{
	return UsbSupplyReady() && !s_UsbVbusLost &&
		   !nrf_vregusb_event_check(NRF_VREGUSB, NRF_VREGUSB_EVENT_VBUS_REMOVED);
}

void nRF71UsbVbusInit(void)
{
	NRF_VREGUSB->PWRUP3V3 = VREGUSB_PWRUP3V3_AUTOMODE_Auto <<
							VREGUSB_PWRUP3V3_AUTOMODE_Pos;
	nrf_vregusb_event_clear(NRF_VREGUSB, NRF_VREGUSB_EVENT_VBUS_DETECTED);
	nrf_vregusb_event_clear(NRF_VREGUSB, NRF_VREGUSB_EVENT_VBUS_REMOVED);
	nrf_vregusb_event_clear(NRF_VREGUSB, NRF_VREGUSB_EVENT_SETTLED_3V3);
	nrf_vregusb_int_enable(NRF_VREGUSB, NRF_VREGUSB_INT_VBUS_DETECTED_MASK |
						   NRF_VREGUSB_INT_VBUS_REMOVED_MASK |
						   NRF_VREGUSB_INT_SETTLED_3V3_MASK);
	nrf_vregusb_task_trigger(NRF_VREGUSB, NRF_VREGUSB_TASK_START);
}

bool nRF71UsbVbusPoll(bool &bRemoved)
{
	// A short unplug can leave both edges pending. Cancel the old transfers
	// even when the new cable has already powered the PHY.
	bRemoved = nrf_vregusb_event_check(NRF_VREGUSB, NRF_VREGUSB_EVENT_VBUS_REMOVED);
	if (bRemoved)
	{
		s_UsbVbusLost = true;
		nrf_vregusb_event_clear(NRF_VREGUSB, NRF_VREGUSB_EVENT_VBUS_REMOVED);
	}
	if (nrf_vregusb_event_check(NRF_VREGUSB, NRF_VREGUSB_EVENT_VBUS_DETECTED))
	{
		nrf_vregusb_event_clear(NRF_VREGUSB, NRF_VREGUSB_EVENT_VBUS_DETECTED);
	}
	if (nrf_vregusb_event_check(NRF_VREGUSB, NRF_VREGUSB_EVENT_SETTLED_3V3))
	{
		nrf_vregusb_event_clear(NRF_VREGUSB, NRF_VREGUSB_EVENT_SETTLED_3V3);
	}

	return UsbSupplyReady();
}

bool nRF71UsbPhyReady(void)
{
	// The wrapper has no clock-ready flag. Allow 1 ms after TASKS_START
	// and check for a cable change before the first DWC2 access.
	nrfx_coredep_delay_us(1000);

	return UsbSupplyStable();
}

void UsbdXtalRelease(void)
{
	if (s_UsbXo24mRequested)
	{
		NRF_CLOCK->TASKS_XO24MSTOP = CLOCK_TASKS_XO24MSTOP_TASKS_XO24MSTOP_Trigger;
		s_UsbXo24mRequested = false;
	}
}

bool UsbdXtalRequest(void)
{
	uint32_t count;

	// Allow at least 10 us of PHY reset even after a quick reconnect.
	s_UsbVbusLost = false;
	nrfx_coredep_delay_us(10);

	// Keep a clock request made before USB started.
	if ((NRF_CLOCK->PLL24M.RUN & CLOCK_PLL24M_RUN_STATUS_Msk) == 0U)
	{
		NRF_CLOCK->EVENTS_XO24MSTARTED = 0;
		NRF_CLOCK->TASKS_XO24MSTART = CLOCK_TASKS_XO24MSTART_TASKS_XO24MSTART_Trigger;
		s_UsbXo24mRequested = true;
	}

	for (count = 0; count < USB_XO24M_WAIT_LOOPS; count++)
	{
		if (NRF_CLOCK->PLL24M.STAT & CLOCK_PLL24M_STAT_STATE_Msk)
		{
			if (s_UsbXo24mRequested)
			{
				NRF_CLOCK->EVENTS_XO24MSTARTED = 0;
			}
			if (UsbSupplyStable())
			{
				return true;
			}
			break;
		}
	}

	UsbdXtalRelease();

	return false;
}
