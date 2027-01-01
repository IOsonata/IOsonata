/**-------------------------------------------------------------------------
@file	usb_nrf53.cpp

@brief	nRF5340 application-core USB regulator interrupts.

Cable and power-ready events use the existing USB process queue. The shared
full-speed controller implementation is in usb_nrf5x.cpp.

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
#include "usb/usb.h"

void nRFUsbdVbusIntInit(uint32_t Prio)
{
	NRF_USBREGULATOR->EVENTS_USBDETECTED = 0;
	NRF_USBREGULATOR->EVENTS_USBREMOVED = 0;
	NRF_USBREGULATOR->EVENTS_USBPWRRDY = 0;
	NRF_USBREGULATOR->INTENSET = USBREG_INTENSET_USBDETECTED_Msk |
		USBREG_INTENSET_USBREMOVED_Msk | USBREG_INTENSET_USBPWRRDY_Msk;
	NVIC_ClearPendingIRQ(USBREGULATOR_IRQn);
	NVIC_SetPriority(USBREGULATOR_IRQn, Prio);
	NVIC_EnableIRQ(USBREGULATOR_IRQn);
}

extern "C" void USBREGULATOR_IRQHandler(void)
{
	bool changed = false;

	if (NRF_USBREGULATOR->EVENTS_USBDETECTED != 0)
	{
		NRF_USBREGULATOR->EVENTS_USBDETECTED = 0;
		changed = true;
	}
	if (NRF_USBREGULATOR->EVENTS_USBREMOVED != 0)
	{
		NRF_USBREGULATOR->EVENTS_USBREMOVED = 0;
		changed = true;
	}
	if (NRF_USBREGULATOR->EVENTS_USBPWRRDY != 0)
	{
		NRF_USBREGULATOR->EVENTS_USBPWRRDY = 0;
		changed = true;
	}
	if (changed)
	{
		// Reading the peripheral completes event clearing before IRQ return.
		(void)NRF_USBREGULATOR->EVENTS_USBPWRRDY;
		UsbProcessQue(0);
	}
}
