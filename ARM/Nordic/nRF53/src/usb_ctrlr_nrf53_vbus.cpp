/**-------------------------------------------------------------------------
@file	usb_ctrlr_nrf53_vbus.cpp

@brief	nRF5340 application-core USB regulator interrupts.

The endpoint driver is shared with nRF52. Cable detection belongs to the
separate USBREGULATOR peripheral on nRF5340, not POWER_CLOCK.

@author	Hoang Nguyen Hoan
@date	January 2, 2027

@license	MIT, Copyright (c) 2027, I-SYST inc.
----------------------------------------------------------------------------*/
#include "nrf.h"
#include "usb/usb.h"

void nRFUsbdVbusIntInit(uint32_t Prio)
{
	NRF_USBREGULATOR->EVENTS_USBDETECTED = 0U;
	NRF_USBREGULATOR->EVENTS_USBREMOVED = 0U;
	NRF_USBREGULATOR->EVENTS_USBPWRRDY = 0U;
	NRF_USBREGULATOR->INTENSET = USBREG_INTENSET_USBDETECTED_Msk |
		USBREG_INTENSET_USBREMOVED_Msk | USBREG_INTENSET_USBPWRRDY_Msk;
	NVIC_ClearPendingIRQ(USBREGULATOR_IRQn);
	NVIC_SetPriority(USBREGULATOR_IRQn, Prio);
	NVIC_EnableIRQ(USBREGULATOR_IRQn);
}

extern "C" void USBREGULATOR_IRQHandler(void)
{
	bool changed = false;

	if (NRF_USBREGULATOR->EVENTS_USBDETECTED != 0U)
	{
		NRF_USBREGULATOR->EVENTS_USBDETECTED = 0U;
		changed = true;
	}
	if (NRF_USBREGULATOR->EVENTS_USBREMOVED != 0U)
	{
		NRF_USBREGULATOR->EVENTS_USBREMOVED = 0U;
		changed = true;
	}
	if (NRF_USBREGULATOR->EVENTS_USBPWRRDY != 0U)
	{
		NRF_USBREGULATOR->EVENTS_USBPWRRDY = 0U;
		changed = true;
	}
	if (changed)
	{
		UsbProcessQue(0);
	}
}
