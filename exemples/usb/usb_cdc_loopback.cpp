/**-------------------------------------------------------------------------
@example	usb_cdc_loopback.cpp


@brief	USB CDC loopback test

Demo code using IOsonata library to read from a USB CDC port and send it back
out the same port. The device appears on the host as a serial port. Open it
with any terminal and whatever is typed comes back.

Nothing here is specific to an MCU. The USB device controller, its clock and
its cable detect are behind UsbdInit and friends, and one port file answers
them per MCU family, so the same source builds for every target that has a
USB device controller.

USB RX/TX packet progress is interrupt driven. Deferred endpoint work, attach,
detach and class housekeeping are queued by the USB stack in the application
event queue, which AppRun services between AppCheckStatus calls.

@author	Hoang Nguyen Hoan
@date	Aug. 28, 2026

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

#include <stdint.h>
#include <string.h>

#include "cfifo.h"
#include "app_evt_handler.h"
#include "usb/usb.h"
#include "usb/usbd_cdc.h"
#if __has_include("board.h")
#include "coredev/iopincfg.h"
#include "coredev/system_core_clock.h"
#include "board.h"
#endif


#ifdef MCUOSC
McuOsc_t g_McuOsc = MCUOSC;
#endif

// board.h can select another controller
#ifndef USB_INT_PRIO
#define USB_INT_PRIO 6
#endif
#ifndef USB_DEVNO
#define USB_DEVNO				0
#endif

#define BUFFER_SIZE				USB_CTRLR_PKT_LEN_MAX(USB_DEVNO, BULK)

// The application owns queued RX/TX memory. UsbdCdc owns the controller
// transfer buffers and copies completed OUT packets into this RX packet FIFO.
#define CDC_RXFIFO_PKTCNT		4
#define CDC_RXFIFO_MEMSIZE \
	USB_INTRF_RXMEM_SIZE(CDC_RXFIFO_PKTCNT, USB_CTRLR_PKT_LEN_MAX(USB_DEVNO, BULK))
#define CDC_TXFIFO_MEMSIZE		CFIFO_MEMSIZE(1024)

alignas(4) static uint8_t s_CdcRxFifoMem[CDC_RXFIFO_MEMSIZE];
alignas(4) static uint8_t s_CdcTxFifoMem[CDC_TXFIFO_MEMSIZE];

static int CdcEvtHandler(DevIntrf_t * const pDev, DEVINTRF_EVT EvtId,
						 uint8_t *pBuffer, int Len);

// USB CDC configuration
static const UsbdCdcCfg_t s_CdcCfg = {
	.DevNo = USB_DEVNO,
	.bBlocking = true,
	.RxFifoMemSize = CDC_RXFIFO_MEMSIZE,
	.pRxFifoMem = s_CdcRxFifoMem,
	.TxFifoMemSize = CDC_TXFIFO_MEMSIZE,
	.pTxFifoMem = s_CdcTxFifoMem,
	.EvtCB = CdcEvtHandler,
};

#ifdef USB_PINS
static const IOPinCfg_t s_UsbPins[] = USB_PINS;
#endif

// USB device configuration.
//
// 0x1209 is the pid.codes vendor id, which exists for open hardware and is
// what the other USB demo in this tree uses. Put your own vendor and product
// id here before shipping anything : a duplicate pair makes the host reuse a
// driver and a saved COM port from somebody else's board.
// Application event queue memory, replaces the 4 event library default. The
// USB controller port queues its deferred endpoint events there.
alignas(4) uint8_t g_AppEvtHandlerQueMem[APPEVT_HANDLER_QUE_MEMSIZE(16)];

static const UsbCfg_t s_UsbCfg = {
	.DevNo = USB_DEVNO,
	.Mode = USB_MODE_DEVICE,
	.Vid = 0x1209,
	.Pid = 0x0001,
	.DevVer = 0x0100,
	.pManufacturer = "I-SYST",
	.pProduct = "IOsonata CDC Loopback",
	.pFuncName = "IOsonata CDC",
	.IntPrio = USB_INT_PRIO,
#ifdef USB_PINS
	.pIOPinMap = s_UsbPins,
	.NbIOPins = sizeof(s_UsbPins) / sizeof(IOPinCfg_t),
#endif
	.DeviceClass = USB_DEVCLASS_MISC,
	.DeviceSubClass = 2U,
	.DeviceProtocol = 1U,
#ifdef USB_SELF_POWERED
	.bSelfPowered = USB_SELF_POWERED,
#endif
#ifdef USB_REMOTE_WAKEUP
	.bRemoteWakeup = USB_REMOTE_WAKEUP,
#else
	.bRemoteWakeup = true,
#endif
	.MaxPower = 100,
};

// CDC class/control object. It inherits the DeviceIntrf transfer methods, so
// the application sends and receives through the object rather than the C
// interface.
UsbdCdc g_Cdc;
static uint8_t s_Buffer[BUFFER_SIZE];
static int s_Pending;
static int s_Offset;

static int CdcEvtHandler(DevIntrf_t * const pDev, DEVINTRF_EVT EvtId,
						 uint8_t *pBuffer, int Len)
{
	(void)pDev;
	(void)pBuffer;

	switch (EvtId)
	{
		case DEVINTRF_EVT_STATECHG:
			// Len is one when the host opened the port. Nothing on the device
			// side can tell that from a cable being plugged in, since a host
			// may enumerate and never open.
			if (Len)
			{
				const char *msg = "\r\nIOsonata USB CDC Loopback\r\n";

				g_Cdc.Tx(0, (const uint8_t *)msg, (int)strlen(msg));
			}
			break;

		case DEVINTRF_EVT_RX_DATA:
			// RX completion runs in the USB interrupt. Keep this callback short;
			// the main loop consumes the committed packet-ring data below.
			break;

		default:
			break;
	}

	return 0;
}

bool AppCheckStatus(void)
{
	UsbCheckStatus();
	if (!g_Cdc.IsPortOpen())
	{
		s_Pending = 0;
		s_Offset = 0;
		return !AppEvtHandlerPending();
	}
	if (s_Pending == 0)
	{
		s_Pending = g_Cdc.Rx(0, s_Buffer, sizeof(s_Buffer));
		s_Offset = 0;
		if (s_Pending <= 0)
		{
			s_Pending = 0;
			return !AppEvtHandlerPending();
		}
	}
	const int sent = g_Cdc.Tx(0, &s_Buffer[s_Offset], s_Pending);
	if (sent > 0)
	{
		s_Offset += sent;
		s_Pending -= sent;
	}
	// Drain queued RX data and retry unsent bytes without overwriting them.
	return false;
}

int main()
{
	if (!AppEvtHandlerInit(g_AppEvtHandlerQueMem, sizeof(g_AppEvtHandlerQueMem)) ||
		!UsbInit(&s_UsbCfg) || !g_Cdc.Init(s_CdcCfg))
	{
		return -1;
	}
	(void)UsbEnable(USB_DEVNO);
	AppRun();
	return 0;
}
