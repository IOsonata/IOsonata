/**-------------------------------------------------------------------------
@file	test_usb_cdc.cpp

@brief	USB CDC console for hardware tests.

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
#if defined(TIMER_TEST_USB_CDC) || defined(NVM_DEMO_USB_CDC)
#include "test_usb_cdc.h"
#include "app_evt_handler.h"
#include "coredev/interrupt.h"
#include "syslog.h"
#include "usb/usbd_cdc.h"

static UsbdCdc s_Cdc;
alignas(4) static uint8_t s_Rx[USB_INTRF_RXMEM_SIZE(2, USB_CTRLR_PKT_LEN_MAX(0, BULK))];
alignas(4) static uint8_t s_Tx[CFIFO_MEMSIZE(1024)];
alignas(4) static uint8_t s_Log[SYSLOG_MEMSIZE(16, 128)];
alignas(4) static uint8_t s_Events[APPEVT_HANDLER_QUE_MEMSIZE(16)];

static const UsbdCdcCfg_t s_CdcCfg = {
	.DevNo = 0,
	.bBlocking = true,
	.RxFifoMemSize = sizeof(s_Rx),
	.pRxFifoMem = s_Rx,
	.TxFifoMemSize = sizeof(s_Tx),
	.pTxFifoMem = s_Tx,
};

static UsbCfg_t s_UsbCfg = {
	.DevNo = 0,
	.Mode = USB_MODE_DEVICE,
	.Vid = 0x1209,
	.Pid = 0x0001,
	.DevVer = 0x0100,
	.pManufacturer = "I-SYST",
	.pFuncName = "SysLog",
	.IntPrio = IRQ_PRIO_LOW,
	.DeviceClass = USB_DEVCLASS_MISC,
	.DeviceSubClass = 2,
	.DeviceProtocol = 1,
	.MaxPower = 100,
};

static const SysLogCfg_t s_LogCfg = {
	.pMem = s_Log,
	.MemSize = sizeof(s_Log),
	.RecordLen = 128,
	.bBlocking = true,
};

bool TestUsbProcess(void)
{
	UsbCheckStatus();
	AppEvtHandlerExec();
	SysLogFlush(SysLogGet());
	return s_Cdc.IsPortOpen();
}

bool TestUsbInit(const char *pProduct)
{
	s_UsbCfg.pProduct = pProduct;
	if (!AppEvtHandlerInit(s_Events, sizeof(s_Events)) ||
		!UsbInit(&s_UsbCfg) || !s_Cdc.Init(s_CdcCfg) ||
		!SysLogInitNoTimer(SysLogGet(), &s_LogCfg, s_Cdc, 0, 0) || !UsbEnable(0))
	{
		return false;
	}
	while (!TestUsbProcess())
	{
		// Wait for the host to assert DTR before starting the test.
	}
	return true;
}
#endif
