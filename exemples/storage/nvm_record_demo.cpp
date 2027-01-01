/**-------------------------------------------------------------------------
@example	nvm_record_demo.cpp

@brief	Store and retrieve records with NvmRecord.

Use two dedicated sectors in the board's test region. The first run replaces
any raw test pattern. Later boots check the saved records without updating them.

@author	Hoang Nguyen Hoan
@date	July 23, 2026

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

#include "storage/nvm.h"
#include "storage/nvm_mcu_intrf.h"
#include "storage/nvm_record.h"
#include "board.h"

#ifndef NVM_RECORD_DEMO_REGION_NO
#define NVM_RECORD_DEMO_REGION_NO	1
#endif

#include "coredev/interrupt.h"
#include "syslog.h"

#if defined(NVM_RECORD_DEMO_SEMIHOST)
#include "semihost_intrf.h"
#elif defined(NVM_RECORD_DEMO_USB_CDC)
#include "app_evt_handler.h"
#include "usb/usbd_cdc.h"
#else
#include "coredev/uart.h"
#endif

#ifdef MCU_OSC
McuOsc_t g_McuOsc = MCU_OSC;
#endif

alignas(4) static uint8_t s_Log[SYSLOG_MEMSIZE(16, 128)];

static const SysLogCfg_t s_LogCfg = {
	.pMem = s_Log,
	.MemSize = sizeof(s_Log),
	.RecordLen = 128,
	.bBlocking = true,
};

#if defined(NVM_RECORD_DEMO_SEMIHOST)
static Semihost s_Console;
#elif defined(NVM_RECORD_DEMO_USB_CDC)
static UsbdCdc s_Console;
alignas(4) static uint8_t s_Rx[USB_INTRF_RXMEM_SIZE(2, USB_CTRLR_PKT_LEN_MAX(0, BULK))];
alignas(4) static uint8_t s_Tx[CFIFO_MEMSIZE(1024)];
alignas(4) static uint8_t s_Events[APPEVT_HANDLER_QUE_MEMSIZE(16)];

static const UsbdCdcCfg_t s_CdcCfg = {
	.DevNo = 0,
	.bBlocking = true,
	.RxFifoMemSize = sizeof(s_Rx),
	.pRxFifoMem = s_Rx,
	.TxFifoMemSize = sizeof(s_Tx),
	.pTxFifoMem = s_Tx,
};

static const UsbCfg_t s_UsbCfg = {
	.DevNo = 0,
	.Mode = USB_MODE_DEVICE,
	.Vid = 0x1209,
	.Pid = 0x0001,
	.DevVer = 0x0100,
	.pManufacturer = "I-SYST",
	.pProduct = "IOsonata NvmRecordDemo",
	.pFuncName = "SysLog",
	.IntPrio = IRQ_PRIO_LOW,
	.DeviceClass = USB_DEVCLASS_MISC,
	.DeviceSubClass = 2,
	.DeviceProtocol = 1,
	.MaxPower = 100,
};

#else
static const IOPinCfg_t s_UartPins[] = UART_PINS;

#define UART_TXFIFO_MEMSIZE			CFIFO_MEMSIZE(2048)

alignas(4) static uint8_t s_UartTxFifoMem[UART_TXFIFO_MEMSIZE];

static const UARTCfg_t s_UartCfg = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_UartPins,
	.NbIOPins = sizeof(s_UartPins) / sizeof(IOPinCfg_t),
	.Rate = UART_BAUDRATE,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = true,
	.IntPrio = UART_INT_PRIO,
	.bFifoBlocking = true,
	.RxMemSize = 0,
	.pRxMem = NULL,
	.TxMemSize = UART_TXFIFO_MEMSIZE,
	.pTxMem = s_UartTxFifoMem,
	.bDMAMode = UART_DMA_MODE,
};

static UART s_Console;
#endif

static NvmMcuIntrf s_MemIntrf;
static Nvm s_Nvm;
static NvmRecord s_Record;
static const uint32_t s_OriginalId = 1;
static const uint32_t s_CounterId = 2;
static const uint32_t s_TemporaryId = 3;
static const unsigned s_RecordSize = 168;
static const unsigned s_Updates = 48;
static const char s_Pass[] = "PASS: verified both %u-byte records and the deleted ID.\r\n";

// The updates alone occupy more than twice the usable space in one
// sector. The unchanged record must survive each move through the spare.
static int TestRecords(void)
{
	uint8_t original[s_RecordSize];
	uint8_t counter[s_RecordSize];
	uint8_t buf[s_RecordSize];
	unsigned i;
	ssize_t count;
	int result;

	for (i = 0; i < s_RecordSize; i++)
	{
		original[i] = (uint8_t)i;
		counter[i] = (uint8_t)(i + s_Updates);
	}

	result = s_Record.Init(&s_Nvm);
	if (result != 0)
	{
		SysLogPrintf(SysLogGet(), "NvmRecord mount failed (%d)\r\n", result);
		return 1;
	}

	count = s_Record.Read(s_OriginalId, buf, sizeof(buf));
	if (count == -ENOENT)
	{
		if (s_Record.Read(s_CounterId, buf, sizeof(buf)) != -ENOENT ||
			s_Record.Read(s_TemporaryId, buf, sizeof(buf)) != -ENOENT)
		{
			SysLogPrintf(SysLogGet(), "Missing original record\r\n");
			return 1;
		}

		SysLogPrintf(SysLogGet(), "No saved NVM records. Starting 48 updates.\r\n");
		if (s_Record.Write(s_OriginalId, original, sizeof(original)) != sizeof(original))
		{
			SysLogPrintf(SysLogGet(), "Cannot save original record\r\n");
			return 1;
		}

		// Verify that the temporary record exists before deleting it.
		if (s_Record.Write(s_TemporaryId, original, sizeof(original)) != sizeof(original) ||
			s_Record.Read(s_TemporaryId, buf, sizeof(buf)) != sizeof(original) ||
			memcmp(buf, original, sizeof(original)) != 0 ||
			s_Record.Delete(s_TemporaryId) != 0)
		{
			SysLogPrintf(SysLogGet(), "Temporary record test failed\r\n");
			return 1;
		}

		// Updating the same ID replaces the previous value.
		for (i = 1; i <= s_Updates; i++)
		{
			counter[0] = (uint8_t)i;
			count = s_Record.Write(s_CounterId, counter, sizeof(counter));
			if (count != sizeof(counter))
			{
				SysLogPrintf(SysLogGet(), "NvmRecord update %u failed (%d)\r\n", i, (int)count);
				return 1;
			}
		}

		result = s_Record.Init(&s_Nvm);
		if (result != 0)
		{
			SysLogPrintf(SysLogGet(), "NvmRecord remount failed (%d)\r\n", result);
			return 1;
		}
		count = s_Record.Read(s_OriginalId, buf, sizeof(buf));
	}
	else
	{
		SysLogPrintf(SysLogGet(), "Checking saved NVM records without updating them.\r\n");
	}

	if (count != sizeof(original) || memcmp(buf, original, sizeof(original)) != 0)
	{
		SysLogPrintf(SysLogGet(), "Original record failed verification\r\n");
		return 1;
	}
	if (s_Record.Read(s_CounterId, buf, sizeof(buf)) != sizeof(counter) ||
		memcmp(buf, counter, sizeof(counter)) != 0)
	{
		SysLogPrintf(SysLogGet(), "Latest record failed verification\r\n");
		return 1;
	}
	if (s_Record.Read(s_TemporaryId, buf, sizeof(buf)) != -ENOENT)
	{
		SysLogPrintf(SysLogGet(), "Deleted ID failed verification\r\n");
		return 1;
	}

	SysLogPrintf(SysLogGet(), s_Pass, s_RecordSize);
	return 0;
}

static int NvmRecordTest(void)
{
	NvmCfg_t cfg = {};
	uint64_t size;

	if (!NvmMcuCfgInit(cfg, NVM_RECORD_DEMO_REGION_NO))
	{
		SysLogPrintf(SysLogGet(), "NvmRecord test region unavailable\r\n");
		return 1;
	}
#ifdef NVM_RECORD_DEMO_SIZE
	size = NVM_RECORD_DEMO_SIZE;
#else
	size = cfg.TotalSize;
#endif
	if ((cfg.EraseSize ? cfg.EraseSize : cfg.SectorSize) != 4096 ||
		size != 8192 || size > cfg.TotalSize)
	{
		SysLogPrintf(SysLogGet(), "NvmRecord demo requires two 4096-byte sectors\r\n");
		return 1;
	}
	if (!s_MemIntrf.Init() || !s_Nvm.Init(cfg, &s_MemIntrf, 0, size))
	{
		SysLogPrintf(SysLogGet(), "NVM init failed\r\n");
		return 1;
	}

	SysLogPrintf(SysLogGet(), "NvmRecord test region 0x%08lX, %lu bytes\r\n",
			 (unsigned long)cfg.BaseAddr, (unsigned long)size);
	return TestRecords();
}

int main()
{
#if defined(NVM_RECORD_DEMO_SEMIHOST)
	if (!s_Console.Init())
	{
		return 1;
	}
#elif defined(NVM_RECORD_DEMO_USB_CDC)
	if (!AppEvtHandlerInit(s_Events, sizeof(s_Events)) ||
		!UsbInit(&s_UsbCfg) || !s_Console.Init(s_CdcCfg) || !UsbEnable(0))
	{
		return 1;
	}
	while (!s_Console.IsPortOpen())
	{
		UsbCheckStatus();
		AppEvtHandlerExec();
	}
#else
	if (!s_Console.Init(s_UartCfg))
	{
		return 1;
	}
#endif

	if (!SysLogInitNoTimer(SysLogGet(), &s_LogCfg, s_Console, 0, 0))
	{
		return 1;
	}

	NvmRecordTest();

	while (true)
	{
#if defined(NVM_RECORD_DEMO_USB_CDC) && !defined(NVM_RECORD_DEMO_SEMIHOST)
		UsbCheckStatus();
		AppEvtHandlerExec();
#endif
		__WFI();
	}
}
