/**-------------------------------------------------------------------------
@example	nvm_demo.cpp

@brief	Test erase, program, readback and persistence on the selected NVM.

Use UART by default. Define NVM_DEMO_USB_CDC to send SysLog over USB CDC.
The first terminal open starts the test. Later opens repeat saved results.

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
#include <stdio.h>
#include <string.h>

#ifndef NVM_DEMO_USB_CDC
#include "coredev/uart.h"
#include "stddev.h"
#endif
#include "storage/nvm.h"
#include "idelay.h"
#include "board.h"

#ifdef NVM_DEMO_USB_CDC
#include "coredev/interrupt.h"
#include "syslog.h"
#include "app_evt_handler.h"
#include "usb/usbd_cdc.h"
#endif

#ifndef NVM_DEMO_MEDIUM
#define NVM_DEMO_MEDIUM 0
#endif
#if NVM_DEMO_MEDIUM == 0
#include "storage/nvm_mcu_intrf.h"
#elif NVM_DEMO_MEDIUM == 1
#include "coredev/spi.h"
#include "storage/flash.h"
#elif NVM_DEMO_MEDIUM == 2
#include "coredev/i2c.h"
#endif

#ifdef MCU_OSC
McuOsc_t g_McuOsc = MCU_OSC;
#endif
#ifndef UART_BAUDRATE
#define UART_BAUDRATE 1000000
#endif
#ifndef NVM_DEMO_UART_DEVNO
#define NVM_DEMO_UART_DEVNO 0
#endif
#ifndef NVM_DEMO_UART_DMA
#define NVM_DEMO_UART_DMA true
#endif
#ifndef NVM_DEMO_UART_PRIO
#define NVM_DEMO_UART_PRIO 6
#endif
#ifndef NVM_DEMO_REGION_NO
#define NVM_DEMO_REGION_NO 1
#endif
#ifndef NVM_DEMO_TOP_RESERVE_PAGES
#define NVM_DEMO_TOP_RESERVE_PAGES 3
#endif

#ifdef NVM_DEMO_USB_CDC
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

static const UsbCfg_t s_UsbCfg = {
	.DevNo = 0,
	.Mode = USB_MODE_DEVICE,
	.Vid = 0x1209,
	.Pid = 0x0001,
	.DevVer = 0x0100,
	.pManufacturer = "I-SYST",
	.pProduct = "IOsonata NvmDemo",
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

#define NvmPrint(...) SysLogPrintf(SysLogGet(), __VA_ARGS__)
#else
#define NvmPrint printf
static const IOPinCfg_t s_UartPins[] = UART_PINS;

#define UART_TXFIFO_MEMSIZE			CFIFO_MEMSIZE(2048)

alignas(4) static uint8_t s_UartTxFifoMem[UART_TXFIFO_MEMSIZE];

static const UARTCfg_t s_UartCfg = {
	.DevNo = NVM_DEMO_UART_DEVNO,
	.pIOPinMap = s_UartPins,
	.NbIOPins = sizeof(s_UartPins) / sizeof(IOPinCfg_t),
	.Rate = UART_BAUDRATE,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = true,
	.IntPrio = NVM_DEMO_UART_PRIO,
	.bFifoBlocking = true,
	.RxMemSize = 0,
	.pRxMem = NULL,
	.TxMemSize = UART_TXFIFO_MEMSIZE,
	.pTxMem = s_UartTxFifoMem,
	.bDMAMode = NVM_DEMO_UART_DMA,
};

static UART s_Uart;
#endif

#if NVM_DEMO_MEDIUM == 0

static NvmMcuIntrf s_MemIntrf;

#elif NVM_DEMO_MEDIUM == 1

static const IOPinCfg_t s_SpiPins[] = SPI_PINS_CFG;

// SPI clock, the board can set it
#ifndef NVM_DEMO_SPI_RATE
#define NVM_DEMO_SPI_RATE		8000000
#endif

static const SPICfg_t s_SpiCfg = {
	.DevNo = SPI_DEVNO,
	.Phy = SPI_PHY,
	.Mode = SPIMODE_MASTER,
	.pIOPinMap = s_SpiPins,
	.NbIOPins = sizeof(s_SpiPins) / sizeof(IOPinCfg_t),
	.Rate = NVM_DEMO_SPI_RATE,
	.DataSize = 8,
	.MaxRetry = 5,
	.BitOrder = SPIDATABIT_MSB,
	.DataPhase = SPIDATAPHASE_FIRST_CLK,
	.ClkPol = SPICLKPOL_HIGH,
	.ChipSel = SPICSEL_AUTO,
	.bDmaEn = false,
	.bIntEn = false,
	.IntPrio = 6,
	.EvtCB = NULL
};

static SPI s_MemIntrf;

#ifdef NVM_DEMO_CHIP_CFG
// The part of the board, from board.h
static const NvmCfg_t s_ChipCfg = NVM_DEMO_CHIP_CFG;
#else
// MX25R3235F : 32 Mbits NOR flash, 4K sector, 256 byte page. From the
// device database in nvm.h; another part is another entry here.
static const NvmCfg_t s_ChipCfg = {
	.DevNo = 0,
	.TotalSize = 32 * 1024 * 1024 / 8,
	.EraseSize = 4 * 1024,
	.PageSize = 256,
	.AddrSize = 3,
	.WrProtMask = 0x3C,				// BP0..BP3
	.WrProtPin = { -1, -1, },		// no pin on this part
};
#endif

#elif NVM_DEMO_MEDIUM == 2

static const IOPinCfg_t s_I2cPins[] = I2C_PINS_CFG;

static const I2CCfg_t s_I2cCfg = {
	.DevNo = I2C_DEVNO,
	.Type = I2CTYPE_STANDARD,
	.Mode = I2CMODE_MASTER,
	.pIOPinMap = s_I2cPins,
	.NbIOPins = sizeof(s_I2cPins) / sizeof(IOPinCfg_t),
	.Rate = 100000,
	.MaxRetry = 5,
	.AddrType = I2CADDR_TYPE_NORMAL,
	.NbSlaveAddr = 0,
	.SlaveAddr = {0,},
	.bDmaEn = false,
	.bIntEn = false,
	.IntPrio = 6,
	.EvtCB = NULL
};

static I2C s_MemIntrf;

// CAT24C32 : 32 Kbits I2C EEPROM, 2 byte address, 32 byte page, 5 ms write.
// No erase: a command value of 0 means the medium does not have it.
static const NvmCfg_t s_ChipCfg = {
	.DevNo = 0x50,					// I2C device address
	.TotalSize = 32 * 1024 / 8,
	.EraseSize = 0,					// overwrites directly
	.PageSize = 32,
	.AddrSize = 2,
	.WrProtPin = { -1, -1, },		// no pin on this part
	.WriteDelayUs = 5000,			// Twr
};

#endif

static Nvm s_Nvm;
static const unsigned s_PatternSize = 128;
static const char s_Pass[] = "PASS: all %u bytes read back exactly as written.\r\n";

#ifdef NVM_DEMO_USB_CDC
static bool UsbConsoleProcess(void)
{
	UsbCheckStatus();
	AppEvtHandlerExec();
	SysLogFlush(SysLogGet());
	return s_Cdc.IsPortOpen();
}
#endif

static int NvmTest(const char *&pInitial)
{
	NvmCfg_t cfg = {};
	uint32_t unit;
	uint64_t reserved;
	uint32_t offset;
	uint64_t start;
	alignas(4) uint8_t pattern[s_PatternSize];
	alignas(4) uint8_t readback[sizeof(pattern)];
	unsigned i;
	int count;

#if NVM_DEMO_MEDIUM == 0
	if (!NvmMcuCfgInit(cfg, NVM_DEMO_REGION_NO))
	{
		NvmPrint("Cannot configure reserved NVM region %d\r\n", NVM_DEMO_REGION_NO);
		return 1;
	}
	if (!s_MemIntrf.Init())
#elif NVM_DEMO_MEDIUM == 1
	cfg = s_ChipCfg;
	if (!s_MemIntrf.Init(s_SpiCfg))
#else
	cfg = s_ChipCfg;
	if (!s_MemIntrf.Init(s_I2cCfg))
#endif
	{
		NvmPrint("Memory interface init failed\r\n");
		return 1;
	}

	// Limit all offsets below to two scratch units.
	unit = cfg.EraseSize ? cfg.EraseSize : 256;
	reserved = 2ULL * unit;
#if NVM_DEMO_MEDIUM != 0
	reserved += (uint64_t)unit * NVM_DEMO_TOP_RESERVE_PAGES;
#endif
	if (unit < sizeof(pattern) || cfg.TotalSize < reserved)
	{
		NvmPrint("Test region too small\r\n");
		return 1;
	}
	start = cfg.TotalSize - reserved;
	if (!s_Nvm.Init(cfg, &s_MemIntrf, start, 2ULL * unit))
	{
		NvmPrint("NVM init failed\r\n");
		return 1;
	}
	NvmPrint("NVM demo: write 128 bytes and check that every byte reads back correctly\r\nTest region 0x%08lX, %lu bytes\r\n",
		   (unsigned long)(cfg.BaseAddr + start), (unsigned long)(2 * unit));
#if NVM_DEMO_MEDIUM == 1
	NvmPrint("Read 0x%02X, dummy %u, program 0x%02X\r\n",
		   cfg.RdCmd.Cmd ? cfg.RdCmd.Cmd : FLASH_CMD_READ, cfg.RdCmd.DummyCycle,
		   cfg.WrCmd.Cmd ? cfg.WrCmd.Cmd : FLASH_CMD_WRITE);
#endif

	// Read the same addresses before changing anything, so a power cycle
	// can be used to check whether the previous write was retained.
	offset = unit - sizeof(pattern) / 2;
	for (i = 0; i < sizeof(pattern); i++)
	{
		pattern[i] = (uint8_t)i;
	}
	count = s_Nvm.Read(offset, readback, sizeof(readback));
	if (count != sizeof(readback))
	{
		NvmPrint("Initial read failed (%d)\r\n", count);
		return 1;
	}
	if (memcmp(pattern, readback, sizeof(pattern)) == 0)
	{
		pInitial = "Before writing: found all 128 bytes of the test pattern in memory.\r\n";
	}
	else
	{
		pInitial = "Before writing: the test pattern is absent or incomplete.\r\n";
	}

	NvmPrint("%s", pInitial);

	if (cfg.EraseSize)
	{
		NvmPrint("Erasing 2 sectors at 0x%08lX...\r\n", (unsigned long)(cfg.BaseAddr + start));
		if (s_Nvm.Erase(0, 2 * unit) != 0)
		{
			NvmPrint("Erase failed\r\n");
			return 1;
		}
	}

	NvmPrint("Writing %u bytes (0x00 through 0x7F) at 0x%08lX across the boundary at 0x%08lX\r\n",
		   (unsigned)sizeof(pattern), (unsigned long)(cfg.BaseAddr + start + offset),
		   (unsigned long)(cfg.BaseAddr + start + unit));
	count = s_Nvm.Write(offset, pattern, sizeof(pattern));
	if (count != sizeof(pattern))
	{
		NvmPrint("Pattern write failed (%d)\r\n", count);
		return 1;
	}
	count = s_Nvm.Read(offset, readback, sizeof(readback));
	if (count != sizeof(readback) || memcmp(pattern, readback, sizeof(pattern)) != 0)
	{
		NvmPrint("Pattern readback failed (%d)\r\n", count);
		return 1;
	}

	NvmPrint(s_Pass, s_PatternSize);
	NvmPrint("To check retention, power the board off and on. Look for the test pattern before writing.\r\n");
	return 0;
}

int main()
{
	const char *pInitial = nullptr;
	int result;
#ifdef NVM_DEMO_USB_CDC
	bool open = true;
	bool current;

	if (!AppEvtHandlerInit(s_Events, sizeof(s_Events)) ||
		!UsbInit(&s_UsbCfg) || !s_Cdc.Init(s_CdcCfg) ||
		!SysLogInitNoTimer(SysLogGet(), &s_LogCfg, s_Cdc, 0, 0) || !UsbEnable(0))
	{
		return 1;
	}
	while (!UsbConsoleProcess())
	{
		// Wait for the host to assert DTR before starting the test.
	}
#else
	if (!s_Uart.Init(s_UartCfg))
	{
		return 1;
	}
#if defined(NDEBUG) || defined(NVM_DEMO_UART_RETARGET)
	UARTRetargetEnable(s_Uart, STDOUT_FILENO);
#endif
	setvbuf(stdout, NULL, _IONBF, 0);

#endif
	result = NvmTest(pInitial);
#ifndef NVM_DEMO_USB_CDC
	if (result != 0)
	{
		return result;
	}
#endif
	while (true)
	{
#ifdef NVM_DEMO_USB_CDC
		// Only replay saved results when DTR rises again.
		current = UsbConsoleProcess();
		if (current && !open)
		{
			if (pInitial)
			{
				NvmPrint("%s", pInitial);
			}
			if (result)
			{
				NvmPrint("NVM test failed.\r\n");
			}
			else
			{
				NvmPrint(s_Pass, s_PatternSize);
			}
		}
		open = current;
		__WFI();
#elif defined(NVM_DEMO_REPORT_INTERVAL_MS)
		// A USB serial adapter may reconnect after the startup messages.
		msDelay(NVM_DEMO_REPORT_INTERVAL_MS);
		NvmPrint("%s", pInitial);
		NvmPrint(s_Pass, s_PatternSize);
#else
		msDelay(1000);
#endif
	}
}
