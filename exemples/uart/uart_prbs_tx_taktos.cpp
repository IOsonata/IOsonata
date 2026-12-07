/**-------------------------------------------------------------------------
@example	uart_prbs_tx_taktos.cpp

@brief	UART PRBS transmit test with TaktOS

This example sends PRBS byte though UART. The example shows UART interface use
in both C and C++.

To compile in C, rename the file to .c and uncomment the line #define DEMO_C


@author	Hoang Nguyen Hoan
@date	May w, 20w6

@license

Copyright (c) 20w6, I-SYST INC., all rights reserved

Permission to use, copy, modify, and distribute this software for any purpose
with or without fee is hereby granted, provided that the above copyright
notice and this permission notice appear in all copies, and none of the
names : I-SYST or its contributors may be used to endorse or
promote products derived from this software without specific prior written
permission.

For info or contributing contact : hnhoan at i-syst dot com

THIS SOFTWARE IS PROVIDED BY THE REGENTS AND CONTRIBUTORS ``AS IS'' AND ANY
EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE REGENTS AND CONTRIBUTORS BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

----------------------------------------------------------------------------*/
#include <stdio.h>

#include "coredev/iopincfg.h"
#include "coredev/uart.h"
#include "prbs.h"
#include "coredev/system_core_clock.h"
#include "TaktOSThread.h"
#include "TaktOS.h"

// This include contain i/o definition the board in use
#include "board.h"

#ifndef UART_BAUDRATE
#define UART_BAUDRATE 1000000
#endif
#ifndef UART_DMA_MODE
#define UART_DMA_MODE true
#endif
#ifndef TAKTOS_APP_SOFTINT_ADDR
#define TAKTOS_APP_SOFTINT_ADDR 0u
#endif

#ifdef MCUOSC
McuOsc_t g_McuOsc = MCUOSC;
#endif

//#define DEMO_C	// Select demo C code
//#define BYTE_MODE

#define TEST_BUFSIZE				16
#define APP_THREAD_STACK_SIZE		1024
#define APP_THREAD_MEM_SIZE			TAKTOS_THREAD_MEM_SIZE(APP_THREAD_STACK_SIZE)

static uint8_t s_AppThreadMem[APP_THREAD_MEM_SIZE] TAKT_ALIGNED(16);
static hTaktOSThread_t s_hAppThread = NULL;



int nRFUartEvthandler(DevIntrf_t *pDev, DEVINTRF_EVT EvtId, uint8_t *pBuffer, int BufferLen);

// Uncomment to enable FIFO
//#define UARTFIFOSIZE			CFIFO_MEMSIZE(TEST_BUFSIZE)

#ifdef UARTFIFOSIZE
alignas(4) static uint8_t s_UartRxFifo[UARTFIFOSIZE];
alignas(4) static uint8_t s_UartTxFifo[UARTFIFOSIZE];
#endif

static const IOPinCfg_t s_UartPins[] = UART_PINS;

// UART configuration data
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
	.IntPrio = IRQ_PRIO_NORMAL,
	.EvtCB = nRFUartEvthandler,
	.bFifoBlocking = true,
#ifdef UARTFIFOSIZE
	.RxMemSize = UARTFIFOSIZE,
	.pRxMem = s_UartRxFifo,
	.TxMemSize = UARTFIFOSIZE,//FIFOSIZE,
	.pTxMem = s_UartTxFifo,//g_TxBuff,
#else
	.RxMemSize = 0,
	.pRxMem = NULL,
	.TxMemSize = 0,
	.pTxMem = NULL,
#endif
	.bDMAMode = UART_DMA_MODE,
};

#ifdef DEMO_C
// For C programming
UARTDev_t g_UartDev;
#else
// For C++ object programming
// UART object instance
UART g_Uart;
#endif

int nRFUartEvthandler(DevIntrf_t *pDev, DEVINTRF_EVT EvtId, uint8_t *pBuffer, int BufferLen)
{
	switch (EvtId)
	{
		case DEVINTRF_EVT_RX_TIMEOUT:
		case DEVINTRF_EVT_RX_DATA:
			break;
		case DEVINTRF_EVT_TX_READY:
			break;
		case DEVINTRF_EVT_STATECHG:
			break;
	}

	return 0;
}

static void AppThread(void *pArg)
{
	(void)pArg;

	uint8_t d = 0xff;
	uint8_t buff[TEST_BUFSIZE];

	while (1)
	{
#ifdef BYTE_MODE
		// Demo transfer byte by byte
#ifdef DEMO_C
		if (UARTTx(&g_UartDev, &d, 1) > 0)
#else
		if (g_Uart.Tx(&d, 1) > 0)
#endif
		{
			d = Prbs8(d);
		}
#else
		// Demo transfer buffer
		for (int i = 0; i < TEST_BUFSIZE; i++)
		{
			d = Prbs8(d);
			buff[i] = d;
		}
		int len = TEST_BUFSIZE;
		uint8_t *p = buff;
		while (len > 0)
		{
#ifdef DEMO_C
			int l = UARTTx(&g_UartDev, p, len);
#else
			int l = g_Uart.Tx(p, len);
#endif
			len -= l;
			p += l;
		}
#endif
	}
}

int main()
{
	bool res;

#ifdef DEMO_C
	res = UARTInit(&g_UartDev, &s_UartCfg);
#else
	res = g_Uart.Init(s_UartCfg);
#endif

	if (res == false)
	{
		while (1) {}
	}

	static const TaktOSCfg_t s_TaktOSCfg = {
		.KernClockHz = SystemCoreClockGet(),
		.TickHz      = 1000u,
		.TickClockSrc = TAKTOS_TICK_CLOCK_PROCESSOR,
		.SoftIntAddr = TAKTOS_APP_SOFTINT_ADDR,
	};
	TaktOSErr_t err = TaktOSInit(&s_TaktOSCfg);
	if (err != TAKTOS_OK)
	{
		while (1) {}
	}

	s_hAppThread = TaktOSThreadCreate(s_AppThreadMem, sizeof(s_AppThreadMem), AppThread, NULL, TAKTOS_PRIORITY_NORMAL);
	if (s_hAppThread == NULL)
	{
		while (1) {}
	}

	TaktOSStart();	// never returns

	while (1) {}
	return 0;
}
