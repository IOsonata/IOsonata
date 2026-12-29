/**-------------------------------------------------------------------------
@example	uart_retarget_demo.cpp


@brief	UART retarget demo

Demo code using IOsonata library to show how to remap stdio in/out over UART.
This is to allow using the standard printf/scanf functionality through UART interface.


@author	Hoang Nguyen Hoan
@date	Nov. 16, 2016

@license

Copyright (c) 2016, I-SYST inc., all rights reserved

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
DISCLAIMED. IN NO EVENT SHALL THE REGENTS OR CONTRIBUTORS BE LIABLE FOR ANY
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
#include "stddev.h"
#include "coredev/system_core_clock.h"

// This include contain i/o definition the board in use
#include "board.h"

// define this for your board if different oscillator than the library default
#ifdef MCUOSC
McuOsc_t g_McuOsc = MCUOSC;
#endif

//#define DEMO_C
//#define USE_GETCHAR

int nRFUartEvthandler(DevIntrf_t *pDev, DEVINTRF_EVT EvtId, uint8_t *pBuffer, int BufferLen);

#ifndef UARTFIFOSIZE
#define UARTFIFOSIZE			CFIFO_MEMSIZE(256)
#endif
#ifndef UART_INT_MODE
#define UART_INT_MODE true
#endif
#ifndef UART_DMA_MODE
#define UART_DMA_MODE true
#endif
#ifndef UART_BAUDRATE
#define UART_BAUDRATE 1000000
#endif

#ifdef UARTFIFOSIZE
alignas(4) static uint8_t s_UartRxFifo[UARTFIFOSIZE];
alignas(4) static uint8_t s_UartTxFifo[UARTFIFOSIZE];
#endif

#ifdef UART_PINS
static IOPinCfg_t s_UartPins[] = UART_PINS;
#else
static IOPinCfg_t s_UartPins[] = {
	{UART_RX_PORT, UART_RX_PIN, UART_RX_PINOP, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},	// RX
	{UART_TX_PORT, UART_TX_PIN, UART_TX_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},	// TX
	{UART_CTS_PORT, UART_CTS_PIN, UART_CTS_PINOP, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},	// CTS
	{UART_RTS_PORT, UART_RTS_PIN, UART_RTS_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},// RTS
};

#endif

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
	.bIntMode = UART_INT_MODE,
	.IntPrio = 1,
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

#ifdef BOARD_OSC
McuOsc_t g_McuOsc = BOARD_OSC;
#endif

int nRFUartEvthandler(DevIntrf_t *pDev, DEVINTRF_EVT EvtId, uint8_t *pBuffer, int BufferLen)
{
	int cnt = 0;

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

	return cnt;
}

int main()
{
	bool res;
	char buff[512];
#ifdef USE_GETCHAR
	char c;
#endif

#ifdef DEMO_C
	res = UARTInit(&g_UartDev, &s_UartCfg);
	if (!res)
	{
		return 1;
	}
	UARTRetargetEnable(&g_UartDev, STDIN_FILENO);
	UARTRetargetEnable(&g_UartDev, STDOUT_FILENO);
#else
	res = g_Uart.Init(s_UartCfg);
	if (!res)
	{
		return 1;
	}
	UARTRetargetEnable(g_Uart, STDIN_FILENO);
	UARTRetargetEnable(g_Uart, STDOUT_FILENO);
#endif

	// Retargeted input reads one character at a time; do not use libc buffering.
	setvbuf(stdin, NULL, _IONBF, 0);
	setvbuf(stdout, NULL, _IONBF, 0);

	printf("Hello, welcome to UART retarget demo\r\n");
	while(1)
	{
#ifdef USE_GETCHAR
		printf("Please type something\r\n");
		c = getchar();
		printf("You typed : '%c'\r\n", c);
#else
		printf("Please type something then press enter\r\n");
		if (scanf("%511s", buff) == 1)
			printf("You typed : '%s'\r\n", buff);
#endif
	}
	return 0;
}
