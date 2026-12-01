/**-------------------------------------------------------------------------
@file	board.h

@brief	Power and wake demo on the FPB-R9A02G021

@author	Hoang Nguyen Hoan
@date	Nov. 16, 2026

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
#ifndef __BOARD_H__
#define __BOARD_H__

#include "coredev/iopincfg.h"
#include "system_r9a02.h"

// FPB-R9A02G021 LED1 P107 and LED2 P100, active high
#define LED1_PORT			1
#define LED1_PIN			7
#define LED1_PINOP			IOPINOP_GPIO

#define LED2_PORT			1
#define LED2_PIN			0
#define LED2_PINOP			IOPINOP_GPIO

#define LED_PINS_MAP		{ \
	{LED1_PORT, LED1_PIN, LED1_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{LED2_PORT, LED2_PIN, LED2_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

// SAU UART0 on the on-board J-Link OB virtual COM port, R31 and R33 fitted
// and E56 closed (board defaults):
// TxD0_B P302, RxD0_B P303. PSEL 0x11 (SAU) is IOPINOP_FUNC16.
// Configure RX before TX in the pin map.
#define UART_DEVNO			0
#define UART_RX_PORT		3
#define UART_RX_PIN			3
#define UART_RX_PINOP		IOPINOP_FUNC16

#define UART_TX_PORT		3
#define UART_TX_PIN			2
#define UART_TX_PINOP		IOPINOP_FUNC16

#define UART_PINS			{ \
	{UART_RX_PORT, UART_RX_PIN, UART_RX_PINOP, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{UART_TX_PORT, UART_TX_PIN, UART_TX_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

#define UART_BAUDRATE		1000000

// The LOCO runs about 1 percent fast untrimmed: TimerTest calibrates it
// against the CPU clock after the first call, then times the timers
#define TIMER_TEST_LF_CALIBRATE

// What it found: the status, then each measure as trim:error in ppm
#define TIMER_TEST_LF_CALIBRATE_REPORT() \
	do { \
		uint32_t m; \
		TimerTestPrint("LOCO status %u, trim %d, %u measures, rate %u Hz\r\n", \
			(unsigned)g_R9a02LocoStatus, (int)g_R9a02LocoTrim, (unsigned)g_R9a02LocoMeasures, \
			(unsigned)R9a02LocoFreqGet()); \
		for (m = 0U; m < g_R9a02LocoMeasures; m++) \
		{ \
			TimerTestPrint("LOCO measure %u: trim %d, error %d ppm\r\n", (unsigned)m, \
				(int)g_R9a02LocoLogTrim[m], (int)g_R9a02LocoLogPpm[m]); \
		} \
	} while (0)

#endif
