/**-------------------------------------------------------------------------
@file	board.h

@brief	Board specific definitions

This file contains the I/O definitions for this application firmware.
Keep it in the application project and modify it for the hardware in use.
The pins are those of the SAM D11 Xplained Pro.

@author	Hoang Nguyen Hoan
@date	Nov. 28, 2026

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

// Transmit test results to EDBG on SERCOM2, PA10 function D, pad 2.
#define UART_DEVNO			2
#define UART_RX_PORT		IOPORTA
#define UART_RX_PIN			-1
#define UART_RX_PINOP		IOPINOP_PERIPHD
#define UART_TX_PORT		IOPORTA
#define UART_TX_PIN			10
#define UART_TX_PINOP		IOPINOP_PERIPHD

// Interrupt priority of the UART and of the timers
#define TIMER_TEST_IRQ_PRIO 1

// The test of all the timers does not fit the 16 KB flash. The test of one
// timer fits in a Debug build printing through semihosting: DevNo 0 is the
// RTC, 1 and 2 TC1 and TC2, 3 TCC0, 4 SysTick.
#ifndef TIMER_TEST_DEVNO
#define TIMER_TEST_DEVNO	0
#endif
#define TIMER_TEST_SEMIHOST

#endif // __BOARD_H__
