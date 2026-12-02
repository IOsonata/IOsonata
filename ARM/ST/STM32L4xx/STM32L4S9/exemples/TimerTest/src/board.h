/**-------------------------------------------------------------------------
@file	board.h

@brief	STM32L4S9 timer test wiring

Timer test report over LPUART1 at 1000000 baud 8N1, on the pins of the
TimerDemo of this target: PG8 RX, PG7 TX, function 8. The low frequency
timers run from the LSE crystal (g_McuOsc). The wiring is taken from the other
examples of this target and is not checked on a board.

@author	Hoang Nguyen Hoan
@date	Dec. 1, 2026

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

// LPUART1 is index 0 of the UART instances of the L4 UART driver
#define UART_DEVNO			0
#define UART_RX_PORT		IOPORTG
#define UART_RX_PIN			8
#define UART_RX_PINOP		IOPINOP_FUNC8
#define UART_TX_PORT		IOPORTG
#define UART_TX_PIN			7
#define UART_TX_PINOP		IOPINOP_FUNC8

// Interrupt priority of the UART and of the timers
#define TIMER_TEST_IRQ_PRIO 1

// TIM8 is DevNo 12. One of the preceding timers is the reference.
#define TIMER_TEST_MAX_HELD 11

#endif // __BOARD_H__
