/**-------------------------------------------------------------------------
@file	board.h

@brief	STM32F301x8 test wiring on the NUCLEO-F302R8 pin map

Timer test report over the ST-LINK virtual COM port at 1000000 baud 8N1. The
timers are the general purpose TIMs, clocked from the APB through the system
clock request. The clock is the HSI through the PLL, the weak g_McuOsc of the system file.

@author	Hoang Nguyen Hoan
@date	Dec. 2, 2026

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

// No F301x8 board exists. The pins are those of the NUCLEO-F302R8,
// the F301x8 has the same pins.

#include "coredev/iopincfg.h"

// USART2 on the ST-LINK virtual COM port: PA3 RX, PA2 TX, function 7
#define UART_DEVNO			1
#define UART_RX_PORT		IOPORTA
#define UART_RX_PIN			3
#define UART_RX_PINOP		IOPINOP_FUNC7
#define UART_TX_PORT		IOPORTA
#define UART_TX_PIN			2
#define UART_TX_PINOP		IOPINOP_FUNC7

// No flow control
#define UART_CTS_PORT		-1
#define UART_CTS_PIN		-1
#define UART_CTS_PINOP		IOPINOP_GPIO
#define UART_RTS_PORT		-1
#define UART_RTS_PIN		-1
#define UART_RTS_PINOP		IOPINOP_GPIO

// Interrupt mode, no DMA on the console
#define UART_INT_MODE		true
#define UART_DMA_MODE		false
#define UART_INT_PRIO		2

// Interrupt priority of the UART and of the timers
#define TIMER_TEST_IRQ_PRIO 1

#endif // __BOARD_H__
