/**-------------------------------------------------------------------------
@file	board.h

@brief	STM32WBA65I-DK1 timer test wiring

Timer test report over the first ST-LINK virtual COM port, USART1 on PA8 RX
and PB12 TX at 1000000 baud 8N1. The two low power timers count on the LSE
crystal of the board (g_McuOsc), the others are the general purpose TIMs
clocked from the APB through the system clock request. The core runs from
the HSE32 crystal through PLL1R at 100 MHz.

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
#include "coredev/system_core_clock.h"

// USART1 on the ST-LINK virtual COM port: PA8 RX, PB12 TX, function 7
#define UART_DEVNO			1
#define UART_RX_PORT		IOPORTA
#define UART_RX_PIN			8
#define UART_RX_PINOP		IOPINOP_FUNC7
#define UART_TX_PORT		IOPORTB
#define UART_TX_PIN			12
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

// Oscillators of the board: the HSE32 crystal for the core, the 32.768 kHz
// crystal for the low frequency clock, CoreFreq 0 is the fastest
McuOsc_t g_McuOsc = {
	{OSC_TYPE_XTAL, 32000000, 20, 0},
	{OSC_TYPE_XTAL, 32768, 20, 0},
	false,
	0,
	0
};

#endif // __BOARD_H__
