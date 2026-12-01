/**-------------------------------------------------------------------------
@file	board.h

@brief	STM32F0308-DISCO (STM32F030R8, UM1658) test wiring

Clock test report over USART1 at 1000000 baud.

@author	Hoang Nguyen Hoan
@date	Nov. 30, 2026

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

// USART1 on PA10 RX and PA9 TX, function 1. The board has no virtual COM
// port: connect a 3.3 V USB serial adapter to these two pins.
#define UART_DEVNO			0
#define UART_RX_PORT		IOPORTA
#define UART_RX_PIN			10
#define UART_RX_PINOP		IOPINOP_FUNC1
#define UART_TX_PORT		IOPORTA
#define UART_TX_PIN			9
#define UART_TX_PINOP		IOPINOP_FUNC1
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

// A 100 ms sample with interrupts masked takes 25000 of TIM6's 65536 ticks.
#define CORE_CLOCK_TEST_HF_TIMER_FREQ 250000U

// CoreClockTest has no wake pin profile, CorePowerTest tests the button.
// The clock set is the internal oscillator: the crystal of this board is not
// assumed.
#define CLOCK_DEMO_IRQ_PRIORITY 1

#endif // __BOARD_H__
