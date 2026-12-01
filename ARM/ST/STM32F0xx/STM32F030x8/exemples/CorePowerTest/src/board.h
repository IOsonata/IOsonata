/**-------------------------------------------------------------------------
@file	board.h

@brief	STM32F0308-DISCO (STM32F030R8, UM1658) test wiring

Power test report over USART1 at 1000000 baud.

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

// B1 user button on PA0, active high. PA0 is the WKUP1 pin: its rising edge
// wakes the MCU from Stop and from Standby.
#define WAKE_BUT_PORT		IOPORTA
#define WAKE_BUT_PIN		0
#define WAKE_BUT_PINOP		IOPINOP_GPIO
#define WAKE_BUT_SENSE		IOPINSENSE_HIGH_TRANSITION
#define WAKE_BUT_SYSTEM_OFF	1
#define CORE_POWER_TEST_WAKE_INT_PRIO 3

#endif // __BOARD_H__
