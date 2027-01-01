/**-------------------------------------------------------------------------
@example	board.h

@brief	Board specific definitions, crypto hardware tests on the nRF9161 and nRF9151 DK

The console is UART0 on the interface MCU VCOM port.

@author	Hoang Nguyen Hoan
@date	Oct. 7, 2026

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

#include "board_thingy91x.h"

#if defined(BOARD) && BOARD == THINGY91X
#define UART_DEVNO	THINGY91X_UART_DEVNO
#define UART_RX_PORT	THINGY91X_UART_RX_PORT
#define UART_RX_PIN	THINGY91X_UART_RX_PIN
#define UART_RX_PINOP	THINGY91X_UART_RX_PINOP
#define UART_TX_PORT	THINGY91X_UART_TX_PORT
#define UART_TX_PIN	THINGY91X_UART_TX_PIN
#define UART_TX_PINOP	THINGY91X_UART_TX_PINOP
#define UART_PINS	THINGY91X_UART_PINS_CFG
#define UART_FLOWCTRL	UART_FLWCTRL_NONE
#ifndef UART_BAUDRATE
#define UART_BAUDRATE	115200
#endif
#else

#include "coredev/iopincfg.h"

// Console, UART0 to the interface MCU (VCOM0)
#define UART_RETARGET
#define UART_DEVNO			0
#define UART_RX_PORT		0
#define UART_RX_PIN			26
#define UART_RX_PINOP		1
#define UART_TX_PORT		0
#define UART_TX_PIN			27
#define UART_TX_PINOP		1

#endif // Board selection

#endif
