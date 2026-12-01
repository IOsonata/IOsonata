/**-------------------------------------------------------------------------
@file	board.h

@brief	NUCLEO-L152RE board definitions for CorePowerTest.

@author	Hoang Nguyen Hoan
@date	Oct. 18, 2026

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
#define BOARD NUCLEO_L152RE
#include "stm32_boards.h"
#define UART_DEVNO BOARD_VCP_DEVNO
#define UART_RX_PORT IOPORTA
#define UART_RX_PIN 3
#define UART_RX_PINOP IOPINOP_FUNC7
#define UART_TX_PORT IOPORTA
#define UART_TX_PIN 2
#define UART_TX_PINOP IOPINOP_FUNC7

#define CORE_POWER_TEST_POLLING_CONSOLE 1
#define WAKE_BUT_PINOP IOPINOP_GPIO
#ifdef NUCLEO_L152RE_WAKE_PA0
// External button from PA0 (A0 / WKUP1) to 3.3 V, idle low.
#define WAKE_BUT_PORT IOPORTA
#define WAKE_BUT_PIN 0
#define WAKE_BUT_SENSE IOPINSENSE_HIGH_TRANSITION
#define WAKE_BUT_SYSTEM_OFF 1
#else
// B1 on PC13 pulls low. EXTI wakes from Stop on the falling edge.
#define WAKE_BUT_PORT IOPORTC
#define WAKE_BUT_PIN 13
#define WAKE_BUT_SENSE BOARD_BUT1_SENSE
#endif

#endif
