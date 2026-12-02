/**-------------------------------------------------------------------------
@example	board.h

@brief	Board specific definitions

This file contains all I/O definitions for a specific board for the
application firmware.  This files should be located in each project and
modified to suit the need for the application use case.

@author	Hoang Nguyen Hoan
@date	Oct. 21, 2026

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

#define BOARD				NUCLEO_L152RE
#include "stm32_boards.h"

#define UART_RETARGET
#define UART_DEVNO			BOARD_UART_DEVNO
#define UART_RX_PORT		IOPORTA
#define UART_RX_PIN			3
#define UART_RX_PINOP		IOPINOP_FUNC7
#define UART_TX_PORT		IOPORTA
#define UART_TX_PIN			2
#define UART_TX_PINOP		IOPINOP_FUNC7

// X-NUCLEO-53L0A1 center sensor, I2C1 (SDA, SCL).
#define I2C_DEVNO			0
#define I2C_PINS			STM32_BOARD_I2C(IOPORTB, 9, IOPINOP_FUNC4, IOPORTB, 8, IOPINOP_FUNC4)
// The shield stays powered when the only I2C master resets.
#define DIST_I2C_CLEAR_ON_BOOT
#define DIST_DISPLAY_53L0A1_ADDR	0x42
#define VL53L0X

#endif // __BOARD_H__
