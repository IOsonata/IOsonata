/**-------------------------------------------------------------------------
@example	board.h

@brief	Board specific definitions

This file contains all I/O definitions for a specific board for the
application firmware.  This files should be located in each project and
modified to suit the need for the application use case.

@author	Hoang Nguyen Hoan
@date	Jan. 2, 2027

@license

MIT License

Copyright (c) 2027, I-SYST inc., all rights reserved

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

// Board, one of the names in stm32_boards.h. This STM32L476 project builds for
// B_L475E_IOT01A (B-L475E-IOT01A and B-L475E-IOT01A2, STM32L475VG).
#define BOARD				B_L475E_IOT01A

#include "stm32_boards.h"

// Output on USART1, the ST-LINK virtual COM port, 1000000 baud 8N1. The
// Release build prints there, the Debug build uses semihosting.
#define UART_RETARGET
#define UART_DEVNO			BOARD_VCP_DEVNO
#define UART_RX_PORT		IOPORTB
#define UART_RX_PIN			7
#define UART_RX_PINOP		IOPINOP_FUNC7
#define UART_TX_PORT		IOPORTB
#define UART_TX_PIN			6
#define UART_TX_PINOP		IOPINOP_FUNC7

// SM-LSM6DSV32X-MMC5983MA module as shipped, on the Arduino connectors:
//
//	Module			Board
//	1 VCC			3V3
//	2 I_SCL			D13 PA5, SPI1 SCK, also LD1
//	3 I_SDA			D11 PA7, SPI1 MOSI
//	4 I_MISO		D12 PA6, SPI1 MISO
//	5 I_CS			D10 PA2, GPIO
//	7 GND			GND
//	9 M_SDA			D14 PB9, I2C1 SDA
//	10 M_SCK		D15 PB8, I2C1 SCL
//	13 VDDIO		3V3

// SPI1 (DevNo 0), AF5
#define SPI_DEVNO			0
#define SPI_PINS			{ \
	{IOPORTA, 5, IOPINOP_FUNC5, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{IOPORTA, 6, IOPINOP_FUNC5, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{IOPORTA, 7, IOPINOP_FUNC5, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{IOPORTA, 2, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL}, \
}

// I2C1 (DevNo 0), AF4
#define I2C_DEVNO			0
#define I2C_PINS			STM32_BOARD_I2C(IOPORTB, 9, IOPINOP_FUNC4, IOPORTB, 8, IOPINOP_FUNC4)

// LSM6DSV32X on the first chip select, full scale in g
#define IMU_MODEL			LSM6DSV_MODEL_32X
#define IMU_CS_IDX			0
#define IMU_ACCEL_SCALE		4

#endif // __BOARD_H__
