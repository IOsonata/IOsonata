/**-------------------------------------------------------------------------
@file board.h

@brief Thingy:91 X and WildThing51 board definitions for nPM1300 test.

@license
MIT License

Copyright (c) 2026 I-SYST inc.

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
-------------------------------------------------------------------------*/
#ifndef __BOARD_H__
#define __BOARD_H__

#include "board_wildthing51.h"

#if defined(BOARD) && BOARD == WILDTHING51
#define UART_DEVNO	WILDTHING51_UART_DEVNO
#define UART_RX_PORT	WILDTHING51_UART_RX_PORT
#define UART_RX_PIN	WILDTHING51_UART_RX_PIN
#define UART_RX_PINOP	WILDTHING51_UART_RX_PINOP
#define UART_TX_PORT	WILDTHING51_UART_TX_PORT
#define UART_TX_PIN	WILDTHING51_UART_TX_PIN
#define UART_TX_PINOP	WILDTHING51_UART_TX_PINOP
#define UART_PINS	WILDTHING51_UART_PINS_CFG
#define UART_FLOWCTRL	UART_FLWCTRL_NONE
#define I2C_DEVNO	WILDTHING51_PMIC_I2C_DEVNO
#define I2C_SDA_PORT	WILDTHING51_PMIC_SDA_PORT
#define I2C_SDA_PIN	WILDTHING51_PMIC_SDA_PIN
#define I2C_SDA_PINOP	WILDTHING51_PMIC_SDA_PINOP
#define I2C_SCL_PORT	WILDTHING51_PMIC_SCL_PORT
#define I2C_SCL_PIN	WILDTHING51_PMIC_SCL_PIN
#define I2C_SCL_PINOP	WILDTHING51_PMIC_SCL_PINOP
#define NPM1300_TEST_BATTERY_MODEL	0
#define NPM1300_TEST_BOARD_NAME	"WildThing51"
#else
#define UART_DEVNO					0
#define UART_RX_PORT				0
#define UART_RX_PIN					0
#define UART_RX_PINOP				1
#define UART_TX_PORT				0
#define UART_TX_PIN					1
#define UART_TX_PINOP				1

#define I2C_DEVNO					2
#define I2C_SDA_PORT				0
#define I2C_SDA_PIN					9
#define I2C_SDA_PINOP				1
#define I2C_SCL_PORT				0
#define I2C_SCL_PIN					8
#define I2C_SCL_PINOP				1
#define NPM1300_TEST_BATTERY_MODEL	1
#define NPM1300_TEST_BOARD_NAME	"Thingy:91 X"
#endif


/* Destructive programming is disabled for the board-safe default test. */
#define NPM1300_TEST_PROGRAM_CHARGER	0
#define NPM1300_TEST_PROGRAM_RAILS	0

#endif
