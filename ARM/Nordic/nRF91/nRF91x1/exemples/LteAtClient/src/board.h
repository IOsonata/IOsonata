/**-------------------------------------------------------------------------
@example	board.h

@brief	Board configuration for LteAtClient on WildThing51 and nRF91x1 DKs

Select BOARD=WILDTHING51 for the nRF52840 USB bridge at 115200 baud.
Without BOARD, the nRF9151/nRF9161 DK uses UART0 VCOM at 1000000 baud.

@author	Hoang Nguyen Hoan
@date	Dec. 28, 2026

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

// Preserve the earlier -DTHINGY91X selection. Prefer BOARD=THINGY91X.
#if defined(THINGY91X) && !defined(BOARD)
#define BOARD THINGY91X
#endif
#include "board_thingy91x.h"
#include "board_wildthing51.h"

#include "coredev/iopincfg.h"

// Select BOARD=THINGY91X or BOARD=WILDTHING51. The DK uses VCOM0.
#if defined(BOARD) && (BOARD == WILDTHING51 || BOARD == THINGY91X)

// The nRF9151 configures the shared PMIC before starting the modem.
// Set PMIC_ENABLE to 0 to omit this example's PMIC initialization.
#ifndef PMIC_ENABLE
#define PMIC_ENABLE			1
#endif
#if PMIC_ENABLE
#include "pwrmgnt/pm_npm1300.h"
#define PMIC_DEV			PmnPM1300
#if BOARD == THINGY91X
#define PMIC_I2C_DEVNO		THINGY91X_PMIC_I2C_DEVNO
#define PMIC_I2C_PINS		THINGY91X_PMIC_PINS_CFG
#else
#define PMIC_I2C_DEVNO		WILDTHING51_PMIC_I2C_DEVNO
#define PMIC_I2C_PINS		WILDTHING51_PMIC_PINS_CFG
#endif

// USB source must support this current. Set 0 to keep the existing limit.
#ifndef PMIC_INPUT_CURRENT_MA
#define PMIC_INPUT_CURRENT_MA	500
#endif

// USB-only bring-up: keep the regulator voltages and disable charging.
// Supply the actual battery profile before enabling charging.
#define PMIC_CFG { \
	.DevAddr = NPM1300_I2C_7BITS_ADDR, \
	.pVout = nullptr, \
	.NbVout = 0, \
	.VEndChrg = 0, \
	.ChrgCurr = 0, \
	.ChrgTimeout = 0, \
	.pBatProf = nullptr, \
	.bIntEn = false, \
	.IntPrio = 6, \
	.OffSwPin = -1, \
	.OffSwHold = 0, \
	.pLed = nullptr, \
	.NbLed = 0, \
	.pEvtHandler = nullptr, \
}
#endif

#if BOARD == THINGY91X
#define UART_RX_PIN	THINGY91X_UART_RX_PIN
#define UART_TX_PIN	THINGY91X_UART_TX_PIN
#ifndef UART_BAUDRATE
#define UART_BAUDRATE	115200
#endif
#else
#define UART_RX_PIN	WILDTHING51_UART_RX_PIN
#define UART_TX_PIN	WILDTHING51_UART_TX_PIN
#ifndef UART_BAUDRATE
#define UART_BAUDRATE	115200
#endif
#endif
#else
#define UART_RX_PIN			26
#define UART_TX_PIN			27
#endif

#define UART_DEVNO			0
#define UART_RX_PORT		0
#define UART_RX_PINOP		1
#define UART_TX_PORT		0
#define UART_TX_PINOP		1

// Timer used by the modem library waits.
#define LTE_TIMER_DEVNO		0

// Configure the Thingy antenna tuner before RF activity, then persist it.
// Run this example once before the LTE examples, and again after modem erasure.
// PMIC initialization remains independent of these modem settings.
#if defined(BOARD) && BOARD == THINGY91X
#ifndef MODEM_INIT_CMDS
#define MODEM_INIT_CMDS { \
	"AT%XMIPIRFFEDEV=1,4,71,198,248", \
	"AT%XMIPIRFFECTRL=1,0,1,28,248", \
	"AT%XMIPIRFFECTRL=1,1,1,28,56,13,0,0,8,8,715,4,4,770,12,12,829,11,11,863,130,130,892,1,1,939,129,129,978,26,26,1042,8,8,1118,4,4,1270,12,12,1386,14,14,1523,130,130,2200", \
	"AT%XMIPIRFFECTRL=1,2,1,28,184", \
	"AT%XMIPIRFFECTRL=1,3,1,28,184", \
	"AT%XCOEX0=1,1,1565,1586", \
	"AT+CFUN=0", \
}
#endif
#endif

#endif
