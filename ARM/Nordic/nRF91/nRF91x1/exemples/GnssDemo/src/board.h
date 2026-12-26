/**-------------------------------------------------------------------------
@example	board.h

@brief	Board specific definitions, GNSS demo on the nRF91x1 DKs

For the nRF9161 DK and the nRF9151 DK, which use the same pins. The console
is UART0 on the interface MCU VCOM port.

@author	Hoang Nguyen Hoan
@date	Oct. 8, 2026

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

#include "board_wildthing51.h"

#include "coredev/iopincfg.h"
#include "modem_ipc_nrf91.h"
#include "gnss_nrf91.h"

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
#ifndef UART_BAUDRATE
#define UART_BAUDRATE	115200
#endif
#else
// Console, UART0 to the interface MCU (VCOM0)
#define UART_DEVNO			0
#define UART_RX_PORT		0
#define UART_RX_PIN			26
#define UART_RX_PINOP		1
#define UART_TX_PORT		0
#define UART_TX_PIN			27
#define UART_TX_PINOP		1
#endif

// Receiver: the GNSS of the modem, on the IPC interface of the modem
#define GNSS_RECEIVER		GnssNrf91
#define GNSS_INTRF			ModemIpcIntrf
#define GNSS_INTRF_CFG_T	ModemIpcIntrfCfg_t

// Configuration of the modem interface: Tmr the time base of the modem waits,
// Trig its trigger kept for them, Handler the interface event handler
#define GNSS_INTRF_CFG(Tmr, Trig, Handler)	{ \
	.IntPrio = 6, \
	.pTimer = Tmr, \
	.TimerTrigNo = Trig, \
	.EvtCB = Handler, \
}

// Timer of the time stamps and of the modem waits. The Bluetooth host over
// the HCI link has no timer of its own.
#define GNSS_TIMER_DEVNO	0

// Receiver command of the DK: COEX0 turns the LNA of the onboard GNSS antenna
// on while GNSS runs
#define GNSS_CMD_LIST		{ \
	"AT%XCOEX0=1,1,1565,1586" \
}

#endif
