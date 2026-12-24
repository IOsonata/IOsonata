/**-------------------------------------------------------------------------
@file	board.h

@brief	Board specific definitions

This file contains all I/O definitions for a specific board for the
application firmware.  This files should be located in each project and
modified to suit the need for the application use case.

ESP32C5 UartBleDemo console: UART0 TX on GPIO4, RX on GPIO5, as the other
ESP32-C5 examples.
Use a 3.3 V UART adapter with common ground.

PinOp on ESP32 follows the canonical IOsonata convention: a pin's
alternate function is selected by IOPINOP_FUNCn macros (or equivalent
chip-specific aliases).  For ESP32 the IOPinConfig() in
iopincfg_esp32.c interprets the value as a GPIO matrix signal index:

    IOPINOP_GPIO        : plain GPIO, controlled via GPIO_OUT/IN_REG
    IOPINOP_FUNC0 + n   : route matrix signal n to/from this pin

Direction (IOPinDir_INPUT vs IOPINDIR_OUTPUT) selects which side of the
matrix is programmed.  The board gives the signal index n from the
GPIO matrix signal table of the chip.

@author	Hoang Nguyen Hoan
@date	May 2026

@license

Copyright (c) 2026, I-SYST inc., all rights reserved

Permission to use, copy, modify, and distribute this software for any purpose
with or without fee is hereby granted, provided that the above copyright
notice and this permission notice appear in all copies, and none of the
names : I-SYST or its contributors may be used to endorse or
promote products derived from this software without specific prior written
permission.

For info or contributing contact : hnhoan at i-syst dot com

THIS SOFTWARE IS PROVIDED BY THE REGENTS AND CONTRIBUTORS ``AS IS'' AND ANY
EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE REGENTS OR CONTRIBUTORS BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

----------------------------------------------------------------------------*/

#ifndef __BOARD_H__
#define __BOARD_H__


#include "coredev/iopincfg.h"

// ESP32-C5 modules carry a 48 MHz crystal. For a 40 MHz board set 40000000.
// The radio refuses a value that differs from the crystal the chip detected.
#define MCU_OSC { {OSC_TYPE_XTAL, 48000000, 30, 0}, {OSC_TYPE_RC, 32000, 5000, 0}, false }

// *** ESP32C5 UART console
#define UART_DEVNO          0

#define UART_RX_PORT        0
#define UART_RX_PIN         5
#define UART_RX_PINOP       IOPINOP_FUNC6

#define UART_TX_PORT        0
#define UART_TX_PIN         4
#define UART_TX_PINOP       IOPINOP_FUNC6

#define UART_CTS_PORT       -1
#define UART_CTS_PIN        -1
#define UART_CTS_PINOP      IOPINOP_GPIO

#define UART_RTS_PORT       -1
#define UART_RTS_PIN        -1
#define UART_RTS_PINOP      IOPINOP_GPIO

#define UART_PINS           { \
	{ UART_RX_PORT,  UART_RX_PIN,  UART_RX_PINOP,  IOPINDIR_INPUT,  IOPINRES_NONE, IOPINTYPE_NORMAL }, \
	{ UART_TX_PORT,  UART_TX_PIN,  UART_TX_PINOP,  IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL }, \
	{ UART_CTS_PORT, UART_CTS_PIN, UART_CTS_PINOP, IOPINDIR_INPUT,  IOPINRES_NONE, IOPINTYPE_NORMAL }, \
	{ UART_RTS_PORT, UART_RTS_PIN, UART_RTS_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL }, \
}

#define CONNECT_LED_PORT 0
#define CONNECT_LED_PIN 6
#define CONNECT_LED_LOGIC 1
// BOOT button on GPIO28
#define BUTTON_PINS { { 0, 28, IOPINOP_GPIO, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL } }
#define LED_PINS { { 0, 6, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL } }

#endif
