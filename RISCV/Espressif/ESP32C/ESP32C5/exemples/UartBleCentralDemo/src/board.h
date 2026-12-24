/**-------------------------------------------------------------------------
@file	board.h

@brief	ESP32-C5 pin assignments for UartBleCentralDemo.

UART0 uses GPIO4 for TX and GPIO5 for RX, as the other ESP32-C5
examples. Use a 3.3 V UART adapter with a common ground. GPIO6 drives the
connection LED.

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
#define MCUOSC { {OSC_TYPE_XTAL, 48000000, 30, 0}, {OSC_TYPE_RC, 32000, 5000, 0}, false }

// The generic central defines the method constants after including board.h.
#define TARGET_BRIDGE_DEV_NAME	(BLE_SC_METHOD == BLE_SC_NONE ? "UARTDemo" : "BLESec")

// *** ESP32C5 UART console
#define UART_DMA_MODE			false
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

#define CONNECT_LED_PORT 0
#define CONNECT_LED_PIN 6
#define CONNECT_LED_LOGIC 1
#define LED_PINS { { 0, 6, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL } }

#endif
