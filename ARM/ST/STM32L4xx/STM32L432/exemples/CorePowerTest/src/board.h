/**-------------------------------------------------------------------------
@example	board.h

@brief	Board specific definitions

This file contains all I/O definitions for a specific board for the
application firmware.  This files should be located in each project and
modified to suit the need for the application use case.

@author	Hoang Nguyen Hoan
@date	Nov. 16, 2016

@license

Copyright (c) 2016, I-SYST inc., all rights reserved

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

// Board, one of the names in stm32_boards.h. This STM32L432 project builds for
// NUCLEO_L432KC.
#define BOARD				NUCLEO_L432KC

#include "stm32_boards.h"

// Output on the ST-LINK virtual COM port, 1 Mbaud 8N1 in Release (Debug prints
// with semihosting): USART2 (DevNo 2) RX PA15 AF3, TX PA2 AF7, the
// BOARD_VCP_PINS of stm32_boards.h
#define UART_DEVNO			BOARD_VCP_DEVNO
#define UART_RX_PORT		IOPORTA
#define UART_RX_PIN			15
#define UART_RX_PINOP		IOPINOP_FUNC3
#define UART_TX_PORT		IOPORTA
#define UART_TX_PIN			2
#define UART_TX_PINOP		IOPINOP_FUNC7

// Momentary contact from A0 (PA0, WKUP1) to GND. The input has a pull-up.
#define WAKE_BUT_PORT			IOPORTA
#define WAKE_BUT_PIN			0
#define WAKE_BUT_PINOP		IOPINOP_GPIO
#define WAKE_BUT_SENSE		IOPINSENSE_LOW_TRANSITION
#define WAKE_BUT_SYSTEM_OFF		1
#define CORE_POWER_TEST_UART_OFF	1

// The linker places data and stack in SRAM1. Test a 4 KiB region of SRAM2.
#define POWER_DEMO_RAM_RET_TEST	1
#define POWER_DEMO_RAM_RET_ADDR	0x10000000UL
#define POWER_DEMO_RAM_RET_SIZE	4096UL

#endif
