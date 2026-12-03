/**-------------------------------------------------------------------------
@file	board.h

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

// LED0
#define LED0_PORT			0	// Port 0
#define LED0_PIN			9
#define LED0_PINOP			IOPINOP_GPIO

// LED1
#define LED1_PORT			0	// Port 0
#define LED1_PIN			8
#define LED1_PINOP			IOPINOP_GPIO

#define LED2_PORT			0
#define LED2_PIN			7
#define LED2_PINOP			IOPINOP_GPIO

#define UART_DEVNO			4
#if defined(RE01_1500KB_CFB)
// EK-RE01 1500KB USB2 serial bridge, SCI4.
#define UART_RX_PORT		8
#define UART_RX_PIN			13
#define UART_TX_PORT		8
#define UART_TX_PIN			12
#else
#define UART_RX_PORT		2
#define UART_RX_PIN			2
#define UART_TX_PORT		2
#define UART_TX_PIN			3
#endif
#define UART_RX_PINOP		IOPINOP_FUNC3
#define UART_TX_PINOP		IOPINOP_FUNC3

#define LED_PINS_MAP	{ \
	{LED0_PORT, LED0_PIN, LED0_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{LED1_PORT, LED1_PIN, LED1_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{LED2_PORT, LED2_PIN, LED2_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

#define UART_PINS			{ \
	{UART_RX_PORT, UART_RX_PIN, UART_RX_PINOP, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},\
	{UART_TX_PORT, UART_TX_PIN, UART_TX_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},}


// P4.10 supports IRQ2 in Standby and IRQ2-DS in Deep Standby.
// Connect a normally-open button to ground; EK-RE01 uses this pin for SW3.
#define WAKE_BUT_PORT 4
#define WAKE_BUT_PIN 10
#define WAKE_BUT_PINOP IOPINOP_GPIO
#define WAKE_BUT_SENSE IOPINSENSE_LOW_TRANSITION
#define UART_BAUDRATE 1000000
// The RE01 SCI driver supports polling or interrupts. It rejects DMA.
#define CORE_POWER_TEST_POLLING_CONSOLE 1

#if defined(RE01_1500KB_CFB) && !defined(CHIP_VERSION_WS1)
#define WAKE_BUT_SYSTEM_OFF 1
#define CORE_POWER_TEST_OFF_STATUS(PrintPair) \
	PrintPair("System OFF SYOCDCR 0x", SYSTEM->SYOCDCR, ", PWSTF 0x", SYSTEM->PWSTF, "\r\n")
// SW3 must reach the dedicated Deep Standby input on a falling edge.
#define CORE_POWER_TEST_OFF_PIN_ARMED() \
	((SYSTEM->DPSIER0 & SYSTEM_DPSIER0_DIRQ2E_Msk) != 0 && \
	 (SYSTEM->DPSIEGR0 & SYSTEM_DPSIEGR0_DIRQ2EG_Msk) == 0)
#endif

#endif // __BOARD_H__
