/**-------------------------------------------------------------------------
@example	board.h

@brief	Board specific definitions

This file contains all I/O definitions for a specific board for the
application firmware.  This files should be located in each project and
modified to suit the need for the application use case.

@author	Hoang Nguyen Hoan
@date	Dec. 1, 2026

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

// nRF7120 DK

// Console, the SysLog output: UARTE20
#define UART_DEVNO			1
#define UART_RX_PORT		1
#define UART_RX_PIN			1
#define UART_RX_PINOP		1
#define UART_TX_PORT		1
#define UART_TX_PIN			0
#define UART_TX_PINOP		1

// Select 64000000, 128000000 or 256000000 Hz for CoreClockTest.
#ifndef CORE_CLOCK_TEST_EXPECTED_STARTUP_HZ
#define CORE_CLOCK_TEST_EXPECTED_STARTUP_HZ	256000000UL
#endif

#define MCUOSC	{ \
	{ OSC_TYPE_XTAL, 64000000, 20, 0 }, \
	{ OSC_TYPE_XTAL, 32768, 20, 140 }, \
	false, \
	0, \
	CORE_CLOCK_TEST_EXPECTED_STARTUP_HZ \
}

#define CLOCK_DEMO_IRQ_PRIORITY 1

// UART interrupts are enabled by the shared test; this board uses EasyDMA.
#define CORE_CLOCK_TEST_UART_DMA true

#endif // __BOARD_H__
