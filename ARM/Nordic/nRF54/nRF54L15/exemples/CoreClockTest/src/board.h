/**-------------------------------------------------------------------------
@example	board.h

@brief	Board definitions for nRF54L15 DK and IBK-NRF54L15 CorePowerTest

The DK uses UARTE30 on VCOM1, P0.01 RX and P0.00 TX, with Button 1
on P1.09. The IBK-NRF54L15 (schematic 03-231201-01 revision 0) has
P0.00 RXD, P0.01 TXD, S1 on P1.08 and S2 on P0.03.

@author	Hoang Nguyen Hoan
@date	Nov. 8, 2026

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

#include "coredev/iopincfg.h"

// Select BOARD using the project preprocessor definitions when required.
#define NORDIC_NRF54L15_DK	1
#define IBK_NRF54L15		2

#ifndef BOARD
#define BOARD			IBK_NRF54L15
#endif

// The console is UARTE30 on both boards.
#define UART_DEVNO			0

#if BOARD == IBK_NRF54L15

// IBK-NRF54L15: P0.00 RXD, P0.01 TXD (IDAP-Link header).
#define UART_RX_PORT		0
#define UART_RX_PIN			0
#define UART_RX_PINOP		1
#define UART_TX_PORT		0
#define UART_TX_PIN			1
#define UART_TX_PINOP		1

// S1 is active low on P1.08. S2 is active low on P0.03.
#define WAKE_BUT_PORT		1
#define WAKE_BUT_PIN		8
#define WAKE_BUT_PINOP		0

// RAM1 is unused by this example's linker script (normal data/stack use RAM).
#define POWER_DEMO_RAM_RET_TEST	1
#define POWER_DEMO_RAM_RET_ADDR	0x20020000UL
#define POWER_DEMO_RAM_RET_SIZE	32768UL
#define POWER_DEMO_RAM_DROP_ADDR	0x20028000UL
#define POWER_DEMO_RAM_DROP_SIZE	32768UL

#elif BOARD == NORDIC_NRF54L15_DK

// Nordic DK console (VCOM1).
#define UART_RX_PORT		0
#define UART_RX_PIN			1
#define UART_RX_PINOP		1
#define UART_TX_PORT		0
#define UART_TX_PIN			0
#define UART_TX_PINOP		1

// Button 1, active low.
#define WAKE_BUT_PORT		1
#define WAKE_BUT_PIN		9
#define WAKE_BUT_PINOP		0

#else
#error "Unsupported nRF54L15 CorePowerTest board"
#endif

// Same crystals on both boards: HFXO 32 MHz, 8 pF; LFXO 32.768 kHz, 9 pF.
// The last value is CoreFreq: 0 runs the test at the fastest, 128 MHz.
// 64000000 runs it at 64 MHz.
#define MCUOSC	{ \
	{ OSC_TYPE_XTAL, 32000000, 20, 80 }, \
	{ OSC_TYPE_XTAL, 32768, 20, 90 }, \
	false, \
	0, \
	0 \
}


// Test core oscillator selection. Shared HFXO ownership has its own test.
#define CLOCK_DEMO_IRQ_PRIORITY 1

// UART interrupts are enabled by the shared test; this board uses EasyDMA.
#define CORE_CLOCK_TEST_UART_DMA true

#endif
