/**-------------------------------------------------------------------------
@example	board.h

@brief	Board specific definitions

This file contains all I/O definitions for a specific board for the
application firmware.  This files should be located in each project and
modified to suit the need for the application use case.

@author	Hoang Nguyen Hoan
@date	Jan. 2, 2027

@license

Copyright (c) 2026-2027, I-SYST inc., all rights reserved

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

// nRF7120 DK, first virtual COM port on UARTE20
#define UART_RETARGET
#define UART_DEVNO				1
#define UART_RX_PORT			1
#define UART_RX_PIN				1
#define UART_RX_PINOP			1
#define UART_TX_PORT			1
#define UART_TX_PIN				0
#define UART_TX_PINOP			1
#define UART_CTS_PORT			1
#define UART_CTS_PIN			3
#define UART_CTS_PINOP			1
#define UART_RTS_PORT			1
#define UART_RTS_PIN			2
#define UART_RTS_PINOP			1

// SPIM22 and SPIS23. Test polling and interrupt masters with EasyDMA.
#define SPI_MASTER_DEVNO		3
#define SPI_SLAVE_DEVNO			5
#define SPI_MASTER_INT_PRIO		6
#define SPI_SLAVE_INT_PRIO		5
#define SPI_MASTER_RATE			1000000U
#define SPI_TEST_MASTER_MASK	0x0C
#define SPI_TEST_SLAVE_MASK		0x02
#define SPI_LOOPBACK_WIRING		"SCK P1.04 to P1.12, MISO P1.05 to P1.13, " \
								"MOSI P1.06 to P1.14, CS P1.07 to P1.15"

#define SPI_MASTER_SCK_PORT		1
#define SPI_MASTER_SCK_PIN		4
#define SPI_MASTER_SCK_PINOP	1
#define SPI_MASTER_MISO_PORT	1
#define SPI_MASTER_MISO_PIN		5
#define SPI_MASTER_MISO_PINOP	1
#define SPI_MASTER_MOSI_PORT	1
#define SPI_MASTER_MOSI_PIN		6
#define SPI_MASTER_MOSI_PINOP	1
#define SPI_MASTER_CS_PORT		1
#define SPI_MASTER_CS_PIN		7
#define SPI_MASTER_CS_PINOP		1

#define SPI_SLAVE_SCK_PORT		1
#define SPI_SLAVE_SCK_PIN		12
#define SPI_SLAVE_SCK_PINOP		1
#define SPI_SLAVE_MISO_PORT		1
#define SPI_SLAVE_MISO_PIN		13
#define SPI_SLAVE_MISO_PINOP	1
#define SPI_SLAVE_MOSI_PORT		1
#define SPI_SLAVE_MOSI_PIN		14
#define SPI_SLAVE_MOSI_PINOP	1
#define SPI_SLAVE_CS_PORT		1
#define SPI_SLAVE_CS_PIN		15
#define SPI_SLAVE_CS_PINOP		1

#endif // __BOARD_H__
