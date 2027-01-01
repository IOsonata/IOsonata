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

// TWIM22 and TWIS23. SCL must be readable by both controllers.
#define I2C_MASTER_DEVNO		3
#define I2C_SLAVE_DEVNO			5
#define I2C_MASTER_SCL_DIR		IOPINDIR_BI
#define I2C_SLAVE_SCL_DIR		IOPINDIR_BI
#define I2C_MASTER_INT_PRIO		6
#define I2C_SLAVE_INT_PRIO		5
#define I2C_TEST_RATES			{ 100000U, 250000U, 400000U }
#define I2C_TEST_MASTER_MASK	0x0C
#define I2C_TEST_SLAVE_MASK		0x02
#define I2C_LOOPBACK_WIRING		"SDA P1.04 to P1.12, SCL P1.05 to P1.13"

#define I2C_MASTER_SDA_PORT		1
#define I2C_MASTER_SDA_PIN		4
#define I2C_MASTER_SDA_PINOP	1
#define I2C_MASTER_SCL_PORT		1
#define I2C_MASTER_SCL_PIN		5
#define I2C_MASTER_SCL_PINOP	1

#define I2C_SLAVE_SDA_PORT		1
#define I2C_SLAVE_SDA_PIN		12
#define I2C_SLAVE_SDA_PINOP		1
#define I2C_SLAVE_SCL_PORT		1
#define I2C_SLAVE_SCL_PIN		13
#define I2C_SLAVE_SCL_PINOP		1

#endif // __BOARD_H__
