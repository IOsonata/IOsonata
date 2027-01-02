/**-------------------------------------------------------------------------
@example	board.h

@brief	nRF7120 DK pin assignments for BleSecurityDemo.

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

// Confirm the LE Secure Connections comparison on the DK console.
#define BLE_SECURITY_TYPE		BTGAP_SECTYPE_LESC_MITM
#define BLE_SECURITY_EXCHG		(BTAPP_SECEXCHG_DISPLAY | BTAPP_SECEXCHG_YESNO)
#define BLE_SECURITY_UART_CONFIRM

// nRF7120 DK, first virtual COM port on UARTE20
#define UART_DEVNO				1
#define UART_RX_PORT			1
#define UART_RX_PIN				1
#define UART_RX_PINOP			1
#define UART_TX_PORT			1
#define UART_TX_PIN				0
#define UART_TX_PINOP			1

#define UART_PINS			{ \
	{UART_RX_PORT, UART_RX_PIN, UART_RX_PINOP, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{UART_TX_PORT, UART_TX_PIN, UART_TX_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

#define LED1_PORT		4
#define LED1_PIN		8
#define LED1_PINOP		0

#define LED2_PORT		4
#define LED2_PIN		9
#define LED2_PINOP		0

#define LED3_PORT		4
#define LED3_PIN		10
#define LED3_PINOP		0

#define LED4_PORT		4
#define LED4_PIN		11
#define LED4_PINOP		0

#define LED_PINS	{ \
	{LED1_PORT, LED1_PIN, LED1_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{LED2_PORT, LED2_PIN, LED2_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{LED3_PORT, LED3_PIN, LED3_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{LED4_PORT, LED4_PIN, LED4_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

#define CONNECT_LED_PORT		LED2_PORT
#define CONNECT_LED_PIN			LED2_PIN
#define CONNECT_LED_LOGIC		1

#define BUT1_PORT			4
#define BUT1_PIN			0
#define BUT1_PINOP			0

#define BUT2_PORT			4
#define BUT2_PIN			1
#define BUT2_PINOP			0

#define BUTTON_PINS		{ \
	{BUT1_PORT, BUT1_PIN, BUT1_PINOP, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL}, \
	{BUT2_PORT, BUT2_PIN, BUT2_PINOP, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL}, \
}

// GRTC channels 4 through 6. MPSL uses channels 7 through 11.
#define TIMER_DEVNO				2

#endif // __BOARD_H__
