/**-------------------------------------------------------------------------
@file	board.h

@brief	Thingy:91 X application-core HCI relay and USB console wiring.

@author	Hoang Nguyen Hoan
@date	January 2, 2027

@license	MIT, Copyright (c) 2027, I-SYST inc.
----------------------------------------------------------------------------*/
#ifndef __BOARD_H__
#define __BOARD_H__

// Both UARTs belong to the application core. Directions below are relative
// to nRF5340. The network-core controller uses IPC only.
#define UART_FLOWCTRL			UART_FLWCTRL_NONE
#define HCI_UART_BRIDGE			1
#define UART_DEVNO			1
#define UART_RATE			1000000
#define UART_PINS { \
	{1, 6, 1, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{1, 8, 1, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

#define HCI_BRIDGE_UART_DEVNO		0
#define HCI_BRIDGE_UART_RATE		115200
#define HCI_BRIDGE_UART_PINS { \
	{1, 4, 1, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{0, 29, 1, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

#define RF_ENABLE_PORT			0
#define RF_ENABLE_PIN			18

// Match HciController/nRF5340_Net, BOARD=THINGY91X_NRF5340.
// The standard application linker already reserves IPC0 as NOLOAD.
#define HCI_IPC_MEM_ADDR			0x20070000UL
#define HCI_IPC_MEM_SIZE			0x10000UL
#define HCI_IPC_TX_CHAN			1
#define HCI_IPC_RX_CHAN			0
#define HCI_IPC_IRQ_PRIORITY		6

// Match the existing application-core oscillator defaults. SystemInit
// configures the oscillator pins; hold LFCLK before IPC starts the core.
#define MCUOSC { \
	{OSC_TYPE_XTAL, 32000000, 20, 0}, \
	{OSC_TYPE_XTAL, 32768, 20, 0}, \
	true \
}

#define USB_DEVNO				0

#endif
