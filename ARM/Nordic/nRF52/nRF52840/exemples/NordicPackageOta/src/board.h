// nRF52840 DK debug probe virtual COM port.
#pragma once
// Keep each encoded DFU write within one J-Link VCOM USB packet.
#define DFU_UART_MTU 64
#define UART_DEVNO 0
#define UART_PINS { \
	{ 0, 8, 1, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL }, \
	{ 0, 6, 1, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL } }
