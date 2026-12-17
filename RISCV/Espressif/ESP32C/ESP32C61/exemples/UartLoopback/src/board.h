/**-------------------------------------------------------------------------
@file board.h
@brief ESP32C61 external UART bridge on GPIO4 TX / GPIO5 RX.
@license MIT License
Copyright (c) 2026 I-SYST inc. All rights reserved.
----------------------------------------------------------------------------*/
#ifndef __BOARD_H__
#define __BOARD_H__

#include "coredev/iopincfg.h"

#define UART_DEVNO 0
#define UART_BAUDRATE 1000000
#define UART_INT_MODE true
#define UART_DMA_MODE false
#define UART_PINS { \
	{0, 5, IOPINOP_FUNC6, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL}, \
	{0, 4, IOPINOP_FUNC6, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

#endif
