/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * ESP32-C6: generic web server over Wi-Fi, UART0 GPIO16/17 at 1000000 baud.
 */
#ifndef __BOARD_H__
#define __BOARD_H__

#include "coredev/iopincfg.h"

#define UART_DEVNO 0
#define UART_PINS { \
	{0, 17, IOPINOP_FUNC6, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{0, 16, IOPINOP_FUNC6, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

// The onboard addressable RGB LED, data input on GPIO8, driven by SPI 0 MOSI
// as in LedDemo. The button of the page turns it white or off.
#define LED_SPI_DEVNO 0
#define LED_SPI_RATE 3333333
#define LED_SPI_PINS { \
	{-1, -1, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{-1, -1, IOPINOP_GPIO, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{0, 8, (IOPINOP_FUNC0 + 65), IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

// The network is the Wi-Fi station, its access point is in wifi_config.h
#define WIFI_DEVNO 0

// Each timer has one trigger. Timer group 1 runs the IP service and timer
// group 0 the pump of the web server.
#define IP_TIMER_DEVNO 1
#define HTTP_DEMO_PUMP_TIMER_DEVNO 0

#endif
