/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * ESP32-C3: generic web server over Wi-Fi, UART0 GPIO21 TX / GPIO20 RX at 1000000 baud.
 */
#ifndef __BOARD_H__
#define __BOARD_H__

#include "coredev/iopincfg.h"

#define UART_DEVNO 0
#define UART_PINS { \
	{0, 20, IOPINOP_FUNC6, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{0, 21, IOPINOP_FUNC6, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

// External LED from GPIO6 through a series resistor to GND, as the C3
// Bluetooth examples. The button of the page turns it on or off.
#define LED_PINS_MAP { { 0, 6, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL } }

// The network is the Wi-Fi station, its access point is in wifi_config.h
#define WIFI_DEVNO 0

// Each timer has one trigger. Timer group 1 runs the IP service and timer
// group 0 the pump of the web server.
#define IP_TIMER_DEVNO 1
#define HTTP_DEMO_PUMP_TIMER_DEVNO 0

#endif
