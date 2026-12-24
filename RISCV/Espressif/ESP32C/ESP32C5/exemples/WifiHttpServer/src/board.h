/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * ESP32-C5: generic web server over Wi-Fi, UART0 GPIO4 TX / GPIO5 RX at 1000000 baud.
 */
#ifndef __BOARD_H__
#define __BOARD_H__

#include "coredev/iopincfg.h"

// ESP32-C5 modules carry a 48 MHz crystal. For a 40 MHz board set 40000000.
// The radio refuses a value that differs from the crystal the chip detected.
#define MCU_OSC { {OSC_TYPE_XTAL, 48000000, 30, 0}, {OSC_TYPE_RC, 32000, 5000, 0}, false }

#define UART_DEVNO 0
#define UART_PINS { \
	{0, 5, IOPINOP_FUNC6, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{0, 4, IOPINOP_FUNC6, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

// External LED from GPIO6 through a series resistor to GND, as the C5
// Bluetooth examples. The button of the page turns it on or off.
#define LED_PINS_MAP { { 0, 6, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL } }

// The network is the Wi-Fi station, its access point is in wifi_config.h
#define WIFI_DEVNO 0

// Each timer has one trigger. Timer group 1 runs the IP service and timer
// group 0 the pump of the web server.
#define IP_TIMER_DEVNO 1
#define HTTP_DEMO_PUMP_TIMER_DEVNO 0

#endif
