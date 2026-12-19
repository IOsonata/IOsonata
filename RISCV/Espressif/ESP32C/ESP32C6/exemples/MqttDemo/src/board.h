/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * ESP32-C6: generic MQTT through Wi-Fi, UART0 GPIO16/17 at 1000000 baud.
 */
#ifndef __BOARD_H__
#define __BOARD_H__

#include "coredev/iopincfg.h"

#define NET_DEMO_MEDIUM NET_DEMO_MEDIUM_CUSTOM
#define NET_DEMO_MEDIUM_NAME "Wi-Fi"
#define NET_DEMO_UART_DEVNO 0
#define NET_DEMO_UART_PINS { \
	{0, 17, IOPINOP_FUNC6, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{0, 16, IOPINOP_FUNC6, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}
#define NET_DEMO_UART_RATE 1000000U
#define NET_DEMO_UART_DMA false
#define NET_DEMO_INT_PRIO 2
#define NET_DEMO_TIMER_DEVNO 1
#define NET_DEMO_TIMER_FREQ 1000000U
#define NET_DEMO_RNG_HEADER "wifi_net_demo.h"
#define NET_DEMO_RNG() WifiNetDemoRng()
#define WIFI_DEVNO 0
#define WIFI_TIMER_DEVNO 0

// Synthetic QoS 1 echo on a random topic. May also name a local broker.
#define MQTT_DEMO_HOST "test.mosquitto.org"
#define MQTT_DEMO_PORT 1883
#define MQTT_DEMO_INTERVAL 10000U

#endif
