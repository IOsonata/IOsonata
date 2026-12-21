/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * ESP32-C6: generic COAP through Wi-Fi, UART0 GPIO16/17 at 1000000 baud.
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

// Public read-only GET. Select 0 and a local helper for all eight steps.
#define COAP_DEMO_PUBLIC_TEST 1
#define COAP_DEMO_HOST "coap.me"
#define COAP_DEMO_RESOURCE "test"
#define COAP_DEMO_PORT 5683
#define COAP_DEMO_INTERVAL 10000U
#define COAP_DEMO_PROBING_RATE 0U

#endif
