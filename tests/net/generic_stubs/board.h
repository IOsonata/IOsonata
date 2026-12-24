/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Host board of generic_setup_test.cpp only. The network is LTE with
 * GENERIC_TEST_LTE, the Wi-Fi station on timers of one trigger with
 * GENERIC_TEST_WIFI, Ethernet otherwise.
 */
#ifndef __GENERIC_TEST_BOARD_H__
#define __GENERIC_TEST_BOARD_H__

#define UART_DEVNO				0
#define UART_PINS	{ \
	{0, 1, 0, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL}, \
	{0, 2, 0, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}
#define MQTT_DEMO_RNG_HEADER	"test_rng.h"
#define MQTT_DEMO_RNG()			TestRng()
#define MQTT_DEMO_HOST			"test.example"
#define MQTT_DEMO_PORT			1234
#define MQTT_DEMO_INTERVAL		10000U
#define COAP_DEMO_RNG_HEADER	"test_rng.h"
#define COAP_DEMO_RNG()			TestRng()
#define COAP_DEMO_PUBLIC_TEST	1
#define COAP_DEMO_HOST			"test.example"
#define COAP_DEMO_RESOURCE		"test"
#define COAP_DEMO_PORT			1234
#define COAP_DEMO_INTERVAL		10000U
#define COAP_DEMO_PROBING_RATE	0U

#if defined(GENERIC_TEST_LTE)
#define LTE_TIMER_DEVNO			0
#define LTE_DEMO_APN			nullptr
#define LTE_DEMO_RAT			LTE_RAT_LTEM
#define LTE_DEMO_RAT_PREF		LTE_RAT_NONE
#ifdef GENERIC_TEST_MODEM_TLS
#define MQTT_DEMO_TLS_SEC_TAG	42420
#ifdef GENERIC_TEST_NO_CA
#define MQTT_DEMO_TLS_CA_CERT	nullptr
#else
#define MQTT_DEMO_TLS_CA_CERT	"-----BEGIN CERTIFICATE-----\nFIXTURE\n-----END CERTIFICATE-----\n"
#endif
#ifdef GENERIC_TEST_REPLACE_CA
#define MQTT_DEMO_TLS_REPLACE_CA	1
#endif
#endif
#elif defined(GENERIC_TEST_WIFI)
#define WIFI_DEVNO				0
#define IP_TIMER_DEVNO			1
#define MQTT_DEMO_PUMP_TIMER_DEVNO	0
#define COAP_DEMO_PUMP_TIMER_DEVNO	0
#else
#define ETHERNET_PINS			UART_PINS
#define ETHERNET_MAC_ADDR		{2, 0, 0, 0, 0, 1}
#define ETHERNET_PHY_ADDR		0
#define IP_TIMER_DEVNO			9
#endif
#ifdef GENERIC_TEST_NATIVE_TLS
#define MQTT_DEMO_TLS_SERVER_NAME	"server.example"
#endif

#endif
