/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * MQTT client example configuration: nRF9151 DK or nRF9161 DK.
 */
#ifndef __BOARD_H__
#define __BOARD_H__

#include "board_wildthing51.h"

#include "coredev/iopincfg.h"

#if defined(BOARD) && BOARD == WILDTHING51
#define UART_PINS	WILDTHING51_UART_PINS_CFG
#else
// nRF9151 DK / nRF9161 DK: UART0 through VCOM0, 1000000 baud, 8N1.
#define UART_PINS { \
	{0, 26, 1, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL}, \
	{0, 27, 1, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}
#endif

#define UART_DEVNO					0
#define LTE_TIMER_DEVNO				0
#define MQTT_DEMO_RNG_HEADER		"crypto_rng_nrf.h"
#define MQTT_DEMO_RNG()				CryptoRngNrfInstance()

// nullptr uses the network default APN; supply a string if the SIM requires it.
#define LTE_DEMO_APN				nullptr
#define LTE_DEMO_RAT				LTE_RAT_LTEM
#define LTE_DEMO_RAT_PREF			LTE_RAT_LTEM

// Public test broker. The application sends synthetic data on a random topic.
#define MQTT_DEMO_HOST			"broker.emqx.io"
#define MQTT_DEMO_PORT			1883
#define MQTT_DEMO_INTERVAL		10000U

#endif
