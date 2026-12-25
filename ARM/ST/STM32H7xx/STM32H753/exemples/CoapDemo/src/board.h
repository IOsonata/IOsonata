/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * CoAP client example configuration: NUCLEO-H753ZI.
 */
#ifndef __BOARD_H__
#define __BOARD_H__

#include "coredev/iopincfg.h"

#define BOARD NUCLEO_H753ZI
#include "stm32_boards.h"

#define UART_DEVNO				BOARD_VCP_DEVNO
#define UART_PINS				BOARD_VCP_PINS
#define IP_TIMER_DEVNO			9
#define COAP_DEMO_RNG_HEADER		"crypto_rng_stm32.h"
#define COAP_DEMO_RNG()			CryptoRngStm32Instance()

#define COAP_DEMO_DHCP			true
// Used when DHCP is disabled; set all four for the attached network.
#define COAP_DEMO_IP_ADDR		{192, 168, 1, 50}
#define COAP_DEMO_NETMASK		{255, 255, 255, 0}
#define COAP_DEMO_GATEWAY		{192, 168, 1, 1}
#define COAP_DEMO_DNS			{192, 168, 1, 1}

#define ETHERNET_PHY_ADDR		0
// Locally administered demonstration address; assign a distinct MAC per board.
#define ETHERNET_MAC_ADDR		{0x02, 0x00, 0x00, 0x75, 0x30, 0x01}
// MB1364 H753ZI: RMII AF11. TXD1 uses PB13, not PG14.
#define ETHERNET_PINS { \
	{IOPORTA, 1, IOPINOP_FUNC11, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{IOPORTA, 2, IOPINOP_FUNC11, IOPINDIR_BI, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{IOPORTC, 1, IOPINOP_FUNC11, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{IOPORTA, 7, IOPINOP_FUNC11, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{IOPORTC, 4, IOPINOP_FUNC11, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{IOPORTC, 5, IOPINOP_FUNC11, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{IOPORTG, 11, IOPINOP_FUNC11, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{IOPORTG, 13, IOPINOP_FUNC11, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{IOPORTB, 13, IOPINOP_FUNC11, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

// Public read-only GET. Select 0 and a reachable helper for the full exercise.
#define COAP_DEMO_PUBLIC_TEST	1
#define COAP_DEMO_HOST			"californium.eclipseprojects.io"
#define COAP_DEMO_RESOURCE		"test"
#define COAP_DEMO_PORT			5683
#define COAP_DEMO_INTERVAL		10000U
// Zero selects the library's default 1-byte/second unanswered-peer rate.
#define COAP_DEMO_PROBING_RATE	0U

#endif
