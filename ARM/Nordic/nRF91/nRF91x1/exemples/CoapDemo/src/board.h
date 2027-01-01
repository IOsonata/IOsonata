/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * CoAP client example configuration: nRF9151 DK or nRF9161 DK.
 */
#ifndef __BOARD_H__
#define __BOARD_H__

#include "board_thingy91x.h"
#include "board_wildthing51.h"

#include "coredev/iopincfg.h"

#if defined(BOARD) && (BOARD == WILDTHING51 || BOARD == THINGY91X)

// The nRF9151 configures the shared PMIC before starting the modem.
// Set PMIC_ENABLE to 0 to omit this example's PMIC initialization.
#ifndef PMIC_ENABLE
#define PMIC_ENABLE			1
#endif
#if PMIC_ENABLE
#include "pwrmgnt/pm_npm1300.h"
#define PMIC_DEV			PmnPM1300
#if BOARD == THINGY91X
#define PMIC_I2C_DEVNO		THINGY91X_PMIC_I2C_DEVNO
#define PMIC_I2C_PINS		THINGY91X_PMIC_PINS_CFG
#else
#define PMIC_I2C_DEVNO		WILDTHING51_PMIC_I2C_DEVNO
#define PMIC_I2C_PINS		WILDTHING51_PMIC_PINS_CFG
#endif

// USB source must support this current. Set 0 to keep the existing limit.
#ifndef PMIC_INPUT_CURRENT_MA
#define PMIC_INPUT_CURRENT_MA	500
#endif

// USB-only bring-up: keep the regulator voltages and disable charging.
// Supply the actual battery profile before enabling charging.
#define PMIC_CFG { \
	.DevAddr = NPM1300_I2C_7BITS_ADDR, \
	.pVout = nullptr, \
	.NbVout = 0, \
	.VEndChrg = 0, \
	.ChrgCurr = 0, \
	.ChrgTimeout = 0, \
	.pBatProf = nullptr, \
	.bIntEn = false, \
	.IntPrio = 6, \
	.OffSwPin = -1, \
	.OffSwHold = 0, \
	.pLed = nullptr, \
	.NbLed = 0, \
	.pEvtHandler = nullptr, \
}
#endif

#if BOARD == THINGY91X
#define UART_PINS	THINGY91X_UART_PINS_CFG

#ifndef UART_BAUDRATE
#define UART_BAUDRATE	115200
#endif
#else
#define UART_PINS	WILDTHING51_UART_PINS_CFG
#endif
#else
// nRF9151 DK / nRF9161 DK: UART0 through VCOM0, 1000000 baud, 8N1.
#define UART_PINS { \
	{0, 26, 1, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL}, \
	{0, 27, 1, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}
#endif

#define UART_DEVNO					0
#define LTE_TIMER_DEVNO				0
#define COAP_DEMO_RNG_HEADER		"crypto_rng_nrf.h"
#define COAP_DEMO_RNG()				CryptoRngNrfInstance()

// nullptr uses the network default APN; supply a string if the SIM requires it.
#define LTE_DEMO_APN				nullptr
#define LTE_DEMO_RAT				LTE_RAT_LTEM
#define LTE_DEMO_RAT_PREF			LTE_RAT_LTEM

// Public read-only GET. Select 0 and a reachable helper for the full exercise.
#define COAP_DEMO_PUBLIC_TEST	1
#define COAP_DEMO_HOST			"californium.eclipseprojects.io"
#define COAP_DEMO_RESOURCE		"test"
#define COAP_DEMO_PORT			5683
#define COAP_DEMO_INTERVAL		10000U
// Zero selects the library's default 1-byte/second unanswered-peer rate.
#define COAP_DEMO_PROBING_RATE	0U

#endif
