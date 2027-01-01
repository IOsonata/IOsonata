/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * AssetTracker configuration for WildThing51 and Thingy:91 X (nRF9151).
 */
#ifndef __BOARD_H__
#define __BOARD_H__

#include "board_thingy91x.h"

#ifndef BOARD
#define BOARD WILDTHING51
#endif
#include "board_wildthing51.h"
#include "coredev/iopincfg.h"
#include "gnss_nrf91.h"
#include "modem_ipc_nrf91.h"

#if BOARD != WILDTHING51 && BOARD != THINGY91X
#error "Select BOARD=WILDTHING51 or BOARD=THINGY91X"
#endif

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
#define UART_DEVNO		THINGY91X_UART_DEVNO
#define UART_PINS		THINGY91X_UART_PINS_CFG
#define GNSS_CMD_LIST { "AT%XCOEX0=1,1,1565,1586" }
#else
#define UART_DEVNO		WILDTHING51_UART_DEVNO
#define UART_PINS		WILDTHING51_UART_PINS_CFG
#endif
#define UART_BAUDRATE	115200
#define TRACKER_TIMER_DEVNO	0

#define TRACKER_LTE_RAT		LTE_RAT_LTEM
#define TRACKER_LTE_RAT_PREF	LTE_RAT_LTEM
#define TRACKER_APN			nullptr

// Use your broker: this example sends real position data. Empty host stops
// startup. Give each board its own client ID and topic. No IMEI is published.
#ifndef TRACKER_HOST
#define TRACKER_HOST		""
#endif
#define TRACKER_PORT		8883
#define TRACKER_CLIENT_ID	"asset-tracker-01"
#define TRACKER_TOPIC		"iosonata/asset/asset-tracker-01"
#define TRACKER_USERNAME	nullptr
#define TRACKER_PASSWORD	nullptr

// Reserve this tag for the broker CA (and client certificate/key if required).
// Paste the CA PEM as adjacent quoted lines, each ending in \n. nullptr uses
// a CA already provisioned under this tag; absence stops startup.
#define TRACKER_TLS_SEC_TAG	42421
#ifndef TRACKER_TLS_CA_CERT
#define TRACKER_TLS_CA_CERT	nullptr
#endif
#ifndef TRACKER_TLS_REPLACE_CA
#define TRACKER_TLS_REPLACE_CA	0
#endif

#define TRACKER_REPORT_MS		60000U
#define TRACKER_FIX_MAX_AGE_MS	120000U
#define TRACKER_REPORT_MAX_AGE_MS	120000U
#define TRACKER_MQTT_TIMEOUT_MS	30000U
#define TRACKER_MQTT_KEEPALIVE	60

// Continuous GNSS gives a cold receiver time to find its first fix. This is
// a bring-up example, with no PSM or eDRX request. LTE can hold off GNSS.
// Periodic mode: set interval to 10..65535 s and timeout to 0..65535 s.
#define TRACKER_FIX_INTERVAL	1
#define TRACKER_FIX_TIMEOUT		0
#define GNSS_RECEIVER		GnssNrf91
#define GNSS_INTRF			ModemIpcIntrf
#define GNSS_INTRF_CFG_T		ModemIpcIntrfCfg_t
#define GNSS_INTRF_CFG(Tmr, Trig, Handler) { \
	.IntPrio = 6, \
	.pTimer = Tmr, \
	.TimerTrigNo = Trig, \
	.EvtCB = Handler, \
}

// Optional board-specific receiver commands, for example antenna LNA control.
// Define GNSS_CMD_LIST only for wiring confirmed on the fitted board. The
// nRF9151 DK's COEX0 antenna command is not assumed for WildThing51.

#endif
