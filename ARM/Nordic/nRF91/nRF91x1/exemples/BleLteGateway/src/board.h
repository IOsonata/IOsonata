/**-------------------------------------------------------------------------
@example	board.h

@brief	Board configuration for the BleLteGateway example

WildThing51 is the default. The nRF52840 runs IOsonata HciController.
Edit the pins and external-device selection here when using another board.

@author	Hoang Nguyen Hoan
@date	Dec. 28, 2026

@license

MIT License

Copyright (c) 2026, I-SYST inc., all rights reserved

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

----------------------------------------------------------------------------*/
#ifndef __BOARD_H__
#define __BOARD_H__

#include "board_thingy91x.h"
#include "board_wildthing51.h"

#include "coredev/iopincfg.h"

#ifndef BOARD
#define BOARD WILDTHING51
#endif

#if (BOARD == WILDTHING51 || BOARD == THINGY91X)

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
#define UART_RX_PIN	THINGY91X_UART_RX_PIN
#define UART_TX_PIN	THINGY91X_UART_TX_PIN
#ifndef UART_BAUDRATE
#define UART_BAUDRATE	115200
#endif

#define HCI_UART_DEVNO		THINGY91X_HCI_UART_DEVNO
#define HCI_UART_PINS		THINGY91X_HCI_PINS_CFG
#else
#define UART_RX_PIN	WILDTHING51_UART_RX_PIN
#define UART_TX_PIN	WILDTHING51_UART_TX_PIN
#ifndef UART_BAUDRATE
#define UART_BAUDRATE	115200
#endif

#define HCI_UART_DEVNO		WILDTHING51_HCI_UART_DEVNO
#define HCI_UART_PINS		WILDTHING51_HCI_PINS_CFG
#endif
#else
#error "Add the console, HCI UART and optional PMIC pin map for this board"
#endif

#define UART_DEVNO			0
#define UART_RX_PORT		0
#define UART_RX_PINOP		1
#define UART_TX_PORT		0
#define UART_TX_PINOP		1

// Separate UART pair to the companion HCI controller. See the board guide.
#define HCI_UART_RATE		1000000
#define HCI_UART_FLOWCTRL	UART_FLWCTRL_NONE

// Timer trigger 0 belongs to LTE; trigger 1 sends reports; trigger 2 checks BLE setup.
#define LTE_TIMER_DEVNO		0

// Same UDP echo endpoint as LteUdp. Replace with your reachable server.
#ifndef GATEWAY_UDP_HOST
#define GATEWAY_UDP_HOST		"echo.u-blox.com"
#endif
#ifndef GATEWAY_UDP_PORT
#define GATEWAY_UDP_PORT		7
#endif
#ifndef GATEWAY_APN
#define GATEWAY_APN			nullptr
#endif
#ifndef GATEWAY_RAT
#define GATEWAY_RAT			LTE_RAT_LTEM
#endif
#ifndef GATEWAY_RAT_PREF
#define GATEWAY_RAT_PREF		LTE_RAT_NONE
#endif
#ifndef GATEWAY_REPORT_MS
#define GATEWAY_REPORT_MS	60000U
#endif
#ifndef GATEWAY_STALE_MS
#define GATEWAY_STALE_MS		180000U
#endif
#ifndef GATEWAY_MAX_REPORTS
#define GATEWAY_MAX_REPORTS	16
#endif
// Company ID from the manufacturer data. -1 accepts any company.
#ifndef GATEWAY_COMPANY_ID
#define GATEWAY_COMPANY_ID	ISYST_BLUETOOTH_ID
#endif
// BlueIO environmental tag service and notification characteristics (16-bit UUIDs).
// Each peer is discovered through IOsonata and its CCCDs are enabled in order.
#ifndef GATEWAY_GATT_MAX_PEERS
#define GATEWAY_GATT_MAX_PEERS 2
#endif
#ifndef GATEWAY_GATT_SERVICE
#define GATEWAY_GATT_SERVICE 0x0200
#endif
#ifndef GATEWAY_GATT_CHARACTERISTICS
#define GATEWAY_GATT_CHARACTERISTICS {0x0201, 0x0202, 0x0203}
#endif
// BlueIOThingy advertises its configuration service with a vendor UUID.
// Match its name as well as the 16-bit service list. Use "" for service-only.
// Manufacturer data alone must not select a non-connectable TPHSensorTag.
#ifndef GATEWAY_GATT_NAME
#define GATEWAY_GATT_NAME "BlueIOThingy"
#endif
#define GATEWAY_GATT_RETRY_MS 30000U
// GAP cancels an unanswered connection attempt before another can start.
// Zero keeps an unlimited attempt. Discovery has a separate timeout below.
#ifndef GATEWAY_GATT_CONNECT_TIMEOUT_SEC
#define GATEWAY_GATT_CONNECT_TIMEOUT_SEC 45U
#endif
#define GATEWAY_GATT_SETUP_MS 45000U
#define GATEWAY_SCAN_INTERVAL_MS	200
#define GATEWAY_SCAN_WINDOW_MS	50

#endif
