/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * ESP32-C5: MQTT client over TLS 1.3 through Wi-Fi, UART0 GPIO4 TX / GPIO5 RX at 1000000 baud.
 */
#ifndef __BOARD_H__
#define __BOARD_H__

#include "coredev/iopincfg.h"

// The library takes the crystal the C5 detected at reset (40 or 48 MHz).

#define UART_DEVNO 0
#define UART_PINS { \
	{0, 5, IOPINOP_FUNC6, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
	{0, 4, IOPINOP_FUNC6, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

// The network is the Wi-Fi station, its access point is in wifi_config.h
#define WIFI_DEVNO 0

// Each timer has one trigger. Timer group 1 runs the IP service and timer
// group 0 the pump of the example.
#define IP_TIMER_DEVNO 1
#define MQTT_DEMO_PUMP_TIMER_DEVNO 0

// Random bytes of the radio, valid once Wi-Fi runs. The SAR ADC entropy that
// Crypto samples is not used while Wi-Fi owns the analog hardware.
#define MQTT_DEMO_RNG_HEADER "crypto_rng_esp32radio.h"
#define MQTT_DEMO_RNG() CryptoRngEsp32RadioInstance()

// Local broker address and its certificate DNS name are configured separately.
// Generate the CA header with Python/mqtt_cert_demo.py before building.
#define MQTT_DEMO_TLS_SERVER_NAME "iosonata.test"
#define MQTT_DEMO_HOST "10.5.5.51"
#define MQTT_DEMO_PORT 8883
#define MQTT_DEMO_INTERVAL 10000U

#endif
