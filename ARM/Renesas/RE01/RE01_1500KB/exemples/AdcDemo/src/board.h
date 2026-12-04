// SPDX-License-Identifier: MIT
// EK-RE01 1500KB, RV1 wiper on P506 (AN028), console on USB2.
#ifndef ADC_DEMO_BOARD_H
#define ADC_DEMO_BOARD_H

#define MCUOSC {{OSC_TYPE_RC, 32000000, 20, 0}, {OSC_TYPE_RC, 32768, 20, 0}, false, 0, 32000000}

#define ADC_DRIVER_HEADER	"adc_re01.h"
#define ADC_DRIVER		AdcRe01
#define ADC_REF_VOLTAGE		3.3f
#define ADC_INPUTS		{28}

#define UART_RETARGET
#define UART_DEVNO		4
#define UART_RX_PORT		8
#define UART_RX_PIN		13
#define UART_RX_PINOP		IOPINOP_FUNC3
#define UART_TX_PORT		8
#define UART_TX_PIN		12
#define UART_TX_PINOP		IOPINOP_FUNC3

#endif
