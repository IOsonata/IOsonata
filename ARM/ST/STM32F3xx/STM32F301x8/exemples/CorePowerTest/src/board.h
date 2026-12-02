#ifndef __BOARD_H__
#define __BOARD_H__
// No F301x8 board exists. The pins are those of the NUCLEO-F302R8,
// the F301x8 has the same pins.
#include "coredev/iopincfg.h"
#define LED_PINS_MAP { {IOPORTB, 13, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, }
#ifndef TIMER_DEMO_DEVNO
#define TIMER_DEMO_DEVNO 0
#endif
#define TIMER_DEMO_FREQ 100000
#define UART_DEVNO 1
#define UART_RX_PORT IOPORTA
#define UART_RX_PIN 3
#define UART_RX_PINOP IOPINOP_FUNC7
#define UART_TX_PORT IOPORTA
#define UART_TX_PIN 2
#define UART_TX_PINOP IOPINOP_FUNC7

// Wake pin PA0, WKUP1: its rising edge wakes the MCU from Stop and from
// Standby. On the NUCLEO-F302R8 PA0 is Arduino A0, CN8 pin 1: tie it to
// 3.3 V to wake. B1 on PC13 (WKUP2) is active low and not used.
#define WAKE_BUT_PORT IOPORTA
#define WAKE_BUT_PIN 0
#define WAKE_BUT_PINOP IOPINOP_GPIO
#define WAKE_BUT_SENSE IOPINSENSE_HIGH_TRANSITION
#define WAKE_BUT_SYSTEM_OFF 1
#define POWER_DEMO_UART_DMA false
#define POWER_DEMO_UART_OFF 1

#endif
