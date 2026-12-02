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

// The port lacks generic runtime selectors. This project checks startup readback and timer operation only.
#define CLOCK_DEMO_IRQ_PRIORITY 1

#endif
