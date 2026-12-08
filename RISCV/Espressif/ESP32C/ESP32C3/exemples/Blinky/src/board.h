/* SPDX-License-Identifier: MIT */
#ifndef __BOARD_H__
#define __BOARD_H__

#include "coredev/iopincfg.h"

// External LED connected from GPIO6 through a series resistor to GND.
#define LED_PINS_MAP { \
	{0, 6, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}, \
}

#endif // __BOARD_H__
