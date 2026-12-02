// SPDX-License-Identifier: MIT
#pragma once

#include "../../LcdDemo/src/board.h"

#define DEMO_SDRAM_DISPLAY
#define CLOCK_TIMER_DEVNO 0
#define CLOCK_TIMER_PRIORITY IRQ_PRIO_NORMAL
#define CLOCK_START_HOUR 12
#define CLOCK_START_MINUTE 0
#define CLOCK_START_SECOND 0
// SW5 user button on P1_1.
#define CLOCK_BUTTON_PORT 1
#define CLOCK_BUTTON_PIN 1
