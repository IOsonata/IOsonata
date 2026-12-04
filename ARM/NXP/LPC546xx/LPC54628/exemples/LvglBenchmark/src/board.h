// SPDX-License-Identifier: MIT
#pragma once

#include "../../LcdDemo/src/board.h"

#define UART_BAUDRATE 1000000

#define LVGL_POOL_BYTES (512U * 1024U)

#define LVGL_TIMER_DEVNO 0
#define LVGL_TIMER_PERIOD_MS 4
#define LVGL_DRAW_BUF_ROWS DISPLAY_HEIGHT
#define LVGL_DRAW_BUF_IN_SDRAM

// SW5 user button on P1_1, active low.
#define LVGL_ROTATE_BUTTON {1, 1, IOPINOP_GPIO, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL}
