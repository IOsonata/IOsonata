// SPDX-License-Identifier: MIT
#pragma once

#include "../../LcdDemo/src/board.h"

#define UART_BAUDRATE 1000000

#define LVGL_POOL_BYTES (512U * 1024U)
#define LVGL_POOL_IN_SDRAM

#define LVGL_TIMER_DEVNO 0
#define LVGL_TIMER_PERIOD_MS 4
#define LVGL_DRAW_BUF_ROWS 96
#define LVGL_GLYPH_BUF_BYTES 1024
#define LVGL_DRAW_BUF_SECTION __attribute__((section(".ram2.lvgl_draw")))

// SW5 user button on P1_1, active low.
#define LVGL_ROTATE_BUTTON {1, 1, IOPINOP_GPIO, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL}
