// SPDX-License-Identifier: MIT
#pragma once

#include "../../LcdDemo/src/board.h"

#define LVGL_POOL_BYTES (128U * 1024U)
#define LVGL_POOL_IN_SDRAM
#define LVGL_DRAW_BUF_ROWS 96
#define LVGL_DRAW_BUF_SECTION __attribute__((section(".ram2.lvgl_draw")))
#define LVGL_TIMER_DEVNO 0

// SW5 on P1_1 is active low.
#define LVGL_ROTATE_BUTTON {1, 1, IOPINOP_GPIO, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL}
