// SPDX-License-Identifier: MIT
#pragma once

#include "../../LcdDemo/src/board.h"

#define LVGL_POOL_BYTES (48U * 1024U)
#define LVGL_POOL_SECTION __attribute__((section(".ram2.lvgl")))

#define LVGL_TIMER_DEVNO 0
#define DEMO_TOUCH_INPUT
