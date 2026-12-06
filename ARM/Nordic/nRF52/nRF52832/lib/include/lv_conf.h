// SPDX-License-Identifier: MIT
#ifndef LV_CONF_H
#define LV_CONF_H

#define LV_COLOR_FORMAT_DEFAULT LV_COLOR_FORMAT_RGB565
#define LV_USE_OS LV_OS_NONE
// Bound the TLSF index by MCU SRAM. LvglInit receives the application pool.
#define LV_MEM_SIZE (64U * 1024U)
#define LV_MEM_POOL_INCLUDE "display/lvgl_pool_internal.h"
#define LV_DRAW_BUF_STRIDE_ALIGN 1

#endif
