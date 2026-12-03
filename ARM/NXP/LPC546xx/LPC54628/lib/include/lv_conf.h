// SPDX-License-Identifier: MIT
#ifndef LV_CONF_H
#define LV_CONF_H

#define LV_COLOR_FORMAT_DEFAULT LV_COLOR_FORMAT_RGB565
#define LV_USE_OS LV_OS_NONE
// Use the native 32-bit TLSF block limit to size its free-list index.
// The application supplies the actual storage and byte count to LvglInit.
#define LV_MEM_SIZE (1UL << 30)
#define LV_MEM_POOL_INCLUDE "display/lvgl_pool_internal.h"
#define LV_USE_SYSMON 1
#define LV_USE_PERF_MONITOR 1
#define LV_FONT_MONTSERRAT_20 1
#define LV_FONT_MONTSERRAT_24 1
#define LV_FONT_MONTSERRAT_26 1
#define LV_DRAW_BUF_STRIDE_ALIGN 1
#define LV_BUILD_EXAMPLES 0

// The software renderer targets the panel's native RGB565 frame buffer.
#define LV_DRAW_SW_SUPPORT_RGB565_SWAPPED 0
#define LV_DRAW_SW_SUPPORT_RGB888 0
#define LV_DRAW_SW_SUPPORT_XRGB8888 0
#define LV_DRAW_SW_SUPPORT_ARGB8888_PREMULTIPLIED 0
#define LV_DRAW_SW_SUPPORT_L8 0
#define LV_DRAW_SW_SUPPORT_AL88 0
#define LV_DRAW_SW_SUPPORT_I1 0

#endif
