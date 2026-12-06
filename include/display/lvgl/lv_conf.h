// SPDX-License-Identifier: MIT
#ifndef LV_CONF_H
#define LV_CONF_H

#define LV_COLOR_FORMAT_DEFAULT LV_COLOR_FORMAT_RGB565
#define LV_USE_OS LV_OS_NONE
// The application supplies the storage to LvglInit. This only sizes the TLSF index.
#ifndef LV_MEM_SIZE
#define LV_MEM_SIZE (1UL << 30)
#endif
#define LV_MEM_POOL_INCLUDE "display/lvgl_pool_internal.h"
#define LV_DRAW_BUF_STRIDE_ALIGN 1
#define LV_USE_SYSMON 1
#define LV_USE_PERF_MONITOR 1
#define LV_FONT_MONTSERRAT_20 1
#define LV_FONT_MONTSERRAT_24 1
#define LV_FONT_MONTSERRAT_26 1

#endif
