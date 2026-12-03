// SPDX-License-Identifier: MIT
#ifndef LV_CONF_H
#define LV_CONF_H

#define LV_COLOR_FORMAT_DEFAULT LV_COLOR_FORMAT_RGB565
#define LV_USE_OS LV_OS_NONE
#ifdef LPC54628_LVGL_BENCHMARK
#define LV_DEF_REFR_PERIOD 16
// Benchmark images and layers use RGB565 and ARGB8888.
#define LV_DRAW_SW_SUPPORT_A8 0
#define LV_DRAW_SW_SUPPORT_RGB565A8 0
// The 480 x 272 RGB565 frame buffer occupies the first 0x3fc00 bytes of SDRAM.
#define LV_MEM_ADR 0xA0040000U
#define LV_MEM_SIZE (512U * 1024U)
#define LV_USE_CHECK_ARG 0
#define LV_USE_SYSMON 1
#define LV_USE_PERF_MONITOR 1
#define LV_USE_DEMO_BENCHMARK 1
#define LV_USE_DEMO_WIDGETS 1
#define LV_FONT_MONTSERRAT_20 1
#define LV_FONT_MONTSERRAT_24 1
#define LV_FONT_MONTSERRAT_26 1

// The default theme also links the widget classes it styles.
#define LV_USE_ANIMIMG 0
#define LV_USE_ARCLABEL 0
#define LV_USE_CANVAS 0
#define LV_USE_CALENDAR_HEADER_ARROW 0
#define LV_USE_IMAGEBUTTON 0
#define LV_USE_LED 0
#define LV_USE_LIST 0
#define LV_USE_MENU 0
#define LV_USE_MSGBOX 0
#define LV_USE_ROLLER 0
#define LV_USE_SPAN 0
#define LV_USE_SPINBOX 0
#define LV_USE_SPINNER 0
#define LV_USE_TILEVIEW 0
#define LV_USE_WIN 0
#else
// SRAM1-3 is available after SystemInit. LVGL initializes this pool in lv_init.
#define LV_MEM_SIZE (48U * 1024U)
#define LV_ATTRIBUTE_LARGE_RAM_ARRAY __attribute__((section(".ram2.lvgl")))
#endif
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
