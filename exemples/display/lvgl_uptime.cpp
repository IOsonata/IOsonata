// SPDX-License-Identifier: MIT
#include "lvgl.h"

static lv_obj_t *s_Time;
static lv_obj_t *s_Bar;

static void Update(lv_timer_t *)
{
	uint32_t seconds = lv_tick_get() / 1000U;

	lv_label_set_text_fmt(s_Time, "%02lu:%02lu:%02lu", (unsigned long)(seconds / 3600U),
		(unsigned long)(seconds / 60U % 60U), (unsigned long)(seconds % 60U));
	lv_bar_set_value(s_Bar, seconds % 60U, LV_ANIM_OFF);
}

void LvglCreateScreen()
{
	lv_obj_t *screen = lv_screen_active();
	lv_obj_t *title = lv_label_create(screen);

	lv_label_set_text(title, "Uptime");
	lv_obj_align(title, LV_ALIGN_CENTER, 0, -48);
	s_Time = lv_label_create(screen);
	lv_obj_align(s_Time, LV_ALIGN_CENTER, 0, -12);
	s_Bar = lv_bar_create(screen);
	lv_obj_set_size(s_Bar, 320, 16);
	lv_obj_align(s_Bar, LV_ALIGN_CENTER, 0, 25);
	lv_bar_set_range(s_Bar, 0, 59);
	Update(nullptr);
	lv_timer_create(Update, 1000, nullptr);
}
