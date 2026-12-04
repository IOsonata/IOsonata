// SPDX-License-Identifier: MIT
#include "lvgl.h"

static lv_obj_t *s_Channel[3];
static lv_obj_t *s_Swatch;
static lv_obj_t *s_Value;

static void Mix(lv_event_t *)
{
	uint8_t red = lv_slider_get_value(s_Channel[0]);
	uint8_t green = lv_slider_get_value(s_Channel[1]);
	uint8_t blue = lv_slider_get_value(s_Channel[2]);

	lv_obj_set_style_bg_color(s_Swatch, lv_color_make(red, green, blue), 0);
	lv_label_set_text_fmt(s_Value, "#%02X%02X%02X", (unsigned)red, (unsigned)green, (unsigned)blue);
}

void LvglCreateScreen()
{
	static const char *const names[] = {"Red", "Green", "Blue"};
	lv_obj_t *screen = lv_screen_active();
	lv_obj_t *label;
	int i;
	int y;

	s_Swatch = lv_obj_create(screen);
	lv_obj_set_size(s_Swatch, 128, 128);
	lv_obj_align(s_Swatch, LV_ALIGN_RIGHT_MID, -24, -8);
	s_Value = lv_label_create(screen);
	lv_obj_align_to(s_Value, s_Swatch, LV_ALIGN_OUT_BOTTOM_MID, 0, 8);
	for (i = 0; i < 3; i++)
	{
		y = 30 + 64 * i;
		label = lv_label_create(screen);
		lv_label_set_text(label, names[i]);
		lv_obj_set_pos(label, 32, y);
		s_Channel[i] = lv_slider_create(screen);
		lv_obj_set_size(s_Channel[i], 224, 14);
		lv_obj_set_pos(s_Channel[i], 32, y + 28);
		lv_slider_set_range(s_Channel[i], 0, 255);
		lv_slider_set_value(s_Channel[i], 64 * (i + 1), LV_ANIM_OFF);
		lv_obj_add_event_cb(s_Channel[i], Mix, LV_EVENT_VALUE_CHANGED, nullptr);
	}
	Mix(nullptr);
}
