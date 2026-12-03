// SPDX-License-Identifier: MIT
#include "lvgl.h"

static lv_obj_t *s_Time;
static lv_obj_t *s_Action;
static uint32_t s_Elapsed;
static uint32_t s_Start;
static bool s_Running;

static void ShowTime(lv_timer_t *)
{
	uint32_t ms = s_Elapsed;

	if (s_Running)
	{
		ms += lv_tick_elaps(s_Start);
	}
	lv_label_set_text_fmt(s_Time, "%02lu:%02lu.%01lu", (unsigned long)(ms / 60000U),
		(unsigned long)(ms / 1000U % 60U), (unsigned long)(ms / 100U % 10U));
}

static void Toggle(lv_event_t *)
{
	if (s_Running)
	{
		s_Elapsed += lv_tick_elaps(s_Start);
	}
	else
	{
		s_Start = lv_tick_get();
	}
	s_Running = !s_Running;
	lv_label_set_text(s_Action, s_Running ? "Pause" : "Start");
	ShowTime(nullptr);
}

static void Reset(lv_event_t *)
{
	s_Elapsed = 0;
	s_Start = lv_tick_get();
	ShowTime(nullptr);
}

void LvglCreateScreen()
{
	lv_obj_t *screen = lv_screen_active();
	lv_obj_t *start = lv_button_create(screen);
	lv_obj_t *reset = lv_button_create(screen);
	lv_obj_t *label = lv_label_create(reset);

	s_Time = lv_label_create(screen);
	lv_obj_align(s_Time, LV_ALIGN_CENTER, 0, -38);
	s_Action = lv_label_create(start);
	lv_label_set_text(s_Action, "Start");
	lv_obj_center(s_Action);
	lv_label_set_text(label, "Reset");
	lv_obj_center(label);
	lv_obj_set_size(start, 125, 52);
	lv_obj_set_size(reset, 125, 52);
	lv_obj_align(start, LV_ALIGN_CENTER, -78, 32);
	lv_obj_align(reset, LV_ALIGN_CENTER, 78, 32);
	lv_obj_add_event_cb(start, Toggle, LV_EVENT_CLICKED, nullptr);
	lv_obj_add_event_cb(reset, Reset, LV_EVENT_CLICKED, nullptr);
	ShowTime(nullptr);
	lv_timer_create(ShowTime, 100, nullptr);
}
