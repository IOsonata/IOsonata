// SPDX-License-Identifier: MIT
// Shared entry point for RGB565 SDRAM panels. Each example supplies its screen.
#include "board.h"
#include "coredev/interrupt.h"
#include "coredev/timer.h"
#include DISPLAY_DRIVER_HEADER
#include "sdram_display.h"
#include "lvgl.h"
#include "display/lvgl_init.h"
#ifdef LVGL_ROTATE_BUTTON
#include "iopinctrl.h"
#endif
#ifdef DEMO_TOUCH_INPUT
#include "demo_touch.h"
#endif

#ifndef LVGL_TIMER_PERIOD_MS
#define LVGL_TIMER_PERIOD_MS 10
#endif

#ifndef LVGL_DRAW_BUF_ROWS
#define LVGL_DRAW_BUF_ROWS 12
#endif
#ifndef LVGL_DRAW_BUF_SECTION
#define LVGL_DRAW_BUF_SECTION
#endif

void LvglCreateScreen();

static const TimerCfg_t s_TimerCfg = {
	.DevNo = LVGL_TIMER_DEVNO,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 1000000,
	.IntPrio = IRQ_PRIO_NORMAL,
};
#ifdef LVGL_ROTATE_BUTTON
static const IOPinCfg_t s_RotateButton = LVGL_ROTATE_BUTTON;
static bool s_ButtonSample;
static bool s_ButtonPressed;
static uint32_t s_ButtonChangedAt;
#endif
#if !defined(LVGL_POOL_IN_SDRAM) && !defined(LVGL_DRAW_BUF_IN_SDRAM)
alignas(8) static uint8_t s_Pool[LVGL_POOL_BYTES] LVGL_POOL_SECTION;
#endif
static TimerDev_t s_Timer;
static DISPLAY_DRIVER s_Panel;
static constexpr size_t DrawBytes = (size_t)DISPLAY_WIDTH * LVGL_DRAW_BUF_ROWS * sizeof(uint16_t);
#ifndef LVGL_DRAW_BUF_IN_SDRAM
alignas(8) static uint16_t s_Lines[DISPLAY_WIDTH * LVGL_DRAW_BUF_ROWS] LVGL_DRAW_BUF_SECTION;
#endif
static_assert(DISPLAY_PIXEL_SIZE == 16 && LV_DRAW_BUF_STRIDE_ALIGN == 1,
	"BitBlt expects packed RGB565 rows");

static uint32_t Milliseconds()
{
	return TimerGetMilisecond(&s_Timer);
}

static void Flush(lv_display_t *pDisplay, const lv_area_t *pArea, uint8_t *pPixels)
{
	s_Panel.BitBlt(pArea->x1, pArea->y1, lv_area_get_width(pArea), lv_area_get_height(pArea), pPixels);
	lv_display_flush_ready(pDisplay);
}

#ifdef LVGL_ROTATE_BUTTON
static void InitRotation()
{
	IOPinCfg(&s_RotateButton, 1);
	s_ButtonSample = IOPinRead(s_RotateButton.PortNo, s_RotateButton.PinNo) == 0;
	s_ButtonPressed = s_ButtonSample;
	s_ButtonChangedAt = Milliseconds();
	if (s_ButtonPressed)
	{
		s_Panel.Orientation(DISPL_ORIENT_PORTRAIT);
	}
}

static void CheckRotation(lv_display_t *pDisplay)
{
	bool down = IOPinRead(s_RotateButton.PortNo, s_RotateButton.PinNo) == 0;
	uint32_t now = Milliseconds();

	if (down != s_ButtonSample)
	{
		s_ButtonSample = down;
		s_ButtonChangedAt = now;
	}
	if (s_ButtonSample != s_ButtonPressed && now - s_ButtonChangedAt >= 20U)
	{
		s_ButtonPressed = s_ButtonSample;
		if (s_ButtonPressed)
		{
			s_Panel.Rotate90();
			lv_display_set_resolution(pDisplay, s_Panel.Width(), s_Panel.Height());
		}
	}
}
#endif

#ifdef DEMO_TOUCH_INPUT
static void ReadTouch(lv_indev_t *pInput, lv_indev_data_t *pData)
{
	Touch *touch = static_cast<Touch *>(lv_indev_get_user_data(pInput));
	TouchPoint_t point;

	if (touch->Read(&point, 1) == 1)
	{
		pData->point.x = point.X;
		pData->point.y = point.Y;
		pData->state = LV_INDEV_STATE_PRESSED;
	}
	else
	{
		pData->state = LV_INDEV_STATE_RELEASED;
	}
}
#endif

int main()
{
	lv_display_t *display;
#ifdef LVGL_DRAW_BUF_IN_SDRAM
	static_assert((DrawBytes % 8) == 0, "LVGL pool must start at an aligned address");
	void *drawBuf;
#else
	void *drawBuf = s_Lines;
#endif
#if defined(LVGL_POOL_IN_SDRAM) || defined(LVGL_DRAW_BUF_IN_SDRAM)
	void *pool;
#else
	void *pool = s_Pool;
#endif
#ifdef DEMO_TOUCH_INPUT
	Touch *touch;
	lv_indev_t *input;
	lv_obj_t *label;
#endif

#ifdef LVGL_DRAW_BUF_IN_SDRAM
	if (!DemoSdramDisplayInit(s_Panel, &drawBuf, DrawBytes + LVGL_POOL_BYTES))
#elif defined(LVGL_POOL_IN_SDRAM)
	if (!DemoSdramDisplayInit(s_Panel, &pool, LVGL_POOL_BYTES))
#else
	if (!DemoSdramDisplayInit(s_Panel))
#endif
	{
		return 1;
	}
#ifdef LVGL_DRAW_BUF_IN_SDRAM
	pool = (uint8_t *)drawBuf + DrawBytes;
#endif
	if (!TimerInit(&s_Timer, &s_TimerCfg))
	{
		return 1;
	}
	if (!msTimerEnableTrigger(&s_Timer, 0, LVGL_TIMER_PERIOD_MS, TIMER_TRIG_TYPE_CONTINUOUS, nullptr, nullptr))
	{
		return 1;
	}
#ifdef LVGL_ROTATE_BUTTON
	InitRotation();
#endif
	if (!LvglInit(pool, LVGL_POOL_BYTES))
	{
		return 1;
	}
	lv_tick_set_cb(Milliseconds);
	display = lv_display_create(s_Panel.Width(), s_Panel.Height());
	if (!display)
	{
		return 1;
	}
#if LV_USE_DEMO_BENCHMARK
	lv_timer_set_period(lv_display_get_refr_timer(display), 16);
	lv_timer_set_period(lv_anim_get_timer(), 16);
#else
	lv_sysmon_hide_performance(display);
	lv_sysmon_performance_pause(display);
#endif
	lv_display_set_color_format(display, LV_COLOR_FORMAT_RGB565);
	lv_display_set_buffers(display, drawBuf, nullptr, DrawBytes, LV_DISPLAY_RENDER_MODE_PARTIAL);
	lv_display_set_flush_cb(display, Flush);
#ifdef DEMO_TOUCH_INPUT
	touch = TouchInit(false);
	if (touch)
	{
		touch->Orientation(s_Panel.Orientation());
		input = lv_indev_create();
		if (!input)
		{
			return 1;
		}
		lv_indev_set_type(input, LV_INDEV_TYPE_POINTER);
		lv_indev_set_user_data(input, touch);
		lv_indev_set_read_cb(input, ReadTouch);
	}
#endif
	LvglCreateScreen();
#ifdef DEMO_TOUCH_INPUT
	if (!touch)
	{
		label = lv_label_create(lv_screen_active());
		lv_label_set_text(label, "Touch controller unavailable");
		lv_obj_align(label, LV_ALIGN_BOTTOM_MID, 0, -4);
	}
#endif
	lv_timer_handler();
	s_Panel.Backlight(true);
	while (true)
	{
		__WFE();
#ifdef LVGL_ROTATE_BUTTON
		CheckRotation(display);
#endif
		lv_timer_handler();
	}
}
