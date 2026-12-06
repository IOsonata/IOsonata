/**-------------------------------------------------------------------------
@example	lvgl_demo.cpp

@brief	lvgl.io graphics library integration demo


@author	Hoang Nguyen Hoan
@date	Mar. 9, 2022

@license

MIT License

Copyright (c) 2022, I-SYST inc., all rights reserved

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

----------------------------------------------------------------------------*/

#include "board.h"
#include "coredev/spi.h"
#include "coredev/interrupt.h"
#ifdef LVGL_SOFTWARE_SPI
#include "coredev/spi_soft.h"
#endif
#include "coredev/timer.h"
#include "display/lvgl_init.h"
#include "iopinctrl.h"
#include "lvgl.h"
#if defined(TFT2_PINS) || defined(LVGL_PANEL_ST7789)
#include "display/display_st77xx.h"
#else
#include "display/display_hx8357.h"
#endif
#if LV_USE_DEMO_STRESS
#include "demos/stress/lv_demo_stress.h"
#elif LV_USE_DEMO_BENCHMARK
#include "demos/benchmark/lv_demo_benchmark.h"
#else
#include "examples/lv_examples.h"
#endif

#ifndef LVGL_SPI_DMA
#define LVGL_SPI_DMA true
#endif
#ifndef LVGL_POOL_SECTION
#define LVGL_POOL_SECTION
#endif

#ifdef BUT_PINS
static const IOPinCfg_t s_Buttons[] = BUT_PINS;
#endif
static const IOPinCfg_t s_SpiPins[] = SPI_PINS;
static const IOPinCfg_t s_Pins[] = TFT_PINS;
static const SPICfg_t s_SpiCfg = {
	.DevNo = SPI_DEVNO,
	.Phy = SPI_PHY,
	.Mode = SPIMODE_MASTER,
	.pIOPinMap = s_SpiPins,
	.NbIOPins = sizeof(s_SpiPins) / sizeof(s_SpiPins[0]),
	.Rate = SPI_RATE,
	.DataSize = 8,
	.MaxRetry = 5,
	.BitOrder = SPIDATABIT_MSB,
	.DataPhase = SPIDATAPHASE_FIRST_CLK,
	.ClkPol = SPICLKPOL_HIGH,
	.ChipSel = SPICSEL_AUTO,
	.bDmaEn = LVGL_SPI_DMA,
	.bIntEn = false,
	.IntPrio = 6,
};

#ifdef TFT2_PINS
static const IOPinCfg_t s_Pins2[] = TFT2_PINS;
static LcdST77xx s_Panels[2];
static bool s_SideBySide;
#elif defined(LVGL_PANEL_ST7789)
static LcdST77xx s_Panels[1];
#else
static LcdHX8357 s_Panels[1];
#endif
static const DisplayCfg_t s_PanelCfg[] = {
#ifdef TFT2_PINS
	{ .DevAddr = 0, .pPins = s_Pins, .NbPins = sizeof(s_Pins) / sizeof(s_Pins[0]),
	  .Width = 320, .Height = 240, .PixelSize = 16, .Orient = DISPL_ORIENT_LANDSCAPE },
	{ .DevAddr = 1, .pPins = s_Pins2, .NbPins = sizeof(s_Pins2) / sizeof(s_Pins2[0]),
	  .Width = 320, .Height = 240, .PixelSize = 16, .Orient = DISPL_ORIENT_LANDSCAPE },
#else
	{ .DevAddr = 0, .pPins = s_Pins, .NbPins = sizeof(s_Pins) / sizeof(s_Pins[0]),
#ifdef LVGL_PANEL_ST7789
	  .Width = ST7789_WIDTH_MAX, .Height = ST7789_HEIGHT_MAX,
#else
	  .Width = HX8357_WIDTH_MAX, .Height = HX8357_HEIGHT_MAX,
#endif
	  .PixelSize = 16, .Orient = DISPL_ORIENT_PORTRAIT },
#endif
};
static TimerDev_t s_Timer;
#ifdef LVGL_SOFTWARE_SPI
static SPISoft s_Spi;
#else
static SPI s_Spi;
#endif
alignas(8) static uint8_t s_Pool[LVGL_POOL_BYTES] LVGL_POOL_SECTION;
alignas(LV_DRAW_BUF_ALIGN) static uint16_t s_Draw[LVBUFF_SIZE];
static_assert(LV_DRAW_BUF_STRIDE_ALIGN == 1, "BitBlt requires packed RGB565 rows");

static uint32_t Milliseconds()
{
	return TimerGetMilisecond(&s_Timer);
}

static void DisplaySize(int &Width, int &Height)
{
	Width = s_Panels[0].Width();
	Height = s_Panels[0].Height();
#ifdef TFT2_PINS
	if (s_SideBySide)
	{
		Width += s_Panels[1].Width();
	}
	else
	{
		Height += s_Panels[1].Height();
	}
#endif
}

#ifdef TFT2_PINS
// Clip the dirty rectangle to one panel. A horizontal split leaves a gap
// between successive source rows, so only full-width spans can be sent together.
static void FlushPanel(LcdST77xx &Panel, int X, int Y, const lv_area_t &Area, uint16_t *pPixels)
{
	lv_area_t part = { LV_MAX(X, Area.x1), LV_MAX(Y, Area.y1),
		LV_MIN(X + Panel.Width() - 1, Area.x2), LV_MIN(Y + Panel.Height() - 1, Area.y2) };
	int stride = lv_area_get_width(&Area);
	int width;
	int height;

	if (part.x1 > part.x2 || part.y1 > part.y2)
	{
		return;
	}
	width = lv_area_get_width(&part);
	height = lv_area_get_height(&part);
	pPixels += (part.y1 - Area.y1) * stride + part.x1 - Area.x1;
	if (width == stride)
	{
		Panel.BitBlt(part.x1 - X, part.y1 - Y, width, height, (uint8_t *)pPixels);
	}
	else
	{
		for (int row = 0; row < height; row++)
		{
			Panel.BitBlt(part.x1 - X, part.y1 - Y + row, width, 1, (uint8_t *)(pPixels + row * stride));
		}
	}
}
#endif

static void Flush(lv_display_t *pDisplay, const lv_area_t *pArea, uint8_t *pPixels)
{
	int width = lv_area_get_width(pArea);
	int height = lv_area_get_height(pArea);

	// The SPI panels take the most significant RGB565 byte first.
	lv_draw_rgb565_swap(pPixels, width * height);
#ifdef TFT2_PINS
	FlushPanel(s_Panels[0], 0, s_SideBySide ? 0 : s_Panels[1].Height(), *pArea, (uint16_t *)pPixels);
	FlushPanel(s_Panels[1], s_SideBySide ? s_Panels[0].Width() : 0, 0, *pArea, (uint16_t *)pPixels);
#else
	s_Panels[0].BitBlt(pArea->x1, pArea->y1, width, height, pPixels);
#endif
	lv_display_flush_ready(pDisplay);
}

#ifdef BUT_PINS
static void Rotate(lv_display_t *pDisplay)
{
	int width;
	int height;

#ifdef TFT2_PINS
	s_SideBySide = !s_SideBySide;
	for (auto &panel : s_Panels)
	{
		panel.Orientation(s_SideBySide ? DISPL_ORIENT_PORTRAIT : DISPL_ORIENT_LANDSCAPE);
	}
#else
	s_Panels[0].Rotate90();
#endif
	DisplaySize(width, height);
	lv_display_set_resolution(pDisplay, width, height);
}
#endif

int main()
{
	lv_display_t *display;
	int width;
	int height;
	TimerCfg_t timerCfg = {
		.DevNo = 2, .ClkSrc = TIMER_CLKSRC_DEFAULT, .Freq = 1000000, .IntPrio = 7,
	};
#ifdef BUT_PINS
	bool pressed = false;
	bool sample = false;
	uint32_t changed = 0;

	IOPinCfg(s_Buttons, sizeof(s_Buttons) / sizeof(s_Buttons[0]));
#endif
#ifdef LVGL_FIRST_HF_TIMER
	timerCfg.DevNo = TimerGetLowFreqDevCount();
	timerCfg.IntPrio = IRQ_PRIO_NORMAL;
#endif
	if (!s_Spi.Init(s_SpiCfg))
	{
		return 1;
	}
	for (unsigned i = 0; i < sizeof(s_Panels) / sizeof(s_Panels[0]); i++)
	{
		if (!s_Panels[i].Init(s_PanelCfg[i], &s_Spi))
		{
			return 1;
		}
		s_Panels[i].Clear();
		s_Panels[i].Backlight(true);
	}
	if (!TimerInit(&s_Timer, &timerCfg) ||
		!msTimerEnableTrigger(&s_Timer, 0, 5, TIMER_TRIG_TYPE_CONTINUOUS, nullptr, nullptr) ||
		!LvglInit(s_Pool, sizeof(s_Pool)))
	{
		return 1;
	}
	lv_tick_set_cb(Milliseconds);
	DisplaySize(width, height);
	display = lv_display_create(width, height);
	if (!display)
	{
		return 1;
	}
	lv_display_set_color_format(display, LV_COLOR_FORMAT_RGB565);
	lv_display_set_buffers(display, s_Draw, nullptr, sizeof(s_Draw), LV_DISPLAY_RENDER_MODE_PARTIAL);
	lv_display_set_flush_cb(display, Flush);
#if LV_USE_DEMO_STRESS
	lv_demo_stress();
#elif LV_USE_DEMO_BENCHMARK
	lv_demo_benchmark();
#else
	lv_example_anim_2();
#endif
	while (true)
	{
#ifdef BUT_PINS
		bool down = !IOPinRead(BUT1_PORT, BUT1_PIN);
#ifdef BUT2_PIN
		down = down || !IOPinRead(BUT2_PORT, BUT2_PIN);
#endif
		uint32_t now = Milliseconds();

		if (down != sample)
		{
			sample = down;
			changed = now;
		}
		if (sample != pressed && now - changed >= 20)
		{
			pressed = sample;
			if (pressed)
			{
				Rotate(display);
			}
		}
#endif
		lv_timer_handler();
		__WFE();
	}
}
