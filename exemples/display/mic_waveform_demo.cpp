// SPDX-License-Identifier: MIT
#include "coredev/interrupt.h"
#include "coredev/pdm.h"
#include "board.h"
#include "sdram_display.h"
#include DISPLAY_DRIVER_HEADER

static void MicEvent(PdmDev_t *pDev, DEVINTRF_EVT Evt);

static DISPLAY_DRIVER s_Display;
static PdmDev_t s_Mic;
static const int s_SamplesPerColumn = 16;
static const int s_FullScale = 4096;
static const int s_Top = 30;
static const int s_BlockBytes = 256;
static_assert(s_BlockBytes % (sizeof(int16_t) * s_SamplesPerColumn) == 0,
	"Each PCM block must contain complete waveform columns");

static const IOPinCfg_t s_Pins[] = PDM_PINS;
alignas(4) static uint8_t s_Fifo[CFIFO_TOTAL_MEMSIZE(8, s_BlockBytes)];
static volatile bool s_Overrun;
static const PdmCfg_t s_Config = {
	.pPins = s_Pins,
	.NbPins = sizeof(s_Pins) / sizeof(s_Pins[0]),
	.Freq = PDM_CLOCK_HZ,
	.SmplMode = PDM_SAMPLE_EDGE,
	.OpMode = PDM_OPMODE_MONO_LEFT,
	.bIntEn = true,
	.IntPrio = IRQ_PRIO_NORMAL,
	.EvtHandler = MicEvent,
	.pFifoMem = s_Fifo,
	.FifoMemSize = sizeof(s_Fifo),
	.FifoBlkSize = s_BlockBytes,
};

static void MicEvent(PdmDev_t *pDev, DEVINTRF_EVT Evt)
{
	(void)pDev;
	if (Evt == DEVINTRF_EVT_RX_FIFO_FULL)
	{
		s_Overrun = true;
	}
}

static int WaveY(int Sample, int Center, int HalfHeight)
{
	if (Sample > s_FullScale)
	{
		Sample = s_FullScale;
	}
	if (Sample < -s_FullScale)
	{
		Sample = -s_FullScale;
	}
	return Center - Sample * HalfHeight / s_FullScale;
}

static int DrawBlock(const uint16_t *pSamples, int Count, int X)
{
	int height = s_Display.Height() - s_Top;
	int half = (height - 1) / 2;
	int center = s_Top + half;
	int width = s_Display.Width();
	int low;
	int high;
	int sample;
	int top;
	int bottom;
	uint16_t color;
	int i;
	int j;

	for (i = 0; i < Count; i += s_SamplesPerColumn)
	{
		low = (int16_t)pSamples[i];
		high = low;
		for (j = i + 1; j < i + s_SamplesPerColumn && j < Count; j++)
		{
			sample = (int16_t)pSamples[j];
			if (sample < low)
			{
				low = sample;
			}
			if (sample > high)
			{
				high = sample;
			}
		}
		s_Display.Fill(X, s_Top, 1, height, 0);
		s_Display.SetPixel(X, center, 0x4208);
		top = WaveY(high, center, half);
		bottom = WaveY(low, center, half);
		color = low < -s_FullScale || high > s_FullScale ? 0xf800 : 0x07e0;
		s_Display.Fill(X, top, 1, bottom - top + 1, color);
		if (++X == width)
		{
			X = 0;
		}
	}
	return X;
}

int main()
{
	const uint16_t *block;
	int x = 0;

	if (!DemoSdramDisplayInit(s_Display))
	{
		return 1;
	}
	s_Display.Backlight(true);
	s_Display.SetCursor(6, 16);
	s_Display.printf("Microphone   +/-4096 PCM   16 samples/pixel");
	if (!PdmInit(&s_Mic, &s_Config) || !PdmStart(&s_Mic))
	{
		s_Display.SetCursor(6, 48);
		s_Display.printf("PDM initialization failed");
		return 1;
	}
	while (!s_Overrun)
	{
		block = PdmGetSamples(&s_Mic);
		if (block)
		{
			x = DrawBlock(block, s_Mic.NbSamples, x);
		}
		else
		{
			__WFE();
		}
	}
	PdmPowerOff(&s_Mic);
	s_Display.SetCursor(6, 48);
	s_Display.printf("PDM capture overrun");
	return 1;
}
