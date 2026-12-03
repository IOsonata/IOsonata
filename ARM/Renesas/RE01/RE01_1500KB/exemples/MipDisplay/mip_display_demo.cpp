// SPDX-License-Identifier: MIT
#include "coredev/spi.h"
#include "coredev/system_core_clock.h"
#include "coredev/timer.h"
#include "idelay.h"
#include "board.h"
#include "mip_display_demo.h"

McuOsc_t g_McuOsc = {
	{OSC_TYPE_RC, 32000000, 20, 0}, {OSC_TYPE_RC, 32768, 20, 0},
	false, 0, 32000000
};

static const IOPinCfg_t s_SpiPins[] = {
	{LCD_PORT, LCD_SCK, LCD_SPI_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
	{LCD_PORT, LCD_MISO, LCD_SPI_PINOP, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
	{LCD_PORT, LCD_MOSI, LCD_SPI_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}
};
static const SPICfg_t s_SpiCfg = {
	.DevNo = LCD_SPI_DEVNO, .Phy = SPIPHY_NORMAL, .Mode = SPIMODE_MASTER,
	.pIOPinMap = s_SpiPins, .NbIOPins = 3, .Rate = 400000, .DataSize = 8,
	.BitOrder = SPIDATABIT_LSB, .DataPhase = SPIDATAPHASE_FIRST_CLK,
	.ClkPol = SPICLKPOL_HIGH, .ChipSel = SPICSEL_MAN
};
static const IOPinCfg_t s_Pins[] = {
	{LCD_PORT, LCD_SCS, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
	{LCD_PORT, LCD_RST, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
	{LCD_PORT, LCD_VCOM, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}
};
static uint8_t s_Frame[DISPLAY_HEIGHT * DISPLAY_WIDTH / 8];
static const DisplayCfg_t s_DisplayCfg = {
	.DevAddr = 0, .pPins = s_Pins, .NbPins = 3, .Stride = DISPLAY_WIDTH / 8,
	.Width = DISPLAY_WIDTH, .Height = DISPLAY_HEIGHT, .PixelSize = 1,
	.Orient = DISPL_ORIENT_LANDSCAPE, .pFrameBuffer = s_Frame
};
static const TimerCfg_t s_TimerCfg = {
	.DevNo = 0, .ClkSrc = TIMER_CLKSRC_DEFAULT, .Freq = 32768, .IntPrio = 1
};
static SPI s_Spi;
static TimerDev_t s_Timer;
static LcdTN0181 *s_Panel;

bool DemoDisplayInit(LcdTN0181 &Panel)
{
	if (!s_Spi.Init(s_SpiCfg) || !TimerInit(&s_Timer, &s_TimerCfg))
	{
		return false;
	}
	if (!Panel.Init(s_DisplayCfg, &s_Spi))
	{
		TimerPowerOff(&s_Timer);
		return false;
	}
	s_Panel = &Panel;
	Panel.Service(TimerGetMicrosecond(&s_Timer));
	return true;
}

void DemoDisplayWait(unsigned Milliseconds)
{
	uint32_t start = TimerGetMicrosecond(&s_Timer);
	uint32_t now = start;
	bool sent;

	// Finish the scene before its viewing interval. ClockDisplayDemo polls
	// once per timer wake to keep SW3 responsive. Retry short writes later.
	do
	{
		sent = s_Panel->Service(now);
		if (!Milliseconds) { return; }
		if (sent) { break; }
		msDelay(1);
		now = TimerGetMicrosecond(&s_Timer);
	} while (now - start < 2000000U);

	start = TimerGetMicrosecond(&s_Timer);
	while ((uint32_t)(TimerGetMicrosecond(&s_Timer) - start) / 1000U < Milliseconds)
	{
		s_Panel->Service(TimerGetMicrosecond(&s_Timer));
		msDelay(1);
	}
}
