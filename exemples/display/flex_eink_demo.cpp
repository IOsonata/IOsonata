// SPDX-License-Identifier: MIT
#include "board.h"
#include "coredev/spi.h"
#include "display/display_gdew029m06.h"
#include "iopinctrl.h"
#include "idelay.h"

int main()
{
	static const IOPinCfg_t spiPins[] = SPI_PINS;
	static const IOPinCfg_t panelPins[] = EPD_PINS;
	static const SPICfg_t spiCfg = {
		.DevNo = SPI_DEVNO, .Phy = SPIPHY_NORMAL, .Mode = SPIMODE_MASTER,
		.pIOPinMap = spiPins, .NbIOPins = sizeof(spiPins) / sizeof(spiPins[0]),
		.Rate = 4000000, .DataSize = 8, .MaxRetry = 5, .BitOrder = SPIDATABIT_MSB,
		.DataPhase = SPIDATAPHASE_FIRST_CLK, .ClkPol = SPICLKPOL_HIGH,
		.ChipSel = SPICSEL_AUTO, .bDmaEn = true, .bIntEn = false, .IntPrio = 6,
	};
	static uint8_t frame[EpdGDEW029M06::FrameBytes];
	static const DisplayCfg_t panelCfg = {
		.DevAddr = 0, .pPins = panelPins, .NbPins = sizeof(panelPins) / sizeof(panelPins[0]),
		.Width = EpdGDEW029M06::NativeWidth, .Height = EpdGDEW029M06::NativeHeight,
		.PixelSize = 1, .Orient = DISPL_ORIENT_LANDSCAPE, .pFrameBuffer = frame,
	};
	static SPI spi;
	static EpdGDEW029M06 panel;
	unsigned page = 0;

	IOPinConfig(BUTTON_PORT, BUTTON_PIN, IOPINOP_GPIO, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL);
	if (!spi.Init(spiCfg) || !panel.Init(panelCfg, &spi))
	{
		return 1;
	}
	for (;;)
	{
		panel.Clear();
		panel.SetCursor(4, 6);
		panel.printf("IOsonata flex e-paper\r\n  Page %u", ++page);
		for (unsigned i = 0; i < 8; i++)
		{
			panel.Fill(4 + i * 36, 48, 32, 48, (i + page) & 1U);
		}
		if (!panel.Enable() || !panel.Update())
		{
			return 1;
		}
		panel.Disable();
		while (IOPinRead(BUTTON_PORT, BUTTON_PIN)) { msDelay(20); }
		while (!IOPinRead(BUTTON_PORT, BUTTON_PIN)) { msDelay(20); }
	}
}
