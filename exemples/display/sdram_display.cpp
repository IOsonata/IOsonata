// SPDX-License-Identifier: MIT
#include "coredev/sdram.h"
#include "sdram_display.h"
#include "board.h"

static const IOPinCfg_t s_SdramPins[] = SDRAM_PINS;

static const SdramCfg_t s_SdramCfg = {
	.DevNo = SDRAM_DEVNO,
	.pIOPinMap = s_SdramPins,
	.NbIOPins = sizeof(s_SdramPins) / sizeof(IOPinCfg_t),
	.Rate = SDRAM_RATE,
	.BusWidth = SDRAM_BUS_WIDTH,
	.DevWidth = SDRAM_DEV_WIDTH,
	.NbBanks = SDRAM_NB_BANKS,
	.RowBits = SDRAM_ROW_BITS,
	.ColBits = SDRAM_COL_BITS,
	.CasLatency = SDRAM_CAS_LATENCY,
	.TwrClk = SDRAM_TWR_CLK,
	.TmrdClk = SDRAM_TMRD_CLK,
	.RefreshNs = SDRAM_REFRESH_NS,
	.TrcdNs = SDRAM_TRCD_NS,
	.TrpNs = SDRAM_TRP_NS,
	.TrasNs = SDRAM_TRAS_NS,
	.TrcNs = SDRAM_TRC_NS,
	.TrfcNs = SDRAM_TRFC_NS,
	.TrrdNs = SDRAM_TRRD_NS,
	.TwrNs = SDRAM_TWR_NS,
	.TaprNs = SDRAM_TAPR_NS,
	.TsrexNs = SDRAM_TSREX_NS,
	.TxsrNs = SDRAM_TXSR_NS,
};

static Sdram s_Sdram;

static const IOPinCfg_t s_DisplayPins[] = TFT_PINS;
static const DisplayTiming_t s_DisplayTiming = DISPLAY_TIMING;

static DisplayCfg_t s_DisplayCfg = {
	.DevAddr = 0,
	.pPins = s_DisplayPins,
	.NbPins = sizeof(s_DisplayPins) / sizeof(IOPinCfg_t),
	.Stride = (uint16_t)(DISPLAY_WIDTH * DISPLAY_PIXEL_SIZE / 8),
	.Width = DISPLAY_WIDTH,
	.Height = DISPLAY_HEIGHT,
	.PixelSize = DISPLAY_PIXEL_SIZE,
	.Orient = DISPLAY_ORIENTATION,
	.pTiming = &s_DisplayTiming,
	.pFrameBuffer = NULL,
};

bool DemoSdramDisplayInit(Display &Panel, void **ppPool, size_t PoolSize)
{
	size_t frameBytes = (size_t)s_DisplayCfg.Stride * s_DisplayCfg.Height;
	size_t poolOffset = (frameBytes + 7U) & ~(size_t)7U;

	if (!s_Sdram.Init(s_SdramCfg) || s_Sdram.Size() < frameBytes)
	{
		return false;
	}
	if (ppPool)
	{
		if (poolOffset > s_Sdram.Size() || PoolSize > s_Sdram.Size() - poolOffset)
		{
			return false;
		}
		*ppPool = (uint8_t *)s_Sdram.Base() + poolOffset;
	}
	s_DisplayCfg.pFrameBuffer = s_Sdram.Base();
	return Panel.Init(s_DisplayCfg, NULL);
}
