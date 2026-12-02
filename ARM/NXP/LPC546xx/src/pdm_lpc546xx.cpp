// SPDX-License-Identifier: MIT
// Mono PDM1 capture. The hardware decimator supplies signed 16-bit PCM.
#include "clock_lpc546xx.h"
#include "coredev/system_core_clock.h"
#include "coredev/pdm.h"

static const unsigned s_Watermark = 8;
static PdmDev_t *s_pDev;
static uint16_t *s_pBlock;
static int s_Index;
static unsigned s_Divider;
static bool s_Borrowed;
static bool s_Enabled;
static volatile bool s_Running;

static bool PdmOwned(PdmDev_t *pDev)
{
	return pDev && pDev == s_pDev;
}

static void PdmHalt()
{
	NVIC_DisableIRQ(DMIC0_IRQn);
	DMIC0->CHANEN = 0;
	DMIC0->CHANNEL[1].FIFO_CTRL = 0;
	NVIC_ClearPendingIRQ(DMIC0_IRQn);
	s_Running = false;
}

static void PdmService()
{
	uint32_t status;
	unsigned i;
	uint16_t samples[s_Watermark];
	PdmDev_t *dev = s_pDev;

	if (!s_Running)
	{
		return;
	}
	status = DMIC0->CHANNEL[1].FIFO_STATUS;
	if (status & DMIC_CHANNEL_FIFO_STATUS_OVERRUN_MASK)
	{
		PdmHalt();
		if (dev->CfgData.EvtHandler)
		{
			dev->CfgData.EvtHandler(dev, DEVINTRF_EVT_RX_FIFO_FULL);
		}
		return;
	}
	if (!(status & DMIC_CHANNEL_FIFO_STATUS_INT_MASK))
	{
		return;
	}
	for (i = 0; i < s_Watermark; i++)
	{
		samples[i] = (uint16_t)DMIC0->CHANNEL[1].FIFO_DATA;
	}
	DMIC0->CHANNEL[1].FIFO_STATUS = DMIC_CHANNEL_FIFO_STATUS_INT_MASK;
	for (i = 0; i < s_Watermark && s_Running; i++)
	{
		if (!s_pBlock)
		{
			s_pBlock = (uint16_t *)CFifoResv(dev->hFifo);
			if (!s_pBlock)
			{
				PdmHalt();
				if (dev->CfgData.EvtHandler)
				{
					dev->CfgData.EvtHandler(dev, DEVINTRF_EVT_RX_FIFO_FULL);
				}
				return;
			}
		}
		s_pBlock[s_Index++] = samples[i];
		if (s_Index == dev->NbSamples)
		{
			CFifoPut(dev->hFifo);
			s_Index = 0;
			s_pBlock = NULL;
			if (dev->CfgData.bIntEn && dev->CfgData.EvtHandler)
			{
				dev->CfgData.EvtHandler(dev, DEVINTRF_EVT_RX_DATA);
			}
		}
	}
}

extern "C" void DMIC0_IRQHandler(void)
{
	PdmService();
}

bool PdmInit(PdmDev_t * const pDev, const PdmCfg_t * const pCfg)
{
	const IOPinCfg_t *pins;
	uint32_t clock;
	uint32_t requested;
	uint32_t div;
	uint32_t lower;
	uint32_t upper;

	if (!pDev || s_pDev || !pCfg || !pCfg->pPins || pCfg->NbPins != 2 ||
		(pCfg->bIntEn && (pCfg->IntPrio < 0 || pCfg->IntPrio >= (1 << __NVIC_PRIO_BITS))) ||
		(pCfg->OpMode != PDM_OPMODE_MONO_LEFT && pCfg->OpMode != PDM_OPMODE_MONO_RIGHT) ||
		(pCfg->SmplMode != PDM_SMPLMODE_RISING && pCfg->SmplMode != PDM_SMPLMODE_FALLING) ||
		pCfg->GainLeft || pCfg->GainRight || !pCfg->pFifoMem || ((uintptr_t)pCfg->pFifoMem & 3U) ||
		!pCfg->FifoBlkSize || (pCfg->FifoBlkSize & 1U) || pCfg->FifoMemSize <= sizeof(CFifo_t) ||
		(pCfg->FifoMemSize - sizeof(CFifo_t)) / pCfg->FifoBlkSize < 2)
	{
		return false;
	}
	pins = pCfg->pPins;
	if (pins[0].PortNo != 1 || pins[0].PinNo != 2 || pins[0].PinOp != IOPINOP_FUNC5 ||
		pins[0].PinDir != IOPINDIR_OUTPUT || pins[1].PinDir != IOPINDIR_INPUT ||
		pins[1].PortNo != 1 || pins[1].PinNo != 3 || pins[1].PinOp != IOPINOP_FUNC5)
	{
		return false;
	}
	clock = SystemPeriphClockGet(LPC546XX_PCLK_FRO12M);
	if (!clock)
	{
		return false;
	}
	requested = pCfg->Freq ? pCfg->Freq : 1000000;
	div = clock / requested;
	if (div < 1)
	{
		div = 1;
	}
	else if (div >= 256)
	{
		div = 256;
	}
	else
	{
		upper = clock / div;
		lower = clock / (div + 1);
		if (upper - requested > requested - lower)
		{
			div++;
		}
	}
	pDev->hFifo = CFifoInit(pCfg->pFifoMem, pCfg->FifoMemSize, pCfg->FifoBlkSize, true);
	if (!pDev->hFifo)
	{
		return false;
	}
	pDev->CfgData = *pCfg;
	pDev->CfgData.Freq = clock / div;
	pDev->NbSamples = pCfg->FifoBlkSize / 2;
	s_Divider = div - 1;
	s_pDev = pDev;
	if (!PdmEnable(pDev))
	{
		s_pDev = NULL;
		pDev->hFifo = NULL;
		pDev->NbSamples = 0;
		return false;
	}
	IOPinCfg(pins, 2);
	return true;
}

bool PdmEnable(PdmDev_t *pDev)
{
	if (!PdmOwned(pDev))
	{
		return false;
	}
	if (!s_Enabled)
	{
		if (!SystemHighFreqClockEnable())
		{
			return false;
		}
		SYSCON->AHBCLKCTRLSET[1] = SYSCON_AHBCLKCTRL_DMIC_MASK;
		SYSCON->PRESETCTRLSET[1] = SYSCON_PRESETCTRL_DMIC_RST_MASK;
		SYSCON->PRESETCTRLCLR[1] = SYSCON_PRESETCTRL_DMIC_RST_MASK;
		SYSCON->DMICCLKSEL = 0;
		SYSCON->DMICCLKDIV = s_Divider;
		s_Enabled = true;
	}
	return true;
}

bool PdmStart(PdmDev_t *pDev)
{
	bool falling;

	if (!PdmOwned(pDev) || !s_Enabled)
	{
		return false;
	}
	if (s_Running)
	{
		return true;
	}
	PdmStop(pDev);
	falling = pDev->CfgData.SmplMode == PDM_SMPLMODE_FALLING;
	if (pDev->CfgData.OpMode == PDM_OPMODE_MONO_RIGHT)
	{
		falling = !falling;
	}
	DMIC0->IOCFG = 0;
	DMIC0->USE2FS = 1;
	DMIC0->CHANNEL[1].DIVHFCLK = 0;
	DMIC0->CHANNEL[1].OSR = 25;
	DMIC0->CHANNEL[1].GAINSHIFT = 2;
	DMIC0->CHANNEL[1].PHY_CTRL = DMIC_CHANNEL_PHY_CTRL_PHY_FALL(falling);
	DMIC0->CHANNEL[1].DC_CTRL = DMIC_CHANNEL_DC_CTRL_DCPOLE(1) |
		DMIC_CHANNEL_DC_CTRL_DCGAIN(1) | DMIC_CHANNEL_DC_CTRL_SATURATEAT16BIT_MASK;
	DMIC0->CHANNEL[1].FIFO_STATUS = DMIC_CHANNEL_FIFO_STATUS_INT_MASK | DMIC_CHANNEL_FIFO_STATUS_OVERRUN_MASK |
		DMIC_CHANNEL_FIFO_STATUS_UNDERRUN_MASK;
	DMIC0->CHANNEL[1].FIFO_CTRL = DMIC_CHANNEL_FIFO_CTRL_ENABLE_MASK |
		DMIC_CHANNEL_FIFO_CTRL_RESETN_MASK | DMIC_CHANNEL_FIFO_CTRL_INTEN_MASK |
		DMIC_CHANNEL_FIFO_CTRL_TRIGLVL(s_Watermark - 1);
	s_Running = true;
	if (pDev->CfgData.bIntEn)
	{
		NVIC_SetPriority(DMIC0_IRQn, pDev->CfgData.IntPrio);
		NVIC_EnableIRQ(DMIC0_IRQn);
	}
	DMIC0->CHANEN = DMIC_CHANEN_EN_CH1_MASK;
	return true;
}

void PdmStop(PdmDev_t *pDev)
{
	if (PdmOwned(pDev) && s_Enabled)
	{
		PdmHalt();
		CFifoFlush(pDev->hFifo);
		s_pBlock = NULL;
		s_Index = 0;
		s_Borrowed = false;
	}
}

void PdmSetMode(PdmDev_t *pDev, PDM_OPMODE Mode)
{
	if (PdmOwned(pDev) && (Mode == PDM_OPMODE_MONO_RIGHT || Mode == PDM_OPMODE_MONO_LEFT))
	{
		PdmStop(pDev);
		pDev->CfgData.OpMode = Mode;
	}
}

uint16_t *PdmGetSamples(PdmDev_t *pDev)
{
	uint16_t *block;

	if (!PdmOwned(pDev) || !s_Enabled)
	{
		return NULL;
	}
	if (s_Borrowed)
	{
		CFifoGet(pDev->hFifo);
		s_Borrowed = false;
	}
	if (!pDev->CfgData.bIntEn)
	{
		PdmService();
	}
	block = (uint16_t *)CFifoPeek(pDev->hFifo);
	s_Borrowed = block != NULL;
	return block;
}

void PdmDisable(PdmDev_t *pDev)
{
	if (PdmOwned(pDev) && s_Enabled)
	{
		PdmStop(pDev);
		SYSCON->DMICCLKDIV = SYSCON_DMICCLKDIV_HALT_MASK;
		SYSCON->DMICCLKSEL = 7;
		SYSCON->AHBCLKCTRLCLR[1] = SYSCON_AHBCLKCTRL_DMIC_MASK;
		s_Enabled = false;
		SystemHighFreqClockDisable();
	}
}

void PdmPowerOff(PdmDev_t *pDev)
{
	if (PdmOwned(pDev))
	{
		PdmDisable(pDev);
		IOPinDis(pDev->CfgData.pPins, pDev->CfgData.NbPins);
		pDev->hFifo = NULL;
		pDev->NbSamples = 0;
		s_pDev = NULL;
	}
}
