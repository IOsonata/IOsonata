/**-------------------------------------------------------------------------
@file	pdm_nrf71.cpp

@brief	nRF71 PDM20 and PDM21 microphone capture.

@author	Hoang Nguyen Hoan
@date	Jan. 2, 2027

@license

MIT License

Copyright (c) 2027, I-SYST inc., all rights reserved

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
#include "nrf.h"
#include "nrf_mem.h"
#include "nrf_peripherals.h"
#include "coredev/pdm.h"
#include "coredev/system_core_clock.h"
#include "iopinctrl.h"

#define PDM_PCLK_HZ			32000000UL
#define PDM_STOP_WAIT		100000U

typedef struct {
	NRF_PDM_Type *pReg;
	IRQn_Type IrqNo;
	PdmDev_t *pDev;
	volatile bool Running;
	volatile bool Stopping;
	bool Started;
	bool Queued;
	bool Borrowed;
} nRFPdmDev_t;

// PdmCfg_t has no instance number. Assign the first available peripheral
// to each PdmDev_t until PdmPowerOff releases it.
static nRFPdmDev_t s_Pdm[] = {
	{ NRF_PDM20_S, PDM20_IRQn, },
	{ NRF_PDM21_S, PDM21_IRQn, },
};

static nRFPdmDev_t *PdmDevice(PdmDev_t *pDev)
{
	for (auto &dev : s_Pdm)
	{
		if (pDev && dev.pDev == pDev)
		{
			return &dev;
		}
	}
	return NULL;
}

static bool PdmPinValid(const IOPinCfg_t &Pin)
{
	return (Pin.PortNo == 1 && (unsigned)Pin.PinNo < IOPIN_P1_MAXCOUNT) ||
		   (Pin.PortNo == 3 && (unsigned)Pin.PinNo < IOPIN_P3_MAXCOUNT);
}

static uint32_t PdmDivider(uint32_t Freq)
{
	uint32_t div;
	uint32_t high;
	uint32_t low;

	if (!Freq)
	{
		Freq = 1000000;
	}
	div = PDM_PCLK_HZ / Freq;
	if (div < PDM_PRESCALER_DIVISOR_Min)
	{
		return PDM_PRESCALER_DIVISOR_Min;
	}
	if (div >= PDM_PRESCALER_DIVISOR_Max)
	{
		return PDM_PRESCALER_DIVISOR_Max;
	}
	high = PDM_PCLK_HZ / div;
	low = PDM_PCLK_HZ / (div + 1);
	return high - Freq > Freq - low ? div + 1 : div;
}

static void PdmMode(nRFPdmDev_t *pHw, PDM_OPMODE Mode)
{
	PdmCfg_t *cfg = &pHw->pDev->CfgData;
	bool rising = cfg->SmplMode == PDM_SMPLMODE_RISING;
	uint32_t mode = 0;

	if (Mode != PDM_OPMODE_STEREO)
	{
		mode = PDM_MODE_OPERATION_Msk;
		if (Mode == PDM_OPMODE_MONO_RIGHT)
		{
			rising = !rising;
		}
	}
	if (rising)
	{
		mode |= PDM_MODE_EDGE_Msk;
	}
	// Mono always takes the left hardware channel, even on the opposite edge.
	pHw->pReg->GAINL = Mode == PDM_OPMODE_MONO_RIGHT ? cfg->GainRight : cfg->GainLeft;
	pHw->pReg->GAINR = cfg->GainRight;
	pHw->pReg->MODE = mode;
	cfg->OpMode = Mode;
}

bool PdmInit(PdmDev_t * const pDev, const PdmCfg_t * const pCfg)
{
	nRFPdmDev_t *hw = NULL;
	NRF_PDM_Type *reg;
	const IOPinCfg_t *clk;
	const IOPinCfg_t *din;
	uintptr_t addr;
	uintptr_t other;
	uintptr_t end = NRF_MEMORY_RAM3_BASE + NRF_MEMORY_RAM3_SIZE;
	uint32_t clkPin;
	uint32_t dinPin;
	uint32_t div;
	uint32_t block;

	if (!pDev || !pCfg || !pCfg->pPins || pCfg->NbPins != 2 ||
		(unsigned)pCfg->OpMode > PDM_OPMODE_STEREO || (unsigned)pCfg->SmplMode > PDM_SMPLMODE_RISING ||
		(unsigned)pCfg->GainLeft > PDM_GAINL_GAINL_MaxGain || (unsigned)pCfg->GainRight > PDM_GAINR_GAINR_MaxGain ||
		(pCfg->bIntEn && (unsigned)pCfg->IntPrio >= (1U << __NVIC_PRIO_BITS)))
	{
		return false;
	}

	clk = &pCfg->pPins[PDM_CLKPIN_IDX];
	din = &pCfg->pPins[PDM_DINPIN_IDX];
	if (!PdmPinValid(*clk) || !PdmPinValid(*din) ||
		clk->PinDir != IOPINDIR_OUTPUT || din->PinDir != IOPINDIR_INPUT ||
		(clk->PortNo == din->PortNo && clk->PinNo == din->PinNo))
	{
		return false;
	}

	// Two EasyDMA blocks and at least one completed block for the reader.
	addr = (uintptr_t)pCfg->pFifoMem;
	block = pCfg->FifoBlkSize;
	if ((addr & 3U) || addr < NRF_MEMORY_RAM0_BASE || addr >= end ||
		pCfg->FifoMemSize > end - addr || !block || (block & 3U) ||
		block > PDM_SAMPLE_MAXCNT_BUFFSIZE_Max || pCfg->FifoMemSize < CFIFO_TOTAL_MEMSIZE(3, block))
	{
		return false;
	}

	clkPin = (clk->PortNo << PDM_PSEL_CLK_PORT_Pos) | clk->PinNo;
	dinPin = (din->PortNo << PDM_PSEL_DIN_PORT_Pos) | din->PinNo;
	for (auto &dev : s_Pdm)
	{
		if (dev.pDev)
		{
			// A disabled device still owns its pins and sample storage.
			other = (uintptr_t)dev.pDev->CfgData.pFifoMem;
			if (dev.pDev == pDev ||
				(addr < other + dev.pDev->CfgData.FifoMemSize && other < addr + pCfg->FifoMemSize) ||
				dev.pReg->PSEL.CLK == clkPin || dev.pReg->PSEL.CLK == dinPin ||
				dev.pReg->PSEL.DIN == clkPin || dev.pReg->PSEL.DIN == dinPin)
			{
				return false;
			}
		}
		else if (!hw && !dev.pReg->ENABLE)
		{
			hw = &dev;
		}
	}
	if (!hw || !SystemHighFreqClockEnable())
	{
		return false;
	}

	pDev->hFifo = CFifoInit(pCfg->pFifoMem, pCfg->FifoMemSize, block, true);
	if (!pDev->hFifo)
	{
		SystemHighFreqClockDisable();
		return false;
	}
	hw->pDev = pDev;
	reg = hw->pReg;
	pDev->CfgData = *pCfg;
	pDev->NbSamples = block / sizeof(int16_t);

	IOPinClear(clk->PortNo, clk->PinNo);
	IOPinCfg(pCfg->pPins, pCfg->NbPins);
	reg->PSEL.CLK = clkPin;
	reg->PSEL.DIN = dinPin;

	div = PdmDivider(pCfg->Freq);
	reg->CLKSELECT = PDM_CLKSELECT_SRC_PCLK32M;
	reg->PRESCALER = div;
	reg->RATIO = PDM_RATIO_RATIO_Ratio64;
	pDev->CfgData.Freq = PDM_PCLK_HZ / div;
	PdmMode(hw, pCfg->OpMode);
	reg->DMA.TERMINATEONBUSERROR = PDM_DMA_TERMINATEONBUSERROR_ENABLE_Enabled;
	reg->INTEN = 0;
	reg->ENABLE = PDM_ENABLE_ENABLE_Enabled;
	return true;
}

bool PdmEnable(PdmDev_t *pDev)
{
	nRFPdmDev_t *hw = PdmDevice(pDev);

	if (!hw)
	{
		return false;
	}
	if (!hw->pReg->ENABLE)
	{
		if (!SystemHighFreqClockEnable())
		{
			return false;
		}
		hw->pReg->ENABLE = PDM_ENABLE_ENABLE_Enabled;
	}
	return true;
}

static void PdmHalt(nRFPdmDev_t *pHw)
{
	NRF_PDM_Type *reg = pHw->pReg;

	reg->INTEN = 0;
	pHw->Running = false;
	pHw->Stopping = true;
	if (!reg->EVENTS_STOPPED)
	{
		reg->TASKS_STOP = 1;
	}
}

void PdmStop(PdmDev_t *pDev)
{
	nRFPdmDev_t *hw = PdmDevice(pDev);
	NRF_PDM_Type *reg;
	uint32_t count = PDM_STOP_WAIT;

	if (!hw || !hw->pReg->ENABLE)
	{
		return;
	}
	reg = hw->pReg;
	NVIC_DisableIRQ(hw->IrqNo);
	if (hw->Running)
	{
		PdmHalt(hw);
	}
	if (hw->Stopping)
	{
		// STOP also generates END for the partial block. Never publish it.
		while (!reg->EVENTS_STOPPED && count)
		{
			count--;
		}
		if (!reg->EVENTS_STOPPED)
		{
			reg->ENABLE = PDM_ENABLE_ENABLE_Disabled;
			reg->ENABLE = PDM_ENABLE_ENABLE_Enabled;
		}
		hw->Stopping = false;
	}
	reg->EVENTS_STARTED = 0;
	reg->EVENTS_END = 0;
	reg->EVENTS_STOPPED = 0;
	reg->EVENTS_DMA.BUSERROR = 0;
	reg->SAMPLE.PTR = 0;
	reg->SAMPLE.MAXCNT = 0;
	NVIC_ClearPendingIRQ(hw->IrqNo);
	hw->Started = false;
	hw->Queued = false;
	hw->Borrowed = false;
	CFifoFlush(pDev->hFifo);
}

bool PdmStart(PdmDev_t *pDev)
{
	nRFPdmDev_t *hw = PdmDevice(pDev);
	NRF_PDM_Type *reg;
	uint8_t *block;

	if (!hw || !hw->pReg->ENABLE)
	{
		return false;
	}
	if (hw->Running)
	{
		return true;
	}
	PdmStop(pDev);
	reg = hw->pReg;
	block = CFifoResv(pDev->hFifo);
	if (!block)
	{
		return false;
	}
	reg->SAMPLE.PTR = (uint32_t)block;
	reg->SAMPLE.MAXCNT = pDev->CfgData.FifoBlkSize;
	hw->Running = true;
	if (pDev->CfgData.bIntEn)
	{
		NVIC_SetPriority(hw->IrqNo, pDev->CfgData.IntPrio);
		reg->INTEN = PDM_INTEN_STARTED_Msk | PDM_INTEN_END_Msk |
					 PDM_INTEN_STOPPED_Msk | PDM_INTEN_DMABUSERROR_Msk;
		NVIC_EnableIRQ(hw->IrqNo);
	}
	reg->TASKS_START = 1;
	return true;
}

void PdmSetMode(PdmDev_t *pDev, PDM_OPMODE Mode)
{
	nRFPdmDev_t *hw = PdmDevice(pDev);
	uint32_t enabled;

	if (hw && (unsigned)Mode <= PDM_OPMODE_STEREO)
	{
		PdmStop(pDev);
		enabled = hw->pReg->ENABLE;
		hw->pReg->ENABLE = PDM_ENABLE_ENABLE_Disabled;
		PdmMode(hw, Mode);
		hw->pReg->ENABLE = enabled;
	}
}

void PdmDisable(PdmDev_t *pDev)
{
	nRFPdmDev_t *hw = PdmDevice(pDev);

	if (hw && hw->pReg->ENABLE)
	{
		PdmStop(pDev);
		hw->pReg->ENABLE = PDM_ENABLE_ENABLE_Disabled;
		SystemHighFreqClockDisable();
	}
}

void PdmPowerOff(PdmDev_t * const pDev)
{
	nRFPdmDev_t *hw = PdmDevice(pDev);

	if (hw)
	{
		PdmDisable(pDev);
		hw->pReg->PSEL.CLK = PDM_PSEL_CLK_ResetValue;
		hw->pReg->PSEL.DIN = PDM_PSEL_DIN_ResetValue;
		IOPinDis(pDev->CfgData.pPins, pDev->CfgData.NbPins);
		pDev->hFifo = NULL;
		pDev->NbSamples = 0;
		hw->pDev = NULL;
	}
}

static void PdmFail(nRFPdmDev_t *pHw, DEVINTRF_EVT Event)
{
	PdmDev_t *dev = pHw->pDev;

	PdmHalt(pHw);
	if (dev->CfgData.EvtHandler)
	{
		dev->CfgData.EvtHandler(dev, Event);
	}
}

static void PdmService(nRFPdmDev_t *pHw)
{
	NRF_PDM_Type *reg = pHw->pReg;
	PdmDev_t *dev = pHw->pDev;
	hCFifo_t fifo;
	uint8_t *next;

	if (!pHw->Running)
	{
		return;
	}
	if (reg->EVENTS_DMA.BUSERROR || reg->EVENTS_STOPPED)
	{
		PdmFail(pHw, DEVINTRF_EVT_STATECHG);
		return;
	}

	fifo = dev->hFifo;
	if (reg->EVENTS_END)
	{
		reg->EVENTS_END = 0;
		// Without a second buffer the peripheral can already be writing
		// the first one again. Discard it if STARTED was serviced too late.
		if (!pHw->Queued)
		{
			PdmFail(pHw, DEVINTRF_EVT_RX_FIFO_FULL);
			return;
		}
		__DMB();
		CFifoPut(fifo);
		pHw->Queued = false;

		// As on nRF52, the handler can read the completed block here.
		// That also releases the previous block before we queue another.
		if (dev->CfgData.bIntEn && dev->CfgData.EvtHandler)
		{
			dev->CfgData.EvtHandler(dev, DEVINTRF_EVT_RX_DATA);
			if (!pHw->Running || pHw->pDev != dev)
			{
				return;
			}
		}
	}
	if (reg->EVENTS_STARTED)
	{
		reg->EVENTS_STARTED = 0;
		pHw->Started = true;
	}
	// STARTED latches the current pointer. The next block follows the
	// reserved one in the FIFO. END and STARTED can share an interrupt.
	if (pHw->Started && !pHw->Queued)
	{
		if (CFifoAvail(fifo) < 2)
		{
			PdmFail(pHw, DEVINTRF_EVT_RX_FIFO_FULL);
			return;
		}
		next = CFifoResv(fifo) + fifo->BlkSize;
		if (next == fifo->pMemStart + fifo->MaxIdxCnt * fifo->BlkSize)
		{
			next = fifo->pMemStart;
		}
		reg->SAMPLE.PTR = (uint32_t)next;
		reg->SAMPLE.MAXCNT = fifo->BlkSize;
		pHw->Queued = true;
		pHw->Started = false;
	}
}

uint16_t *PdmGetSamples(PdmDev_t *pDev)
{
	nRFPdmDev_t *hw = PdmDevice(pDev);
	uint16_t *block;

	if (!hw || !hw->Running)
	{
		return NULL;
	}
	// The reader owns the returned block until its next call.
	if (hw->Borrowed)
	{
		CFifoGet(pDev->hFifo);
		hw->Borrowed = false;
	}
	if (!pDev->CfgData.bIntEn)
	{
		PdmService(hw);
	}
	if (!hw->Running)
	{
		return NULL;
	}
	block = (uint16_t *)CFifoPeek(pDev->hFifo);
	hw->Borrowed = block != NULL;
	return block;
}

extern "C" void PDM20_IRQHandler(void)
{
	PdmService(&s_Pdm[0]);
}

extern "C" void PDM21_IRQHandler(void)
{
	PdmService(&s_Pdm[1]);
}

// Hardware PDM event and task routing is currently available on nRF52 only.
bool PdmPreparePeiStart(PdmDev_t *)
{
	return false;
}

bool PdmEnablePeiEvent(PdmDev_t *, PeiDev_t *, PeiEvent_t *, PDM_PEI_EVENT)
{
	return false;
}

bool PdmDisablePeiEvent(PdmDev_t *, PeiDev_t *, PeiEvent_t)
{
	return false;
}

bool PdmConnectTask(PdmDev_t *, PeiDev_t *, PeiEvent_t, PDM_PEI_TASK)
{
	return false;
}

bool PdmDisconnectTask(PdmDev_t *, PeiDev_t *, PeiEvent_t, PDM_PEI_TASK)
{
	return false;
}
