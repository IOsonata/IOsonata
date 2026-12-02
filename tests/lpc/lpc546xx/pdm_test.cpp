// SPDX-License-Identifier: MIT
#include <cassert>
#include <cstdio>
#include "clock_lpc546xx.h"

static DMIC_Type s_Dmic = {};
static SYSCON_Type s_Syscon = {};
#undef DMIC0
#define DMIC0 (&s_Dmic)
#undef SYSCON
#define SYSCON (&s_Syscon)
#include "../../../ARM/NXP/LPC546xx/src/pdm_lpc546xx.cpp"

static bool s_Irq;
static int s_ClockUsers;
static unsigned s_Blocks;
static unsigned s_Overruns;

void NVIC_ClearPendingIRQ(IRQn_Type) {}
void NVIC_SetPriority(IRQn_Type, uint32_t) {}
void NVIC_EnableIRQ(IRQn_Type) { s_Irq = true; }
void NVIC_DisableIRQ(IRQn_Type) { s_Irq = false; }
void IOPinConfig(int, int, int, IOPINDIR, IOPINRES, IOPINTYPE) {}
void IOPinDisable(int, int) {}
bool SystemHighFreqClockEnable()
{
	s_ClockUsers++;
	return true;
}
void SystemHighFreqClockDisable()
{
	assert(s_ClockUsers == 1);
	s_ClockUsers--;
}
uint32_t SystemPeriphClockGet(int Idx) { return Idx == LPC546XX_PCLK_FRO12M ? 12000000 : 0; }

static void Event(PdmDev_t *, DEVINTRF_EVT Evt)
{
	if (Evt == DEVINTRF_EVT_RX_DATA)
	{
		s_Blocks++;
	}
	if (Evt == DEVINTRF_EVT_RX_FIFO_FULL)
	{
		s_Overruns++;
	}
}

static void Watermark(uint16_t Value)
{
	s_Dmic.CHANNEL[1].FIFO_STATUS = DMIC_CHANNEL_FIFO_STATUS_INT_MASK;
	s_Dmic.CHANNEL[1].FIFO_DATA = Value;
	DMIC0_IRQHandler();
}

int main()
{
	const IOPinCfg_t pins[] = {
		{1, 2, IOPINOP_FUNC5, IOPINDIR_OUTPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL},
		{1, 3, IOPINOP_FUNC5, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL},
	};
	alignas(4) uint8_t buf[CFIFO_TOTAL_MEMSIZE(2, 32)];
	PdmDev_t dev = {};
	PdmDev_t other = {};
	PdmCfg_t cfg = {};
	uint16_t *data;

	cfg.pPins = pins;
	cfg.NbPins = 2;
	cfg.Freq = 800000;
	cfg.pFifoMem = buf;
	cfg.FifoMemSize = sizeof(buf);
	cfg.FifoBlkSize = 32;
	cfg.OpMode = PDM_OPMODE_STEREO;
	assert(!PdmInit(&dev, &cfg));
	cfg.OpMode = PDM_OPMODE_MONO_LEFT;
	cfg.SmplMode = PDM_SMPLMODE_RISING;
	cfg.bIntEn = true;
	cfg.EvtHandler = Event;
	assert(PdmInit(&dev, &cfg) && !PdmInit(&other, &cfg));
	assert(PdmStart(&dev) && s_Irq && s_Syscon.DMICCLKDIV == 14);
	assert(s_Dmic.CHANEN == 2 && s_Dmic.CHANNEL[1].PHY_CTRL == 0);
	assert(s_Dmic.CHANNEL[1].OSR == 25 && s_Dmic.USE2FS == 1);
	Watermark(0x8000);
	assert(!PdmGetSamples(&dev));
	Watermark(0x7fff);
	data = PdmGetSamples(&dev);
	assert(data && s_Blocks == 1 && data[0] == 0x8000 && data[15] == 0x7fff);
	Watermark(1);
	Watermark(2);
	Watermark(3);
	assert(s_Overruns == 1 && !s_Irq && data[0] == 0x8000);
	assert(PdmStart(&dev) && s_Irq);
	PdmDisable(&dev);
	assert(!PdmStart(&dev) && !s_Irq && s_Syscon.DMICCLKSEL == 7);
	assert(PdmEnable(&dev));
	PdmSetMode(&dev, PDM_OPMODE_MONO_RIGHT);
	assert(PdmStart(&dev) && s_Dmic.CHANNEL[1].PHY_CTRL == 1);
	PdmPowerOff(&dev);
	cfg.bIntEn = false;
	assert(PdmInit(&other, &cfg) && PdmStart(&other) && !s_Irq);
	s_Dmic.CHANNEL[1].FIFO_STATUS = DMIC_CHANNEL_FIFO_STATUS_OVERRUN_MASK;
	assert(!PdmGetSamples(&other) && s_Overruns == 2);
	PdmPowerOff(&other);
	assert(s_ClockUsers == 0);
	puts("LPC54628 PDM clock, sample blocks and overrun tests passed");
}
