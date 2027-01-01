/**-------------------------------------------------------------------------
@file	wdt_nrfx.cpp

@brief	Watchdog timer implementation on Nordic MCUs

The WDT counts down from CRV on the 32.768 kHz low frequency clock, which it
starts on its own (LFRC) when nothing else runs it. The timeout is
(CRV + 1) / 32768 s. Each enabled reload request register (RR[0] to RR[7])
is a channel: the counter reloads once every enabled one was written.

The driver leaves the optional STOP task disabled. CRV, RREN and CONFIG
are locked while the watchdog runs. A timeout handler has only a few low
frequency clock cycles before reset.

@author	Hoang Nguyen Hoan
@date	Oct. 7, 2026

@license

MIT License

Copyright (c) 2026, I-SYST inc., all rights reserved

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
#include <stdint.h>
#include <stddef.h>

#include "nrf.h"
#include "coredev/wdt.h"

// Reload request registers
#define WDT_NRFX_CHAN_MAX	8

// Smallest counter reload value
#define WDT_NRFX_CRV_MIN	0xFUL

// Low frequency clock of the counter
#define WDT_NRFX_CLK		32768ULL

// Run status bit, named differently on nRF52 and nRF91
#ifdef WDT_RUNSTATUS_RUNSTATUSWDT_Msk
#define WDT_NRFX_RUNNING	WDT_RUNSTATUS_RUNSTATUSWDT_Msk
#else
#define WDT_NRFX_RUNNING	WDT_RUNSTATUS_RUNSTATUS_Msk
#endif

typedef struct {
	NRF_WDT_Type *pReg;
	IRQn_Type IrqNo;
	WdtDev_t *pDev;
	uint8_t Rr[WDT_NRFX_CHAN_MAX];	// Reload register for each channel
} nRFWdtDev_t;

// The nRF71 application runs secure. Keep the existing single watchdog
// selection on nRF52, nRF53 (WDT0 on the application core) and nRF91.
static nRFWdtDev_t s_nRFWdtDev[] = {
#if defined(NRF_WDT30_S) && defined(NRF_WDT31_S)
	{ NRF_WDT30_S, WDT30_IRQn, },
	{ NRF_WDT31_S, WDT31_IRQn, },
#elif defined(NRF_WDT0_S)
	{ NRF_WDT0_S, WDT0_IRQn, },
#elif defined(NRF_WDT)
	{ NRF_WDT, WDT_IRQn, },
#elif defined(NRF_WDT_S)
	{ NRF_WDT_S, WDT_IRQn, },
#elif defined(NRF_WDT_NS)
	{ NRF_WDT_NS, WDT_IRQn, },
#else
#error "wdt_nrfx: no WDT instance on this MCU"
#endif
};

#define WDT_NRFX_DEV_COUNT	(sizeof(s_nRFWdtDev) / sizeof(s_nRFWdtDev[0]))

// Timeout of a CRV value in msec, rounded up
static uint32_t WdtnRFCrvToMs(uint32_t Crv)
{
	return (uint32_t)((((uint64_t)Crv + 1ULL) * 1000ULL + WDT_NRFX_CLK - 1ULL) / WDT_NRFX_CLK);
}

bool WdtInit(WdtDev_t * const pDev, const WdtCfg_t * const pCfg)
{
	nRFWdtDev_t *dev;
	NRF_WDT_Type *reg;
	uint64_t crv;
	uint32_t rren;
	int nbchan;
	int i;

	// No window on this WDT
	if (pDev == NULL || pCfg == NULL || (unsigned)pCfg->DevNo >= WDT_NRFX_DEV_COUNT ||
		pCfg->msTimeout == 0 || pCfg->msWindow != 0 ||
		pCfg->NbChan < 0 || pCfg->NbChan > WDT_NRFX_CHAN_MAX)
	{
		return false;
	}

	dev = &s_nRFWdtDev[pCfg->DevNo];
	reg = dev->pReg;
	reg->INTENCLR = WDT_INTENSET_TIMEOUT_Msk;
	NVIC_DisableIRQ(dev->IrqNo);

	pDev->DevNo = pCfg->DevNo;
	pDev->EvtHandler = pCfg->EvtHandler;
	pDev->pDevData = dev;

	if (reg->RUNSTATUS & WDT_NRFX_RUNNING)
	{
		// A watchdog started before the application may use any set of RR registers.
		rren = reg->RREN;
		crv = reg->CRV;
	}
	else
	{
		nbchan = pCfg->NbChan > 0 ? pCfg->NbChan : 1;
		rren = (1UL << nbchan) - 1;
		crv = ((uint64_t)pCfg->msTimeout * WDT_NRFX_CLK) / 1000ULL;

		// Timeout is (CRV + 1) clock cycles
		crv = crv > 0 ? crv - 1 : 0;
		if (crv < WDT_NRFX_CRV_MIN)
		{
			crv = WDT_NRFX_CRV_MIN;
		}
		if (crv > 0xFFFFFFFFULL)
		{
			crv = 0xFFFFFFFFULL;
		}

		reg->CRV = (uint32_t)crv;
		reg->RREN = rren;
		reg->CONFIG = (pCfg->bRunSleep ? (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos) : 0) |
					  (pCfg->bRunHalt ? (WDT_CONFIG_HALT_Run << WDT_CONFIG_HALT_Pos) : 0);
	}

	nbchan = 0;
	for (i = 0; i < WDT_NRFX_CHAN_MAX; i++)
	{
		if (rren & (1UL << i))
		{
			dev->Rr[nbchan] = i;
			nbchan++;
		}
	}
	pDev->NbChan = nbchan;
	pDev->msTimeout = WdtnRFCrvToMs((uint32_t)crv);
	dev->pDev = pDev;

	reg->EVENTS_TIMEOUT = 0;
	NVIC_ClearPendingIRQ(dev->IrqNo);

	if (pCfg->EvtHandler != NULL)
	{
		NVIC_SetPriority(dev->IrqNo, pCfg->IntPrio);
		reg->INTENSET = WDT_INTENSET_TIMEOUT_Msk;
		NVIC_EnableIRQ(dev->IrqNo);
	}

	return true;
}

bool WdtStart(WdtDev_t * const pDev)
{
	nRFWdtDev_t *dev;

	if (pDev == NULL || pDev->pDevData == NULL)
	{
		return false;
	}

	dev = (nRFWdtDev_t*)pDev->pDevData;
	if ((dev->pReg->RUNSTATUS & WDT_NRFX_RUNNING) == 0)
	{
		dev->pReg->TASKS_START = 1;
	}

	return true;
}

void WdtReload(WdtDev_t * const pDev, int Chan)
{
	nRFWdtDev_t *dev;

	if (pDev == NULL || pDev->pDevData == NULL || Chan < 0 || Chan >= pDev->NbChan)
	{
		return;
	}

	dev = (nRFWdtDev_t*)pDev->pDevData;
	dev->pReg->RR[dev->Rr[Chan]] = WDT_RR_RR_Reload;
}

bool WdtRunning(WdtDev_t * const pDev)
{
	int devno = 0;

	// On single watchdog parts the run state can be read before WdtInit.
	if (WDT_NRFX_DEV_COUNT > 1)
	{
		if (pDev == NULL || (unsigned)pDev->DevNo >= WDT_NRFX_DEV_COUNT)
		{
			return false;
		}
		devno = pDev->DevNo;
	}
	return (s_nRFWdtDev[devno].pReg->RUNSTATUS & WDT_NRFX_RUNNING) != 0;
}

static void WdtnRFIrqHandler(int DevNo)
{
	nRFWdtDev_t *dev = &s_nRFWdtDev[DevNo];
	WdtDev_t *wdt = dev->pDev;

	if (dev->pReg->EVENTS_TIMEOUT)
	{
		dev->pReg->EVENTS_TIMEOUT = 0;

		if (wdt != NULL && wdt->pDevData == dev && wdt->EvtHandler != NULL)
		{
			wdt->EvtHandler(wdt);
		}
	}
}

extern "C" {

#if defined(NRF_WDT30_S) && defined(NRF_WDT31_S)
void WDT31_IRQHandler(void)
{
	WdtnRFIrqHandler(1);
}

void WDT30_IRQHandler(void)
#elif defined(NRF_WDT0_S)
void WDT0_IRQHandler(void)
#else
void WDT_IRQHandler(void)
#endif
{
	WdtnRFIrqHandler(0);
}

}
