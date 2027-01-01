/**-------------------------------------------------------------------------
@file	pwm_nrfx.cpp

@brief	PWM (Pulse Width Modulation) on Nordic MCUs

@author	Hoang Nguyen Hoan
@date	May 15, 2018

@license

Copyright (c) 2018, I-SYST, all rights reserved

Permission to use, copy, modify, and distribute this software for any purpose
with or without fee is hereby granted, provided that the above copyright
notice and this permission notice appear in all copies, and none of the
names : I-SYST or its contributors may be used to endorse or
promote products derived from this software without specific prior written
permission.

For info or contributing contact : hnhoan at i-syst dot com

THIS SOFTWARE IS PROVIDED BY THE REGENTS AND CONTRIBUTORS ``AS IS'' AND ANY
EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE REGENTS OR CONTRIBUTORS BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

----------------------------------------------------------------------------*/
#include <string.h>

#include "nrf.h"
#include "nrf_peripherals.h"

#include "coredev/pwm.h"
#include "iopinctrl.h"

// PWM applications do not need to link the PEI matrix or PPI backend.
// Keep these references optional; only PEI routing functions use them.
#if defined(__GNUC__)
#pragma weak PeiBindEvent
#pragma weak PeiGetEventEndpoint
#pragma weak PeiUnbindEvent
#pragma weak PeiConnectTask
#pragma weak PeiDisconnectTask
#endif

#if defined(NRF91_SERIES) || defined(NRF53_SERIES)
#define NRF_PWM0		NRF_PWM0_S
#define NRF_PWM1		NRF_PWM1_S
#define NRF_PWM2		NRF_PWM2_S
#define NRF_PWM3		NRF_PWM3_S
#elif defined(NRF_PWM20_S)
#define NRF_PWM0		NRF_PWM20_S
#define NRF_PWM1		NRF_PWM21_S
#define NRF_PWM2		NRF_PWM22_S
#define PWM0_IRQn		PWM20_IRQn
#define PWM1_IRQn		PWM21_IRQn
#define PWM2_IRQn		PWM22_IRQn
#endif

// The nRF52810 and nRF52811 have PWM0 only
#ifdef NRF_PWM3
#define PWM_NRF5_MAX_DEV		4
#elif defined(NRF_PWM1)
#define PWM_NRF5_MAX_DEV		3
#else
#define PWM_NRF5_MAX_DEV		1
#endif
#define PWM_NRF5_MAX_CHAN		4
#define PWM_SEQSTARTED_MASK		(PWM_INTEN_SEQSTARTED0_Msk | PWM_INTEN_SEQSTARTED1_Msk)

#pragma pack(push,4)
typedef struct {
	NRF_PWM_Type *pReg;					//!< PWM device register pointer
	PwmDev_t	*pDev;						//!< PWM device handle
	uint32_t Clk;						//!< Counter clock divided by two in up/down mode
	uint32_t TopCount;					//!< Top counter value for PWM freq
	uint8_t Duty[PWM_NRF5_MAX_CHAN];	//!< Duty in percent, independent of COUNTERTOP
	uint16_t Seq0[PWM_NRF5_MAX_CHAN];
	uint16_t Seq1[PWM_NRF5_MAX_CHAN];
	volatile bool bStarted;
	uint32_t OpenMask;
	PwmChanCfg_t Channel[PWM_NRF5_MAX_CHAN];
} nRFPwmDev_t;
#pragma pack(pop)

alignas(4) static nRFPwmDev_t s_PwmnRFDev[PWM_NRF5_MAX_DEV] = {
	{NRF_PWM0, },
#ifdef NRF_PWM1
	{NRF_PWM1, },
	{NRF_PWM2, },
#endif
#ifdef NRF_PWM3
	{NRF_PWM3, },
#endif
};

static inline void PwmSequenceStart(NRF_PWM_Type *pReg, int Seq)
{
#if defined(PWM_TASKS_DMA_SEQ_START_START_Msk)
	pReg->TASKS_DMA.SEQ[Seq].START = 1;
#else
	pReg->TASKS_SEQSTART[Seq] = 1;
#endif
}

bool nRF52PWMWWaitForSTop(nRFPwmDev_t *pDev, int Timeout)
{
	while (Timeout-- > 0)
	{
		if (pDev->pReg->EVENTS_STOPPED || !pDev->bStarted)
		{
			pDev->pReg->EVENTS_STOPPED = 0;
			pDev->bStarted = false;

			return true;
		}
	}

	return false;
}

bool PWMInit(PwmDev_t *pDev, const PwmCfg_t *pCfg)
{
	nRFPwmDev_t *dev = NULL;
	IRQn_Type irqno;
	int i;

	if (pDev == NULL || pCfg == NULL)
	{
		return false;
	}

	if (pCfg->DevNo < 0 || pCfg->DevNo >= PWM_NRF5_MAX_DEV ||
		pCfg->Freq == 0U)
	{
		return false;
	}

	pDev->DevNo = pCfg->DevNo;
	pDev->Mode = pCfg->Mode;
	pDev->pEvtHandler = pCfg->pEvtHandler;
	dev = &s_PwmnRFDev[pCfg->DevNo];
	dev->pDev = pDev;
	pDev->pDevData = (void*)dev;

	// Release previous pin assignments before reinitializing this peripheral.
	dev->pReg->ENABLE = PWM_ENABLE_ENABLE_Disabled;
	for (i = 0; i < PWM_NRF5_MAX_CHAN; i++)
	{
		dev->pReg->PSEL.OUT[i] = PWM_PSEL_OUT_CONNECT_Msk;
	}
	dev->OpenMask = 0;

	// Release any playback shortcuts, loop or interrupts left from
	// a previous run before preparing fresh driver-owned sequences.
	dev->pReg->SHORTS = 0U;
	dev->pReg->LOOP = 0U;
	dev->pReg->INTENCLR = 0xFFFFFFFFU;

	// Clear all events
	dev->pReg->EVENTS_LOOPSDONE = 0;
	dev->pReg->EVENTS_PWMPERIODEND = 0;
	dev->pReg->EVENTS_SEQEND[0] = 0;
	dev->pReg->EVENTS_SEQEND[1] = 0;
	dev->pReg->EVENTS_SEQSTARTED[0] = 0;
	dev->pReg->EVENTS_SEQSTARTED[1] = 0;
	dev->pReg->EVENTS_STOPPED = 0;
	dev->bStarted = false;

	PWMSetFrequency(pDev, pCfg->Freq);

	memset(dev->Duty, 0, sizeof(dev->Duty));
	memset(dev->Seq0, 0, sizeof(dev->Seq0));
	memset(dev->Seq1, 0, sizeof(dev->Seq1));

	dev->pReg->DECODER = PWM_DECODER_LOAD_Individual << PWM_DECODER_LOAD_Pos;

	// DMA.SEQ counts bytes. SEQ.CNT on earlier parts counts 16-bit values.
#if defined(PWM_DMA_SEQ_PTR_PTR_Msk)
	dev->pReg->DMA.SEQ[0].PTR = (uint32_t)dev->Seq0;
	dev->pReg->DMA.SEQ[0].MAXCNT = sizeof(dev->Seq0);
#else
	dev->pReg->SEQ[0].PTR = (uint32_t)dev->Seq0;
	dev->pReg->SEQ[0].CNT = PWM_NRF5_MAX_CHAN;
#endif
	dev->pReg->SEQ[0].REFRESH = 0;
	dev->pReg->SEQ[0].ENDDELAY = 0;

#if defined(PWM_DMA_SEQ_PTR_PTR_Msk)
	dev->pReg->DMA.SEQ[1].PTR = (uint32_t)dev->Seq1;
	dev->pReg->DMA.SEQ[1].MAXCNT = sizeof(dev->Seq1);
#else
	dev->pReg->SEQ[1].PTR = (uint32_t)dev->Seq1;
	dev->pReg->SEQ[1].CNT = PWM_NRF5_MAX_CHAN;
#endif
	dev->pReg->SEQ[1].REFRESH = 0;
	dev->pReg->SEQ[1].ENDDELAY = 0;

	if (pCfg->bIntEn)
	{
		dev->pReg->INTEN = PWM_INTEN_PWMPERIODEND_Msk | PWM_INTEN_STOPPED_Msk;

		switch (pCfg->DevNo)
		{
			case 0:
				irqno = PWM0_IRQn;
				break;
#ifdef NRF_PWM1
			case 1:
				irqno = PWM1_IRQn;
				break;
			case 2:
				irqno = PWM2_IRQn;
				break;
#endif
#ifdef NRF_PWM3
			case 3:
				irqno = PWM3_IRQn;
				break;
#endif
		}
		NVIC_ClearPendingIRQ(irqno);
		NVIC_SetPriority(irqno, pCfg->IntPrio);
		NVIC_EnableIRQ(irqno);
	}

	PWMEnable(pDev);

	return true;
}

static void PwmUpdateCompare(nRFPwmDev_t *pDev, int Chan)
{
	uint16_t value = pDev->TopCount * pDev->Duty[Chan] / 100U;

	if (pDev->Channel[Chan].Pol == PWM_POL_HIGH)
	{
		value |= 0x8000;
	}
	pDev->Seq0[Chan] = value;
	pDev->Seq1[Chan] = value;
}

bool PWMSetFrequency(PwmDev_t *pDev, uint32_t Freq)
{
	nRFPwmDev_t *dev;
	uint32_t prescaler = PWM_PRESCALER_PRESCALER_DIV_1;
	uint32_t top;
	uint32_t remainder;
	int i;

	if (pDev == NULL || pDev->pDevData == NULL || Freq == 0U)
	{
		return false;
	}
	dev = (nRFPwmDev_t*)pDev->pDevData;

	// A center-aligned period counts up and down through the same compare.
	dev->Clk = pDev->Mode == PWM_MODE_CENTER ? 8000000U : 16000000U;
	top = dev->Clk / Freq;
	while (top > PWM_COUNTERTOP_COUNTERTOP_Msk && prescaler < PWM_PRESCALER_PRESCALER_DIV_128)
	{
		prescaler++;
		dev->Clk >>= 1;
		top >>= 1;
	}

	// COUNTERTOP ranges from 3 to 32767. Pick the closer frequency
	// of the two neighboring divisors, keeping the highest resolution.
	if (top < 3)
	{
		top = 3;
	}
	else if (top >= PWM_COUNTERTOP_COUNTERTOP_Msk)
	{
		top = PWM_COUNTERTOP_COUNTERTOP_Msk;
	}
	else
	{
		remainder = dev->Clk - top * Freq;
		if (remainder * (top + 1) > (Freq - remainder) * top)
		{
			top++;
		}
	}

	dev->TopCount = top;
	pDev->Freq = (dev->Clk + top / 2) / top;
	dev->pReg->MODE = pDev->Mode == PWM_MODE_CENTER ? PWM_MODE_UPDOWN_UpAndDown : PWM_MODE_UPDOWN_Up;
	dev->pReg->PRESCALER = prescaler;
	dev->pReg->COUNTERTOP = top;

	for (i = 0; i < PWM_NRF5_MAX_CHAN; i++)
	{
		if (dev->OpenMask & (1UL << i))
		{
			PwmUpdateCompare(dev, i);
		}
	}
	if (dev->bStarted)
	{
		PwmSequenceStart(dev->pReg, 0);
	}
	return true;
}

bool PWMEnable(PwmDev_t *pDev)
{
	if (pDev == NULL)
		return false;

	nRFPwmDev_t *dev = (nRFPwmDev_t*)pDev->pDevData;

	if (dev == NULL)
		return false;

	dev->pReg->ENABLE = PWM_ENABLE_ENABLE_Enabled;

	return true;
}

void PWMDisable(PwmDev_t *pDev)
{
	PWMStop(pDev);
}

static void PwmPinIdle(const PwmChanCfg_t &Chan)
{
	if (Chan.Pol == PWM_POL_HIGH)
		IOPinClear(Chan.Port, Chan.Pin);
	else
		IOPinSet(Chan.Port, Chan.Pin);
}

static inline uint32_t PwmPinSelect(const PwmChanCfg_t &Chan)
{
#ifdef PWM_PSEL_OUT_PORT_Msk
	return Chan.Pin | ((Chan.Port << PWM_PSEL_OUT_PORT_Pos) & PWM_PSEL_OUT_PORT_Msk);
#else
	return Chan.Pin;
#endif
}

bool PWMOpenChannel(PwmDev_t *pDev, const PwmChanCfg_t *pChanCfg, int NbChan)
{
	nRFPwmDev_t *dev;
	const PwmChanCfg_t *cfg;
	int i;

	if (!pDev || !pDev->pDevData || !pChanCfg || NbChan <= 0 || NbChan > PWM_NRF5_MAX_CHAN)
	{
		return false;
	}
	dev = (nRFPwmDev_t*)pDev->pDevData;
	for (i = 0; i < NbChan; i++)
	{
		cfg = &pChanCfg[i];
		if (cfg->Chan < 0 || cfg->Chan >= PWM_NRF5_MAX_CHAN ||
			cfg->Pin < 0 || cfg->Pin >= 32 || !nRFGpioGetReg(cfg->Port))
		{
			return false;
		}
#if defined(NRF71_SERIES)
		// PWM20 through PWM22 can drive P1, P3 and P4.
		if (!((cfg->Port == 1 && cfg->Pin < IOPIN_P1_MAXCOUNT) ||
			  (cfg->Port == 3 && cfg->Pin < IOPIN_P3_MAXCOUNT) ||
			  (cfg->Port == 4 && cfg->Pin < IOPIN_P4_MAXCOUNT)))
		{
			return false;
		}
#endif
	}
	for (i = 0; i < NbChan; i++)
	{
		cfg = &pChanCfg[i];
		if (dev->OpenMask & (1UL << cfg->Chan))
		{
			PWMCloseChannel(pDev, cfg->Chan);
		}
		dev->Channel[cfg->Chan] = *cfg;
		PwmUpdateCompare(dev, cfg->Chan);
		PwmPinIdle(*cfg);
		IOPinConfig(cfg->Port, cfg->Pin, IOPINOP_GPIO, IOPINDIR_OUTPUT,
					IOPINRES_NONE, IOPINTYPE_NORMAL);
#ifdef PWM_IDLEOUT_VAL0_Msk
		if (cfg->Pol == PWM_POL_LOW)
		{
			dev->pReg->IDLEOUT |= 1UL << cfg->Chan;
		}
		else
		{
			dev->pReg->IDLEOUT &= ~(1UL << cfg->Chan);
		}
#endif
		dev->OpenMask |= 1UL << cfg->Chan;
		dev->pReg->PSEL.OUT[cfg->Chan] = PwmPinSelect(*cfg);
	}
	return true;
}

void PWMCloseChannel(PwmDev_t *pDev, int Chan)
{
	if (!pDev || !pDev->pDevData || Chan < 0 || Chan >= PWM_NRF5_MAX_CHAN) return;
	nRFPwmDev_t *dev = (nRFPwmDev_t*)pDev->pDevData;
	dev->pReg->PSEL.OUT[Chan] = PWM_PSEL_OUT_CONNECT_Msk;
	if (dev->OpenMask & (1UL << Chan)) PwmPinIdle(dev->Channel[Chan]);
	dev->OpenMask &= ~(1UL << Chan);
}

bool PWMStart(PwmDev_t *pDev, uint32_t msDur)
{
	nRFPwmDev_t *dev;
	uint64_t periods = 0;
	uint32_t scale;
	int i;

	if (pDev == NULL || pDev->pDevData == NULL)
	{
		return false;
	}
	dev = (nRFPwmDev_t*)pDev->pDevData;

	if (msDur)
	{
		// One loop plays both sequences. Start on sequence 1 for an odd count.
		scale = dev->TopCount * 1000U;
		periods = ((uint64_t)msDur * dev->Clk + scale / 2) / scale;
		if (periods == 0)
		{
			periods = 1;
		}
		if (periods > 2U * PWM_LOOP_CNT_Msk)
		{
			return false;
		}
	}

	for (i = 0; i < PWM_NRF5_MAX_CHAN; i++)
	{
		if (dev->OpenMask & (1UL << i))
		{
			PwmPinIdle(dev->Channel[i]);
			dev->pReg->PSEL.OUT[i] = PwmPinSelect(dev->Channel[i]);
		}
	}
	dev->pReg->ENABLE = PWM_ENABLE_ENABLE_Enabled;
	dev->pReg->EVENTS_STOPPED = 0;
	dev->pReg->EVENTS_LOOPSDONE = 0;
	if (dev->pReg->INTEN & PWM_INTEN_STOPPED_Msk)
	{
		dev->pReg->EVENTS_SEQSTARTED[0] = 0;
		dev->pReg->EVENTS_SEQSTARTED[1] = 0;
		dev->pReg->INTENSET = PWM_SEQSTARTED_MASK;
	}
	dev->pReg->SHORTS = msDur ? PWM_SHORTS_LOOPSDONE_STOP_Msk : 0;
	dev->pReg->LOOP = (periods + 1) >> 1;
	dev->bStarted = true;
	PwmSequenceStart(dev->pReg, periods & 1);

	return true;
}

void PWMStop(PwmDev_t *pDev)
{
	if (!pDev || !pDev->pDevData) return;
	nRFPwmDev_t *dev = (nRFPwmDev_t*)pDev->pDevData;
	if (dev->bStarted)
	{
		dev->pReg->TASKS_STOP = 1;
		nRF52PWMWWaitForSTop(dev, 100000);
	}
	// Release the pins even if the peripheral did not report STOPPED in time.
	dev->pReg->ENABLE = PWM_ENABLE_ENABLE_Disabled;
	for (int i = 0; i < PWM_NRF5_MAX_CHAN; i++)
	{
		dev->pReg->PSEL.OUT[i] = PWM_PSEL_OUT_CONNECT_Msk;
		if (dev->OpenMask & (1UL << i)) PwmPinIdle(dev->Channel[i]);
	}
	dev->bStarted = false;
}


bool PWMSetDutyCycle(PwmDev_t *pDev, int Chan, int DutyCycle)
{
	nRFPwmDev_t *dev;

	if (pDev == NULL || pDev->pDevData == NULL || Chan < 0 || Chan >= PWM_NRF5_MAX_CHAN)
	{
		return false;
	}
	dev = (nRFPwmDev_t*)pDev->pDevData;
	dev->Duty[Chan] = DutyCycle < 0 ? 0 : DutyCycle > 100 ? 100 : DutyCycle;
	PwmUpdateCompare(dev, Chan);
	if (dev->bStarted)
	{
		PwmSequenceStart(dev->pReg, 0);
	}
	return true;
}

bool PWMPlay(PwmDev_t *pDev, int Chan, uint32_t Freq, uint32_t Dur)
{
	if (pDev == NULL)
		return false;

	if (Chan < 0 || Chan >= PWM_NRF5_MAX_CHAN)
		return false;

	nRFPwmDev_t *dev = (nRFPwmDev_t*)pDev->pDevData;

	if (dev == NULL)
		return false;

	uint32_t x = (pDev->Freq / Freq) & 0x7FFF;

	if (dev->Channel[Chan].Pol == PWM_POL_LOW)
	{
		x |= 0x8000;
	}

	//dev->pReg->COUNTERTOP = x;
	dev->Seq0[Chan] = x;
	dev->pReg->SEQ[0].REFRESH = Dur *  pDev->Freq / 1000  ;
	dev->pReg->LOOP = Dur *  pDev->Freq / 1000  ;


	dev->pReg->SHORTS = PWM_SHORTS_LOOPSDONE_STOP_Msk;

	PwmSequenceStart(dev->pReg, 0);

	return true;
}

void nRF52PWMIrqHandler(int PwmNo)
{
	nRFPwmDev_t *dev = &s_PwmnRFDev[PwmNo];
	PWM_EVT evt;

	// Each loop starts two sequences. Notify only on the first one after
	// PWMStart. Leave simultaneous period and stop events pending.
	if ((dev->pReg->INTEN & PWM_SEQSTARTED_MASK) &&
		(dev->pReg->EVENTS_SEQSTARTED[0] || dev->pReg->EVENTS_SEQSTARTED[1]))
	{
		dev->pReg->INTENCLR = PWM_SEQSTARTED_MASK;
		dev->pReg->EVENTS_SEQSTARTED[0] = 0;
		dev->pReg->EVENTS_SEQSTARTED[1] = 0;
		evt = PWM_EVT_STARTED;
	}
	else if (dev->pReg->EVENTS_PWMPERIODEND)
	{
		dev->pReg->EVENTS_PWMPERIODEND = 0;
		evt = PWM_EVT_PERIOD;
	}
	else if (dev->pReg->EVENTS_STOPPED)
	{
		dev->pReg->EVENTS_STOPPED = 0;
		dev->bStarted = false;
		evt = PWM_EVT_STOPPED;
	}
	else
	{
		return;
	}

	if (dev->pDev->pEvtHandler)
	{
		dev->pDev->pEvtHandler(dev->pDev, evt);
	}
}

extern "C" {

#if defined(NRF_PWM20_S)
void PWM20_IRQHandler()
#else
void PWM0_IRQHandler()
#endif
{
	nRF52PWMIrqHandler(0);
}

#ifdef NRF_PWM1
#if defined(NRF_PWM20_S)
void PWM21_IRQHandler()
#else
void PWM1_IRQHandler()
#endif
{
	nRF52PWMIrqHandler(1);
}

#if defined(NRF_PWM20_S)
void PWM22_IRQHandler()
#else
void PWM2_IRQHandler()
#endif
{
	nRF52PWMIrqHandler(2);
}
#endif

#ifdef NRF_PWM3
void PWM3_IRQHandler()
{
	nRF52PWMIrqHandler(3);
}
#endif

} // extern "C"


// Expose only PPI-accessible nRF52 endpoints. On other Nordic families
// these entry points return false; their own routing backend is separate.
static PeiEndpoint_t PwmPeiEventEndpoint(NRF_PWM_Type *pReg,
	PWM_PEI_EVENT Event)
{
#if defined(NRF52_SERIES)
	switch (Event)
	{
		case PWM_PEI_EVENT_SEQSTARTED0:
			return (PeiEndpoint_t)&pReg->EVENTS_SEQSTARTED[0];
		case PWM_PEI_EVENT_SEQSTARTED1:
			return (PeiEndpoint_t)&pReg->EVENTS_SEQSTARTED[1];
		case PWM_PEI_EVENT_SEQEND0:
			return (PeiEndpoint_t)&pReg->EVENTS_SEQEND[0];
		case PWM_PEI_EVENT_SEQEND1:
			return (PeiEndpoint_t)&pReg->EVENTS_SEQEND[1];
		case PWM_PEI_EVENT_LOOPSDONE:
			return (PeiEndpoint_t)&pReg->EVENTS_LOOPSDONE;
		case PWM_PEI_EVENT_PWMPERIODEND:
			return (PeiEndpoint_t)&pReg->EVENTS_PWMPERIODEND;
		case PWM_PEI_EVENT_STOPPED:
			return (PeiEndpoint_t)&pReg->EVENTS_STOPPED;
		default:
			return 0U;
	}
#else
	(void)pReg;
	(void)Event;
	return 0U;
#endif
}

static PeiEndpoint_t PwmPeiTaskEndpoint(NRF_PWM_Type *pReg,
	PWM_PEI_TASK Task)
{
#if defined(NRF52_SERIES)
	switch (Task)
	{
		case PWM_PEI_TASK_SEQSTART0:
			return (PeiEndpoint_t)&pReg->TASKS_SEQSTART[0];
		case PWM_PEI_TASK_SEQSTART1:
			return (PeiEndpoint_t)&pReg->TASKS_SEQSTART[1];
		case PWM_PEI_TASK_STOP:
			return (PeiEndpoint_t)&pReg->TASKS_STOP;
		case PWM_PEI_TASK_NEXTSTEP:
			return (PeiEndpoint_t)&pReg->TASKS_NEXTSTEP;
		default:
			return 0U;
	}
#else
	(void)pReg;
	(void)Task;
	return 0U;
#endif
}

static nRFPwmDev_t *PwmPeiOwnedDevice(PwmDev_t *pDev)
{
#if defined(NRF52_SERIES)
	nRFPwmDev_t *dev;

	if (pDev == NULL || pDev->DevNo < 0 ||
		pDev->DevNo >= PWM_NRF5_MAX_DEV ||
		pDev->pDevData != &s_PwmnRFDev[pDev->DevNo])
	{
		return NULL;
	}
	dev = &s_PwmnRFDev[pDev->DevNo];
	if (dev->pDev != pDev)
	{
		return NULL;
	}
	return dev;
#else
	(void)pDev;
	return NULL;
#endif
}

static bool PwmPeiReady(PwmDev_t *pDev)
{
#if defined(NRF52_SERIES)
	nRFPwmDev_t *dev;

	dev = PwmPeiOwnedDevice(pDev);
	if (dev == NULL || dev->OpenMask == 0U ||
		pDev->Freq == 0U || dev->TopCount == 0U ||
		dev->pReg->ENABLE != PWM_ENABLE_ENABLE_Enabled ||
		dev->pReg->SEQ[0].PTR != (uint32_t)(uintptr_t)dev->Seq0 ||
		dev->pReg->SEQ[1].PTR != (uint32_t)(uintptr_t)dev->Seq1 ||
		dev->pReg->SEQ[0].CNT != PWM_NRF5_MAX_CHAN ||
		dev->pReg->SEQ[1].CNT != PWM_NRF5_MAX_CHAN)
	{
		return false;
	}
	return true;
#else
	(void)pDev;
	return false;
#endif
}

bool PWMEnablePeiEvent(PwmDev_t *pDev, PeiDev_t *pPei,
	PeiEvent_t *pEvt, PWM_PEI_EVENT Event)
{
	nRFPwmDev_t *dev;
	PeiEndpoint_t endpoint;

	if (pPei == NULL || pEvt == NULL || PeiBindEvent == NULL ||
		!PwmPeiReady(pDev))
	{
		return false;
	}
	dev = PwmPeiOwnedDevice(pDev);
	endpoint = PwmPeiEventEndpoint(dev->pReg, Event);
	if (endpoint == 0U)
	{
		return false;
	}
	return PeiBindEvent(pPei, pEvt, endpoint);
}

bool PWMDisablePeiEvent(PwmDev_t *pDev, PeiDev_t *pPei,
	PeiEvent_t Evt)
{
	nRFPwmDev_t *dev;
	PeiEndpoint_t endpoint;
	int i;

	if (pPei == NULL || PeiGetEventEndpoint == NULL ||
		PeiUnbindEvent == NULL)
	{
		return false;
	}
	dev = PwmPeiOwnedDevice(pDev);
	if (dev == NULL)
	{
		return false;
	}
	endpoint = PeiGetEventEndpoint(pPei, Evt);
	for (i = PWM_PEI_EVENT_SEQSTARTED0;
		i <= PWM_PEI_EVENT_STOPPED; i++)
	{
		if (endpoint == PwmPeiEventEndpoint(dev->pReg,
			(PWM_PEI_EVENT)i))
		{
			return PeiUnbindEvent(pPei, Evt, endpoint);
		}
	}
	return false;
}

bool PWMConnectTask(PwmDev_t *pDev, PeiDev_t *pPei,
	PeiEvent_t Evt, PWM_PEI_TASK Task)
{
	nRFPwmDev_t *dev;
	PeiEndpoint_t endpoint;

	if (pPei == NULL || PeiConnectTask == NULL || !PwmPeiReady(pDev))
	{
		return false;
	}
	dev = PwmPeiOwnedDevice(pDev);
	if (Task == PWM_PEI_TASK_NEXTSTEP &&
		(dev->pReg->DECODER & PWM_DECODER_MODE_Msk) !=
			(PWM_DECODER_MODE_NextStep << PWM_DECODER_MODE_Pos))
	{
		// A NEXTSTEP task is meaningful only in NextStep decoder mode.
		// The ordinary PWM HAL uses RefreshCount.
		return false;
	}
	endpoint = PwmPeiTaskEndpoint(dev->pReg, Task);
	if (endpoint == 0U)
	{
		return false;
	}
	return PeiConnectTask(pPei, Evt, endpoint);
}

bool PWMDisconnectTask(PwmDev_t *pDev, PeiDev_t *pPei,
	PeiEvent_t Evt, PWM_PEI_TASK Task)
{
	nRFPwmDev_t *dev;
	PeiEndpoint_t endpoint;

	if (pPei == NULL || PeiDisconnectTask == NULL)
	{
		return false;
	}
	dev = PwmPeiOwnedDevice(pDev);
	if (dev == NULL)
	{
		return false;
	}
	endpoint = PwmPeiTaskEndpoint(dev->pReg, Task);
	if (endpoint == 0U)
	{
		return false;
	}
	return PeiDisconnectTask(pPei, Evt, endpoint);
}
