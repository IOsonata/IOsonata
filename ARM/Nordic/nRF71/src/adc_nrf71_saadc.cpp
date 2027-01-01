/**-------------------------------------------------------------------------
@file	adc_nrf71_saadc.cpp

@brief	nRF71 application core successive approximation ADC.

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
#include <string.h>

#include "nrf.h"
#include "nrf_mem.h"
#include "nrf_peripherals.h"
#include "coredev/iopincfg.h"
#include "adc_nrf71_saadc.h"

#define SAADC_TIMER_MHZ		16U
#define SAADC_WAIT			1000000U
// The longest acquisition and conversion together take 42 us at most.
#define SAADC_SAMPLE_CYCLES	(42U * 256U)
#define SAADC_LIMIT_OFF		0x7FFF8000UL

typedef struct {
	uint32_t PinP;
	uint32_t PinN;
	uint32_t Config;
	bool Burst;
	float Range;
	float Scale;
	hCFifo_t hFifo;
	AdcData_t Last;
	volatile uint32_t Sequence;
	uint32_t Consumed;
} SaadcChan_t;

typedef struct {
	AdcnRF71 *pOwner;
	SaadcChan_t Chan[SAADC_NRF71_MAX_CHAN];
	int NbChan;
	uint32_t Oversample;
	uint32_t RequestedRate;
	uint32_t Cc;
	uint32_t Round;
	uint32_t LimitMask;
	AdcnRF71LimitHandler_t LimitHandler;
	int16_t Data[2 * SAADC_NRF71_MAX_CHAN];
	int16_t *pMem;
	int MemLen;
	int Rounds;
	int Used;
	int Stride;
	int Current;
	bool Continuous;
	volatile bool Running;
} SaadcDev_t;

// AIN0..7 skip P0.05. AIN8..13 are on port 4.
static const uint8_t s_AinPin[] = { 0, 1, 2, 3, 4, 6, 7, 8, 0, 1, 2, 3, 4, 5 };
alignas(4) static SaadcDev_t s_Saadc;

static bool WaitEvent(volatile uint32_t *pEvent)
{
	uint32_t count = SAADC_WAIT;

	while (count--)
	{
		if (*pEvent)
		{
			*pEvent = 0;
			__DMB();
			return true;
		}
	}
	return false;
}

static void ClearEvents()
{
	int i;

	NRF_SAADC->EVENTS_STARTED = 0;
	NRF_SAADC->EVENTS_END = 0;
	NRF_SAADC->EVENTS_DONE = 0;
	NRF_SAADC->EVENTS_RESULTDONE = 0;
	NRF_SAADC->EVENTS_CALIBRATEDONE = 0;
	NRF_SAADC->EVENTS_STOPPED = 0;
	for (i = 0; i < SAADC_NRF71_MAX_CHAN; i++)
	{
		NRF_SAADC->EVENTS_CH[i].LIMITH = 0;
		NRF_SAADC->EVENTS_CH[i].LIMITL = 0;
	}
}

static bool StopDma()
{
	bool stopped;

	NRF_SAADC->SHORTS = 0;
	NRF_SAADC->EVENTS_STOPPED = 0;
	NRF_SAADC->TASKS_STOP = 1;
	stopped = WaitEvent(&NRF_SAADC->EVENTS_STOPPED);
	if (!stopped)
	{
		NRF_SAADC->ENABLE = 0;
	}
	NRF_SAADC->SAMPLERATE = 0;
	NRF_SAADC->RESULT.MAXCNT = 0;
	NRF_SAADC->RESULT.PTR = 0;
	ClearEvents();
	NVIC_ClearPendingIRQ(SAADC_IRQn);
	return stopped;
}

static uint32_t PinSelect(int Input)
{
	uint32_t port = Input < 8 ? 0 : 4;

	return (SAADC_CH_PSELP_CONNECT_AnalogInput << SAADC_CH_PSELP_CONNECT_Pos) |
		   (port << SAADC_CH_PSELP_PORT_Pos) | s_AinPin[Input];
}

static void ConnectPin(uint32_t Pin)
{
	if ((Pin >> SAADC_CH_PSELP_CONNECT_Pos) == SAADC_CH_PSELP_CONNECT_AnalogInput)
	{
		IOPinDisable((Pin & SAADC_CH_PSELP_PORT_Msk) >> SAADC_CH_PSELP_PORT_Pos,
					 Pin & SAADC_CH_PSELP_PIN_Msk);
	}
}

static bool ChannelConfig(const AdcChanCfg_t &Cfg, const AdcRefVolt_t &Ref,
						  SaadcChan_t &Chan)
{
	int pos = Cfg.PinP.PinNo;
	int neg = Cfg.PinN.PinNo;
	int acq = Cfg.AcqTime ? Cfg.AcqTime : 10;
	int inputs = sizeof(s_AinPin) / sizeof(s_AinPin[0]);
	uint32_t gain;
	float range;

	if (Cfg.PinP.Conn != ADC_PIN_CONN_NONE || acq < 1 || acq > 40 ||
		(Cfg.Type != ADC_CHAN_TYPE_SINGLE_ENDED && Cfg.Type != ADC_CHAN_TYPE_DIFFERENTIAL))
	{
		return false;
	}
	if (Cfg.pFifoMem || Cfg.FifoMemSize)
	{
		if (!Cfg.pFifoMem || ((uintptr_t)Cfg.pFifoMem & 3U) ||
			Cfg.FifoMemSize < (int)CFIFO_TOTAL_MEMSIZE(1, sizeof(AdcData_t)))
		{
			return false;
		}
	}

	// TACQ counts 125 ns periods and TCONV counts 250 ns periods, both minus one.
	Chan.Config = ((acq * 8U - 1U) << SAADC_CH_CONFIG_TACQ_Pos) |
				  (SAADC_CH_CONFIG_TCONV_Max << SAADC_CH_CONFIG_TCONV_Pos);
	if (Ref.Type == ADC_REFVOLT_TYPE_INTERNAL)
	{
		range = SAADC_ANALOG_REF_INTERNAL_VAL / 1000.0f;
	}
	else if (Ref.Type == ADC_REFVOLT_TYPE_EXTERNAL && Ref.Voltage > 0.0f)
	{
		Chan.Config |= SAADC_CH_CONFIG_REFSEL_External << SAADC_CH_CONFIG_REFSEL_Pos;
		range = Ref.Voltage;
	}
	else
	{
		return false;
	}

	switch (Cfg.Gain)
	{
		case 2:
			gain = SAADC_CH_CONFIG_GAIN_Gain1_2;
			range *= 2.0f;
			break;
		case ADC_NRF71_GAIN_2_3:
			gain = SAADC_CH_CONFIG_GAIN_Gain2_3;
			range *= 1.5f;
			break;
		case 1:
		case 0x100:
			gain = SAADC_CH_CONFIG_GAIN_Gain1;
			break;
		case 0x200:
			gain = SAADC_CH_CONFIG_GAIN_Gain2;
			range *= 0.5f;
			break;
		case 0x400:
			gain = SAADC_CH_CONFIG_GAIN_Gain4;
			range *= 0.25f;
			break;
		default:
			return false;
	}
	Chan.Config |= gain << SAADC_CH_CONFIG_GAIN_Pos;
	if (pos == ADC_NRF71_INPUT_AVSS)
	{
		Chan.PinP = (SAADC_CH_PSELP_CONNECT_Test << SAADC_CH_PSELP_CONNECT_Pos) |
					(SAADC_CH_PSELP_TEST_AVSS << SAADC_CH_PSELP_TEST_Pos);
	}
	else if (pos >= 0 && pos < inputs)
	{
		Chan.PinP = PinSelect(pos);
	}
	else
	{
		return false;
	}
	if (Cfg.Type == ADC_CHAN_TYPE_DIFFERENTIAL)
	{
		if (Cfg.PinN.Conn != ADC_PIN_CONN_NONE || pos == neg)
		{
			return false;
		}
		if (neg == ADC_NRF71_INPUT_VBAT && pos == ADC_NRF71_INPUT_AVSS)
		{
			Chan.PinN = (SAADC_CH_PSELN_CONNECT_Internal << SAADC_CH_PSELN_CONNECT_Pos) |
						(SAADC_CH_PSELN_INTERNAL_Internal2 << SAADC_CH_PSELN_INTERNAL_Pos);
		}
		else if (neg >= 0 && neg < inputs)
		{
			Chan.PinN = PinSelect(neg);
		}
		else
		{
			return false;
		}
		Chan.Config |= SAADC_CH_CONFIG_MODE_Diff << SAADC_CH_CONFIG_MODE_Pos;
		range *= 2.0f;
	}
	Chan.Range = range;
	Chan.Burst = Cfg.BurstMode;
	return true;
}

static void ApplyBurst()
{
	bool burst = s_Saadc.Oversample != 0;
	int i;

	// BURST is shared by all eight channels. A scan with oversampling
	// needs one burst per channel for every SAMPLE task.
	for (i = 0; i < SAADC_NRF71_MAX_CHAN && !burst; i++)
	{
		burst = s_Saadc.Chan[i].Burst;
	}
	NRF_SAADC->BURST = burst ? SAADC_BURST_BURST_Msk : 0;
}

static void ApplyChannel(int Index)
{
	SaadcChan_t *ch = &s_Saadc.Chan[Index];

	ConnectPin(ch->PinP);
	ConnectPin(ch->PinN);
	NRF_SAADC->CH[Index].PSELP = ch->PinP;
	NRF_SAADC->CH[Index].PSELN = ch->PinN;
	NRF_SAADC->CH[Index].CONFIG = ch->Config;
}

static uint32_t LimitMask(int Chan)
{
	return 3UL << (SAADC_INTEN_CH0LIMITH_Pos + 2 * Chan);
}

static int16_t LimitCode(float Voltage, float Scale)
{
	float code = Voltage / Scale;

	if (code >= 32767.0f)
	{
		return 32767;
	}
	if (code <= -32768.0f)
	{
		return -32768;
	}
	return (int16_t)(code + (code < 0.0f ? -0.5f : 0.5f));
}

static int16_t *BlockBuffer()
{
	return s_Saadc.Continuous ? s_Saadc.pMem + s_Saadc.Current * s_Saadc.Stride : s_Saadc.Data;
}

static void StartBlock()
{
	// On nRF71 RESULT.MAXCNT and RESULT.AMOUNT are byte counts.
	NRF_SAADC->RESULT.PTR = (uintptr_t)BlockBuffer();
	NRF_SAADC->RESULT.MAXCNT = s_Saadc.Used * s_Saadc.NbChan * sizeof(int16_t);
	NRF_SAADC->EVENTS_STARTED = 0;
	__DMB();
	NRF_SAADC->TASKS_START = 1;
}

static void StoreBlock(const int16_t *pData, Timer *pTimer, uint32_t Timestamp)
{
	SaadcChan_t *ch;
	AdcData_t data;
	uint8_t *slot;
	int round;
	int i;

	for (round = 0; round < s_Saadc.Used; round++)
	{
		s_Saadc.Round++;
		if (pTimer)
		{
			data.Timestamp = Timestamp;
			if (s_Saadc.Continuous && s_Saadc.Cc)
			{
				data.Timestamp -= (s_Saadc.Used - round - 1) * s_Saadc.Cc / SAADC_TIMER_MHZ;
			}
		}
		else
		{
			data.Timestamp = s_Saadc.Round;
		}
		for (i = 0; i < SAADC_NRF71_MAX_CHAN; i++)
		{
			ch = &s_Saadc.Chan[i];
			if (!ch->PinP)
			{
				continue;
			}
			data.Chan = i;
			data.Data = *pData++ * ch->Scale;
			if (ch->hFifo)
			{
				slot = CFifoResv(ch->hFifo);
				if (slot)
				{
					memcpy(slot, &data, sizeof(data));
					CFifoPut(ch->hFifo);
				}
			}
			else
			{
				ch->Last = data;
				__DMB();
				ch->Sequence = ch->Sequence + 1U;
			}
		}
	}
}

static bool EndBlock(bool Interrupt)
{
	const int16_t *full = BlockBuffer();
	Timer *timer = *s_Saadc.pOwner;
	uint32_t timestamp = timer ? (uint32_t)timer->uSecond() : 0;
	uint32_t amount = NRF_SAADC->RESULT.AMOUNT;

	NRF_SAADC->EVENTS_END = 0;
	__DMB();
	if (amount != s_Saadc.Used * s_Saadc.NbChan * sizeof(int16_t))
	{
		s_Saadc.pOwner->StopConversion();
		return false;
	}
	if (s_Saadc.Continuous)
	{
		s_Saadc.Current ^= 1;
		// The sampling timer keeps running between buffers. Task mode needs
		// a new SAMPLE once STARTED has latched the next buffer.
		if (!s_Saadc.Cc && Interrupt)
		{
			NRF_SAADC->INTENSET = SAADC_INTEN_STARTED_Msk;
		}
		StartBlock();
		if (!s_Saadc.Cc && !Interrupt)
		{
			if (!WaitEvent(&NRF_SAADC->EVENTS_STARTED))
			{
				s_Saadc.pOwner->StopConversion();
				return false;
			}
			NRF_SAADC->TASKS_SAMPLE = 1;
		}
	}
	else
	{
		s_Saadc.Running = false;
		NRF_SAADC->INTENCLR = 0xFFFFFFFFUL;
		NRF_SAADC->RESULT.MAXCNT = 0;
		NRF_SAADC->RESULT.PTR = 0;
	}
	StoreBlock(full, timer, timestamp);
	return true;
}

static void Poll(bool Wait)
{
	uint32_t count = SAADC_WAIT;

	if (!s_Saadc.Running)
	{
		return;
	}
	if (Wait && !s_Saadc.Continuous)
	{
		// One scan can include up to 256 conversions on each input. Allow
		// the full acquisition time even at the 256 MHz application clock.
		count += (SAADC_SAMPLE_CYCLES * s_Saadc.NbChan) << s_Saadc.Oversample;
		while (!NRF_SAADC->EVENTS_END && count)
		{
			count--;
		}
		if (!count)
		{
			s_Saadc.pOwner->StopConversion();
			return;
		}
	}
	if (NRF_SAADC->EVENTS_END)
	{
		EndBlock(false);
	}
}

static bool ReadChannel(int Chan, AdcData_t *pBuff)
{
	SaadcChan_t *ch = &s_Saadc.Chan[Chan];
	uint8_t *p;
	uint32_t seq;

	if (ch->hFifo)
	{
		p = CFifoGet(ch->hFifo);
		if (!p)
		{
			return false;
		}
		memcpy(pBuff, p, sizeof(*pBuff));
		return true;
	}
	do
	{
		seq = ch->Sequence;
		if (seq == ch->Consumed)
		{
			return false;
		}
		__DMB();
		*pBuff = ch->Last;
		__DMB();
	} while (seq != ch->Sequence);
	ch->Consumed = seq;
	return true;
}

extern "C" void SAADC_IRQHandler(void)
{
	AdcnRF71 *owner = s_Saadc.pOwner;
	uint32_t limits = s_Saadc.LimitMask;
	bool ready = false;
	int i;

	if (!owner || !s_Saadc.Running)
	{
		ClearEvents();
		return;
	}
	if (NRF_SAADC->EVENTS_STARTED && (NRF_SAADC->INTEN & SAADC_INTEN_STARTED_Msk))
	{
		NRF_SAADC->INTENCLR = SAADC_INTEN_STARTED_Msk;
		NRF_SAADC->EVENTS_STARTED = 0;
		NRF_SAADC->TASKS_SAMPLE = 1;
	}
	if (NRF_SAADC->EVENTS_END)
	{
		ready = EndBlock(true);
	}
	for (i = 0; limits && i < SAADC_NRF71_MAX_CHAN; i++)
	{
		if (!(limits & LimitMask(i)))
		{
			continue;
		}
		if (NRF_SAADC->EVENTS_CH[i].LIMITH)
		{
			NRF_SAADC->EVENTS_CH[i].LIMITH = 0;
			if (s_Saadc.LimitHandler)
			{
				s_Saadc.LimitHandler(owner, i, true);
			}
		}
		if (NRF_SAADC->EVENTS_CH[i].LIMITL)
		{
			NRF_SAADC->EVENTS_CH[i].LIMITL = 0;
			if (s_Saadc.LimitHandler)
			{
				s_Saadc.LimitHandler(owner, i, false);
			}
		}
	}
	(void)NRF_SAADC->EVENTS_END;
	if (ready && s_Saadc.pOwner == owner)
	{
		owner->EvtHandler(DEV_EVT_DATA_RDY);
	}
}

AdcnRF71::AdcnRF71()
{
	vMode = ADC_CONV_MODE_SINGLE;
	vResolution = 0;
	vRate = 0;
	vbInterrupt = false;
	vIntPrio = 0;
	SetEvtHandler(nullptr);
	SetRefVoltage(nullptr, 0);
}

AdcnRF71::~AdcnRF71()
{
	PowerOff();
}

bool AdcnRF71::Init(const AdcCfg_t &Cfg, Timer *pTimer, DeviceIntrf *pIntrf)
{
	int i;

	if ((s_Saadc.pOwner && s_Saadc.pOwner != this) || pIntrf ||
		!Cfg.pRefVolt || Cfg.NbRefVolt <= 0 || Cfg.Rate < 0 ||
		(Cfg.Mode != ADC_CONV_MODE_SINGLE && Cfg.Mode != ADC_CONV_MODE_CONTINUOUS) ||
		Cfg.Resolution < 8 || Cfg.Resolution > 14 || (Cfg.Resolution & 1) ||
		Cfg.OvrSample < 0 || Cfg.OvrSample > 256 || (Cfg.OvrSample & (Cfg.OvrSample - 1)) ||
		(Cfg.bInterrupt && (unsigned)Cfg.IntPrio >= (1U << __NVIC_PRIO_BITS)))
	{
		return false;
	}

	PowerOff();
	s_Saadc.pOwner = this;
	s_Saadc.pMem = s_Saadc.Data;
	s_Saadc.MemLen = sizeof(s_Saadc.Data) / sizeof(int16_t);
	s_Saadc.Rounds = 1;
	for (i = Cfg.OvrSample; i > 1; i >>= 1)
	{
		s_Saadc.Oversample++;
	}
	vpTimer = pTimer;
	vMode = Cfg.Mode;
	vbInterrupt = Cfg.bInterrupt;
	vIntPrio = Cfg.IntPrio;
	InterruptEnabled(Cfg.bInterrupt);
	SetRefVoltage(Cfg.pRefVolt, Cfg.NbRefVolt);
	SetEvtHandler(Cfg.EvtHandler);
	DeviceAddress(Cfg.DevAddr);
	NRF_SAADC->ENABLE = 0;
	NRF_SAADC->INTENCLR = 0xFFFFFFFFUL;
	NRF_SAADC->SHORTS = 0;
	NRF_SAADC->SAMPLERATE = 0;
	NRF_SAADC->NOISESHAPE = SAADC_NOISESHAPE_ResetValue;
	for (i = 0; i < SAADC_NRF71_MAX_CHAN; i++)
	{
		NRF_SAADC->CH[i].LIMIT = SAADC_LIMIT_OFF;
	}
	Resolution(Cfg.Resolution);
	Rate(Cfg.Rate);
	if (!Enable() || !Calibrate())
	{
		PowerOff();
		return false;
	}
	return true;
}

bool AdcnRF71::Enable()
{
	int i;

	if (s_Saadc.pOwner != this)
	{
		return false;
	}
	if (NRF_SAADC->ENABLE)
	{
		return Valid();
	}
	ClearEvents();
	for (i = 0; i < SAADC_NRF71_MAX_CHAN; i++)
	{
		ApplyChannel(i);
	}
	NRF_SAADC->RESULT.PTR = 0;
	NRF_SAADC->RESULT.MAXCNT = 0;
	NRF_SAADC->OVERSAMPLE = s_Saadc.Oversample;
	ApplyBurst();
	NRF_SAADC->ENABLE = SAADC_ENABLE_ENABLE_Enabled;
	NVIC_ClearPendingIRQ(SAADC_IRQn);
	if (vbInterrupt)
	{
		NVIC_SetPriority(SAADC_IRQn, vIntPrio);
		NVIC_EnableIRQ(SAADC_IRQn);
	}
	Valid(true);
	return true;
}

void AdcnRF71::Disable()
{
	int i;

	if (s_Saadc.pOwner != this)
	{
		return;
	}
	StopConversion();
	if (vbInterrupt)
	{
		NVIC_DisableIRQ(SAADC_IRQn);
		NVIC_ClearPendingIRQ(SAADC_IRQn);
	}
	NRF_SAADC->ENABLE = 0;
	for (i = 0; i < SAADC_NRF71_MAX_CHAN; i++)
	{
		NRF_SAADC->CH[i].PSELP = 0;
		NRF_SAADC->CH[i].PSELN = 0;
	}
}

void AdcnRF71::PowerOff()
{
	if (s_Saadc.pOwner == this)
	{
		Disable();
		memset(&s_Saadc, 0, sizeof(s_Saadc));
		Valid(false);
		InterruptEnabled(false);
		SetEvtHandler(nullptr);
		vpTimer = nullptr;
	}
}

void AdcnRF71::Reset()
{
	if (s_Saadc.pOwner == this)
	{
		Disable();
		Enable();
	}
}

bool AdcnRF71::Calibrate()
{
	bool done;

	if (s_Saadc.pOwner != this || !NRF_SAADC->ENABLE || s_Saadc.Running)
	{
		return false;
	}
	NRF_SAADC->INTENCLR = 0xFFFFFFFFUL;
	NRF_SAADC->EVENTS_CALIBRATEDONE = 0;
	NRF_SAADC->TASKS_CALIBRATEOFFSET = 1;
	done = WaitEvent(&NRF_SAADC->EVENTS_CALIBRATEDONE);
	if (done)
	{
		// Latch a scratch buffer before STOP to drain calibration samples.
		NRF_SAADC->RESULT.PTR = (uintptr_t)s_Saadc.Data;
		NRF_SAADC->RESULT.MAXCNT = 2 * sizeof(int16_t);
		NRF_SAADC->EVENTS_STARTED = 0;
		NRF_SAADC->TASKS_START = 1;
		done = WaitEvent(&NRF_SAADC->EVENTS_STARTED);
	}
	done = StopDma() && done;
	NRF_SAADC->ENABLE = 0;
	if (done)
	{
		NRF_SAADC->ENABLE = SAADC_ENABLE_ENABLE_Enabled;
	}
	Valid(done);
	return done;
}

uint16_t AdcnRF71::Resolution(uint16_t Val)
{
	int i;

	if (s_Saadc.pOwner != this || s_Saadc.Running || s_Saadc.LimitMask)
	{
		return vResolution;
	}
	vResolution = Val < 10 ? 8 : Val < 12 ? 10 : Val < 14 ? 12 : 14;
	NRF_SAADC->RESOLUTION = ((vResolution - 8U) / 2U) << SAADC_RESOLUTION_VAL_Pos;
	for (i = 0; i < SAADC_NRF71_MAX_CHAN; i++)
	{
		s_Saadc.Chan[i].Scale = s_Saadc.Chan[i].Range / (1UL << vResolution);
	}
	return vResolution;
}

uint32_t AdcnRF71::Rate(uint32_t Val)
{
	const uint64_t clock = SAADC_TIMER_MHZ * 1000000000ULL;
	uint32_t minimum = SAADC_SAMPLERATE_CC_Min;
	uint32_t config;
	uint64_t cc;
	int i;

	if (s_Saadc.pOwner != this || s_Saadc.Running)
	{
		return vRate;
	}
	s_Saadc.RequestedRate = Val;
	s_Saadc.Cc = 0;
	vRate = 0;
	if (!Val || s_Saadc.NbChan > 1)
	{
		return 0;
	}
	for (i = 0; i < SAADC_NRF71_MAX_CHAN; i++)
	{
		if (s_Saadc.Chan[i].PinP)
		{
			// One 16 MHz tick is 62.5 ns. Include all conversions in a burst.
			config = s_Saadc.Chan[i].Config;
			minimum = 2 * (1 + ((config & SAADC_CH_CONFIG_TACQ_Msk) >> SAADC_CH_CONFIG_TACQ_Pos));
			minimum += 4 * (1 + ((config & SAADC_CH_CONFIG_TCONV_Msk) >> SAADC_CH_CONFIG_TCONV_Pos));
			minimum <<= s_Saadc.Oversample;
			break;
		}
	}
	if (minimum > SAADC_SAMPLERATE_CC_Max)
	{
		return 0;
	}
	cc = (clock + Val / 2U) / Val;
	if (cc < minimum)
	{
		cc = minimum;
	}
	if (cc > SAADC_SAMPLERATE_CC_Max)
	{
		cc = SAADC_SAMPLERATE_CC_Max;
	}
	s_Saadc.Cc = (uint32_t)cc;
	vRate = (uint32_t)((clock + cc / 2U) / cc);
	return vRate;
}

void AdcnRF71::Mode(ADC_CONV_MODE Val)
{
	if (s_Saadc.pOwner == this && !s_Saadc.Running &&
		(Val == ADC_CONV_MODE_SINGLE || Val == ADC_CONV_MODE_CONTINUOUS))
	{
		vMode = Val;
	}
}

bool AdcnRF71::OpenChannel(const AdcChanCfg_t *pChanCfg, int NbChan)
{
	SaadcChan_t pending[SAADC_NRF71_MAX_CHAN] = {};
	const AdcChanCfg_t *cfg;
	SaadcChan_t *ch;
	uint32_t mask = 0;
	int i;

	if (s_Saadc.pOwner != this || !NRF_SAADC->ENABLE || s_Saadc.Running ||
		!pChanCfg || NbChan <= 0 || NbChan > SAADC_NRF71_MAX_CHAN)
	{
		return false;
	}
	// Validate the entire list before touching any pin, FIFO or register.
	for (i = 0; i < NbChan; i++)
	{
		cfg = &pChanCfg[i];
		if ((unsigned)cfg->Chan >= SAADC_NRF71_MAX_CHAN ||
			(mask & (1UL << cfg->Chan)) || (unsigned)cfg->RefVoltIdx >= (unsigned)vNbRefVolt ||
			!ChannelConfig(*cfg, vpRefVolt[cfg->RefVoltIdx], pending[i]))
		{
			return false;
		}
		mask |= 1UL << cfg->Chan;
	}

	NRF_SAADC->ENABLE = 0;
	for (i = 0; i < NbChan; i++)
	{
		cfg = &pChanCfg[i];
		ch = &s_Saadc.Chan[cfg->Chan];
		if (!ch->PinP)
		{
			s_Saadc.NbChan++;
		}
		LimitOff(cfg->Chan);
		*ch = pending[i];
		ch->Scale = ch->Range / (1UL << vResolution);
		if (cfg->pFifoMem)
		{
			ch->hFifo = CFifoInit(cfg->pFifoMem, cfg->FifoMemSize, sizeof(AdcData_t), false);
		}
		ApplyChannel(cfg->Chan);
	}
	ApplyBurst();
	Rate(s_Saadc.RequestedRate);
	NRF_SAADC->ENABLE = SAADC_ENABLE_ENABLE_Enabled;
	return true;
}

void AdcnRF71::CloseChannel(int Chan)
{
	uint32_t enabled;

	if (s_Saadc.pOwner != this || (unsigned)Chan >= SAADC_NRF71_MAX_CHAN ||
		s_Saadc.Running || !s_Saadc.Chan[Chan].PinP)
	{
		return;
	}
	enabled = NRF_SAADC->ENABLE;
	NRF_SAADC->ENABLE = 0;
	LimitOff(Chan);
	s_Saadc.Chan[Chan] = {};
	s_Saadc.NbChan--;
	ApplyChannel(Chan);
	ApplyBurst();
	Rate(s_Saadc.RequestedRate);
	NRF_SAADC->ENABLE = enabled;
}

int AdcnRF71::BlockRounds(int NbRound, int16_t *pMem, int MemSize)
{
	uintptr_t addr = (uintptr_t)pMem;
	uintptr_t end = NRF_MEMORY_RAM3_BASE + NRF_MEMORY_RAM3_SIZE;

	if (s_Saadc.pOwner != this || NbRound < 1)
	{
		return 0;
	}
	if (s_Saadc.Running)
	{
		return s_Saadc.Used;
	}
	if (pMem)
	{
		if ((addr & 3U) || addr < NRF_MEMORY_RAM0_BASE || addr >= end ||
			MemSize < 8 || (size_t)MemSize > end - addr)
		{
			return 0;
		}
		s_Saadc.pMem = pMem;
		s_Saadc.MemLen = MemSize / sizeof(int16_t);
	}
	else
	{
		s_Saadc.pMem = s_Saadc.Data;
		s_Saadc.MemLen = sizeof(s_Saadc.Data) / sizeof(int16_t);
	}
	s_Saadc.Rounds = NbRound;
	return NbRound;
}

int AdcnRF71::BlockRounds()
{
	if (s_Saadc.pOwner != this)
	{
		return 0;
	}
	return s_Saadc.Running ? s_Saadc.Used : s_Saadc.Rounds;
}

bool AdcnRF71::StartConversion()
{
	int capacity;
	int i;

	if (s_Saadc.pOwner != this || !NRF_SAADC->ENABLE || !s_Saadc.NbChan)
	{
		return false;
	}
	if (s_Saadc.Running)
	{
		return s_Saadc.Continuous;
	}
	s_Saadc.Continuous = vMode == ADC_CONV_MODE_CONTINUOUS;
	s_Saadc.Current = 0;
	s_Saadc.Used = 1;
	s_Saadc.Stride = 0;
	if (s_Saadc.Continuous)
	{
		if (s_Saadc.RequestedRate && !s_Saadc.Cc)
		{
			return false;
		}
		// Each half starts on a word boundary, even for odd scan lengths.
		capacity = (s_Saadc.MemLen / 2) & ~1;
		if (capacity > (int)(SAADC_RESULT_MAXCNT_MAXCNT_Msk / sizeof(int16_t)))
		{
			capacity = SAADC_RESULT_MAXCNT_MAXCNT_Msk / sizeof(int16_t);
		}
		capacity /= s_Saadc.NbChan;
		if (!capacity)
		{
			return false;
		}
		s_Saadc.Used = s_Saadc.Rounds < capacity ? s_Saadc.Rounds : capacity;
		s_Saadc.Stride = (s_Saadc.Used * s_Saadc.NbChan + 1) & ~1;
	}
	for (i = 0; i < SAADC_NRF71_MAX_CHAN; i++)
	{
		s_Saadc.Chan[i].Consumed = s_Saadc.Chan[i].Sequence;
	}
	ClearEvents();
	NRF_SAADC->SHORTS = 0;
	NRF_SAADC->SAMPLERATE = 0;
	if (s_Saadc.Continuous && s_Saadc.Cc)
	{
		NRF_SAADC->SAMPLERATE = (SAADC_SAMPLERATE_MODE_Timers << SAADC_SAMPLERATE_MODE_Pos) |
								(s_Saadc.Cc << SAADC_SAMPLERATE_CC_Pos);
	}
	else if (s_Saadc.Used > 1)
	{
		NRF_SAADC->SHORTS = SAADC_SHORTS_DONE_SAMPLE_Msk;
	}
	s_Saadc.Running = true;
	StartBlock();
	if (!WaitEvent(&NRF_SAADC->EVENTS_STARTED))
	{
		StopConversion();
		return false;
	}
	if (vbInterrupt)
	{
		NRF_SAADC->INTENSET = SAADC_INTEN_END_Msk | s_Saadc.LimitMask;
	}
	NRF_SAADC->TASKS_SAMPLE = 1;
	return true;
}

void AdcnRF71::StopConversion()
{
	if (s_Saadc.pOwner != this)
	{
		return;
	}
	NRF_SAADC->INTENCLR = 0xFFFFFFFFUL;
	if (s_Saadc.Running)
	{
		s_Saadc.Running = false;
		if (!StopDma())
		{
			Valid(false);
		}
	}
}

bool AdcnRF71::UpdateData()
{
	SaadcChan_t *ch;
	int i;

	if (s_Saadc.pOwner != this || !NRF_SAADC->ENABLE)
	{
		return false;
	}
	if (!vbInterrupt)
	{
		Poll(false);
	}
	for (i = 0; i < SAADC_NRF71_MAX_CHAN; i++)
	{
		ch = &s_Saadc.Chan[i];
		if (ch->hFifo ? CFifoUsed(ch->hFifo) > 0 : ch->Sequence != ch->Consumed)
		{
			return true;
		}
	}
	return false;
}

int AdcnRF71::Read(AdcData_t *pBuff, int Len)
{
	int count = 0;
	int i;

	if (s_Saadc.pOwner != this || !NRF_SAADC->ENABLE || !pBuff || Len <= 0)
	{
		return 0;
	}
	if (!vbInterrupt)
	{
		Poll(true);
	}
	for (i = 0; i < SAADC_NRF71_MAX_CHAN && count < Len; i++)
	{
		if (s_Saadc.Chan[i].PinP && ReadChannel(i, pBuff + count))
		{
			count++;
		}
	}
	return count;
}

bool AdcnRF71::Read(int Chan, AdcData_t *pBuff)
{
	if (s_Saadc.pOwner != this || !NRF_SAADC->ENABLE || !pBuff ||
		(unsigned)Chan >= SAADC_NRF71_MAX_CHAN || !s_Saadc.Chan[Chan].PinP)
	{
		return false;
	}
	if (!vbInterrupt)
	{
		Poll(true);
	}
	return ReadChannel(Chan, pBuff);
}

bool AdcnRF71::Limit(int Chan, float LowVolt, float HighVolt)
{
	uint32_t mask;
	uint16_t low;
	uint16_t high;

	if (s_Saadc.pOwner != this || !vbInterrupt || (unsigned)Chan >= SAADC_NRF71_MAX_CHAN ||
		!s_Saadc.Chan[Chan].PinP || !(LowVolt <= HighVolt))
	{
		return false;
	}
	mask = LimitMask(Chan);
	low = LimitCode(LowVolt, s_Saadc.Chan[Chan].Scale);
	high = LimitCode(HighVolt, s_Saadc.Chan[Chan].Scale);
	NRF_SAADC->INTENCLR = mask;
	NRF_SAADC->CH[Chan].LIMIT = ((uint32_t)high << SAADC_CH_LIMIT_HIGH_Pos) | low;
	NRF_SAADC->EVENTS_CH[Chan].LIMITH = 0;
	NRF_SAADC->EVENTS_CH[Chan].LIMITL = 0;
	s_Saadc.LimitMask |= mask;
	if (s_Saadc.Running)
	{
		NRF_SAADC->INTENSET = mask;
	}
	return true;
}

void AdcnRF71::LimitOff(int Chan)
{
	uint32_t mask;

	if (s_Saadc.pOwner != this || (unsigned)Chan >= SAADC_NRF71_MAX_CHAN)
	{
		return;
	}
	mask = LimitMask(Chan);
	NRF_SAADC->INTENCLR = mask;
	s_Saadc.LimitMask &= ~mask;
	NRF_SAADC->CH[Chan].LIMIT = SAADC_LIMIT_OFF;
	NRF_SAADC->EVENTS_CH[Chan].LIMITH = 0;
	NRF_SAADC->EVENTS_CH[Chan].LIMITL = 0;
}

void AdcnRF71::LimitHandler(AdcnRF71LimitHandler_t Handler)
{
	if (s_Saadc.pOwner == this)
	{
		s_Saadc.LimitHandler = Handler;
	}
}
