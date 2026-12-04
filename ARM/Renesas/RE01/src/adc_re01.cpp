// SPDX-License-Identifier: MIT
#include <math.h>
#include "adc_re01.h"
#include "re01xxx.h"
#include "coredev/interrupt.h"
#include "coredev/iopincfg.h"
#include "idelay.h"

static AdcRe01 *s_pAdc;
static constexpr uint32_t s_InputMask = 0x1ff3007fU;
static constexpr uint32_t s_ModuleStop = 1UL << 16;

static void InputPin(int Input, int &Port, int &Pin)
{
	Port = Input >= 22 ? 5 : 0;
	Pin = Input >= 22 ? Input - 22 : Input < 7 ? Input : Input - 6;
}

bool AdcRe01::Init(const AdcCfg_t &Cfg, Timer *pTimer, DeviceIntrf *pIntrf)
{
	uint32_t state;

	if (pTimer || pIntrf || Cfg.Mode != ADC_CONV_MODE_SINGLE || Cfg.bInterrupt ||
		Cfg.Rate || Cfg.OvrSample < 0 || Cfg.OvrSample > 1 ||
		(Cfg.Resolution != 12 && Cfg.Resolution != 14) ||
		Cfg.NbRefVolt != 1 || !Cfg.pRefVolt || Cfg.pRefVolt->Type != ADC_REFVOLT_TYPE_SUPPLY ||
		!isfinite(Cfg.pRefVolt->Voltage) || Cfg.pRefVolt->Voltage <= 0)
	{
		return false;
	}
	state = DisableInterrupt();
	if (s_pAdc)
	{
		EnableInterrupt(state);
		return false;
	}
	s_pAdc = this;
	EnableInterrupt(state);
	vReference = Cfg.pRefVolt->Voltage;
	SetRefVoltage(Cfg.pRefVolt, 1);
	vMode = Cfg.Mode;
	vResolution = Cfg.Resolution;
	vRate = 0;
	vbInterrupt = false;
	Valid(true);
	return Enable();
}

bool AdcRe01::Enable()
{
	uint32_t state;
	uint16_t protection;

	if (s_pAdc != this || !Valid())
	{
		return false;
	}
	if (!vEnabled)
	{
		state = DisableInterrupt();
		protection = SYSTEM->PRCR & 0xfU;
		vRestoreAvcc = SYSTEM->VOCR_b.AV0CTL;
		SYSTEM->PRCR = 0xa502U | protection;
		SYSTEM->VOCR_b.AV0CTL = 0;
		SYSTEM->PRCR = 0xa500U | protection;
		MSTP->MSTPCRD &= ~s_ModuleStop;
		(void)MSTP->MSTPCRD;
		EnableInterrupt(state);
		S14AD->ADCSR = 0;
		S14AD->ADHVREFCNT = 0; // AVCC0 and AVSS0
		S14AD->ADCER = vResolution == 14 ? S14AD_ADCER_ADPRC_Msk : 0;
		S14AD->ADSSTR0 = 255;
		S14AD->ADSSTR1 = 255;
		S14AD->ADSSTR2 = 255;
		S14AD->ADSSTR3 = 255;
		S14AD->ADSSTR4 = 255;
		S14AD->ADSSTR5 = 255;
		S14AD->ADSSTR6 = 255;
		S14AD->ADSSTRL = 255;
		vEnabled = true;
	}
	return true;
}

uint16_t AdcRe01::Resolution(uint16_t Bits)
{
	if (s_pAdc == this && (Bits == 12 || Bits == 14))
	{
		vFresh = 0;
		vResolution = Bits;
		if (vEnabled)
		{
			S14AD->ADCER_b.ADPRC = Bits == 14 ? 3 : 0;
		}
	}
	return vResolution;
}

bool AdcRe01::OpenChannel(const AdcChanCfg_t *pCfg, int Count)
{
	uint32_t used = vMask;
	uint32_t logical = 0;
	int port;
	int pin;

	if (s_pAdc != this || !pCfg || Count < 1 || Count > MaxChan)
	{
		return false;
	}
	for (int i = 0; i < Count; i++)
	{
		const AdcChanCfg_t &cfg = pCfg[i];
		int input = cfg.PinP.PinNo;
		if (cfg.Chan < 0 || cfg.Chan >= MaxChan || vInput[cfg.Chan] ||
			(logical & (1UL << cfg.Chan)) || input < 0 || input > 28 ||
			!(s_InputMask & (1UL << input)) || (used & (1UL << input)) ||
			cfg.Type != ADC_CHAN_TYPE_SINGLE_ENDED || cfg.RefVoltIdx != 0 ||
			cfg.Gain != 0x100 || cfg.AcqTime || cfg.BurstMode || cfg.FifoMemSize)
		{
			return false;
		}
		used |= 1UL << input;
		logical |= 1UL << cfg.Chan;
	}
	for (int i = 0; i < Count; i++)
	{
		int input = pCfg[i].PinP.PinNo;
		InputPin(input, port, pin);
		IOPinConfig(port, pin, IOPINOP_FUNC31, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL);
		vInput[pCfg[i].Chan] = input + 1;
	}
	vMask = used;
	return true;
}

void AdcRe01::CloseChannel(int Chan)
{
	int port;
	int pin;
	int input;

	if (s_pAdc == this && Chan >= 0 && Chan < MaxChan && vInput[Chan])
	{
		input = vInput[Chan] - 1;
		InputPin(input, port, pin);
		IOPinDisable(port, pin);
		vMask &= ~(1UL << input);
		vFresh &= ~(1UL << input);
		vInput[Chan] = 0;
	}
}

bool AdcRe01::StartConversion()
{
	if (!vEnabled || !vMask || vMode != ADC_CONV_MODE_SINGLE)
	{
		return false;
	}
	vFresh = 0;
	S14AD->ADANSA0 = (uint16_t)vMask;
	S14AD->ADANSA1 = vMask >> 16;
	S14AD->ADCSR_b.ADST = 1;
	for (unsigned us = 0; us < 10000; us++)
	{
		if (!S14AD->ADCSR_b.ADST)
		{
			vFresh = vMask;
			return true;
		}
		usDelay(1);
	}
	StopConversion();
	return false;
}

void AdcRe01::StopConversion()
{
	if (vEnabled)
	{
		S14AD->ADCSR_b.ADST = 0;
		vFresh = 0;
	}
}

bool AdcRe01::Read(int Chan, AdcData_t *pBuff)
{
	int input;
	uintptr_t addr;

	if (!pBuff || Chan < 0 || Chan >= MaxChan || !vInput[Chan])
	{
		return false;
	}
	input = vInput[Chan] - 1;
	if (!(vFresh & (1UL << input)))
	{
		return false;
	}
	addr = (uintptr_t)&S14AD->ADDR0 + input * sizeof(uint16_t);
	pBuff->Data = *(volatile const uint16_t *)addr * vReference / ((1U << vResolution) - 1U);
	pBuff->Chan = Chan;
	pBuff->Timestamp = 0;
	vFresh &= ~(1UL << input);
	return true;
}

int AdcRe01::Read(AdcData_t *pBuff, int Len)
{
	int n = 0;
	for (int i = 0; pBuff && i < MaxChan && n < Len; i++)
	{
		if (Read(i, &pBuff[n]))
		{
			n++;
		}
	}
	return n;
}

void AdcRe01::Disable()
{
	uint32_t state;
	uint16_t protection;

	if (vEnabled)
	{
		StopConversion();
		state = DisableInterrupt();
		MSTP->MSTPCRD |= s_ModuleStop;
		if (vRestoreAvcc && MSTP->MSTPCRD_b.MSTPD22 && MSTP->MSTPCRD_b.MSTPD17)
		{
			protection = SYSTEM->PRCR & 0xfU;
			SYSTEM->PRCR = 0xa502U | protection;
			SYSTEM->VOCR_b.AV0CTL = 1;
			SYSTEM->PRCR = 0xa500U | protection;
		}
		EnableInterrupt(state);
		vEnabled = false;
	}
}

void AdcRe01::Reset()
{
	if (s_pAdc == this)
	{
		Disable();
		Enable();
	}
}

void AdcRe01::PowerOff()
{
	if (s_pAdc == this)
	{
		Disable();
		for (int i = 0; i < MaxChan; i++)
		{
			CloseChannel(i);
		}
		Valid(false);
		s_pAdc = nullptr;
	}
}
