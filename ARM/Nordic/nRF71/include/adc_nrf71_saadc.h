/**-------------------------------------------------------------------------
@file	adc_nrf71_saadc.h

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
#ifndef __ADC_NRF71_SAADC_H__
#define __ADC_NRF71_SAADC_H__

#include "converters/adc_device.h"

#define SAADC_NRF71_MAX_CHAN		8
#define ADC_NRF71_GAIN_2_3			0x0203
#define ADC_NRF71_INPUT_AVSS		14
#define ADC_NRF71_INPUT_VBAT		15

class AdcnRF71;
typedef void (*AdcnRF71LimitHandler_t)(AdcnRF71 *pAdc, int Chan, bool bHigh);

/**
 * PinNo 0..13 selects AIN0..AIN13. The internal battery divider uses
 * AVSS on PinP and VBAT on PinN. Read returns volts at the ADC inputs.
 * Gain 2 selects 1/2, ADC_NRF71_GAIN_2_3 selects 2/3 and 0x100, 0x200
 * and 0x400 select unity, 2 and 4. AcqTime is in us, 0 selects 10 us.
 *
 * Single mode converts one round of all open channels in channel order.
 * Continuous mode with Rate in mHz uses the internal timer on one channel.
 * Rate 0 samples successive rounds without the timer, including scans.
 * DEV_EVT_DATA_RDY reports a complete block. Without interrupts, Read or
 * UpdateData services the completed block. A channel with no FIFO retains
 * the most recent conversion.
 */
class AdcnRF71 : public AdcDevice {
public:
	AdcnRF71();
	~AdcnRF71() override;
	AdcnRF71(const AdcnRF71 &) = delete;
	AdcnRF71 &operator=(const AdcnRF71 &) = delete;

	using AdcDevice::Read;
	using AdcDevice::Rate;
	using AdcDevice::Resolution;
	using AdcDevice::Mode;

	bool Init(const AdcCfg_t &Cfg, Timer *pTimer = nullptr,
			  DeviceIntrf *pIntrf = nullptr) override;
	bool Enable() override;
	void Disable() override;
	void Reset() override;
	void PowerOff() override;
	bool Calibrate() override;
	uint32_t Rate(uint32_t Val) override;
	uint16_t Resolution(uint16_t Val) override;
	void Mode(ADC_CONV_MODE Val) override;
	bool OpenChannel(const AdcChanCfg_t *pChanCfg, int NbChan) override;
	void CloseChannel(int Chan) override;
	bool StartConversion() override;
	void StopConversion() override;
	bool UpdateData() override;
	int Read(AdcData_t *pBuff, int Len) override;
	bool Read(int Chan, AdcData_t *pBuff) override;

	// Two word-aligned EasyDMA buffers in pMem. MemSize is in bytes.
	int BlockRounds(int NbRound, int16_t *pMem = nullptr, int MemSize = 0);
	int BlockRounds();
	bool Limit(int Chan, float LowVolt, float HighVolt);
	void LimitOff(int Chan);
	void LimitHandler(AdcnRF71LimitHandler_t Handler);
};

#endif // __ADC_NRF71_SAADC_H__
