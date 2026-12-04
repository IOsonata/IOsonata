// SPDX-License-Identifier: MIT
#ifndef ADC_RE01_H
#define ADC_RE01_H

#include "converters/adc_device.h"

// S14AD, software-triggered, single-ended inputs. PinP.PinNo is the AN number.
class AdcRe01 : public AdcDevice {
public:
	AdcRe01() = default;
	AdcRe01(const AdcRe01 &) = delete;
	AdcRe01 &operator=(const AdcRe01 &) = delete;
	~AdcRe01() override { PowerOff(); }
	bool Init(const AdcCfg_t &Cfg, Timer *pTimer, DeviceIntrf *pIntrf) override;
	bool OpenChannel(const AdcChanCfg_t *pCfg, int Count) override;
	void CloseChannel(int Chan) override;
	bool StartConversion() override;
	void StopConversion() override;
	bool UpdateData() override { return vFresh != 0; }
	int Read(AdcData_t *pBuff, int Len) override;
	bool Read(int Chan, AdcData_t *pBuff) override;
	bool Calibrate() override { return false; }
	bool Enable() override;
	void Disable() override;
	void Reset() override;
	void PowerOff() override;
	uint16_t Resolution(uint16_t Bits) override;
	using AdcDevice::Resolution;

private:
	enum { MaxChan = 18 };
	uint8_t vInput[MaxChan] = {}; // AN number plus one, zero when closed
	uint32_t vMask = 0;
	uint32_t vFresh = 0;
	bool vEnabled = false;
	bool vRestoreAvcc = false;
	float vReference = 0;
};
#endif
