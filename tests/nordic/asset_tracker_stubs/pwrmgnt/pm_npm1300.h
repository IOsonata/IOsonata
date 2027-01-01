// Host substitute for the physical PMIC. Use the real generic configuration.
#pragma once
#include "pwrmgnt/pwrmgnt.h"
#define NPM1300_I2C_7BITS_ADDR 0x6b
class PmnPM1300 {
public:
	bool Init(const PwrMgntCfg_t &Cfg, DeviceIntrf *pIntrf);
	bool SetInputCurrentLimit(uint32_t Current);
};

