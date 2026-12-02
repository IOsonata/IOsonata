// SPDX-License-Identifier: MIT
#ifndef __ACCEL_MMA8652FC_H__
#define __ACCEL_MMA8652FC_H__

#include "sensors/accel_sensor.h"

// Continuous, polled XYZ measurements over I2C.
class AccelMma8652fc : public AccelSensor {
public:
	bool Init(const AccelSensorCfg_t &Cfg, DeviceIntrf * const pIntrf, Timer * const pTimer) override;
	bool Enable() override;
	void Disable() override;
	void PowerOff() override { Disable(); }
	void Reset() override;
	bool StartSampling() override { return Enable(); }
	bool UpdateData() override;
	using AccelSensor::Scale;
	uint16_t Scale(uint16_t Value) override;
	using Sensor::SamplingFrequency;
	uint32_t SamplingFrequency(uint32_t Freq) override;
	using Sensor::Mode;
	bool Mode(SENSOR_OPMODE OpMode, uint32_t Freq) override;

private:
	bool ResetDevice();
	bool SetActive(bool Active);
	uint8_t vCtrl = 0;
};

#endif
