// SPDX-License-Identifier: MIT
#include "sensors/accel_mma8652fc.h"
#include "idelay.h"

static const uint8_t s_Ctrl1 = 0x2a;
static const uint32_t s_Rate[] = {800000, 400000, 200000, 100000, 50000, 12500, 6250, 1563};

bool AccelMma8652fc::Init(const AccelSensorCfg_t &Cfg, DeviceIntrf * const pIntrf, Timer * const pTimer)
{
	uint8_t reg = 0x0d;
	uint8_t id;

	if (!pIntrf || pIntrf->Type() != DEVINTRF_TYPE_I2C || Cfg.OpMode != SENSOR_OPMODE_CONTINUOUS ||
		Cfg.bFifoEn || Cfg.Inter || Cfg.IntHandler || Cfg.FltrFreq)
	{
		return false;
	}
	if (Valid())
	{
		Disable();
	}
	Valid(false);
	Interface(pIntrf);
	DeviceAddress(Cfg.DevAddr);
	if (Device::Read(&reg, 1, &id, 1) != 1 || id != 0x4a)
	{
		return false;
	}
	DeviceID(id);
	if (!ResetDevice())
	{
		return false;
	}
	reg = s_Ctrl1;
	if (Device::Read(&reg, 1, &vCtrl, 1) != 1 || vCtrl != 0)
	{
		return false;
	}
	vpTimer = pTimer;
	vData = {};
	AccelSensor::Range(2048);
	vOpMode = Cfg.OpMode;
	Valid(true);
	if (!Scale(Cfg.Scale) || !SamplingFrequency(Cfg.Freq) || !Enable())
	{
		Valid(false);
	}
	return Valid();
}

void AccelMma8652fc::Reset()
{
	ResetDevice();
}

bool AccelMma8652fc::ResetDevice()
{
	uint8_t reg = 0x2b;
	uint8_t ctrl;
	int i;

	Valid(false);
	vCtrl = 0;
	State(SENSOR_STATE_SLEEP);
	if (!Interface() || !Write8(&reg, 1, 0x40))
	{
		return false;
	}
	for (i = 0; i < 10; i++)
	{
		msDelay(1);
		if (Device::Read(&reg, 1, &ctrl, 1) == 1 && !(ctrl & 0x40))
		{
			return true;
		}
	}
	return false;
}

bool AccelMma8652fc::SetActive(bool Active)
{
	uint8_t reg = s_Ctrl1;
	uint8_t ctrl = (vCtrl & ~1U) | Active;

	if (!Valid() || !Write8(&reg, 1, ctrl))
	{
		return false;
	}
	vCtrl = ctrl;
	State(Active ? SENSOR_STATE_SAMPLING : SENSOR_STATE_SLEEP);
	return true;
}

bool AccelMma8652fc::Enable()
{
	return SetActive(true);
}

void AccelMma8652fc::Disable()
{
	SetActive(false);
}

uint16_t AccelMma8652fc::Scale(uint16_t Value)
{
	uint8_t reg = 0x0e;
	uint8_t code = Value <= 3 ? 0 : Value <= 6 ? 1 : 2;
	bool active = vCtrl & 1U;
	bool written;

	if (!Valid() || (active && !SetActive(false)))
	{
		return 0;
	}
	written = Write8(&reg, 1, code);
	if (written)
	{
		AccelSensor::Scale(2U << code);
		vData.GFactor = float(AccelSensor::Scale()) / 2048;
	}
	if (active && !SetActive(true))
	{
		return 0;
	}
	return written ? AccelSensor::Scale() : 0;
}

uint32_t AccelMma8652fc::SamplingFrequency(uint32_t Freq)
{
	uint8_t reg = s_Ctrl1;
	uint8_t code = 0;
	bool active = vCtrl & 1U;
	uint8_t ctrl;

	while (code < 7 && Freq < (s_Rate[code] + s_Rate[code + 1] + 1) / 2)
	{
		code++;
	}
	if (!Valid() || (active && !SetActive(false)))
	{
		return 0;
	}
	ctrl = code << 3;
	if (!Write8(&reg, 1, ctrl))
	{
		if (active)
		{
			SetActive(true);
		}
		return 0;
	}
	vCtrl = ctrl;
	Sensor::SamplingFrequency(s_Rate[code]);
	return active && !SetActive(true) ? 0 : s_Rate[code];
}

bool AccelMma8652fc::Mode(SENSOR_OPMODE OpMode, uint32_t Freq)
{
	return OpMode == SENSOR_OPMODE_CONTINUOUS && SamplingFrequency(Freq) != 0;
}

bool AccelMma8652fc::UpdateData()
{
	uint8_t reg = 0;
	uint8_t status;
	uint8_t sample[6];
	int i;

	if (!Valid() || !(vCtrl & 1U) || Device::Read(&reg, 1, &status, 1) != 1 || !(status & 8U))
	{
		return false;
	}
	reg = 1;
	if (Device::Read(&reg, 1, sample, sizeof(sample)) != sizeof(sample))
	{
		return false;
	}
	for (i = 0; i < 3; i++)
	{
		vData.Val[i] = int16_t((sample[2 * i] << 8) | sample[2 * i + 1]) / 16;
	}
	vData.Timestamp = vpTimer ? vpTimer->uSecond() : 0;
	return true;
}
