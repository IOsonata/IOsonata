/**-------------------------------------------------------------------------
@file	ag_lsm6dsv.cpp

@brief	ST LSM6DSV family accel gyro implementation

This file implements only accel & gyro part of the LSM6DSV. AHRS features are
implemented in ahrs implementation file.

The accelerometer and the gyroscope run in high performance mode. Enable
writes the output data rate, which powers each of them on, Disable writes 0,
which powers it down. The temperature is measured while either one runs.

The LSM6DSV80X and the LSM6DSV320X have a second accelerometer channel for the
full scales above 16 g. Scale selects the channel, only one runs at a time.

@author	Hoang Nguyen Hoan
@date	Mar. 19, 2025

@license

MIT License

Copyright (c) 2025, I-SYST inc., all rights reserved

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

#include "idelay.h"
#include "sensors/ag_lsm6dsv.h"

// Reads of SW_RESET, 1 ms apart, that wait for the software reset to end
#define LSM6DSV_RESET_POLL_MAX			5

// Time in us both accelerometer channels run when one takes over from the other
#define LSM6DSV_CHANNEL_SWITCH_US		300

// Rate codes: each rate is twice the one before. High performance mode starts at
// 7.5 Hz, the high-g channel at 480 Hz.
#define LSM6DSV_ODR_CODE_MIN			2
#define LSM6DSV_ODR_FREQ_MIN			7500
#define LSM6DSV_ODR_COUNT				11
#define LSM6DSV_HIGHG_ODR_CODE_MIN		3
#define LSM6DSV_HIGHG_ODR_FREQ_MIN		480000
#define LSM6DSV_HIGHG_ODR_COUNT			5

#define LSM6DSV_ODR_POWER_DOWN			0

#define LSM6DSV_GYRO_SCALE_MIN			125
#define LSM6DSV_GYRO_CODE_2000			4

// By LSM6DSV_MODEL
static const Lsm6dsvModelData_t s_Lsm6dsvModel[] = {
	{ LSM6DSV_WHO_AM_I_VALUE, 2, 0, LSM6DSV_CTRL6_FS_G_4000DPS, 0, {} },
	{ LSM6DSV_WHO_AM_I_VALUE, 4, 0, LSM6DSV_CTRL6_FS_G_4000DPS, 0, {} },
	// 80 g is 3.904 mg per LSB, 320 g is 10.417 mg per LSB
	{ LSM6DSV_WHO_AM_I_VALUE_HG, 2, 1, LSM6DSV_CTRL6_FS_G_4000DPS_HG, 3,
	  { { 32, 1, 1 }, { 64, 1, 1 }, { 80, 8, 5 } } },
	{ LSM6DSV_WHO_AM_I_VALUE_HG, 2, 1, LSM6DSV_CTRL6_FS_G_4000DPS_HG, 5,
	  { { 32, 1, 1 }, { 64, 1, 1 }, { 128, 1, 1 }, { 256, 1, 1 }, { 320, 16, 15 } } },
};

// LPF2 cutoff, data rate divided by, by HP_LPF2_XL_BW code
static const uint16_t s_Lsm6dsvLpf2Div[] = { 4, 10, 20, 45, 100, 200, 400, 800 };

static const int s_Lsm6dsvLpf2Count = sizeof(s_Lsm6dsvLpf2Div) / sizeof(s_Lsm6dsvLpf2Div[0]);

// Closest of Count rates that double from Min, the higher one when halfway.
// Returns its index and updates Freq to the actual rate.
static uint8_t Lsm6dsvRate(uint32_t &Freq, uint32_t Min, int Count)
{
	uint32_t f = Min;
	int i = 0;

	// 1.5 f is halfway to the next rate
	while (i < Count - 1 && Freq >= f + f / 2)
	{
		f <<= 1;
		i++;
	}

	Freq = f;

	return (uint8_t)i;
}

AccelLsm6dsv::AccelLsm6dsv()
{
	vbHighG = false;
	vHighGCode = 0;
	vOdr = LSM6DSV_ODR_POWER_DOWN;
	vReqFreq = 0;
	vReqFilter = 0;
}

bool AccelLsm6dsv::Init(const AccelSensorCfg_t &Cfg, DeviceIntrf * const pIntrf, Timer * const pTimer)
{
	if (Init(Cfg.DevAddr, pIntrf, Cfg.Inter, Cfg.IntPol, pTimer) == false)
	{
		return false;
	}

	Range(LSM6DSV_ACCEL_ADC_RANGE);
	SamplingFrequency(Cfg.Freq);
	Scale(Cfg.Scale);
	FilterFreq(Cfg.FltrFreq);

	return true;
}

// Write the rate of a channel, LSM6DSV_ODR_POWER_DOWN stops it
bool AccelLsm6dsv::ChannelRun(bool bHighG, uint8_t Odr)
{
	uint8_t regaddr;
	uint8_t d;

	if (bHighG)
	{
		regaddr = LSM6DSV_CTRL1_XL_HG_REG;
		d = Read8(&regaddr, 1) & ~(LSM6DSV_CTRL1_XL_HG_ODR_MASK | LSM6DSV_CTRL1_XL_HG_REGOUT_EN);

		if (Odr != LSM6DSV_ODR_POWER_DOWN)
		{
			d |= LSM6DSV_CTRL1_XL_HG_REGOUT_EN | (Odr << LSM6DSV_CTRL1_XL_HG_ODR_POS);
		}
	}
	else
	{
		// Operating mode 0 is the high performance mode
		regaddr = LSM6DSV_CTRL1_REG;
		d = LSM6DSV_CTRL1_ODR_ODR_OP_MODE_XL_HIGH_PERF | Odr;
	}

	return Write8(&regaddr, 1, d);
}

uint32_t AccelLsm6dsv::SamplingFrequency(uint32_t Freq)
{
	uint8_t regaddr = vbHighG ? LSM6DSV_CTRL1_XL_HG_REG : LSM6DSV_CTRL1_REG;
	uint8_t mask = vbHighG ? LSM6DSV_CTRL1_XL_HG_ODR_MASK : LSM6DSV_CTRL1_ODR_XL_MASK;
	bool running = (Read8(&regaddr, 1) & mask) != 0;

	vReqFreq = Freq;

	if (vbHighG)
	{
		vOdr = LSM6DSV_HIGHG_ODR_CODE_MIN + Lsm6dsvRate(Freq, LSM6DSV_HIGHG_ODR_FREQ_MIN, LSM6DSV_HIGHG_ODR_COUNT);
	}
	else
	{
		vOdr = LSM6DSV_ODR_CODE_MIN + Lsm6dsvRate(Freq, LSM6DSV_ODR_FREQ_MIN, LSM6DSV_ODR_COUNT);
	}

	// Change the rate now only when running, else Enable writes it
	if (running)
	{
		ChannelRun(vbHighG, vOdr);
	}

	AccelSensor::SamplingFrequency(Freq);

	// The cutoff is a fraction of the rate
	FilterFreq(vReqFilter);

	return Freq;
}

uint16_t AccelLsm6dsv::Scale(uint16_t Value)
{
	const Lsm6dsvModelData_t &model = Model();
	uint16_t scale = model.AccelScaleMin;
	uint8_t code = 0;
	uint8_t regaddr = vbHighG ? LSM6DSV_CTRL1_XL_HG_REG : LSM6DSV_CTRL1_REG;
	uint8_t mask = vbHighG ? LSM6DSV_CTRL1_XL_HG_ODR_MASK : LSM6DSV_CTRL1_ODR_XL_MASK;
	bool running = (Read8(&regaddr, 1) & mask) != 0;
	bool highg;
	uint8_t d;

	while (code < 3 && scale < Value)
	{
		code++;
		scale <<= 1;
	}

	highg = scale < Value && model.NbHighGScale > 0;

	if (highg)
	{
		code = 0;
		while (code < model.NbHighGScale - 1 && model.HighGScale[code].Scale < Value)
		{
			code++;
		}
		scale = model.HighGScale[code].Scale;
		vHighGCode = code;

		regaddr = LSM6DSV_CTRL1_XL_HG_REG;
		d = Read8(&regaddr, 1) & ~LSM6DSV_CTRL1_XL_HG_FS_MASK;
	}
	else
	{
		regaddr = LSM6DSV_CTRL8_REG;
		d = Read8(&regaddr, 1) & ~LSM6DSV_CTRL8_FS_XL_MASK;
	}

	Write8(&regaddr, 1, d | code);

	if (highg != vbHighG)
	{
		// Rate and filter of the other channel. It is stopped, this does not
		// start it.
		vbHighG = highg;
		SamplingFrequency(vReqFreq);

		if (running)
		{
			ChannelRun(highg, vOdr);
			usDelay(LSM6DSV_CHANNEL_SWITCH_US);
			ChannelRun(!highg, LSM6DSV_ODR_POWER_DOWN);
		}
	}

	return AccelSensor::Scale(scale);
}

uint32_t AccelLsm6dsv::FilterFreq(uint32_t Freq)
{
	uint8_t regaddr = LSM6DSV_CTRL9_REG;
	uint8_t d;
	uint32_t rate = AccelSensor::SamplingFrequency();
	uint32_t actual = 0;
	uint32_t best = 0xFFFFFFFFU;
	uint8_t code = 0;

	vReqFilter = Freq;

	if (vbHighG)
	{
		return AccelSensor::FilterFreq(0);
	}

	d = Read8(&regaddr, 1) & ~LSM6DSV_CTRL9_LPF2_XL_EN;

	if (Freq > 0)
	{
		// Closest cutoff
		for (int i = 0; i < s_Lsm6dsvLpf2Count; i++)
		{
			uint32_t f = rate / s_Lsm6dsvLpf2Div[i];
			uint32_t diff = f > Freq ? f - Freq : Freq - f;

			if (diff < best)
			{
				best = diff;
				actual = f;
				code = (uint8_t)i;
			}
		}

		uint8_t bwreg = LSM6DSV_CTRL8_REG;
		uint8_t bw = Read8(&bwreg, 1) & ~LSM6DSV_CTRL8_HP_LPF2_XL_BW_MASK;

		Write8(&bwreg, 1, bw | (code << LSM6DSV_CTRL8_HP_LPF2_XL_BW_POS));
		d |= LSM6DSV_CTRL9_LPF2_XL_EN;
	}

	Write8(&regaddr, 1, d);

	return AccelSensor::FilterFreq(actual);
}

bool AccelLsm6dsv::Enable()
{
	return ChannelRun(vbHighG, vOdr);
}

void AccelLsm6dsv::Disable()
{
	ChannelRun(vbHighG, LSM6DSV_ODR_POWER_DOWN);
}

GyroLsm6dsv::GyroLsm6dsv()
{
	vOdr = LSM6DSV_ODR_POWER_DOWN;
}

bool GyroLsm6dsv::Init(const GyroSensorCfg_t &Cfg, DeviceIntrf * const pIntrf, Timer * const pTimer)
{
	if (Init(Cfg.DevAddr, pIntrf, Cfg.Inter, Cfg.IntPol, pTimer) == false)
	{
		return false;
	}

	Range(LSM6DSV_GYRO_ADC_RANGE);
	SamplingFrequency(Cfg.Freq);
	Sensitivity(Cfg.Sensitivity);

	return true;
}

uint32_t GyroLsm6dsv::SamplingFrequency(uint32_t Freq)
{
	uint8_t regaddr = LSM6DSV_CTRL2_REG;
	bool running = (Read8(&regaddr, 1) & LSM6DSV_CTRL2_ODR_G_MASK) != 0;

	vOdr = LSM6DSV_ODR_CODE_MIN + Lsm6dsvRate(Freq, LSM6DSV_ODR_FREQ_MIN, LSM6DSV_ODR_COUNT);

	// Change the rate now only when running, else Enable writes it
	if (running)
	{
		GyroLsm6dsv::Enable();
	}

	return GyroSensor::SamplingFrequency(Freq);
}

uint16_t GyroLsm6dsv::Sensitivity(uint16_t Value)
{
	const Lsm6dsvModelData_t &model = Model();
	uint8_t regaddr = LSM6DSV_CTRL6_REG;
	uint8_t d = Read8(&regaddr, 1) & ~LSM6DSV_CTRL6_FS_G_MASK;
	uint8_t code = model.GyroCodeMin;
	uint16_t scale = LSM6DSV_GYRO_SCALE_MIN << code;

	while (code < LSM6DSV_GYRO_CODE_2000 && scale < Value)
	{
		code++;
		scale <<= 1;
	}

	if (scale < Value)
	{
		code = model.GyroCode4000;
		scale = 4000;
	}

	Write8(&regaddr, 1, d | code);

	return GyroSensor::Sensitivity(scale);
}

bool GyroLsm6dsv::Enable()
{
	uint8_t regaddr = LSM6DSV_CTRL2_REG;

	return Write8(&regaddr, 1, LSM6DSV_CTRL2_OP_MODE_G_HIGH_PERF | vOdr);
}

void GyroLsm6dsv::Disable()
{
	uint8_t regaddr = LSM6DSV_CTRL2_REG;

	Write8(&regaddr, 1, LSM6DSV_CTRL2_ODR_G_POWER_DOWN);
}

bool TempLsm6dsv::Init(const TempSensorCfg_t &Cfg, DeviceIntrf * const pIntrf, Timer * const pTimer)
{
	vDataRdyHandler = Cfg.DataRdyCB;

	return Init(Cfg.DevAddr, pIntrf, Cfg.Inter, Cfg.IntPol, pTimer);
}

bool TempLsm6dsv::Enable()
{
	// Measured while the accelerometer or the gyroscope runs
	return true;
}

void TempLsm6dsv::Disable()
{
	// Stops with the accelerometer and the gyroscope
}

AgLsm6dsv::AgLsm6dsv(LSM6DSV_MODEL Model) : vModel(s_Lsm6dsvModel[Model])
{
	memset(vbSensorEnabled, 0, sizeof(vbSensorEnabled));
	TempSensor::vDataRdyHandler = NULL;
}

bool AgLsm6dsv::Init(uint32_t DevAddr, DeviceIntrf * const pIntrf, uint8_t Inter, DEVINTR_POL IntPol, Timer * const pTimer)
{
	if (Valid())
	{
		return true;
	}

	if (pIntrf == NULL)
	{
		return false;
	}

	Interface(pIntrf);

	uint8_t regaddr = LSM6DSV_WHO_AM_I_REG;
	uint8_t d = 0;

	if (pIntrf->Type() == DEVINTRF_TYPE_I2C)
	{
		if (DevAddr == LSM6DSV_I2C_DEV_ADDR0 || DevAddr == LSM6DSV_I2C_DEV_ADDR1)
		{
			DeviceAddress(DevAddr);
			d = Read8(&regaddr, 1);
		}
		else
		{
			// Address not given, try both
			DeviceAddress(LSM6DSV_I2C_DEV_ADDR0);
			d = Read8(&regaddr, 1);

			if (d != vModel.WhoAmI)
			{
				DeviceAddress(LSM6DSV_I2C_DEV_ADDR1);
				d = Read8(&regaddr, 1);
			}
		}
	}
	else
	{
		// SPI, DevAddr is the chip select index
		DeviceAddress(DevAddr);
		d = Read8(&regaddr, 1);
	}

	if (d != vModel.WhoAmI)
	{
		return false;
	}

	DeviceID(d);

	if (pTimer != NULL)
	{
		vpTimer = pTimer;
	}

	Reset();

	regaddr = LSM6DSV_CTRL3_REG;
	d = Read8(&regaddr, 1);

	if (d & LSM6DSV_CTRL3_SW_RESET)
	{
		// Reset did not end
		return false;
	}

	// Coherent 16 bits samples, register address increment
	Write8(&regaddr, 1, LSM6DSV_CTRL3_BDU | LSM6DSV_CTRL3_IF_INC_EN);

	// No data ready while the filters settle after a power up or a rate change
	d = LSM6DSV_CTRL4_DRDY_MASK;

	if (Inter)
	{
		// Data ready as pulses, a sample that is not read does not hold the
		// pin and the next sample makes a new edge
		d |= LSM6DSV_CTRL4_DRDY_PULSE;
	}

	regaddr = LSM6DSV_CTRL4_REG;
	Write8(&regaddr, 1, d);

	if (Inter)
	{
		uint8_t highg = 0;

		if (IntPol == DEVINTR_POL_LOW)
		{
			regaddr = LSM6DSV_IF_CFG_REG;
			d = Read8(&regaddr, 1);
			Write8(&regaddr, 1, d | LSM6DSV_IF_CFG_INT_ACTIVE_LOW);
		}

		if (Inter & 1)
		{
			regaddr = LSM6DSV_INT1_CTRL_REG;
			Write8(&regaddr, 1, LSM6DSV_INT1_CTRL_DRDY_XL_EN | LSM6DSV_INT1_CTRL_DRDY_G_EN);
			highg |= LSM6DSV_CTRL7_INT1_DRDY_XL_HG;
		}

		if (Inter & 2)
		{
			regaddr = LSM6DSV_INT2_CTRL_REG;
			Write8(&regaddr, 1, LSM6DSV_INT2_CTRL_DRDY_XL_EN | LSM6DSV_INT2_CTRL_DRDY_G_EN);
			highg |= LSM6DSV_CTRL7_INT2_DRDY_XL_HG;
		}

		if (vModel.NbHighGScale > 0)
		{
			regaddr = LSM6DSV_CTRL7_REG;
			d = Read8(&regaddr, 1);
			Write8(&regaddr, 1, d | highg);
		}

		InterruptId(Inter);
		InterruptEnabled(true);
	}

	Valid(true);

	return true;
}

bool AgLsm6dsv::Enable()
{
	bool res = AccelLsm6dsv::Enable();

	if (res == true)
	{
		res = GyroLsm6dsv::Enable();
	}

	return res;
}

void AgLsm6dsv::Disable()
{
	AccelLsm6dsv::Disable();
	GyroLsm6dsv::Disable();
}

void AgLsm6dsv::Reset()
{
	uint8_t regaddr;

	// All sensors powered down before the reset
	regaddr = LSM6DSV_CTRL1_REG;
	Write8(&regaddr, 1, LSM6DSV_CTRL1_ODR_XL_POWER_DOWN);
	regaddr = LSM6DSV_CTRL2_REG;
	Write8(&regaddr, 1, LSM6DSV_CTRL2_ODR_G_POWER_DOWN);

	if (vModel.NbHighGScale > 0)
	{
		regaddr = LSM6DSV_CTRL1_XL_HG_REG;
		Write8(&regaddr, 1, LSM6DSV_ODR_POWER_DOWN);
	}

	regaddr = LSM6DSV_CTRL3_REG;
	Write8(&regaddr, 1, LSM6DSV_CTRL3_SW_RESET);

	for (int i = 0; i < LSM6DSV_RESET_POLL_MAX; i++)
	{
		msDelay(1);

		if ((Read8(&regaddr, 1) & LSM6DSV_CTRL3_SW_RESET) == 0)
		{
			break;
		}
	}
}

void AgLsm6dsv::IntHandler()
{
	if (UpdateData() == true && vEvtHandler != NULL)
	{
		vEvtHandler(this, DEV_EVT_DATA_RDY);
	}
}

bool AgLsm6dsv::UpdateData()
{
	uint8_t regaddr = LSM6DSV_STATUS_REG;
	uint8_t status = Read8(&regaddr, 1);
	uint8_t accelrdy = vbHighG ? LSM6DSV_STATUS_XLHGDA : LSM6DSV_STATUS_XLDA;

	if ((status & (accelrdy | LSM6DSV_STATUS_GDA | LSM6DSV_STATUS_TDA)) == 0)
	{
		return false;
	}

	// Temperature, gyroscope then accelerometer, little endian. The high-g
	// accelerometer data is in other registers.
	uint8_t d[14];
	int len = vbHighG ? 8 : 14;

	regaddr = LSM6DSV_OUT_TEMP_L_REG;

	if (Device::Read(&regaddr, 1, d, len) != len)
	{
		return false;
	}

	if (vbHighG && (status & accelrdy))
	{
		regaddr = LSM6DSV_UI_OUTX_L_A_OIS_DUALC_REG;

		if (Device::Read(&regaddr, 1, &d[8], 6) != 6)
		{
			return false;
		}
	}

	uint64_t t = vpTimer != NULL ? vpTimer->uSecond() : 0;

	// Degree C x 100
	int32_t temp = ((int32_t)(int16_t)(d[0] | (d[1] << 8)) * 100) / LSM6DSV_TEMP_SENSITIVITY +
				   LSM6DSV_TEMP_OFFSET * 100;

	if (status & LSM6DSV_STATUS_TDA)
	{
		TempSensor::vData.Timestamp = t;
		TempSensor::vData.Temperature = temp;
	}

	if (status & LSM6DSV_STATUS_GDA)
	{
		GyroSensor::vData.Timestamp = t;
		GyroSensor::vData.Temp = (int16_t)temp;
		GyroSensor::vData.X = (int16_t)(d[2] | (d[3] << 8));
		GyroSensor::vData.Y = (int16_t)(d[4] | (d[5] << 8));
		GyroSensor::vData.Z = (int16_t)(d[6] | (d[7] << 8));
		GyroSensor::vSampleCnt++;
	}

	if (status & accelrdy)
	{
		AccelSensor::vData.Timestamp = t;
		AccelSensor::vData.Temp = (int16_t)temp;
		AccelSensor::vData.X = (int16_t)(d[8] | (d[9] << 8));
		AccelSensor::vData.Y = (int16_t)(d[10] | (d[11] << 8));
		AccelSensor::vData.Z = (int16_t)(d[12] | (d[13] << 8));

		if (vbHighG)
		{
			const Lsm6dsvHighGScale_t &hg = vModel.HighGScale[vHighGCode];

			for (int i = 0; i < 3; i++)
			{
				AccelSensor::vData.Val[i] = AccelSensor::vData.Val[i] * hg.Mul / hg.Div;
			}
		}

		AccelSensor::vSampleCnt++;
	}

	if ((status & LSM6DSV_STATUS_TDA) && TempSensor::vDataRdyHandler != NULL)
	{
		TempSensor::vDataRdyHandler(this, &(TempSensor::vData));
	}

	return true;
}

bool AgLsm6dsv::AuxPullUp(bool bEnable)
{
	uint8_t regaddr = LSM6DSV_IF_CFG_REG;
	uint8_t d = Read8(&regaddr, 1) & ~LSM6DSV_IF_CFG_SHUB_PU_EN;

	if (bEnable)
	{
		d |= LSM6DSV_IF_CFG_SHUB_PU_EN;
	}

	return Write8(&regaddr, 1, d);
}
