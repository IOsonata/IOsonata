/**-------------------------------------------------------------------------
@file	mag_mmc5983ma.cpp

@brief	MEMSIC MMC5983MA 3 axis magnetometer implementation

The outputs are unsigned with 131072 at zero field. UpdateData makes them signed
and removes the offset measured with the SET and RESET pulses. The automatic
SET/RESET of the device is not used: the sensor stays in the SET direction, the
one the offset was measured for.

The control registers are write only, each write gives the whole register.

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

#include "idelay.h"
#include "coredev/spi.h"
#include "sensors/mag_mmc5983ma.h"

// Power on time is 10 ms
#define MMC5983MA_RESET_TIME_MS			15

// Wait after a SET or RESET pulse
#define MMC5983MA_PULSE_TIME_MS			1

// Longest measurement is 8 ms
#define MMC5983MA_MEAS_TIME_MS			10

// Status reads, 1 ms apart, that wait for a measurement of 8 ms
#define MMC5983MA_MEAS_POLL_MAX			20

typedef struct __Mmc5983ma_Rate {
	uint32_t Freq;			//!< mHz
	uint8_t CmFreq;
	uint8_t Bw;				//!< Measurement time the rate needs
} Mmc5983maRate_t;

static const Mmc5983maRate_t s_Mmc5983maRate[] = {
	{ 1000, MMC5983MA_CTRL2_CM_FREQ_1HZ, MMC5983MA_CTRL1_BW_8MS },
	{ 10000, MMC5983MA_CTRL2_CM_FREQ_10HZ, MMC5983MA_CTRL1_BW_8MS },
	{ 20000, MMC5983MA_CTRL2_CM_FREQ_20HZ, MMC5983MA_CTRL1_BW_8MS },
	{ 50000, MMC5983MA_CTRL2_CM_FREQ_50HZ, MMC5983MA_CTRL1_BW_8MS },
	{ 100000, MMC5983MA_CTRL2_CM_FREQ_100HZ, MMC5983MA_CTRL1_BW_8MS },
	{ 200000, MMC5983MA_CTRL2_CM_FREQ_200HZ, MMC5983MA_CTRL1_BW_4MS },
	{ 1000000, MMC5983MA_CTRL2_CM_FREQ_1000HZ, MMC5983MA_CTRL1_BW_0_5MS },
};

static const int s_Mmc5983maRateCount = sizeof(s_Mmc5983maRate) / sizeof(s_Mmc5983maRate[0]);

MagMmc5983ma::MagMmc5983ma()
{
	vPrecision = MAGSENSOR_PRECISION_HIGH;
	vOpMode = SENSOR_OPMODE_CONTINUOUS;
	vbSampling = false;
	vCtrl3 = 0;
	vIntEn = 0;
	vCmFreq = MMC5983MA_CTRL2_CM_FREQ_1HZ;
	vBw = MMC5983MA_CTRL1_BW_8MS;
	memset(vOffset, 0, sizeof(vOffset));
	memset(&vData, 0, sizeof(vData));

	// nT per LSB rounded, 100000 nT per gauss
	for (int i = 0; i < 3; i++)
	{
		vSensitivity[i] = (100000 + MMC5983MA_SENSITIVITY / 2) / MMC5983MA_SENSITIVITY;
		vData.Sensitivity[i] = vSensitivity[i];
	}

	ClearCalibration();
}

bool MagMmc5983ma::WriteReg(uint8_t Reg, uint8_t Val)
{
	return Write8(&Reg, 1, Val);
}

bool MagMmc5983ma::Init(uint32_t DevAddr, DeviceIntrf * const pIntrf, Timer * const pTimer)
{
	uint8_t regaddr = MMC5983MA_PRODUCT_ID_REG;
	uint8_t d;

	if (Valid())
	{
		return true;
	}

	if (pIntrf == NULL)
	{
		return false;
	}

	Interface(pIntrf);

	if (pIntrf->Type() == DEVINTRF_TYPE_I2C)
	{
		DeviceAddress(MMC5983MA_I2C_DEV_ADDR);
	}
	else
	{
		// SPI, DevAddr is the chip select index
		DeviceAddress(DevAddr);

		if (pIntrf->Type() == DEVINTRF_TYPE_SPI && ((SPI*)pIntrf)->Phy() == SPIPHY_3WIRE)
		{
			// Before the first read
			vCtrl3 = MMC5983MA_CTRL3_SPI_3W;
			WriteReg(MMC5983MA_CTRL3_REG, vCtrl3);
		}
	}

	d = Read8(&regaddr, 1);

	if (d != MMC5983MA_PRODUCT_ID)
	{
		return false;
	}

	DeviceID(d);

	if (pTimer != NULL)
	{
		vpTimer = pTimer;
	}

	Reset();
	Range(MMC5983MA_ADC_RANGE);

	if (MeasureOffset() == false)
	{
		return false;
	}

	Valid(true);

	return true;
}

bool MagMmc5983ma::Init(const MagSensorCfg_t &Cfg, DeviceIntrf * const pIntrf, Timer * const pTimer)
{
	if (Init(Cfg.DevAddr, pIntrf, pTimer) == false)
	{
		return false;
	}

	vOpMode = Cfg.OpMode;

	Precision(Cfg.Precision);
	SamplingFrequency(Cfg.Freq);

	if (Cfg.Inter)
	{
		vIntEn = MMC5983MA_CTRL0_INT_MEAS_DONE_EN;
		InterruptId(Cfg.Inter);
		InterruptEnabled(true);
	}

	return true;
}

// Start the continuous mode
bool MagMmc5983ma::Run()
{
	if (WriteReg(MMC5983MA_CTRL1_REG, vBw) == false || WriteReg(MMC5983MA_CTRL0_REG, vIntEn) == false)
	{
		return false;
	}

	return WriteReg(MMC5983MA_CTRL2_REG, MMC5983MA_CTRL2_CMM_EN | vCmFreq);
}

uint32_t MagMmc5983ma::SamplingFrequency(uint32_t Freq)
{
	int i = 0;

	if (vOpMode == SENSOR_OPMODE_SINGLE)
	{
		return MagSensor::SamplingFrequency(Freq);
	}

	// Closest rate, the higher one when halfway
	while (i < s_Mmc5983maRateCount - 1 &&
		   Freq >= (s_Mmc5983maRate[i].Freq + s_Mmc5983maRate[i + 1].Freq) / 2)
	{
		i++;
	}

	vCmFreq = s_Mmc5983maRate[i].CmFreq;
	vBw = s_Mmc5983maRate[i].Bw;

	// Change the rate now only when running, else Enable writes it
	if (vbSampling)
	{
		WriteReg(MMC5983MA_CTRL2_REG, 0);
		Run();
	}

	return MagSensor::SamplingFrequency(s_Mmc5983maRate[i].Freq);
}

MAGSENSOR_PRECISION MagMmc5983ma::Precision(MAGSENSOR_PRECISION Val)
{
	vPrecision = Val;

	if (vOpMode == SENSOR_OPMODE_SINGLE)
	{
		vBw = Val == MAGSENSOR_PRECISION_HIGH ? MMC5983MA_CTRL1_BW_8MS : MMC5983MA_CTRL1_BW_0_5MS;
		WriteReg(MMC5983MA_CTRL1_REG, vBw);
	}

	return vPrecision;
}

void MagMmc5983ma::SetCalibration(const float (&Gain)[3][3], const float (&Offset)[3])
{
	// uT per LSB, 100 uT per gauss
	float s = 100.0f / (float)MMC5983MA_SENSITIVITY;

	for (int i = 0; i < 3; i++)
	{
		vCalibGain[0][i] = Gain[0][i] * s;
		vCalibGain[1][i] = Gain[1][i] * s;
		vCalibGain[2][i] = Gain[2][i] * s;
		vCalibOffset[i] = Offset[i] * s;
	}
}

void MagMmc5983ma::ClearCalibration()
{
	memset(vCalibOffset, 0, sizeof(vCalibOffset));
	memset(vCalibGain, 0, sizeof(vCalibGain));

	// uT per LSB, 100 uT per gauss
	vCalibGain[0][0] = 100.0f / (float)MMC5983MA_SENSITIVITY;
	vCalibGain[1][1] = vCalibGain[0][0];
	vCalibGain[2][2] = vCalibGain[0][0];
}

// Start one measurement and wait for its end
bool MagMmc5983ma::Measure(uint8_t Start, uint8_t Done)
{
	if (WriteReg(MMC5983MA_CTRL0_REG, Start) == false)
	{
		return false;
	}

	for (int i = 0; i < MMC5983MA_MEAS_POLL_MAX; i++)
	{
		uint8_t regaddr = MMC5983MA_STATUS_REG;

		msDelay(1);

		if (Read8(&regaddr, 1) & Done)
		{
			return true;
		}
	}

	return false;
}

// Outputs made signed, offset not removed
bool MagMmc5983ma::ReadField(int32_t (&Val)[3])
{
	uint8_t regaddr = MMC5983MA_XOUT0_REG;
	uint8_t d[7];

	if (MagSensor::Read(DeviceAddress(), &regaddr, 1, d, sizeof(d)) != (int)sizeof(d))
	{
		return false;
	}

	for (int i = 0; i < 3; i++)
	{
		Val[i] = (int32_t)((d[i * 2] << 10) | (d[i * 2 + 1] << 2) | ((d[6] >> (6 - i * 2)) & 3)) -
				 MMC5983MA_ADC_RANGE;
	}

	return true;
}

bool MagMmc5983ma::MeasureOffset()
{
	int32_t set[3];
	int32_t reset[3];
	bool res;

	// One measurement at a time, no interrupt
	WriteReg(MMC5983MA_CTRL2_REG, 0);
	WriteReg(MMC5983MA_CTRL0_REG, 0);

	// A measurement in progress would be taken for the next one
	msDelay(MMC5983MA_MEAS_TIME_MS);
	WriteReg(MMC5983MA_CTRL1_REG, MMC5983MA_CTRL1_BW_8MS);

	WriteReg(MMC5983MA_CTRL0_REG, MMC5983MA_CTRL0_RESET);
	msDelay(MMC5983MA_PULSE_TIME_MS);
	res = Measure(MMC5983MA_CTRL0_TM_M, MMC5983MA_STATUS_MEAS_M_DONE) && ReadField(reset);

	// SET last, the sensor stays in that direction
	WriteReg(MMC5983MA_CTRL0_REG, MMC5983MA_CTRL0_SET);
	msDelay(MMC5983MA_PULSE_TIME_MS);
	res = res && Measure(MMC5983MA_CTRL0_TM_M, MMC5983MA_STATUS_MEAS_M_DONE) && ReadField(set);

	if (res)
	{
		for (int i = 0; i < 3; i++)
		{
			vOffset[i] = (set[i] + reset[i]) / 2;
		}

		if (Measure(MMC5983MA_CTRL0_TM_T, MMC5983MA_STATUS_MEAS_T_DONE))
		{
			uint8_t regaddr = MMC5983MA_TOUT_REG;

			// Degree C x 100, 0 to 255 is -75 to 125 C
			vData.Temp = (int16_t)((int32_t)Read8(&regaddr, 1) * 20000 / 255 - 7500);
		}
	}

	// The flags of these measurements are not new data
	WriteReg(MMC5983MA_STATUS_REG, MMC5983MA_STATUS_MEAS_M_DONE | MMC5983MA_STATUS_MEAS_T_DONE);
	WriteReg(MMC5983MA_CTRL1_REG, vBw);

	if (vbSampling)
	{
		Run();
	}

	return res;
}

bool MagMmc5983ma::Enable()
{
	// In the SET direction, a strong field may have changed it while off
	WriteReg(MMC5983MA_CTRL0_REG, MMC5983MA_CTRL0_SET);
	msDelay(MMC5983MA_PULSE_TIME_MS);

	if (vOpMode == SENSOR_OPMODE_SINGLE)
	{
		// StartSampling starts each measurement
		return WriteReg(MMC5983MA_CTRL1_REG, vBw);
	}

	vbSampling = Run();

	return vbSampling;
}

void MagMmc5983ma::Disable()
{
	vbSampling = false;
	WriteReg(MMC5983MA_CTRL2_REG, 0);
	WriteReg(MMC5983MA_CTRL0_REG, 0);
}

void MagMmc5983ma::Reset()
{
	vbSampling = false;
	WriteReg(MMC5983MA_CTRL1_REG, MMC5983MA_CTRL1_SW_RST);
	msDelay(MMC5983MA_RESET_TIME_MS);

	if (vCtrl3 != 0)
	{
		WriteReg(MMC5983MA_CTRL3_REG, vCtrl3);
	}
}

bool MagMmc5983ma::StartSampling()
{
	if (vOpMode != SENSOR_OPMODE_SINGLE)
	{
		// Measures continuously
		return true;
	}

	return WriteReg(MMC5983MA_CTRL0_REG, MMC5983MA_CTRL0_TM_M | vIntEn);
}

bool MagMmc5983ma::UpdateData()
{
	uint8_t regaddr = MMC5983MA_STATUS_REG;
	int32_t val[3];

	if ((Read8(&regaddr, 1) & MMC5983MA_STATUS_MEAS_M_DONE) == 0)
	{
		return false;
	}

	// Cleared before the read, a measurement that ends after this sets it again
	WriteReg(MMC5983MA_STATUS_REG, MMC5983MA_STATUS_MEAS_M_DONE);

	if (ReadField(val) == false)
	{
		return false;
	}

	vData.Timestamp = vpTimer != NULL ? vpTimer->uSecond() : 0;

	for (int i = 0; i < 3; i++)
	{
		vData.Val[i] = val[i] - vOffset[i];
	}

	vSampleCnt++;

	return true;
}

void MagMmc5983ma::IntHandler()
{
	if (UpdateData() == true && Device::vEvtHandler != NULL)
	{
		Device::vEvtHandler(this, DEV_EVT_DATA_RDY);
	}
}
