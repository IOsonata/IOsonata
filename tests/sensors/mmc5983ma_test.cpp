/**-------------------------------------------------------------------------
@file	mmc5983ma_test.cpp

@brief	Host test of the MMC5983MA magnetometer driver.

Runs src/sensors/mag_mmc5983ma.cpp against a register model of the device on an
I2C or SPI interface, 4 wire and 3 wire. The model has an offset, and its
response to the field changes sign with the SET and RESET pulses.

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
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "coredev/spi.h"
#include "sensors/mag_mmc5983ma.h"

uint64_t g_DelayUs = 0;

// Referenced by the SPI class, not used here
SPIPHY SPISetPhy(SPIDev_t * const, SPIPHY Phy) { return Phy; }
void SPISetSlaveRxBuffer(SPIDev_t * const, int, uint8_t * const, int) {}
void SPISetSlaveTxData(SPIDev_t * const, int, uint8_t * const, int) {}

class Mmc5983maModel : public SPI {
public:
	Mmc5983maModel(DEVINTRF_TYPE Type, uint32_t Addr, SPIPHY Phy = SPIPHY_NORMAL) : vType(Type), vAddr(Addr), vPhy(Phy) {
		PowerOn();
	}
	void PowerOn() {
		memset(Ctrl, 0, sizeof(Ctrl));
		Status = MMC5983MA_STATUS_OTP_READ_DONE;
		BusyUntil = g_DelayUs + 10000;
		Pending = 0;
	}
	DEVINTRF_TYPE Type() { return vType; }
	SPIPHY Phy() { return vPhy; }

	// Measurement time by BW
	uint64_t MeasTime() {
		static const uint64_t t[] = { 8000, 4000, 2000, 500 };
		return t[Ctrl[1] & 3];
	}
	void Sample() {
		for (int i = 0; i < 3; i++)
		{
			int32_t v = 131072 + Offset[i] + (bSet ? Field[i] : -Field[i]);

			assert(v >= 0 && v < 262144);
			Out[i * 2] = v >> 10;
			Out[i * 2 + 1] = v >> 2;
			if (i == 0)
			{
				Out[6] = 0;
			}
			Out[6] |= (v & 3) << (6 - i * 2);
		}
		Status |= MMC5983MA_STATUS_MEAS_M_DONE;
	}
	void Process() {
		if (Pending && g_DelayUs >= DoneAt && !Stuck)
		{
			if (Pending == MMC5983MA_CTRL0_TM_M)
			{
				Sample();
			}
			else
			{
				Out[7] = Temp;
				Status |= MMC5983MA_STATUS_MEAS_T_DONE;
			}
			Pending = 0;
		}
	}
	int Read(uint32_t DevAddr, const uint8_t *pAdCmd, int AdCmdLen, uint8_t *pBuff, int BuffLen) {
		uint8_t a = pAdCmd[0];

		assert(AdCmdLen == 1);
		if (DevAddr != vAddr)
		{
			return 0;
		}
		if (vType == DEVINTRF_TYPE_SPI)
		{
			assert(a & 0x80);
			a &= 0x3F;
			// 3 wire set before the first read, never on a 4 wire bus
			assert(((Ctrl[3] & MMC5983MA_CTRL3_SPI_3W) != 0) == (vPhy == SPIPHY_3WIRE));
		}
		Process();
		for (int i = 0; i < BuffLen; i++, a++)
		{
			// The control registers are write only
			assert(a <= MMC5983MA_STATUS_REG || a == MMC5983MA_PRODUCT_ID_REG);
			pBuff[i] = a < 8 ? Out[a] : a == MMC5983MA_STATUS_REG ? Status : ProductId;
		}
		return BuffLen;
	}
	int Write(uint32_t DevAddr, const uint8_t *pAdCmd, int AdCmdLen, const uint8_t *pData, int DataLen) {
		uint8_t a = pAdCmd[0];
		uint8_t v = pData[0];

		assert(AdCmdLen == 1 && DataLen == 1 && (a & 0x80) == 0);
		if (DevAddr != vAddr)
		{
			return 0;
		}
		// Only the 3 wire bit before the power on time has passed
		assert(g_DelayUs >= BusyUntil || a == MMC5983MA_CTRL3_REG || Resets == 0);
		Process();
		Writes++;
		if (a == MMC5983MA_STATUS_REG)
		{
			Status &= ~(v & (MMC5983MA_STATUS_MEAS_M_DONE | MMC5983MA_STATUS_MEAS_T_DONE));
			return 1;
		}
		assert(a >= MMC5983MA_CTRL0_REG && a <= MMC5983MA_CTRL3_REG);
		if (a == MMC5983MA_CTRL1_REG && (v & MMC5983MA_CTRL1_SW_RST))
		{
			PowerOn();
			Resets++;
			return 1;
		}
		if (a == MMC5983MA_CTRL2_REG && v == 0 && (Ctrl[2] & MMC5983MA_CTRL2_CMM_EN))
		{
			// The measurement in progress goes to its end
			Pending = MMC5983MA_CTRL0_TM_M;
			DoneAt = g_DelayUs + MeasTime();
		}
		if (a == MMC5983MA_CTRL2_REG && (v & MMC5983MA_CTRL2_CMM_EN))
		{
			Pending = 0;
		}
		Ctrl[a - MMC5983MA_CTRL0_REG] = v;
		if (a == MMC5983MA_CTRL2_REG && (v & MMC5983MA_CTRL2_CMM_EN))
		{
			uint8_t f = v & MMC5983MA_CTRL2_CM_FREQ_MASK;

			// Measurement time the rate needs
			assert(f != 0);
			assert((Ctrl[1] & 3) == (f == 7 ? 3 : f == 6 ? 1 : 0));
		}
		if (a == MMC5983MA_CTRL0_REG)
		{
			// One operation at a time, none during a measurement
			uint8_t op = v & 0x1B;

			assert((op & (op - 1)) == 0);
			assert(op == 0 || Pending == 0 || Stuck);
			if (v & MMC5983MA_CTRL0_SET)
			{
				bSet = true;
			}
			if (v & MMC5983MA_CTRL0_RESET)
			{
				bSet = false;
			}
			if (v & (MMC5983MA_CTRL0_TM_M | MMC5983MA_CTRL0_TM_T))
			{
				assert((Ctrl[2] & MMC5983MA_CTRL2_CMM_EN) == 0);
				Pending = v & (MMC5983MA_CTRL0_TM_M | MMC5983MA_CTRL0_TM_T);
				DoneAt = g_DelayUs + MeasTime();
				Status &= ~(v & 3);
				Meas++;
			}
			// Self cleared
			Ctrl[0] &= MMC5983MA_CTRL0_INT_MEAS_DONE_EN | MMC5983MA_CTRL0_AUTO_SR_EN;
		}
		return 1;
	}

	uint8_t Ctrl[4];
	uint8_t Out[8] = {};
	uint8_t Status;
	uint8_t ProductId = MMC5983MA_PRODUCT_ID;
	uint8_t Temp = 128;
	int32_t Offset[3] = { 500, -1200, 77 };
	int32_t Field[3] = { 4000, -5001, 6002 };
	bool bSet = false;
	bool Stuck = false;
	int Resets = 0;
	int Writes = 0;
	int Meas = 0;

private:
	DEVINTRF_TYPE vType;
	uint32_t vAddr;
	SPIPHY vPhy;
	uint8_t Pending;
	uint64_t DoneAt = 0;
	uint64_t BusyUntil;
};

static int s_Fail = 0;
static int s_Checks = 0;

#define CHECK(c)	do { s_Checks++; if (!(c)) { s_Fail++; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

static bool Near(double a, double b)
{
	return fabs(a - b) <= 1e-3;
}

static int s_Events = 0;

static void EvtHandler(Device * const pDev, DEV_EVT Evt)
{
	(void)pDev;
	if (Evt == DEV_EVT_DATA_RDY)
	{
		s_Events++;
	}
}

static const MagSensorCfg_t s_MagCfg = {
	.DevAddr = 0,
	.OpMode = SENSOR_OPMODE_CONTINUOUS,
	.Freq = 50000,
	.Precision = MAGSENSOR_PRECISION_HIGH,
	.Inter = 1,
	.IntPol = DEVINTR_POL_HIGH,
	.bFifoEn = false,
};

// The sensor bases expect zeroed objects, as the static ones of an application
static MagMmc5983ma s_I2cMag;
static MagMmc5983ma s_SpiMag;
static MagMmc5983ma s_Spi3Mag;
static MagMmc5983ma s_BadMag;
static MagMmc5983ma s_StuckMag;

static void CheckField(MagMmc5983ma &Mag, Mmc5983maModel &M, int32_t X, int32_t Y, int32_t Z)
{
	MagSensorRawData_t r;
	MagSensorData_t d;

	M.Field[0] = X;
	M.Field[1] = Y;
	M.Field[2] = Z;
	M.Sample();
	CHECK(Mag.UpdateData() == true);
	CHECK((M.Status & MMC5983MA_STATUS_MEAS_M_DONE) == 0);
	// Same sample is not read twice
	CHECK(Mag.UpdateData() == false);
	Mag.Read(r);
	CHECK(r.X == X && r.Y == Y && r.Z == Z);
	CHECK(Mag.Read(d) == true);
	CHECK(Near(d.X, X / 163.84) && Near(d.Y, Y / 163.84) && Near(d.Z, Z / 163.84));
}

static void TestI2c(void)
{
	Mmc5983maModel m(DEVINTRF_TYPE_I2C, MMC5983MA_I2C_DEV_ADDR);
	MagMmc5983ma &mag = s_I2cMag;
	MagSensor *pm = &mag;
	MagSensorData_t d;

	CHECK(mag.Init(s_MagCfg, &m, NULL) == true);
	CHECK(mag.DeviceAddress() == MMC5983MA_I2C_DEV_ADDR);
	CHECK(m.Resets == 1 && m.Meas == 3);
	CHECK(m.bSet == true);
	CHECK(mag.Range() == 131072);
	// Stopped until Enable, no interrupt
	CHECK(m.Ctrl[0] == 0 && m.Ctrl[2] == 0 && m.Ctrl[3] == 0);
	CHECK(mag.UpdateData() == false);

	CHECK(mag.Enable() == true);
	CHECK(m.Ctrl[0] == MMC5983MA_CTRL0_INT_MEAS_DONE_EN);
	CHECK(m.Ctrl[2] == (MMC5983MA_CTRL2_CMM_EN | MMC5983MA_CTRL2_CM_FREQ_50HZ));
	CHECK(mag.StartSampling() == true);

	CheckField(mag, m, 0, 0, 0);
	CheckField(mag, m, 16384, -16384, 8191);
	CheckField(mag, m, 1, -2, 3);
	CheckField(mag, m, 130000, -129000, 130001);
	mag.Read(d);
	CHECK(fabs(d.Temp - (128 * 200.0 / 255 - 75)) < 0.02);

	const struct {
		uint32_t Ask, Freq;
		uint8_t Code;
	} rate[] = {
		{ 0, 1000, 1 }, { 5499, 1000, 1 }, { 5500, 10000, 2 }, { 20000, 20000, 3 }, { 60000, 50000, 4 },
		{ 100000, 100000, 5 }, { 200000, 200000, 6 }, { 1000000, 1000000, 7 }, { 4000000000U, 1000000, 7 },
		{ 100000, 100000, 5 },
	};

	for (auto &r : rate)
	{
		CHECK(pm->SamplingFrequency(r.Ask) == r.Freq);
		CHECK(pm->SamplingFrequency() == r.Freq);
		CHECK(m.Ctrl[2] == (MMC5983MA_CTRL2_CMM_EN | r.Code));
		CHECK(m.Ctrl[0] == MMC5983MA_CTRL0_INT_MEAS_DONE_EN);
	}

	// Offset drift, measured again while running
	m.Offset[0] = -800;
	m.Temp = 0;
	CHECK(mag.MeasureOffset() == true);
	CHECK(m.bSet == true);
	CHECK(m.Ctrl[2] == (MMC5983MA_CTRL2_CMM_EN | MMC5983MA_CTRL2_CM_FREQ_100HZ));
	CHECK(m.Ctrl[0] == MMC5983MA_CTRL0_INT_MEAS_DONE_EN);
	CheckField(mag, m, 1234, 5678, -4321);
	mag.Read(d);
	CHECK(Near(d.Temp, -75));

	// Board axes: X = -Y, Y = X, Z = -Z
	const float axis[3][3] = { { 0, 1, 0 }, { -1, 0, 0 }, { 0, 0, -1 } };
	const float off[3] = { 0, 0, 16384 };

	mag.SetCalibration(axis, off);
	m.Field[0] = 1638;
	m.Field[1] = 3277;
	m.Field[2] = 4915;
	m.Sample();
	CHECK(mag.UpdateData() == true);
	mag.Read(d);
	CHECK(Near(d.X, -3277 / 163.84) && Near(d.Y, 1638 / 163.84) && Near(d.Z, 100 - 4915 / 163.84));
	mag.ClearCalibration();
	CheckField(mag, m, 10, 20, 30);

	mag.SetEvtHandler(EvtHandler);
	m.Sample();
	mag.IntHandler();
	mag.IntHandler();
	CHECK(s_Events == 1);

	mag.Disable();
	CHECK(m.Ctrl[2] == 0 && m.Ctrl[0] == 0);
	CHECK(pm->SamplingFrequency(10000) == 10000);
	CHECK(m.Ctrl[2] == 0);
	// A strong field while off
	g_DelayUs += 10000;
	m.bSet = false;
	CHECK(mag.Enable() == true);
	CHECK(m.bSet == true);
	CHECK(m.Ctrl[2] == (MMC5983MA_CTRL2_CMM_EN | MMC5983MA_CTRL2_CM_FREQ_10HZ));
}

static void TestSpiSingle(MagMmc5983ma &Mag, SPIPHY Phy)
{
	Mmc5983maModel m(DEVINTRF_TYPE_SPI, 2, Phy);
	MagSensorCfg_t cfg = s_MagCfg;
	MagSensorRawData_t r;

	cfg.DevAddr = 2;
	cfg.OpMode = SENSOR_OPMODE_SINGLE;
	cfg.Precision = MAGSENSOR_PRECISION_LOW;
	cfg.Inter = 0;
	CHECK(Mag.Init(cfg, &m, NULL) == true);
	CHECK(m.Ctrl[3] == (Phy == SPIPHY_3WIRE ? MMC5983MA_CTRL3_SPI_3W : 0));
	CHECK(Mag.Enable() == true);
	CHECK(m.Ctrl[2] == 0);
	CHECK(m.Ctrl[1] == MMC5983MA_CTRL1_BW_0_5MS);
	CHECK(Mag.UpdateData() == false);

	CHECK(Mag.StartSampling() == true);
	CHECK(Mag.UpdateData() == false);
	g_DelayUs += 500;
	CHECK(Mag.UpdateData() == true);
	Mag.Read(r);
	CHECK(r.X == 4000 && r.Y == -5001 && r.Z == 6002);
	CHECK(Mag.UpdateData() == false);

	CHECK(Mag.Precision(MAGSENSOR_PRECISION_HIGH) == MAGSENSOR_PRECISION_HIGH);
	CHECK(m.Ctrl[1] == MMC5983MA_CTRL1_BW_8MS);
	CHECK(Mag.StartSampling() == true);
	g_DelayUs += 7999;
	CHECK(Mag.UpdateData() == false);
	g_DelayUs += 1;
	CHECK(Mag.UpdateData() == true);
}

static void TestFailures(void)
{
	Mmc5983maModel w(DEVINTRF_TYPE_I2C, MMC5983MA_I2C_DEV_ADDR);

	w.ProductId = 0x10;
	CHECK(s_BadMag.Init(s_MagCfg, &w, NULL) == false);
	CHECK(w.Writes == 0 && w.Resets == 0);
	CHECK(s_BadMag.Init(s_MagCfg, NULL, NULL) == false);

	// Measurement that does not end
	Mmc5983maModel s(DEVINTRF_TYPE_I2C, MMC5983MA_I2C_DEV_ADDR);

	s.Stuck = true;
	CHECK(s_StuckMag.Init(s_MagCfg, &s, NULL) == false);
	CHECK(s_StuckMag.Valid() == false);
}

int main()
{
	TestI2c();
	TestSpiSingle(s_SpiMag, SPIPHY_NORMAL);
	TestSpiSingle(s_Spi3Mag, SPIPHY_3WIRE);
	TestFailures();

	printf("MMC5983MA driver model: %d checks, %d failures\n", s_Checks, s_Fail);

	return s_Fail != 0;
}
