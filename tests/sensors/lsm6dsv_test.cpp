/**-------------------------------------------------------------------------
@file	lsm6dsv_test.cpp

@brief	Host test of the LSM6DSV family accelerometer and gyroscope driver.

Runs src/sensors/ag_lsm6dsv.cpp against a register model of the LSM6DSV16X,
LSM6DSV32X, LSM6DSV80X and LSM6DSV320X on an I2C or SPI interface: detection,
reset, interrupt configuration, rates, full scales, filter, high-g channel,
data conversion.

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

#include "sensors/ag_lsm6dsv.h"

uint64_t g_DelayUs = 0;

// Register model. bHighG gives the registers of the LSM6DSV80X and LSM6DSV320X.
class Lsm6dsvModel : public DeviceIntrf {
public:
	Lsm6dsvModel(DEVINTRF_TYPE Type, uint32_t Addr, bool bHighG) : vType(Type), vAddr(Addr), vbHighG(bHighG), vDev{} {
		PowerOn();
	}
	void PowerOn() {
		memset(Reg, 0, sizeof(Reg));
		Reg[LSM6DSV_WHO_AM_I_REG] = vbHighG ? 0x73 : 0x70;
		Reg[LSM6DSV_CTRL3_REG] = LSM6DSV_CTRL3_IF_INC_EN | LSM6DSV_CTRL3_BDU;
		// FS_G 0 is reserved on these two
		Reg[LSM6DSV_CTRL6_REG] = vbHighG ? 1 : 0;
	}
	operator DevIntrf_t * () { return &vDev; }
	DEVINTRF_TYPE Type() { return vType; }
	uint32_t Rate(uint32_t DataRate) { return DataRate; }
	uint32_t Rate(void) { return 400000; }

	int Read(uint32_t DevAddr, const uint8_t *pAdCmd, int AdCmdLen, uint8_t *pBuff, int BuffLen) {
		assert(AdCmdLen == 1);
		if (DevAddr != vAddr)
		{
			return 0;
		}
		uint8_t addr = pAdCmd[0];
		if (vType == DEVINTRF_TYPE_SPI)
		{
			assert(addr & 0x80);
			addr &= 0x7F;
		}
		for (int i = 0; i < BuffLen; i++)
		{
			pBuff[i] = Reg[addr + i];
			if (addr + i == LSM6DSV_CTRL3_REG && (ResetEnd > g_DelayUs || StuckReset))
			{
				pBuff[i] |= LSM6DSV_CTRL3_SW_RESET;
			}
			// A high byte read clears the flag
			if (addr + i == LSM6DSV_OUTZ_H_A_REG)
			{
				Reg[LSM6DSV_STATUS_REG] &= ~LSM6DSV_STATUS_XLDA;
			}
			if (addr + i == LSM6DSV_OUTZ_H_G_REG)
			{
				Reg[LSM6DSV_STATUS_REG] &= ~LSM6DSV_STATUS_GDA;
			}
			if (addr + i == LSM6DSV_OUT_TEMP_H_REG)
			{
				Reg[LSM6DSV_STATUS_REG] &= ~LSM6DSV_STATUS_TDA;
			}
			if (vbHighG && addr + i == LSM6DSV_UI_OUTZ_H_A_OIS_DUALC_REG)
			{
				Reg[LSM6DSV_STATUS_REG] &= ~LSM6DSV_STATUS_XLHGDA;
			}
		}
		return BuffLen;
	}

	int Write(uint32_t DevAddr, const uint8_t *pAdCmd, int AdCmdLen, const uint8_t *pData, int DataLen) {
		assert(AdCmdLen == 1 && DataLen == 1);
		if (DevAddr != vAddr)
		{
			return 0;
		}
		uint8_t a = pAdCmd[0];
		uint8_t v = pData[0];

		assert((a & 0x80) == 0);
		assert(a != LSM6DSV_WHO_AM_I_REG && a != LSM6DSV_STATUS_REG);
		if (!vbHighG)
		{
			// No high-g channel on the LSM6DSV16X and LSM6DSV32X
			assert(a != LSM6DSV_CTRL1_XL_HG_REG && a != LSM6DSV_CTRL7_REG);
		}
		if (a == LSM6DSV_CTRL6_REG)
		{
			uint8_t fs = v & LSM6DSV_CTRL6_FS_G_MASK;

			assert(vbHighG ? (fs >= 1 && fs <= 5) : (fs <= 4 || fs == 0xC));
		}
		if (a == LSM6DSV_CTRL1_REG || a == LSM6DSV_CTRL2_REG)
		{
			// High performance mode, 7.5 Hz and above or powered down
			assert((v & 0x70) == 0 && v <= 12 && v != 1);
		}
		if (a == LSM6DSV_CTRL1_XL_HG_REG)
		{
			uint8_t odr = (v & LSM6DSV_CTRL1_XL_HG_ODR_MASK) >> 3;

			assert(odr == 0 || odr >= 3);
			assert(odr == 0 || (v & LSM6DSV_CTRL1_XL_HG_REGOUT_EN));
		}
		if (a == LSM6DSV_CTRL3_REG && (v & LSM6DSV_CTRL3_SW_RESET))
		{
			// Powered down before the reset
			assert((Reg[LSM6DSV_CTRL1_REG] | Reg[LSM6DSV_CTRL2_REG]) == 0);
			assert((Reg[LSM6DSV_CTRL1_XL_HG_REG] & LSM6DSV_CTRL1_XL_HG_ODR_MASK) == 0);
			PowerOn();
			ResetEnd = g_DelayUs + 1500;
			Resets++;
			return 1;
		}
		Reg[a] = v;
		Writes++;
		Track();
		return 1;
	}

	// Time both accelerometer channels are on
	void Track() {
		bool low = (Reg[LSM6DSV_CTRL1_REG] & 0xF) != 0;
		bool high = (Reg[LSM6DSV_CTRL1_XL_HG_REG] & LSM6DSV_CTRL1_XL_HG_ODR_MASK) != 0;

		if (low && high)
		{
			BothStart = g_DelayUs;
			vbBoth = true;
		}
		else if (vbBoth)
		{
			BothTime = g_DelayUs - BothStart;
			vbBoth = false;
		}
	}

	void Set16(uint8_t Addr, int16_t Val) {
		Reg[Addr] = (uint8_t)Val;
		Reg[Addr + 1] = (uint8_t)((uint16_t)Val >> 8);
	}
	void Accel(uint8_t Addr, uint8_t Flag, int16_t X, int16_t Y, int16_t Z) {
		Set16(Addr, X);
		Set16(Addr + 2, Y);
		Set16(Addr + 4, Z);
		Reg[LSM6DSV_STATUS_REG] |= Flag;
	}

	uint8_t Reg[128];
	int Resets = 0;
	int Writes = 0;
	bool StuckReset = false;
	uint64_t BothTime = 0;

private:
	DEVINTRF_TYPE vType;
	uint32_t vAddr;
	bool vbHighG;
	uint64_t ResetEnd = 0;
	uint64_t BothStart = 0;
	bool vbBoth = false;
	DevIntrf_t vDev;
};

static int s_Fail = 0;
static int s_Checks = 0;

#define CHECK(c)	do { s_Checks++; if (!(c)) { s_Fail++; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

static bool Near(double a, double b, double tol)
{
	return fabs(a - b) <= tol;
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

static const AccelSensorCfg_t s_AccelCfg = {
	.DevAddr = 0,
	.OpMode = SENSOR_OPMODE_CONTINUOUS,
	.Freq = 50000,
	.Scale = 4,
	.FltrFreq = 0,
	.Inter = 1,
	.IntPol = DEVINTR_POL_LOW,
	.IntHandler = NULL,
	.bFifoEn = false,
};

static const GyroSensorCfg_t s_GyroCfg = {
	.DevAddr = 0,
	.OpMode = SENSOR_OPMODE_CONTINUOUS,
	.Freq = 100000,
	.Sensitivity = 250,
	.FltrFreq = 0,
	.Inter = 1,
	.IntPol = DEVINTR_POL_LOW,
	.bFifoEn = false,
};

// The sensor bases expect zeroed objects, as the static ones of an application
static AgLsm6dsv s_Default;
static AgLsm6dsv s_16x(LSM6DSV_MODEL_16X);
static AgLsm6dsv s_32x(LSM6DSV_MODEL_32X);
static AgLsm6dsv s_80x(LSM6DSV_MODEL_80X);
static AgLsm6dsv s_320x(LSM6DSV_MODEL_320X);
static AgLsm6dsv s_Bad32x(LSM6DSV_MODEL_32X);
static AgLsm6dsv s_Bad320x(LSM6DSV_MODEL_320X);
static AgLsm6dsv s_Stuck;
static AgLsm6dsv s_NoInt(LSM6DSV_MODEL_320X);

// Full scale by full scale: ask, actual, code, mg per LSB of the ST documents
typedef struct {
	uint16_t Ask;
	uint16_t Actual;
	uint8_t Code;
	double Mg;
} ScaleCase_t;

static void CheckLowScale(AgLsm6dsv &Ag, Lsm6dsvModel &M, const ScaleCase_t &C)
{
	AccelSensor *pa = &Ag;
	AccelSensorData_t acc;

	CHECK(pa->Scale(C.Ask) == C.Actual);
	CHECK(pa->Scale() == C.Actual);
	CHECK((M.Reg[LSM6DSV_CTRL8_REG] & LSM6DSV_CTRL8_FS_XL_MASK) == C.Code);
	CHECK((M.Reg[LSM6DSV_CTRL1_REG] & 0xF) != 0);
	M.Accel(LSM6DSV_OUTX_L_A_REG, LSM6DSV_STATUS_XLDA, 10000, -20000, 32767);
	CHECK(Ag.UpdateData() == true);
	CHECK(M.Reg[LSM6DSV_STATUS_REG] == 0);
	CHECK(Ag.Read(acc) == true);
	CHECK(Near(acc.X, 10.0 * C.Mg, 0.01 * C.Mg));
	CHECK(Near(acc.Y, -20.0 * C.Mg, 0.02 * C.Mg));
	CHECK(Near(acc.Z, 32.767 * C.Mg, 0.04 * C.Mg));
}

static void CheckHighScale(AgLsm6dsv &Ag, Lsm6dsvModel &M, const ScaleCase_t &C)
{
	AccelSensor *pa = &Ag;
	AccelSensorData_t acc;

	CHECK(pa->Scale(C.Ask) == C.Actual);
	CHECK(pa->Scale() == C.Actual);
	CHECK((M.Reg[LSM6DSV_CTRL1_XL_HG_REG] & LSM6DSV_CTRL1_XL_HG_FS_MASK) == C.Code);
	CHECK((M.Reg[LSM6DSV_CTRL1_XL_HG_REG] & LSM6DSV_CTRL1_XL_HG_ODR_MASK) != 0);
	CHECK((M.Reg[LSM6DSV_CTRL1_REG] & 0xF) == 0);

	// Low-g data must not be taken
	M.Accel(LSM6DSV_OUTX_L_A_REG, 0, 111, 222, 333);
	M.Accel(LSM6DSV_UI_OUTX_L_A_OIS_DUALC_REG, LSM6DSV_STATUS_XLHGDA, 1000, -2000, 15000);
	CHECK(Ag.UpdateData() == true);
	CHECK(M.Reg[LSM6DSV_STATUS_REG] == 0);
	CHECK(Ag.Read(acc) == true);
	CHECK(Near(acc.X, C.Mg, 0.0012 * C.Mg));
	CHECK(Near(acc.Y, -2.0 * C.Mg, 0.0025 * C.Mg));
	CHECK(Near(acc.Z, 15.0 * C.Mg, 0.016 * C.Mg));
}

static void CheckGyroScale(AgLsm6dsv &Ag, Lsm6dsvModel &M, const ScaleCase_t &C)
{
	GyroSensor *pg = &Ag;
	GyroSensorData_t gyro;

	CHECK(pg->Sensitivity(C.Ask) == C.Actual);
	CHECK((M.Reg[LSM6DSV_CTRL6_REG] & LSM6DSV_CTRL6_FS_G_MASK) == C.Code);
	M.Accel(LSM6DSV_OUTX_L_G_REG, LSM6DSV_STATUS_GDA, 1000, -1000, 28571);
	CHECK(Ag.UpdateData() == true);
	CHECK(Ag.Read(gyro) == true);
	CHECK(Near(gyro.X, C.Mg, 0.001 * C.Mg));
	CHECK(Near(gyro.Y, -C.Mg, 0.001 * C.Mg));
	CHECK(Near(gyro.Z, C.Actual, 0.001 * C.Actual));
}

static void TestI2c16x(void)
{
	// SA0 high, the driver probes 0x6A then 0x6B
	Lsm6dsvModel m(DEVINTRF_TYPE_I2C, LSM6DSV_I2C_DEV_ADDR1, false);
	AgLsm6dsv &ag = s_Default;
	AccelSensor *pa = &ag;
	GyroSensor *pg = &ag;
	AccelSensorData_t acc;
	TempSensorData_t temp;

	// MCU restarted with the sensors running
	m.Reg[LSM6DSV_CTRL1_REG] = 5;
	m.Reg[LSM6DSV_CTRL2_REG] = 6;
	CHECK(ag.Init(s_AccelCfg, &m, NULL) == true);
	CHECK(ag.DeviceAddress() == LSM6DSV_I2C_DEV_ADDR1);
	CHECK(m.Resets == 1);
	CHECK(ag.Init(s_GyroCfg, &m, NULL) == true);
	CHECK(m.Resets == 1);

	// Configuration, the sensors stay powered down until Enable
	CHECK(m.Reg[LSM6DSV_CTRL3_REG] == (LSM6DSV_CTRL3_BDU | LSM6DSV_CTRL3_IF_INC_EN));
	CHECK(m.Reg[LSM6DSV_CTRL4_REG] == (LSM6DSV_CTRL4_DRDY_MASK | LSM6DSV_CTRL4_DRDY_PULSE));
	CHECK(m.Reg[LSM6DSV_IF_CFG_REG] == LSM6DSV_IF_CFG_INT_ACTIVE_LOW);
	CHECK(m.Reg[LSM6DSV_INT1_CTRL_REG] == (LSM6DSV_INT1_CTRL_DRDY_XL_EN | LSM6DSV_INT1_CTRL_DRDY_G_EN));
	CHECK(m.Reg[LSM6DSV_INT2_CTRL_REG] == 0);
	CHECK(m.Reg[LSM6DSV_CTRL1_REG] == 0 && m.Reg[LSM6DSV_CTRL2_REG] == 0);
	CHECK(m.Reg[LSM6DSV_CTRL9_REG] == 0);

	// Closest rate
	CHECK(pa->SamplingFrequency() == 60000);
	CHECK(pg->SamplingFrequency() == 120000);
	CHECK(ag.Enable() == true);
	CHECK(m.Reg[LSM6DSV_CTRL1_REG] == 5 && m.Reg[LSM6DSV_CTRL2_REG] == 6);

	const struct {
		uint32_t Ask, Freq;
		uint8_t Code;
	} rate[] = {
		{ 0, 7500, 2 }, { 11249, 7500, 2 }, { 11250, 15000, 3 }, { 30000, 30000, 4 }, { 60000, 60000, 5 },
		{ 240000, 240000, 7 }, { 500000, 480000, 8 }, { 1000000, 960000, 9 }, { 1920000, 1920000, 10 },
		{ 3840000, 3840000, 11 }, { 7680000, 7680000, 12 }, { 4000000000U, 7680000, 12 }, { 120000, 120000, 6 },
	};

	for (auto &r : rate)
	{
		CHECK(pa->SamplingFrequency(r.Ask) == r.Freq);
		CHECK(pa->SamplingFrequency() == r.Freq);
		CHECK(m.Reg[LSM6DSV_CTRL1_REG] == r.Code);
		CHECK(pg->SamplingFrequency(r.Ask) == r.Freq);
		CHECK(m.Reg[LSM6DSV_CTRL2_REG] == r.Code);
	}

	// Filter: fraction of the rate, kept over a rate change, full scale kept
	CHECK(pa->Scale(8) == 8);
	CHECK(pa->FilterFreq(12000) == 12000);
	CHECK(m.Reg[LSM6DSV_CTRL8_REG] == ((1 << 5) | 2));
	CHECK(m.Reg[LSM6DSV_CTRL9_REG] == LSM6DSV_CTRL9_LPF2_XL_EN);
	CHECK(pa->FilterFreq(1000000) == 30000);
	CHECK(m.Reg[LSM6DSV_CTRL8_REG] == 2);
	CHECK(pa->FilterFreq(1) == 150);
	CHECK(m.Reg[LSM6DSV_CTRL8_REG] == ((7 << 5) | 2));
	CHECK(pa->FilterFreq(12000) == 12000);
	CHECK(pa->SamplingFrequency(240000) == 240000);
	CHECK(pa->FilterFreq() == 12000);
	CHECK(m.Reg[LSM6DSV_CTRL8_REG] == ((2 << 5) | 2));
	CHECK(pa->FilterFreq(0) == 0);
	CHECK(m.Reg[LSM6DSV_CTRL9_REG] == 0);

	// Event, temperature
	ag.SetEvtHandler(EvtHandler);
	m.Set16(LSM6DSV_OUT_TEMP_L_REG, -256 * 30);
	m.Accel(LSM6DSV_OUTX_L_A_REG, LSM6DSV_STATUS_XLDA | LSM6DSV_STATUS_TDA, 4096, 0, 0);
	ag.IntHandler();
	CHECK(s_Events == 1);
	ag.Read(acc);
	CHECK(Near(acc.X, 1.0, 1e-5) && Near(acc.Temp, -5.0, 1e-5));
	ag.Read(temp);
	CHECK(temp.Temperature == -500);
	ag.IntHandler();
	CHECK(s_Events == 1);

	// Disable keeps the configuration, a rate change then waits for Enable
	ag.Disable();
	CHECK(m.Reg[LSM6DSV_CTRL1_REG] == 0 && m.Reg[LSM6DSV_CTRL2_REG] == 0);
	CHECK(pa->SamplingFrequency(480000) == 480000);
	CHECK(m.Reg[LSM6DSV_CTRL1_REG] == 0);
	CHECK(ag.Enable() == true);
	CHECK(m.Reg[LSM6DSV_CTRL1_REG] == 8);

	// Pull-up of the auxiliary bus keeps the interrupt polarity
	CHECK(ag.AuxPullUp(true) == true);
	CHECK(m.Reg[LSM6DSV_IF_CFG_REG] == (LSM6DSV_IF_CFG_INT_ACTIVE_LOW | LSM6DSV_IF_CFG_SHUB_PU_EN));
	CHECK(ag.AuxPullUp(false) == true);
	CHECK(m.Reg[LSM6DSV_IF_CFG_REG] == LSM6DSV_IF_CFG_INT_ACTIVE_LOW);
}

static const ScaleCase_t s_Gyro[] = {
	{ 250, 250, 1, 8.75 }, { 300, 500, 2, 17.5 }, { 1000, 1000, 3, 35 }, { 2000, 2000, 4, 70 },
};

static void TestLowG(AgLsm6dsv &Ag, int Min)
{
	Lsm6dsvModel m(DEVINTRF_TYPE_SPI, 0, false);
	static const ScaleCase_t scale2[] = {
		{ 0, 2, 0, 0.061 }, { 2, 2, 0, 0.061 }, { 3, 4, 1, 0.122 }, { 8, 8, 2, 0.244 }, { 16, 16, 3, 0.488 },
		{ 320, 16, 3, 0.488 }, { 2, 2, 0, 0.061 },
	};
	static const ScaleCase_t scale4[] = {
		{ 0, 4, 0, 0.122 }, { 4, 4, 0, 0.122 }, { 5, 8, 1, 0.244 }, { 16, 16, 2, 0.488 }, { 17, 32, 3, 0.976 },
		{ 320, 32, 3, 0.976 }, { 4, 4, 0, 0.122 },
	};

	CHECK(Ag.Init(s_AccelCfg, &m, NULL) == true);
	CHECK(Ag.Init(s_GyroCfg, &m, NULL) == true);
	CHECK(Ag.Enable() == true);
	for (int i = 0; i < 7; i++)
	{
		CheckLowScale(Ag, m, Min == 2 ? scale2[i] : scale4[i]);
	}
	CheckGyroScale(Ag, m, { 0, 125, 0, 4.375 });
	for (auto &g : s_Gyro)
	{
		CheckGyroScale(Ag, m, g);
	}
	CheckGyroScale(Ag, m, { 2001, 4000, 0xC, 140 });
}

static void TestHighG(AgLsm6dsv &Ag, const ScaleCase_t *pHigh, int NbHigh)
{
	Lsm6dsvModel m(DEVINTRF_TYPE_SPI, 1, true);
	AccelSensor *pa = &Ag;
	AccelSensorCfg_t cfg = s_AccelCfg;
	AccelSensorData_t acc;
	static const ScaleCase_t low[] = {
		{ 2, 2, 0, 0.061 }, { 4, 4, 1, 0.122 }, { 8, 8, 2, 0.244 }, { 16, 16, 3, 0.488 },
	};

	// MCU restarted with the sensors running
	m.Reg[LSM6DSV_CTRL1_XL_HG_REG] = LSM6DSV_CTRL1_XL_HG_REGOUT_EN | (3 << LSM6DSV_CTRL1_XL_HG_ODR_POS);
	cfg.DevAddr = 1;
	cfg.Inter = 2;
	cfg.IntPol = DEVINTR_POL_HIGH;
	cfg.FltrFreq = 6000;
	CHECK(Ag.Init(cfg, &m, NULL) == true);
	CHECK(m.Reg[LSM6DSV_IF_CFG_REG] == 0);
	CHECK(m.Reg[LSM6DSV_INT1_CTRL_REG] == 0);
	CHECK(m.Reg[LSM6DSV_INT2_CTRL_REG] == (LSM6DSV_INT2_CTRL_DRDY_XL_EN | LSM6DSV_INT2_CTRL_DRDY_G_EN));
	CHECK(m.Reg[LSM6DSV_CTRL7_REG] == LSM6DSV_CTRL7_INT2_DRDY_XL_HG);
	CHECK(Ag.Init(s_GyroCfg, &m, NULL) == true);

	// Full scale chosen while powered down, nothing starts
	CHECK(pa->Scale(pHigh[0].Ask) == pHigh[0].Actual);
	CHECK((m.Reg[LSM6DSV_CTRL1_XL_HG_REG] & LSM6DSV_CTRL1_XL_HG_ODR_MASK) == 0 && m.Reg[LSM6DSV_CTRL1_REG] == 0);
	// 50 Hz asked for, 480 Hz is the lowest rate, no filter
	CHECK(pa->SamplingFrequency() == 480000);
	CHECK(pa->FilterFreq() == 0);
	CHECK(pa->Scale(2) == 2);
	CHECK(pa->SamplingFrequency() == 60000);
	CHECK(pa->FilterFreq() == 6000);

	CHECK(Ag.Enable() == true);
	for (auto &l : low)
	{
		CheckLowScale(Ag, m, l);
	}
	CHECK(m.BothTime == 0);
	for (int i = 0; i < NbHigh; i++)
	{
		CheckHighScale(Ag, m, pHigh[i]);
	}
	// The new channel runs 300 us before the other one stops
	CHECK(m.BothTime >= 300);

	// Rates of the high-g channel
	const struct {
		uint32_t Ask, Freq;
		uint8_t Code;
	} rate[] = {
		{ 480000, 480000, 3 }, { 1000000, 960000, 4 }, { 1920000, 1920000, 5 }, { 3840000, 3840000, 6 },
		{ 9000000, 7680000, 7 }, { 100000, 480000, 3 },
	};
	uint8_t fs = m.Reg[LSM6DSV_CTRL1_XL_HG_REG] & LSM6DSV_CTRL1_XL_HG_FS_MASK;

	for (auto &r : rate)
	{
		CHECK(pa->SamplingFrequency(r.Ask) == r.Freq);
		CHECK(m.Reg[LSM6DSV_CTRL1_XL_HG_REG] == (LSM6DSV_CTRL1_XL_HG_REGOUT_EN | (r.Code << 3) | fs));
	}

	// Low-g flag alone is not new data, gyroscope data still goes through
	m.Accel(LSM6DSV_OUTX_L_A_REG, LSM6DSV_STATUS_XLDA, 1, 2, 3);
	CHECK(Ag.UpdateData() == false);
	m.Reg[LSM6DSV_STATUS_REG] = 0;
	for (auto &g : s_Gyro)
	{
		CheckGyroScale(Ag, m, g);
	}
	// No 125 dps
	CheckGyroScale(Ag, m, { 0, 250, 1, 8.75 });
	CheckGyroScale(Ag, m, { 4000, 4000, 5, 140 });

	Ag.Disable();
	CHECK(m.Reg[LSM6DSV_CTRL1_XL_HG_REG] == fs);
	CHECK(Ag.Enable() == true);
	CHECK(m.Reg[LSM6DSV_CTRL1_XL_HG_REG] == (LSM6DSV_CTRL1_XL_HG_REGOUT_EN | (3 << 3) | fs));

	// Back to the low-g channel, the rate asked for is found again
	m.BothTime = 0;
	CheckLowScale(Ag, m, low[1]);
	CHECK(m.BothTime >= 300);
	CHECK((m.Reg[LSM6DSV_CTRL1_XL_HG_REG] & LSM6DSV_CTRL1_XL_HG_ODR_MASK) == 0);
	CHECK(pa->SamplingFrequency() == 120000);

	// A calibration follows the full scale, offset included
	const float gain[3][3] = { { 2, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
	const float offset[3] = { 0, 0, 0 };

	pa->SetCalibration(gain, offset);
	CHECK(pa->Scale(pHigh[NbHigh - 1].Ask) == pHigh[NbHigh - 1].Actual);
	m.Accel(LSM6DSV_UI_OUTX_L_A_OIS_DUALC_REG, LSM6DSV_STATUS_XLHGDA, 1000, 1000, 0);
	CHECK(Ag.UpdateData() == true);
	Ag.Read(acc);
	CHECK(Near(acc.X, 2 * pHigh[NbHigh - 1].Mg, 0.01 * pHigh[NbHigh - 1].Mg));
	CHECK(Near(acc.Y, pHigh[NbHigh - 1].Mg, 0.01 * pHigh[NbHigh - 1].Mg));
}

static void TestFailures(void)
{
	// WHO_AM_I of another model, nothing is written
	Lsm6dsvModel hg(DEVINTRF_TYPE_SPI, 0, true);
	Lsm6dsvModel lg(DEVINTRF_TYPE_SPI, 0, false);

	CHECK(s_Bad32x.Init(s_AccelCfg, &hg, NULL) == false);
	CHECK(hg.Writes == 0 && hg.Resets == 0);
	CHECK(s_Bad320x.Init(s_AccelCfg, &lg, NULL) == false);
	CHECK(lg.Writes == 0 && lg.Resets == 0);
	CHECK(s_Bad320x.Init(s_AccelCfg, NULL, NULL) == false);

	// Reset that does not end
	Lsm6dsvModel st(DEVINTRF_TYPE_SPI, 0, false);

	st.StuckReset = true;
	CHECK(s_Stuck.Init(s_AccelCfg, &st, NULL) == false);
	CHECK(s_Stuck.Valid() == false);

	// No interrupt requested
	Lsm6dsvModel n(DEVINTRF_TYPE_SPI, 0, true);
	AccelSensorCfg_t cfg = s_AccelCfg;

	cfg.Inter = 0;
	CHECK(s_NoInt.Init(cfg, &n, NULL) == true);
	CHECK(n.Reg[LSM6DSV_CTRL4_REG] == LSM6DSV_CTRL4_DRDY_MASK);
	CHECK(n.Reg[LSM6DSV_IF_CFG_REG] == 0 && n.Reg[LSM6DSV_CTRL7_REG] == 0);
	CHECK(n.Reg[LSM6DSV_INT1_CTRL_REG] == 0 && n.Reg[LSM6DSV_INT2_CTRL_REG] == 0);
}

int main()
{
	static const ScaleCase_t hg80[] = { { 17, 32, 0, 0.976 }, { 33, 64, 1, 1.952 }, { 65, 80, 2, 3.904 }, { 320, 80, 2, 3.904 } };
	static const ScaleCase_t hg320[] = { { 32, 32, 0, 0.976 }, { 64, 64, 1, 1.952 }, { 80, 128, 2, 3.904 },
										 { 256, 256, 3, 7.808 }, { 1000, 320, 4, 10.417 } };

	TestI2c16x();
	TestLowG(s_16x, 2);
	TestLowG(s_32x, 4);
	TestHighG(s_80x, hg80, 4);
	TestHighG(s_320x, hg320, 5);
	TestFailures();

	printf("LSM6DSV family driver model: %d checks, %d failures\n", s_Checks, s_Fail);

	return s_Fail != 0;
}
