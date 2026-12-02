// SPDX-License-Identifier: MIT
#include <cassert>
#include <cstdio>
#include "sensors/accel_mma8652fc.h"
#include "thingy52_mock.h"

uint64_t g_DelayUs;
static AccelMma8652fc s_Accel;

class MmaBus : public MockIntrf {
public:
	int Write(uint32_t Addr, const uint8_t *pCmd, int CmdLen, const uint8_t *pData, int Len) override
	{
		int count = MockIntrf::Write(Addr, pCmd, CmdLen, pData, Len);

		assert(Addr == 0x1d);
		if (*pCmd == 0x2b && count && *pData == 0x40)
		{
			Reg[0x2b] = 0;
			Reg[0x2a] = 0;
		}
		if (*pCmd == 0x0e)
		{
			assert(!(Reg[0x2a] & 1));
		}
		return count;
	}
};

int main()
{
	MmaBus bus;
	AccelSensorCfg_t cfg = {};
	AccelSensorData_t data;
	AccelSensorRawData_t raw;

	cfg.DevAddr = 0x1d;
	cfg.OpMode = SENSOR_OPMODE_CONTINUOUS;
	cfg.Freq = 50000;
	cfg.Scale = 2;
	assert(!s_Accel.Init(cfg, &bus, NULL));
	bus.Reg[0x0d] = 0x4a;
	bus.FailWrite = 0x2b;
	assert(!s_Accel.Init(cfg, &bus, NULL));
	bus.FailWrite = -1;
	assert(s_Accel.Init(cfg, &bus, NULL));
	assert(bus.Reg[0x2a] == 0x21 && bus.Reg[0x0e] == 0);
	assert(!s_Accel.UpdateData());
	bus.Reg[0] = 8;
	bus.Reg[1] = 0x40;
	bus.Reg[3] = 0xc0;
	bus.Reg[5] = 0x80;
	assert(s_Accel.UpdateData() && s_Accel.Read(data));
	assert(data.X == 1 && data.Y == -1 && data.Z == -2);
	bus.Reg[1] = 0;
	bus.ShortRead = 1;
	assert(!s_Accel.UpdateData() && s_Accel.Read(data) && data.X == 1);
	bus.ShortRead = -1;
	assert(s_Accel.Scale(7) == 8 && bus.Reg[0x0e] == 2 && bus.Reg[0x2a] == 0x21);
	assert(s_Accel.UpdateData() && s_Accel.Read(raw) && raw.GFactor == 8.0f / 2048);
	assert(s_Accel.Read(data) && data.Y == -4 && data.Z == -8);
	assert(s_Accel.SamplingFrequency(3906) == 1563);
	assert(s_Accel.SamplingFrequency(3907) == 6250);
	assert(s_Accel.SamplingFrequency(UINT32_MAX) == 800000 && bus.Reg[0x2a] == 1);
	bus.FailWrite = 0x0e;
	assert(s_Accel.Scale(2) == 0 && s_Accel.Scale() == 8 && bus.Reg[0x2a] == 1);
	s_Accel.PowerOff();
	assert(!s_Accel.UpdateData() && bus.Reg[0x2a] == 0);
	assert(s_Accel.Enable() && bus.Reg[0x2a] == 1);
	s_Accel.Reset();
	assert(!s_Accel.Valid() && !s_Accel.UpdateData());
	puts("MMA8652FC register and XYZ tests passed");
}
