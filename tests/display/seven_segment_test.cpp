// SPDX-License-Identifier: MIT
// Check segment wiring at the STMPE1600 registers, including shared XSHUT pins.
#include <cassert>
#include <cstring>
#include "display/display_x_nucleo_53l0a1.h"

class ExpanderBus : public DeviceIntrf {
public:
	DevIntrf_t Dev = {};
	uint8_t Reg[2][0x18] = {};
	bool ShortWrite = false;
	operator DevIntrf_t *() override { return &Dev; }
	uint32_t Rate() override { return 100000; }
	uint32_t Rate(uint32_t) override { return Rate(); }

	int Read(uint32_t Addr, const uint8_t *pReg, int Len, uint8_t *pData, int Size) override
	{
		assert(Addr >= 0x42 && Addr <= 0x43 && Len == 1 && Size == 1);
		assert(*pReg == 1 || *pReg == 0x13 || *pReg == 0x15);
		*pData = Reg[Addr - 0x42][*pReg];
		return 1;
	}

	int Write(uint32_t Addr, const uint8_t *pReg, int Len, const uint8_t *pData, int Size) override
	{
		uint8_t *reg = Reg[Addr - 0x42] + *pReg;

		assert(Addr >= 0x42 && Addr <= 0x43 && Len == 1 && Size == 2);
		assert(*pReg == 0x12 || *pReg == 0x14);
		assert((reg[1] & 0xc0) == (pData[1] & 0xc0));
		if (ShortWrite)
		{
			reg[0] = pData[0];
			return 1;
		}
		memcpy(reg, pData, Size);
		return Size;
	}

	// Return lit pins in physical expander order e,f,g,a,d,b,c.
	int Digit(int Col) const
	{
		const uint8_t *reg = &Reg[Col < 2][0x12];
		unsigned latch = reg[0] | ((unsigned)reg[1] << 8);

		return (~latch >> (7 * (Col % 2))) & 0x7f;
	}
};

// This shield has no MCU display pins.
void IOPinSet(int, int) { assert(false); }
void IOPinClear(int, int) { assert(false); }

int main()
{
	ExpanderBus bus;
	DisplayXnucleo53l0a1 panel;
	DisplayCfg_t cfg = {};
	const int digits[] = {0x7b, 0x60, 0x3d, 0x7c, 0x66, 0x5e, 0x5f, 0x68, 0x7f, 0x7e};
	int i;

	cfg.DevAddr = 0x42;
	bus.Reg[0][1] = 0x16;
	assert(!panel.Init(cfg, &bus));
	bus.Reg[1][1] = 0x16;
	bus.Reg[0][0x13] = 0x80;
	bus.Reg[0][0x15] = 0x40;
	bus.Reg[1][0x13] = 0x40;
	bus.Reg[1][0x15] = 0x80;
	assert(panel.Init(cfg, &bus));
	assert(panel.Width() == 4 && panel.Height() == 1 && panel.Type() == DISPL_TYPE_ALPHA);
	for (i = 0; i < 2; i++)
	{
		assert(bus.Reg[i][0x14] == 0xff && (bus.Reg[i][0x15] & 0x3f) == 0x3f);
	}
	for (i = 0; i < 10; i++)
	{
		assert(panel.ShowNumber(i));
		assert(bus.Digit(0) == 0 && bus.Digit(1) == 0 && bus.Digit(2) == 0);
		assert(bus.Digit(3) == digits[i]);
	}
	assert(panel.ShowNumber(1234));
	assert(!panel.ShowNumber(10000));
	for (i = 0; i < 4; i++)
	{
		assert(bus.Digit(i) == digits[i + 1]);
	}
	assert(panel.Fill('-'));
	for (i = 0; i < 4; i++)
	{
		assert(bus.Digit(i) == 4);
	}
	panel.Disable();
	assert(panel.ShowNumber(180));
	assert(bus.Digit(3) == 0);
	assert(panel.Enable());
	assert(bus.Digit(0) == 0 && bus.Digit(1) == digits[1] && bus.Digit(2) == digits[8] && bus.Digit(3) == digits[0]);
	panel.SetCursor(2, 0);
	panel.printf("%u", 97U);
	assert(bus.Digit(2) == digits[9] && bus.Digit(3) == digits[7]);

	bus.Reg[0][0x13] ^= 0xc0;	// Another sensor owner changed the latch.
	bus.ShortWrite = true;
	assert(!panel.ShowNumber(42));
	bus.ShortWrite = false;
	assert(panel.ShowNumber(42));
	assert(bus.Digit(2) == digits[4] && bus.Digit(3) == digits[2]);
	panel.Reset();
	assert(panel.Valid() && bus.Digit(3) == 0);
}
