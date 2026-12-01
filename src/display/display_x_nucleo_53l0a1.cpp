// SPDX-License-Identifier: MIT
// Copyright (c) 2026, I-SYST inc.
#include "display/display_x_nucleo_53l0a1.h"

#define STMPE1600_CHIP_ID_MSB	0x01
#define STMPE1600_GPSR			0x12
#define STMPE1600_GPDR			0x14
#define DISPLAY_PIN_MASK		0x3fff

// UM2047, figure 4. Each group of seven expander pins drives e,f,g,a,d,b,c.
static uint8_t ShieldSegments(uint8_t Glyph)
{
	static const uint8_t pin[] = {3, 5, 6, 4, 0, 1, 2};
	uint8_t pins = 0;
	int i;

	for (i = 0; i < 7; i++)
	{
		if (Glyph & (1U << i))
		{
			pins |= 1U << pin[i];
		}
	}
	return pins;
}

// Preserve IO14 and IO15 (sensor control) in both the latch and direction.
bool DisplayXnucleo53l0a1::WritePins(uint32_t Addr, uint8_t Reg, uint16_t Values)
{
	uint8_t highReg = Reg + 1;
	uint8_t data[2];

	if (Interface()->Read(Addr, &highReg, 1, &data[1], 1) != 1)
	{
		return false;
	}
	data[0] = (uint8_t)Values;
	data[1] = (data[1] & 0xc0U) | ((Values >> 8) & 0x3fU);
	return Interface()->Write(Addr, &Reg, 1, data, sizeof(data)) == sizeof(data);
}

bool DisplayXnucleo53l0a1::WriteDigits(const uint8_t *pDigits)
{
	uint16_t pins;
	int pos;

	for (pos = 0; pos < 4; pos += 2)
	{
		pins = 0;
		if (pDigits)
		{
			pins = ShieldSegments(pDigits[pos]) | (ShieldSegments(pDigits[pos + 1]) << 7);
		}
		if (!WritePins(DeviceAddress() + (pos == 0), STMPE1600_GPSR, pins ^ DISPLAY_PIN_MASK))
		{
			return false;
		}
	}
	return true;
}

bool DisplayXnucleo53l0a1::Init(const DisplayCfg_t &Cfg, DeviceIntrf *pIntrf)
{
	uint8_t reg = STMPE1600_CHIP_ID_MSB;
	uint8_t id;
	uint32_t addr;

	Valid(false);
	if (!pIntrf || Cfg.DevAddr >= 0x7f)
	{
		Interface(nullptr);
		return false;
	}
	vCfg = Cfg;
	Interface(pIntrf);
	DeviceAddress(Cfg.DevAddr);
	for (addr = Cfg.DevAddr; addr <= Cfg.DevAddr + 1; addr++)
	{
		if (pIntrf->Read(addr, &reg, 1, &id, 1) != 1 || id != 0x16)
		{
			return false;
		}
	}
	// Load the off level before changing any pin to output.
	if (!WriteDigits(nullptr) ||
		!WritePins(Cfg.DevAddr, STMPE1600_GPDR, DISPLAY_PIN_MASK) ||
		!WritePins(Cfg.DevAddr + 1, STMPE1600_GPDR, DISPLAY_PIN_MASK))
	{
		return false;
	}
	memset(vDigits, 0, sizeof(vDigits));
	SetCursor(0, 0);
	Valid(true);
	Valid(Enable());
	return Valid();
}

void DisplayXnucleo53l0a1::Reset()
{
	if (Interface())
	{
		Init(vCfg, Interface());
	}
}
