// SPDX-License-Identifier: MIT
#include <cassert>
#include "display/display_lcdmtrx.h"

static int s_PinSet;
static int s_PinCleared;

void IOPinConfig(int, int, int, IOPINDIR, IOPINRES, IOPINTYPE)
{
}

void IOPinSet(int, int Pin)
{
	s_PinSet = Pin;
}

void IOPinClear(int, int Pin)
{
	s_PinCleared = Pin;
}

class TestPanel : public LCDMatrix {
public:
	void Configure(const IOPinCfg_t *pPins, int NbPins)
	{
		vCfg.pPins = pPins;
		vCfg.NbPins = NbPins;
		SetDevRes(320, 480);
		vpFont = nullptr;
		SoftResets = 0;
		s_PinSet = -1;
		s_PinCleared = -1;
	}

	bool HasFont() const { return vpFont != nullptr; }
	int SoftResets;

protected:
	int Write(uint8_t *pCmd, int CmdLen, const uint8_t *, int) override
	{
		assert(CmdLen == 1 && *pCmd == LCDMTRX_CMD_SWRESET);
		SoftResets++;
		return 1;
	}
};

int main()
{
	static const IOPinCfg_t pins[] = {
		{0, 3, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
		{0, 4, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
		{0, 5, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
	};
	TestPanel panel{};

	panel.Configure(pins, 1);
	panel.Backlight(true);
	panel.Backlight(false);
	panel.Reset();
	assert(panel.HasFont());
	assert(s_PinSet == -1 && s_PinCleared == -1 && panel.SoftResets == 1);

	panel.Configure(pins, 2);
	panel.Reset();
	assert(panel.HasFont());
	assert(panel.SoftResets == 1 && s_PinSet == -1 && s_PinCleared == -1);
	panel.Backlight(true);
	panel.Backlight(false);
	assert(s_PinSet == 4 && s_PinCleared == 4);

	panel.Configure(pins, 3);
	panel.Reset();
	assert(panel.HasFont());
	assert(s_PinSet == 5 && s_PinCleared == 5 && panel.SoftResets == 0);
}
