// SPDX-License-Identifier: MIT
#include <algorithm>
#include <array>
#include <cassert>
#include <vector>
#include "display/display_gdew029m06.h"
#include "iopinctrl.h"

static bool s_Data;
static bool s_Ready = true;
static unsigned s_Polls;
static unsigned s_ResetPulses;
static unsigned s_BusyReads;
void IOPinConfig(int, int, int, IOPINDIR, IOPINRES, IOPINTYPE) {}
void IOPinSet(int, int Pin) { if (!Pin) { s_Data = true; } }
void IOPinClear(int, int Pin) { if (!Pin) { s_Data = false; }
	if (Pin == 1) { ++s_ResetPulses; } }
int IOPinRead(int, int Pin)
{
	assert(Pin == 2);
	s_Polls++;
	if (s_BusyReads) { --s_BusyReads; return 0; }
	return s_Ready;
}

class PanelBus : public DeviceIntrf {
public:
	std::vector<uint8_t> Current;
	std::vector<uint8_t> Previous;
	std::vector<uint8_t> Shown;
	unsigned Refreshes = 0;
	int Fail = -1;
	bool Power = false;
	bool Sleep = false;

	operator DevIntrf_t *() override { return &vDev; }
	uint32_t Rate(uint32_t) override { return 4000000; }
	uint32_t Rate() override { return 4000000; }
	int Tx(uint32_t Addr, const uint8_t *pData, int Len) override
	{
		assert(Addr == 0 && Len > 0);
		if (!s_Data)
		{
			assert(Len == 1);
			vCmd = *pData;
			if (vCmd == 0x00) { assert(Power); }
			if (vCmd == Fail) { return 0; }
			if (vCmd == 0x04) { Power = true; Sleep = false; }
			if (vCmd == 0x02) { Power = false; }
			if (vCmd == 0x10) { Previous.clear(); }
			if (vCmd == 0x13) { Current.clear(); }
			if (vCmd == 0x12)
			{
				assert(Power && Current.size() == EpdGDEW029M06::FrameBytes);
				assert(Previous.size() == Current.size());
				Shown = Current;
				Refreshes++;
				if (Refreshes == 1) { s_BusyReads = 12; }
			}
		}
		else if (vCmd == 0x10) { Previous.insert(Previous.end(), pData, pData + Len); }
		else if (vCmd == 0x13) { Current.insert(Current.end(), pData, pData + Len); }
		else if (vCmd == 0x00) { assert(Len == 1 && *pData == 0x1f); }
		else if (vCmd == 0x50) { assert(Len == 1 && *pData == 0x97); }
		else if (vCmd == 0x07) { assert(!Power && *pData == 0xa5); Sleep = true; }
		return Len;
	}

private:
	DevIntrf_t vDev{};
	uint8_t vCmd = 0;
};

int main()
{
	const IOPinCfg_t pins[] = {{.PinNo = 0}, {.PinNo = 1}, {.PinNo = 2}};
	std::array<uint8_t, EpdGDEW029M06::FrameBytes> frame;
	DisplayCfg_t cfg = {.DevAddr = 0, .pPins = pins, .NbPins = 3, .Width = 128, .Height = 296,
						.PixelSize = 1, .Orient = DISPL_ORIENT_PORTRAIT, .pFrameBuffer = frame.data()};
	EpdGDEW029M06 panel;
	PanelBus bus;
	uint8_t bits[] = {0xa0, 0x80, 0x40, 0x00};

	assert(!panel.Update() && !panel.Enable());
	assert(!panel.Init(cfg, nullptr));
	cfg.PixelSize = 2;
	assert(!panel.Init(cfg, &bus));
	cfg.PixelSize = 1;
	assert(panel.Init(cfg, &bus));
	assert(s_ResetPulses == 3 && bus.Power);
	assert(panel.Width() == 128 && panel.Height() == 296);
	assert(std::all_of(frame.begin(), frame.end(), [](uint8_t b) { return b == 255; }));
	panel.BitBlt(0, 0, 9, 2, bits);
	assert(frame[0] == 0x5f && frame[1] == 0x7f && frame[16] == 0xbf);
	panel.Fill(127, 295, 65535, 65535, 1);
	assert(frame.back() == 0xfe);
	assert(bus.Refreshes == 0 && panel.Update());
	assert(panel.RefreshBusySeen());
	assert(!bus.Power && bus.Current == bus.Previous && bus.Shown == bus.Current);
	panel.Clear();
	panel.Orientation(DISPL_ORIENT_LANDSCAPE);
	assert(panel.Width() == 296 && panel.Height() == 128);
	panel.SetPixel(0, 0, 1);
	assert(frame[15] == 0xfe);
	panel.Orientation(DISPL_ORIENT_LANDSCAPE_INV);
	panel.SetPixel(0, 0, 1);
	assert(frame[295 * 16] == 0x7f);
	panel.Orientation(DISPL_ORIENT_PORTRAIT_INV);
	panel.SetPixel(0, 0, 1);
	assert(frame.back() == 0xfe);
	panel.Clear();
	panel.printf("IOsonata");
	assert(std::any_of(frame.begin(), frame.end(), [](uint8_t b) { return b != 255; }));
	panel.Disable();
	assert(bus.Sleep && !panel.Update());
	assert(panel.Enable() && panel.Update() && bus.Refreshes == 2);
	assert(!panel.RefreshBusySeen());
	bus.Fail = 0x13;
	assert(!panel.Update() && !bus.Power && bus.Refreshes == 2);
	assert(panel.FailedCommand() == 0x13 && !panel.BusyTimedOut());
	bus.Fail = -1;
	assert(panel.Enable() && panel.Update());
	s_Ready = false;
	s_Polls = 0;
	panel.Reset();
	assert(!panel.Valid() && s_Polls == 2000 && panel.FailedCommand() == 0x04);
	assert(panel.BusyTimedOut());
	s_Ready = true;
	bus.Fail = 0x04;
	assert(!panel.Enable() && panel.FailedCommand() == 0x04 && !panel.BusyTimedOut());
	bus.Fail = -1;
	assert(panel.Enable() && panel.Update() && !panel.BusyTimedOut());
}
