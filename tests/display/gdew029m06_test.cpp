// SPDX-License-Identifier: MIT
#include <algorithm>
#include <array>
#include <cassert>
#include <cstdarg>
#include <cstdio>
#include <string>
#include <vector>
#include "display/display_gdew029m06.h"
#include "iopinctrl.h"

static bool s_Data;
static bool s_Ready = true;
static unsigned s_Polls;
// Commands are bytes, command parameters have bit 8 set, and 0x200 marks reset.
static std::vector<unsigned> s_Trace;
static unsigned s_ReadyReads;
static unsigned s_BusyReads;
static std::string s_Log;

static void CaptureTrace(const char *format, ...)
{
	char line[96];
	va_list args;
	int len;

	va_start(args, format);
	len = vsnprintf(line, sizeof(line), format, args);
	va_end(args);
	assert(len > 0 && len < (int)sizeof(line));
	s_Log.append(line, len);
}

void IOPinConfig(int, int, int, IOPINDIR, IOPINRES, IOPINTYPE) {}
void IOPinSet(int, int Pin) { if (!Pin) { s_Data = true; } }
void IOPinClear(int, int Pin) { if (!Pin) { s_Data = false; }
	if (Pin == 1) { s_Trace.push_back(0x200); } }
int IOPinRead(int, int Pin)
{
	assert(Pin == 2);
	s_Polls++;
	if (s_ReadyReads) { --s_ReadyReads; return 1; }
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
	unsigned RefreshReadyReads = 0;
	unsigned RefreshBusyReads = 12;
	bool Power = false;
	bool Sleep = false;

	operator DevIntrf_t *() override { return &vDev; }
	uint32_t Rate(uint32_t) override { return 4000000; }
	uint32_t Rate() override { return 4000000; }
	bool StartTx(uint32_t Addr) override
	{
		assert(Addr == 0 && !vSelected);
		vSelected = true;
		return true;
	}
	void StopTx() override
	{
		assert(vSelected);
		vSelected = false;
	}
	int Tx(uint32_t Addr, const uint8_t *pData, int Len) override
	{
		int len;

		if (!StartTx(Addr)) { return 0; }
		len = TxData(pData, Len);
		StopTx();
		return len;
	}
	int TxData(const uint8_t *pData, int Len) override
	{
		assert(vSelected && Len > 0);
		if (s_Data && Len == 1) { s_Trace.push_back(0x100 | *pData); }
		if (!s_Data)
		{
			assert(Len == 1);
			vCmd = *pData;
			s_Trace.push_back(vCmd);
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
				s_ReadyReads = RefreshReadyReads;
				s_BusyReads = RefreshBusyReads;
			}
		}
		else if (vCmd == 0x10) { Previous.insert(Previous.end(), pData, pData + Len); }
		else if (vCmd == 0x13) { Current.insert(Current.end(), pData, pData + Len); }
		else if (vCmd == 0x00) { assert(Len == 1 && *pData == 0x1f); }
		else if (vCmd == 0x61) { assert(Len == 3 && pData[0] == 0x80 && pData[1] == 0x01 && pData[2] == 0x28); }
		else if (vCmd == 0x50) { assert(Len == 1 && (*pData == 0x97 || *pData == 0xf7)); }
		else if (vCmd == 0x07) { assert(!Power && *pData == 0xa5); Sleep = true; }
		return Len;
	}

private:
	bool vSelected = false;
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
	s_Ready = false;
	assert(!panel.Init(cfg, &bus));
	assert(s_Polls == 1000 && panel.BusyTimedOut() && panel.FailedCommand() == 0x02);
	assert(!bus.Power && !bus.Sleep && bus.Refreshes == 0);
	s_Ready = true;
	panel.SetTraceHandler(CaptureTrace);
	s_Trace.clear();
	assert(panel.Enable());
	assert(bus.Power && !panel.BusyTimedOut());
	assert(s_Log.find("RST low 10 ms then high 10 ms: BUSY=1 then 1") != std::string::npos);
	assert(s_Log.find("SPI cmd=0x50 1/1, param=0xf7 1/1") != std::string::npos);
	assert((s_Trace == std::vector<unsigned>{
		0x200, 0x50, 0x1f7, 0x02, 0x71, 0x07, 0x1a5,
		0x200, 0x200, 0x200, 0x04, 0x71, 0x00, 0x11f, 0x61, 0x50, 0x197, 0x71}));
	s_Trace.clear();
	assert(panel.Enable() && s_Trace.empty());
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
	s_Trace.clear();
	assert(panel.Enable());
	assert((s_Trace == std::vector<unsigned>{
		0x200, 0x200, 0x200, 0x04, 0x71, 0x00, 0x11f, 0x61, 0x50, 0x197, 0x71}));
	bus.RefreshBusyReads = 0;
	s_Log.clear();
	assert(!panel.Update() && bus.Refreshes == 2);
	assert(panel.BusyTimedOut() && panel.FailedCommand() == 0x12);
	assert(!panel.RefreshBusySeen() && !bus.Power);
	assert(s_Log.find("Previous plane: 4736 white bytes sent") != std::string::npos);
	assert(s_Log.find("SPI cmd=0x13 1/1, data=4736/4736 bytes") != std::string::npos);
	assert(s_Log.find("cmd=0x12 timeout after 1000 status polls, BUSY=1") != std::string::npos);
	assert(std::count(s_Log.begin(), s_Log.end(), '\n') < 30);
	assert(std::all_of(bus.Previous.begin(), bus.Previous.end(), [](uint8_t b) { return b == 255; }));

	bus.RefreshReadyReads = 25;
	bus.RefreshBusyReads = 2;
	assert(panel.Enable() && panel.Update() && bus.Refreshes == 3);
	assert(panel.RefreshBusySeen() && !panel.BusyTimedOut());
	assert(s_Log.find("cmd=0x12 BUSY=0 sample=26") != std::string::npos);
	assert(s_Log.find("cmd=0x12 BUSY=1 sample=28") != std::string::npos);
	bus.Fail = 0x13;
	assert(!panel.Update() && !bus.Power && bus.Refreshes == 3);
	assert(panel.FailedCommand() == 0x13 && !panel.BusyTimedOut());
	bus.Fail = -1;
	assert(panel.Enable() && panel.Update());
	panel.SetTraceHandler(nullptr);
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
