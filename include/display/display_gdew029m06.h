// SPDX-License-Identifier: MIT
#ifndef __DISPLAY_GDEW029M06_H__
#define __DISPLAY_GDEW029M06_H__

#include "display/display.h"

// Good Display 2.9-inch flexible monochrome panel, UC8151D, four-wire SPI.
// Native portrait dimensions. Supply a writable frame in DisplayCfg_t.
// Pins in order: D/C, RESET, BUSY (active low). DevAddr selects panel CS.
class EpdGDEW029M06 : public DisplayDotMatrix {
public:
	enum { NativeWidth = 128, NativeHeight = 296, RowBytes = 16,
		   FrameBytes = RowBytes * NativeHeight };
	// Optional synchronous diagnostics; the application supplies the output.
	typedef void (*TraceHandler)(const char *pFormat, ...);
	void SetTraceHandler(TraceHandler Handler) { vTrace = Handler; }
	bool Init(const DisplayCfg_t &Cfg, DeviceIntrf * const pIntrf) override;
	bool Enable() override;
	void Disable() override;
	void PowerOff() override { Disable(); }
	void Reset() override;
	void Backlight(bool) override {}
	void Orientation(DISPL_ORIENT Orient) override;
	using DisplayDotMatrix::Orientation;
	bool SetFont(const FontDesc_t *pFont) override;
	// Draw into MCU RAM. Nonzero color or bitmap bit means black ink.
	void Clear() override;
	void SetPixel(uint16_t X, uint16_t Y, uint32_t Color) override;
	void Fill(uint16_t X, uint16_t Y, uint16_t W, uint16_t H, uint32_t Color) override;
	void BitBlt(uint16_t X, uint16_t Y, uint16_t W, uint16_t H, uint8_t *pBits) override;
	// Apply a full OTP waveform, wait for BUSY and switch off the panel drive.
	bool Update();
	// First command that failed or timed out during the operation, or -1.
	int FailedCommand() const { return vFailedCommand; }
	bool BusyTimedOut() const { return vbBusyTimedOut; }
	bool RefreshBusySeen() const { return vbRefreshBusySeen; }

protected:
	void Print(const char *pText, uint32_t Color) override;

private:
	bool Command(uint8_t Cmd, const uint8_t *pData = nullptr, int Len = 0);
	bool WaitReady(uint8_t Cmd);
	bool DrivePower(bool On);
	void ResetPin();
	bool WriteWhitePlane();
	void NewLine();
	TraceHandler vTrace = nullptr;
	uint8_t *vpFrame = nullptr;
	bool vbStartupPending = false;
	bool vbPrevious = false;
	bool vbPowered = false;
	bool vbRefreshBusySeen = false;
	bool vbBusyTimedOut = false;
	int vFailedCommand = -1;
};

#endif
