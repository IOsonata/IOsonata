// SPDX-License-Identifier: MIT
#ifndef DISPLAY_TN0181_H
#define DISPLAY_TN0181_H

#include "display/display.h"

// TN0181ANVNANN serial monochrome panel. Supply an 8192-byte framebuffer,
// 256 x 256 pixels, stride 32, and output GPIOs in SCS, RST, VCOM order.
// SPI uses mode 0, 8 bits, LSB first, manual CS and synchronous transfers.
// Draw in foreground. Call Service with a free-running microsecond timestamp
// at least every 50 ms, including while the image is stationary.
class LcdTN0181 : public DisplayDotMatrix {
public:
	bool Init(const DisplayCfg_t &Cfg, DeviceIntrf * const pIntrf) override;
	bool Enable() override;
	void Disable() override;
	void Reset() override;
	void Backlight(bool) override {}
	void Clear() override;
	void SetPixel(uint16_t X, uint16_t Y, uint32_t Color) override;
	void Fill(uint16_t X, uint16_t Y, uint16_t W, uint16_t H, uint32_t Color) override;
	void BitBlt(uint16_t X, uint16_t Y, uint16_t W, uint16_t H, uint8_t *pMem) override;
	void Orientation(DISPL_ORIENT Orient) override;
	using DisplayDotMatrix::Orientation;
	bool SetFont(const FontDesc_t *pFont) override;
	// Maintain VCOM and send up to eight dirty rows. A short write is retried
	// on the next call. Returns true once all changed rows have been sent.
	bool Service(uint32_t NowUs);

protected:
	void Print(const char *pStr, uint32_t Color) override;

private:
	void NewLine();
	bool WriteRows(unsigned First, unsigned End, bool Blank);
	uint8_t *vFrame = nullptr;
	unsigned vFirst = 256;
	unsigned vEnd = 0;
	uint32_t vEdge = 0;
	bool vEnabled = false;
	bool vFirstEdge = false;
	bool vHigh = false;
};

#endif
