// SPDX-License-Identifier: MIT
// Copyright (c) 2026, I-SYST inc.
#ifndef IOSONATA_DISPLAY_7SEG_H
#define IOSONATA_DISPLAY_7SEG_H

#include "display/display.h"

// One byte per digit from left to right. Bits 0..6 light segments a..g.
// A concrete display supplies the digit storage and writes the segment outputs.
class Display7Seg : public DisplayAlphNum {
public:
	bool ShowNumber(uint32_t Value);	// Unsigned decimal, blank leading digits
	bool Fill(char Ch);					// Repeat a character across the display
	void Clear() override;
	void Print(const char *pStr, uint32_t Color) override;
	bool Enable() override;
	void Disable() override;

protected:
	Display7Seg(uint8_t *pDigits, uint16_t Count);
	virtual bool WriteDigits(const uint8_t *pDigits) = 0;	// nullptr blanks every digit

private:
	bool Refresh();
	uint8_t *vpDigits;
	bool vbEnabled;
};

#endif
