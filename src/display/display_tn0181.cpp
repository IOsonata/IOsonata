// SPDX-License-Identifier: MIT
#include <string.h>
#include "display/display_tn0181.h"
#include "idelay.h"
#include "iopinctrl.h"

enum { SCS, RST, VCOM, PIN_COUNT };

bool LcdTN0181::Init(const DisplayCfg_t &Cfg, DeviceIntrf * const pIntrf)
{
	DevIntrf_t *bus;
	int i;

	if (vEnabled || !pIntrf ||
		!Cfg.pFrameBuffer || Cfg.Width != 256 || Cfg.Height != 256 ||
		Cfg.PixelSize != 1 || Cfg.Stride != 32 || !Cfg.pPins || Cfg.NbPins != PIN_COUNT ||
		(unsigned)Cfg.Orient > DISPL_ORIENT_LANDSCAPE_INV)
	{
		return false;
	}
	bus = *pIntrf;
	if (!bus || bus->Type != DEVINTRF_TYPE_SPI || bus->bIntEn || bus->bDma)
	{
		return false;
	}
	for (i = 0; i < PIN_COUNT; i++)
	{
		if (Cfg.pPins[i].PortNo < 0 || Cfg.pPins[i].PinNo < 0 ||
			Cfg.pPins[i].PinOp != IOPINOP_GPIO || Cfg.pPins[i].PinDir != IOPINDIR_OUTPUT)
		{
			return false;
		}
	}
	Interface(pIntrf);
	DeviceAddress(Cfg.DevAddr);
	vCfg = Cfg;
	vFrame = (uint8_t *)Cfg.pFrameBuffer;
	Type(DISPL_TYPE_MATRIX);
	SetDevRes(256, 256);
	vPixelLen = 0;
	Orientation(Cfg.Orient);
	SetFont(&iFontSystem5x7);
	Clear();
	if (!Enable())
	{
		return false;
	}
	// The startup clear has already written this framebuffer to the panel.
	memset(vDirty, 0, sizeof(vDirty));
	return true;
}

bool LcdTN0181::Enable()
{
	const IOPinCfg_t *pins;

	if (vEnabled || !vFrame)
	{
		return vEnabled;
	}
	pins = vCfg.pPins;
	IOPinClear(pins[SCS].PortNo, pins[SCS].PinNo);
	IOPinClear(pins[VCOM].PortNo, pins[VCOM].PinNo);
	IOPinSet(pins[RST].PortNo, pins[RST].PinNo);
	IOPinCfg(pins, PIN_COUNT);
	msDelay(5);
	if (!WriteRows(0, 256, true))
	{
		return false;
	}
	msDelay(10);
	IOPinClear(pins[RST].PortNo, pins[RST].PinNo);
	msDelay(2);
	vFirstEdge = true;
	vEnabled = true;
	vHigh = false;
	memset(vDirty, 0xff, sizeof(vDirty));
	Valid(true);
	return true;
}

void LcdTN0181::Disable()
{
	if (vEnabled)
	{
		msDelay(1);
		IOPinClear(vCfg.pPins[VCOM].PortNo, vCfg.pPins[VCOM].PinNo);
		msDelay(10);
		IOPinSet(vCfg.pPins[RST].PortNo, vCfg.pPins[RST].PinNo);
		vEnabled = false;
		Valid(false);
	}
}

void LcdTN0181::Reset()
{
	Disable();
	Clear();
	Enable();
}

void LcdTN0181::Clear()
{
	if (vFrame)
	{
		memset(vFrame, 0, 8192);
		memset(vDirty, 0xff, sizeof(vDirty));
	}
	vCurLine = 0;
	vCurCol = 0;
}

void LcdTN0181::Orientation(DISPL_ORIENT Orient)
{
	if ((unsigned)Orient <= DISPL_ORIENT_LANDSCAPE_INV)
	{
		DisplayDotMatrix::Orientation(Orient);
		memset(vDirty, 0xff, sizeof(vDirty));
		vCurCol = 0;
		vCurLine = 0;
	}
}

void LcdTN0181::SetPixel(uint16_t X, uint16_t Y, uint32_t Color)
{
	unsigned row = Y;
	uint8_t mask = 1U << (X & 7);
	uint8_t *dst;
	uint8_t value;

	if (!vFrame || X >= 256 || Y >= 256)
	{
		return;
	}
	dst = &vFrame[32U * Y + X / 8];
	value = Color ? (*dst | mask) : (*dst & ~mask);
	if (value == *dst)
	{
		return;
	}
	*dst = value;
	switch (Orientation())
	{
		case DISPL_ORIENT_PORTRAIT: row = X; break;
		case DISPL_ORIENT_PORTRAIT_INV: row = 255 - X; break;
		case DISPL_ORIENT_LANDSCAPE_INV: row = 255 - Y; break;
		default: break;
	}
	vDirty[row / 32] |= 1UL << (row % 32);
}

void LcdTN0181::Fill(uint16_t X, uint16_t Y, uint16_t W, uint16_t H, uint32_t Color)
{
	unsigned x, y;
	for (y = Y; y < 256 && y < (unsigned)Y + H; y++)
	{
		for (x = X; x < 256 && x < (unsigned)X + W; x++)
		{
			SetPixel(x, y, Color);
		}
	}
}

void LcdTN0181::BitBlt(uint16_t X, uint16_t Y, uint16_t W, uint16_t H, uint8_t *pMem)
{
	unsigned x, y;
	unsigned stride = (W + 7U) / 8;
	if (!pMem) { return; }
	for (y = 0; y < H && Y + y < 256; y++)
	{
		for (x = 0; x < W && X + x < 256; x++)
		{
			SetPixel(X + x, Y + y, pMem[y * stride + x / 8] & (0x80U >> (x & 7)));
		}
	}
}

bool LcdTN0181::WriteRows(unsigned First, unsigned End, bool Blank)
{
	uint8_t line[1 + 32 + 4] = {};
	unsigned row, x, sx, sy;
	DISPL_ORIENT orient = Orientation();
	const IOPinCfg_t &cs = vCfg.pPins[SCS];
	bool ok = true;

	if (!vpIntrf->StartTx(DeviceAddress())) { return false; }
	IOPinSet(cs.PortNo, cs.PinNo);
	usDelay(5);
	for (row = First; row < End; row++)
	{
		line[0] = row;
		if (!Blank && orient == DISPL_ORIENT_LANDSCAPE)
		{
			memcpy(line + 1, vFrame + row * 32, 32);
		}
		else if (!Blank)
		{
			memset(line + 1, 0, 32);
			for (x = 0; x < 256; x++)
			{
				switch (orient)
				{
					case DISPL_ORIENT_PORTRAIT: sx = row; sy = 255 - x; break;
					case DISPL_ORIENT_PORTRAIT_INV: sx = 255 - row; sy = x; break;
					default: sx = 255 - x; sy = 255 - row; break;
				}
				if (vFrame[sy * 32 + sx / 8] & (1U << (sx & 7)))
				{
					line[1 + x / 8] |= 1U << (x & 7);
				}
			}
		}
		if (vpIntrf->TxData(line, sizeof(line)) != sizeof(line))
		{
			ok = false;
			break;
		}
	}
	vpIntrf->StopTx();
	usDelay(5);
	IOPinClear(cs.PortNo, cs.PinNo);
	usDelay(12);
	return ok;
}

bool LcdTN0181::Service(uint32_t NowUs)
{
	uint32_t elapsed = NowUs - vEdge;
	unsigned word, first, count;
	uint32_t mask;

	if (!vEnabled) { return false; }
	if (vFirstEdge || elapsed >= 500000U)
	{
		// A previous call may have just released SCS. Allow thVCOM before
		// changing polarity, even if that transfer ran past its deadline.
		msDelay(1);
		vHigh = !vHigh;
		if (vHigh)
		{
			IOPinSet(vCfg.pPins[VCOM].PortNo, vCfg.pPins[VCOM].PinNo);
		}
		else
		{
			IOPinClear(vCfg.pPins[VCOM].PortNo, vCfg.pPins[VCOM].PinNo);
		}
		vFirstEdge = false;
		vEdge = NowUs;
		elapsed = 0;
	}
	for (word = 0; word < 8; word++)
	{
		if (!vDirty[word]) { continue; }
		// Both polarities permit rewriting. Allow 4 ms after the edge,
		// including the hold above, and leave room for the last burst.
		if (elapsed < 6000U || elapsed >= 490000U) { return false; }
		first = __builtin_ctz(vDirty[word]);
		count = 1;
		while (count < 8 && first + count < 32 &&
			   (vDirty[word] & (1UL << (first + count))))
		{
			count++;
		}
		mask = ((1UL << count) - 1U) << first;
		if (!WriteRows(word * 32 + first, word * 32 + first + count, false))
		{
			return false;
		}
		vDirty[word] &= ~mask;
		if (vDirty[word]) { return false; }
		for (word++; word < 8; word++)
		{
			if (vDirty[word]) { return false; }
		}
		break;
	}
	return true;
}

bool LcdTN0181::SetFont(const FontDesc_t *pFont)
{
	if (!pFont || !pFont->Width || !pFont->Height || !pFont->pBits ||
		(pFont->Prop & FONT_LOC_EXTERN) || (pFont->Prop & FONT_TYPE_MASK) == FONT_TYPE_GLYTH)
	{
		return false;
	}
	vpFont = pFont;
	vLineHeight = pFont->Height + 1U;
	return true;
}

void LcdTN0181::NewLine()
{
	unsigned shift = vLineHeight;
	vCurCol = 0;
	if (vCurLine + shift + vpFont->Height <= 256)
	{
		vCurLine += shift;
		return;
	}
	memmove(vFrame, vFrame + shift * 32, (256 - shift) * 32);
	memset(vFrame + (256 - shift) * 32, 0, shift * 32);
	vCurLine = 256 - shift;
	memset(vDirty, 0xff, sizeof(vDirty));
}

void LcdTN0181::Print(const char *pStr, uint32_t Color)
{
	unsigned ch, width, x, y, stride, glyphBytes, type;
	const uint8_t *bits;
	bool on;

	if (!vEnabled || !pStr || !vpFont) { return; }
	type = vpFont->Prop & FONT_TYPE_MASK;
	while (*pStr)
	{
		ch = (uint8_t)*pStr++;
		if (ch == '\r') { vCurCol = 0; continue; }
		if (ch == '\n') { NewLine(); continue; }
		if (ch < ' ' || ch > '~') { ch = '?'; }
		bits = nullptr;
		width = vpFont->Width;
		if (ch != ' ')
		{
			if (type == FONT_TYPE_VAR_WIDTH)
			{
				width = vpFont->pCharDesc[ch - '!'].Width;
				bits = vpFont->pCharDesc[ch - '!'].pBits;
			}
			else
			{
				glyphBytes = type == FONT_TYPE_FIXED_VERT ?
					width * ((vpFont->Height + 7U) / 8) : ((width + 7) / 8) * vpFont->Height;
				bits = vpFont->pBits + (ch - '!') * glyphBytes;
			}
		}
		if (vCurCol + width > 256 || vCurLine + vpFont->Height > 256) { NewLine(); }
		stride = (width + 7) / 8;
		for (y = 0; y < vpFont->Height; y++)
		{
			for (x = 0; x <= width; x++)
			{
				on = false;
				if (bits && x < width)
				{
					on = type == FONT_TYPE_FIXED_VERT ?
						(bits[y / 8 * width + x] & (1U << (y & 7))) :
						(bits[y * stride + x / 8] & (0x80U >> (x & 7)));
				}
				SetPixel(vCurCol + x, vCurLine + y, on ? Color : 0);
			}
		}
		vCurCol += width + 1;
	}
}
