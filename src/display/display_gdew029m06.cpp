// SPDX-License-Identifier: MIT
#include "display/display_gdew029m06.h"
#include "display/display_uc8151x.h"
#include "iopinctrl.h"
#include "idelay.h"

bool EpdGDEW029M06::Init(const DisplayCfg_t &Cfg, DeviceIntrf * const pIntrf)
{
	if (!pIntrf || !Cfg.pPins || Cfg.NbPins != 3 || !Cfg.pFrameBuffer ||
		Cfg.Width != NativeWidth || Cfg.Height != NativeHeight || Cfg.PixelSize != 1 ||
		(Cfg.Stride && Cfg.Stride != RowBytes) || (unsigned)Cfg.Orient > DISPL_ORIENT_LANDSCAPE_INV)
	{
		return false;
	}
	Disable();
	vCfg = Cfg;
	Interface(pIntrf);
	DeviceAddress(Cfg.DevAddr);
	Type(DISPL_TYPE_MATRIX);
	vpFrame = (uint8_t *)Cfg.pFrameBuffer;
	vbStartupPending = true;
	vPixelLen = 1;
	IOPinCfg(Cfg.pPins, Cfg.NbPins);
	Orientation(Cfg.Orient);
	SetFont(&iFontSystem5x7);
	Clear();
	return Enable();
}

bool EpdGDEW029M06::Command(uint8_t Cmd, const uint8_t *pData, int Len)
{
	const IOPinCfg_t &dc = vCfg.pPins[0];
	bool ok;

	IOPinClear(dc.PortNo, dc.PinNo);
	ok = vpIntrf->StartTx(DeviceAddress());
	if (ok)
	{
		ok = vpIntrf->TxData(&Cmd, 1) == 1;
		if (ok && Len)
		{
			IOPinSet(dc.PortNo, dc.PinNo);
			ok = vpIntrf->TxData(pData, Len) == Len;
		}
		vpIntrf->StopTx();
	}
	if (!ok && vFailedCommand < 0)
	{
		vFailedCommand = Cmd;
	}
	return ok;
}

bool EpdGDEW029M06::WaitReady(uint8_t Cmd)
{
	const IOPinCfg_t &busy = vCfg.pPins[2];
	const bool refresh = Cmd == UC8151X_CMD_DRF;
	unsigned i;

	for (i = 0; i < 1000; i++)
	{
		if (!Command(UC8151X_CMD_FLG))
		{
			return false;
		}
		msDelay(10);
		if (IOPinRead(busy.PortNo, busy.PinNo))
		{
			if (!refresh || vbRefreshBusySeen)
			{
				return true;
			}
		}
		else if (refresh)
		{
			vbRefreshBusySeen = true;
		}
	}
	if (vFailedCommand < 0)
	{
		vbBusyTimedOut = true;
		vFailedCommand = Cmd;
	}
	return false;
}

bool EpdGDEW029M06::DrivePower(bool On)
{
	uint8_t cmd = On ? UC8151X_CMD_PON : UC8151X_CMD_POF;

	if (On == vbPowered)
	{
		return true;
	}
	if (!Command(cmd))
	{
		return false;
	}
	// Once POWER_ON was sent, a BUSY timeout still needs a power-off attempt.
	vbPowered = true;
	if (!WaitReady(cmd))
	{
		return false;
	}
	vbPowered = On;
	return true;
}

bool EpdGDEW029M06::WriteWhitePlane()
{
	const IOPinCfg_t &dc = vCfg.pPins[0];
	uint8_t white[RowBytes * 4];
	memset(white, 0xff, sizeof(white));
	if (!Command(UC8151X_CMD_DTM1))
	{
		return false;
	}
	IOPinSet(dc.PortNo, dc.PinNo);
	for (unsigned sent = 0; sent < FrameBytes; sent += sizeof(white))
	{
		if (vpIntrf->Tx(DeviceAddress(), white, sizeof(white)) != sizeof(white))
		{
			vFailedCommand = UC8151X_CMD_DTM1;
			return false;
		}
	}
	return true;
}

void EpdGDEW029M06::ResetPin()
{
	const IOPinCfg_t &rst = vCfg.pPins[1];

	IOPinSet(rst.PortNo, rst.PinNo);
	msDelay(10);
	IOPinClear(rst.PortNo, rst.PinNo);
	msDelay(10);
	IOPinSet(rst.PortNo, rst.PinNo);
	msDelay(10);
}

void EpdGDEW029M06::Reset()
{
	uint8_t panel = 0x1f; // M06 black/white full refresh, waveform from OTP.
	uint8_t interval = 0x97;
	uint8_t sleepInterval = 0xf7;
	uint8_t sleepKey = 0xa5;
	unsigned i;

	vbPrevious = false;
	vFailedCommand = -1;
	vbBusyTimedOut = false;
	Valid(false);
	if (!vpFrame)
	{
		return;
	}
	vbPowered = false;
	if (vbStartupPending)
	{
		// The M06 starts its first wake from a known deep-sleep state.
		ResetPin();
		if (!Command(UC8151X_CMD_CDI, &sleepInterval, 1) ||
			!Command(UC8151X_CMD_POF) || !WaitReady(UC8151X_CMD_POF) ||
			!Command(UC8151X_CMD_DSLP, &sleepKey, 1))
		{
			return;
		}
		vbStartupPending = false;
	}
	for (i = 0; i < 3; ++i)
	{
		ResetPin();
		msDelay(10);
	}
	if (DrivePower(true))
	{
		msDelay(10);
		Valid(Command(UC8151X_CMD_PSR, &panel, 1) &&
			  Command(UC8151X_CMD_CDI, &interval, 1) && WaitReady(UC8151X_CMD_CDI));
	}
	if (!Valid())
	{
		DrivePower(false);
	}
}

bool EpdGDEW029M06::Enable()
{
	if (!Valid())
	{
		Reset();
	}
	return Valid();
}

void EpdGDEW029M06::Disable()
{
	uint8_t key = 0xa5;
	if (vpFrame && DrivePower(false) && Valid())
	{
		Command(UC8151X_CMD_DSLP, &key, 1);
	}
	Valid(false);
}

bool EpdGDEW029M06::Update()
{
	bool ok;
	bool poweredOff;

	if (!Valid())
	{
		return false;
	}
	vFailedCommand = -1;
	vbBusyTimedOut = false;
	vbRefreshBusySeen = false;
	ok = DrivePower(true) && (vbPrevious || WriteWhitePlane()) &&
		Command(UC8151X_CMD_DTM2, vpFrame, FrameBytes);
	if (ok && Command(UC8151X_CMD_DRF))
	{
		const IOPinCfg_t &busy = vCfg.pPins[2];
		for (unsigned i = 0; i < 10; ++i)
		{
			if (!IOPinRead(busy.PortNo, busy.PinNo))
			{
				vbRefreshBusySeen = true;
			}
			msDelay(10);
		}
		ok = WaitReady(UC8151X_CMD_DRF);
	}
	else
	{
		ok = false;
	}
	// Keep the previous-image RAM in sync for the next update.
	vbPrevious = ok && Command(UC8151X_CMD_DTM1, vpFrame, FrameBytes);
	poweredOff = DrivePower(false);
	ok = vbPrevious && poweredOff;
	Valid(ok);
	return ok;
}

void EpdGDEW029M06::Orientation(DISPL_ORIENT Orient)
{
	if ((unsigned)Orient > DISPL_ORIENT_LANDSCAPE_INV)
	{
		return;
	}
	DisplayDotMatrix::Orientation(Orient);
	if (Orient == DISPL_ORIENT_LANDSCAPE || Orient == DISPL_ORIENT_LANDSCAPE_INV)
	{
		SetDevRes(NativeHeight, NativeWidth);
	}
	else
	{
		SetDevRes(NativeWidth, NativeHeight);
	}
	vCurCol = 0;
	vCurLine = 0;
}

void EpdGDEW029M06::Clear()
{
	if (vpFrame)
	{
		memset(vpFrame, 0xff, FrameBytes);
		vCurCol = 0;
		vCurLine = 0;
	}
}

void EpdGDEW029M06::SetPixel(uint16_t X, uint16_t Y, uint32_t Color)
{
	unsigned px = X;
	unsigned py = Y;
	unsigned offset;
	uint8_t mask;

	if (!vpFrame || X >= vWidth || Y >= vHeight)
	{
		return;
	}
	switch (Orientation())
	{
		case DISPL_ORIENT_LANDSCAPE:
			px = NativeWidth - 1 - Y;
			py = X;
			break;
		case DISPL_ORIENT_PORTRAIT_INV:
			px = NativeWidth - 1 - X;
			py = NativeHeight - 1 - Y;
			break;
		case DISPL_ORIENT_LANDSCAPE_INV:
			px = Y;
			py = NativeHeight - 1 - X;
			break;
		default:
			break;
	}
	offset = py * RowBytes + px / 8;
	mask = 0x80U >> (px & 7U);
	if (Color)
	{
		vpFrame[offset] &= (uint8_t)~mask;
	}
	else
	{
		vpFrame[offset] |= mask;
	}
}

void EpdGDEW029M06::Fill(uint16_t X, uint16_t Y, uint16_t W, uint16_t H, uint32_t Color)
{
	if (!vpFrame)
	{
		return;
	}
	for (unsigned y = 0; y < H && Y + y < vHeight; y++)
	{
		for (unsigned x = 0; x < W && X + x < vWidth; x++)
		{
			SetPixel(X + x, Y + y, Color);
		}
	}
}

void EpdGDEW029M06::BitBlt(uint16_t X, uint16_t Y, uint16_t W, uint16_t H, uint8_t *pBits)
{
	unsigned stride = (W + 7U) / 8;
	if (!vpFrame || !pBits)
	{
		return;
	}
	for (unsigned y = 0; y < H && Y + y < vHeight; y++)
	{
		for (unsigned x = 0; x < W && X + x < vWidth; x++)
		{
			SetPixel(X + x, Y + y, pBits[y * stride + x / 8] & (0x80U >> (x & 7U)));
		}
	}
}

bool EpdGDEW029M06::SetFont(const FontDesc_t *pFont)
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

void EpdGDEW029M06::NewLine()
{
	vCurCol = 0;
	vCurLine += vLineHeight;
	if (vCurLine + vpFont->Height > vHeight)
	{
		vCurLine = 0;
	}
}

void EpdGDEW029M06::Print(const char *pStr, uint32_t Color)
{
	unsigned ch, width, x, y, stride, glyphBytes, type;
	const uint8_t *bits;
	bool on;

	if (!vpFrame || !pStr || !vpFont) { return; }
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
		if (vCurCol + width > vWidth) { NewLine(); }
		if (vCurLine + vpFont->Height > vHeight) { vCurLine = 0; }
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
