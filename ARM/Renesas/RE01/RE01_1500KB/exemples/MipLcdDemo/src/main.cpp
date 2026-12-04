// SPDX-License-Identifier: MIT
// EK-RE01 1500KB serial MIP LCD example. SW3 inverts the checkerboard.
#include "coredev/spi.h"
#include "coredev/system_core_clock.h"
#include "coredev/timer.h"
#include "coredev/uart.h"
#include "idelay.h"
#include "iopinctrl.h"
#include "board.h"

McuOsc_t g_McuOsc = {
	{OSC_TYPE_RC, 32000000, 20, 0}, {OSC_TYPE_RC, 32768, 20, 0},
	false, 0, 32000000
};

static const IOPinCfg_t s_SpiPins[] = {
	{LCD_PORT, LCD_SCK, LCD_SPI_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
	{LCD_PORT, LCD_MISO, LCD_SPI_PINOP, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
	{LCD_PORT, LCD_MOSI, LCD_SPI_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}
};
static const SPICfg_t s_SpiCfg = {
	.DevNo = LCD_SPI_DEVNO, .Phy = SPIPHY_NORMAL, .Mode = SPIMODE_MASTER,
	.pIOPinMap = s_SpiPins, .NbIOPins = 3, .Rate = 400000, .DataSize = 8,
	.BitOrder = SPIDATABIT_LSB, .DataPhase = SPIDATAPHASE_FIRST_CLK,
	.ClkPol = SPICLKPOL_HIGH, .ChipSel = SPICSEL_MAN
};
static const IOPinCfg_t s_UartPins[] = {
	{UART_PORT, UART_RX, UART_PINOP, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL},
	{UART_PORT, UART_TX, UART_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}
};
static const UARTCfg_t s_UartCfg = {
	.DevNo = UART_DEVNO, .pIOPinMap = s_UartPins, .NbIOPins = 2,
	.Rate = 1000000, .DataBits = 8, .Parity = UART_PARITY_NONE,
	.StopBits = 1, .FlowControl = UART_FLWCTRL_NONE, .bFifoBlocking = true
};
static const IOPinCfg_t s_ControlPins[] = {
	{LCD_PORT, LCD_SCS, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
	{LCD_PORT, LCD_RST, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
	{LCD_PORT, LCD_VCOM, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
	{SW3_PORT, SW3_PIN, IOPINOP_GPIO, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL}
};
static const TimerCfg_t s_TimerCfg = {
	.DevNo = 0, .ClkSrc = TIMER_CLKSRC_DEFAULT, .Freq = 32768, .IntPrio = 1
};
static const unsigned s_PixelBytes = 256 / 8;
static const unsigned s_TrailerBytes = 4;

enum LcdPattern { LcdClear, LcdChecks, LcdInverted };

static void Print(UARTDev_t *pUart, const char *pText)
{
	uint8_t ch;

	while (*pText)
	{
		ch = (uint8_t)*pText++;
		if (UARTTx(pUart, &ch, 1) == 0)
		{
			usDelay(12);
			if (UARTTx(pUart, &ch, 1) == 0)
			{
				return;
			}
		}
	}
}

static bool WriteRows(SPIDev_t *pSpi, LcdPattern Pattern, unsigned First, unsigned End)
{
	uint8_t line[1 + s_PixelBytes + s_TrailerBytes] = {};
	unsigned row;
	unsigned col;
	bool white;
	bool ok = true;

	if (!SPIStartTx(pSpi, 0))
	{
		return false;
	}
	IOPinSet(LCD_PORT, LCD_SCS);
	usDelay(5);
	for (row = First; row < End; row++)
	{
		// SPI sends bit 0 of the row address first. Each square is 16 pixels.
		line[0] = (uint8_t)row;
		if (Pattern != LcdClear)
		{
			for (col = 0; col < s_PixelBytes; col++)
			{
				white = ((row / 16 + col / 2) & 1U) != 0;
				line[1 + col] = (white != (Pattern == LcdInverted)) ? 0xff : 0;
			}
		}
		if (SPITxData(pSpi, line, sizeof(line)) != sizeof(line))
		{
			ok = false;
			break;
		}
	}
	SPIStopTx(pSpi);
	usDelay(5);
	IOPinClear(LCD_PORT, LCD_SCS);
	usDelay(12);
	return ok;
}

int main()
{
	static UARTDev_t uart;
	static SPIDev_t spi;
	static TimerDev_t timer;
	LcdPattern requested = LcdChecks;
	LcdPattern sent = LcdClear;
	bool pressed = false;
	bool prevSample = false;
	bool sample;
	unsigned row = 0;
	uint32_t lastSample;
	uint32_t edge;
	uint32_t elapsed;

	if (!UARTInit(&uart, &s_UartCfg))
	{
		return 1;
	}
	Print(&uart, "MipLcdDemo (400 kHz SPI)\r\n");
	IOPinClear(LCD_PORT, LCD_SCS);
	IOPinClear(LCD_PORT, LCD_VCOM);
	IOPinSet(LCD_PORT, LCD_RST);
	IOPinCfg(s_ControlPins, sizeof(s_ControlPins) / sizeof(s_ControlPins[0]));
	if (!SPIInit(&spi, &s_SpiCfg) || !TimerInit(&timer, &s_TimerCfg))
	{
		Print(&uart, "SPI or timer initialization failed\r\n");
		return 1;
	}

	// Kyocera power-on sequence: clear all rows with RST high and VCOM low.
	msDelay(5);
	if (!WriteRows(&spi, LcdClear, 0, 256))
	{
		Print(&uart, "LCD clear transfer failed\r\n");
		return 1;
	}
	// Allow t2 after the final clear clocks before enabling the display.
	msDelay(10);
	IOPinClear(LCD_PORT, LCD_RST);
	msDelay(2);
	IOPinSet(LCD_PORT, LCD_VCOM);
	edge = TimerGetMicrosecond(&timer);
	lastSample = edge;

	for (;;)
	{
		elapsed = TimerGetMicrosecond(&timer) - edge;
		if (elapsed >= 500000U)
		{
			msDelay(1);
			IOPinToggle(LCD_PORT, LCD_VCOM);
			edge = TimerGetMicrosecond(&timer);
			elapsed = 0;
		}
		if (row < 256 && elapsed >= 5000U && elapsed < 490000U)
		{
			if (WriteRows(&spi, requested, row, row + 8))
			{
				row += 8;
				if (row == 256)
				{
					sent = requested;
					Print(&uart, sent == LcdChecks ? "Pattern 0 sent\r\n" : "Pattern 1 sent\r\n");
				}
			}
			else
			{
				Print(&uart, "LCD pattern transfer failed\r\n");
				msDelay(1);
			}
		}
		if ((uint32_t)(TimerGetMicrosecond(&timer) - lastSample) < 10000U)
		{
			if (row == 256) { msDelay(1); }
			continue;
		}
		lastSample = TimerGetMicrosecond(&timer);
		sample = IOPinRead(SW3_PORT, SW3_PIN) == 0;
		if (sample == prevSample && sample != pressed)
		{
			pressed = sample;
			if (pressed)
			{
				requested = requested == LcdChecks ? LcdInverted : LcdChecks;
				row = 0;
			}
		}
		prevSample = sample;
	}
}
