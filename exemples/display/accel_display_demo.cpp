// SPDX-License-Identifier: MIT
#include <stdio.h>
#include "coredev/uart.h"
#include "coredev/interrupt.h"
#include "stddev.h"
#include "coredev/sdram.h"
#include "display/display.h"
#include "board.h"
#include DISPLAY_DRIVER_HEADER
#include "coredev/i2c.h"
#include "idelay.h"

#ifndef UART_BAUDRATE
#define UART_BAUDRATE 1000000
#endif

#ifdef UART_RETARGET
static const IOPinCfg_t s_UartPins[] = {
	{UART_RX_PORT, UART_RX_PIN, UART_RX_PINOP, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
	{UART_TX_PORT, UART_TX_PIN, UART_TX_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
};

alignas(4) static uint8_t s_UartTxMem[CFIFO_MEMSIZE(256)];

static const UARTCfg_t s_UartCfg = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_UartPins,
	.NbIOPins = sizeof(s_UartPins) / sizeof(IOPinCfg_t),
	.Rate = UART_BAUDRATE,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = true,
	.IntPrio = IRQ_PRIO_NORMAL,
	.EvtCB = NULL,
	.bFifoBlocking = true,
	.RxMemSize = 0,
	.pRxMem = NULL,
	.TxMemSize = sizeof(s_UartTxMem),
	.pTxMem = s_UartTxMem,
	.bDMAMode = false,
};
static UART s_Uart;
#endif

static const IOPinCfg_t s_I2cPins[] = I2C_PINS;

static const I2CCfg_t s_I2cCfg = {
	.DevNo = I2C_DEVNO,
	.Type = I2CTYPE_STANDARD,
	.Mode = I2CMODE_MASTER,
	.pIOPinMap = s_I2cPins,
	.NbIOPins = sizeof(s_I2cPins) / sizeof(IOPinCfg_t),
	.Rate = 100000,
	.MaxRetry = 1,
	.AddrType = I2CADDR_TYPE_NORMAL,
	.NbSlaveAddr = 0,
	.SlaveAddr = {0,},
	.bDmaEn = false,
	.bIntEn = false,
	.IntPrio = IRQ_PRIO_LOW,
	.EvtCB = NULL,
};

static I2C s_I2c;
static ACCEL_DRIVER s_Accel;
static const AccelSensorCfg_t s_AccelCfg = {
	.DevAddr = ACCEL_ADDR,
	.OpMode = SENSOR_OPMODE_CONTINUOUS,
	.Freq = 50000,
	.Scale = 2,
};

static const IOPinCfg_t s_SdramPins[] = SDRAM_PINS;

static const SdramCfg_t s_SdramCfg = {
	.DevNo = SDRAM_DEVNO,
	.pIOPinMap = s_SdramPins,
	.NbIOPins = sizeof(s_SdramPins) / sizeof(IOPinCfg_t),
	.Rate = SDRAM_RATE,
	.BusWidth = SDRAM_BUS_WIDTH,
	.DevWidth = SDRAM_DEV_WIDTH,
	.NbBanks = SDRAM_NB_BANKS,
	.RowBits = SDRAM_ROW_BITS,
	.ColBits = SDRAM_COL_BITS,
	.CasLatency = SDRAM_CAS_LATENCY,
	.TwrClk = SDRAM_TWR_CLK,
	.TmrdClk = SDRAM_TMRD_CLK,
	.RefreshNs = SDRAM_REFRESH_NS,
	.TrcdNs = SDRAM_TRCD_NS,
	.TrpNs = SDRAM_TRP_NS,
	.TrasNs = SDRAM_TRAS_NS,
	.TrcNs = SDRAM_TRC_NS,
	.TrfcNs = SDRAM_TRFC_NS,
	.TrrdNs = SDRAM_TRRD_NS,
	.TwrNs = SDRAM_TWR_NS,
	.TaprNs = SDRAM_TAPR_NS,
	.TsrexNs = SDRAM_TSREX_NS,
	.TxsrNs = SDRAM_TXSR_NS,
};

static Sdram s_Sdram;

static const IOPinCfg_t s_DisplayPins[] = TFT_PINS;
static const DisplayTiming_t s_DisplayTiming = DISPLAY_TIMING;

static DisplayCfg_t s_DisplayCfg = {
	.DevAddr = 0,
	.pPins = s_DisplayPins,
	.NbPins = sizeof(s_DisplayPins) / sizeof(IOPinCfg_t),
	.Stride = (uint16_t)(DISPLAY_WIDTH * DISPLAY_PIXEL_SIZE / 8),
	.Width = DISPLAY_WIDTH,
	.Height = DISPLAY_HEIGHT,
	.PixelSize = DISPLAY_PIXEL_SIZE,
	.Orient = DISPLAY_ORIENTATION,
	.pTiming = &s_DisplayTiming,
	.pFrameBuffer = NULL,
};

static DISPLAY_DRIVER s_Display;

static const uint16_t s_AxisColors[] = {0xf800, 0x07e0, 0x07ff};
static const int s_ScaleMg = 1000;

// The center tick is zero. Each half of the track spans one g.
static void DrawAxis(int Axis, int Mg)
{
	int width = s_Display.Width();
	int y = (Axis + 1) * s_Display.Height() / 4;
	int center = width / 2;
	int span = center - 24;
	int limit = Mg;
	int length;

	if (limit > s_ScaleMg)
	{
		limit = s_ScaleMg;
	}
	if (limit < -s_ScaleMg)
	{
		limit = -s_ScaleMg;
	}
	length = limit * span / s_ScaleMg;
	s_Display.Fill(24, y, 2 * span, 16, 0x2104);
	if (length < 0)
	{
		s_Display.Fill(center + length, y, -length, 16, s_AxisColors[Axis]);
	}
	else if (length > 0)
	{
		s_Display.Fill(center, y, length, 16, s_AxisColors[Axis]);
	}
	s_Display.Fill(center, y - 2, 1, 20, 0xffff);
	s_Display.Fill(24, y - 15, 90, 11, 0);
	s_Display.SetCursor(24, y - 5);
	s_Display.printf("%c  %+d mg", "XYZ"[Axis], Mg);
}

int main()
{
	AccelSensorData_t sample;
	bool missing = false;

#ifdef UART_RETARGET
	if (!s_Uart.Init(s_UartCfg))
	{
		return 1;
	}
	UARTRetargetEnable(s_Uart, STDOUT_FILENO);
	setvbuf(stdout, NULL, _IONBF, 0);
#endif
	puts("AccelDisplayDemo");
	if (!s_Sdram.Init(s_SdramCfg) ||
		s_Sdram.Size() < (uint32_t)s_DisplayCfg.Stride * s_DisplayCfg.Height)
	{
		puts("SDRAM framebuffer initialization failed");
		return 1;
	}
	s_DisplayCfg.pFrameBuffer = s_Sdram.Base();
	if (!s_Display.Init(s_DisplayCfg, NULL))
	{
		puts("LCD initialization failed");
		return 1;
	}
	s_Display.Backlight(true);
	s_Display.SetCursor(24, 20);
	s_Display.printf("Acceleration");
	if (!s_I2c.Init(s_I2cCfg) || !s_Accel.Init(s_AccelCfg, &s_I2c, NULL))
	{
		s_Display.SetCursor(24, 44);
		s_Display.printf("Accelerometer initialization failed");
		puts("Accelerometer initialization failed");
		return 1;
	}
	puts("LCD and accelerometer ready");
	while (1)
	{
		msDelay(100);
		if (s_Accel.UpdateData() && s_Accel.Read(sample))
		{
			if (missing)
			{
				s_Display.Fill(24, s_Display.Height() - 24, 120, 16, 0);
			}
			missing = false;
			DrawAxis(0, (int)(sample.X * 1000));
			DrawAxis(1, (int)(sample.Y * 1000));
			DrawAxis(2, (int)(sample.Z * 1000));
		}
		else if (!missing)
		{
			missing = true;
			s_Display.SetCursor(24, s_Display.Height() - 12);
			s_Display.printf("No new XYZ sample");
		}
	}
}
