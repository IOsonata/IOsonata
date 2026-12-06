// SPDX-License-Identifier: MIT
#include <stdarg.h>
#include "board.h"
#include "coredev/spi.h"
#include "coredev/uart.h"
#include "syslog.h"
#include "display/display_gdew029m06.h"
#include "iopinctrl.h"
#include "idelay.h"

static void PanelTrace(const char *pFormat, ...)
{
	va_list args;

	va_start(args, pFormat);
	SysLogVPrintf(SysLogGet(), pFormat, args);
	va_end(args);
}

static void ShowFailure(unsigned Count)
{
	for (;;)
	{
		IOPinSet(STATUS_LED_PORT, STATUS_LED_PIN);
		msDelay(1200);
		for (unsigned i = 0; i < Count; ++i)
		{
			IOPinClear(STATUS_LED_PORT, STATUS_LED_PIN);
			msDelay(200);
			IOPinSet(STATUS_LED_PORT, STATUS_LED_PIN);
			msDelay(200);
		}
	}
}

int main()
{
	static const IOPinCfg_t uartPins[] = {
		{0, UART_RX_PIN, IOPINOP_FUNC1, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL},
		{0, UART_TX_PIN, IOPINOP_FUNC1, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
	};
	alignas(4) static uint8_t txMem[CFIFO_MEMSIZE(1024)];
	static const UARTCfg_t uartCfg = {
		.DevNo = 0, .pIOPinMap = uartPins, .NbIOPins = 2, .Rate = 1000000,
		.DataBits = 8, .Parity = UART_PARITY_NONE, .StopBits = 1,
		.FlowControl = UART_FLWCTRL_NONE, .bIntMode = true, .IntPrio = 6,
		.bFifoBlocking = true, .TxMemSize = sizeof(txMem), .pTxMem = txMem, .bDMAMode = true,
	};
	static UARTDev_t uart;
	alignas(4) static uint8_t logMem[SYSLOG_MEMSIZE(4, 96)];
	static const SysLogCfg_t logCfg = {logMem, sizeof(logMem), 96, true};
	static const IOPinCfg_t spiPins[] = SPI_PINS;
	static const IOPinCfg_t panelPins[] = EPD_PINS;
	static const SPICfg_t spiCfg = {
		.DevNo = SPI_DEVNO, .Phy = SPIPHY_NORMAL, .Mode = SPIMODE_MASTER,
		.pIOPinMap = spiPins, .NbIOPins = sizeof(spiPins) / sizeof(spiPins[0]),
		.Rate = 4000000, .DataSize = 8, .MaxRetry = 5, .BitOrder = SPIDATABIT_MSB,
		.DataPhase = SPIDATAPHASE_FIRST_CLK, .ClkPol = SPICLKPOL_HIGH,
		.ChipSel = SPICSEL_AUTO, .bDmaEn = true, .bIntEn = false, .IntPrio = 6,
	};
	static uint8_t frame[EpdGDEW029M06::FrameBytes];
	static const DisplayCfg_t panelCfg = {
		.DevAddr = 0, .pPins = panelPins, .NbPins = sizeof(panelPins) / sizeof(panelPins[0]),
		.Width = EpdGDEW029M06::NativeWidth, .Height = EpdGDEW029M06::NativeHeight,
		.PixelSize = 1, .Orient = DISPL_ORIENT_LANDSCAPE, .pFrameBuffer = frame,
	};
	static SPI spi;
	static EpdGDEW029M06 panel;
	SysLog_t *log = SysLogGet();
	const IOPinCfg_t &busy = panelPins[2];
	unsigned page = 0;
	unsigned inkBytes;

	IOPinConfig(STATUS_LED_PORT, STATUS_LED_PIN, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL);
	IOPinClear(STATUS_LED_PORT, STATUS_LED_PIN);
	if (!UARTInit(&uart, &uartCfg) || !SysLogInitNoTimer(log, &logCfg, &uart.DevIntrf, 0, 0))
	{
		ShowFailure(4);
	}
	SysLogPrintf(log, "FlexEInkDemo: UART0 TX P0.%02u, 1000000 baud\r\n", unsigned(UART_TX_PIN));
	IOPinConfig(BUTTON_PORT, BUTTON_PIN, IOPINOP_GPIO, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL);
	if (!spi.Init(spiCfg))
	{
		SysLogPrintf(log, "SPI%u init failed\r\n", unsigned(SPI_DEVNO));
		ShowFailure(1);
	}
	SysLogPrintf(log, "SPI%u ready, %lu Hz. Initializing M06 panel\r\n",
			unsigned(SPI_DEVNO), (unsigned long)spi.Rate());
	SysLogPrintf(log, "SCK=P%d.%02d MOSI=P%d.%02d ECS=P%d.%02d DC=P%d.%02d RST=P%d.%02d BUSY=P%d.%02d\r\n",
				 spiPins[SPI_SCK_IOPIN_IDX].PortNo, spiPins[SPI_SCK_IOPIN_IDX].PinNo,
				 spiPins[SPI_MOSI_IOPIN_IDX].PortNo, spiPins[SPI_MOSI_IOPIN_IDX].PinNo,
				 spiPins[SPI_CS_IOPIN_IDX].PortNo, spiPins[SPI_CS_IOPIN_IDX].PinNo,
				 panelPins[0].PortNo, panelPins[0].PinNo, panelPins[1].PortNo, panelPins[1].PinNo,
				 busy.PortNo, busy.PinNo);
	panel.SetTraceHandler(PanelTrace);
	if (!panel.Init(panelCfg, &spi))
	{
		SysLogPrintf(log, "Panel init failed: %s cmd=0x%02x BUSY=%d\r\n",
				panel.BusyTimedOut() ? "BUSY timeout" : "SPI write",
				(unsigned)panel.FailedCommand(), IOPinRead(busy.PortNo, busy.PinNo));
		ShowFailure(2);
	}
	SysLogPrintf(log, "Panel init complete, BUSY=%d\r\n", IOPinRead(busy.PortNo, busy.PinNo));
	for (;;)
	{
		IOPinClear(STATUS_LED_PORT, STATUS_LED_PIN);
		panel.Clear();
		panel.SetCursor(4, 6);
		panel.printf("IOsonata flex e-paper\r\n  Page %u", ++page);
		for (unsigned i = 0; i < 8; i++)
		{
			panel.Fill(4 + i * 36, 48, 32, 48, (i + page) & 1U);
		}
		inkBytes = 0;
		for (uint8_t pixels : frame)
		{
			if (pixels != 0xff)
			{
				++inkBytes;
			}
		}
		SysLogPrintf(log, "Page %u: starting refresh, %u/%u frame bytes contain ink\r\n",
					 page, inkBytes, unsigned(sizeof(frame)));
		if (!panel.Enable())
		{
			SysLogPrintf(log, "Panel wake failed: %s cmd=0x%02x BUSY=%d\r\n",
					panel.BusyTimedOut() ? "BUSY timeout" : "SPI write",
					(unsigned)panel.FailedCommand(), IOPinRead(busy.PortNo, busy.PinNo));
			ShowFailure(2);
		}
		if (!panel.Update())
		{
			SysLogPrintf(log, "Refresh failed: %s cmd=0x%02x BUSY=%d, refresh BUSY seen=%u\r\n",
					panel.BusyTimedOut() ? "BUSY timeout" : "SPI write",
					(unsigned)panel.FailedCommand(), IOPinRead(busy.PortNo, busy.PinNo),
					unsigned(panel.RefreshBusySeen()));
			ShowFailure(3);
		}
		panel.Disable();
		if (panel.FailedCommand() >= 0)
		{
			SysLogPrintf(log, "Sleep failed: %s cmd=0x%02x BUSY=%d\r\n",
					panel.BusyTimedOut() ? "BUSY timeout" : "SPI write",
					(unsigned)panel.FailedCommand(), IOPinRead(busy.PortNo, busy.PinNo));
			ShowFailure(3);
		}
		SysLogPrintf(log, "Page %u: refresh complete, BUSY went low=%u. Press BUTTON1\r\n",
				page, unsigned(panel.RefreshBusySeen()));
		IOPinSet(STATUS_LED_PORT, STATUS_LED_PIN);
		while (IOPinRead(BUTTON_PORT, BUTTON_PIN)) { msDelay(20); }
		while (!IOPinRead(BUTTON_PORT, BUTTON_PIN)) { msDelay(20); }
	}
}
