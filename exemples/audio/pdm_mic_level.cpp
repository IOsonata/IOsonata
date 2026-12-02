// SPDX-License-Identifier: MIT
#include <stdio.h>
#include "coredev/uart.h"
#include "coredev/interrupt.h"
#include "stddev.h"
#include "board.h"
#include "coredev/pdm.h"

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


static void MicEvent(PdmDev_t *pDev, DEVINTRF_EVT Evt);

static const IOPinCfg_t s_Pins[] = PDM_PINS;
alignas(4) static uint8_t s_Samples[CFIFO_TOTAL_MEMSIZE(8, 256)];
static PdmDev_t s_Mic;
static volatile bool s_Overrun;
static const PdmCfg_t s_Config = {
	.pPins = s_Pins,
	.NbPins = 2,
	.Freq = PDM_CLOCK_HZ,
	.SmplMode = PDM_SAMPLE_EDGE,
	.OpMode = PDM_OPMODE_MONO_LEFT,
	.bIntEn = true,
	.IntPrio = IRQ_PRIO_NORMAL,
	.EvtHandler = MicEvent,
	.pFifoMem = s_Samples,
	.FifoMemSize = sizeof(s_Samples),
	.FifoBlkSize = 256,
};

static void MicEvent(PdmDev_t *pDev, DEVINTRF_EVT Evt)
{
	if (Evt == DEVINTRF_EVT_RX_FIFO_FULL)
	{
		s_Overrun = true;
	}
}

int main()
{
	uint16_t *block;
	int blocks = 0;
	int peak = 0;
	int magnitude;
	int i;

#ifdef UART_RETARGET
	if (s_Uart.Init(s_UartCfg) == false)
	{
		while (1);
	}

	UARTRetargetEnable(s_Uart, STDOUT_FILENO);
	setvbuf(stdout, NULL, _IONBF, 0);
#endif

	if (!PdmInit(&s_Mic, &s_Config) || !PdmStart(&s_Mic))
	{
		puts("PDM initialization failed");
		return 1;
	}
	printf("PDM microphone, clock %lu Hz\r\n", (unsigned long)s_Mic.CfgData.Freq);
	while (!s_Overrun)
	{
		block = PdmGetSamples(&s_Mic);
		if (!block)
		{
			__WFE();
			continue;
		}
		for (i = 0; i < s_Mic.NbSamples; i++)
		{
			magnitude = (int16_t)block[i];
			if (magnitude < 0)
			{
				magnitude = -magnitude;
			}
			if (magnitude > peak)
			{
				peak = magnitude;
			}
		}
		if (++blocks == 32)
		{
			printf("PCM peak %d / 32768\r\n", peak);
			peak = 0;
			blocks = 0;
		}
	}
	PdmPowerOff(&s_Mic);
	puts("PDM capture overrun");
	return 1;
}
