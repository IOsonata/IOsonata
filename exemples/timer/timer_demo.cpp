/**-------------------------------------------------------------------------
@example	timer_demo.cpp


@brief	Timer class usage demo.

This example demonstrate how to use the generic timer

The fixed decimal fields use SysLog status records, avoiding printf formatting.
The results are logged with SysLog: to the UART of board.h in a Release
build (NDEBUG), to the debugger console through semihosting in a Debug build.
The Debug build needs no UART, it works on boards that only have a debug
connector. Enable semihosting in the debug probe software, for example
"arm semihosting enable" in OpenOCD. The counts and periods are also in
g_TriggerCount and g_Period for the debugger.

@author	Hoang Nguyen Hoan
@date	Sep. 7, 2017

@license

MIT License

Copyright (c) 2017, I-SYST inc., all rights reserved

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

----------------------------------------------------------------------------*/

#include <stdbool.h>
#include <stdint.h>

#include "idelay.h"
#include "coredev/timer.h"
#include "iopinctrl.h"
#include "syslog.h"

#include "board.h"

#ifndef UART_BAUDRATE
#define UART_BAUDRATE	1000000
#endif

#ifdef NDEBUG
#include "coredev/uart.h"
#else
#include "semihost_intrf.h"
#endif

//#define DEMO_C
#if defined(TIMER_DEMO_USE_C_API) && TIMER_DEMO_USE_C_API
#define DEMO_C
#endif

#ifndef TIMER_DEMO_DEVNO
#ifdef TIMER_DEVNO
#define TIMER_DEMO_DEVNO TIMER_DEVNO
#else
#define TIMER_DEMO_DEVNO 0
#endif
#endif
#ifndef TIMER_DEMO_FREQ
#ifdef TIMER_FREQ
#define TIMER_DEMO_FREQ TIMER_FREQ
#else
#define TIMER_DEMO_FREQ 0
#endif
#endif

#ifndef TIMER_DEMO_INT_PRIO
#define TIMER_DEMO_INT_PRIO 7
#endif

void TimerHandler(TimerDev_t * const pTimer, uint32_t Evt);

#ifdef MCUOSC
// Set custom board oscillator
McuOsc_t g_McuOsc = MCUOSC;
#endif

static const IOPinCfg_t s_Leds[] = LED_PINS_MAP;
static const int s_NbLeds = sizeof(s_Leds) / sizeof(IOPinCfg_t);

volatile uint64_t g_TickCount = 0;
volatile uint64_t g_Period[5] = {0,};
volatile uint32_t g_TriggerCount[4] = {0,};
// Actual accepted trigger periods, in nanoseconds; zero means not enabled.
volatile uint64_t g_TriggerPeriod[4] = {0,};
volatile bool g_TimerInitOk = false;

const static TimerCfg_t s_TimerCfg = {
	.DevNo = TIMER_DEMO_DEVNO,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = TIMER_DEMO_FREQ,
	.IntPrio = TIMER_DEMO_INT_PRIO,
	.EvtHandler = TimerHandler
};

#ifdef DEMO_C
TimerDev_t g_TimerDev;
#else
Timer g_Timer;
#endif

static uint64_t s_PreCnt[5] = {0, };

// One record per output line
#define TIMER_DEMO_LINE_LEN		128

alignas(4) static uint8_t s_LogMem[SYSLOG_MEMSIZE(8, TIMER_DEMO_LINE_LEN)];

// Keep the newest lines when the output does not take them, for example a
// Debug build started with no debugger connected.
static const SysLogCfg_t s_LogCfg = {
	.pMem = s_LogMem,
	.MemSize = sizeof(s_LogMem),
	.RecordLen = TIMER_DEMO_LINE_LEN,
	.bBlocking = false,
};

// Release output
#ifdef NDEBUG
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
	.bFifoBlocking = true,
	.TxMemSize = sizeof(s_UartTxMem),
	.pTxMem = s_UartTxMem,
	.bDMAMode = false,
};
#ifdef DEMO_C
static UARTDev_t s_Uart;
#else
static UART s_Uart;
#endif
#else
// Debug output
static Semihost s_Semihost;
#endif

void TimerHandler(TimerDev_t *pTimer, uint32_t Evt)
{
	int i;
	uint64_t c = TimerGetNanosecond(pTimer);

	for (i = 0; i < 4; i++)
	{
		if (Evt & TIMER_EVT_TRIGGER(i))
		{
			if (i < s_NbLeds)
				IOPinToggle(s_Leds[i].PortNo, s_Leds[i].PinNo);
			g_Period[i] = c - s_PreCnt[i];
			s_PreCnt[i] = c;
			g_TriggerCount[i] = g_TriggerCount[i] + 1;
		}
	}
	if (Evt & TIMER_EVT_COUNTER_OVR)
	{
		g_Period[4] = c - s_PreCnt[4];
		s_PreCnt[4] = c;
	}
	g_TickCount = c;
}

// Append the fixed demo fields without linking the printf format parser.
static int TimerDemoText(char *pLine, int Pos, const char *pText)
{
	while (*pText != 0 && Pos < TIMER_DEMO_LINE_LEN - 1)
	{
		pLine[Pos++] = *pText++;
	}
	pLine[Pos] = 0;

	return Pos;
}

static int TimerDemoNumber(char *pLine, int Pos, uint32_t Value)
{
	char digits[11];
	int pos = sizeof(digits) - 1;

	digits[pos] = 0;
	do
	{
		digits[--pos] = '0' + Value % 10U;
		Value /= 10U;
	} while (Value != 0U);

	return TimerDemoText(pLine, Pos, digits + pos);
}

// Main application entry
int main(void)
{
	// Keep trigger 1 slower than trigger 0 for timers with ordered compares.
	static const uint32_t periodsMs[] = {100, 1000, 250, 500};
	uint32_t previousCounts[4] = {0,};
	TimerDev_t *dev;
	int triggers;
	uint64_t ns;
	uint64_t period;
	uint64_t periods[4];
	bool changed;
	uint32_t state;
	char line[TIMER_DEMO_LINE_LEN];
#ifdef DEMO_C
	DevIntrf_t *logOut;
#else
	DeviceIntrf *logOut;
#endif
	int i;
	int n;

	IOPinCfg(s_Leds, s_NbLeds);

#ifdef NDEBUG
	// Release logs to the UART
#ifdef DEMO_C
	if (!UARTInit(&s_Uart, &s_UartCfg))
#else
	if (!s_Uart.Init(s_UartCfg))
#endif
	{
		while (1)
		{
			__WFE();
		}
	}
#ifdef DEMO_C
	logOut = &s_Uart.DevIntrf;
#else
	logOut = &s_Uart;
#endif
#else
	// Debug logs to the debugger console
	s_Semihost.Init();
#ifdef DEMO_C
	logOut = s_Semihost;
#else
	logOut = &s_Semihost;
#endif
#endif
#ifdef DEMO_C
	SysLogInitNoTimer(SysLogGet(), &s_LogCfg, logOut, 0, 0);
#else
	SysLogGetInstance()->Init(s_LogCfg, logOut);
#endif

#ifdef DEMO_C
	g_TimerInitOk = TimerInit(&g_TimerDev, &s_TimerCfg);
	dev = &g_TimerDev;
#else
	g_TimerInitOk = g_Timer.Init(s_TimerCfg);
	dev = g_Timer;
#endif
	if (!g_TimerInitOk)
	{
		n = TimerDemoText(line, 0, "Timer ");
		if (s_TimerCfg.DevNo < 0)
		{
			n = TimerDemoText(line, n, "-");
		}
		n = TimerDemoNumber(line, n, s_TimerCfg.DevNo < 0 ? 0U - (uint32_t)s_TimerCfg.DevNo : (uint32_t)s_TimerCfg.DevNo);
		TimerDemoText(line, n, " initialization failed");
		SysLogStatus(SysLogGet(), SYSSTATUS_FAILED, line);
		return 1;
	}

	triggers = TimerGetMaxTrigger(dev);
	if (triggers < 1)
	{
		SysLogStatus(SysLogGet(), SYSSTATUS_NOTSUPPORTED, "No timer triggers available");
		TimerDisable(dev);
		return 1;
	}
	if (triggers > 4)
	{
		triggers = 4;
	}
	for (i = 0; i < triggers; i++)
	{
		ns = (uint64_t)periodsMs[i] * 1000000ULL;
#ifdef DEMO_C
		period = nsTimerEnableTrigger(dev, i,
			ns, TIMER_TRIG_TYPE_CONTINUOUS, NULL, NULL);
#else
		period = g_Timer.EnableTimerTrigger(i,
			ns, TIMER_TRIG_TYPE_CONTINUOUS);
#endif
		g_TriggerPeriod[i] = period;
		n = TimerDemoText(line, 0, "Timer ");
		n = TimerDemoNumber(line, n, s_TimerCfg.DevNo);
		n = TimerDemoText(line, n, " trigger ");
		n = TimerDemoNumber(line, n, i);
		n = TimerDemoText(line, n, ": ");
		n = TimerDemoNumber(line, n, (uint32_t)(period / 1000000ULL));
		TimerDemoText(line, n, " ms");
		SysLogStatus(SysLogGet(), SYSSTATUS_RUNNING, line);
		if (period == 0)
		{
			for (n = 0; n < i; n++)
			{
				TimerDisableTrigger(dev, n);
			}
			TimerDisable(dev);
			return 1;
		}
	}

	while (1)
	{
		__WFE();
		changed = false;
		state = DisableInterrupt();
		for (i = 0; i < triggers; i++)
		{
			periods[i] = g_Period[i];
			if (previousCounts[i] != g_TriggerCount[i])
			{
				changed = true;
			}
			previousCounts[i] = g_TriggerCount[i];
		}
		EnableInterrupt(state);
		if (!changed)
		{
			continue;
		}
		// Build the whole line, then log it as one record
		n = TimerDemoText(line, 0, "Count = ");
		n = TimerDemoNumber(line, n, (uint32_t)TimerGetMilisecond(dev));
		n = TimerDemoText(line, n, " ms");
		for (i = 0; i < triggers; i++)
		{
			n = TimerDemoText(line, n, ", T");
			n = TimerDemoNumber(line, n, i);
			n = TimerDemoText(line, n, " = ");
			n = TimerDemoNumber(line, n, (uint32_t)(periods[i] / 1000));
			n = TimerDemoText(line, n, " us");
		}
		SysLogStatus(SysLogGet(), SYSSTATUS_RUNNING, line);
	}
}
