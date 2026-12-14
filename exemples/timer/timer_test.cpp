/**-------------------------------------------------------------------------
@example	timer_test.cpp

@brief	TimerTest: generic test of the timers and of the Timer API.

Every timer DevNo, the low power ones first, goes through the generic Timer
API: Init, frequency set and get, Init by another Timer object refused, count
against a reference timer, single and continuous triggers, Disable, Enable
and PowerOff. sDelay(1) on the timer is then timed by a reference timer, from
the call to the return, with the timers sDelay tries before it held, so it
takes this one, and with the clock of the timer running: the time over 1 s is
the setup time of the timer. The line gives the value to put in the setup
time table of the timer driver, TimerDev_t nsSetup, the value in use plus the
difference measured. sDelay(1) is then timed by a high frequency
timer: as the first call after reset, with the low frequency clock held
running, and with every low power timer held so sDelay takes a high frequency
one. Each delay is within 2 percent. Results go to UART by default. Define
TIMER_TEST_USB_CDC for SysLog over USB CDC. Opening the terminal starts
the USB test. The last line gives the failure count.

The test uses the generic interfaces only. board.h gives the UART pins. With
TIMER_TEST_LF_CALIBRATE in board.h, the low frequency clock is calibrated
after the first call, SystemLowFreqClockCalibrate, so the timers that count it
run on the calibrated clock: for a board whose low frequency RC clock is not
accurate until it is.

@author	Hoang Nguyen Hoan
@date	Nov. 27, 2026

@license

MIT License

Copyright (c) 2026, I-SYST inc., all rights reserved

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
#include <stdarg.h>
#include <stdint.h>

#include "coredev/interrupt.h"
#include "coredev/system_core_clock.h"
#include "coredev/timer.h"
#include "coredev/uart.h"
#include "idelay.h"
#include "iopinctrl.h"
#include "semihost_intrf.h"
#include "board.h"

#ifndef UART_BAUDRATE
#define UART_BAUDRATE			1000000
#endif
#ifndef TIMER_TEST_IRQ_PRIO
#define TIMER_TEST_IRQ_PRIO		IRQ_PRIO_LOW
#endif
// UART interrupt mode is the default, DMA a choice of the board
#ifndef TIMER_TEST_UART_INT
#define TIMER_TEST_UART_INT		true
#endif
#ifndef TIMER_TEST_UART_DMA
#define TIMER_TEST_UART_DMA		false
#endif
// For a small flash, board.h can set:
// TIMER_TEST_DEVNO		: the test of this timer only, without the sDelay checks
// TIMER_TEST_SEMIHOST	: a Debug build prints to the debugger console through
//						  semihosting, without the UART driver

// Most timers held at once: the timers sDelay tries before the timer whose
// setup time is measured, and the low power timers of the sDelay check
#ifndef TIMER_TEST_MAX_HELD
#define TIMER_TEST_MAX_HELD		8
#endif
// Time the count is compared with the reference timer
#define TIMER_TEST_WINDOW_MS	200U
// Trigger period, and the triggers of a continuous trigger counted
#define TIMER_TEST_TRIG_MS		10U
#define TIMER_TEST_TRIG_CNT		10U

#ifdef TIMER_TEST_USB_CDC
#include "syslog.h"
#include "app_evt_handler.h"
#include "usb/usbd_cdc.h"

static UsbdCdc s_Cdc;
alignas(4) static uint8_t s_Rx[USB_INTRF_RXMEM_SIZE(2, USB_CTRLR_PKT_LEN_MAX(0, BULK))];
alignas(4) static uint8_t s_Tx[CFIFO_MEMSIZE(1024)];
alignas(4) static uint8_t s_Log[SYSLOG_MEMSIZE(16, 128)];
alignas(4) static uint8_t s_Events[APPEVT_HANDLER_QUE_MEMSIZE(16)];

static const UsbdCdcCfg_t s_CdcCfg = {
	.DevNo = 0,
	.bBlocking = true,
	.RxFifoMemSize = sizeof(s_Rx),
	.pRxFifoMem = s_Rx,
	.TxFifoMemSize = sizeof(s_Tx),
	.pTxFifoMem = s_Tx,
};

static const UsbCfg_t s_UsbCfg = {
	.DevNo = 0,
	.Mode = USB_MODE_DEVICE,
	.Vid = 0x1209,
	.Pid = 0x0001,
	.DevVer = 0x0100,
	.pManufacturer = "I-SYST",
	.pProduct = "IOsonata TimerTest",
	.pFuncName = "SysLog",
	.IntPrio = IRQ_PRIO_LOW,
	.DeviceClass = USB_DEVCLASS_MISC,
	.DeviceSubClass = 2,
	.DeviceProtocol = 1,
	.MaxPower = 100,
};

static const SysLogCfg_t s_LogCfg = {
	.pMem = s_Log,
	.MemSize = sizeof(s_Log),
	.RecordLen = 128,
	.bBlocking = true,
};
#else
static const IOPinCfg_t s_UartPins[] = {
	{UART_RX_PORT, UART_RX_PIN, UART_RX_PINOP, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL},
	{UART_TX_PORT, UART_TX_PIN, UART_TX_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
};

static const UARTCfg_t s_UartCfg = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_UartPins,
	.NbIOPins = sizeof(s_UartPins) / sizeof(s_UartPins[0]),
	.Rate = UART_BAUDRATE,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = TIMER_TEST_UART_INT,
	.IntPrio = TIMER_TEST_IRQ_PRIO,
	.EvtCB = nullptr,
	.bFifoBlocking = true,
	.bDMAMode = TIMER_TEST_UART_DMA,
};

#endif

static const TimerCfg_t s_TimerCfg = {
	.DevNo = 0,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 0U,			// Highest rate of the timer
	.IntPrio = TIMER_TEST_IRQ_PRIO,
	.EvtHandler = nullptr,
	.bTickInt = false,
};

#if !defined(TIMER_TEST_USB_CDC) && (!defined(TIMER_TEST_SEMIHOST) || defined(NDEBUG))
static UARTDev_t s_Uart;
static DevIntrf_t *s_pOut;		// Where TimerTestPrint sends the text
#endif
static TimerDev_t s_Timer;		// Timer under test
static TimerDev_t s_Other;		// Another Timer object for the same DevNo
static TimerDev_t s_RefTimer;	// Reference of the times
static TimerDev_t s_Held[TIMER_TEST_MAX_HELD];	// Timers held for sDelay
static volatile uint32_t s_TrigCount;
static unsigned s_Failures;
#ifdef TIMER_TEST_SDELAY_DIAGNOSTIC
static const char *s_DelayFailure;
#endif

#ifdef TIMER_TEST_USB_CDC
static bool UsbConsoleProcess(void)
{
	UsbCheckStatus();
	AppEvtHandlerExec();
	SysLogFlush(SysLogGet());
	return s_Cdc.IsPortOpen();
}

static void TimerTestPrint(const char *pFormat, ...)
{
	va_list args;

	UsbConsoleProcess();
	va_start(args, pFormat);
	SysLogVPrintf(SysLogGet(), pFormat, args);
	va_end(args);
}
#else
// As UARTprintf: the rest is sent again until 5 calls take nothing
static void TimerTestWrite(char *pText, unsigned Length)
{
#if defined(TIMER_TEST_SEMIHOST) && !defined(NDEBUG)
	pText[Length] = 0;
	(void)SemihostCall(SEMIHOST_SYS_WRITE0, pText);
#else
	int accepted;
	int retries;

	retries = 5;
	while (Length != 0U && retries > 0)
	{
		accepted = DeviceIntrfTx(s_pOut, 0, (const uint8_t *)pText, (int)Length);
		if (accepted > 0)
		{
			pText += accepted;
			Length -= (unsigned)accepted;
		}
		else
		{
			retries--;
		}
	}
#endif
}

// %s, %d, %u, %ld and %lu, without the C library formatter
static void TimerTestPrint(const char *pFormat, ...)
{
	va_list args;
	const char *pString;
	char line[97];
	char digits[11];
	unsigned used;
	unsigned count;
	unsigned long value;
	long signedValue;
	bool lng;
	bool neg;
	char ch;

	used = 0U;
	va_start(args, pFormat);
	while (*pFormat != 0)
	{
		if (used > sizeof(line) - sizeof(digits) - 1U)
		{
			TimerTestWrite(line, used);
			used = 0U;
		}
		ch = *pFormat++;
		if (ch != '%')
		{
			line[used++] = ch;
			continue;
		}
		lng = *pFormat == 'l';
		if (lng)
		{
			pFormat++;
		}
		ch = *pFormat++;
		if (ch == 's')
		{
			pString = va_arg(args, const char *);
			while (*pString != 0)
			{
				if (used == sizeof(line) - 1U)
				{
					TimerTestWrite(line, used);
					used = 0U;
				}
				line[used++] = *pString++;
			}
			continue;
		}
		neg = false;
		if (ch == 'd')
		{
			signedValue = lng ? va_arg(args, long) : (long)va_arg(args, int);
			neg = signedValue < 0;
			value = neg ? 0UL - (unsigned long)signedValue : (unsigned long)signedValue;
		}
		else
		{
			value = lng ? va_arg(args, unsigned long) : (unsigned long)va_arg(args, unsigned);
		}
		count = sizeof(digits);
		do
		{
			digits[--count] = (char)('0' + value % 10U);
			value /= 10U;
		} while (value != 0U);
		if (neg)
		{
			digits[--count] = '-';
		}
		while (count < sizeof(digits))
		{
			line[used++] = digits[count++];
		}
	}
	va_end(args);
	TimerTestWrite(line, used);
}

#endif

#ifdef TIMER_TEST_COMPACT
#define TimerTestResult(Name, Passed) TimerTestCheck(__LINE__, (Passed))
static void TimerTestCheck(unsigned Line, bool Passed)
{
	if (!Passed)
	{
		TimerTestPrint("FAIL line %u\r\n", Line);
		s_Failures++;
	}
}
#else
static void TimerTestResult(const char *pName, bool Passed)
{
	TimerTestPrint("%s: %s\r\n", pName, Passed ? "PASS" : "FAIL");
	if (!Passed)
	{
		s_Failures++;
	}
}

#endif

static void TimerTestTrigger(TimerDev_t * const pTimer, int TrigNo, void * const pContext)
{
	(void)pTimer;
	(void)TrigNo;
	(void)pContext;

	s_TrigCount = s_TrigCount + 1U;
}

// Reference of a timer: the first high frequency timer, or another timer
// when that one is under test
static int TimerTestRefDevNo(int DevNo)
{
	int hf;

	hf = TimerGetHighFreqDevNo();
	if (DevNo != hf)
	{
		return hf;
	}
	if (TimerGetHighFreqDevCount() > 1)
	{
		return hf + 1;
	}

	return TimerGetLowFreqDevCount() - 1;
}

static bool TimerTestRefInit(int DevNo)
{
#ifdef TIMER_TEST_REF_INIT
	(void)DevNo;
	return TIMER_TEST_REF_INIT(&s_RefTimer);
#else
	TimerCfg_t cfg;

	cfg = s_TimerCfg;
	cfg.DevNo = DevNo;

	return DevNo >= 0 && TimerInit(&s_RefTimer, &cfg);
#endif
}

// Count of the timer against the reference over the same time
static void TimerTestCount(int DevNo)
{
	uint32_t state;
	uint32_t refStart;
	uint32_t start;
	uint32_t refUs;
	uint32_t us;
	int ref;

	ref = TimerTestRefDevNo(DevNo);
	if (!TimerTestRefInit(ref))
	{
		TimerTestResult("Reference timer", false);
		return;
	}
	state = DisableInterrupt();
	refStart = TimerGetMicrosecond(&s_RefTimer);
	start = TimerGetMicrosecond(&s_Timer);
	EnableInterrupt(state);
	msDelay(TIMER_TEST_WINDOW_MS);
	state = DisableInterrupt();
	refUs = TimerGetMicrosecond(&s_RefTimer) - refStart;
	us = TimerGetMicrosecond(&s_Timer) - start;
	EnableInterrupt(state);
	(void)TimerPowerOff(&s_RefTimer);

#ifndef TIMER_TEST_COMPACT
	TimerTestPrint("Count %lu us, reference timer %d %lu us\r\n",
		(unsigned long)us, ref, (unsigned long)refUs);
#endif
	TimerTestResult("Count within 2 percent of the reference",
		refUs != 0U && us >= refUs - refUs / 50U && us <= refUs + refUs / 50U);
}

static void TimerTestTriggers(int DevNo)
{
	const uint32_t windowMs = TIMER_TEST_TRIG_MS * TIMER_TEST_TRIG_CNT + TIMER_TEST_TRIG_MS / 2U;
	uint64_t period;
	uint32_t state;
	uint32_t startUs;
	uint32_t elapsedUs;
	uint32_t expected;
	uint32_t count;
	int trig;

	trig = s_Timer.FindAvailTrigger != nullptr ? s_Timer.FindAvailTrigger(&s_Timer) : -1;
	TimerTestResult("Trigger available", TimerGetMaxTrigger(&s_Timer) > 0 && trig >= 0);
	if (trig < 0)
	{
		return;
	}

	s_TrigCount = 0U;
	period = nsTimerEnableTrigger(&s_Timer, trig, TIMER_TEST_TRIG_MS * 1000000ULL,
		TIMER_TRIG_TYPE_SINGLE, TimerTestTrigger, nullptr);
	msDelay(TIMER_TEST_TRIG_MS * 5U);
	count = s_TrigCount;
	TimerTestResult("Single trigger", period != 0U && count == 1U);

	if (!TimerTestRefInit(TimerTestRefDevNo(DevNo)))
	{
		TimerTestResult("Reference timer", false);
		return;
	}

	period = nsTimerEnableTrigger(&s_Timer, trig, TIMER_TEST_TRIG_MS * 1000000ULL,
		TIMER_TRIG_TYPE_CONTINUOUS, TimerTestTrigger, nullptr);
	state = DisableInterrupt();
	startUs = TimerGetMicrosecond(&s_RefTimer);
	s_TrigCount = 0U;
	EnableInterrupt(state);
	msDelay(windowMs);
	state = DisableInterrupt();
	elapsedUs = TimerGetMicrosecond(&s_RefTimer) - startUs;
	count = s_TrigCount;
	EnableInterrupt(state);
	TimerDisableTrigger(&s_Timer, trig);
	(void)TimerPowerOff(&s_RefTimer);

	// Interrupt handling adds wall time to the busy wait.
	expected = period != 0U && period <= UINT32_MAX && elapsedUs <= UINT32_MAX / 1000U ?
		elapsedUs * 1000U / (uint32_t)period : 0U;
#ifndef TIMER_TEST_COMPACT
	TimerTestPrint("Continuous trigger, period %lu us: %lu triggers in %lu us\r\n",
		(unsigned long)(period / 1000U), (unsigned long)count,
		(unsigned long)elapsedUs);
#endif
	TimerTestResult("Continuous trigger", count >= 2U && expected >= 1U &&
		count >= expected - 1U && count <= expected + 1U);
	count = s_TrigCount;
	msDelay(TIMER_TEST_TRIG_MS * 3U);
	TimerTestResult("Trigger disabled", s_TrigCount == count);
}

// Init of the timer under test by another Timer object is refused. One that
// was not refused is powered off again.
static bool TimerTestRefused(const TimerCfg_t *pCfg)
{
	s_Other = {};
	if (!TimerInit(&s_Other, pCfg))
	{
		return true;
	}
	(void)TimerPowerOff(&s_Other);

	return false;
}

#ifdef TIMER_TEST_SDELAY_DIAGNOSTIC
// Record the first failed operation. Semihosting output waits until after timing.
void TimerTestDelayFailure(const char *pOperation)
{
	if (s_DelayFailure == nullptr)
	{
		s_DelayFailure = pOperation;
	}
}
#endif

// Power off the first Count held timers
static void TimerTestRelease(int Count)
{
	int i;

	for (i = 0; i < Count; i++)
	{
		(void)TimerPowerOff(&s_Held[i]);
	}
}

// Hold the timers sDelay tries before DevNo, so it takes DevNo: the low power
// timers above it, or every low power timer and the high frequency timers
// below it. RefDevNo, the reference timer, is held already. The held timers
// are disabled, they do not count during the delay. Returns the count held,
// -1 when they cannot all be held, none is held then.
static int TimerTestHoldBefore(int DevNo, int RefDevNo)
{
	TimerCfg_t cfg;
	int lowPower;
	int first;
	int last;
	int held;
	int i;

	lowPower = TimerGetLowFreqDevCount();
	first = DevNo < lowPower ? DevNo + 1 : 0;
	last = DevNo < lowPower ? lowPower - 1 : DevNo - 1;
	cfg = s_TimerCfg;
	held = 0;
	for (i = first; i <= last; i++)
	{
		if (i == RefDevNo)
		{
			continue;
		}
		cfg.DevNo = i;
		if (held == TIMER_TEST_MAX_HELD)
		{
			TimerTestRelease(held);
			return -1;
		}
		s_Held[held] = {};
		if (!TimerInit(&s_Held[held], &cfg))
		{
			TimerTestRelease(held);
			return -1;
		}
		TimerDisable(&s_Held[held]);
		held++;
	}

	return held;
}

// sDelay(1) on DevNo from the call to the return, timed by the reference
// timer. The timers sDelay tries before DevNo are held, so it takes DevNo.
// The clock of the timer is held running, so its start time is not in the
// measure: the time over 1 s is the setup time of the timer. sDelay requests
// the low frequency clock before it tries the low power timers: it is held
// running as well for a high frequency timer, as the held low power timers
// are disabled. nsSetup is the value the timer has now.
static void TimerTestSetupTime(int DevNo, int32_t nsSetup)
{
	uint64_t start;
	uint64_t elapsed;
	int32_t diff;
	uint32_t us;
	int ref;
	int held;
	bool lowPower;
	bool lowClock;
	bool highClock;
	bool ok;

	lowPower = DevNo < TimerGetLowFreqDevCount();
	lowClock = TimerGetLowFreqDevCount() > 0 && SystemLowFreqClockEnable();
	highClock = !lowPower && SystemHighFreqClockEnable();
	ref = TimerTestRefDevNo(DevNo);
	ok = TimerTestRefInit(ref);
	held = ok ? TimerTestHoldBefore(DevNo, ref) : -1;
	if (held >= 0)
	{
#ifdef TIMER_TEST_SDELAY_DIAGNOSTIC
		s_DelayFailure = nullptr;
#endif
		start = TimerGetNanosecond(&s_RefTimer);
		ok = sDelay(1);
		elapsed = TimerGetNanosecond(&s_RefTimer) - start;
		TimerTestRelease(held);
		(void)TimerPowerOff(&s_RefTimer);

		// The time over 1 s, within 2.1 s of it for a valid measure
		us = (uint32_t)(elapsed / 1000U);
		diff = (int32_t)((uint32_t)elapsed - 1000000000U);
		TimerTestPrint("sDelay(1) on timer %d: %lu us, %ld us from 1 s, setup time %ld ns\r\n",
			DevNo, (unsigned long)us, (long)((int32_t)us - 1000000), (long)((int64_t)nsSetup + diff));
#ifdef TIMER_TEST_SDELAY_DIAGNOSTIC
		if (!ok && s_DelayFailure != nullptr)
		{
			TimerTestPrint("sDelay failed at %s\r\n", s_DelayFailure);
		}
		TimerTestResult("sDelay on the timer returned success", ok);
		TimerTestResult("sDelay on the timer within 2 percent", us >= 980000U && us <= 1020000U);
#else
		TimerTestResult("sDelay on the timer within 2 percent", ok && us >= 980000U && us <= 1020000U);
#endif
	}
	else
	{
		if (ok)
		{
			(void)TimerPowerOff(&s_RefTimer);
		}
		// A board with more timers than TIMER_TEST_MAX_HELD before this one
		// sets a larger value
		TimerTestResult("Reference and timers held for sDelay", false);
	}
	if (lowClock)
	{
		SystemLowFreqClockDisable();
	}
	if (highClock)
	{
		SystemHighFreqClockDisable();
	}
}

// The Timer API on one timer
static void TimerTestOne(int DevNo)
{
	TimerCfg_t cfg;
	uint64_t start;
	uint32_t freq;
	uint32_t asked;
	uint32_t got;
	int32_t setup;
	bool ok;

#ifdef TIMER_TEST_COMPACT
	TimerTestPrint("Timer %d\r\n", DevNo);
#else
	TimerTestPrint("Timer %d, %s\r\n", DevNo,
		DevNo < TimerGetLowFreqDevCount() ? "low power" : "high frequency");
#endif
	cfg = s_TimerCfg;
	cfg.DevNo = DevNo;
	ok = TimerInit(&s_Timer, &cfg);
	TimerTestResult("Init", ok);
	if (!ok)
	{
		return;
	}
	setup = s_Timer.nsSetup;

	// The closest frequency the timer has, then back to the highest
	freq = TimerGetFrequency(&s_Timer);
	asked = freq / 2U;
	got = TimerSetFrequency(&s_Timer, asked);
#ifndef TIMER_TEST_COMPACT
	TimerTestPrint("Frequency %lu Hz, asked %lu Hz, got %lu Hz\r\n",
		(unsigned long)freq, (unsigned long)asked, (unsigned long)got);
#endif
	TimerTestResult("Frequency set and get", freq != 0U && got != 0U &&
		got <= freq && TimerGetFrequency(&s_Timer) == got);
	TimerTestResult("Frequency restored", TimerSetFrequency(&s_Timer, freq) == freq);

	TimerTestResult("Init refused while held", TimerTestRefused(&cfg));

	TimerTestCount(DevNo);
	TimerTestTriggers(DevNo);

	TimerDisable(&s_Timer);
	TimerTestResult("Init refused while disabled", TimerTestRefused(&cfg));
	ok = TimerEnable(&s_Timer);
	start = TimerGetTickCount(&s_Timer);
	msDelay(10);
	TimerTestResult("Enable after Disable", ok && TimerGetTickCount(&s_Timer) != start);

	ok = TimerPowerOff(&s_Timer);
	TimerTestResult("PowerOff", ok && !TimerEnable(&s_Timer));
	ok = TimerInit(&s_Other, &cfg);
	TimerTestResult("Init after PowerOff", ok);
	if (ok)
	{
		(void)TimerPowerOff(&s_Other);
	}

	TimerTestSetupTime(DevNo, setup);
}

#ifndef TIMER_TEST_DEVNO
// sDelay(1) timed by a high frequency timer
static void TimerTestSleepDelay(const char *pName, TimerDev_t *pRef = nullptr, TimerDev_t *pCheck = nullptr)
{
	uint32_t start;
	uint32_t us;
	int32_t diff;
	bool ok;
	uint32_t checkUs = 0;

	if (pRef == nullptr && !TimerTestRefInit(TimerGetHighFreqDevNo()))
	{
		TimerTestResult("sDelay reference timer", false);
		return;
	}
	if (pRef == nullptr)
	{
		pRef = &s_RefTimer;
	}
	if (pCheck)
	{
		checkUs = TimerGetMicrosecond(pCheck);
	}
	start = TimerGetMicrosecond(pRef);
	ok = sDelay(1);
	us = TimerGetMicrosecond(pRef) - start;
	if (pCheck)
	{
		checkUs = TimerGetMicrosecond(pCheck) - checkUs;
		TimerTestPrint("sDelay(1) reference timer %d: %lu us, returned %s\r\n",
			pCheck->DevNo, (unsigned long)checkUs, ok ? "true" : "false");
		TimerTestResult("sDelay independent reference within 2 percent",
			checkUs >= 980000U && checkUs <= 1020000U);
	}
	if (pRef == &s_RefTimer)
	{
		(void)TimerPowerOff(pRef);
	}

	diff = (int32_t)us - 1000000;
	TimerTestPrint("sDelay(1) %s: %lu us, %ld us from 1 s\r\n", pName,
		(unsigned long)us, (long)diff);
	TimerTestResult("sDelay within 2 percent", ok && us >= 980000U && us <= 1020000U);
}

static void TimerTestSleepDelays(void)
{
	TimerCfg_t cfg;
	int count;
	int held;
	int i;

	TimerTestResult("sDelay(0)", sDelay(0));

	// The low frequency clock held by the test, already running for sDelay
	if (SystemLowFreqClockEnable())
	{
		TimerTestSleepDelay("low frequency clock running");
		SystemLowFreqClockDisable();
	}
	else
	{
		TimerTestResult("Low frequency clock", false);
	}

	// Every low power timer held, sDelay takes a high frequency one
	count = TimerGetLowFreqDevCount();
	if (count <= 0 || count > TIMER_TEST_MAX_HELD)
	{
		return;
	}
	cfg = s_TimerCfg;
	held = 0;
	for (i = 0; i < count; i++)
	{
		cfg.DevNo = i;
		s_Held[i] = {};
		if (TimerInit(&s_Held[i], &cfg))
		{
			held++;
		}
	}
	TimerTestResult("Low power timers held", held == count);
	// Leave the only HF timer free for the delay fallback.
	if (held == count && TimerGetHighFreqDevCount() == 1)
	{
		TimerTestSleepDelay("low power timers held", &s_Held[0]);
	}
	else
	{
		TimerTestSleepDelay("low power timers held");
	}
	for (i = 0; i < count; i++)
	{
		(void)TimerPowerOff(&s_Held[i]);
	}
}
#endif

#ifdef TIMER_TEST_LF_CALIBRATE
// The low frequency clock calibrated, for the timers that count it
static void TimerTestLfCalibrate(void)
{
	bool enabled;
	bool ok;

	enabled = SystemLowFreqClockEnable();
	ok = enabled && SystemLowFreqClockCalibrate();
	if (enabled)
	{
		SystemLowFreqClockDisable();
	}
	TimerTestPrint("LF clock calibration: %s\r\n", ok ? "done" : "not done");
#ifdef TIMER_TEST_LF_CALIBRATE_REPORT
	// The board prints what its calibration found
	TIMER_TEST_LF_CALIBRATE_REPORT();
#endif
	TimerTestResult("LF clock calibration", ok);
}
#endif

int main(void)
{
#if defined(TIMER_TEST_FIRST_CALL_REF_DEVNO) && !defined(TIMER_TEST_DEVNO)
	TimerCfg_t cfg = s_TimerCfg;
	bool ready;
#endif
#ifndef TIMER_TEST_DEVNO
	int count;
	int i;
#endif

#ifdef TIMER_TEST_USB_CDC
	if (!AppEvtHandlerInit(s_Events, sizeof(s_Events)) ||
		!UsbInit(&s_UsbCfg) || !s_Cdc.Init(s_CdcCfg) ||
		!SysLogInitNoTimer(SysLogGet(), &s_LogCfg, s_Cdc, 0, 0) || !UsbEnable(0))
	{
		return 1;
	}
	while (!UsbConsoleProcess())
	{
		// Wait for the host to assert DTR before starting the test.
	}
#elif !defined(TIMER_TEST_SEMIHOST) || defined(NDEBUG)
	if (!UARTInit(&s_Uart, &s_UartCfg))
	{
		return 1;
	}
	s_pOut = &s_Uart.DevIntrf;
#endif
	TimerTestPrint("TimerTest\r\nCPU %lu Hz, %d low power and %d high frequency timers\r\n",
		(unsigned long)SystemCoreClockGet(), TimerGetLowFreqDevCount(),
		TimerGetHighFreqDevCount());

#ifdef TIMER_TEST_DEVNO
	TimerTestOne(TIMER_TEST_DEVNO);
#else
	// The first call after reset, the low frequency clock as it starts
#ifdef TIMER_TEST_FIRST_CALL_REF_DEVNO
	cfg.DevNo = TIMER_TEST_FIRST_CALL_REF_DEVNO;
	ready = TimerInit(&s_Other, &cfg);
	TimerTestSleepDelay("first call", nullptr, ready ? &s_Other : nullptr);
	if (ready)
	{
		(void)TimerPowerOff(&s_Other);
	}
	else
	{
		TimerTestResult("Independent reference timer", false);
	}
#else
	TimerTestSleepDelay("first call");
#endif
#ifdef TIMER_TEST_LF_CALIBRATE
	TimerTestLfCalibrate();
#endif

	count = TimerGetLowFreqDevCount() + TimerGetHighFreqDevCount();
	for (i = 0; i < count; i++)
	{
		TimerTestOne(i);
	}

	TimerTestSleepDelays();
#endif

	TimerTestPrint("TimerTest complete: %u failures\r\n", s_Failures);
	msDelay(100);

	while (1)
	{
#ifdef TIMER_TEST_USB_CDC
		UsbConsoleProcess();
#endif
		__WFI();
	}
}
