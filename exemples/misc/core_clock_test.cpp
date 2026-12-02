/**-------------------------------------------------------------------------
@file	core_clock_test.cpp

@brief	CoreClockTest: generic System Core clock and delay validation.

Uses the generic clock, UART and Timer interfaces. Oscillator selections
come from the System Core configuration, not from board-specific test lists.
Both build configurations log to UART without a debugger.
One LF timer and one HF timer check counting after clock requests are
released. The HF timer, with the interrupts off, times usDelay, msDelay and
nsDelay at the highest and lowest CPU frequency, within 2 percent, and prints
the time of 1000 calls of nsDelay of 1 us and of usDelay of 100 us and 1 us.
With CORE_CLOCK_TEST_DELAY_CALIBRATION, the delay factors are measured at
both frequencies, timed again with the measured values, and printed for the
port. Delays that count CPU cycles print the cycles of a call beyond its
count instead.

@author	Hoang Nguyen Hoan
@date	Nov. 21, 2026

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
#include "coredev/interrupt.h"
#include "coredev/system_core_clock.h"
#include "coredev/timer.h"
#include "coredev/uart.h"
#include <stdarg.h>
#include "idelay.h"
#include "iopinctrl.h"
#include "board.h"
#include "system_core_clock_calibration.h"

// A board.h can set the oscillators and the CPU frequency of the test
#ifdef MCUOSC
McuOsc_t g_McuOsc = MCUOSC;
#endif

#ifndef UART_BAUDRATE
#define UART_BAUDRATE 1000000
#endif
#ifndef CLOCK_DEMO_IRQ_PRIORITY
#define CLOCK_DEMO_IRQ_PRIORITY 6
#endif
// UART interrupt mode is the generic default. Boards lacking IRQ support
// may override this option; DMA remains an independent choice.
#ifndef CORE_CLOCK_TEST_UART_INT
#define CORE_CLOCK_TEST_UART_INT true
#endif
#ifndef CORE_CLOCK_TEST_UART_DMA
#define CORE_CLOCK_TEST_UART_DMA false
#endif

#ifndef CORE_CLOCK_TEST_DELAY_CALIBRATION
#define CORE_CLOCK_TEST_DELAY_CALIBRATION 1
#endif

#define CLOCK_TEST_CYCLES	3U

// Time of each delay timed, and the 2 percent window around it
#define CORE_CLOCK_TEST_DELAY_US	100000U
#define CORE_CLOCK_TEST_DELAY_MIN_US	98000U
#define CORE_CLOCK_TEST_DELAY_MAX_US	102000U
// Short delays are timed as 1000 calls: the time in us of the 1000 calls is
// the time in ns of one call, its overhead and the loop included
#define CORE_CLOCK_TEST_CALLS		1000U
// usDelay of each short call
#define CORE_CLOCK_TEST_SHORT_US	100U

// The generic API is declared for every target. A weak reference lets the
// diagnostic report a missing MCU implementation instead of failing at link
// time. A missing operation is a test failure, never an implicit PASS.
#if defined(__GNUC__)
#pragma weak SystemPowerModeSet
#pragma weak SystemPowerModeGet
#pragma weak SystemHighFreqClockEnable
#pragma weak SystemHighFreqClockDisable
#pragma weak SystemLowFreqClockEnable
#pragma weak SystemLowFreqClockDisable
#pragma weak SystemHighFreqClockCalibrate
#pragma weak SystemLowFreqClockCalibrate
#endif

static const IOPinCfg_t s_UartPins[] = {
	{UART_RX_PORT, UART_RX_PIN, UART_RX_PINOP, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL},
	{UART_TX_PORT, UART_TX_PIN, UART_TX_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
};
static int CoreClockTestUartEvent(DevIntrf_t *pDev, DEVINTRF_EVT Event,
	uint8_t *pBuffer, int Length);

static const UARTCfg_t s_UartCfg = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_UartPins,
	.NbIOPins = sizeof(s_UartPins) / sizeof(s_UartPins[0]),
	.Rate = UART_BAUDRATE,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = CORE_CLOCK_TEST_UART_INT,
	.IntPrio = CLOCK_DEMO_IRQ_PRIORITY,
	.EvtCB = CORE_CLOCK_TEST_UART_INT && CORE_CLOCK_TEST_UART_DMA ?
		CoreClockTestUartEvent : nullptr,
	.bFifoBlocking = true,
	.bDMAMode = CORE_CLOCK_TEST_UART_DMA,
};
static UARTDev_t s_Uart;
static TimerDev_t s_Timer;
static unsigned s_Failures;
static volatile bool s_UartTxEmpty = true;
// Delay factors measured at the highest and lowest CPU frequency
static DelayCalibrationPoint_t s_DelayHigh;
static DelayCalibrationPoint_t s_DelayLow;

static void CoreClockTestDelay(DelayCalibrationPoint_t *pSample);
static void CoreClockTestFlush(void);

static const TimerCfg_t s_TimerCfg = {
	.DevNo = 0,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 0U,			// Highest supported rate for each timer device
	.IntPrio = CLOCK_DEMO_IRQ_PRIORITY,
	.EvtHandler = nullptr,
};

// The DMA UART driver raises TX_FIFO_EMPTY only after the final byte
// completes. Keep the diagnostic independent of UART FIFO internals.
static int CoreClockTestUartEvent(DevIntrf_t *pDev, DEVINTRF_EVT Event,
	uint8_t *pBuffer, int Length)
{
	(void)pDev;
	(void)pBuffer;
	(void)Length;

	if (Event == DEVINTRF_EVT_TX_FIFO_EMPTY)
	{
		s_UartTxEmpty = true;
	}
	return 0;
}

// Print through bounded multi-byte submissions rather than one EasyDMA
// transaction per character. The UART driver copies accepted bytes into
// its own FIFO; it does not retain this stack buffer. This remains generic
// for MCUs without DMA and requires no full printf/heap implementation.
#define CORE_CLOCK_TEST_TX_BLOCK_SIZE	64U
#define CORE_CLOCK_TEST_TX_RETRY_LIMIT	5000U

static void CoreClockTestWrite(const char *pText, unsigned Length)
{
	unsigned offset;
	unsigned retries;
	int accepted;

	offset = 0U;
	retries = 0U;
	while (offset < Length)
	{
		// Completion belongs to the last accepted byte, not a prior DMA.
		if (CORE_CLOCK_TEST_UART_INT && CORE_CLOCK_TEST_UART_DMA)
		{
			s_UartTxEmpty = false;
		}
		accepted = UARTTx(&s_Uart, (uint8_t *)(pText + offset),
			(int)(Length - offset));
		if (accepted > 0)
		{
			offset += (unsigned)accepted;
			retries = 0U;
		}
		else
		{
			if (++retries >= CORE_CLOCK_TEST_TX_RETRY_LIMIT)
			{
				s_Failures++;
				return;
			}
			usDelay(100U);
		}
	}
}

static void CoreClockTestAppend(char *pBuffer, unsigned *pUsed, char Value)
{
	if (*pUsed == CORE_CLOCK_TEST_TX_BLOCK_SIZE)
	{
		CoreClockTestWrite(pBuffer, *pUsed);
		*pUsed = 0U;
	}
	pBuffer[*pUsed] = Value;
	(*pUsed)++;
}

static void CoreClockTestPrint(const char *pFormat, ...)
{
	va_list args;
	const char *pString;
	char ch;
	char block[CORE_CLOCK_TEST_TX_BLOCK_SIZE];
	char digits[10];
	unsigned used;
	unsigned digitCount;
	unsigned value;

	used = 0U;
	va_start(args, pFormat);
	while (*pFormat != 0)
	{
		ch = *pFormat++;
		if (ch != '%')
		{
			CoreClockTestAppend(block, &used, ch);
			continue;
		}
		// Test messages use only non-null strings and unsigned integers.
		if (*pFormat++ == 's')
		{
			pString = va_arg(args, const char *);
			while (*pString != 0)
			{
				CoreClockTestAppend(block, &used, *pString++);
			}
		}
		else
		{
			value = va_arg(args, unsigned);
			digitCount = sizeof(digits);
			do
			{
				digits[--digitCount] = '0' + value % 10U;
				value /= 10U;
			} while (value != 0U);
			while (digitCount < sizeof(digits))
			{
				CoreClockTestAppend(block, &used, digits[digitCount++]);
			}
		}
	}
	va_end(args);
	if (used != 0U)
	{
		CoreClockTestWrite(block, used);
	}
}

static void CoreClockTestResult(const char *pName, bool Passed)
{
	CoreClockTestPrint("%s: %s\r\n", pName, Passed ? "PASS" : "FAIL");
	CoreClockTestFlush();
	if (!Passed)
	{
		s_Failures++;
	}
}

// Some older ports only implement Disable.
static void CoreClockTestReleaseTimer(void)
{
	if (!TimerPowerOff(&s_Timer))
	{
		TimerDisable(&s_Timer);
	}
}

// Two users share the oscillator, release their requests, then request it again.
static bool CoreClockTestRequests(bool (*Enable)(void), void (*Disable)(void))
{
	bool second;
	bool restarted;

	if (Enable == nullptr || Disable == nullptr || !Enable())
	{
		return false;
	}
	second = Enable();
	if (second)
	{
		Disable();
	}
	Disable();
	restarted = Enable();
	if (restarted)
	{
		Disable();
	}
	return second && restarted;
}

static bool CoreClockTestInitHighTimer(void)
{
	TimerCfg_t cfg = s_TimerCfg;

	cfg.DevNo = TimerGetHighFreqDevNo();
#ifdef CORE_CLOCK_TEST_HF_TIMER_FREQ
	cfg.Freq = CORE_CLOCK_TEST_HF_TIMER_FREQ;
#endif
	return TimerInit(&s_Timer, &cfg);
}

static void CoreClockTestSharedClock(bool high)
{
	uint64_t start;
	bool present;
	bool running;
	bool shared;
	const char *name;

	name = high ? "HF" : "LF";
	present = high ? TimerGetHighFreqDevCount() > 0 : TimerGetLowFreqDevCount() > 0;
	running = present && (high ? CoreClockTestInitHighTimer() : TimerInit(&s_Timer, &s_TimerCfg));
	shared = high ?
		CoreClockTestRequests(SystemHighFreqClockEnable, SystemHighFreqClockDisable) :
		CoreClockTestRequests(SystemLowFreqClockEnable, SystemLowFreqClockDisable);
	CoreClockTestPrint("%s clock\r\n", name);
	CoreClockTestResult("Shared clock", shared);
	if (present)
	{
		CoreClockTestResult("Timer request", running);
	}
	if (running)
	{
		start = TimerGetTickCount(&s_Timer);
		msDelay(10);
		CoreClockTestResult("Count after release", TimerGetTickCount(&s_Timer) != start);
		CoreClockTestReleaseTimer();
	}
}

// A CPU divider change can also change the console peripheral clock.
static void CoreClockTestUpdateUartRate(void)
{
	if (s_Uart.DevIntrf.SetRate != nullptr)
	{
		UARTSetRate(&s_Uart, s_UartCfg.Rate);
	}
}

// Exercise the generic CPU running mode API independently of sleep and
// oscillator ownership. Unsupported low-power modes are reported as such.
static void CoreClockTestPowerMode(void)
{
	uint32_t fastest;
	uint32_t reduced;
	uint32_t restored;
	bool changed;
	bool restoredOk;

	if (SystemPowerModeSet == nullptr || SystemPowerModeGet == nullptr)
	{
		CoreClockTestPrint("CPU low power: UNSUPPORTED\r\n");
		CoreClockTestDelay(&s_DelayHigh);
		return;
	}

	if (!SystemPowerModeSet(SYSTEM_POWER_MODE_PERFORMANCE))
	{
		CoreClockTestResult("CPU performance", false);
		CoreClockTestDelay(&s_DelayHigh);
		return;
	}
	fastest = SystemCoreClockGet();
	CoreClockTestResult("CPU performance",
		SystemPowerModeGet() == SYSTEM_POWER_MODE_PERFORMANCE);
	CoreClockTestDelay(&s_DelayHigh);

	CoreClockTestFlush();
	changed = SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER);
	if (!changed)
	{
		CoreClockTestPrint("CPU low power: UNSUPPORTED\r\n");
		return;
	}

	CoreClockTestUpdateUartRate();
	reduced = SystemCoreClockGet();
	CoreClockTestPrint("CPU %u Hz (max %u)\r\n",
		(unsigned)reduced, (unsigned)fastest);
	CoreClockTestResult("CPU low power",
		SystemPowerModeGet() == SYSTEM_POWER_MODE_LOW_POWER &&
		reduced != 0U && reduced < fastest);

	// The lowest frequency, before performance mode is restored
	CoreClockTestDelay(&s_DelayLow);
	CoreClockTestFlush();
	restoredOk = SystemPowerModeSet(SYSTEM_POWER_MODE_PERFORMANCE);
	CoreClockTestUpdateUartRate();
	restored = SystemCoreClockGet();
	CoreClockTestResult("CPU restored",
		restoredOk && SystemPowerModeGet() == SYSTEM_POWER_MODE_PERFORMANCE &&
		restored == fastest);
}

static void CoreClockTestCalibrationTest(void)
{
	bool enabled;
	bool calibrated;

	if (GetHighFreqOscType() == OSC_TYPE_RC)
	{
		calibrated = SystemHighFreqClockCalibrate != nullptr && SystemHighFreqClockCalibrate();
		CoreClockTestPrint("HF RC calibration: %s\r\n",
			calibrated ? "PASS" : "UNSUPPORTED or failed");
	}

	if (GetLowFreqOscType() != OSC_TYPE_RC || GetLowFreqOscFreq() == 0U)
	{
		return;
	}
	if (SystemLowFreqClockCalibrate == nullptr)
	{
		CoreClockTestPrint("LF calibration: UNSUPPORTED\r\n");
		return;
	}

	if (SystemLowFreqClockEnable == nullptr ||
		SystemLowFreqClockDisable == nullptr)
	{
		CoreClockTestResult("LF RC clock API", false);
		return;
	}
	enabled = SystemLowFreqClockEnable();

	if (!enabled)
	{
		CoreClockTestResult("LF RC clock enable", false);
		return;
	}
	calibrated = SystemLowFreqClockCalibrate();
	SystemLowFreqClockDisable();

	// The nRF5340 can supply shared LFXO while a core requests LFRC.
	// In that case LFRC is not active and there is nothing to calibrate.
	// Treat unsupported calibration like the optional HFRC operation.
	CoreClockTestPrint("LF RC calibration: %s\r\n",
		calibrated ? "PASS" : "UNSUPPORTED or failed");
}

static void CoreClockTestDelayDivisors(const DelayCalibrationPoint_t *pSample)
{
	uint64_t usDivisor;
	uint64_t nsDivisor;

	if (pSample->UsLoopsPerSecond == 0U || pSample->NsLoopsPerSecond == 0U)
	{
		return;
	}
	usDivisor = (uint64_t)pSample->CpuHz * 1000000ULL /
		pSample->UsLoopsPerSecond;
	nsDivisor = (uint64_t)pSample->CpuHz * 1000000ULL /
		pSample->NsLoopsPerSecond;
	CoreClockTestPrint("Delay divisors %u Hz: us %u, ns %u\r\n",
		(unsigned)pSample->CpuHz, (unsigned)usDivisor, (unsigned)nsDivisor);
}

// Time one delay function with the HF timer, the interrupts off, so no
// interrupt handler adds to the delay. The timer counts with them off.
static uint32_t CoreClockTestDelayTime(int Function)
{
	uint32_t start;
	uint32_t elapsed;
	uint32_t state;
	uint32_t i;

	state = DisableInterrupt();
	start = TimerGetMicrosecond(&s_Timer);
	if (Function == 0)
	{
		usDelay(CORE_CLOCK_TEST_DELAY_US);
	}
	else if (Function == 1)
	{
		msDelay(CORE_CLOCK_TEST_DELAY_US / 1000U);
	}
	else if (Function == 2)
	{
		for (i = 0U; i < CORE_CLOCK_TEST_CALLS; i++)
		{
			nsDelay(CORE_CLOCK_TEST_DELAY_US * 1000U / CORE_CLOCK_TEST_CALLS);
		}
	}
	else if (Function == 3)
	{
		for (i = 0U; i < CORE_CLOCK_TEST_CALLS; i++)
		{
			nsDelay(1000U);
		}
	}
	else if (Function == 4)
	{
		for (i = 0U; i < CORE_CLOCK_TEST_CALLS; i++)
		{
			usDelay(CORE_CLOCK_TEST_SHORT_US);
		}
	}
	else
	{
		for (i = 0U; i < CORE_CLOCK_TEST_CALLS; i++)
		{
			usDelay(1U);
		}
	}
	elapsed = TimerGetMicrosecond(&s_Timer) - start;
	EnableInterrupt(state);

	return elapsed;
}

// Time usDelay and msDelay of 100 ms and 1000 nsDelay of 100 us, the result
// Name passes when each is within 2 percent. pUs and pNs return the usDelay
// and nsDelay times. 1000 nsDelay of 1 us, 1000 usDelay of 100 us and 1000
// usDelay of 1 us are timed and printed.
static bool CoreClockTestDelayCheck(const char *pName, uint32_t *pUs, uint32_t *pNs)
{
	uint32_t elapsed[3];
	uint32_t shortNs;
	uint32_t shortUs;
	uint32_t us1;
	bool passed;
	int i;

	if (TimerGetHighFreqDevCount() <= 0 || TimerGetHighFreqDevNo() < 0 ||
		!CoreClockTestInitHighTimer())
	{
		CoreClockTestResult("Delay timer", false);
		return false;
	}
	passed = true;
	for (i = 0; i < 3; i++)
	{
		elapsed[i] = CoreClockTestDelayTime(i);
		passed = passed && elapsed[i] >= CORE_CLOCK_TEST_DELAY_MIN_US &&
			elapsed[i] <= CORE_CLOCK_TEST_DELAY_MAX_US;
	}
	shortNs = CoreClockTestDelayTime(3);
	shortUs = CoreClockTestDelayTime(4);
	us1 = CoreClockTestDelayTime(5);
	CoreClockTestReleaseTimer();

	*pUs = elapsed[0];
	*pNs = elapsed[2];
	CoreClockTestPrint("CPU %u Hz, 100 ms: usDelay %u us, msDelay %u us, "
		"nsDelay 1000 x 100 us %u us\r\n",
		(unsigned)SystemCoreClockGet(), (unsigned)elapsed[0],
		(unsigned)elapsed[1], (unsigned)elapsed[2]);
	CoreClockTestPrint("nsDelay 1000 x 1 us: %u us\r\n", (unsigned)shortNs);
	CoreClockTestPrint("usDelay 1000 x 100 us: %u us, 1000 x 1 us: %u us\r\n",
		(unsigned)shortUs, (unsigned)us1);
	CoreClockTestResult(pName, passed);

	return passed;
}

// Measure the delay factors at this frequency, DWT when the core has it,
// the HF timer times otherwise. The delays are timed again with the measured
// factors before they are printed, then the factors of the code are back.
// Delays that count CPU cycles have no loop factor: the CPU cycles of a call
// beyond its count are printed, the value the port takes off each count.
static void CoreClockTestDelayCalibrate(DelayCalibrationPoint_t *pSample,
	uint32_t UsElapsed, uint32_t NsElapsed)
{
	DelayCalibrationPoint_t code;
	uint32_t us;
	uint32_t ns;
	bool valid;

	if (!DelayCalibrationMeasure(pSample) &&
		!DelayCalibrationFromTimer(SystemCoreClockGet(), UsElapsed, NsElapsed, pSample))
	{
		CoreClockTestPrint("Delay calibration: UNSUPPORTED\r\n");
		return;
	}
	if (pSample->UsLoopsPerSecond == 0U || pSample->NsLoopsPerSecond == 0U)
	{
		CoreClockTestPrint("Delay call %u Hz: %u cycles beyond the count\r\n",
			(unsigned)pSample->CpuHz, (unsigned)pSample->CallCycles);
		return;
	}
	CoreClockTestPrint("Measured %u Hz: us loop/s %u, ns loop/s %u\r\n",
		(unsigned)pSample->CpuHz, (unsigned)pSample->UsLoopsPerSecond,
		(unsigned)pSample->NsLoopsPerSecond);
	if (!DelayCalibrationApply(pSample, &code))
	{
		pSample->Measured = false;
		CoreClockTestResult("Measured delay factors", false);
		return;
	}
	valid = CoreClockTestDelayCheck("Measured delay factors", &us, &ns);
	(void)DelayCalibrationApply(&code, nullptr);
	pSample->Measured = valid;
	if (valid)
	{
		CoreClockTestDelayDivisors(pSample);
	}
}

// The delays at this CPU frequency, with the factors of the code
static void CoreClockTestDelay(DelayCalibrationPoint_t *pSample)
{
	uint32_t us;
	uint32_t ns;

	*pSample = {};
	us = 0U;
	ns = 0U;
	(void)CoreClockTestDelayCheck("Delays within 2 percent", &us, &ns);
	if (CORE_CLOCK_TEST_DELAY_CALIBRATION && us != 0U && ns != 0U)
	{
		CoreClockTestDelayCalibrate(pSample, us, ns);
	}
}

// The two measured points as the port gives them to CalcDelayFactor. Each
// was timed at its frequency, CalcDelayFactor gives them back there.
static void CoreClockTestDelayFactors(void)
{
	if (!CORE_CLOCK_TEST_DELAY_CALIBRATION || !s_DelayHigh.Measured ||
		!s_DelayLow.Measured || s_DelayLow.CpuHz >= s_DelayHigh.CpuHz)
	{
		return;
	}
	CoreClockTestPrint("CalcDelayFactor us: %u Hz %u, %u Hz %u\r\n",
		(unsigned)s_DelayLow.CpuHz, (unsigned)s_DelayLow.UsLoopsPerSecond,
		(unsigned)s_DelayHigh.CpuHz, (unsigned)s_DelayHigh.UsLoopsPerSecond);
	CoreClockTestPrint("CalcDelayFactor ns: %u Hz %u, %u Hz %u\r\n",
		(unsigned)s_DelayLow.CpuHz, (unsigned)s_DelayLow.NsLoopsPerSecond,
		(unsigned)s_DelayHigh.CpuHz, (unsigned)s_DelayHigh.NsLoopsPerSecond);
}

// Wait for the public completion event on interrupt-driven DMA targets.
// Legacy polling targets retain the existing delay until their UART drivers
// expose an equivalent completion event.
static void CoreClockTestFlush(void)
{
#if CORE_CLOCK_TEST_UART_INT && CORE_CLOCK_TEST_UART_DMA
	uint32_t timeout;

	for (timeout = 0U; !s_UartTxEmpty && timeout < 5000U; timeout++)
	{
		usDelay(100U);
	}
	if (!s_UartTxEmpty)
	{
		s_Failures++;
	}
#else
	msDelay(2);
#endif
}

#ifdef CORE_CLOCK_TEST_PCLK0_HZ
// Exercise the peripheral clock request after the console releases its clock.
static void CoreClockTestPclk0(void)
{
	uint32_t initial = SystemPeriphClockGet(0);
	uint32_t selected;
	uint32_t restored;
	bool selectedOk;
	bool restoredOk;

	CoreClockTestFlush();
	UARTDisable(&s_Uart);
	selected = SystemPeriphClockSet(0, CORE_CLOCK_TEST_PCLK0_HZ);
#ifdef CORE_CLOCK_TEST_PCLK0_SHARED
	selectedOk = initial != 0U && initial != CORE_CLOCK_TEST_PCLK0_HZ && selected == initial;
#else
	selectedOk = initial != selected && selected == CORE_CLOCK_TEST_PCLK0_HZ;
#endif
	selectedOk = selectedOk && SystemPeriphClockGet(0) == selected;
	restored = SystemPeriphClockSet(0, initial);
	restoredOk = initial != 0U && restored == initial && SystemPeriphClockGet(0) == initial;
	UARTEnable(&s_Uart);

	CoreClockTestPrint("PCLK0: %u -> %u -> %u Hz\r\n", (unsigned)initial,
		(unsigned)selected, (unsigned)restored);
	CoreClockTestResult("PCLK0 selection", selectedOk);
	CoreClockTestResult("PCLK0 restoration", restoredOk);
}
#endif

static void CoreClockTestComplete(void)
{
	CoreClockTestFlush();
	CoreClockTestPrint("CoreClockTest complete: %u failures\r\n", s_Failures);
	CoreClockTestFlush();

	while (1)
	{
		__WFI();
	}
}

int main(void)
{
	unsigned cycle;
	uint32_t core;
	uint32_t bus;
	uint32_t readback;
	unsigned shift;
	uint32_t request;
	uint32_t actual;
	int clockIdx;
	unsigned domainCount;

	core = SystemCoreClockGet();
	if (!UARTInit(&s_Uart, &s_UartCfg))
	{
		return 1;
	}
	msDelay(1000);
	CoreClockTestPrint("CoreClockTest\r\nCPU %u Hz, PCLK0 %u Hz\r\n",
		core, (unsigned)SystemPeriphClockGet(0));
	CoreClockTestFlush();
#ifdef CORE_CLOCK_TEST_EXPECTED_STARTUP_HZ
	CoreClockTestResult("Startup clock", core == CORE_CLOCK_TEST_EXPECTED_STARTUP_HZ);
#else
	CoreClockTestResult("Clock readback", core != 0U);
#endif
	CoreClockTestSharedClock(false);
	CoreClockTestSharedClock(true);
	CoreClockTestPowerMode();
	CoreClockTestDelayFactors();
	domainCount = 0U;

	for (cycle = 1U; cycle <= CLOCK_TEST_CYCLES; cycle++)
	{
		CoreClockTestPrint("Cycle %u\r\n", cycle);

		core = SystemCoreClockGet();
		CoreClockTestResult("Core frequency", core != 0U);

		// Every available peripheral domain receives the same fixed requests.
		for (clockIdx = 0; clockIdx < 32; clockIdx++)
		{
			bus = SystemPeriphClockGet(clockIdx);

			if (bus == 0U)
			{
				continue;
			}

			domainCount++;
			for (shift = 0U; shift < 3U; shift++)
			{
				request = bus >> shift;

				if (request == 0U)
				{
					break;
				}

				CoreClockTestFlush();
				actual = SystemPeriphClockSet(clockIdx, request);
				readback = SystemPeriphClockGet(clockIdx);
				CoreClockTestPrint("Clock %u: %u -> %u Hz\r\n",
					(unsigned)clockIdx, (unsigned)request, (unsigned)actual);
				CoreClockTestResult("PCLK", actual != 0U &&
					readback == actual);
			}

			actual = SystemPeriphClockSet(clockIdx, bus);
			CoreClockTestResult("PCLK restore",
				actual == bus && SystemPeriphClockGet(clockIdx) == bus);
		}

	}

#ifdef CORE_CLOCK_TEST_PCLK0_HZ
	CoreClockTestPclk0();
#endif
	CoreClockTestCalibrationTest();
	CoreClockTestResult("Invalid PCLK index",
		SystemPeriphClockGet(-1) == 0U);
	CoreClockTestResult("Clock scan limit",
		SystemPeriphClockGet(32) == 0U);

	if (domainCount == 0U)
	{
		CoreClockTestResult("Clock domains present", false);
	}
	CoreClockTestComplete();
}
