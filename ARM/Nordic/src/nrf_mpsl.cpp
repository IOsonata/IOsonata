/**-------------------------------------------------------------------------
@file	nrf_mpsl.cpp

@brief	MPSL configuration.

MPSL configuration & initialization.

@author	Nguyen Hoan Hoang
@date	Dec. 21, 2024

@license

MIT License

Copyright (c) 2024 I-SYST inc. All rights reserved.

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Softare.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

----------------------------------------------------------------------------*/
#include "nrf.h"

// MPSL rev 40edf29 added mpsl_memcpy() declared with the C99 'restrict'
// keyword inside the extern "C" block of mpsl.h. 'restrict' is not a C++
// keyword, so map it to the GCC/Clang __restrict extension across the
// mpsl.h include, then restore it.
#if defined(__cplusplus) && !defined(restrict)
#define restrict __restrict
#include "mpsl.h"
#undef restrict
#else
#include "mpsl.h"
#endif

#include "nrf_mpsl.h"
#include "nrf_radio_trace.h"
#include "syslog.h"

#if defined(NRF52_SERIES)
#include "mpsl_clock.h"

#if defined(NRFX_LFRC_CAL_LOG)
#include "app_evt_handler.h"
#endif

// The nRF52 SDC library accepts external HFCLK and LFCLK control.
// The MCU clock code runs one LFRC calibration per request, using HFXO and
// the shared POWER_CLOCK interrupt. The period is handled here, see
// MpslLfCalibrationIrq. LFXO does not require calibration.
static void MpslExternalLfCalibrationStart(void)
{
	nRFxMpslLfclkCalibrationStart();
}

static bool MpslExternalLfCalibrationIsEnabled(void)
{
	return nRFxMpslLfclkCalibrationIsEnabled();
}

#if defined(NRFX_LFRC_CAL_LOG)
// Report calibration in the foreground. Never format or transmit UART data
// from the POWER_CLOCK interrupt handler.
static void MpslLfCalibrationLog(uint32_t Evt, void *pCtx)
{
	(void)Evt;
	(void)pCtx;
	SysLogPrintf(SysLogGet(), "LFRC calibration: completed=%lu\r\n",
		(unsigned long)nRFxMpslLfclkCalibrationCount());
}
#endif

// Clock interrupt: periodic LFRC calibration for the radio. MPSL asks for
// the first calibration and for more after temperature changes. The repeat
// every four seconds runs on the calibration interval timer of CLOCK.
static void MpslLfCalibrationIrq(void)
{
	if (!nRFxMpslExternalClockGet())
	{
		return;
	}
	if (NRF_CLOCK->EVENTS_CTTO != 0U)
	{
		NRF_CLOCK->EVENTS_CTTO = 0U;
		nRFxMpslLfclkCalibrationStart();
	}
	if (nRFxMpslClockIrq())
	{
#if defined(NRFX_LFRC_CAL_LOG)
		(void)AppEvtHandlerQue(0U, nullptr, MpslLfCalibrationLog);
#endif
		// CTIV is specified in 0.25-second units on nRF52.
		NRF_CLOCK->CTIV = 16U;
		NRF_CLOCK->EVENTS_CTTO = 0U;
		NRF_CLOCK->INTENSET = CLOCK_INTENSET_CTTO_Msk;
		NRF_CLOCK->TASKS_CTSTART = 1U;
	}
}

static mpsl_clock_lfclk_ctrl_source_t s_MpslExternalLf = {
	.lfclk_wait = nRFxMpslLfclkWait,
	.lfclk_calibration_start = MpslExternalLfCalibrationStart,
	.lfclk_calibration_is_enabled = MpslExternalLfCalibrationIsEnabled,
	.lfclk_request = nRFxMpslLfclkRequest,
	.lfclk_release = nRFxMpslLfclkRelease,
	.accuracy_ppm = 0U,
	.skip_wait_lfclk_started = false,
};

static const mpsl_clock_hfclk_ctrl_source_t s_MpslExternalHf = {
	.hfclk_request = nRFxMpslHfclkRequest,
	.hfclk_release = nRFxMpslHfclkRelease,
	.hfclk_is_running = nRFxMpslHfclkIsRunning,
	.startup_time_us = MPSL_CLOCK_HF_LATENCY_WORST_CASE,
};
#endif
#ifdef NRF52_SERIES
#include "power_clock_irq_nrf52.h"
#endif
#include "mpsl_fem_init.h"
#include "nrfx_power.h"

#include "coredev/uart.h"
#include "coredev/system_core_clock.h"

#include <errno.h>

#include "mpsl_timeslot.h"			// the timeslot session and its signals

#include "idelay.h"
#include "storage/nvm_mcu_intrf.h"
#include "nvm_timeslot_op.h"

/******** For DEBUG ************/
//#define DEBUG_ENABLE

#ifdef DEBUG_ENABLE
#define DEBUG_PRINTF(...)		SysLogPrintf(SysLogGet(), __VA_ARGS__)
#else
#define DEBUG_PRINTF(...)
#endif
/*******************************/

// Wait for the crystal enabled by SystemHighFreqClockEnable, about 50 ms at
// 64 MHz. It starts in a few ms.
#define NRF_MPSL_HFXO_WAIT_LOOPS	1000000

//---------------------------------------------------------------------------
// Memory arbiter. The memory controller is shared with the radio, so a write
// or an erase has to run inside a window MPSL says is free. The memory
// interface hands over one bounded step at a time and knows nothing about
// timeslots; this end knows nothing about memory.
//---------------------------------------------------------------------------

// Give up on one operation after this long. The longest legitimate one is an
// nRF52 page erase spread over several windows, well under a second; longer
// than this means the grant machinery is not delivering.
#ifndef MPSL_NVM_TIMEOUT_MS
#define MPSL_NVM_TIMEOUT_MS			2000
#endif

// Preserve the assert before logging: UART completion may be blocked by the
// faulting interrupt. These values remain inspectable until reset.
static volatile struct {
	const char *pFile;
	uint32_t Line;
	uint32_t Ipsr;
	uint32_t Primask;
	uint32_t Basepri;
} s_MpslAssertInfo;

static volatile nRFRadioTrace_t *s_pRadioTrace;

// Session memory, word aligned as MPSL requires. One session.
static uint8_t __attribute__((aligned(4))) s_NvmSessionMem[MPSL_TIMESLOT_CONTEXT_SIZE];
static mpsl_timeslot_session_id_t s_NvmSessionId;
static bool s_bNvmSessionOpen = false;

// The operation in flight and how it ended. Written in the timeslot callback,
// read by the caller waiting on it.
static NvmTimeslotOp_t * volatile s_pNvmOp = nullptr;
static volatile bool s_bNvmDone = false;
static volatile int s_NvmResult = 0;

// Handed back to MPSL, which reads it after the callback returns.
static mpsl_timeslot_signal_return_param_t s_NvmRetParam;
static mpsl_timeslot_request_t s_NvmNextReq;

// What the callback saw. Recorded rather than printed: it runs at timeslot
// priority, where sending anything to a UART would overstay the window.
static volatile uint32_t s_NvmSigStart = 0;
static volatile uint32_t s_NvmSigBlocked = 0;
static volatile uint32_t s_NvmSigOther = 0;
static volatile uint32_t s_NvmSigAbnormal = 0;

// Failure details for the current operation. Capture only values in the
// callback; the synchronous caller prints them after its wait has ended.
static volatile int32_t s_NvmRequestError = 0;
static volatile uint32_t s_NvmFailureSignal = UINT32_MAX;
static volatile uint32_t s_NvmLastSignal = UINT32_MAX;

// Entry counts only. Never format a trace from an MPSL interrupt.
static volatile uint32_t s_MpslLowIrqCount = 0;
static volatile uint32_t s_MpslRtcIrqCount = 0;
static volatile uint32_t s_MpslTimerIrqCount = 0;
static volatile uint32_t s_MpslRadioIrqCount = 0;
static volatile uint32_t s_MpslClockIrqCount = 0;

#if defined(NRF54L15_XXAA)
struct NvmGrtcTrace_t {
	uint32_t Low;
	uint32_t High;
	uint32_t Mode;
	uint32_t ClkCfg;
	uint32_t IntEn;
	uint32_t IntPend;
	uint32_t CcLow[5];
	uint32_t CcHigh[5];
	uint32_t CcEn[5];
	uint32_t CcEvent[5];
	uint32_t XoRun;
	uint32_t XoStat;
	uint32_t XoEvents;
	uint32_t ClockIntEn;
	uint32_t ClockIntPend;
};

static void NvmGrtcTraceCapture(NvmGrtcTrace_t *pTrace)
{
	unsigned i;

	// One raw read pair, with BUSY/OVERFLOW retained in High. Never spin
	// waiting for the counter or use MPSL's SYSCOUNTER[3] read latch.
	pTrace->Low = NRF_GRTC->SYSCOUNTER[0].SYSCOUNTERL;
	pTrace->High = NRF_GRTC->SYSCOUNTER[0].SYSCOUNTERH;
	pTrace->Mode = NRF_GRTC->MODE;
	pTrace->ClkCfg = NRF_GRTC->CLKCFG;
	pTrace->IntEn = NRF_GRTC->INTEN3;
	pTrace->IntPend = NRF_GRTC->INTPEND3;
	for (i = 0; i < 5; i++)
	{
		// MPSL reserves compare channels 7..11 on nRF54L15.
		pTrace->CcLow[i] = NRF_GRTC->CC[7 + i].CCL;
		pTrace->CcHigh[i] = NRF_GRTC->CC[7 + i].CCH;
		pTrace->CcEn[i] = NRF_GRTC->CC[7 + i].CCEN;
		pTrace->CcEvent[i] = NRF_GRTC->EVENTS_COMPARE[7 + i];
	}
	pTrace->XoRun = NRF_CLOCK->XO.RUN;
	pTrace->XoStat = NRF_CLOCK->XO.STAT;
	pTrace->XoEvents = (NRF_CLOCK->EVENTS_XOSTARTED != 0U ? 1U : 0U) |
		(NRF_CLOCK->EVENTS_XOTUNED != 0U ? 2U : 0U) |
		(NRF_CLOCK->EVENTS_XOTUNEERROR != 0U ? 4U : 0U) |
		(NRF_CLOCK->EVENTS_XOTUNEFAILED != 0U ? 8U : 0U);
	pTrace->ClockIntEn = NRF_CLOCK->INTEN;
	pTrace->ClockIntPend = NRF_CLOCK->INTPEND;
}

static void NvmGrtcTracePrint(const char *pStage, const NvmGrtcTrace_t *pTrace)
{
	SysLogPrintf(SysLogGet(),
		"MPSL nvm: grtc %s lo=%08lx hi=%08lx mode=%08lx clk=%08lx\r\n",
		pStage, (unsigned long)pTrace->Low, (unsigned long)pTrace->High,
		(unsigned long)pTrace->Mode, (unsigned long)pTrace->ClkCfg);
	SysLogPrintf(SysLogGet(),
		"MPSL nvm: grtc %s inten3=%08lx pend3=%08lx\r\n",
		pStage, (unsigned long)pTrace->IntEn, (unsigned long)pTrace->IntPend);
	SysLogPrintf(SysLogGet(),
		"MPSL nvm: xo %s run=%08lx stat=%08lx ev=%lx inten=%08lx pend=%08lx\r\n",
		pStage, (unsigned long)pTrace->XoRun, (unsigned long)pTrace->XoStat,
		(unsigned long)pTrace->XoEvents, (unsigned long)pTrace->ClockIntEn,
		(unsigned long)pTrace->ClockIntPend);
}
#endif

struct NvmTrace_t {
	uint32_t Ipsr;
	uint32_t Primask;
	uint32_t Basepri;
	uint32_t Start;
	uint32_t Blocked;
	uint32_t Other;
	uint32_t LowIrq;
	uint32_t RtcIrq;
	uint32_t TimerIrq;
	uint32_t RadioIrq;
	uint32_t ClockIrq;
#if defined(NRF54L15_XXAA)
	NvmGrtcTrace_t Grtc;
#endif
};

static NvmTrace_t s_NvmTraceSubmit;
static uint32_t s_NvmTraceNumber = 0;

void nRFxRadioTraceSet(volatile nRFRadioTrace_t *pTrace)
{
	s_pRadioTrace = pTrace;
}

volatile nRFRadioTrace_t *nRFxRadioTraceGet(void)
{
	return s_pRadioTrace;
}

void nRFxRadioTraceAssert(uint32_t Source, const char *pFile, uint32_t Line)
{
	volatile nRFRadioTrace_t *trace = s_pRadioTrace;
	unsigned i;

	if (trace == nullptr)
	{
		return;
	}
	trace->AssertSource = 0;
	trace->AssertLine = Line;
	trace->AssertIpsr = __get_IPSR();
	trace->AssertPrimask = __get_PRIMASK();
	trace->AssertBasepri = __get_BASEPRI();
	for (i = 0; i < sizeof(trace->AssertFile) - 1 && pFile != nullptr && pFile[i] != 0; i++)
	{
		trace->AssertFile[i] = pFile[i];
	}
	trace->AssertFile[i] = 0;
	trace->AssertSource = Source;
}

static void NvmTraceCapture(NvmTrace_t *pTrace)
{
	pTrace->Ipsr = __get_IPSR();
	pTrace->Primask = __get_PRIMASK();
	pTrace->Basepri = __get_BASEPRI();
	pTrace->Start = s_NvmSigStart;
	pTrace->Blocked = s_NvmSigBlocked;
	pTrace->Other = s_NvmSigOther;
	pTrace->LowIrq = s_MpslLowIrqCount;
	pTrace->RtcIrq = s_MpslRtcIrqCount;
	pTrace->TimerIrq = s_MpslTimerIrqCount;
	pTrace->RadioIrq = s_MpslRadioIrqCount;
	pTrace->ClockIrq = s_MpslClockIrqCount;
#if defined(NRF54L15_XXAA)
	NvmGrtcTraceCapture(&pTrace->Grtc);
#endif
}

static void NvmTraceFailure(const char *pStage, int32_t Raw, int Res,
							uint32_t BudgetUs)
{
	NvmTrace_t trace;
	uint32_t lastSignal;
	uint32_t failureSignal;
	uint32_t length;
	uint32_t done;
	uint32_t lowPriority;
	uint32_t lowEnabled;
	uint32_t lowPending;
	uint32_t lowActive;
	uint32_t rtcPriority;
	uint32_t rtcEnabled;
	uint32_t rtcPending;
	uint32_t rtcActive;
	uint32_t clockPriority;
	uint32_t clockEnabled;
	uint32_t clockPending;
	uint32_t clockActive;
	uint32_t requestTimeout;
#if defined(NRF54L15_XXAA)
	unsigned i;
#endif
#if defined(NRF54L_SERIES) || defined(NRF5340_XXAA_NETWORK)
	IRQn_Type clockIrq = CLOCK_POWER_IRQn;
#else
	IRQn_Type clockIrq = POWER_CLOCK_IRQn;
#endif
#if defined(NRF54L_SERIES)
	IRQn_Type rtcIrq = GRTC_3_IRQn;
#else
	IRQn_Type rtcIrq = RTC0_IRQn;
#endif

	if (__get_IPSR() != 0U)
	{
		return;
	}

	// Read before printing: a late callback during UART output must not
	// change the meaning of subsequent lines. No interrupt masks are changed.
	NvmTraceCapture(&trace);
	lastSignal = s_NvmLastSignal;
	failureSignal = s_NvmFailureSignal;
	length = s_NvmNextReq.params.earliest.length_us;
	done = s_bNvmDone;
	lowPriority = NVIC_GetPriority(MPSL_LOW_PRIO_IRQn);
	lowEnabled = NVIC_GetEnableIRQ(MPSL_LOW_PRIO_IRQn);
	lowPending = NVIC_GetPendingIRQ(MPSL_LOW_PRIO_IRQn);
	lowActive = NVIC_GetActive(MPSL_LOW_PRIO_IRQn);
	rtcPriority = NVIC_GetPriority(rtcIrq);
	rtcEnabled = NVIC_GetEnableIRQ(rtcIrq);
	rtcPending = NVIC_GetPendingIRQ(rtcIrq);
	rtcActive = NVIC_GetActive(rtcIrq);
	clockPriority = NVIC_GetPriority(clockIrq);
	clockEnabled = NVIC_GetEnableIRQ(clockIrq);
	clockPending = NVIC_GetPendingIRQ(clockIrq);
	clockActive = NVIC_GetActive(clockIrq);
	requestTimeout = s_NvmNextReq.params.earliest.timeout_us;

	SysLogPrintf(SysLogGet(),
		"MPSL nvm: %s raw=%ld res=%d budget=%lu len=%lu\r\n",
		pStage, (long)Raw, Res, (unsigned long)BudgetUs,
		(unsigned long)length);
	SysLogPrintf(SysLogGet(),
		"MPSL nvm: start=%lu blocked=%lu other=%lu signal=%lu\r\n",
		(unsigned long)trace.Start, (unsigned long)trace.Blocked,
		(unsigned long)trace.Other, (unsigned long)failureSignal);
	SysLogPrintf(SysLogGet(),
		"MPSL nvm: op=%lu cb_start=%lu cb_block=%lu cb_other=%lu last=%08lx\r\n",
		(unsigned long)s_NvmTraceNumber,
		(unsigned long)(trace.Start - s_NvmTraceSubmit.Start),
		(unsigned long)(trace.Blocked - s_NvmTraceSubmit.Blocked),
		(unsigned long)(trace.Other - s_NvmTraceSubmit.Other),
		(unsigned long)lastSignal);
	SysLogPrintf(SysLogGet(),
		"MPSL nvm: submit ipsr=%lu pm=%lu bp=%02lx\r\n",
		(unsigned long)s_NvmTraceSubmit.Ipsr,
		(unsigned long)s_NvmTraceSubmit.Primask,
		(unsigned long)s_NvmTraceSubmit.Basepri);
	SysLogPrintf(SysLogGet(),
		"MPSL nvm: fail ipsr=%lu pm=%lu bp=%02lx done=%lu\r\n",
		(unsigned long)trace.Ipsr, (unsigned long)trace.Primask,
		(unsigned long)trace.Basepri, (unsigned long)done);
	SysLogPrintf(SysLogGet(),
		"MPSL nvm: irq low=%lu rtc=%lu timer=%lu radio=%lu\r\n",
		(unsigned long)(trace.LowIrq - s_NvmTraceSubmit.LowIrq),
		(unsigned long)(trace.RtcIrq - s_NvmTraceSubmit.RtcIrq),
		(unsigned long)(trace.TimerIrq - s_NvmTraceSubmit.TimerIrq),
		(unsigned long)(trace.RadioIrq - s_NvmTraceSubmit.RadioIrq));
	SysLogPrintf(SysLogGet(),
		"MPSL nvm: low prio=%lu en=%lu pend=%lu active=%lu\r\n",
		(unsigned long)lowPriority, (unsigned long)lowEnabled,
		(unsigned long)lowPending, (unsigned long)lowActive);
	SysLogPrintf(SysLogGet(),
		"MPSL nvm: rtc prio=%lu en=%lu pend=%lu active=%lu\r\n",
		(unsigned long)rtcPriority, (unsigned long)rtcEnabled,
		(unsigned long)rtcPending, (unsigned long)rtcActive);
	SysLogPrintf(SysLogGet(),
		"MPSL nvm: trace=2 wait_ms=%lu request_us=%lu\r\n",
		(unsigned long)MPSL_NVM_TIMEOUT_MS, (unsigned long)requestTimeout);
	SysLogPrintf(SysLogGet(),
		"MPSL nvm: clock count=%lu prio=%lu en=%lu pend=%lu active=%lu\r\n",
		(unsigned long)(trace.ClockIrq - s_NvmTraceSubmit.ClockIrq),
		(unsigned long)clockPriority, (unsigned long)clockEnabled,
		(unsigned long)clockPending, (unsigned long)clockActive);
#if defined(NRF54L15_XXAA)
	NvmGrtcTracePrint("submit", &s_NvmTraceSubmit.Grtc);
	NvmGrtcTracePrint("fail", &trace.Grtc);
	for (i = 0; i < 5; i++)
	{
		SysLogPrintf(SysLogGet(),
			"MPSL nvm: cc=%u submit=%08lx:%08lx en=%lx ev=%lx fail=%08lx:%08lx en=%lx ev=%lx\r\n",
			7 + i, (unsigned long)s_NvmTraceSubmit.Grtc.CcHigh[i],
			(unsigned long)s_NvmTraceSubmit.Grtc.CcLow[i],
			(unsigned long)s_NvmTraceSubmit.Grtc.CcEn[i],
			(unsigned long)s_NvmTraceSubmit.Grtc.CcEvent[i],
			(unsigned long)trace.Grtc.CcHigh[i], (unsigned long)trace.Grtc.CcLow[i],
			(unsigned long)trace.Grtc.CcEn[i], (unsigned long)trace.Grtc.CcEvent[i]);
	}
#endif
}

// Weak reference to the NVM interface. It is declared here on top of the
// declaration in nvm_mcu_intrf.h so that this file does not pull the NVM driver
// into the link: an application that does not use the driver has nothing to
// arbitrate, and the driver and its data then stay out.
__attribute__((weak)) void NvmMcuIntrfSetArbiter(NvmMcuIntrfArb_t pArb);

#if defined(NRF54L_SERIES) && NRF_POWER_HAS_CONST_LATENCY
static volatile uint8_t s_ConstLatRefs = 0;
#endif

// An earliest request one step long. Clamped to what MPSL accepts, and high
// priority so a bond write is not starved by low priority traffic.
static void NvmBuildReq(mpsl_timeslot_request_t *pReq, uint32_t LengthUs)
{
	if (LengthUs < MPSL_TIMESLOT_LENGTH_MIN_US)
	{
		LengthUs = MPSL_TIMESLOT_LENGTH_MIN_US;
	}
	if (LengthUs > MPSL_TIMESLOT_LENGTH_MAX_US)
	{
		LengthUs = MPSL_TIMESLOT_LENGTH_MAX_US;
	}

	pReq->request_type = MPSL_TIMESLOT_REQ_TYPE_EARLIEST;
	pReq->params.earliest.hfclk = MPSL_TIMESLOT_HFCLK_CFG_NO_GUARANTEE;
	pReq->params.earliest.priority = MPSL_TIMESLOT_PRIORITY_HIGH;
	pReq->params.earliest.length_us = LengthUs;
	pReq->params.earliest.timeout_us = MPSL_TIMESLOT_EARLIEST_TIMEOUT_MAX_US;
}

// Detach the operation and report it, if it asked to be reported. Runs where
// the operation finished, which for a granted window is timeslot priority, so
// it does nothing but hand the result over.
static void NvmOpFinish(int Res)
{
	NvmTimeslotOp_t *op = s_pNvmOp;

	if (op == nullptr)
	{
		return;
	}

	s_pNvmOp = nullptr;

	if (op->Done != nullptr)
	{
		op->Done(op->pCtx, Res);
	}
}

// Runs at timeslot priority with the radio idle. Short, no blocking calls,
// nothing that touches RADIO or TIMER0.
static mpsl_timeslot_signal_return_param_t *NvmTimeslotCb(
		mpsl_timeslot_session_id_t SessionId, uint32_t Signal)
{
	uint32_t remainUs;

	(void)SessionId;

	s_NvmLastSignal = Signal;

	switch (Signal)
	{
		case MPSL_TIMESLOT_SIGNAL_START:
		{
			s_NvmSigStart = s_NvmSigStart + 1;

			remainUs = 0U;

			if (s_pNvmOp != nullptr && s_pNvmOp->Step != nullptr)
			{
				remainUs = s_pNvmOp->Step(s_pNvmOp->pCtx);
			}

			if (remainUs == 0)
			{
				s_NvmResult = 0;
				s_bNvmDone = true;
				NvmOpFinish(0);
				s_NvmRetParam.callback_action = MPSL_TIMESLOT_SIGNAL_ACTION_END;
			}
			else
			{
				// More to do, an nRF52 page erase for one. Ask for another
				// window to carry on in.
				NvmBuildReq(&s_NvmNextReq, remainUs);
				s_NvmRetParam.callback_action = MPSL_TIMESLOT_SIGNAL_ACTION_REQUEST;
				s_NvmRetParam.params.request.p_next = &s_NvmNextReq;
			}
			break;
		}

		case MPSL_TIMESLOT_SIGNAL_BLOCKED:
		case MPSL_TIMESLOT_SIGNAL_CANCELLED:
			s_NvmSigBlocked = s_NvmSigBlocked + 1;
			// Could not be scheduled. Ask again; if it keeps failing the
			// caller gives up on its own bounded wait.
			NvmBuildReq(&s_NvmNextReq, s_pNvmOp != nullptr ?
						s_pNvmOp->StepBudgetUs : MPSL_TIMESLOT_LENGTH_MIN_US);
			s_NvmRetParam.callback_action = MPSL_TIMESLOT_SIGNAL_ACTION_REQUEST;
			s_NvmRetParam.params.request.p_next = &s_NvmNextReq;
			break;

		case MPSL_TIMESLOT_SIGNAL_SESSION_IDLE:
		case MPSL_TIMESLOT_SIGNAL_SESSION_CLOSED:
			s_NvmRetParam.callback_action = MPSL_TIMESLOT_SIGNAL_ACTION_NONE;
			break;

		case MPSL_TIMESLOT_SIGNAL_OVERSTAYED:
		case MPSL_TIMESLOT_SIGNAL_INVALID_RETURN:
		default:
			s_NvmSigOther = s_NvmSigOther + 1;
			s_NvmSigAbnormal = Signal;
			s_NvmFailureSignal = Signal;
			s_NvmResult = -EIO;
			s_bNvmDone = true;
			NvmOpFinish(-EIO);
			s_NvmRetParam.callback_action = MPSL_TIMESLOT_SIGNAL_ACTION_END;
			break;
	}

	// Wake the waiter: this is a higher priority context, so its WFE needs
	// the event set explicitly.
	if (s_bNvmDone)
	{
		__SEV();
	}

	return &s_NvmRetParam;
}

// What the memory interface calls. One operation at a time, which the
// interface already serialises through its own busy latch.
static int NvmArbiterRun(void *pRequest)
{
	NvmTimeslotOp_t *pOp;
	int32_t r;
	uint32_t elapsed;
	int result;

	pOp = static_cast<NvmTimeslotOp_t *>(pRequest);

	if (pOp == nullptr || pOp->Step == nullptr)
	{
		return -EINVAL;
	}
	if (s_bNvmSessionOpen == false)
	{
		return -ENODEV;
	}

	NvmTraceCapture(&s_NvmTraceSubmit);
	s_NvmTraceNumber++;
	s_NvmLastSignal = UINT32_MAX;

	s_bNvmDone = false;
	s_NvmResult = 0;
	s_NvmRequestError = 0;
	s_NvmFailureSignal = UINT32_MAX;
	s_pNvmOp = pOp;
	__DMB();

	NvmBuildReq(&s_NvmNextReq, pOp->StepBudgetUs);

	r = mpsl_timeslot_request(s_NvmSessionId, &s_NvmNextReq);
	if (r != 0)
	{
		s_pNvmOp = nullptr;
		NvmTraceFailure("request", r, -EIO, pOp->StepBudgetUs);

		return -EIO;
	}

	if (pOp->Done != nullptr)
	{
		// Under way. The signal handler runs it and reports it, so the
		// caller is not held while the memory works.
		return NVM_INTRF_OP_STARTED;
	}

	elapsed = 0U;
	while (s_bNvmDone == false)
	{
		if (elapsed >= MPSL_NVM_TIMEOUT_MS * 1000UL)
		{
			// Detach first: a late grant then finds no work, reports done
			// and ends its window without touching anything of ours.
			s_pNvmOp = nullptr;

			NvmTraceFailure("timeout", s_NvmRequestError, -ETIMEDOUT,
							pOp->StepBudgetUs);

			return -ETIMEDOUT;
		}
		usDelay(100);
		elapsed += 100;
	}

	result = s_NvmResult;

	if (result != 0)
	{
		NvmTraceFailure("complete", s_NvmRequestError, result,
						pOp->StepBudgetUs);
	}

	return result;
}

int MpslNvmArbiterStart(void)
{
	if (s_bNvmSessionOpen)
	{
		return 0;
	}

	if (&NvmMcuIntrfSetArbiter == nullptr)
	{
		// The NVM driver is not part of this application. No session is
		// opened, nothing writes the memory behind the radio.
		return 0;
	}

	int32_t r = mpsl_timeslot_session_count_set(s_NvmSessionMem, 1);
	if (r != 0)
	{
		DEBUG_PRINTF("MPSL nvm: session_count_set %ld\r\n", (long)r);

		return -EIO;
	}

	r = mpsl_timeslot_session_open(NvmTimeslotCb, &s_NvmSessionId);
	if (r != 0)
	{
		DEBUG_PRINTF("MPSL nvm: session_open %ld\r\n", (long)r);

		return -EIO;
	}

	s_bNvmSessionOpen = true;

	NvmMcuIntrfSetArbiter(NvmArbiterRun);

	return 0;
}

void MpslNvmArbiterStop(void)
{
	if (s_bNvmSessionOpen == false)
	{
		return;
	}

	NvmMcuIntrfSetArbiter(nullptr);

	// Whatever was in flight is not going to finish now. Fail it and say so
	// before the session goes, or the driver waits for a completion that
	// nothing is left to deliver. Both forms of waiting: NvmOpFinish reports
	// an operation that asked to be called back, and the result and done
	// flag release a synchronous submitter sitting in its wait loop, which
	// NvmOpFinish leaves alone because that operation has no Done. Setting
	// them when nothing waits is harmless; the next submit resets both.
	s_NvmResult = -ECANCELED;
	s_bNvmDone = true;
	NvmOpFinish(-ECANCELED);

	(void)mpsl_timeslot_session_close(s_NvmSessionId);

	s_bNvmSessionOpen = false;
}

static void MpslAssert(const char * const file, const uint32_t line)
{
	const char *name = file == nullptr ? "(unknown)" : file;
	const char *p;

	s_MpslAssertInfo.pFile = file;
	s_MpslAssertInfo.Line = line;
	s_MpslAssertInfo.Ipsr = __get_IPSR();
	s_MpslAssertInfo.Primask = __get_PRIMASK();
	s_MpslAssertInfo.Basepri = __get_BASEPRI();

	// Keep the source name and line within the bench's 128-byte log record.
	// The full path is retained above for inspection with a debugger.
	for (p = name; *p != 0; p++)
	{
		if (*p == '/' || *p == '\\')
		{
			name = p + 1;
		}
	}
	nRFxRadioTraceAssert(NRF_RADIO_TRACE_ASSERT_MPSL, name, line);
	SysLogPrintf(SysLogGet(),
		"MPSL ASSERT: line=%lu ipsr=%lu pm=%lu bp=%lu file=%.64s\r\n",
		(unsigned long)line, (unsigned long)s_MpslAssertInfo.Ipsr,
		(unsigned long)s_MpslAssertInfo.Primask,
		(unsigned long)s_MpslAssertInfo.Basepri, name);
	while(1);
}

bool MpslInit(void)
{
	int32_t res = 0;
	uint8_t revision[MPSL_BUILD_REVISION_SIZE];
	char revisionText[MPSL_BUILD_REVISION_SIZE * 2 + 1];
	const char *hex = "0123456789abcdef";
	unsigned i;

	mpsl_clock_lfclk_cfg_t lfclk = {MPSL_CLOCK_LF_SRC_RC, 0,};
	OscDesc_t const *lfosc = GetLowFreqOscDesc();
#if defined(NRF52_SERIES)
	bool externalClock;
#endif

	// Read the revision from the linked archive, not from a header version.
	res = mpsl_build_revision_get(revision);
	if (res == 0)
	{
		for (i = 0; i < sizeof(revision); i++)
		{
			revisionText[i * 2] = hex[revision[i] >> 4];
			revisionText[i * 2 + 1] = hex[revision[i] & 15U];
		}
		revisionText[sizeof(revisionText) - 1] = 0;
		SysLogPrintf(SysLogGet(), "MPSL: build=%s\r\n", revisionText);
	}
	else
	{
		SysLogPrintf(SysLogGet(), "MPSL: build revision error=%ld\r\n", (long)res);
	}

	// Set default clock based on system oscillator settings
	if (lfosc->Type == OSC_TYPE_RC)
	{
		lfclk.source = MPSL_CLOCK_LF_SRC_RC;
		lfclk.rc_ctiv = MPSL_RECOMMENDED_RC_CTIV;
		lfclk.rc_temp_ctiv = MPSL_RECOMMENDED_RC_TEMP_CTIV;
	}
	else
	{
		lfclk.accuracy_ppm = lfosc->Accuracy;
		lfclk.source = MPSL_CLOCK_LF_SRC_XTAL;
	}

	lfclk.skip_wait_lfclk_started = MPSL_DEFAULT_SKIP_WAIT_LFCLK_STARTED;

#if defined(NRF52_SERIES)
	// Register the same shared clock controller for LFRC and LFXO.
	// Calibration and HFCLK references remain with the MCU clock code.
	externalClock = lfosc->Type == OSC_TYPE_XTAL ||
		lfosc->Type == OSC_TYPE_RC;
	if (nRFxMpslExternalClockGet())
	{
		return false;
	}
	if (externalClock)
	{
		s_MpslExternalLf.accuracy_ppm = lfosc->Accuracy;
		res = mpsl_clock_ctrl_source_register(&s_MpslExternalLf,
			&s_MpslExternalHf);
		if (res != 0)
		{
			return false;
		}
		nRFxMpslExternalClockSet(true);
	}
#endif

	mpsl_fem_init();

	DEBUG_PRINTF("mpsl_init\r\n");

	// Initialize Nordic multi-protocol support library (MPSL)
#ifdef NRF54L_SERIES
	//NVIC_DisableIRQ(GRTC_3_IRQn);
	//NVIC_SetPriority(GRTC_3_IRQn, MPSL_HIGH_IRQ_PRIORITY);
	//NVIC_EnableIRQ(GRTC_3_IRQn);
	//NRF_GRTC->INTENSET3 = 0xF80;
	NRF_GRTC->MODE |= 2;
	NRF_GRTC->TASKS_START = 1;


	// Check mpsl_init before the latency call, which used to overwrite res and
	// leave the check below testing the wrong result: a failed mpsl_init went
	// through as success on this part.
	res = mpsl_init(&lfclk, SWI00_IRQn, MpslAssert);
	if (res < 0)
	{
		DEBUG_PRINTF("mpsl_init failed %d\r\n", (int)res);

		return false;
	}

	// Latency is a tuning hint. A refusal leaves the default in place, so
	// report it rather than fail the whole bring-up. This one reports its
	// error as 1, not as a negative errno, so test against zero.
	int32_t lat = mpsl_clock_hfclk_latency_set(MPSL_CLOCK_HF_LATENCY_TYPICAL);
	if (lat != 0)
	{
		DEBUG_PRINTF("mpsl_clock_hfclk_latency_set failed %d\r\n", (int)lat);
	}
//	mpsl_pan_rfu();
#else
	// The low priority line must be a real NVIC interrupt: MPSL pends it
	// through the NVIC, and CMSIS silently ignores that for a system
	// exception, so with PendSV the low priority processing never ran. Every
	// signal delivered through it starved: BLOCKED, CANCELLED and the session
	// idle transition, which is why a timeslot session worked exactly once
	// and every request after the first failed.
#if defined(NRF52_SERIES)
	res = mpsl_init(externalClock ? nullptr : &lfclk,
		MPSL_LOW_PRIO_IRQn, MpslAssert);
#else
	res = mpsl_init(&lfclk, MPSL_LOW_PRIO_IRQn, MpslAssert);
#endif
#endif
	DEBUG_PRINTF("mpsl_init res = %x\r\n", res);

	if (res < 0)
	{
#if defined(NRF52_SERIES)
		if (externalClock)
		{
			(void)mpsl_clock_ctrl_source_unregister();
			nRFxMpslExternalClockSet(false);
		}
#endif
		return false;
	}

#ifdef NRF52_SERIES
	// The shared POWER_CLOCK vector calls nRFClockIrqHandler. A priority
	// already set by mpsl_init is kept.
	nRFPowerClockIrqEnable(MPSL_HIGH_IRQ_PRIORITY + 4);
#endif

#if 0
	static uint8_t timeslot_context = 0;
	res = mpsl_timeslot_session_count_set((void *) timeslot_context,
			MPSL_TIMESLOT_SESSION_COUNT);
#endif


#ifdef NRF54L_SERIES
	NVIC_SetPriority(SWI00_IRQn, MPSL_HIGH_IRQ_PRIORITY + 4);
	NVIC_EnableIRQ(SWI00_IRQn);
	NVIC_SetPriority(CLOCK_POWER_IRQn, MPSL_HIGH_IRQ_PRIORITY + 4);
	NVIC_EnableIRQ(CLOCK_POWER_IRQn);

	//NVIC_SetPriority(TIMER10_IRQn, MPSL_HIGH_IRQ_PRIORITY);
	//NVIC_EnableIRQ(TIMER10_IRQn);
	NVIC_SetPriority(RADIO_0_IRQn, MPSL_HIGH_IRQ_PRIORITY);
	NVIC_EnableIRQ(RADIO_0_IRQn);
#else
	NVIC_SetPriority(MPSL_LOW_PRIO_IRQn, MPSL_HIGH_IRQ_PRIORITY + 15);
	NVIC_EnableIRQ(MPSL_LOW_PRIO_IRQn);
#endif

#if defined(NRF52_SERIES)
	// LFRC needs an initial calibration after MPSL starts. The clock
	// interrupt completes it and MpslLfCalibrationIrq schedules repeats.
	if (externalClock && lfosc->Type == OSC_TYPE_RC)
	{
		nRFxMpslLfclkCalibrationStart();
	}
#endif

	return true;
}

// Started callback of the crystal request, the request waits on
// mpsl_clock_hfclk_src_is_running instead
static void nRFxMpslHfxoStarted(mpsl_clock_evt_type_t EvtType)
{
	(void)EvtType;
}

// Once MPSL is initialized it owns CLOCK
bool nRFxMpslActive(void)
{
	return mpsl_is_initialized();
}

// The crystal of SystemHighFreqClockEnable. Once MPSL is initialized it owns
// CLOCK, the request and the release then go through it.
int nRFxMpslHfxo(bool bOn)
{
	int i;
	uint32_t running;

	if (mpsl_is_initialized() == false)
	{
		return -1;
	}
#if defined(NRF52_SERIES)
	// Internal MPSL HFCLK APIs are forbidden after external driver setup.
	if (nRFxMpslExternalClockGet())
	{
		return -1;
	}
#endif

	if (bOn == false)
	{
		return mpsl_clock_hfclk_src_release(MPSL_CLOCK_HF_SRC_XO) == 0 ? 0 : 1;
	}

	if (mpsl_clock_hfclk_src_request(MPSL_CLOCK_HF_SRC_XO, nRFxMpslHfxoStarted) != 0)
	{
		return 1;
	}

	for (i = 0; i < NRF_MPSL_HFXO_WAIT_LOOPS; i++)
	{
		running = 0U;
		if (mpsl_clock_hfclk_src_is_running(MPSL_CLOCK_HF_SRC_XO, &running) != 0)
		{
			(void)mpsl_clock_hfclk_src_release(MPSL_CLOCK_HF_SRC_XO);
			return 1;
		}
		if (running != 0U)
		{
			return 0;
		}
	}

	(void)mpsl_clock_hfclk_src_release(MPSL_CLOCK_HF_SRC_XO);
	return 1;
}

extern "C" {

#ifdef NRF54L_SERIES
void SWI00_IRQHandler(void)
#else
void MPSL_LOW_PRIO_IRQHandler(void)
#endif
{
	volatile nRFRadioTrace_t *trace = s_pRadioTrace;

	if (trace != nullptr)
	{
		trace->LowEnter = trace->LowEnter + 1;
	}
	s_MpslLowIrqCount = s_MpslLowIrqCount + 1;
	DEBUG_PRINTF("mpsl_low_priority_process\r\n");
	mpsl_low_priority_process();
	if (trace != nullptr)
	{
		trace->LowExit = trace->LowExit + 1;
	}
}

#ifdef NRF54L_SERIES
void RADIO_0_IRQHandler(void)
#else
void RADIO_IRQHandler(void)
#endif
{
	volatile nRFRadioTrace_t *trace = s_pRadioTrace;

	if (trace != nullptr)
	{
		trace->RadioEnter = trace->RadioEnter + 1;
	}
	s_MpslRadioIrqCount = s_MpslRadioIrqCount + 1;
	DEBUG_PRINTF("MPSL_IRQ_RADIO_Handler\r\n");
	MPSL_IRQ_RADIO_Handler();
	if (trace != nullptr)
	{
		trace->RadioExit = trace->RadioExit + 1;
	}
}

// The nRF5340 network core names the vector CLOCK_POWER, as the nRF54L does.
// Under any other name the vector stays on the default handler, MPSL never
// sees the HFCLK started event and the radio never gets its clock.
#if defined(NRF54L_SERIES) || defined(NRF5340_XXAA_NETWORK)
void CLOCK_POWER_IRQHandler(void)
#elif defined(NRF52_SERIES)
// The nRF52 vector is shared with the USB cable events, see
// power_clock_irq_nrf52.h. This is the clock part.
void nRFClockIrqHandler(void)
#else
void POWER_CLOCK_IRQHandler()
#endif
{
	volatile nRFRadioTrace_t *trace = s_pRadioTrace;

	if (trace != nullptr)
	{
		trace->ClockEnter = trace->ClockEnter + 1;
	}
	DEBUG_PRINTF("MPSL_IRQ_CLOCK_Handler\r\n");
	s_MpslClockIrqCount = s_MpslClockIrqCount + 1;
#if defined(NRF52_SERIES)
	MpslLfCalibrationIrq();
#endif
	MPSL_IRQ_CLOCK_Handler();
	if (trace != nullptr)
	{
		trace->ClockExit = trace->ClockExit + 1;
	}
}

#ifdef NRF54L_SERIES
void GRTC_3_IRQHandler(void)
#else
void RTC0_IRQHandler(void)
#endif
{
	volatile nRFRadioTrace_t *trace = s_pRadioTrace;

	if (trace != nullptr)
	{
		trace->RtcEnter = trace->RtcEnter + 1;
	}
	s_MpslRtcIrqCount = s_MpslRtcIrqCount + 1;
	DEBUG_PRINTF("MPSL_IRQ_RTC0_Handler\r\n");
	MPSL_IRQ_RTC0_Handler();
	if (trace != nullptr)
	{
		trace->RtcExit = trace->RtcExit + 1;
	}
}

#ifdef NRF54L15_XXAA
void TIMER10_IRQHandler(void)
#else
void TIMER0_IRQHandler(void)
#endif
{
	volatile nRFRadioTrace_t *trace = s_pRadioTrace;

	if (trace != nullptr)
	{
		trace->TimerEnter = trace->TimerEnter + 1;
	}
	s_MpslTimerIrqCount = s_MpslTimerIrqCount + 1;
	DEBUG_PRINTF("TIMER10_IRQHandler\r\n");
	MPSL_IRQ_TIMER0_Handler();
	if (trace != nullptr)
	{
		trace->TimerExit = trace->TimerExit + 1;
	}
}

#if defined(NRF54L_SERIES)
// Constant latency is driven straight through the POWER HAL here rather than
// through nrfx_power. The only reason nrfx_power was linked into this build was
// these two register pokes, and on this nrfx it also defines its own
// CLOCK_POWER_IRQHandler, which collides with the MPSL one above. Talking to the
// HAL keeps the constant latency behaviour and lets nrfx_power stay out of the
// SDC library, so MPSL owns the shared interrupt vector.
#if NRF_POWER_HAS_CONST_LATENCY
static void ConstLatRequest(void)
{
	if (s_ConstLatRefs++ == 0)
	{
		nrf_power_task_trigger(NRF_POWER, NRF_POWER_TASK_CONSTLAT);
	}
}

static void ConstLatFree(void)
{
	if (s_ConstLatRefs > 0 && --s_ConstLatRefs == 0)
	{
		nrf_power_task_trigger(NRF_POWER, NRF_POWER_TASK_LOWPWR);
	}
}
#else
static void ConstLatRequest(void) {}
static void ConstLatFree(void) {}
#endif

/** @brief MPSL requesting CONSTLAT to be on.
 *
 * MPSL calls this when it needs constant latency, only on nRF54L Series.
 */
void mpsl_constlat_request_callback(void)
{
	ConstLatRequest();
}

/** @brief De-request CONSTLAT. MPSL calls this when it no longer needs it. */
void mpsl_lowpower_request_callback(void)
{
	ConstLatFree();
}

/** @brief MPSL requesting the low latency (constant latency) mode.
 *
 * Newer MPSL libraries call these two instead of the constlat / lowpower pair
 * above. Both name pairs are provided; the linker drops whichever the library
 * does not reference.
 */
void mpsl_low_latency_acquire_callback(void)
{
	ConstLatRequest();
}

void mpsl_low_latency_release_callback(void)
{
	ConstLatFree();
}
#endif

}	// extern "C"
