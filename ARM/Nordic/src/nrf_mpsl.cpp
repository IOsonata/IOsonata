/**-------------------------------------------------------------------------
@file	nrf_mpsl.cpp

@brief	Nordic MPSL initialization, interrupt handlers and NVM timeslots.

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

#if defined(NRF71_SERIES)
static uint32_t s_MramAutoPowerDown;
static bool s_bRadioLatency;
#endif

#if defined(NRF52_SERIES)
#include "mpsl_clock.h"

#if defined(NRFX_LFRC_CAL_LOG)
#include "app_evt_handler.h"
#include "syslog.h"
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
#if defined(NRF71_SERIES)
#include "hal/nrf_power.h"
#include "radio_nrf71.h"
#else
#include "nrfx_power.h"
#endif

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
#include "syslog.h"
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
static volatile bool s_bNvmRequest = false;

// What the callback saw. Recorded rather than printed: it runs at timeslot
// priority, where sending anything to a UART would overstay the window.
static volatile uint32_t s_NvmSigStart = 0;
static volatile uint32_t s_NvmSigBlocked = 0;
static volatile uint32_t s_NvmSigOther = 0;
static volatile uint32_t s_NvmSigAbnormal = 0;

// Weak reference to the NVM interface. It is declared here on top of the
// declaration in nvm_mcu_intrf.h so that this file does not pull the NVM driver
// into the link: an application that does not use the driver has nothing to
// arbitrate, and the driver and its data then stay out.
__attribute__((weak)) void NvmMcuIntrfSetArbiter(NvmMcuIntrfArb_t pArb);

#if (defined(NRF54L_SERIES) || defined(NRF71_SERIES)) && NRF_POWER_HAS_CONST_LATENCY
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
	s_bNvmRequest = false;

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
				// EARLIEST is not allowed inside a timeslot. End this
				// window; SESSION_IDLE will wake the low-priority handler.
				NvmBuildReq(&s_NvmNextReq, remainUs);
				s_bNvmRequest = true;
				s_NvmRetParam.callback_action = MPSL_TIMESLOT_SIGNAL_ACTION_END;
			}
			break;
		}

		case MPSL_TIMESLOT_SIGNAL_BLOCKED:
		case MPSL_TIMESLOT_SIGNAL_CANCELLED:
			s_NvmSigBlocked = s_NvmSigBlocked + 1;
			// Low-priority signals must return NONE. Submit the retry
			// only after mpsl_low_priority_process has returned.
			if (s_pNvmOp != nullptr)
			{
				NvmBuildReq(&s_NvmNextReq, s_pNvmOp->StepBudgetUs);
				s_bNvmRequest = true;
			}
			s_NvmRetParam.callback_action = MPSL_TIMESLOT_SIGNAL_ACTION_NONE;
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
			s_NvmResult = -EIO;
			s_bNvmDone = true;
			NvmOpFinish(-EIO);
			// INVALID_RETURN has already ended the slot. Returning END
			// again can produce another invalid return indefinitely.
			s_NvmRetParam.callback_action = MPSL_TIMESLOT_SIGNAL_ACTION_NONE;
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

// Retry after MPSL has finished its low-priority callbacks. SDC's existing
// entry guard prevents this interrupt from preempting controller calls.
static void NvmTimeslotRequest(void)
{
	int32_t res;

	if (s_bNvmRequest == false || s_pNvmOp == nullptr ||
		s_bNvmSessionOpen == false)
	{
		return;
	}

	s_bNvmRequest = false;
	res = mpsl_timeslot_request(s_NvmSessionId, &s_NvmNextReq);
	if (res != 0)
	{
		s_NvmResult = -EIO;
		s_bNvmDone = true;
		NvmOpFinish(-EIO);
		__SEV();
	}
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

	s_bNvmDone = false;
	s_NvmResult = 0;
	s_pNvmOp = pOp;
	__DMB();

	NvmBuildReq(&s_NvmNextReq, pOp->StepBudgetUs);

	r = mpsl_timeslot_request(s_NvmSessionId, &s_NvmNextReq);
	if (r != 0)
	{
		s_pNvmOp = nullptr;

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
			s_bNvmRequest = false;

			DEBUG_PRINTF("MPSL nvm: timeout, start %lu blocked %lu other %lu\r\n",
						 (unsigned long)s_NvmSigStart,
						 (unsigned long)s_NvmSigBlocked,
						 (unsigned long)s_NvmSigOther);

			return -ETIMEDOUT;
		}
		usDelay(100);
		elapsed += 100;
	}

	result = s_NvmResult;

	if (result != 0)
	{
		DEBUG_PRINTF("MPSL nvm: failed %d, abnormal signal %lu\r\n",
					 result, (unsigned long)s_NvmSigAbnormal);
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
	DEBUG_PRINTF("MPSL Fault: %s, %d\n", file, line);
	while(1);
}

bool MpslInit(void)
{
	int32_t res;
	mpsl_clock_lfclk_cfg_t lfclk = {};
	OscDesc_t const *lfosc = GetLowFreqOscDesc();
#if defined(NRF52_SERIES)
	bool externalClock;
#endif
#if defined(NRF54L_SERIES) || defined(NRF71_SERIES)
	uint32_t grtcWakeTime;
#endif

#if defined(NRF71_SERIES)
	if (mpsl_is_initialized())
	{
		return false;
	}
#endif

	// Set default clock based on system oscillator settings
	if (lfosc->Type == OSC_TYPE_RC)
	{
		lfclk.source = MPSL_CLOCK_LF_SRC_RC;
		lfclk.rc_ctiv = MPSL_RECOMMENDED_RC_CTIV;
		lfclk.rc_temp_ctiv = MPSL_RECOMMENDED_RC_TEMP_CTIV;
#if defined(NRF71_SERIES)
		lfclk.accuracy_ppm = lfosc->Accuracy != 0U ? lfosc->Accuracy :
			MPSL_DEFAULT_CLOCK_ACCURACY_PPM;
#endif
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

#if defined(NRF54L_SERIES) || defined(NRF71_SERIES)
	// Keep SYSCOUNTER running while the CPU is awake. Allow at least
	// four LFCLK cycles for wakeup and one more cycle before timeout.
	grtcWakeTime = NRF_GRTC->WAKETIME;
	if (grtcWakeTime < 4U)
	{
		grtcWakeTime = 4U;
	}
	// Extend the timeout before increasing the wake time.
	if (NRF_GRTC->TIMEOUT <= grtcWakeTime)
	{
		NRF_GRTC->TIMEOUT = grtcWakeTime + 1U;
	}
	NRF_GRTC->WAKETIME = grtcWakeTime;
	NRF_GRTC->MODE |= GRTC_MODE_SYSCOUNTEREN_Msk |
		(GRTC_MODE_AUTOEN_CpuActive << GRTC_MODE_AUTOEN_Pos);
	NRF_GRTC->TASKS_START = 1U;
#endif

#if defined(NRF71_SERIES)
	nRF71RadioAntennaInit();

	// MPSL enables both clock interrupts during initialization.
	NVIC_SetPriority(LFRC_IRQn, MPSL_HIGH_IRQ_PRIORITY + 4);
	NVIC_SetPriority(CLOCK_POWER_IRQn, MPSL_HIGH_IRQ_PRIORITY + 4);
#endif

#if defined(NRF52_SERIES)
	res = mpsl_init(externalClock ? nullptr : &lfclk,
		MPSL_LOW_PRIO_IRQn, MpslAssert);
#else
	res = mpsl_init(&lfclk, MPSL_LOW_PRIO_IRQn, MpslAssert);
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

#if defined(NRF54L_SERIES) || defined(NRF71_SERIES)
	// MPSL keeps its default HFXO startup time on error.
	res = mpsl_clock_hfclk_latency_set(MPSL_CLOCK_HF_LATENCY_TYPICAL);
	if (res != 0)
	{
		DEBUG_PRINTF("mpsl_clock_hfclk_latency_set failed %d\r\n", (int)res);
	}

	NVIC_SetPriority(MPSL_LOW_PRIO_IRQn, MPSL_HIGH_IRQ_PRIORITY + 4);
	NVIC_EnableIRQ(MPSL_LOW_PRIO_IRQn);
#if defined(NRF71_SERIES)
	NVIC_EnableIRQ(LFRC_IRQn);
	NVIC_SetPriority(GRTC_3_IRQn, MPSL_HIGH_IRQ_PRIORITY);
	NVIC_EnableIRQ(GRTC_3_IRQn);
	NVIC_SetPriority(TIMER10_IRQn, MPSL_HIGH_IRQ_PRIORITY);
	NVIC_EnableIRQ(TIMER10_IRQn);
#else
	NVIC_SetPriority(CLOCK_POWER_IRQn, MPSL_HIGH_IRQ_PRIORITY + 4);
#endif
	NVIC_EnableIRQ(CLOCK_POWER_IRQn);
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

void MPSL_LOW_PRIO_IRQHandler(void)
{
	DEBUG_PRINTF("mpsl_low_priority_process\r\n");
	mpsl_low_priority_process();
	NvmTimeslotRequest();
}

#if defined(NRF54L_SERIES) || defined(NRF71_SERIES)
void RADIO_0_IRQHandler(void)
#else
void RADIO_IRQHandler(void)
#endif
{
	DEBUG_PRINTF("MPSL_IRQ_RADIO_Handler\r\n");
	MPSL_IRQ_RADIO_Handler();
}

#if defined(NRF54L_SERIES) || defined(NRF71_SERIES) || defined(NRF5340_XXAA_NETWORK)
void CLOCK_POWER_IRQHandler(void)
#elif defined(NRF52_SERIES)
// The nRF52 vector is shared with the USB cable events, see
// power_clock_irq_nrf52.h. This is the clock part.
void nRFClockIrqHandler(void)
#else
void POWER_CLOCK_IRQHandler()
#endif
{
	DEBUG_PRINTF("MPSL_IRQ_CLOCK_Handler\r\n");
#if defined(NRF52_SERIES)
	MpslLfCalibrationIrq();
#endif
	MPSL_IRQ_CLOCK_Handler();
}

#if defined(NRF71_SERIES)
void LFRC_IRQHandler(void)
{
	MPSL_IRQ_CLOCK_Handler();
}
#endif

#if defined(NRF54L_SERIES) || defined(NRF71_SERIES)
void GRTC_3_IRQHandler(void)
#else
void RTC0_IRQHandler(void)
#endif
{
	DEBUG_PRINTF("MPSL_IRQ_RTC0_Handler\r\n");
	MPSL_IRQ_RTC0_Handler();
}

#if defined(NRF54L15_XXAA) || defined(NRF71_SERIES)
void TIMER10_IRQHandler(void)
#else
void TIMER0_IRQHandler(void)
#endif
{
	DEBUG_PRINTF("TIMER10_IRQHandler\r\n");
	MPSL_IRQ_TIMER0_Handler();
}

#if defined(NRF54L_SERIES) || defined(NRF71_SERIES)
// Use the POWER tasks directly. MPSL owns CLOCK_POWER_IRQHandler.
#if NRF_POWER_HAS_CONST_LATENCY
static void ConstLatRequest(void)
{
	uint8_t refs = s_ConstLatRefs;

	s_ConstLatRefs = refs + 1;
	if (refs == 0)
	{
		nrf_power_task_trigger(NRF_POWER, NRF_POWER_TASK_CONSTLAT);
	}
}

static void ConstLatFree(void)
{
	uint8_t refs = s_ConstLatRefs;

	if (refs == 0)
	{
		return;
	}
	s_ConstLatRefs = refs - 1;
	if (refs == 1)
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
#if defined(NRF71_SERIES)
	// MPSL may issue a single release for consecutive radio events.
	if (s_bRadioLatency)
	{
		return;
	}
	s_bRadioLatency = true;
	s_MramAutoPowerDown = NRF_MRAMC->POWER.AUTOPOWERDOWN;
	NRF_MRAMC->POWER.AUTOPOWERDOWN = s_MramAutoPowerDown & ~MRAMC_POWER_AUTOPOWERDOWN_ENABLE_Msk;
	nRF71RadioAntennaSelect(true);
#endif
	ConstLatRequest();
}

void mpsl_low_latency_release_callback(void)
{
#if defined(NRF71_SERIES)
	if (!s_bRadioLatency)
	{
		return;
	}
	nRF71RadioAntennaSelect(false);
	NRF_MRAMC->POWER.AUTOPOWERDOWN = s_MramAutoPowerDown;
	s_bRadioLatency = false;
#endif
	ConstLatFree();
}
#endif

}	// extern "C"
