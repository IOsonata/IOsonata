/**-------------------------------------------------------------------------
@file	timer_nrfx.cpp

@brief	timer implementation on Nordic nRFx series

Low freq timers, RTC, are assigned to device number from 0 to TIMER_NRFX_RTC_MAX - 1
High freq timers, TIMER, are assigned to device number from TIMER_NRFX_RTC_MAX to
TIMER_NRFX_RTC_MAX + TIMER_NRFX_HF_MAX -1

Device number mapping as follow:

DevNo		nRF52832 hardware		Clock type		Max Freq (Hz)	Used by SoftDevice
  0			RTC0					LFCLK			32k				Y
  1			RTC1					LFCLK			32k				Y
  2			RTC2					LFCLK			32k
  3			TIMER0					HFCLK			16M				Y
  4			TIMER1					HFCLK			16M
  5			TIMER2					HFCLK			16M
  6			TIMER3					HFCLK			16M
  7			TIMER4					HFCLK			16M

@author	Hoang Nguyen Hoan
@date	Sep. 7, 2017

@license

MIT License

Copyright (c) 2017 I-SYST inc. All rights reserved.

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
#ifdef __ICCARM__
#include "intrinsics.h"
#endif

#include "nrf.h"

#include "timer_nrfx.h"
#include "coredev/system_core_clock.h"
#include "nrf_mpsl.h"

// Timers the radio stack, SoftDevice or MPSL, uses directly while it runs.
// The stack does not take them with TimerInit.
#if defined(NRF54L_SERIES) || defined(NRF71_SERIES)
#define NRFX_TIMER_STACK_LF_DEVNO	(TIMER_NRFX_RTC_MAX - 1)	// GRTC timer 3
#define NRFX_TIMER_STACK_HF_DEVNO	(TIMER_NRFX_RTC_MAX + 1)	// TIMER10
#else
#define NRFX_TIMER_STACK_LF_DEVNO	0							// RTC0
#define NRFX_TIMER_STACK_HF_DEVNO	TIMER_NRFX_RTC_MAX			// TIMER0
#endif

// The SoftDevice handler is linked only by a SoftDevice application
#if defined(SOFTDEVICE_PRESENT) && SOFTDEVICE_PRESENT
extern "C" bool nrf_sdh_is_enabled(void);
#pragma weak nrf_sdh_is_enabled
#endif

// Setup time of a delay on each timer in nsec, DevNo order: TimerInit sets
// it in TimerDev_t nsSetup. TimerTest prints the value of each timer. The
// values depend on the MCU, 0 until measured.
static const int32_t s_nRFxTimerSetup[TIMER_NRFX_RTC_MAX + TIMER_NRFX_HF_MAX] = {
#if defined(NRF52832_XXAA)
	// nRF52832 at 64 MHz, average of two TimerTest runs, November 29, 2026,
	// with the timers tried before each one held. The 1 s delay runs an RTC
	// at 32768 Hz and a TIMER at 31250 Hz, a whole number of ticks.
	110906, 114374, 115938,				// RTC0, RTC1, RTC2
	70344, 72250, 74500, 88532, 90375	// TIMER0 to TIMER4
#elif defined(NRF52840_XXAA)
	// nRF52840 DK at 64 MHz, average of two TimerTest runs, November 29,
	// 2026, measured as on the nRF52832
	131719, 125875, 150812,				// RTC0, RTC1, RTC2
	69688, 71813, 73969, 87906, 89469	// TIMER0 to TIMER4
#elif defined(NRF5340_XXAA_NETWORK)
	// nRF5340 Audio DK network core at 64 MHz, average of two TimerTest
	// runs, November 29, 2026. The RTC values stay 0: their 1 s delays were
	// 280 to 305 us short, the LFRC rate of the LFXO fallback in that run
	// against the HF timer, not a setup time.
	0, 0,						// RTC0, RTC1
	184906, 187188, 189406		// TIMER0 to TIMER2
#elif defined(NRF5340_XXAA_APPLICATION)
	// nRF5340 Audio DK application core at 128 MHz, average of four
	// TimerTest runs, November 29, 2026. The RTC values stay 0, as on the
	// network core: their 1 s delays were 326 to 354 us short, the RTC count
	// 0.04 to 0.05 percent over the HF timer, a clock rate, not a setup time.
	0, 0,						// RTC0, RTC1
	84970, 87844, 90766			// TIMER0 to TIMER2
#elif defined(NRF54L15_XXAA)
	// IBK-nRF54L15 at 128 MHz, average of three TimerTest runs, November 29,
	// 2026, without the rounding of the 4, 16 and 32 us ticks. The GRTC
	// values stay 0: their 1 s delays were 138 to 142 us short and the GRTC
	// counted 200,045 us against 200,009 us of the reference, a clock rate,
	// not a setup time.
	0, 0, 0, 0,					// GRTC 0 to 3
	59021, 64216,				// TIMER00, TIMER10
	60565, 61198, 62133, 63604, 63500	// TIMER20 to TIMER24
#else
	0
#endif
};

#if defined(NRF52_SERIES) || defined(NRF52805_XXAA) || \
	defined(NRF52810_XXAA) || defined(NRF52811_XXAA) || \
	defined(NRF52820_XXAA) || defined(NRF52832_XXAA) || \
	defined(NRF52833_XXAA) || defined(NRF52840_XXAA)
bool nRFxTimerEnablePeiTrigger(TimerDev_t * const pTimer, int TrigNo,
	uint64_t nsPeriod, TIMER_TRIG_TYPE Type, PeiDev_t *pPei,
	PeiEvent_t *pEvent);
bool nRFxRtcEnablePeiTrigger(TimerDev_t *pTimer, int TrigNo,
	uint64_t nsPeriod, TIMER_TRIG_TYPE Type, PeiDev_t *pPei,
	PeiEvent_t *pEvent);
bool nRFxRtcEnablePeiEvent(TimerDev_t *pTimer, PeiDev_t *pPei,
	PeiEvent_t *pEvent, uint32_t Event);
bool nRFxRtcDisablePeiEvent(TimerDev_t *pTimer, PeiDev_t *pPei,
	PeiEvent_t Event);
#endif

int TimerEnablePeiTrigger(TimerDev_t *pTimer, PeiDev_t *pPei,
	PeiEvent_t *pEvt, uint32_t msPeriod, TIMER_TRIG_TYPE Type)
{
#if defined(NRF52_SERIES) || defined(NRF52805_XXAA) || \
	defined(NRF52810_XXAA) || defined(NRF52811_XXAA) || \
	defined(NRF52820_XXAA) || defined(NRF52832_XXAA) || \
	defined(NRF52833_XXAA) || defined(NRF52840_XXAA)
	int trig;
	bool success;

	if (pTimer == NULL || pPei == NULL || pEvt == NULL || msPeriod == 0U ||
		pTimer->FindAvailTrigger == NULL)
	{
		return -1;
	}
	trig = pTimer->FindAvailTrigger(pTimer);
	if (trig < 0)
	{
		return -1;
	}
	if (pTimer->DevNo < TIMER_NRFX_RTC_MAX)
	{
		success = nRFxRtcEnablePeiTrigger(pTimer, trig,
			(uint64_t)msPeriod * 1000000ULL, Type, pPei, pEvt);
	}
	else
	{
		success = nRFxTimerEnablePeiTrigger(pTimer, trig,
			(uint64_t)msPeriod * 1000000ULL, Type, pPei, pEvt);
	}
	return success ? trig : -1;
#else
	(void)pTimer;
	(void)pPei;
	(void)pEvt;
	(void)msPeriod;
	(void)Type;
	return -1;
#endif
}

bool TimerEnablePeiEvent(TimerDev_t *pTimer, PeiDev_t *pPei,
	PeiEvent_t *pEvt, uint32_t Event)
{
#if defined(NRF52_SERIES) || defined(NRF52805_XXAA) || \
	defined(NRF52810_XXAA) || defined(NRF52811_XXAA) || \
	defined(NRF52820_XXAA) || defined(NRF52832_XXAA) || \
	defined(NRF52833_XXAA) || defined(NRF52840_XXAA)
	if (pTimer == NULL || pPei == NULL || pEvt == NULL ||
		pTimer->DevNo < 0 || pTimer->DevNo >= TIMER_NRFX_RTC_MAX)
	{
		return false;
	}
	return nRFxRtcEnablePeiEvent(pTimer, pPei, pEvt, Event);
#else
	(void)pTimer;
	(void)pPei;
	(void)pEvt;
	(void)Event;
	return false;
#endif
}

bool TimerDisablePeiEvent(TimerDev_t *pTimer, PeiDev_t *pPei,
	PeiEvent_t Evt)
{
#if defined(NRF52_SERIES) || defined(NRF52805_XXAA) || \
	defined(NRF52810_XXAA) || defined(NRF52811_XXAA) || \
	defined(NRF52820_XXAA) || defined(NRF52832_XXAA) || \
	defined(NRF52833_XXAA) || defined(NRF52840_XXAA)
	if (pTimer == NULL || pPei == NULL ||
		pTimer->DevNo < 0 || pTimer->DevNo >= TIMER_NRFX_RTC_MAX)
	{
		return false;
	}
	return nRFxRtcDisablePeiEvent(pTimer, pPei, Evt);
#else
	(void)pTimer;
	(void)pPei;
	(void)Evt;
	return false;
#endif
}

// The RTC, GRTC and TIMER drivers have no external trigger. An event can
// start or stop a TIMER through PEI, see TimerConnectTask.
bool TimerEnableExtTrigger(TimerDev_t * const pTimer, int TrigDevNo, TIMER_EXTTRIG_SENSE Sense)
{
	(void)pTimer;
	(void)TrigDevNo;
	(void)Sense;

	return false;
}

void TimerDisableExtTrigger(TimerDev_t * const pTimer)
{
	(void)pTimer;
}

// The timer is used by the running radio stack
static bool nRFxTimerStackHeld(int DevNo)
{
	if (DevNo != NRFX_TIMER_STACK_LF_DEVNO && DevNo != NRFX_TIMER_STACK_HF_DEVNO)
	{
		return false;
	}
	if (nRFxMpslActive())
	{
		return true;
	}
#if defined(SOFTDEVICE_PRESENT) && SOFTDEVICE_PRESENT
	return nrf_sdh_is_enabled != nullptr && nrf_sdh_is_enabled();
#else
	return false;
#endif
}

bool TimerInit(TimerDev_t * const pTimer, const TimerCfg_t * const pCfg)
{
	bool success;

	if (pTimer == NULL || pCfg == NULL || nRFxTimerStackHeld(pCfg->DevNo))
	{
		return false;
	}

	if (pCfg->DevNo < TIMER_NRFX_RTC_MAX)
	{
#if defined(NRF54L_SERIES) || defined(NRF71_SERIES)
		success = nRFxGrtcInit(pTimer, pCfg);
#else
		success = nRFxRtcInit(pTimer, pCfg);
#endif
	}
	else
	{
		success = nRFxTimerInit(pTimer, pCfg);
	}
	if (success)
	{
		// DevNo -1 selects a low power timer, pTimer->DevNo is the one taken
		pTimer->nsSetup = s_nRFxTimerSetup[pTimer->DevNo];
	}

	return success;
}

int TimerGetLowFreqDevCount()
{
	return TIMER_NRFX_RTC_MAX;
}

int TimerGetHighFreqDevCount()
{
	return TIMER_NRFX_HF_MAX;
}

int TimerGetHighFreqDevNo()
{
	return TIMER_NRFX_RTC_MAX;
}
