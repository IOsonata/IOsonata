/**-------------------------------------------------------------------------
@file	nrf_mpsl.h

@brief	MPSL configuration

MPSL configuration.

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
#ifndef __NRF_MPSL_H__
#define __NRF_MPSL_H__

#include <stdbool.h>
#include <stdint.h>

#include "nrf.h"

// Interrupt MPSL pends for its low priority processing. Any interrupt that
// nothing else uses will do. The nRF5340 network core has no SWI5 and the
// nRF54H20 cores have no SWI5_EGU5; both use SWI0. nRF54L uses SWI00. The
// cores without MPSL (nRF5340 application, nRF71, nRF91) have none.
#if defined(NRF5340_XXAA_NETWORK) || defined(NRF54H20_XXAA)
#define MPSL_LOW_PRIO_IRQn			SWI0_IRQn
#define MPSL_LOW_PRIO_IRQHandler	SWI0_IRQHandler
#elif defined(NRF54L_SERIES)
#define MPSL_LOW_PRIO_IRQn			SWI00_IRQn
#define MPSL_LOW_PRIO_IRQHandler	SWI00_IRQHandler
#elif defined(NRF52_SERIES)
#define MPSL_LOW_PRIO_IRQn			SWI5_EGU5_IRQn
#define MPSL_LOW_PRIO_IRQHandler	SWI5_EGU5_IRQHandler
#endif

#ifdef MPSL_LOW_PRIO_IRQn
// MPSL is not reentrant, and its low priority processing runs in
// MPSL_LOW_PRIO_IRQn. A call into MPSL, or into the SoftDevice Controller on
// it, from outside that interrupt goes between nRFxMpslEnter and
// nRFxMpslLeave, which hold the interrupt off with BASEPRI. The radio and
// timer interrupts above it stay enabled. Refused from a higher priority
// context, which may have interrupted that processing; such work has to be
// deferred to a lower priority.
static inline bool nRFxMpslEnter(uint32_t *pState)
{
	uint32_t priority = NVIC_GetPriority(MPSL_LOW_PRIO_IRQn);
	uint32_t exception = __get_IPSR();

	if (priority == 0 || (exception != 0 &&
		(exception < 4 || NVIC_GetPriority((IRQn_Type)((int)exception - 16)) < priority)))
	{
		return false;
	}

	*pState = __get_BASEPRI();
	__set_BASEPRI_MAX(priority << (8 - __NVIC_PRIO_BITS));
	__DSB();
	__ISB();
	return true;
}

static inline void nRFxMpslLeave(uint32_t State)
{
	__set_BASEPRI(State);
	__ISB();
}
#endif


#ifdef __cplusplus
extern "C" {
#endif

bool MpslInit(void);

/**
 * @brief	Open the timeslot session and offer it as the memory arbiter.
 *
 * The memory controller is shared with the radio, and only MPSL knows when a
 * window is free. This opens a timeslot session and registers it with the
 * memory interface, so a write or an erase runs inside a granted window
 * instead of behind the stack's back.
 *
 * Called once the radio is up, from whoever brought MPSL up. Until it is,
 * the memory interface drives the controller directly, which is correct only
 * while no radio is running.
 *
 * @return	0 on success, negative errno on failure.
 */
int MpslNvmArbiterStart(void);

/**
 * @brief	Stop arbitrating and close the session.
 *
 * After this the memory interface goes back to driving the controller
 * directly, so it must not be called while the radio is running.
 */
void MpslNvmArbiterStop(void);

/**
 * @brief	Request or release the 32 MHz crystal through MPSL
 *
 * SystemHighFreqClockEnable calls this helper on the first shared enable,
 * and SystemHighFreqClockDisable calls it on the final disable. Once MPSL
 * is initialized it owns CLOCK. The weak default in system_clock_nrfx.cpp
 * is used when
 * the SoftDevice Controller is not in the build.
 *
 * @param	bOn : true - request and wait until it runs, false - release
 *
 * @return	-1 - MPSL is not initialized, the caller drives CLOCK
 * 			0 - done
 * 			1 - the crystal did not start
 */
int nRFxMpslHfxo(bool bOn);

/**
 * @brief	Tell whether MPSL owns CLOCK
 *
 * MpslInit configures the stack clock from the board oscillator settings. The weak default in system_clock_nrfx.cpp
 * returns false when the SoftDevice Controller is not in the build.
 *
 * @return	true - MPSL is initialized
 */
bool nRFxMpslActive(void);
// Internal nRF52 external-clock integration callbacks. The MPSL
// registration implementation calls these functions; applications never do.
#if defined(NRF52_SERIES)
void nRFxMpslExternalClockSet(bool Enabled);
bool nRFxMpslExternalClockGet(void);
void nRFxMpslHfclkRequest(void);
void nRFxMpslHfclkRelease(void);
bool nRFxMpslHfclkIsRunning(void);
int32_t nRFxMpslLfclkRequest(void);
int32_t nRFxMpslLfclkRelease(void);
int32_t nRFxMpslLfclkWait(void);
void nRFxMpslLfclkCalibrationStart(void);
bool nRFxMpslLfclkCalibrationIsEnabled(void);
uint32_t nRFxMpslLfclkCalibrationCount(void);
bool nRFxMpslClockIrq(void);
#endif


#ifdef __cplusplus
}
#endif

#endif	// __NRF_MPSL_H__
