/**-------------------------------------------------------------------------
@file	idelay.h

@brief	Delay loop functions.

Only the calibrated assembly busy-waits live here. System Core owns all
calibration calculations and optional DWT measurement.

@author Hoang Nguyen Hoan
@date	May 22, 2015

@license

MIT License

Copyright (c) 2011 I-SYST inc. All rights reserved.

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
#ifndef __IDELAY_H__
#define __IDELAY_H__

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "coredev/system_core_clock.h"
#ifdef __cplusplus
extern "C" {
#endif
// Core frequency is maintained by each MCU System Core implementation.
extern uint32_t SystemCoreClock;
// Calibrated loop iterations per second for each existing assembly loop.
extern uint32_t SystemMicroSecLoopCnt;
extern uint32_t SystemnsDelayFactor;

/**
 * @brief Sleep for a number of seconds on a timer.
 *
 * src/sdelay.cpp takes a free timer for the time of the call: a low power
 * timer when one is free, a high frequency timer otherwise. The CPU waits in
 * light sleep. The whole call, timer setup, clock start, sleep and release,
 * lasts the requested time: the time programmed is less the clock start time
 * and the setup time of the timer, TimerDev_t nsSetup. TimerInit refuses a
 * timer held by another Timer object, so the application timers are never
 * taken.
 *
 * Interrupt context, masked interrupts, a call during another sDelay or no
 * free timer return false. Zero seconds succeeds immediately.
 *
 * @param	Seconds : Seconds to wait
 *
 * @return	true - The delay is done
 */
bool sDelay(uint32_t Seconds);

/**
 * @brief Sleep for a number of seconds on the timer given.
 *
 * sDelay on timer DevNo instead of a free one. TimerTest uses it to measure
 * the setup time of each timer. False when the timer is not free.
 *
 * @param	DevNo	: Timer DevNo
 * @param	Seconds : Seconds to wait
 *
 * @return	true - The delay is done
 */
bool sDelayTimer(int DevNo, uint32_t Seconds);

#ifdef __cplusplus
}
#endif

/** @addtogroup Utilities
  * @{
  */

/**
 * @brief	Microsecond delay.
 *
 * SystemCoreClockUpdate refreshes the calibrated iterations per second
 * after a CPU clock change.
 * Long intervals retain the full calculated loop count.
 * Interrupt service and instruction fetch stalls can extend this delay.
 * This delay is only approximate, it is NOT 100% accurate.
 *
 * @param	cnt : microsecond delay count
 */
static inline __attribute__((always_inline)) void usDelay(uint32_t cnt)
{
	uint64_t loops;
	uint32_t chunk;
	uint32_t remaining;

#ifdef __GNUC__
	// A constant interval that divides one second needs only a 32-bit
	// ceiling division. Subtract before dividing to avoid overflow.
	if (__builtin_constant_p(cnt) && cnt != 0U && 1000000U % cnt == 0U)
	{
		uint32_t rate = SystemMicroSecLoopCnt;
		loops = rate ? 1U + (rate - 1U) / (1000000U / cnt) : 0U;
	}
	else
#endif
	{
		loops = ((uint64_t)cnt * SystemMicroSecLoopCnt + 999999ULL) / 1000000ULL;
	}

	// Keep the original ten-NOP signed countdown inside usDelay.
	// Each chunk is bounded because BGT compares a signed counter.
	while (loops != 0U)
	{
		chunk = loops > INT32_MAX ? INT32_MAX : (uint32_t)loops;
		__asm__ volatile (
#ifdef __GNUC__
			".syntax unified\n"
#endif
			" MOVS %[remaining], %[count]\n"
			// Keep the ten-NOP countdown inside one 32-byte flash fetch block.
			" .p2align 5\n"
			"1:\n"
			" NOP\n"
			" NOP\n"
			" NOP\n"
			" NOP\n"
			" NOP\n"
			" NOP\n"
			" NOP\n"
			" NOP\n"
			" NOP\n"
			" NOP\n"
			" SUBS %[remaining], #1\n"
			" BGT 1b\n"
#if defined ( __ARMCC_VERSION )
#elif defined ( __GNUC__ )
			".syntax divided\n"
#endif
			: [remaining] "=&l" (remaining)
			: [count] "l" (chunk)
			: "cc"
		);
		loops -= chunk;
	}
}

/**
 * @brief	Nanosecond delay.
 *
 * SystemnsDelayFactor is the calibrated loop rate in iterations per second.
 * Keep the original signed countdown in this public function. Long delays
 * are split into signed-counter-sized chunks before entering assembly.
 *
 * On the Cortex-M0 and M0+, the loop count is calculated with 32-bit
 * operations only, the same instructions for every count. Up to
 * 2198 loops, the count is the one of the 64-bit calculation: 137 us at
 * 16000000 loops per second, 53 us at 41640000. A longer delay comes out
 * wrong, use usDelay for it.
 *
 * @param	cnt : nanosecond count
 */
static inline __attribute__((always_inline)) void nsDelay(uint32_t cnt)
{
#if defined(__ARM_ARCH_6M__)
	uint32_t loops;
	uint32_t remaining;
	uint32_t rate;
	uint32_t q;

	// 1000000000 = 512 * 1953125. q is cnt * rate / 512 rounded up, the loop
	// count is q / 1953125 rounded up. q / 1024 * 550 / 2^20 is at most two
	// below it, each correction adds one while the count times 1953125 is
	// below q. The count times 1953125 is within 3 * 1953125 of q: bit 31 of
	// the difference is set when it is below, with no branch.
	rate = SystemnsDelayFactor;
	q = cnt * (rate >> 9) + ((cnt * (rate & 511U) + 511U) >> 9);
	loops = ((q >> 10) * 550U) >> 20;
	loops += (loops * 1953125U - q) >> 31;
	loops += (loops * 1953125U - q) >> 31;

	if (loops != 0U)
	{
		__asm__ volatile (
#ifdef __GNUC__
			".syntax unified\n"
#endif
			" MOVS %[remaining], %[count]\n"
			// Align the inlined countdown to a flash fetch boundary.
			" .p2align 5\n"
			"1:\n"
			" SUBS %[remaining], #1\n"
			" BGT 1b\n"
#if defined ( __ARMCC_VERSION )
#elif defined ( __GNUC__ )
			".syntax divided\n"
#endif
			: [remaining] "=&l" (remaining)
			: [count] "l" (loops)
			: "cc"
		);
	}
#else
	uint64_t loops;
	uint32_t chunk;
	uint32_t remaining;

#ifdef __GNUC__
	// A constant interval that divides one second needs only a 32-bit
	// ceiling division. Subtract before dividing to avoid overflow.
	if (__builtin_constant_p(cnt) && cnt != 0U && 1000000000U % cnt == 0U)
	{
		uint32_t rate = SystemnsDelayFactor;
		loops = rate ? 1U + (rate - 1U) / (1000000000U / cnt) : 0U;
	}
	else
#endif
	{
		loops = ((uint64_t)cnt * SystemnsDelayFactor + 999999999ULL) / 1000000000ULL;
	}

	while (loops != 0U)
	{
		chunk = loops > INT32_MAX ? INT32_MAX : (uint32_t)loops;
		__asm__ volatile (
#ifdef __GNUC__
			".syntax unified\n"
#endif
			" MOVS %[remaining], %[count]\n"
			// Align the inlined countdown to a flash fetch boundary.
			" .p2align 5\n"
			"1:\n"
			" SUBS %[remaining], #1\n"
			" BGT 1b\n"
#if defined ( __ARMCC_VERSION )
#elif defined ( __GNUC__ )
			".syntax divided\n"
#endif
			: [remaining] "=&l" (remaining)
			: [count] "l" (chunk)
			: "cc"
		);
		loops -= chunk;
	}
#endif
}

/**
 * @brief	Millisecond delay.
 * @param	ms : Milliseconds to wait.
 */
static inline void msDelay(uint32_t ms)
{
	// Split before converting milliseconds to the 32-bit microsecond count.
	while (ms > UINT32_MAX / 1000U)
	{
		usDelay((UINT32_MAX / 1000U) * 1000U);
		ms -= UINT32_MAX / 1000U;
	}
	usDelay(ms * 1000U);
}

/** @} End of group Utilities */

#endif
