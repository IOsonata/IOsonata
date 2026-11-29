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

/** @addtogroup Utilities
  * @{
  */


#ifdef __cplusplus
extern "C" {
#endif
// Core frequency is maintained by each MCU System Core implementation.
extern uint32_t SystemCoreClock;
// Calibrated loop factors, set at each CPU clock change from the measured
// time of one loop: usDelay loops per microsecond and nsDelay loops per
// nanosecond, both with 16 fraction bits. A delay only multiplies its count
// by its factor, there is no division.
extern uint32_t SystemMicroSecLoopCnt;
extern uint32_t SystemnsDelayFactor;

/**
 * @brief	usDelay factor from a measured rate, for SystemMicroSecLoopCnt.
 *
 * 2^16 / 10^6 is 281474977 / 2^32, rounded up: a multiply, no division.
 *
 * @param	LoopsPerSecond : usDelay loops per second
 *
 * @return	usDelay loops per microsecond, 16 fraction bits
 */
static inline uint32_t UsDelayFactor(uint32_t LoopsPerSecond) {
	return (uint32_t)(((uint64_t)LoopsPerSecond * 281474977U) >> 32);
}

/**
 * @brief	nsDelay factor from a measured rate, for SystemnsDelayFactor.
 *
 * 2^16 / 10^9 is 281475 / 2^32, rounded up: a multiply, no division.
 *
 * @param	LoopsPerSecond : nsDelay loops per second
 *
 * @return	nsDelay loops per nanosecond, 16 fraction bits
 */
static inline uint32_t NsDelayFactor(uint32_t LoopsPerSecond) {
	return (uint32_t)(((uint64_t)LoopsPerSecond * 281475U) >> 32);
}

/**
 * @brief	Nanosecond delay, for short delays.
 *
 * The fastest loop, SUBS and BGT, cnt * SystemnsDelayFactor / 2^16 times,
 * one multiply and a shift in the asm, the same instructions at every
 * optimization level. The product stays below 2^32 up to 65535 loops: about
 * 12 ms at 16 MHz and over 200 us on the fastest MCU. Use usDelay above.
 *
 * @param	cnt : nanosecond count
 */
static inline __attribute__((always_inline)) void nsDelay(uint32_t cnt) {
	__asm__ volatile (
#ifdef __GNUC__
		".syntax unified\n"
#endif
		" MULS %[loops], %[factor], %[loops]\n"
		" LSRS %[loops], %[loops], #16\n"
		" BEQ 2f\n"
		" B 1f\n"
		// Countdown in one 32-byte flash fetch block, the padding branched over
		" .p2align 5\n"
		"1:\n"
		" SUBS %[loops], #1\n"
		" BGT 1b\n"
		"2:\n"
#if defined ( __ARMCC_VERSION )
#elif defined ( __GNUC__ )
		".syntax divided\n"
#endif
		: [loops] "+l" (cnt)
		: [factor] "l" (SystemnsDelayFactor)
		: "cc"
	);
}

/**
 * @brief	Microsecond delay.
 *
 * A loop of ten NOPs, SUBS and BGT, run cnt * SystemMicroSecLoopCnt / 2^16
 * times: the low 16 bits of cnt take two
 * 16-bit multiplies, each 65536 us of the high bits runs SystemMicroSecLoopCnt
 * loops. The count is calculated in the asm, the same instructions at every
 * optimization level. Interrupt service and instruction fetch stalls can
 * extend this delay. This delay is only approximate, it is NOT 100% accurate.
 *
 * @param	cnt : microsecond delay count
 */
static inline __attribute__((always_inline)) void usDelay(uint32_t cnt) {
	uint32_t loops;
	uint32_t whole;
	uint32_t part;

	__asm__ volatile (
#ifdef __GNUC__
		".syntax unified\n"
#endif
		" UXTH %[part], %[factor]\n"
		" UXTH %[loops], %[cnt]\n"
		" LSRS %[cnt], %[cnt], #16\n"
		" MULS %[part], %[loops], %[part]\n"
		" LSRS %[part], %[part], #16\n"
		" LSRS %[whole], %[factor], #16\n"
		" MULS %[loops], %[whole], %[loops]\n"
		" ADDS %[loops], %[loops], %[part]\n"
		" BEQ 2f\n"
		" B 1f\n"
		// Countdown in one 32-byte flash fetch block, the padding branched over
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
		" SUBS %[loops], #1\n"
		" BGT 1b\n"
		"2:\n"
		" SUBS %[cnt], #1\n"
		" BCC 3f\n"
		" MOVS %[loops], %[factor]\n"
		" B 1b\n"
		"3:\n"
#if defined ( __ARMCC_VERSION )
#elif defined ( __GNUC__ )
		".syntax divided\n"
#endif
		: [loops] "=&l" (loops), [whole] "=&l" (whole), [part] "=&l" (part),
		  [cnt] "+l" (cnt)
		: [factor] "l" (SystemMicroSecLoopCnt)
		: "cc"
	);
}

/**
 * @brief	Millisecond delay.
 * @param	ms : Milliseconds to wait.
 */
static inline void msDelay(uint32_t ms) {
	// Split before converting milliseconds to the 32-bit microsecond count.
	while (ms > UINT32_MAX / 1000U)
	{
		usDelay((UINT32_MAX / 1000U) * 1000U);
		ms -= UINT32_MAX / 1000U;
	}
	usDelay(ms * 1000U);
}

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

#ifdef __cplusplus
}
#endif

/** @} End of group Utilities */

#endif // __IDELAY_H__
