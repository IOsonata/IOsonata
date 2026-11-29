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
// Calibrated loop iterations per second for each existing assembly loop.
extern uint32_t SystemMicroSecLoopCnt;
extern uint32_t SystemnsDelayFactor;

// nsDelay and usDelay call ArmDelayNs and ArmDelayUs, written in assembly:
// the count in r0, the loop rate in r1. The count calculation and the
// countdown are the same instructions at every optimization level and at
// every call site. Only loading cnt and the rate and the call are compiler
// code. Each routine is assembled once in each file that uses it, in its own
// section group, and the link keeps one copy. Its countdown starts the
// section, in one 32-byte flash fetch block. The count is cnt * rate / 10^9
// or 10^6 rounded up. The routines run from flash: a function in RAM that
// runs while the flash is busy must not call nsDelay, usDelay or msDelay.
// GCC assembles its Cortex-M0 inline asm in divided syntax, Clang in unified.
#if defined ( __clang__ ) || !defined ( __GNUC__ )
#define IDELAY_ASM_END		""
#else
#define IDELAY_ASM_END		".syntax divided\n"
#endif

void ArmDelayNs(uint32_t Cnt, uint32_t Rate);
void ArmDelayUs(uint32_t Cnt, uint32_t Rate);

/**
 * @brief	Nanosecond delay.
 *
 * SystemnsDelayFactor is the calibrated loop rate in iterations per second.
 * The count is cnt * SystemnsDelayFactor / 10^9 rounded up.
 *
 * On the Cortex-M0 and M0+, the count is calculated with 32-bit operations,
 * in the same time for every count, up to 2198 loops: 137 us at 16000000
 * loops per second, 53 us at 41640000. A longer delay comes out wrong, use
 * usDelay for it. On the Cortex-M3 and above, a product cnt * rate below
 * 511 * 2^32, up to 2195 loops, is calculated in the same time for every
 * count.
 *
 * @param	cnt : nanosecond count
 */
static inline __attribute__((always_inline)) void nsDelay(uint32_t cnt) {

#if defined(__ARM_ARCH_ISA_THUMB) && (__ARM_ARCH_ISA_THUMB == 1)
	// 1000000000 = 512 * 1953125. r0 = cnt * rate / 512 rounded up, the count
	// is r0 / 1953125 rounded up: r0 / 1024 * 550 / 2^20 is at most two below
	// it, each correction adds one while the count times 1953125 is below r0,
	// bit 31 of the difference, which is within 3 * 1953125 of 0.
	__asm__ (
		".ifndef ArmDelayNs\n"
		".pushsection .text.ArmDelayNs,\"axG\",%progbits,ArmDelayNs,comdat\n"
		".syntax unified\n"
		".thumb\n"
		".p2align 5\n"
		"1:\n"
		" SUBS r2, #1\n"
		" BGT 1b\n"
		" BX lr\n"
		".weak ArmDelayNs\n"
		".type ArmDelayNs, %function\n"
		".thumb_func\n"
		"ArmDelayNs:\n"
		" LSRS r2, r1, #9\n"
		" MULS r2, r0, r2\n"
		" LSLS r1, r1, #23\n"
		" LSRS r1, r1, #23\n"
		" MULS r1, r0, r1\n"
		" LDR r3, =511\n"
		" ADDS r1, r1, r3\n"
		" LSRS r1, r1, #9\n"
		" ADDS r0, r2, r1\n"
		" LSRS r1, r0, #10\n"
		" LDR r3, =550\n"
		" MULS r1, r3, r1\n"
		" LSRS r1, r1, #20\n"
		" LDR r3, =1953125\n"
		" MOVS r2, r1\n"
		" MULS r2, r3, r2\n"
		" SUBS r2, r2, r0\n"
		" LSRS r2, r2, #31\n"
		" ADDS r1, r1, r2\n"
		" MOVS r2, r1\n"
		" MULS r2, r3, r2\n"
		" SUBS r2, r2, r0\n"
		" LSRS r2, r2, #31\n"
		" ADDS r2, r1, r2\n"
		" BNE 1b\n"
		" BX lr\n"
		".size ArmDelayNs, .-ArmDelayNs\n"
		".ltorg\n"
		".popsection\n"
		".endif\n"
		IDELAY_ASM_END
	);
#else
	// 1000000000 = 512 * 1953125. With the product below 511 * 2^32, r0 =
	// (product + 999999999) / 512 is below 2^32 and the count is r0 / 1953125:
	// r0 times 2^53 / 1953125 rounded up, a 33-bit factor applied as the high
	// word t of r0 * 0x12E0BE83, then (t + (r0 - t) / 2) / 2^20. A larger
	// product is reduced first: 2^32 = 4 * 10^9 + 294967296, its high word
	// times 4 is added to the count, times 294967296 to its low word. r1:r0
	// loops run in chunks of INT32_MAX at most, BGT is signed.
	__asm__ (
		".ifndef ArmDelayNs\n"
		".pushsection .text.ArmDelayNs,\"axG\",%progbits,ArmDelayNs,comdat\n"
		".syntax unified\n"
		".thumb\n"
		".p2align 5\n"
		"1:\n"
		" SUBS r2, #1\n"
		" BGT 1b\n"
		"2:\n"
		" ORRS r2, r1, r0, LSR #31\n"
		" ITE EQ\n"
		" MOVEQ r2, r0\n"
		" MVNNE r2, #0x80000000\n"
		" SUBS r0, r0, r2\n"
		" SBC r1, r1, #0\n"
		" CMP r2, #0\n"
		" BNE 1b\n"
		" BX lr\n"
		".weak ArmDelayNs\n"
		".type ArmDelayNs, %function\n"
		".thumb_func\n"
		"ArmDelayNs:\n"
		" UMULL r0, r1, r0, r1\n"
		" MOVS r2, #0\n"
		" MOVS r3, #0\n"
		"3:\n"
		" CMP r1, #510\n"
		" BLS 4f\n"
		" ADDS r2, r2, r1, LSL #2\n"
		" ADC r3, r3, r1, LSR #30\n"
		" MOVW r12, #0xD800\n"
		" MOVT r12, #0x1194\n"
		" UMULL r12, r1, r1, r12\n"
		" ADDS r0, r0, r12\n"
		" ADC r1, r1, #0\n"
		" B 3b\n"
		"4:\n"
		" MOVW r12, #0xC9FF\n"
		" MOVT r12, #0x3B9A\n"
		" ADDS r0, r0, r12\n"
		" ADC r1, r1, #0\n"
		" LSRS r0, r0, #9\n"
		" ORR r0, r0, r1, LSL #23\n"
		" MOVW r12, #0xBE83\n"
		" MOVT r12, #0x12E0\n"
		" UMULL r12, r1, r0, r12\n"
		" SUBS r0, r0, r1\n"
		" ADD r0, r1, r0, LSR #1\n"
		" LSRS r0, r0, #20\n"
		" ADDS r0, r0, r2\n"
		" ADC r1, r3, #0\n"
		" B 2b\n"
		".size ArmDelayNs, .-ArmDelayNs\n"
		".popsection\n"
		".endif\n"
		IDELAY_ASM_END
	);
#endif
	ArmDelayNs(cnt, SystemnsDelayFactor);
}

/**
 * @brief	Microsecond delay.
 *
 * SystemCoreClockUpdate refreshes the calibrated iterations per second
 * after a CPU clock change. The count is cnt * SystemMicroSecLoopCnt / 10^6
 * rounded up. Up to 16383 us at a rate below 2^24 on the Cortex-M0 and M0+,
 * or a product cnt * rate below 63 * 2^32 on the Cortex-M3 and above, it is
 * calculated in the same time for every count. A longer delay keeps the full
 * count, from a longer calculation.
 * Interrupt service and instruction fetch stalls can extend this delay.
 * This delay is only approximate, it is NOT 100% accurate.
 *
 * @param	cnt : microsecond delay count
 */
static inline __attribute__((always_inline)) void usDelay(uint32_t cnt) {

#if defined(__ARM_ARCH_ISA_THUMB) && (__ARM_ARCH_ISA_THUMB == 1)
	// 1000000 = 64 * 15625. r0 = (cnt * rate + 999999) / 64, below 2^32, and
	// the count is r0 / 15625: the high word of r0 * 0x8637BD06, from the
	// four 16-bit products, shifted 13. A longer count is the 64-bit product
	// plus 999999 divided by 10^6, one bit at a time. r1:r0 loops run in
	// chunks of INT32_MAX at most, BGT is signed.
	__asm__ (
		".ifndef ArmDelayUs\n"
		".pushsection .text.ArmDelayUs,\"axG\",%progbits,ArmDelayUs,comdat\n"
		".syntax unified\n"
		".thumb\n"
		".p2align 5\n"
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
		" SUBS r2, #1\n"
		" BGT 1b\n"
		"2:\n"
		" MOVS r2, r0\n"
		" CMP r1, #0\n"
		" BNE 3f\n"
		" CMP r0, #0\n"
		" BGT 4f\n"
		" BEQ 5f\n"
		"3:\n"
		" MOVS r2, #1\n"
		" LSLS r2, r2, #31\n"
		" SUBS r2, #1\n"
		"4:\n"
		" SUBS r0, r0, r2\n"
		" MOVS r3, #0\n"
		" SBCS r1, r3\n"
		" B 1b\n"
		"5:\n"
		" BX lr\n"
		".weak ArmDelayUs\n"
		".type ArmDelayUs, %function\n"
		".thumb_func\n"
		"ArmDelayUs:\n"
		" LSRS r2, r0, #14\n"
		" LSRS r3, r1, #24\n"
		" ORRS r2, r3\n"
		" BNE 6f\n"
		" LSRS r2, r1, #6\n"
		" MULS r2, r0, r2\n"
		" LSLS r1, r1, #26\n"
		" LSRS r1, r1, #26\n"
		" MULS r1, r0, r1\n"
		" LDR r3, =999999\n"
		" ADDS r1, r1, r3\n"
		" LSRS r1, r1, #6\n"
		" ADDS r0, r2, r1\n"
		" UXTH r1, r0\n"
		" LSRS r2, r0, #16\n"
		" LDR r3, =0x8637\n"
		" MOVS r0, r1\n"
		" MULS r0, r3, r0\n"
		" MULS r3, r2, r3\n"
		" MOV r12, r3\n"
		" LDR r3, =0xBD06\n"
		" MULS r1, r3, r1\n"
		" LSRS r1, r1, #16\n"
		" MULS r3, r2, r3\n"
		" UXTH r2, r3\n"
		" ADDS r1, r1, r2\n"
		" UXTH r2, r0\n"
		" ADDS r1, r1, r2\n"
		" LSRS r1, r1, #16\n"
		" LSRS r3, r3, #16\n"
		" LSRS r0, r0, #16\n"
		" ADDS r0, r0, r3\n"
		" ADDS r0, r0, r1\n"
		" ADD r0, r12\n"
		" LSRS r0, r0, #13\n"
		" MOVS r1, #0\n"
		" B 2b\n"
		"6:\n"
		" PUSH {r4-r7}\n"
		" UXTH r2, r0\n"
		" LSRS r3, r0, #16\n"
		" UXTH r4, r1\n"
		" LSRS r5, r1, #16\n"
		" MOVS r0, r2\n"
		" MULS r0, r4, r0\n"
		" MOVS r1, r3\n"
		" MULS r1, r5, r1\n"
		" MULS r2, r5, r2\n"
		" MULS r3, r4, r3\n"
		" LSLS r4, r2, #16\n"
		" LSRS r2, r2, #16\n"
		" ADDS r0, r0, r4\n"
		" ADCS r1, r2\n"
		" LSLS r4, r3, #16\n"
		" LSRS r3, r3, #16\n"
		" ADDS r0, r0, r4\n"
		" ADCS r1, r3\n"
		" LDR r6, =999999\n"
		" MOVS r2, #0\n"
		" ADDS r0, r0, r6\n"
		" ADCS r1, r2\n"
		" ADDS r6, #1\n"
		" MOVS r7, #64\n"
		"7:\n"
		" ADDS r0, r0, r0\n"
		" ADCS r1, r1\n"
		" ADCS r2, r2\n"
		" CMP r2, r6\n"
		" BLO 8f\n"
		" SUBS r2, r2, r6\n"
		" ADDS r0, #1\n"
		"8:\n"
		" SUBS r7, #1\n"
		" BNE 7b\n"
		" POP {r4-r7}\n"
		" B 2b\n"
		".size ArmDelayUs, .-ArmDelayUs\n"
		".ltorg\n"
		".popsection\n"
		".endif\n"
		IDELAY_ASM_END
	);
#else
	// 1000000 = 64 * 15625. With the product below 63 * 2^32, r0 = (product
	// + 999999) / 64 is below 2^32 and the count is r0 / 15625: the high word
	// of r0 * 0x8637BD06, shifted 13. A larger product is reduced first:
	// 2^32 = 4294 * 10^6 + 967296, its high word times 4294 is added to the
	// count, times 967296 to its low word. r1:r0 loops run in chunks of
	// INT32_MAX at most, BGT is signed.
	__asm__ (
		".ifndef ArmDelayUs\n"
		".pushsection .text.ArmDelayUs,\"axG\",%progbits,ArmDelayUs,comdat\n"
		".syntax unified\n"
		".thumb\n"
		".p2align 5\n"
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
		" SUBS r2, #1\n"
		" BGT 1b\n"
		"2:\n"
		" ORRS r2, r1, r0, LSR #31\n"
		" ITE EQ\n"
		" MOVEQ r2, r0\n"
		" MVNNE r2, #0x80000000\n"
		" SUBS r0, r0, r2\n"
		" SBC r1, r1, #0\n"
		" CMP r2, #0\n"
		" BNE 1b\n"
		" BX lr\n"
		".weak ArmDelayUs\n"
		".type ArmDelayUs, %function\n"
		".thumb_func\n"
		"ArmDelayUs:\n"
		" UMULL r0, r1, r0, r1\n"
		" MOVS r2, #0\n"
		" MOVS r3, #0\n"
		"3:\n"
		" CMP r1, #63\n"
		" BLO 4f\n"
		" MOVW r12, #4294\n"
		" UMLAL r2, r3, r1, r12\n"
		" MOVW r12, #0xC280\n"
		" MOVT r12, #0xE\n"
		" UMULL r12, r1, r1, r12\n"
		" ADDS r0, r0, r12\n"
		" ADC r1, r1, #0\n"
		" B 3b\n"
		"4:\n"
		" MOVW r12, #0x423F\n"
		" MOVT r12, #0xF\n"
		" ADDS r0, r0, r12\n"
		" ADC r1, r1, #0\n"
		" LSRS r0, r0, #6\n"
		" ORR r0, r0, r1, LSL #26\n"
		" MOVW r12, #0xBD06\n"
		" MOVT r12, #0x8637\n"
		" UMULL r12, r0, r0, r12\n"
		" LSRS r0, r0, #13\n"
		" ADDS r0, r0, r2\n"
		" ADC r1, r3, #0\n"
		" B 2b\n"
		".size ArmDelayUs, .-ArmDelayUs\n"
		".popsection\n"
		".endif\n"
		IDELAY_ASM_END
	);
#endif
	ArmDelayUs(cnt, SystemMicroSecLoopCnt);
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
