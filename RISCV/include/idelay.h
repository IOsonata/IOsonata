/**-------------------------------------------------------------------------
@file	idelay.h

@brief	Delay loop functions.

Implementation on RISC-V.

The delays read the CPU cycle counter, the CSR the port names with
RISCV_CYCLE_CSR in its riscv_cycle_csr.h. The port enables the counter in
its startup and sets the delay factors from SystemCoreClock with
IOsonataRiscvDelaySet in SystemCoreClockUpdate. A delay reads the counter
first, multiplies its count by its factor and polls the counter in its asm:
no division, the same instructions at every optimization level.

@author Hoang Nguyen Hoan
@date	Aug. 16, 2025

@license

MIT License

Copyright (c) 2025 I-SYST inc. All rights reserved.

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

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#include "coredev/system_core_clock.h"
#include "riscv_cycle_csr.h"

#if defined(__riscv) && (!defined(__riscv_zicsr) || !defined(__riscv_mul))
#error "The delays read a CSR and multiply: Zicsr and M extensions required"
#endif

#ifdef __cplusplus
extern "C" {
#endif

// Updated by the MCU clock implementation.
extern uint32_t SystemCoreClock;
extern uint64_t SystemCoreClockPeriodus;	// Cycles per microsecond

// Delay factors, set by IOsonataRiscvDelaySet
extern uint32_t SystemnsCycleFactor;	// CPU cycles per ns, 32 fraction bits
extern uint32_t SystemusCycleFactor;	// CPU cycles per us, 16 fraction bits
extern uint32_t SystemmsCycleCnt;		// CPU cycles per ms

// Low 32 bits of the running CPU cycle counter; wraps modulo 2^32.
uint32_t IOsonataRiscvCycle32(void);

/** @addtogroup Utilities
  * @{
  */

// Wait from the counter value in start for hi * 2^32 + lo cycles. Waits of
// 2^31 cycles come first, then the rest below 2^31: a counter difference is
// polled every few cycles and never misses its target.
#define IOSONATA_RISCV_DELAY_WAIT \
	" slli %[hi], %[hi], 1\n" \
	" srli %[now], %[lo], 31\n" \
	" add %[hi], %[hi], %[now]\n" \
	" slli %[lo], %[lo], 1\n" \
	" srli %[lo], %[lo], 1\n" \
	" lui %[half], 0x80000\n" \
	" beqz %[hi], 2f\n" \
	"1:\n" \
	" csrr %[now], " RISCV_CYCLE_CSR "\n" \
	" sub %[now], %[now], %[start]\n" \
	" bltu %[now], %[half], 1b\n" \
	" add %[start], %[start], %[half]\n" \
	" addi %[hi], %[hi], -1\n" \
	" bnez %[hi], 1b\n" \
	"2:\n" \
	" csrr %[now], " RISCV_CYCLE_CSR "\n" \
	" sub %[now], %[now], %[start]\n" \
	" bltu %[now], %[lo], 2b\n"

/**
 * @brief	Set the delay factors from the CPU clock frequency.
 *
 * The port calls it in SystemCoreClockUpdate. The divisions are done here,
 * once per clock change: the delays only multiply. Each factor is rounded
 * up, a delay is never shorter than asked. The CPU clock must be below
 * 1 GHz.
 *
 * @param	CoreHz : CPU clock frequency in Hz
 */
static inline void IOsonataRiscvDelaySet(uint32_t CoreHz)
{
	SystemnsCycleFactor = (uint32_t)((((uint64_t)CoreHz << 32) + 999999999ULL) / 1000000000ULL);
	SystemusCycleFactor = (uint32_t)((((uint64_t)CoreHz << 16) + 999999ULL) / 1000000ULL);
	SystemmsCycleCnt = (CoreHz + 999U) / 1000U;
}

/**
 * @brief	Nanosecond delay.
 *
 * Reads the cycle counter, then waits cnt * SystemnsCycleFactor / 2^32
 * cycles: one MULHU, then CSRR, SUB and BLTU until the count is reached. The
 * call itself is part of the count. An interrupt extends the delay only when
 * its handler runs past the end. The count must stay below 2^31 cycles: the
 * full uint32_t range up to a 500 MHz CPU clock.
 *
 * @param	cnt : nanosecond count
 */
static inline __attribute__((always_inline)) void nsDelay(uint32_t cnt)
{
	uint32_t start;
	uint32_t now;

	__asm__ volatile (
		" csrr %[start], " RISCV_CYCLE_CSR "\n"
		" mulhu %[cnt], %[cnt], %[factor]\n"
		"1:\n"
		" csrr %[now], " RISCV_CYCLE_CSR "\n"
		" sub %[now], %[now], %[start]\n"
		" bltu %[now], %[cnt], 1b\n"
		: [start] "=&r" (start), [now] "=&r" (now), [cnt] "+r" (cnt)
		: [factor] "r" (SystemnsCycleFactor)
		: "memory"
	);
}

/**
 * @brief	Microsecond delay.
 *
 * Reads the cycle counter, then waits cnt * SystemusCycleFactor / 2^16
 * cycles, a 48-bit count: MUL and MULHU, then CSRR, SUB and BLTU until the
 * count is reached. The call itself is part of the count. An interrupt
 * extends the delay only when its handler runs past the end.
 *
 * @param	cnt : microsecond count
 */
static inline __attribute__((always_inline)) void usDelay(uint32_t cnt)
{
	uint32_t start;
	uint32_t now;
	uint32_t hi;
	uint32_t half;

	__asm__ volatile (
		" csrr %[start], " RISCV_CYCLE_CSR "\n"
		" mulhu %[hi], %[lo], %[factor]\n"
		" mul %[lo], %[lo], %[factor]\n"
		" srli %[lo], %[lo], 16\n"
		" slli %[now], %[hi], 16\n"
		" or %[lo], %[lo], %[now]\n"
		" srli %[hi], %[hi], 16\n"
		IOSONATA_RISCV_DELAY_WAIT
		: [start] "=&r" (start), [now] "=&r" (now), [hi] "=&r" (hi),
		  [half] "=&r" (half), [lo] "+r" (cnt)
		: [factor] "r" (SystemusCycleFactor)
		: "memory"
	);
}

/**
 * @brief	Millisecond delay.
 *
 * Reads the cycle counter, then waits cnt * SystemmsCycleCnt cycles, a
 * 64-bit count, as usDelay.
 *
 * @param	ms : Milliseconds to wait.
 */
static inline __attribute__((always_inline)) void msDelay(uint32_t ms)
{
	uint32_t start;
	uint32_t now;
	uint32_t hi;
	uint32_t half;

	__asm__ volatile (
		" csrr %[start], " RISCV_CYCLE_CSR "\n"
		" mulhu %[hi], %[lo], %[factor]\n"
		" mul %[lo], %[lo], %[factor]\n"
		IOSONATA_RISCV_DELAY_WAIT
		: [start] "=&r" (start), [now] "=&r" (now), [hi] "=&r" (hi),
		  [half] "=&r" (half), [lo] "+r" (ms)
		: [factor] "r" (SystemmsCycleCnt)
		: "memory"
	);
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

/** @} End of group Utilities */

#ifdef __cplusplus
}
#endif

#endif	// __IDELAY_H__
