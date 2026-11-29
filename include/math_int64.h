/**-------------------------------------------------------------------------
@file	math_int64.h

@brief	64-bit unsigned multiplication and division by a 32-bit value

A core with only the Thumb-1 instructions (Cortex-M0, M0+, M23) has no
32 by 32-bit multiply giving 64 bits, and the M0 and M0+ no divide
instruction. The compiler calls library functions for the 64-bit
multiplications and divisions there, about 600 bytes. These functions do
them with 32-bit operations on such a core, with the same results. On the
other cores, they are the C operations.

@author	Hoang Nguyen Hoan
@date	Nov. 28, 2026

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

#ifndef __MATH_INT64_H__
#define __MATH_INT64_H__

#include <stddef.h>
#include <stdint.h>

// Out of line on a core with only the Thumb-1 instructions, where the
// division is a loop: an interrupt handler calling it when a period was
// missed keeps its registers when on time. Inline on the other cores, the
// C operations. GCC warns of an inline function given noinline: the
// warning is off for the functions with it.
#if defined(__ARM_ARCH_ISA_THUMB) && __ARM_ARCH_ISA_THUMB == 1
#define MATH_INT64_DIV_LOOP		__attribute__((noinline))
#else
#define MATH_INT64_DIV_LOOP
#endif

// In C++ the functions are inline with external linkage: a function not
// inlined is one copy in the image, the linker keeps one of the copies of
// the source files. In C they are static inline, a copy per source file.
// Not optimized (-O0), the Thumb-1 code of the functions is built for size:
// a copy not optimized is about twice as large as the library routines it
// replaces. Optimized builds are not changed.
#if defined(__ARM_ARCH_ISA_THUMB) && __ARM_ARCH_ISA_THUMB == 1 && \
	defined(__GNUC__) && !defined(__clang__) && !defined(__OPTIMIZE__)
#define MATH_INT64_SIZE			__attribute__((optimize("Os")))
#else
#define MATH_INT64_SIZE
#endif

#ifdef __cplusplus
#define MATH_INT64_INLINE		MATH_INT64_SIZE inline
#else
#define MATH_INT64_INLINE		MATH_INT64_SIZE static inline
#endif

/** @addtogroup Utilities
  * @{
  */

/**
 * @brief	A * B
 *
 * @param	A, B : 32-bit values
 *
 * @return	64-bit product
 */
MATH_INT64_INLINE uint64_t Mul32To64(uint32_t A, uint32_t B)
{
#if defined(__ARM_ARCH_ISA_THUMB) && __ARM_ARCH_ISA_THUMB == 1
	// From the 16-bit halves, each product fits 32 bits
	uint32_t ll = (A & 0xFFFFU) * (B & 0xFFFFU);
	uint32_t lh = (A & 0xFFFFU) * (B >> 16);
	uint32_t hl = (A >> 16) * (B & 0xFFFFU);
	uint32_t mid = (ll >> 16) + (lh & 0xFFFFU) + (hl & 0xFFFFU);
	uint32_t hi = (A >> 16) * (B >> 16) + (lh >> 16) + (hl >> 16) + (mid >> 16);

	return ((uint64_t)hi << 32) | (uint32_t)((mid << 16) | (ll & 0xFFFFU));
#else
	return (uint64_t)A * B;
#endif
}

/**
 * @brief	A * B, modulo 2^64 as the C multiplication
 *
 * @param	A, B : 64-bit values
 *
 * @return	Lower 64 bits of the product
 */
MATH_INT64_INLINE uint64_t Mul64(uint64_t A, uint64_t B)
{
#if defined(__ARM_ARCH_ISA_THUMB) && __ARM_ARCH_ISA_THUMB == 1
	// The upper word products are needed only for their lower 32 bits
	return Mul32To64((uint32_t)A, (uint32_t)B) +
		((uint64_t)((uint32_t)A * (uint32_t)(B >> 32) + (uint32_t)(A >> 32) * (uint32_t)B) << 32);
#else
	return A * B;
#endif
}

/**
 * @brief	N / D and its remainder
 *
 * @param	N 	 : 64-bit dividend
 * @param	D 	 : 32-bit divisor, not 0
 * @param	pRem : Remainder, NULL if not needed
 *
 * @return	64-bit quotient
 */
MATH_INT64_INLINE uint64_t Div64By32(uint64_t N, uint32_t D, uint32_t *pRem)
{
#if defined(__ARM_ARCH_ISA_THUMB) && __ARM_ARCH_ISA_THUMB == 1
	uint32_t hi = (uint32_t)(N >> 32);
	uint32_t lo = (uint32_t)N;
	uint32_t qhi = 0U;
	uint32_t top;
	int n = 32;

	if (hi == 0U)
	{
		if (pRem != NULL)
		{
			*pRem = lo % D;
		}

		return lo / D;
	}

	// Upper word of the quotient, then the lower one bit by bit from the
	// remainder of the upper word. The lower word is shifted out as the
	// quotient bits are shifted in.
	if (hi >= D)
	{
		qhi = hi / D;
		hi -= qhi * D;
	}

	// Leading quotient bits that are 0, 8 at a time
	while (n > 8 && (hi >> 24) == 0U && ((hi << 8) | (lo >> 24)) < D)
	{
		hi = (hi << 8) | (lo >> 24);
		lo <<= 8;
		n -= 8;
	}
	if (D < 0x80000000U)
	{
		// The remainder stays below 2^31: no bit is shifted out of it
		while (n > 0)
		{
			hi = (hi << 1) | (lo >> 31);
			lo <<= 1;
			if (hi >= D)
			{
				hi -= D;
				lo |= 1U;
			}
			n--;
		}
	}
	else
	{
		while (n > 0)
		{
			// Bit 31 of the remainder shifted out: it is above D
			top = hi >> 31;
			hi = (hi << 1) | (lo >> 31);
			lo <<= 1;
			if (top != 0U || hi >= D)
			{
				hi -= D;
				lo |= 1U;
			}
			n--;
		}
	}
	if (pRem != NULL)
	{
		*pRem = hi;
	}

	return ((uint64_t)qhi << 32) | lo;
#else
	if (pRem != NULL)
	{
		*pRem = (uint32_t)(N % D);
	}

	return N / D;
#endif
}

/**
 * @brief	N / D and its remainder, a 64-bit divisor
 *
 * @param	N 	 : 64-bit dividend
 * @param	D 	 : 64-bit divisor, not 0
 * @param	pRem : Remainder, NULL if not needed
 *
 * @return	64-bit quotient
 */
MATH_INT64_INLINE uint64_t Div64(uint64_t N, uint64_t D, uint64_t *pRem)
{
#if defined(__ARM_ARCH_ISA_THUMB) && __ARM_ARCH_ISA_THUMB == 1
	uint64_t r = N;
	uint64_t q64;
	uint32_t q = 0U;
	uint32_t rem32;
	uint32_t dh;
	uint32_t nh;
	int s = 0;

	if ((D >> 32) == 0U)
	{
		q64 = Div64By32(N, (uint32_t)D, &rem32);
		if (pRem != NULL)
		{
			*pRem = rem32;
		}

		return q64;
	}

	// D from 2^32: the quotient fits 32 bits. The divisor is aligned under
	// the dividend on the upper words, 8 bits then 1 bit at a time: D << s
	// is not above 2^64 and D << (s + 1) is above N, the quotient has s + 1
	// bits.
	if (N >= D)
	{
		dh = (uint32_t)(D >> 32);
		nh = (uint32_t)(N >> 32);
		while (dh <= (nh >> 8))
		{
			dh <<= 8;
			s += 8;
		}
		while (dh <= (nh >> 1))
		{
			dh <<= 1;
			s++;
		}
		D <<= s;
		for (; s >= 0; s--)
		{
			q <<= 1;
			if (r >= D)
			{
				r -= D;
				q |= 1U;
			}
			D >>= 1;
		}
	}
	if (pRem != NULL)
	{
		*pRem = r;
	}

	return q;
#else
	if (pRem != NULL)
	{
		*pRem = N % D;
	}

	return N / D;
#endif
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wattributes"

/**
 * @brief	First multiple of D above N, (N / D + 1) * D modulo 2^64
 *
 * Ticks from a deadline missed by N to the first period of D after it, in
 * the phase of the period.
 *
 * @param	N : 64-bit value
 * @param	D : 32-bit period, not 0
 *
 * @return	64-bit multiple
 */
MATH_INT64_DIV_LOOP MATH_INT64_INLINE uint64_t NextMultiple64By32(uint64_t N, uint32_t D)
{
#if defined(__ARM_ARCH_ISA_THUMB) && __ARM_ARCH_ISA_THUMB == 1
	uint32_t rem;

	(void)Div64By32(N, D, &rem);

	return N - rem + D;
#else
	return (N / D + 1U) * D;
#endif
}

/**
 * @brief	First multiple of D above N, (N / D + 1) * D modulo 2^64
 *
 * @param	N : 64-bit value
 * @param	D : 64-bit period, not 0
 *
 * @return	64-bit multiple
 */
MATH_INT64_DIV_LOOP MATH_INT64_INLINE uint64_t NextMultiple64(uint64_t N, uint64_t D)
{
#if defined(__ARM_ARCH_ISA_THUMB) && __ARM_ARCH_ISA_THUMB == 1
	uint64_t rem;

	(void)Div64(N, D, &rem);

	return N - rem + D;
#else
	return (N / D + 1U) * D;
#endif
}

#pragma GCC diagnostic pop

/** @} End of group Utilities */

#endif // __MATH_INT64_H__
