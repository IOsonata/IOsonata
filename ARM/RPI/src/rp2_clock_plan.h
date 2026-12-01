/**-------------------------------------------------------------------------
@file	rp2_clock_plan.h

@brief	RP2040 and RP2350 system PLL setting of a CPU frequency

The PLL runs from the 12 MHz crystal with a reference divider of 1. The VCO
runs at 750 to 1600 MHz and has two post dividers of 1 to 7.

@author	Hoang Nguyen Hoan
@date	Dec. 1, 2026

@license

MIT License

Copyright (c) 2026 I-SYST inc. All rights reserved.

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
#ifndef __RP2_CLOCK_PLAN_H__
#define __RP2_CLOCK_PLAN_H__

#include <stdbool.h>
#include <stdint.h>

#define RP_XOSC_HZ			12000000UL
#define RP_VCO_MIN_HZ		750000000UL
#define RP_VCO_MAX_HZ		1600000000UL

typedef struct {
	uint32_t Fb;		//!< Feedback divider
	uint32_t Div1;		//!< Post divider 1
	uint32_t Div2;		//!< Post divider 2
	uint32_t Hz;		//!< PLL output
} RpPllPlan_t;

/**
 * @brief	Find the PLL setting of a CPU frequency
 *
 * @param	Target : CPU frequency in Hz. 0 is the fastest, otherwise the
 * 					 fastest at or below it, or the slowest when it is below
 * 					 all of them
 * @param	Max : Fastest CPU frequency of the MCU
 * @param	pPlan : Setting found
 *
 * Only an exact output frequency is used. Of two settings of the same output
 * the higher VCO frequency wins, as the Pico SDK does for less jitter, then the
 * larger post divider 1.
 *
 * @return	true on success
 */
static inline bool RpPllPlan(uint32_t Target, uint32_t Max, RpPllPlan_t *pPlan)
{
	RpPllPlan_t fit = { 0, 0, 0, 0 };
	RpPllPlan_t slow = { 0, 0, 0, 0 };
	uint32_t limit = (Target == 0U || Target > Max) ? Max : Target;
	uint32_t fb;
	uint32_t d1;
	uint32_t d2;
	uint32_t vco;
	uint32_t div;

	for (fb = 16; fb <= 320; fb++)
	{
		vco = RP_XOSC_HZ * fb;
		if (vco < RP_VCO_MIN_HZ || vco > RP_VCO_MAX_HZ)
		{
			continue;
		}
		for (d1 = 7; d1 >= 1; d1--)
		{
			for (d2 = d1; d2 >= 1; d2--)
			{
				div = d1 * d2;
				if (vco % div != 0U || vco / div > Max)
				{
					continue;
				}
				uint32_t hz = vco / div;

				if (slow.Hz == 0U || hz < slow.Hz || (hz == slow.Hz && fb > slow.Fb))
				{
					slow.Fb = fb;
					slow.Div1 = d1;
					slow.Div2 = d2;
					slow.Hz = hz;
				}
				if (hz <= limit && (fit.Hz == 0U || hz > fit.Hz || (hz == fit.Hz && fb > fit.Fb)))
				{
					fit.Fb = fb;
					fit.Div1 = d1;
					fit.Div2 = d2;
					fit.Hz = hz;
				}
			}
		}
	}
	if (fit.Hz != 0U)
	{
		*pPlan = fit;
	}
	else if (slow.Hz != 0U)
	{
		*pPlan = slow;
	}
	else
	{
		return false;
	}
	return true;
}

#endif // __RP2_CLOCK_PLAN_H__
