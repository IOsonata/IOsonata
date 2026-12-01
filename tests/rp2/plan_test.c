/**-------------------------------------------------------------------------
@file	plan_test.c

@brief	RP2040 and RP2350 PLL setting of a CPU frequency, host check

@license MIT License
Copyright (c) 2026 I-SYST inc. All rights reserved.
----------------------------------------------------------------------------*/
#include <assert.h>
#include <stdio.h>

#include "../../ARM/RPI/src/rp2_clock_plan.h"

static void Check(uint32_t Target, uint32_t Max, uint32_t Hz, uint32_t Fb, uint32_t D1, uint32_t D2)
{
	RpPllPlan_t p;

	assert(RpPllPlan(Target, Max, &p));
	assert(p.Hz == Hz);
	assert(p.Fb == Fb && p.Div1 == D1 && p.Div2 == D2);
	assert(RP_XOSC_HZ * p.Fb / (p.Div1 * p.Div2) == p.Hz);
	assert(RP_XOSC_HZ * p.Fb >= RP_VCO_MIN_HZ && RP_XOSC_HZ * p.Fb <= RP_VCO_MAX_HZ);
}

int main(void)
{
	uint32_t t;
	RpPllPlan_t p;
	RpPllPlan_t q;

	// The stock settings: 125 MHz of the RP2040 and 150 MHz of the RP2350
	Check(0, 125000000U, 125000000U, 125, 6, 2);
	Check(125000000U, 125000000U, 125000000U, 125, 6, 2);
	Check(400000000U, 125000000U, 125000000U, 125, 6, 2);
	Check(0, 150000000U, 150000000U, 125, 5, 2);
	// A lower frequency
	Check(100000000U, 125000000U, 100000000U, 125, 5, 3);
	Check(48000000U, 125000000U, 48000000U, 120, 6, 5);
	// Below all of them: the slowest, 756 MHz VCO and 7 * 6
	Check(12000000U, 125000000U, 18000000U, 63, 7, 6);
	// Below all of them: the slowest
	assert(RpPllPlan(1, 125000000U, &p));
	for (t = 1; t < 125000000U; t += 997U)
	{
		assert(RpPllPlan(t, 125000000U, &q));
		assert(q.Hz >= p.Hz && q.Hz <= 125000000U);
		// Never above the target, unless the target is below the slowest
		assert(q.Hz <= t || t < p.Hz);
	}
	// A target between two outputs gets the lower one
	assert(RpPllPlan(125000000U - 1U, 125000000U, &q));
	assert(q.Hz < 125000000U && q.Hz > 120000000U);
	puts("RP2 PLL setting of CoreFreq PASS");
	return 0;
}
