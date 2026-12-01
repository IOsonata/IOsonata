/**-------------------------------------------------------------------------
@file wake_test.cpp
@brief SAM4E Backup mode wake pins set by the pin driver, against host registers.
@license MIT License
Copyright (c) 2026 I-SYST inc. All rights reserved.
----------------------------------------------------------------------------*/
#include <cassert>
#include <cstdint>
#include <cstdio>

#define _SAM4E_
#define __INTERRUPT_H__
#define __I volatile
#define __O volatile
#define __IO volatile
#include "component/supc.h"

static Sam4eSupc s_Supc;
static uint32_t s_Mask;
static uint32_t DisableInterrupt()
{
	uint32_t previous = s_Mask;

	s_Mask = 1;
	return previous;
}
static void EnableInterrupt(uint32_t Previous)
{
	s_Mask = Previous;
}
#define SAM4E_SUPC (&s_Supc)
#include "../../ARM/Microchip/SAM4E/src/sam4e_wakepin.h"

int main()
{
	static const int ports[] = {0,0,0,0,0,0,0,0,0,0,0,0,1,1,0,0};
	static const int pins[] = {0,1,2,4,5,8,9,11,14,19,20,30,2,5,15,16};
	uint32_t before;
	uint32_t bit;
	int i;

	for (i = 0; i < 16; i++)
	{
		bit = 1U << i;
		s_Supc.SUPC_WUIR = 0xffffffffU;
		assert(Sam4eWakePinSet(ports[i], pins[i], IOPINSENSE_LOW_TRANSITION));
		assert(s_Supc.SUPC_WUIR == (0xffffffffU & ~(bit << 16)));
		assert(Sam4eWakePinSet(ports[i], pins[i], IOPINSENSE_HIGH_TRANSITION));
		assert(s_Supc.SUPC_WUIR == 0xffffffffU);
		assert(Sam4eWakePinSet(ports[i], pins[i], IOPINSENSE_DISABLE));
		assert(s_Supc.SUPC_WUIR == (0xffffffffU & ~(bit | (bit << 16))));
		assert(s_Mask == 0);
	}
	// Not a wake input, or both levels
	before = s_Supc.SUPC_WUIR;
	assert(!Sam4eWakePinSet(-1, 0, IOPINSENSE_LOW_TRANSITION));
	assert(!Sam4eWakePinSet(0, 3, IOPINSENSE_LOW_TRANSITION));
	assert(!Sam4eWakePinSet(0, 0, IOPINSENSE_TOGGLE));
	assert(s_Supc.SUPC_WUIR == before);
	// The pin interrupt arms and disarms the wake pin of the Backup mode
	s_Supc.SUPC_WUIR = 0;
	assert(Sam4eWakePinSet(IOPORTA, 0, IOPINSENSE_HIGH_TRANSITION));
	assert(s_Supc.SUPC_WUIR == (1U | (1U << 16)));
	assert(Sam4eWakePinSet(IOPORTA, 0, IOPINSENSE_LOW_TRANSITION));
	assert(s_Supc.SUPC_WUIR == 1U);
	assert(Sam4eWakePinSet(IOPORTA, 0, IOPINSENSE_DISABLE));
	assert(s_Supc.SUPC_WUIR == 0U);
	std::puts("SAM4E wake pins of the pin driver PASS");
	return 0;
}
