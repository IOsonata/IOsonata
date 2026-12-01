/**-------------------------------------------------------------------------
@file	sam4e_wakepin.h

@brief	SAM4E Backup mode wake pins of the SUPC, set by the pin driver

The wake setting of a pin belongs to the pin driver and to the application: the
pin driver sets the SUPC wake input of a pin when the interrupt of the pin is
enabled and clears it when the interrupt is disabled. The core power code has
no wake function.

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
#ifndef __SAM4E_WAKEPIN_H__
#define __SAM4E_WAKEPIN_H__

#include <stdbool.h>
#include <stdint.h>

#include "coredev/iopincfg.h"
#include "coredev/interrupt.h"

// WKUP0 to WKUP15 inputs of the SUPC, datasheet tables 10-2 and 10-3
static const struct {
	int Port;
	int Pin;
} s_Sam4eWakePins[] = {
	{ IOPORTA, 0 }, { IOPORTA, 1 }, { 0, 2 }, { 0, 4 },
	{ 0, 5 }, { 0, 8 }, { 0, 9 }, { 0, 11 },
	{ 0, 14 }, { 0, 19 }, { 0, 20 }, { 0, 30 },
	{ 1, 2 }, { 1, 5 }, { 0, 15 }, { 0, 16 }
};

/**
 * @brief	Set the Backup mode wake level of a pin
 *
 * Called by the pin driver with the sense of the pin interrupt. A pin that is
 * not a WKUP input is not changed. A wake up by both levels cannot be armed.
 *
 * @param	PortNo : Port number
 * @param	PinNo : Pin number
 * @param	Sense : IOPINSENSE value
 *
 * @return	true if the pin is a wake input and the sense was set
 */
static inline bool Sam4eWakePinSet(int PortNo, int PinNo, int Sense)
{
	uint32_t state;
	uint32_t reg;
	uint32_t bit;
	unsigned i;

	if (Sense != IOPINSENSE_DISABLE && Sense != IOPINSENSE_LOW_TRANSITION &&
		Sense != IOPINSENSE_HIGH_TRANSITION)
	{
		return false;
	}
	for (i = 0; i < sizeof(s_Sam4eWakePins) / sizeof(s_Sam4eWakePins[0]); i++)
	{
		if (PortNo == s_Sam4eWakePins[i].Port && PinNo == s_Sam4eWakePins[i].Pin)
		{
			bit = 1UL << i;
			state = DisableInterrupt();
			reg = SAM4E_SUPC->SUPC_WUIR & ~(bit | (bit << 16));
			if (Sense != IOPINSENSE_DISABLE)
			{
				reg |= bit;
			}
			if (Sense == IOPINSENSE_HIGH_TRANSITION)
			{
				reg |= bit << 16;
			}
			SAM4E_SUPC->SUPC_WUIR = reg;
			EnableInterrupt(state);
			return true;
		}
	}
	return false;
}

#endif // __SAM4E_WAKEPIN_H__
