/**-------------------------------------------------------------------------
@file	radio_nrf71.h

@brief	Antenna switch shared by the nRF7120 BLE and Wi-Fi radios.

@author	Hoang Nguyen Hoan
@date	Jan. 2, 2027

@license

MIT License

Copyright (c) 2027, I-SYST inc., all rights reserved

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
#ifndef __RADIO_NRF71_H__
#define __RADIO_NRF71_H__

#include <stdbool.h>

#include "nrf.h"
#include "nrf71_erratas.h"

// P0.05 selects WLAN when driven low. ANTSWC takes over during BLE events.
#define NRF71_ANTSW_PIN			5U
#define NRF71_ANTSW_CTRLSEL		(GPIO_PIN_CNF_CTRLSEL_ANTSWC << GPIO_PIN_CNF_CTRLSEL_Pos)

static inline void nRF71RadioAntennaInit(void)
{
	const uint32_t cfg = (GPIO_PIN_CNF_DIR_Output << GPIO_PIN_CNF_DIR_Pos) |
						 (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos);
	uint32_t pin;

#if NRF71_ERRATA_159_ENABLE_WORKAROUND
	if (nrf71_errata_159())
	{
		// Erratum 159. Enable the antenna switch supply on P0.09.
		*(volatile uint32_t *)0x5010F780UL |= 3U;
	}
#endif
	NRF_P0->OUTCLR = 1UL << NRF71_ANTSW_PIN;

	// MPSL can change CTRLSEL during Wi-Fi startup. Leave both switch
	// positions alone once either radio has configured P0.05.
	pin = NRF_P0->PIN_CNF[NRF71_ANTSW_PIN];
	if (pin != cfg && (pin & GPIO_PIN_CNF_CTRLSEL_Msk) != NRF71_ANTSW_CTRLSEL)
	{
		NRF_P0->PIN_CNF[NRF71_ANTSW_PIN] = cfg;
	}
}

static inline void nRF71RadioAntennaSelect(bool bBle)
{
	uint32_t cfg = NRF_P0->PIN_CNF[NRF71_ANTSW_PIN] & ~GPIO_PIN_CNF_CTRLSEL_Msk;

	if (bBle)
	{
		cfg |= NRF71_ANTSW_CTRLSEL;
	}
	NRF_P0->PIN_CNF[NRF71_ANTSW_PIN] = cfg;
}

#endif // __RADIO_NRF71_H__
