/**-------------------------------------------------------------------------
@file	iopincfg_samd.h

@brief	SAM D11/D21 pin helpers shared by the pin configuration and the pin
		interrupts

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
#ifndef __IOPINCFG_SAMD_H__
#define __IOPINCFG_SAMD_H__

#include <stdbool.h>
#include <stdint.h>

#include "samdxxx.h"

static inline bool SamdPinValid(int PortNo, int PinNo)
{
	return PortNo >= 0 && PortNo < PORT_GROUP_NUMBER && PinNo >= 0 && PinNo < 32;
}

// Peripheral function of a pin, 0 to 7 for A to H
static inline void SamdPinMux(port_group_registers_t *pPort, int PinNo, uint32_t Func)
{
	uint32_t idx = (uint32_t)PinNo >> 1;
	uint8_t mux = pPort->PORT_PMUX[idx];

	if ((PinNo & 1) != 0)
	{
		mux = (mux & 0x0FU) | (uint8_t)(Func << 4);
	}
	else
	{
		mux = (mux & 0xF0U) | (uint8_t)Func;
	}
	pPort->PORT_PMUX[idx] = mux;
}

#endif // __IOPINCFG_SAMD_H__
