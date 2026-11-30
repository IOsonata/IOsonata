/**-------------------------------------------------------------------------
@file	riscv_cycle_csr.h

@brief	CPU cycle counter of the RP2350 Hazard3 cores.

RISCV_CYCLE_CSR names the CSR that IOsonataRiscvCycle32 and the delays of
idelay.h read: mcycle, which the startup of the port enables in
mcountinhibit.

RISCV_DELAY_OVERHEAD_CYCLES is the time of a delay call beyond its count,
taken off each count by the delays. Pico 2 CoreClockTest measured 13 cycles
at 150 MHz and 8 cycles at 75 MHz. Use the smaller value so the fixed
correction fits both measurements.

@author	Hoang Nguyen Hoan
@date	Nov. 30, 2026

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
#ifndef __RISCV_CYCLE_CSR_H__
#define __RISCV_CYCLE_CSR_H__

#define RISCV_CYCLE_CSR		"mcycle"

#define RISCV_DELAY_OVERHEAD_CYCLES		8

#endif // __RISCV_CYCLE_CSR_H__
