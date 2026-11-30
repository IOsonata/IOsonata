/**-------------------------------------------------------------------------
@file	riscv_cycle_csr.h

@brief	CPU cycle counter of the R9A02.

RISCV_CYCLE_CSR names the CSR that IOsonataRiscvCycle32 and the delays of
idelay.h read: mcycle.

RISCV_DELAY_OVERHEAD_CYCLES is the time of a delay call beyond its count,
taken off each count by the delays. CoreClockTest measures it: the value of
its "Delay call ... cycles beyond the count" lines. 12 is from the 1000-call
timings of CoreClockTest, November 30, 2026, at 48 and 24 MHz: 14.7 to 18.7
cycles a call for nsDelay and usDelay, about 4 of them the loop of the test.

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

#define RISCV_DELAY_OVERHEAD_CYCLES		12

#endif // __RISCV_CYCLE_CSR_H__
