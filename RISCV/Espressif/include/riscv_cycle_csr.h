/**-------------------------------------------------------------------------
@file	riscv_cycle_csr.h

@brief	CPU cycle counter of the Espressif RISC-V cores.

RISCV_CYCLE_CSR names the CSR that IOsonataRiscvCycle32 and the delays of
idelay.h read. The ESP32-C2, C3, C6 and H2 have no standard cycle counter:
they count CPU cycles in the performance counter MPCCR, CSR 0x7E2, which the
startup of the port enables. The ESP32-C5 and C61 have the standard cycle
counter.

RISCV_DELAY_OVERHEAD_CYCLES is the time of a delay call beyond its count,
taken off each count by the delays. CoreClockTest measures it: the value of
its "Delay call ... cycles beyond the count" lines. ESP32-C3 measured 0 cycles at 160 MHz and
6 cycles at 80 MHz. Both speeds passed CoreClockTest with the common
6-cycle setting. For the other Espressif cores this value is an estimate.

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

#if defined(ESP32C2) || defined(ESP32C3) || defined(ESP32C6) || defined(ESP32H2)
#define RISCV_CYCLE_CSR		"0x7E2"
#else
#define RISCV_CYCLE_CSR		"cycle"
#endif

#define RISCV_DELAY_OVERHEAD_CYCLES		6

#endif // __RISCV_CYCLE_CSR_H__
