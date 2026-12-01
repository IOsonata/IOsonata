/**-------------------------------------------------------------------------
@file	clock_fw.c

@brief	STM32G4 clock and power test firmware

Linked with the production system file, ARM/ST/STM32G4xx/src/system_stm32g4xx.c,
for run_clock.py. The emulator calls its functions directly. This file gives it
the register addresses from the CMSIS device header, g_ClkTestAddr, word index:
	0	RCC CR
	1	RCC CFGR
	2	RCC PLLCFGR
	3	RCC CIER
	4	RCC APB1ENR1
	5	RCC BDCR
	6	RCC CSR
	7	FLASH ACR
	8	PWR CR1
	9	PWR SR2
	10	PWR SCR
	11	PWR CR5
	12	SCB SCR

@author	Hoang Nguyen Hoan
@date	Dec. 1, 2026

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
#include <stdint.h>

#include "stm32g4xx.h"
#include "coredev/system_core_clock.h"

// Defined in ResetEntry.c of the library
uint32_t SystemMicroSecLoopCnt = 0x10000;

// Defined by the vector file of the library, SystemInit loads VTOR with it
void (* const __Vectors[])(void) = { 0 };

const uint32_t g_ClkTestAddr[] = {
	(uint32_t)&RCC->CR,
	(uint32_t)&RCC->CFGR,
	(uint32_t)&RCC->PLLCFGR,
	(uint32_t)&RCC->CIER,
	(uint32_t)&RCC->APB1ENR1,
	(uint32_t)&RCC->BDCR,
	(uint32_t)&RCC->CSR,
	(uint32_t)&FLASH->ACR,
	(uint32_t)&PWR->CR1,
	(uint32_t)&PWR->SR2,
	(uint32_t)&PWR->SCR,
	(uint32_t)&PWR->CR5,
	(uint32_t)&SCB->SCR,
};

// Oscillator selection of the test, before SystemInit
void ClkTestOsc(uint32_t CoreType, uint32_t CoreHz, uint32_t LowType, uint32_t CoreFreq)
{
	g_McuOsc.CoreOsc.Type = (OSC_TYPE)CoreType;
	g_McuOsc.CoreOsc.Freq = CoreHz;
	g_McuOsc.LowPwrOsc.Type = (OSC_TYPE)LowType;
	g_McuOsc.CoreFreq = CoreFreq;
}
