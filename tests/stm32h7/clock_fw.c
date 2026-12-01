/**-------------------------------------------------------------------------
@file	clock_fw.c

@brief	STM32H7 clock and power test firmware

Linked with the production system file, ARM/ST/STM32H7xx/src/system_stm32h7xx.c,
for run_clock.py. The emulator calls its functions directly. This file gives it
the register addresses from the CMSIS device header, g_ClkTestAddr, word index:
	0	RCC CR
	1	RCC CFGR
	2	RCC D1CFGR
	3	RCC D2CFGR
	4	RCC D3CFGR
	5	RCC PLLCKSELR
	6	RCC PLLCFGR
	7	RCC PLL1DIVR
	8	RCC PLL1FRACR
	9	RCC CIER
	10	RCC BDCR
	11	RCC CSR
	12	FLASH ACR
	13	PWR CR1
	14	PWR CSR1
	15	PWR CR3
	16	PWR CPUCR
	17	PWR D3CR
	18	SCB SCR
and the bit masks the model uses, g_ClkTestBit, so the script checks its own
constants against the header.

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

#include "stm32h7xx.h"
#include "coredev/system_core_clock.h"

// Defined in ResetEntry.c of the library
uint32_t SystemMicroSecLoopCnt = 0x10000;

// Defined by the vector file of the library, SystemInit loads VTOR with it
void (* const __Vectors[])(void) = { 0 };

const uint32_t g_ClkTestAddr[] = {
	(uint32_t)&RCC->CR,
	(uint32_t)&RCC->CFGR,
	(uint32_t)&RCC->D1CFGR,
	(uint32_t)&RCC->D2CFGR,
	(uint32_t)&RCC->D3CFGR,
	(uint32_t)&RCC->PLLCKSELR,
	(uint32_t)&RCC->PLLCFGR,
	(uint32_t)&RCC->PLL1DIVR,
	(uint32_t)&RCC->PLL1FRACR,
	(uint32_t)&RCC->CIER,
	(uint32_t)&RCC->BDCR,
	(uint32_t)&RCC->CSR,
	(uint32_t)&FLASH->ACR,
	(uint32_t)&PWR->CR1,
	(uint32_t)&PWR->CSR1,
	(uint32_t)&PWR->CR3,
	(uint32_t)&PWR->CPUCR,
	(uint32_t)&PWR->D3CR,
	(uint32_t)&SCB->SCR,
};

const uint32_t g_ClkTestBit[] = {
	// 0 RCC CR: HSION HSIKERON HSIRDY HSIDIV HSIDIVF CSION CSIRDY CSIKERON
	RCC_CR_HSION, RCC_CR_HSIKERON, RCC_CR_HSIRDY, RCC_CR_HSIDIV_Msk, RCC_CR_HSIDIVF, RCC_CR_CSION, RCC_CR_CSIRDY, RCC_CR_CSIKERON,
	// 8 RCC CR: HSEON HSERDY HSEBYP CSSHSEON PLL1ON PLL1RDY
	RCC_CR_HSEON, RCC_CR_HSERDY, RCC_CR_HSEBYP, RCC_CR_CSSHSEON, RCC_CR_PLL1ON, RCC_CR_PLL1RDY,
	// 14 RCC CFGR: SW SWS STOPWUCK STOPKERWUCK
	RCC_CFGR_SW_Msk, RCC_CFGR_SWS_Msk, RCC_CFGR_STOPWUCK, RCC_CFGR_STOPKERWUCK,
	// 18 D1CFGR: HPRE D1PPRE D1CPRE, D2CFGR: D2PPRE1 D2PPRE2, D3CFGR: D3PPRE
	RCC_D1CFGR_HPRE_Msk, RCC_D1CFGR_D1PPRE_Msk, RCC_D1CFGR_D1CPRE_Msk, RCC_D2CFGR_D2PPRE1_Msk, RCC_D2CFGR_D2PPRE2_Msk,
	RCC_D3CFGR_D3PPRE_Msk,
	// 24 PLLCKSELR: PLLSRC DIVM1, PLLCFGR: FRACEN VCOSEL RGE DIVP1EN DIVQ1EN DIVR1EN
	RCC_PLLCKSELR_PLLSRC_Msk, RCC_PLLCKSELR_DIVM1_Msk, RCC_PLLCFGR_PLL1FRACEN, RCC_PLLCFGR_PLL1VCOSEL, RCC_PLLCFGR_PLL1RGE_Msk,
	RCC_PLLCFGR_DIVP1EN, RCC_PLLCFGR_DIVQ1EN, RCC_PLLCFGR_DIVR1EN,
	// 32 PLL1DIVR: N1 P1 Q1 R1
	RCC_PLL1DIVR_N1_Msk, RCC_PLL1DIVR_P1_Msk, RCC_PLL1DIVR_Q1_Msk, RCC_PLL1DIVR_R1_Msk,
	// 36 BDCR: LSEON LSERDY LSEBYP RTCSEL RTCEN, CSR: LSION LSIRDY
	RCC_BDCR_LSEON, RCC_BDCR_LSERDY, RCC_BDCR_LSEBYP, RCC_BDCR_RTCSEL, RCC_BDCR_RTCEN, RCC_CSR_LSION, RCC_CSR_LSIRDY,
	// 43 FLASH ACR: LATENCY WRHIGHFREQ
	FLASH_ACR_LATENCY_Msk, FLASH_ACR_WRHIGHFREQ_Msk,
	// 45 PWR CR1: LPDS DBP, CSR1: ACTVOSRDY, D3CR: VOS VOSRDY
	PWR_CR1_LPDS, PWR_CR1_DBP, PWR_CSR1_ACTVOSRDY, PWR_D3CR_VOS_Msk, PWR_D3CR_VOSRDY,
	// 50 PWR CPUCR: PDDS_D1 PDDS_D2 PDDS_D3 STOPF SBF CSSF, CR3: BYPASS LDOEN SCUEN
	PWR_CPUCR_PDDS_D1, PWR_CPUCR_PDDS_D2, PWR_CPUCR_PDDS_D3, PWR_CPUCR_STOPF, PWR_CPUCR_SBF, PWR_CPUCR_CSSF,
	PWR_CR3_BYPASS, PWR_CR3_LDOEN, PWR_CR3_SCUEN,
	// 59 SCB SCR: SLEEPONEXIT SLEEPDEEP, CCR: IC
	SCB_SCR_SLEEPONEXIT_Msk, SCB_SCR_SLEEPDEEP_Msk, SCB_CCR_IC_Msk,
	// 62 FPU: the CPACR is not part of the model
	0,
};

// Oscillator selection of the test, before SystemInit
void ClkTestOsc(uint32_t CoreType, uint32_t CoreHz, uint32_t LowType, uint32_t CoreFreq)
{
	g_McuOsc.CoreOsc.Type = (OSC_TYPE)CoreType;
	g_McuOsc.CoreOsc.Freq = CoreHz;
	g_McuOsc.LowPwrOsc.Type = (OSC_TYPE)LowType;
	g_McuOsc.CoreFreq = CoreFreq;
}
