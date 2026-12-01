/**-------------------------------------------------------------------------
@file	clk48_stm32l4.h

@brief	48 MHz clock of the STM32L4 and L4+ peripherals: the MSI at 48 MHz

The USB OTG FS and the RNG take the MSI at 48 MHz as their 48 MHz clock
(CCIPR CLK48SEL). The system file starts the MSI only when the core runs on it.
Stm32l4Clk48Msi starts it at 48 MHz when the core does not use it, and refuses
when the core runs on the MSI at another range: the range is never changed
under a live system clock. Header only, for the drivers of the L4 family.

@author	Hoang Nguyen Hoan
@date	Dec. 1, 2026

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
#ifndef __CLK48_STM32L4_H__
#define __CLK48_STM32L4_H__

#include <stdint.h>
#include <stdbool.h>

#include "stm32.h"

#ifdef __cplusplus
extern "C" {
#endif

#if defined(IOSONATA_STM32_L4)

#define STM32L4_CLK48_POLLS			2000000U

/**
 * @brief	Select the MSI at 48 MHz as the 48 MHz peripheral clock
 *
 * @return	true : the MSI runs at 48 MHz and CLK48SEL selects it
 */
static inline bool Stm32l4Clk48Msi(void)
{
	uint32_t sws = (RCC->CFGR & RCC_CFGR_SWS) >> RCC_CFGR_SWS_Pos;
	bool bUsed = sws == 0U ||
		(sws == 3U && (RCC->PLLCFGR & RCC_PLLCFGR_PLLSRC) == RCC_PLLCFGR_PLLSRC_MSI);

	if (bUsed == false)
	{
		RCC->CR = (RCC->CR & ~RCC_CR_MSIRANGE) | RCC_CR_MSIRANGE_11 | RCC_CR_MSIRGSEL | RCC_CR_MSION;
		for (uint32_t i = 0; i < STM32L4_CLK48_POLLS && (RCC->CR & RCC_CR_MSIRDY) == 0U; i++)
		{
		}
	}

	uint32_t range = (RCC->CR & RCC_CR_MSIRGSEL) != 0U ?
		(RCC->CR & RCC_CR_MSIRANGE) >> RCC_CR_MSIRANGE_Pos :
		(RCC->CSR & RCC_CSR_MSISRANGE) >> RCC_CSR_MSISRANGE_Pos;

	if (range != 11U || (RCC->CR & RCC_CR_MSIRDY) == 0U)
	{
		return false;
	}
	RCC->CCIPR |= RCC_CCIPR_CLK48SEL;

	return true;
}

#endif

#ifdef __cplusplus
}
#endif

#endif // __CLK48_STM32L4_H__
