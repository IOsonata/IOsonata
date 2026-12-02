/**-------------------------------------------------------------------------
@file	stm32.h

@brief	Common STM32 CMSIS device-header selector.

		Include this file from STM32 port code that needs direct register access.
		It selects the correct ST CMSIS family header from the MCU macro supplied
		by the build.

		This is not a HAL header. It only selects the CMSIS register definitions.

@author	Hoang Nguyen Hoan
@date	July 2026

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
#ifndef __IOSONATA_STM32_H__
#define __IOSONATA_STM32_H__

#if defined(STM32F030xC) || defined(STM32F030x6) || defined(STM32F030x8) || defined(STM32F031x6) || defined(STM32F038xx) || \
	defined(STM32F042x6) || defined(STM32F048xx) || defined(STM32F051x8) || defined(STM32F058xx) || \
	defined(STM32F070x6) || defined(STM32F070xB) || defined(STM32F071xB) || defined(STM32F072xB) || \
	defined(STM32F078xx) || defined(STM32F091xC) || defined(STM32F098xx) || defined(STM32F0)
#define IOSONATA_STM32_F0		1
#include "stm32f0xx.h"

#elif defined(STM32F301x8) || defined(STM32F302x8) || defined(STM32F3)
#define IOSONATA_STM32_F3		1
#include "stm32f3xx.h"
#elif defined(STM32F405xx) || defined(STM32F415xx) || defined(STM32F407xx) || defined(STM32F417xx) || \
	defined(STM32F427xx) || defined(STM32F437xx) || defined(STM32F429xx) || defined(STM32F439xx) || \
	defined(STM32F401xx) || defined(STM32F401xC) || defined(STM32F401xE) || defined(STM32F410Tx) || defined(STM32F410Cx) || \
	defined(STM32F410Rx) || defined(STM32F411xE) || defined(STM32F446xx) || defined(STM32F469xx) || \
	defined(STM32F479xx) || defined(STM32F412Cx) || defined(STM32F412Rx) || defined(STM32F412Vx) || \
	defined(STM32F412Zx) || defined(STM32F413xx) || defined(STM32F423xx) || defined(STM32F4)
#define IOSONATA_STM32_F4		1
#if defined(STM32F401xx) && !defined(STM32F401xC) && !defined(STM32F401xE)
#define STM32F401xE
#endif
#include "stm32f4xx.h"

#elif defined(STM32L152xE)
#define IOSONATA_STM32_L1		1
#include "stm32l1xx.h"

#elif defined(STM32H753xx)
#define IOSONATA_STM32_H7		1
#include "stm32h7xx.h"

#elif defined(STM32L412xx) || defined(STM32L422xx) || defined(STM32L431xx) || defined(STM32L432xx) || \
	defined(STM32L433xx) || defined(STM32L442xx) || defined(STM32L443xx) || defined(STM32L451xx) || \
	defined(STM32L452xx) || defined(STM32L462xx) || defined(STM32L471xx) || defined(STM32L475xx) || \
	defined(STM32L476xx) || defined(STM32L485xx) || defined(STM32L486xx) || defined(STM32L496xx) || \
	defined(STM32L4A6xx) || defined(STM32L4P5xx) || defined(STM32L4Q5xx) || defined(STM32L4R5xx) || \
	defined(STM32L4R7xx) || defined(STM32L4R9xx) || defined(STM32L4S5xx) || defined(STM32L4S7xx) || \
	defined(STM32L4S9xx) || defined(STM32L4)
#define IOSONATA_STM32_L4		1
#include "stm32l4xx.h"

#elif defined(STM32G411xB) || defined(STM32G411xC) || defined(STM32G414xx) || defined(STM32G431xx) || \
	defined(STM32G441xx) || defined(STM32G471xx) || defined(STM32G473xx) || defined(STM32G474xx) || \
	defined(STM32G483xx) || defined(STM32G484xx) || defined(STM32G491xx) || defined(STM32G4A1xx) || \
	defined(STM32GBK1CB) || defined(STM32G4)
#define IOSONATA_STM32_G4		1
#include "stm32g4xx.h"

#elif defined(STM32WB10xx) || defined(STM32WB15xx) || defined(STM32WB30xx) || defined(STM32WB35xx) || \
	defined(STM32WB50xx) || defined(STM32WB55xx) || defined(STM32WB5Mxx) || defined(STM32WB)
#define IOSONATA_STM32_WB		1
#include "stm32wbxx.h"

#elif defined(STM32WBA) || defined(STM32WBA20xx) || defined(STM32WBA23xx) || defined(STM32WBA25xx) || \
	defined(STM32WBA50xx) || defined(STM32WBA52xx) || defined(STM32WBA54xx) || \
	defined(STM32WBA55xx) || defined(STM32WBA5Mxx) || defined(STM32WBA6xx) || \
	defined(STM32WBA62xx) || defined(STM32WBA63xx) || defined(STM32WBA64xx) || defined(STM32WBA65xx) || defined(STM32WBA6Mxx)
#define IOSONATA_STM32_WBA		1
#include "stm32wbaxx.h"

#else
#error "stm32.h: unsupported STM32 family or missing STM32 device macro"
#endif

#if defined(RNG) && defined(RNG_CR_RNGEN) && defined(RNG_SR_DRDY)
#define IOSONATA_STM32_HAS_RNG		1
#else
#define IOSONATA_STM32_HAS_RNG		0
#endif

// Backup registers of the RTC or TAMP, kept over a system reset, Standby and
// Shutdown, cleared by a backup domain reset
// The F3 RTC has 16 backup registers, the ST header of the F301x8 and F302x8
// declares 20
#if defined(IOSONATA_STM32_F3)
#define IOSONATA_STM32_NB_BKP		16
#elif defined(TAMP_BKP31R) || defined(RTC_BKP31R)
#define IOSONATA_STM32_NB_BKP		32
#elif defined(RTC_BKP19R)
#define IOSONATA_STM32_NB_BKP		20
#elif defined(TAMP_BKP15R)
#define IOSONATA_STM32_NB_BKP		16
#elif defined(RTC_BKP4R)
#define IOSONATA_STM32_NB_BKP		5
#else
#define IOSONATA_STM32_NB_BKP		0
#endif

#endif // __IOSONATA_STM32_H__


