/**-------------------------------------------------------------------------
@file	stm32_wakepin.h

@brief	STM32 wake up pins of the power off, set by the pin driver

The wake setting of a pin belongs to the pin driver and to the application,
not to the core power code. IOPinSetSense, and the interrupt of a pin, arm the
wake up input of the PWR for the power off, and the disable clears it. The PWR
registers belong to the core: the pin driver may write them, the core power
code does not look at the pin or at the GPIO registers.

The pull resistor of the pin is read from the GPIO setup of the pin when the
wake is armed, so the pin is configured before. L4 and G4 keep it through
PWR PUCRx and PDCRx with APC, the H7 through WKUPEPR, the WBA through the
IORETENRx registers.

A WKUP input is level sensitive: a high or a low level wakes the MCU, both at
once cannot be set.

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
#ifndef __STM32_WAKEPIN_H__
#define __STM32_WAKEPIN_H__

#include <stdbool.h>
#include <stdint.h>

#include "stm32.h"
#include "coredev/iopincfg.h"
#include "iopinctrl.h"

#if defined(IOSONATA_STM32_F0) || defined(IOSONATA_STM32_F3) || defined(IOSONATA_STM32_F4) || defined(IOSONATA_STM32_L1)
#define STM32_WAKE_V1				// PWR CSR EWUPx, rising level only
#elif defined(IOSONATA_STM32_L4) || defined(IOSONATA_STM32_G4)
#define STM32_WAKE_V2				// PWR CR3 EWUPx, CR4 WPx, PUCRx, PDCRx
#elif defined(IOSONATA_STM32_H7)
#define STM32_WAKE_H7				// PWR WKUPEPR
#elif defined(IOSONATA_STM32_WBA)
#define STM32_WAKE_WBA				// PWR WUCR1 to WUCR3, IORETENRx
#endif

#if defined(STM32_WAKE_V1) || defined(STM32_WAKE_V2) || defined(STM32_WAKE_H7) || defined(STM32_WAKE_WBA)

#define STM32_WAKE_AVAILABLE

// First wake up pin enable bit of PWR CSR
#if defined(PWR_CSR_EWUP1_Pos)
#define STM32_WAKE_EWUP_POS			PWR_CSR_EWUP1_Pos
#elif defined(PWR_CSR_EWUP_Pos)
#define STM32_WAKE_EWUP_POS			PWR_CSR_EWUP_Pos
#endif

typedef struct {
	uint8_t Port;
	uint8_t Pin;
	uint8_t Line;		// WKUP line, 0 is WKUP1
	uint8_t Select;		// Input of the line, WBA only
} Stm32WakePin_t;

static const Stm32WakePin_t s_Stm32WakePins[] = {
#if defined(STM32_WAKE_V1)
#if defined(IOSONATA_STM32_F0) || defined(IOSONATA_STM32_F3)
	{ IOPORTA, 0, 0, 0 }, { IOPORTC, 13, 1, 0 },
#elif defined(IOSONATA_STM32_F4)
	{ IOPORTA, 0, 0, 0 },
#else
	{ IOPORTA, 0, 0, 0 }, { IOPORTC, 13, 1, 0 }, { IOPORTE, 6, 2, 0 },
#endif
#elif defined(STM32_WAKE_V2)
	{ IOPORTA, 0, 0, 0 }, { IOPORTC, 13, 1, 0 }, { IOPORTE, 6, 2, 0 },
	{ IOPORTA, 2, 3, 0 }, { IOPORTC, 5, 4, 0 },
#elif defined(STM32_WAKE_H7)
	{ IOPORTA, 0, 0, 0 }, { IOPORTA, 2, 1, 0 }, { IOPORTI, 8, 2, 0 },
	{ IOPORTC, 13, 3, 0 }, { IOPORTI, 11, 4, 0 }, { IOPORTC, 1, 5, 0 },
#else
	// Each line has up to four selectable inputs
	{ IOPORTA, 0, 0, 0 }, { IOPORTB, 2, 0, 1 },	// WKUP1
	{ IOPORTA, 4, 1, 0 }, { IOPORTC, 13, 1, 1 },	// WKUP2
	{ IOPORTA, 1, 2, 1 }, { IOPORTB, 6, 2, 2 },	// WKUP3
	{ IOPORTA, 2, 3, 0 }, { IOPORTB, 1, 3, 1 },	// WKUP4
	{ IOPORTA, 3, 4, 1 }, { IOPORTB, 7, 4, 2 },	// WKUP5
	{ IOPORTA, 12, 5, 0 }, { IOPORTA, 5, 5, 1 },	// WKUP6
	{ IOPORTB, 14, 6, 0 }, { IOPORTA, 6, 6, 1 },	// WKUP7
	{ IOPORTA, 7, 7, 1 }, { IOPORTB, 9, 7, 2 },	// WKUP8
#endif
};

// Pull resistor of the GPIO setup of a pin: 0 none, 1 pull up, 2 pull down
static inline uint32_t Stm32WakePull(int PortNo, int PinNo)
{
	GPIO_TypeDef *reg = Stm32Gpio(PortNo);
	uint32_t pull;

	if (reg == NULL)
	{
		return 0;
	}

	pull = (reg->PUPDR >> (2U * (unsigned)PinNo)) & 3U;

	return pull == 3U ? 0U : pull;
}

/**
 * @brief	Arm or clear the wake up of the power off of a pin
 *
 * @param	PortNo : Port number
 * @param	PinNo  : Pin number
 * @param	Sense  : IOPINSENSE_HIGH_TRANSITION wakes on a high level,
 * 					 IOPINSENSE_LOW_TRANSITION on a low level,
 * 					 IOPINSENSE_DISABLE clears the wake of the pin.
 * 					 Any other value is refused.
 *
 * @return	true when the pin is a wake up pin of the MCU and the setting is
 * 			in effect, false for another pin, another sense or when the
 * 			register did not take the setting.
 */
static inline bool Stm32WakePinSet(int PortNo, int PinNo, int Sense)
{
	uint32_t idx;
	uint32_t count = sizeof(s_Stm32WakePins) / sizeof(s_Stm32WakePins[0]);
	bool low = Sense == IOPINSENSE_LOW_TRANSITION;
	bool on = Sense != IOPINSENSE_DISABLE;
	uint32_t line;
	uint32_t bit;
#if defined(STM32_WAKE_V1)
	// No pull resistor to keep
#elif defined(STM32_WAKE_V2)
	volatile uint32_t *pucr;
	volatile uint32_t *pdcr;
	uint32_t pin = 1UL << (unsigned)PinNo;
	uint32_t pull;
#elif defined(STM32_WAKE_H7)
	uint32_t epr;
	uint32_t pull;
#else
	uint32_t pull;
	volatile uint32_t *pRet = NULL;
	uint32_t shift;
	uint32_t sel;
#endif

	for (idx = 0; idx < count; idx++)
	{
		if (s_Stm32WakePins[idx].Port == PortNo && s_Stm32WakePins[idx].Pin == PinNo)
		{
			break;
		}
	}
	if (idx == count)
	{
		return false;
	}

	if (Sense != IOPINSENSE_DISABLE && Sense != IOPINSENSE_HIGH_TRANSITION &&
		Sense != IOPINSENSE_LOW_TRANSITION)
	{
		return false;
	}

	line = s_Stm32WakePins[idx].Line;
	bit = 1UL << line;

#if defined(RCC_APB1ENR1_PWREN)
	RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
	(void)RCC->APB1ENR1;
#elif defined(RCC_APB1ENR_PWREN)
	RCC->APB1ENR |= RCC_APB1ENR_PWREN;
	(void)RCC->APB1ENR;
#endif

#if defined(STM32_WAKE_V1)
	// Rising level only. The hardware forces the pin to input pull down while
	// the bit is set.
	if (low)
	{
		return false;
	}
	PWR->CSR = on ? (PWR->CSR | (bit << STM32_WAKE_EWUP_POS)) :
					(PWR->CSR & ~(bit << STM32_WAKE_EWUP_POS));

	return true;
#elif defined(STM32_WAKE_V2)
	pucr = &PWR->PUCRA + 2U * (unsigned)PortNo;
	pdcr = pucr + 1;
	pull = on ? Stm32WakePull(PortNo, PinNo) : 0U;

	// The wake is off while it is changed
	PWR->CR3 &= ~bit;
	if (on == false)
	{
		PWR->CR4 &= ~bit;
		(void)PWR->CR4;
		*pucr &= ~pin;
		*pdcr &= ~pin;
		return true;
	}

	PWR->CR4 = low ? (PWR->CR4 | bit) : (PWR->CR4 & ~bit);
	// Read back, a PWR_CR4 write can be pending at the low power mode entry
	(void)PWR->CR4;

	// Pull resistor of the pin kept in power off
	*pucr = pull == 1U ? *pucr | pin : *pucr & ~pin;
	*pdcr = pull == 2U ? *pdcr | pin : *pdcr & ~pin;
	if (pull != 0U)
	{
		PWR->CR3 |= PWR_CR3_APC;
	}
	PWR->CR3 |= bit;

	return true;
#elif defined(STM32_WAKE_H7)
	pull = on ? Stm32WakePull(PortNo, PinNo) : 0U;
	epr = PWR->WKUPEPR;
	epr &= ~(bit | (bit << PWR_WKUPEPR_WKUPP1_Pos) |
			 (3UL << (PWR_WKUPEPR_WKUPPUPD1_Pos + 2U * line)));
	if (on)
	{
		epr |= bit | (low ? (bit << PWR_WKUPEPR_WKUPP1_Pos) : 0U) |
			   (pull << (PWR_WKUPEPR_WKUPPUPD1_Pos + 2U * line));
	}
	PWR->WKUPEPR = epr;

	return true;
#else
	pull = on ? Stm32WakePull(PortNo, PinNo) : 0U;
	shift = line * 2U;
	sel = (uint32_t)s_Stm32WakePins[idx].Select << shift;

	// Another pin may own this WKUP line.
	if (!on && (PWR->WUCR3 & (3UL << shift)) != sel)
	{
		return false;
	}

	PWR->WUCR1 &= ~bit;
	if (on == false)
	{
		return true;
	}

	PWR->WUCR2 = low ? (PWR->WUCR2 | bit) : (PWR->WUCR2 & ~bit);
	PWR->WUCR3 = (PWR->WUCR3 & ~(3UL << shift)) | sel;

	// The pull of the pin is kept in Standby by the retention of the pin.
	// Only pins with a pull are retained, the retention of other pins is left
	// alone.
	if (pull != 0U)
	{
		switch (PortNo)
		{
			case IOPORTA:
				pRet = &PWR->IORETENRA;
				break;
			case IOPORTB:
				pRet = &PWR->IORETENRB;
				break;
			case IOPORTC:
				pRet = &PWR->IORETENRC;
				break;
			default:
				break;
		}
		if (pRet != NULL)
		{
			*pRet |= 1UL << (unsigned)PinNo;
			(void)*pRet;
		}
	}

	PWR->WUCR1 |= bit;

	return (PWR->WUCR1 & bit) == bit &&
		   (PWR->WUCR2 & bit) == (low ? bit : 0U) &&
		   (PWR->WUCR3 & (3UL << shift)) == sel;
#endif
}

/**
 * @brief	Wake up of the power off for a pin sense of the pin driver
 *
 * A level wakes the MCU, both edges at once cannot be set: a toggle sense is
 * left alone. The F0, F4 and L1 wake on a rising level only: a rising or toggle
 * sense arms the pin, any other sense clears it.
 *
 * @param	PortNo : Port number
 * @param	PinNo  : Pin number
 * @param	Sense  : IOPINSENSE value
 */
static inline void Stm32WakePinSense(int PortNo, int PinNo, int Sense)
{
#if defined(STM32_WAKE_V1)
	// Rising level only: a rising or toggle sense arms, any other clears
	(void)Stm32WakePinSet(PortNo, PinNo,
						  (Sense == IOPINSENSE_HIGH_TRANSITION || Sense == IOPINSENSE_TOGGLE) ?
						  IOPINSENSE_HIGH_TRANSITION : IOPINSENSE_DISABLE);
#else
	if (Sense != IOPINSENSE_TOGGLE)
	{
		(void)Stm32WakePinSet(PortNo, PinNo, Sense);
	}
#endif
}

#endif // STM32 wake up pins

#endif // __STM32_WAKEPIN_H__
