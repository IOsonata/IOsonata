/**-------------------------------------------------------------------------
@file	timer_lptim_stm32.cpp

@brief	STM32 LPTIM timer implementation

		Timer DevNo 0 is LPTIM1, DevNo 1 LPTIM2, on the parts that have them:
		L4 (LPTIM1 and LPTIM2), G4 and H753 (LPTIM1), WBA (LPTIM1 and LPTIM2). See
		timer_stm32.h.

		Each LPTIM has a 16 bits counter, counted up to 0xFFFF and extended
		to 64 bits in software: a read lower than the previous one means the
		counter wrapped. ARRM is set when the counter reaches 0xFFFF, a tick
		before it wraps, its interrupt makes sure the counter is read once in
		each period. Compare triggers: one on L4 and G4 (CMP), two on WBA
		(CCR1, CCR2). A continuous trigger is scheduled one period after its
		previous compare value, it does not drift with the interrupt
		latency. The interrupt calls the trigger handlers while its new
		compare value is being taken, then waits for it. A compare value the
		counter reaches before it is taken is serviced by the interrupt
		right away, not a counter period later. A trigger period is the
		closest of 3 to 65535 counts.

		Two kinds of LPTIM, told apart by the device header:
		- L4 and G4, LPTIM_IER: CFGR and IER written with the timer
		  disabled, ARR and CMP written with the timer enabled, each
		  confirmed by ARROK or CMPOK.
		- WBA, LPTIM_DIER: CFGR written with the timer disabled, DIER, ARR,
		  CCR1 and CCR2 written with the timer enabled, each confirmed by
		  DIEROK, ARROK, CMP1OK or CMP2OK, as the ST HAL does.
		The waits are bounded, a write not confirmed makes TimerInit, Enable
		or EnableTrigger fail. The interrupts are enabled once when the timer
		starts, a disabled trigger only stops its callback. Changing the
		frequency restarts the counter. External trigger is not supported.
		TimerInit refuses an LPTIM whose vector an application handler
		replaced, or that counts without this driver.

		Clock sources:
		- LSI 32 kHz (TIMER_CLKSRC_LFRC), 250 Hz when the LSI prescaler is
		  set (WBA LSI1PREDIV, L4P5 and L4Q5 LSIPREDIV)
		- LSE 32768 Hz (TIMER_CLKSRC_LFXTAL), crystal or, with
		  g_McuOsc.LowPwrOsc OSC_TYPE_TCXO, external clock (bypass)
		- HSI16 16 MHz on L4, G4 and WBA (TIMER_CLKSRC_HFRC, TIMER_CLKSRC_HFXTAL)
		TIMER_CLKSRC_DEFAULT selects LSI or LSE from g_McuOsc.LowPwrOsc.

@author	Hoang Nguyen Hoan
@date	July 21, 2019

@license

MIT License

Copyright (c) 2019, I-SYST inc., all rights reserved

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
#include <stdbool.h>

#include "stm32.h"

#include "coredev/timer.h"
#include "coredev/interrupt.h"
#include "coredev/system_core_clock.h"
#include "timer_stm32.h"

#if ST_LPTIM_CNT > 0

// LPTIMxSEL values
#if defined(STM32H753xx)
#define ST_LPTIM_CLKSEL_LSI			4U
#define ST_LPTIM_CLKSEL_LSE			3U
#define ST_LPTIM_CLKSEL_MSK			7U
#else
#define ST_LPTIM_CLKSEL_LSI			1U
#define ST_LPTIM_CLKSEL_HSI			2U
#define ST_LPTIM_CLKSEL_LSE			3U
#define ST_LPTIM_CLKSEL_MSK			3U
#endif

#define ST_LSI_FREQ					32000U
#define ST_LSE_FREQ					32768U
#define ST_HSI_FREQ					16000000U

// Polls of LSIRDY, HSIRDY and of the LPTIM write done flags. A write is
// done after a few kernel clock cycles, 12 ms at the slowest, 250 Hz LSI.
// SystemCoreClock / 64: at least 60 ms with 4 or more cycles a poll.
#define ST_LPTIM_READY_POLLS		((int)(SystemCoreClock >> 6))
// Polls of LSERDY: SystemCoreClock / 2, at least 2 s with 4 or more cycles a
// poll. The LSE crystal can take up to 2 s to start.
#define ST_LSE_READY_POLLS			((int)(SystemCoreClock >> 1))

#ifdef LPTIM_DIER_ARRMIE
// WBA: interrupt enables in DIER, two compare channels
#define ST_LPTIM_TRIG_MAXCNT		2
#define ST_LPTIM_IE					(LPTIM_DIER_ARRMIE | LPTIM_DIER_CC1IE | LPTIM_DIER_CC2IE)
#define ST_LPTIM_CMPIF				(LPTIM_ISR_CC1IF | LPTIM_ISR_CC2IF)

// Compare write done flag and compare match flag of each trigger
static const uint32_t s_StLptCmpOk[ST_LPTIM_TRIG_MAXCNT] = { LPTIM_ISR_CMP1OK, LPTIM_ISR_CMP2OK };
static const uint32_t s_StLptCmpIf[ST_LPTIM_TRIG_MAXCNT] = { LPTIM_ISR_CC1IF, LPTIM_ISR_CC2IF };

#else
// L4, G4, H753: interrupt enables in IER, one compare
#define ST_LPTIM_TRIG_MAXCNT		1
#if defined(STM32H753xx)
// ES0392: enable the write-completion flags that the driver acknowledges.
#define ST_LPTIM_IE					(LPTIM_IER_ARRMIE | LPTIM_IER_CMPMIE | LPTIM_IER_ARROKIE | LPTIM_IER_CMPOKIE)
#else
#define ST_LPTIM_IE					(LPTIM_IER_ARRMIE | LPTIM_IER_CMPMIE)
#endif
#define ST_LPTIM_CMPIF				LPTIM_ISR_CMPM

static const uint32_t s_StLptCmpOk[ST_LPTIM_TRIG_MAXCNT] = { LPTIM_ISR_CMPOK };
static const uint32_t s_StLptCmpIf[ST_LPTIM_TRIG_MAXCNT] = { LPTIM_ISR_CMPM };

#endif

// Backup domain control register holding the LSE bits, BDCR1 on WBA
#ifdef RCC_BDCR1_LSEON
#define ST_RCC_BDCR					BDCR1
#define ST_RCC_BDCR_LSEON			RCC_BDCR1_LSEON
#define ST_RCC_BDCR_LSERDY			RCC_BDCR1_LSERDY
#define ST_RCC_BDCR_LSEBYP			RCC_BDCR1_LSEBYP
#else
#define ST_RCC_BDCR					BDCR
#define ST_RCC_BDCR_LSEON			RCC_BDCR_LSEON
#define ST_RCC_BDCR_LSERDY			RCC_BDCR_LSERDY
#define ST_RCC_BDCR_LSEBYP			RCC_BDCR_LSEBYP
#endif

#pragma pack(push, 4)

typedef struct {
	LPTIM_TypeDef *pReg;
	IRQn_Type IrqNo;
	volatile uint32_t *pEnReg;		//!< RCC clock enable register
	volatile uint32_t *pRstReg;		//!< RCC reset register
	uint32_t Mask;					//!< Enable bit, also the reset bit
	volatile uint32_t *pSelReg;		//!< RCC kernel clock selection register
	uint32_t SelPos;				//!< LPTIMxSEL position
} StLptInfo_t;

typedef struct {
	TimerDev_t *pTimer;
	uint32_t BaseFreq;				//!< LPTIM kernel clock in Hz
	uint32_t Cfgr;					//!< CFGR value, prescaler
	uint32_t CC[ST_LPTIM_TRIG_MAXCNT];		//!< Compare periods in counts
	uint32_t Next[ST_LPTIM_TRIG_MAXCNT];	//!< Compare values written
	volatile bool bTrigEn[ST_LPTIM_TRIG_MAXCNT];	//!< Trigger callback enabled
	volatile bool bTrigWrite;			//!< Compare programming in progress
	volatile bool bDue[ST_LPTIM_TRIG_MAXCNT];	//!< Compare passed before it was taken
	volatile uint8_t WaitMask;			//!< Compare writes of the interrupt not yet taken
	TimerTrig_t Trigger[ST_LPTIM_TRIG_MAXCNT];
	bool bClk;						//!< Holds the request of its kernel clock oscillator
	bool bHsiOwn;					//!< The HSI16 was started by this timer
	bool bSysLf;					//!< The kernel clock is the oscillator of SystemLowFreqClockEnable
} StLptDev_t;

#pragma pack(pop)

static const StLptInfo_t s_StLptInfo[ST_LPTIM_CNT] = {
#ifdef ST_LPTIM1
	{
		.pReg = LPTIM1,
		.IrqNo = LPTIM1_IRQn,
#if defined(STM32H753xx)
		.pEnReg = &RCC->APB1LENR,
		.pRstReg = &RCC->APB1LRSTR,
		.Mask = RCC_APB1LENR_LPTIM1EN,
		.pSelReg = &RCC->D2CCIP2R,
		.SelPos = RCC_D2CCIP2R_LPTIM1SEL_Pos,
#elif defined(RCC_APB7ENR_LPTIM1EN)
		// WBA, on APB7
		.pEnReg = &RCC->APB7ENR,
		.pRstReg = &RCC->APB7RSTR,
		.Mask = RCC_APB7ENR_LPTIM1EN,
		.pSelReg = &RCC->CCIPR3,
		.SelPos = RCC_CCIPR3_LPTIM1SEL_Pos,
#else
		.pEnReg = &RCC->APB1ENR1,
		.pRstReg = &RCC->APB1RSTR1,
		.Mask = RCC_APB1ENR1_LPTIM1EN,
		.pSelReg = &RCC->CCIPR,
		.SelPos = RCC_CCIPR_LPTIM1SEL_Pos,
#endif
	},
#endif
#ifdef ST_LPTIM2
	{
		.pReg = LPTIM2,
		.IrqNo = LPTIM2_IRQn,
		.pEnReg = &RCC->APB1ENR2,
		.pRstReg = &RCC->APB1RSTR2,
		.Mask = RCC_APB1ENR2_LPTIM2EN,
#ifdef RCC_CCIPR1_LPTIM2SEL_Pos
		.pSelReg = &RCC->CCIPR1,
		.SelPos = RCC_CCIPR1_LPTIM2SEL_Pos,
#else
		.pSelReg = &RCC->CCIPR,
		.SelPos = RCC_CCIPR_LPTIM2SEL_Pos,
#endif
	},
#endif
};

static StLptDev_t s_StLptDev[ST_LPTIM_CNT];

// Setup time of a delay on each timer in nsec. TimerInit sets it in
// TimerDev_t nsSetup, TimerTest prints the value of each timer. 0 until
// measured.
#if defined(STM32G474xx)
// NUCLEO-G474RE at 170 MHz, LPTIM1 on the 32768 Hz LSE.
static const int32_t s_StLptSetup[ST_LPTIM_CNT] = { 882647 };
#elif defined(STM32H753xx)
// NUCLEO-H753ZI at 400 MHz, LPTIM1 one-second delay with the LF clock running.
static const int32_t s_StLptSetup[ST_LPTIM_CNT] = { 4572350 };
#elif defined(STM32L432xx)
// NUCLEO-L432KC at 80 MHz, LPTIM1 and LPTIM2 at 32768 Hz.
static const int32_t s_StLptSetup[ST_LPTIM_CNT] = { 570450, 564075 };
#elif defined(STM32L475xx) || defined(STM32L476xx)
// B-L475E-IOT01A2 at 80 MHz, LPTIM1 and LPTIM2 at 32768 Hz.
static const int32_t s_StLptSetup[ST_LPTIM_CNT] = { 571900, 576750 };
#elif defined(STM32WBA65xx)
// STM32WBA65I-DK1 at 100 MHz, LPTIM1 and LPTIM2 on the 32768 Hz LSE.
static const int32_t s_StLptSetup[ST_LPTIM_CNT] = { 701540, 674490 };
#else
static const int32_t s_StLptSetup[ST_LPTIM_CNT] = { 0, };
#endif

#ifdef LPTIM_DIER_ARRMIE
static inline volatile uint32_t *StLptCmpReg(LPTIM_TypeDef *pReg, int TrigNo)
{
	return TrigNo == 0 ? &pReg->CCR1 : &pReg->CCR2;
}
#else
static inline volatile uint32_t *StLptCmpReg(LPTIM_TypeDef *pReg, int TrigNo)
{
	(void)TrigNo;

	return &pReg->CMP;
}
#endif

// DevNo of a TimerDev_t bound to this driver, -1 if it is not
static int StLptDevNo(TimerDev_t * const pTimer)
{
	if (pTimer == nullptr || pTimer->DevNo < 0 || pTimer->DevNo >= ST_LPTIM_CNT ||
		s_StLptDev[pTimer->DevNo].pTimer != pTimer)
	{
		return -1;
	}

	return pTimer->DevNo;
}

static bool StLptWaitFlag(volatile uint32_t *pReg, uint32_t Mask, int Polls)
{
	while (Polls-- > 0)
	{
		if (*pReg & Mask)
		{
			return true;
		}
	}

	return false;
}

// Register write confirmed by OkFlag: IER/DIER, ARR, CMP or CCRx. The flag
// is cleared first, set again once the value is taken. A second write before
// that gives unpredictable results.
static bool StLptWrite(LPTIM_TypeDef *pReg, volatile uint32_t *pDst, uint32_t Val, uint32_t OkFlag)
{
	pReg->ICR = OkFlag;
	*pDst = Val;

	return StLptWaitFlag(&pReg->ISR, OkFlag, ST_LPTIM_READY_POLLS);
}

static uint32_t StLptCount(LPTIM_TypeDef *pReg)
{
	// The counter runs from another clock, read until two reads agree
	uint32_t cnt = pReg->CNT;

	while (cnt != pReg->CNT)
	{
		cnt = pReg->CNT;
	}

	return cnt;
}

// True if the counter has reached the compare value Next of trigger TrigNo.
// It was written at most one period CC before it, and taken some counter
// clock cycles after the write: a match before that is lost.
static bool StLptPassed(LPTIM_TypeDef *pReg, const StLptDev_t *pDev, int TrigNo)
{
	uint32_t from = pDev->Next[TrigNo] - pDev->CC[TrigNo];

	return ((StLptCount(pReg) - from) & 0xFFFF) >= pDev->CC[TrigNo];
}

// Completes the compare writes the interrupt handler left: waits for their OK
// flag, then a compare the counter passed before it was taken is serviced by
// the interrupt. Called before another write to the timer.
static void StLptFinish(int DevNo)
{
	StLptDev_t *dev = &s_StLptDev[DevNo];
	LPTIM_TypeDef *reg = s_StLptInfo[DevNo].pReg;

	for (int i = 0; dev->WaitMask != 0 && i < ST_LPTIM_TRIG_MAXCNT; i++)
	{
		if (dev->WaitMask & (1U << i))
		{
			StLptWaitFlag(&reg->ISR, s_StLptCmpOk[i], ST_LPTIM_READY_POLLS);

			uint32_t state = DisableInterrupt();

			// Not completed by an interrupt meanwhile
			if (dev->WaitMask & (1U << i))
			{
				dev->WaitMask &= ~(1U << i);
				if (dev->bTrigEn[i] && StLptPassed(reg, dev, i))
				{
					dev->bDue[i] = true;
					NVIC_SetPendingIRQ(s_StLptInfo[DevNo].IrqNo);
				}
			}
			EnableInterrupt(state);
		}
	}
}

// Extended count of a counter read. Interrupts disabled.
static uint64_t StLptTick(TimerDev_t * const pTimer, uint32_t Cnt)
{
	if (Cnt < pTimer->LastCount)
	{
		pTimer->Rollover += 0x10000ULL;
	}
	pTimer->LastCount = Cnt;

	return pTimer->Rollover + Cnt;
}

#if defined(IOSONATA_STM32_L4) || defined(STM32H753xx)
// Direct EXTI lines for the LPTIM wake interrupt.
static void StLptWake(int DevNo, bool Enable)
{
	uint32_t state;
#if defined(STM32H753xx)
	uint32_t mask = EXTI_IMR2_IM47;

	(void)DevNo;
#else
	uint32_t mask = EXTI_IMR2_IM32 << DevNo;
#endif

	state = DisableInterrupt();
	if (Enable)
	{
#if defined(STM32H753xx)
		RCC->APB1LLPENR |= RCC_APB1LLPENR_LPTIM1LPEN;
		(void)RCC->APB1LLPENR;
#endif
		EXTI->IMR2 |= mask;
	}
	else
	{
		EXTI->IMR2 &= ~mask;
	}
	EnableInterrupt(state);
}
#endif

// On H753 clearing ENABLE can leave the wake interrupt asserted (ES0392).
static void StLptHwDisable(const StLptInfo_t *pInfo)
{
#if defined(STM32H753xx)
	*pInfo->pRstReg |= pInfo->Mask;
	(void)*pInfo->pRstReg;
	*pInfo->pRstReg &= ~pInfo->Mask;
	(void)*pInfo->pRstReg;
#else
	pInfo->pReg->CR = 0;
#endif
}

// Disabled, prescaler and interrupt enables written, enabled with ARR 0xFFFF
// and the compare values, then counting continuously from 0. Returns false
// if a write is not taken.
static bool StLptRestart(int DevNo)
{
	const StLptInfo_t *info = &s_StLptInfo[DevNo];
	StLptDev_t *dev = &s_StLptDev[DevNo];
	LPTIM_TypeDef *reg = info->pReg;
	bool res;

	StLptFinish(DevNo);
	StLptHwDisable(info);
	reg->CFGR = dev->Cfgr;
	dev->pTimer->Rollover = 0;
	dev->pTimer->LastCount = 0;

#ifdef LPTIM_DIER_ARRMIE
	// DIER is written right after ENABLE, as the ST HAL does. The LPTIM is
	// enabled two counter clock cycles after ENABLE is set: a write not taken
	// in that time is made again once DIEROK does not come.
	reg->CR = LPTIM_CR_ENABLE;
	res = StLptWrite(reg, &reg->DIER, ST_LPTIM_IE, LPTIM_ISR_DIEROK) ||
		  StLptWrite(reg, &reg->DIER, ST_LPTIM_IE, LPTIM_ISR_DIEROK);
	res = res && StLptWrite(reg, &reg->ARR, 0xFFFF, LPTIM_ISR_ARROK);
#else
	// IER with the timer disabled. ARR is the first write after ENABLE, made
	// again if ARROK does not come.
	reg->IER = ST_LPTIM_IE;
	reg->CR = LPTIM_CR_ENABLE;
	res = StLptWrite(reg, &reg->ARR, 0xFFFF, LPTIM_ISR_ARROK) ||
		  StLptWrite(reg, &reg->ARR, 0xFFFF, LPTIM_ISR_ARROK);
#endif
	for (int i = 0; res && i < ST_LPTIM_TRIG_MAXCNT; i++)
	{
		// The counter starts from 0
		dev->Next[i] = dev->bTrigEn[i] ? dev->CC[i] : 0;
		dev->bDue[i] = false;
		res = StLptWrite(reg, StLptCmpReg(reg, i), dev->Next[i], s_StLptCmpOk[i]);
	}
#if defined(IOSONATA_STM32_L4) || defined(STM32H753xx)
	StLptWake(DevNo, res && dev->bSysLf);
#endif
	if (res == false)
	{
		StLptHwDisable(info);

		return false;
	}
#if defined(STM32H753xx)
	reg->ICR = reg->ISR & ST_LPTIM_IE;
#else
	reg->ICR = reg->ISR;
#endif
	reg->CR = LPTIM_CR_ENABLE | LPTIM_CR_CNTSTRT;

	return true;
}

#if ST_LPTIM_LF_REQUEST
// The kernel clock oscillator stays on while the timer counts. The low
// frequency one is the oscillator of the system, through its request. The
// HSI16 is started here, and stopped when this timer started it: it is not
// stopped by the hardware while it is a system clock.
static bool StLptClockHold(int DevNo)
{
	StLptDev_t *dev = &s_StLptDev[DevNo];

	if (dev->bClk)
	{
		return true;
	}
	if (dev->bSysLf)
	{
		if (SystemLowFreqClockEnable() == false)
		{
			return false;
		}
	}
	else
	{
		if ((RCC->CR & RCC_CR_HSION) == 0)
		{
			RCC->CR |= RCC_CR_HSION;
			dev->bHsiOwn = true;
		}
		if (StLptWaitFlag(&RCC->CR, RCC_CR_HSIRDY, ST_LPTIM_READY_POLLS) == false)
		{
			if (dev->bHsiOwn)
			{
				RCC->CR &= ~RCC_CR_HSION;
				dev->bHsiOwn = false;
			}

			return false;
		}
	}
	dev->bClk = true;

	return true;
}

static void StLptClockRelease(int DevNo)
{
	StLptDev_t *dev = &s_StLptDev[DevNo];

	if (dev->bClk == false)
	{
		return;
	}
	dev->bClk = false;
	if (dev->bSysLf)
	{
		SystemLowFreqClockDisable();
	}
	else if (dev->bHsiOwn)
	{
		dev->bHsiOwn = false;
		RCC->CR &= ~RCC_CR_HSION;
	}
}
#else
static bool StLptClockHold(int DevNo)
{
	(void)DevNo;

	return true;
}

static void StLptClockRelease(int DevNo)
{
	(void)DevNo;
}
#endif

static bool StLptEnable(TimerDev_t * const pTimer)
{
	int devno = StLptDevNo(pTimer);

	if (devno < 0)
	{
		return false;
	}

	const StLptInfo_t *info = &s_StLptInfo[devno];

	if (StLptClockHold(devno) == false)
	{
		return false;
	}
	*info->pEnReg |= info->Mask;
	(void)*info->pEnReg;

	if ((info->pReg->CR & LPTIM_CR_ENABLE) == 0)
	{
		if (StLptRestart(devno) == false)
		{
			StLptClockRelease(devno);

			return false;
		}
	}

	NVIC_EnableIRQ(info->IrqNo);

	return true;
}

static void StLptStop(int DevNo)
{
	const StLptInfo_t *info = &s_StLptInfo[DevNo];

	StLptFinish(DevNo);
	NVIC_DisableIRQ(info->IrqNo);
#if defined(IOSONATA_STM32_L4) || defined(STM32H753xx)
	StLptWake(DevNo, false);
#endif
	StLptHwDisable(info);
	*info->pEnReg &= ~info->Mask;
	NVIC_ClearPendingIRQ(info->IrqNo);
	StLptClockRelease(DevNo);
}

static void StLptDisable(TimerDev_t * const pTimer)
{
	int devno = StLptDevNo(pTimer);

	if (devno >= 0)
	{
		StLptStop(devno);
	}
}

static void StLptReset(TimerDev_t * const pTimer)
{
	int devno = StLptDevNo(pTimer);

	if (devno < 0)
	{
		return;
	}

	const StLptInfo_t *info = &s_StLptInfo[devno];

	NVIC_DisableIRQ(info->IrqNo);
	StLptRestart(devno);
	NVIC_ClearPendingIRQ(info->IrqNo);
	NVIC_EnableIRQ(info->IrqNo);
}

// Prescaler of the closest frequency, BaseFreq divided by 1 to 128. Returns
// the PRESC field.
static uint32_t StLptPresc(uint32_t BaseFreq, uint32_t Freq)
{
	uint32_t presc = 0;
	uint32_t rate = BaseFreq;
	uint32_t next;

	while (Freq > 0 && presc < 7)
	{
		next = rate >> 1;
		// Keep the higher rate at the midpoint between adjacent rates.
		if (Freq >= next + ((rate - next + 1U) >> 1))
		{
			break;
		}
		rate = next;
		presc++;
	}

	return presc;
}

/**
 * @brief	Set timer main frequency.
 *
 * Timer is reset and restarted with the new frequency. Triggers are disabled.
 *
 * @param 	Freq : Frequency in Hz, 0 for the highest
 *
 * @return  Real frequency, 0 if the running timer did not restart
 */
static uint32_t StLptSetFrequency(TimerDev_t * const pTimer, uint32_t Freq)
{
	int devno = StLptDevNo(pTimer);

	if (devno < 0)
	{
		return 0;
	}

	StLptDev_t *dev = &s_StLptDev[devno];
	uint32_t presc = StLptPresc(dev->BaseFreq, Freq);

	pTimer->Freq = dev->BaseFreq >> presc;
	pTimer->nsPeriod = (1000000000ULL + ((uint64_t)pTimer->Freq >> 1)) / (uint64_t)pTimer->Freq;

	dev->Cfgr = presc << LPTIM_CFGR_PRESC_Pos;
	for (int i = 0; i < ST_LPTIM_TRIG_MAXCNT; i++)
	{
		dev->bTrigEn[i] = false;
	}

	if (s_StLptInfo[devno].pReg->CR & LPTIM_CR_ENABLE)
	{
		uint32_t state = DisableInterrupt();
		bool res = StLptRestart(devno);

		EnableInterrupt(state);

		if (res == false)
		{
			return 0;
		}
	}

	return pTimer->Freq;
}

static uint64_t StLptGetTickCount(TimerDev_t * const pTimer)
{
	int devno = StLptDevNo(pTimer);

	if (devno < 0)
	{
		return 0;
	}

	uint32_t state = DisableInterrupt();
	uint64_t tick = StLptTick(pTimer, StLptCount(s_StLptInfo[devno].pReg));

	EnableInterrupt(state);

	return tick;
}

static int StLptGetMaxTrigger(TimerDev_t * const pTimer)
{
	return StLptDevNo(pTimer) < 0 ? 0 : ST_LPTIM_TRIG_MAXCNT;
}

static int StLptFindAvailTrigger(TimerDev_t * const pTimer)
{
	int devno = StLptDevNo(pTimer);

	if (devno < 0)
	{
		return -1;
	}

	for (int i = 0; i < ST_LPTIM_TRIG_MAXCNT; i++)
	{
		if (s_StLptDev[devno].bTrigEn[i] == false)
		{
			return i;
		}
	}

	return -1;
}

// Closest trigger period in counts, 3 to 65535
static uint32_t StLptTicks(uint32_t Freq, uint64_t nsPeriod)
{
	uint64_t cc = 0xFFFF;

	if (nsPeriod <= UINT32_MAX)
	{
		cc = (nsPeriod * Freq + 500000000ULL) / 1000000000ULL;
	}
	else
	{
		// Whole seconds and the rest apart, the product would overflow
		// otherwise
		uint64_t sec = nsPeriod / 1000000000ULL;

		if (sec < 0x10000ULL)
		{
			cc = sec * Freq + ((nsPeriod - sec * 1000000000ULL) * Freq + 500000000ULL) / 1000000000ULL;
		}
	}
	if (cc < 3)
	{
		cc = 3;
	}

	return cc > 0xFFFF ? 0xFFFF : (uint32_t)cc;
}

/**
 * @brief	Enable a compare trigger.
 *
 * @param   TrigNo : 0 (CMP or CCR1) or, on WBA, 1 (CCR2)
 * @param   nsPeriod : Trigger period in nsec. The closest period of 3 to
 * 					   65535 counts is used.
 * @param   Type     : Trigger type single shot or continuous
 * @param	Handler	 : Optional trigger callback
 * @param   pContext : Optional pointer passed to the callback
 *
 * @return  real period in nsec, 0 - failed
 */
static uint64_t StLptEnableTrigger(TimerDev_t * const pTimer, int TrigNo, uint64_t nsPeriod,
								   TIMER_TRIG_TYPE Type, TimerTrigEvtHandler_t const Handler,
								   void * const pContext)
{
	int devno = StLptDevNo(pTimer);
	StLptDev_t *dev;
	LPTIM_TypeDef *reg;
	uint32_t cc;
	uint64_t period;
	uint32_t state;
	bool irqEnabled;
	bool res;

	if (devno < 0 || TrigNo < 0 || TrigNo >= ST_LPTIM_TRIG_MAXCNT || nsPeriod == 0)
	{
		return 0;
	}

	dev = &s_StLptDev[devno];
	reg = s_StLptInfo[devno].pReg;

	// The compare register is written with the timer enabled
	if ((reg->CR & LPTIM_CR_ENABLE) == 0)
	{
		return 0;
	}

	cc = StLptTicks(pTimer->Freq, nsPeriod);

	state = DisableInterrupt();
	if (dev->bTrigWrite)
	{
		EnableInterrupt(state);
		return 0;
	}
	dev->bTrigWrite = true;
	irqEnabled = NVIC_GetEnableIRQ(s_StLptInfo[devno].IrqNo) != 0;
	NVIC_DisableIRQ(s_StLptInfo[devno].IrqNo);

	// The timer vector cannot observe these fields until the write finishes.
	// A higher-priority interrupt may cancel by clearing bTrigEn while we wait.
	dev->bTrigEn[TrigNo] = true;
	dev->CC[TrigNo] = cc;
	dev->Trigger[TrigNo].Type = Type;
	dev->Trigger[TrigNo].Handler = Handler;
	dev->Trigger[TrigNo].pContext = pContext;

	dev->Next[TrigNo] = (StLptCount(reg) + cc) & 0xFFFF;

	EnableInterrupt(state);

	// Called from a trigger handler: the compare write of the interrupt
	// handler is completed first
	StLptFinish(devno);

	// Synchronization takes several LPTIM clock cycles. Leave other vectors,
	// including the priority-zero radio interrupt, in their caller's state.
	reg->ICR = s_StLptCmpOk[TrigNo];
	*StLptCmpReg(reg, TrigNo) = dev->Next[TrigNo];

	// Period of the counts, computed while the compare value is taken
	period = ((uint64_t)cc * 1000000000ULL + (pTimer->Freq >> 1)) / pTimer->Freq;
	res = StLptWaitFlag(&reg->ISR, s_StLptCmpOk[TrigNo], ST_LPTIM_READY_POLLS);

	state = DisableInterrupt();

	// A match of the old compare value is not this trigger
#if defined(STM32H753xx)
	// The compare write itself raises CMPOK. Consume it before rearming
	// the vector so a caller entering Stop waits for the compare match.
	reg->ICR = s_StLptCmpIf[TrigNo] | s_StLptCmpOk[TrigNo];
	(void)reg->ISR;
	__DSB();
	NVIC_ClearPendingIRQ(s_StLptInfo[devno].IrqNo);
#else
	reg->ICR = s_StLptCmpIf[TrigNo];
#endif
	res = res && dev->bTrigEn[TrigNo];
	dev->bTrigEn[TrigNo] = res;

	// A short period may pass before the compare value is taken. It is
	// serviced by the interrupt now, not a counter period later.
	dev->bDue[TrigNo] = res && StLptPassed(reg, dev, TrigNo);
	if (dev->bDue[TrigNo])
	{
		NVIC_SetPendingIRQ(s_StLptInfo[devno].IrqNo);
	}
	dev->Trigger[TrigNo].nsPeriod = period;
	dev->bTrigWrite = false;
	if (irqEnabled)
	{
		NVIC_EnableIRQ(s_StLptInfo[devno].IrqNo);
	}

	EnableInterrupt(state);

	return res ? period : 0;
}

static void StLptDisableTrigger(TimerDev_t * const pTimer, int TrigNo)
{
	int devno = StLptDevNo(pTimer);

	if (devno >= 0 && TrigNo >= 0 && TrigNo < ST_LPTIM_TRIG_MAXCNT)
	{
		s_StLptDev[devno].bTrigEn[TrigNo] = false;
	}
}

static void StLptIRQHandler(int DevNo)
{
	StLptDev_t *dev = &s_StLptDev[DevNo];
	TimerDev_t *timer = dev->pTimer;
	LPTIM_TypeDef *reg = s_StLptInfo[DevNo].pReg;
	uint32_t flag = reg->ISR;
	uint32_t evt = 0;

#if defined(STM32H753xx)
	reg->ICR = flag & ST_LPTIM_IE;
#else
	reg->ICR = flag & (LPTIM_ISR_ARRM | ST_LPTIM_CMPIF);
#endif

	if (timer == nullptr)
	{
		return;
	}

	uint32_t state = DisableInterrupt();
	uint32_t count = StLptCount(reg);

	StLptTick(timer, count);
	EnableInterrupt(state);

	if (flag & LPTIM_ISR_ARRM)
	{
		evt |= TIMER_EVT_COUNTER_OVR;
	}

	for (int i = 0; i < ST_LPTIM_TRIG_MAXCNT; i++)
	{
		if (((flag & s_StLptCmpIf[i]) || dev->bDue[i]) && dev->bTrigEn[i])
		{
			dev->bDue[i] = false;
			if (dev->Trigger[i].Type == TIMER_TRIG_TYPE_CONTINUOUS)
			{
				// One period after the last compare value. If the interrupt
				// came too late for it, one period from now.
				uint32_t next = (dev->Next[i] + dev->CC[i]) & 0xFFFF;
				uint32_t ahead = (next - count) & 0xFFFF;

				if (ahead <= 2 || ahead > dev->CC[i])
				{
					next = (count + dev->CC[i]) & 0xFFFF;
				}
				// Written now, taken some counter clock cycles later: the
				// handlers are called meanwhile, StLptFinish waits for it
				state = DisableInterrupt();
				dev->Next[i] = next;
				dev->WaitMask |= 1U << i;
				reg->ICR = s_StLptCmpOk[i];
				*StLptCmpReg(reg, i) = next;
				EnableInterrupt(state);
			}
			else
			{
				dev->bTrigEn[i] = false;
			}

			evt |= TIMER_EVT_TRIGGER(i);
			if (dev->Trigger[i].Handler)
			{
				dev->Trigger[i].Handler(timer, i, dev->Trigger[i].pContext);
			}
		}
	}

	if (timer->EvtHandler && evt)
	{
		timer->EvtHandler(timer, evt);
	}

	StLptFinish(DevNo);
}

// LPTIM vector, from Stm32TimerIRQHandler
void Stm32LptimIRQHandler(int IrqNo)
{
	for (int i = 0; i < ST_LPTIM_CNT; i++)
	{
		if (s_StLptInfo[i].IrqNo == IrqNo)
		{
			StLptIRQHandler(i);
		}
	}
}

#if !ST_LPTIM_LF_REQUEST
// Backup domain write access, for the LSE bits (and LSI1 on WBA)
static void StLptBackupAccess(void)
{
#ifdef PWR_DBPR_DBP
	RCC->AHB4ENR |= RCC_AHB4ENR_PWREN;
	(void)RCC->AHB4ENR;
	PWR->DBPR |= PWR_DBPR_DBP;
#else
	RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
	(void)RCC->APB1ENR1;
	PWR->CR1 |= PWR_CR1_DBP;
#endif
}
#endif

#if ST_LPTIM_LF_REQUEST
// LPTIM kernel clock, LPTIMxSEL value in *pSel and whether it is the low
// frequency oscillator of the system in *pbSysLf. The low frequency
// oscillator is the one of g_McuOsc.LowPwrOsc: the LSI for an RC, the LSE
// otherwise. A source of the other kind is refused. The oscillator is started
// by StLptClockHold. Returns 0 for a source not available.
static uint32_t StLptClock(TIMER_CLKSRC ClkSrc, uint32_t *pSel, bool *pbSysLf)
{
	bool bRc = GetLowFreqOscType() == OSC_TYPE_RC;

	*pbSysLf = true;
	if (ClkSrc == TIMER_CLKSRC_DEFAULT)
	{
		ClkSrc = bRc ? TIMER_CLKSRC_LFRC : TIMER_CLKSRC_LFXTAL;
	}
	switch (ClkSrc)
	{
		case TIMER_CLKSRC_LFRC:
			if (bRc == false)
			{
				return 0;
			}
			*pSel = ST_LPTIM_CLKSEL_LSI;

			return ST_LSI_FREQ;
		case TIMER_CLKSRC_LFXTAL:
			if (bRc)
			{
				return 0;
			}
			*pSel = ST_LPTIM_CLKSEL_LSE;

#if defined(STM32H753xx)
			return GetLowFreqOscFreq();
#else
			return ST_LSE_FREQ;
#endif
		default:
#if defined(STM32H753xx)
			// This port uses the independent LSE or LSI for LPTIM1.
			return 0;
#else
			*pbSysLf = false;
			*pSel = ST_LPTIM_CLKSEL_HSI;

			return ST_HSI_FREQ;
#endif
	}
}
#else
// LPTIM kernel clock, LPTIMxSEL value in *pSel. Returns 0 if the oscillator
// does not start.
static uint32_t StLptClock(TIMER_CLKSRC ClkSrc, uint32_t *pSel, bool *pbSysLf)
{
	*pbSysLf = false;

	if (ClkSrc == TIMER_CLKSRC_DEFAULT)
	{
		ClkSrc = GetLowFreqOscType() == OSC_TYPE_RC ? TIMER_CLKSRC_LFRC : TIMER_CLKSRC_LFXTAL;
	}

	switch (ClkSrc)
	{
		case TIMER_CLKSRC_LFRC:
#ifdef RCC_BDCR1_LSI1ON
			// WBA: LSI1 is in the backup domain
			if ((RCC->BDCR1 & RCC_BDCR1_LSI1RDY) == 0)
			{
				StLptBackupAccess();
				RCC->BDCR1 |= RCC_BDCR1_LSI1ON;
				if (StLptWaitFlag(&RCC->BDCR1, RCC_BDCR1_LSI1RDY, ST_LPTIM_READY_POLLS) == false)
				{
					return 0;
				}
			}
			*pSel = ST_LPTIM_CLKSEL_LSI;
			return RCC->BDCR1 & RCC_BDCR1_LSI1PREDIV ? ST_LSI_FREQ / 128U : ST_LSI_FREQ;
#else
			if ((RCC->CSR & RCC_CSR_LSIRDY) == 0)
			{
				RCC->CSR |= RCC_CSR_LSION;
				if (StLptWaitFlag(&RCC->CSR, RCC_CSR_LSIRDY, ST_LPTIM_READY_POLLS) == false)
				{
					return 0;
				}
			}
			*pSel = ST_LPTIM_CLKSEL_LSI;
#ifdef RCC_CSR_LSIPREDIV
			return RCC->CSR & RCC_CSR_LSIPREDIV ? ST_LSI_FREQ / 128U : ST_LSI_FREQ;
#else
			return ST_LSI_FREQ;
#endif
#endif

		case TIMER_CLKSRC_LFXTAL:
		{
#ifdef RCC_BDCR1_LSESYSEN
			// WBA: LSESYS is the LSE clock of the peripherals other than the
			// RTC
			uint32_t rdy = RCC_BDCR1_LSERDY | RCC_BDCR1_LSESYSRDY;
			uint32_t on = RCC_BDCR1_LSEON | RCC_BDCR1_LSESYSEN;
#else
			uint32_t rdy = RCC_BDCR_LSERDY;
			uint32_t on = RCC_BDCR_LSEON;
#endif
			if ((RCC->ST_RCC_BDCR & rdy) != rdy)
			{
				uint32_t was = RCC->ST_RCC_BDCR & ST_RCC_BDCR_LSEON;

				StLptBackupAccess();
				if (was == 0)
				{
					// LSEBYP only changes with the LSE off
					if (GetLowFreqOscType() == OSC_TYPE_TCXO)
					{
						RCC->ST_RCC_BDCR |= ST_RCC_BDCR_LSEBYP;
					}
					else
					{
						RCC->ST_RCC_BDCR &= ~ST_RCC_BDCR_LSEBYP;
					}
				}
#ifdef RCC_BDCR_LSESYSDIS
				// L4P5, L4Q5: LSE propagated to the peripherals
				RCC->BDCR &= ~RCC_BDCR_LSESYSDIS;
#endif
				RCC->ST_RCC_BDCR |= on;

				bool ok = StLptWaitFlag(&RCC->ST_RCC_BDCR, ST_RCC_BDCR_LSERDY, ST_LSE_READY_POLLS);
#ifdef RCC_BDCR1_LSESYSEN
				ok = ok && StLptWaitFlag(&RCC->BDCR1, RCC_BDCR1_LSESYSRDY, ST_LSE_READY_POLLS);
#endif
				if (ok == false)
				{
					if (was == 0)
					{
						RCC->ST_RCC_BDCR &= ~on;
					}
					return 0;
				}
			}
			*pSel = ST_LPTIM_CLKSEL_LSE;
			return ST_LSE_FREQ;
		}

		default:
			RCC->CR |= RCC_CR_HSION;
			if (StLptWaitFlag(&RCC->CR, RCC_CR_HSIRDY, ST_LPTIM_READY_POLLS) == false)
			{
				return 0;
			}
			*pSel = ST_LPTIM_CLKSEL_HSI;
			return ST_HSI_FREQ;
	}
}
#endif

// Release the timer, Init is required to start it again
static bool StLptPowerOff(TimerDev_t * const pTimer)
{
	int devno = StLptDevNo(pTimer);

	if (devno < 0)
	{
		return false;
	}
	Stm32LptimRelease(devno);
	pTimer->PowerOff = NULL;

	return true;
}

/**
 * @brief   LPTIM initialization, called by TimerInit.
 *
 * @param	pTimer : Timer device data to initialize
 * @param	pCfg   : Timer configuration data, DevNo 0 to ST_LPTIM_CNT - 1
 *
 * @return	true - Success
 */
bool Stm32LptimInit(TimerDev_t * const pTimer, const TimerCfg_t * const pCfg)
{
	if (pTimer == nullptr || pCfg == nullptr || pCfg->DevNo < 0 || pCfg->DevNo >= ST_LPTIM_CNT)
	{
		return false;
	}

	int devno = pCfg->DevNo;
	const StLptInfo_t *info = &s_StLptInfo[devno];
	StLptDev_t *dev = &s_StLptDev[devno];

	// A timer held by another TimerDev_t stays with it until its PowerOff
	if (dev->pTimer != nullptr && dev->pTimer != pTimer)
	{
		return false;
	}

	// Vector replaced by an application handler, or running without this
	// driver: used by other code
	if (Stm32TimerVectorOwned(info->IrqNo) == false ||
		(dev->pTimer == nullptr && (*info->pEnReg & info->Mask) && (info->pReg->CR & LPTIM_CR_ENABLE)))
	{
		return false;
	}

	uint32_t sel = 0;
	bool bSysLf = false;
	uint32_t base = StLptClock(pCfg->ClkSrc, &sel, &bSysLf);

	if (base == 0)
	{
		return false;
	}

	// The same TimerDev_t asking again keeps its request for the new clock
	StLptClockRelease(devno);
	dev->bSysLf = bSysLf;
	if (StLptClockHold(devno) == false)
	{
		return false;
	}

	NVIC_DisableIRQ(info->IrqNo);

	*info->pSelReg = (*info->pSelReg & ~(ST_LPTIM_CLKSEL_MSK << info->SelPos)) | (sel << info->SelPos);
	*info->pEnReg |= info->Mask;
	(void)*info->pEnReg;
	*info->pRstReg |= info->Mask;
	*info->pRstReg &= ~info->Mask;

	pTimer->DevNo = devno;
	pTimer->EvtHandler = pCfg->EvtHandler;
	pTimer->Rollover = 0;
	pTimer->LastCount = 0;
	pTimer->Disable = StLptDisable;
	pTimer->nsSetup = s_StLptSetup[devno];
	pTimer->PowerOff = StLptPowerOff;
	pTimer->Enable = StLptEnable;
	pTimer->Reset = StLptReset;
	pTimer->GetTickCount = StLptGetTickCount;
	pTimer->SetFrequency = StLptSetFrequency;
	pTimer->GetMaxTrigger = StLptGetMaxTrigger;
	pTimer->FindAvailTrigger = StLptFindAvailTrigger;
	pTimer->DisableTrigger = StLptDisableTrigger;
	pTimer->EnableTrigger = StLptEnableTrigger;

	dev->pTimer = pTimer;
	dev->BaseFreq = base;

	// Prescaler, then the timer started. The reset left it disabled.
	StLptSetFrequency(pTimer, pCfg->Freq);
	if (StLptRestart(devno) == false)
	{
		*info->pEnReg &= ~info->Mask;
		dev->pTimer = nullptr;
		StLptClockRelease(devno);

		return false;
	}

	NVIC_ClearPendingIRQ(info->IrqNo);
	NVIC_SetPriority(info->IrqNo, pCfg->IntPrio);
	NVIC_EnableIRQ(info->IrqNo);

	return true;
}

int Stm32LptimFind(TimerDev_t * const pTimer)
{
	for (int i = 0; i < ST_LPTIM_CNT; i++)
	{
		if (pTimer != nullptr && s_StLptDev[i].pTimer == pTimer)
		{
			return i;
		}
	}

	return -1;
}

void Stm32LptimRelease(int DevNo)
{
	if (DevNo < 0 || DevNo >= ST_LPTIM_CNT)
	{
		return;
	}

	StLptStop(DevNo);
	for (int i = 0; i < ST_LPTIM_TRIG_MAXCNT; i++)
	{
		s_StLptDev[DevNo].bTrigEn[i] = false;
	}
	s_StLptDev[DevNo].pTimer = nullptr;
}

#endif
