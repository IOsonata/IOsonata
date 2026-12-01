/**-------------------------------------------------------------------------
@file	system_power_stm32wba.cpp

@brief	Core power functions for STM32WBA6 (TrustZone disabled).

Standby exits through reset. Applications must stop radio and autonomous
peripheral activity before calling SystemPowerOff. This implementation does
not manage Bluetooth stack ownership.

MIT License
Copyright (c) 2026 I-SYST inc.
----------------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>

#include "stm32.h"
#include "coredev/system_core_clock.h"
#include "coredev/iopincfg.h"

#if !defined(STM32WBA65xx)
#error "system_power_stm32wba.cpp is currently supported on STM32WBA65 only"
#endif

// STM32WBA65 I variant: SRAM1 448 KB, SRAM2 64 KB.
// Each bank's Standby retention is selected as a whole by this generic API.
// Applications must reserve test ranges in the linker script.
#define ST_WBA_SRAM1_BASE	0x20000000UL
#define ST_WBA_SRAM1_SIZE	0x70000UL
#define ST_WBA_SRAM2_BASE	0x20070000UL
#define ST_WBA_SRAM2_SIZE	0x10000UL

// On STM32WBA65 (WBA6), Standby retention uses one enable bit per SRAM
// bank. The page-granular R1RSB2..R1RSB567/R2RSB2 fields are not present.
#if !defined(PWR_CR1_R1RSB1) || !defined(PWR_CR1_R2RSB1)
#error "STM32WBA65 SRAM1/SRAM2 Standby retention bits missing"
#endif

#define ST_WBA_SRAM1_RET	PWR_CR1_R1RSB1
#define ST_WBA_SRAM2_RET	PWR_CR1_R2RSB1

// WKUP1 to WKUP8, set by the pin driver
#define ST_WBA_WAKELINE_MSK	0xFFUL

static bool s_bRam1Configured;
static bool s_bRam2Configured;
static bool s_bRam1Retain;
static bool s_bRam2Retain;

static bool s_bReasonRead;
static uint32_t s_ResetReason;

uint32_t SystemResetReason(void)
{
	uint32_t rst;
	uint32_t reason;
	uint32_t wake;
	uint32_t rtcWake;
	bool standby;

	if (s_bReasonRead)
	{
		return s_ResetReason;
	}

	rst = RCC->CSR;
	wake = PWR->WUSR;
	standby = (PWR->SR & PWR_SR_SBF) != 0U;
	reason = 0;

#ifdef RCC_CSR_PORRSTF
	if (rst & RCC_CSR_PORRSTF)
	{
		reason |= SYSTEM_RESET_POWERON;
	}
#endif
#ifdef RCC_CSR_BORRSTF
	if (rst & RCC_CSR_BORRSTF)
	{
		reason |= SYSTEM_RESET_POWERON;
	}
#endif
#ifdef RCC_CSR_IWDGRSTF
	if (rst & RCC_CSR_IWDGRSTF)
	{
		reason |= SYSTEM_RESET_WDT;
	}
#endif
#ifdef RCC_CSR_WWDGRSTF
	if (rst & RCC_CSR_WWDGRSTF)
	{
		reason |= SYSTEM_RESET_WDT;
	}
#endif
#ifdef RCC_CSR_SFTRSTF
	if (rst & RCC_CSR_SFTRSTF)
	{
		reason |= SYSTEM_RESET_SOFT;
	}
#endif

	if (standby)
	{
		// Standby resets core logic; its power-on flags are not the cause.
		reason &= ~SYSTEM_RESET_POWERON;
		// RTC/TAMP can be routed through WKUP6/7/8. They are not GPIO.
		rtcWake = 0U;
		if ((wake & (1UL << 5)) &&
			((PWR->WUCR3 >> 10U) & 3U) == 3U)
		{
			rtcWake |= 1UL << 5;
		}
		if ((wake & (1UL << 6)) &&
			((PWR->WUCR3 >> 12U) & 3U) == 3U)
		{
			rtcWake |= 1UL << 6;
		}
		if (rtcWake)
		{
			reason |= SYSTEM_RESET_WAKE_TIMER;
		}
		if (wake & ~((1UL << 5) | (1UL << 6) | (1UL << 7)))
		{
			reason |= SYSTEM_RESET_WAKE_PIN;
		}
		if ((wake & ((1UL << 5) | (1UL << 6))) != rtcWake)
		{
			reason |= SYSTEM_RESET_WAKE_PIN;
		}
	}

	if (reason == 0U)
	{
#ifdef RCC_CSR_PINRSTF
		reason = (rst & RCC_CSR_PINRSTF) ? SYSTEM_RESET_PIN : SYSTEM_RESET_POWERON;
#else
		reason = SYSTEM_RESET_POWERON;
#endif
	}

	PWR->WUSCR = wake;
	PWR->SR |= PWR_SR_CSSF;
#ifdef RCC_CSR_RMVF
	RCC->CSR |= RCC_CSR_RMVF;
#endif

	s_ResetReason = reason;
	s_bReasonRead = true;

	return reason;
}

// Stop and its clock restore are in the system file, power off, retention
// registers and kept RAM are in this file.
uint32_t SystemPowerCapabilitiesGet(void)
{
	return SYSTEM_POWER_CAP_SLEEP | SYSTEM_POWER_CAP_SYSTEM_OFF | SYSTEM_POWER_CAP_WAKE_PIN |
		   SYSTEM_POWER_CAP_RAM_RETENTION | SYSTEM_POWER_CAP_RET_REG | SYSTEM_POWER_CAP_LOW_POWER;
}

void SystemPowerOff(void)
{
	uint32_t en;
	uint32_t ram;
	uint32_t ramMask;

	// The pin driver armed the wake lines. Old wake flags are cleared while
	// the lines are disabled, then the lines are enabled again.
	en = PWR->WUCR1 & ST_WBA_WAKELINE_MSK;
	PWR->WUCR1 &= ~en;
	PWR->WUSCR = en;
	PWR->WUCR1 |= en;

	ram = (s_bRam1Retain ? ST_WBA_SRAM1_RET : 0U) |
		(s_bRam2Retain ? ST_WBA_SRAM2_RET : 0U);
	ramMask = (s_bRam1Configured ? ST_WBA_SRAM1_RET : 0U) |
		(s_bRam2Configured ? ST_WBA_SRAM2_RET : 0U);
	PWR->CR1 = (PWR->CR1 & ~(PWR_CR1_LPMS | ramMask)) |
		PWR_CR1_LPMS_2 | (ram & ramMask);
	SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;

	if ((PWR->CR1 & PWR_CR1_LPMS) != PWR_CR1_LPMS_2 ||
		(SCB->SCR & SCB_SCR_SLEEPDEEP_Msk) == 0U)
	{
		return;
	}

	__DSB();
	while (1)
	{
		__WFI();
	}
}

static void StWbaBackupAccess(void)
{
	RCC->AHB4ENR |= RCC_AHB4ENR_PWREN;
	(void)RCC->AHB4ENR;
#ifdef RCC_APB7ENR_RTCAPBEN
	RCC->APB7ENR |= RCC_APB7ENR_RTCAPBEN;
	(void)RCC->APB7ENR;
#endif
	PWR->DBPR |= PWR_DBPR_DBP;
	(void)PWR->DBPR;
}

int SystemRetRegCount(void)
{
	return IOSONATA_STM32_NB_BKP;
}

uint32_t SystemRetRegRead(int Idx)
{
	if (Idx < 0 || Idx >= IOSONATA_STM32_NB_BKP)
	{
		return 0;
	}

	StWbaBackupAccess();

#if defined(TAMP_BKP0R)
	return (&TAMP->BKP0R)[Idx];
#else
	return 0;
#endif
}

bool SystemRetRegWrite(int Idx, uint32_t Val)
{
	if (Idx < 0 || Idx >= IOSONATA_STM32_NB_BKP)
	{
		return false;
	}

	StWbaBackupAccess();

#if defined(TAMP_BKP0R)
	(&TAMP->BKP0R)[Idx] = Val;
	return (&TAMP->BKP0R)[Idx] == Val;
#else
	(void)Val;
	return false;
#endif
}

bool SystemRamRetain(uintptr_t Addr, uint32_t Size, bool bRetain)
{
	uintptr_t off;

	if (Size == 0U)
	{
		return false;
	}

	if (Addr >= ST_WBA_SRAM1_BASE)
	{
		off = Addr - ST_WBA_SRAM1_BASE;
		if (off < ST_WBA_SRAM1_SIZE &&
			Size <= ST_WBA_SRAM1_SIZE - off)
		{
			s_bRam1Configured = true;
			s_bRam1Retain = bRetain;
			return true;
		}
	}

	if (Addr >= ST_WBA_SRAM2_BASE)
	{
		off = Addr - ST_WBA_SRAM2_BASE;
		if (off < ST_WBA_SRAM2_SIZE &&
			Size <= ST_WBA_SRAM2_SIZE - off)
		{
			s_bRam2Configured = true;
			s_bRam2Retain = bRetain;
			return true;
		}
	}

	return false;
}
