/**-------------------------------------------------------------------------
@file clock_test.cpp
@brief SAM4E clock transitions with modeled ready flags.
@license MIT License
Copyright (c) 2026 I-SYST inc. All rights reserved.
----------------------------------------------------------------------------*/
#include <cassert>
#include <cstdint>
#include <cstdio>

#define _SAM4E_
#define __I volatile
#define __O volatile
#define __IO volatile
#define __WEAK
#include "component/pmc.h"
#include "component/efc.h"
#include "component/supc.h"
#include "component/wdt.h"

#include "idelay.h"

// Supplied by ARM startup in firmware builds.
uint32_t SystemMicroSecLoopCnt = 65536UL;	// 1 loop per us, 16 fraction bits

static uint32_t s_Status;
static uint32_t s_Fail;
static uint32_t s_Mck;
static unsigned s_Writes;
static unsigned s_MckWrites;
static unsigned s_FailMck;

struct MckRegister {
	operator uint32_t() const { return s_Mck; }
	void operator=(uint32_t Value)
	{
		uint32_t change = s_Mck ^ Value;

		assert(!((change & PMC_MCKR_CSS_Msk) && (change & PMC_MCKR_PRES_Msk)));
		s_Mck = Value;
		s_MckWrites++;
		s_Status &= ~PMC_SR_MCKRDY;
		if (s_MckWrites != s_FailMck)
		{
			s_Status |= PMC_SR_MCKRDY;
		}
		s_Writes++;
	}
	void operator&=(uint32_t Value) { *this = s_Mck & Value; }
};
struct MorRegister {
	uint32_t Value;
	operator uint32_t() const { return Value; }
	void operator=(uint32_t New)
	{
		assert((s_Mck & PMC_MCKR_CSS_Msk) == PMC_MCKR_CSS_SLOW_CLK);
		assert((New & CKGR_MOR_KEY_Msk) == CKGR_MOR_KEY_PASSWD);
		Value = New & ~CKGR_MOR_KEY_Msk;
		s_Status &= ~(PMC_SR_MOSCRCS | PMC_SR_MOSCXTS | PMC_SR_MOSCSELS);
		if (New & CKGR_MOR_MOSCRCEN)
		{
			s_Status |= PMC_SR_MOSCRCS;
		}
		if (New & CKGR_MOR_MOSCXTEN)
		{
			s_Status |= PMC_SR_MOSCXTS;
		}
		if (New & CKGR_MOR_MOSCSEL)
		{
			s_Status |= PMC_SR_MOSCSELS;
		}
		s_Status &= ~s_Fail;
		s_Writes++;
	}
};
struct PllRegister {
	uint32_t Value;
	operator uint32_t() const { return Value; }
	void operator=(uint32_t New)
	{
		assert((s_Mck & PMC_MCKR_CSS_Msk) != PMC_MCKR_CSS_PLLA_CLK);
		Value = New;
		s_Status &= ~PMC_SR_LOCKA;
		if ((New & CKGR_PLLAR_MULA_Msk) && !(s_Fail & PMC_SR_LOCKA))
		{
			s_Status |= PMC_SR_LOCKA;
		}
		s_Writes++;
	}
};
struct StatusRegister {
	operator uint32_t() const { return s_Status; }
};
static struct {
	MorRegister CKGR_MOR;
	PllRegister CKGR_PLLAR;
	MckRegister PMC_MCKR;
	StatusRegister PMC_SR;
	uint32_t PMC_SCSR;
	uint32_t PMC_PCSR0;
	uint32_t PMC_PCSR1;
	uint32_t PMC_WPMR;
	uint32_t PMC_USB;
} s_Pmc;
static Sam4eEfc s_Efc;
static Sam4eSupc s_Supc;
static Sam4eWdt s_Wdt;
#define SAM4E_PMC (&s_Pmc)
#define SAM4E_EFC (&s_Efc)
#define SAM4E_SUPC (&s_Supc)
#define SAM4E_WDT (&s_Wdt)
#undef __I
#undef __WEAK
#include "core_cm4.h"
#include "../../ARM/Microchip/SAM4E/src/system_sam4e.c"
uint32_t SystemResetReason(void) { return 0; }
void SystemOscInit(void) {}

static void Reset(void)
{
	s_Fail = 0;
	s_FailMck = 0;
	s_MckWrites = 0;
	s_Mck = PMC_MCKR_CSS_MAIN_CLK;
	s_Pmc.CKGR_MOR.Value = CKGR_MOR_MOSCRCEN;
	s_Pmc.CKGR_PLLAR.Value = 0;
	s_Pmc.PMC_SCSR = 0;
	s_Pmc.PMC_WPMR = 0;
	s_Status = PMC_SR_MCKRDY | PMC_SR_MOSCRCS;
	s_Writes = 0;
	g_McuOsc.CoreOsc.Type = OSC_TYPE_XTAL;
	g_McuOsc.CoreOsc.Freq = 12000000;
	g_McuOsc.bUSBClk = false;
	s_Supc.SUPC_SR = 0;
	s_Efc.EEFC_FMR = EEFC_FMR_FRDY;
}

static uint32_t Fws(void)
{
	return (s_Efc.EEFC_FMR & EEFC_FMR_FWS_Msk) >> EEFC_FMR_FWS_Pos;
}

static uint32_t Pres(void)
{
	return (s_Mck & PMC_MCKR_PRES_Msk) >> PMC_MCKR_PRES_Pos;
}

// Start the clock from g_McuOsc, as the startup code does
static void Start(uint32_t CoreFreq)
{
	Reset();
	g_McuOsc.CoreFreq = CoreFreq;
	SystemInit();
}

int main(void)
{
	uint32_t failures[] = {PMC_SR_MOSCRCS, PMC_SR_MOSCXTS, PMC_SR_MOSCSELS, PMC_SR_LOCKA};
	uint32_t requests[] = {0, 6000000, 6000001, 10000000, 10000001, UINT32_MAX};
	uint32_t expected[] = {4000000, 4000000, 8000000, 8000000, 12000000, 12000000};
	// CoreFreq, CPU frequency, PLLA output, prescaler shift on a 12 MHz crystal
	static const uint32_t table[][4] = {
		{ UINT32_MAX,120000000, 120000000, 0 },
		{ 119999999, 120000000, 120000000, 0 },
		{ 0,         120000000, 120000000, 0 },
		{ 120000000, 120000000, 120000000, 0 },
		{ 200000000, 120000000, 120000000, 0 },
		{ 100000000, 100000000, 100000000, 0 },
		{ 60000000,   60000000, 120000000, 1 },
		{ 50000000,   50000000, 100000000, 1 },
		{ 1,           1250000,  80000000, 6 },
		{ 1250000,     1250000,  80000000, 6 },
	};
	unsigned i;

	// The reset state of the sources and the default g_McuOsc: the fastest
	Start(0);
	assert(SystemCoreClock == 120000000);
	assert(s_Mck == (PMC_MCKR_CSS_PLLA_CLK | PMC_MCKR_PRES_CLK_1));
	assert(s_Pmc.CKGR_PLLAR.Value == (CKGR_PLLAR_ONE | CKGR_PLLAR_PLLACOUNT(0x3f) |
			CKGR_PLLAR_DIVA(1) | CKGR_PLLAR_MULA(9)));
	assert(Fws() == 5);
	assert(s_Efc.EEFC_FMR & EEFC_FMR_FRDY);
	assert(s_Wdt.WDT_MR == WDT_MR_WDDIS);

	// CoreFreq
	for (i = 0; i < sizeof(table) / sizeof(table[0]); i++)
	{
		Start(table[i][0]);
		assert(SystemCoreClock == table[i][1]);
		assert(s_MainHz == table[i][2]);
		assert(Pres() == table[i][3]);
		assert(Fws() == Sam4eFlashWait(table[i][1]));
		assert(SystemCoreClockGet() == table[i][1]);
	}
	// Flash wait states follow the CPU frequency
	assert(Sam4eFlashWait(0) == 0);
	assert(Sam4eFlashWait(16000000) == 0);
	assert(Sam4eFlashWait(16000001) == 1);
	assert(Sam4eFlashWait(80000000) == 4);
	assert(Sam4eFlashWait(96000001) == 5);
	assert(Sam4eFlashWait(120000000) == 5);

	// The clock is stored when set: the PLLA registers are not read again
	Start(0);
	s_Pmc.CKGR_PLLAR.Value = 0;
	SystemCoreClockUpdate();
	assert(SystemCoreClock == 120000000);

	// Running mode: the prescaler of the performance clock and one more. No
	// reading of what runs on the clock: an HF user, a peripheral clock, the
	// USB or a programmable clock do not refuse it.
	Start(0);
	assert(SystemHighFreqClockEnable());
	s_Pmc.PMC_PCSR0 = 0xffffffffU;
	s_Pmc.PMC_PCSR1 = 0xffffffffU;
	s_Pmc.PMC_SCSR = PMC_SCSR_UDP;
	assert(SystemPowerModeGet() == SYSTEM_POWER_MODE_PERFORMANCE);
	assert(SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER));
	assert(SystemPowerModeGet() == SYSTEM_POWER_MODE_LOW_POWER);
	assert(SystemCoreClock == 60000000U);
	assert(Pres() == 1);
	assert(Fws() == Sam4eFlashWait(60000000));
	assert(SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER));
	assert(SystemPowerModeSet(SYSTEM_POWER_MODE_PERFORMANCE));
	assert(SystemCoreClock == 120000000U);
	assert(Pres() == 0);
	assert(Fws() == 5);
	assert(!SystemPowerModeSet((SYSTEM_POWER_MODE)2));
	SystemHighFreqClockDisable();
	// The performance prescaler is the one of CoreFreq
	Start(60000000);
	assert(SystemCoreClock == 60000000);
	assert(SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER));
	assert(SystemCoreClock == 30000000U);
	assert(Pres() == 2);
	assert(SystemPowerModeSet(SYSTEM_POWER_MODE_PERFORMANCE));
	assert(SystemCoreClock == 60000000U);
	assert(Pres() == 1);
	// No prescaler left below 64
	Start(1);
	assert(Pres() == 6);
	assert(!SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER));
	assert(SystemPowerModeGet() == SYSTEM_POWER_MODE_PERFORMANCE);
	assert(SystemCoreClock == 1250000U);
	// The clock registers are write protected
	Start(0);
	s_Writes = 0;
	s_Pmc.PMC_WPMR = PMC_WPMR_WPEN;
	assert(!SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER));
	assert(!Sam4eClockSelect(OSC_TYPE_XTAL, 12000000, 0));
	assert(s_Writes == 0);
	assert(SystemCoreClock == 120000000U);
	// The hardware refuses the divider: back to the previous one
	Start(0);
	s_FailMck = s_MckWrites + 1;
	assert(!SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER));
	assert(Pres() == 0);
	assert(SystemPowerModeGet() == SYSTEM_POWER_MODE_PERFORMANCE);
	assert(SystemCoreClock == 120000000U);

	// Sources
	for (i = 0; i < sizeof(requests) / sizeof(requests[0]); i++)
	{
		Reset();
		assert(Sam4eClockSelect(OSC_TYPE_RC, requests[i], 0));
		assert(g_McuOsc.CoreOsc.Freq == expected[i]);
		SystemCoreClockUpdate();
		assert(SystemCoreClock == 120000000);
	}
	Reset();
	assert(Sam4eClockSelect(OSC_TYPE_TCXO, 50000000, 0));
	SystemCoreClockUpdate();
	assert(s_Pmc.CKGR_MOR.Value & CKGR_MOR_MOSCXTBY);
	assert(!(s_Pmc.CKGR_MOR.Value & CKGR_MOR_MOSCXTEN));
	assert(SystemCoreClock <= 120000000 && SystemCoreClock > 110000000);
	// A 16 MHz crystal
	Reset();
	assert(Sam4eClockSelect(OSC_TYPE_XTAL, 16000000, 0));
	SystemCoreClockUpdate();
	assert(SystemCoreClock == 120000000);
	assert(s_MainHz == 120000000);

	// USB: the PLLA output is a multiple of 48 MHz
	Reset();
	g_McuOsc.bUSBClk = true;
	assert(Sam4eClockSelect(OSC_TYPE_XTAL, 12000000, 0));
	SystemCoreClockUpdate();
	assert(s_Pmc.PMC_USB == PMC_USB_USBDIV(4));
	assert(SystemCoreClock == 120000000 && s_MainHz == 240000000);
	Reset();
	g_McuOsc.bUSBClk = true;
	assert(Sam4eClockSelect(OSC_TYPE_XTAL, 12000000, 60000000));
	SystemCoreClockUpdate();
	assert(SystemCoreClock == 60000000 && s_MainHz == 240000000 && Pres() == 2);
	Reset();
	g_McuOsc.bUSBClk = true;
	assert(Sam4eClockSelect(OSC_TYPE_XTAL, 12000000, 50000000));
	SystemCoreClockUpdate();
	assert(SystemCoreClock == 48000000 && s_MainHz == 96000000 && Pres() == 1);
	assert(s_Pmc.PMC_USB == PMC_USB_USBDIV(1));

	// Not usable
	Reset();
	assert(!Sam4eClockSelect(OSC_TYPE_XTAL, 20000001, 0));
	assert(!Sam4eClockSelect(OSC_TYPE_TCXO, 50000001, 0));
	assert(!Sam4eClockSelect((OSC_TYPE)3, 12000000, 0));
	assert(s_Writes == 0);
	for (i = 0; i < sizeof(failures) / sizeof(failures[0]); i++)
	{
		Reset();
		s_Fail = failures[i];
		assert(!Sam4eClockSelect(OSC_TYPE_XTAL, 12000000, 0));
		assert(SystemCoreClock == 32000);
		assert(SystemPowerModeGet() == SYSTEM_POWER_MODE_PERFORMANCE);
	}
	for (i = 1; i <= 3; i++)
	{
		Reset();
		s_FailMck = i;
		assert(!Sam4eClockSelect(OSC_TYPE_XTAL, 12000000, 0));
		assert(s_MckWrites == i);
		assert(SystemCoreClock <= 32000);
	}
	// The slow clock of the crystal
	Reset();
	s_Fail = PMC_SR_MOSCXTS;
	s_Supc.SUPC_SR = SUPC_SR_OSCSEL;
	assert(!Sam4eClockSelect(OSC_TYPE_XTAL, 12000000, 0));
	assert(SystemCoreClock == 32768);
	assert(SystemPeriphClockGet(-1) == 0);
	assert(SystemPeriphClockGet(1) == 0);
	std::puts("SAM4E CoreFreq selection, running mode, flash wait states, transition ordering, PLL limits and timeout tests PASS");
}
