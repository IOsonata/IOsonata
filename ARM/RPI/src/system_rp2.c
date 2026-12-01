// Clock tree for the 12 MHz crystal on Pico and Pico 2.
#include "rp2.h"
#include "hardware/regs/clocks.h"
#include "hardware/regs/pll.h"
#include "hardware/regs/xosc.h"
#include "hardware/regs/watchdog.h"
#include "coredev/system_core_clock.h"
#include "idelay.h"
#include "coredev/interrupt.h"
#include "rp2_clock_plan.h"
#include "coredev/iopincfg.h"
#ifdef RP2350
#include "hardware/regs/ticks.h"
#include "hardware/regs/powman.h"
// Fastest CPU frequency, the PLL setting of CoreFreq 0
#define RP_SYS_HZ 150000000UL
#else
#include "hardware/regs/vreg_and_chip_reset.h"
#define RP_SYS_HZ 125000000UL
#endif

uint32_t SystemCoreClock;
#ifndef __riscv
uint32_t SystemnsDelayFactor;
extern uint32_t SystemMicroSecLoopCnt;
#else
uint64_t SystemCoreClockPeriodus;
// Delay factors of idelay.h, IOsonataRiscvDelaySet
uint32_t SystemnsCycleFactor;
uint32_t SystemusCycleFactor;
uint32_t SystemmsCycleCnt;
#endif
__attribute__((weak)) McuOsc_t g_McuOsc = {
	{OSC_TYPE_XTAL, 12000000U}, {OSC_TYPE_XTAL, 12000000U}
};
static uint32_t s_Users[2];
static uint32_t s_PeriUsers;

// The PLL output, from the PLL registers
static uint32_t RpPllHz(void)
{
	uint32_t fb = RP_REG(PLL_SYS_BASE, PLL_FBDIV_INT_OFFSET) & 0xfffU;
	uint32_t prim = RP_REG(PLL_SYS_BASE, PLL_PRIM_OFFSET);
	uint32_t d1 = (prim >> PLL_PRIM_POSTDIV1_LSB) & 7U;
	uint32_t d2 = (prim >> PLL_PRIM_POSTDIV2_LSB) & 7U;

	return (d1 != 0U && d2 != 0U) ? (uint32_t)((uint64_t)RP_XOSC_HZ * fb / (d1 * d2)) : 0U;
}

// The divider of the system clock, from its register
static uint32_t RpSysDiv(void)
{
	return RP_REG(CLOCKS_BASE, CLOCKS_CLK_SYS_DIV_OFFSET) >> CLOCKS_CLK_SYS_DIV_INT_LSB;
}

void SystemCoreClockUpdate(void)
{
	uint32_t div = RpSysDiv();
	uint32_t hz = (RP_REG(CLOCKS_BASE, CLOCKS_CLK_SYS_CTRL_OFFSET) & CLOCKS_CLK_SYS_CTRL_SRC_BITS) ?
			RpPllHz() : RP_XOSC_HZ;

	SystemCoreClock = div ? hz / div : 0U;
#if defined(__riscv)
	SystemCoreClockPeriodus = SystemCoreClock / 1000000U;
	IOsonataRiscvDelaySet(SystemCoreClock);
#elif defined(RP2350)
	// Pico 2 Cortex-M33 CoreClockTest measurements in loops per second.
	SystemMicroSecLoopCnt = UsDelayFactor(CalcDelayFactor(SystemCoreClock,
		75000000UL, 12499552UL, 150000000UL, 24997396UL));
	SystemnsDelayFactor = NsDelayFactor(CalcDelayFactor(SystemCoreClock,
		75000000UL, 24976413UL, 150000000UL, 49978796UL));
#else
	// Pico CoreClockTest measurements in loops per second.
	SystemMicroSecLoopCnt = UsDelayFactor(CalcDelayFactor(SystemCoreClock,
		62500000UL, 7811696UL, 125000000UL, 15609176UL));
	SystemnsDelayFactor = NsDelayFactor(CalcDelayFactor(SystemCoreClock,
		62500000UL, 20805569UL, 125000000UL, 41628891UL));
#endif
}

// Startup only: the clock tree is set once from g_McuOsc.
void SystemOscInit(void)
{
	RpPllPlan_t plan;

	// CoreFreq 0 is the fastest. A crystal other than 12 MHz is not supported.
	if (!RpPllPlan(g_McuOsc.CoreFreq, RP_SYS_HZ, &plan))
	{
		plan.Fb = 125U;
#ifdef RP2350
		plan.Div1 = 5U;
#else
		plan.Div1 = 6U;
#endif
		plan.Div2 = 2U;
		plan.Hz = RP_SYS_HZ;
	}
	RP_REG(XOSC_BASE, XOSC_STARTUP_OFFSET) = 47U;
	RP_REG(XOSC_BASE, XOSC_CTRL_OFFSET) = XOSC_CTRL_FREQ_RANGE_VALUE_1_15MHZ |
		(XOSC_CTRL_ENABLE_VALUE_ENABLE << XOSC_CTRL_ENABLE_LSB);
	while (!(RP_REG(XOSC_BASE, XOSC_STATUS_OFFSET) & XOSC_STATUS_STABLE_BITS))
	{
	}
	RP_REG(CLOCKS_BASE, CLOCKS_CLK_REF_CTRL_OFFSET) = CLOCKS_CLK_REF_CTRL_SRC_VALUE_XOSC_CLKSRC;
	while (RP_REG(CLOCKS_BASE, CLOCKS_CLK_REF_SELECTED_OFFSET) != 4U)
	{
	}
	RP_REG(CLOCKS_BASE, CLOCKS_CLK_SYS_CTRL_OFFSET) = 0;
	while (RP_REG(CLOCKS_BASE, CLOCKS_CLK_SYS_SELECTED_OFFSET) != 1U)
	{
	}
	RP_SET(RESETS_BASE, RESETS_RESET_OFFSET) = RESETS_RESET_PLL_SYS_BITS;
	RpReleaseReset(RESETS_RESET_PLL_SYS_BITS);
	RP_REG(PLL_SYS_BASE, PLL_CS_OFFSET) = 1;
	RP_REG(PLL_SYS_BASE, PLL_FBDIV_INT_OFFSET) = plan.Fb;
	RP_CLR(PLL_SYS_BASE, PLL_PWR_OFFSET) = PLL_PWR_VCOPD_BITS | PLL_PWR_PD_BITS;
	while (!(RP_REG(PLL_SYS_BASE, PLL_CS_OFFSET) & PLL_CS_LOCK_BITS))
	{
	}
	RP_REG(PLL_SYS_BASE, PLL_PRIM_OFFSET) = (plan.Div1 << PLL_PRIM_POSTDIV1_LSB) | (plan.Div2 << PLL_PRIM_POSTDIV2_LSB);
	RP_CLR(PLL_SYS_BASE, PLL_PWR_OFFSET) = PLL_PWR_POSTDIVPD_BITS;
	RP_REG(CLOCKS_BASE, CLOCKS_CLK_SYS_DIV_OFFSET) = 1U << CLOCKS_CLK_SYS_DIV_INT_LSB;
	RP_REG(CLOCKS_BASE, CLOCKS_CLK_SYS_CTRL_OFFSET) = CLOCKS_CLK_SYS_CTRL_SRC_BITS;
	while (RP_REG(CLOCKS_BASE, CLOCKS_CLK_SYS_SELECTED_OFFSET) != 2U)
	{
	}
	// Keep UART independent of the CPU divider.
	RP_REG(CLOCKS_BASE, CLOCKS_CLK_PERI_CTRL_OFFSET) = CLOCKS_CLK_PERI_CTRL_ENABLE_BITS |
		(CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS << CLOCKS_CLK_PERI_CTRL_AUXSRC_LSB);
}

extern void (*const __Vectors[])(void);

void SystemInit(void)
{

#ifdef __riscv
	RpCoreInit();
#else
	RP_REG(0xe000ed00UL, 8) = (uintptr_t)__Vectors;
	__DSB();
	__ISB();
#endif
	SystemOscInit();
#ifdef RP2350
	RP_REG(TICKS_BASE, TICKS_TIMER0_CYCLES_OFFSET) = 12U;
	RP_REG(TICKS_BASE, TICKS_TIMER0_CTRL_OFFSET) = TICKS_TIMER0_CTRL_ENABLE_BITS;
#ifdef __riscv
	// TIMER1 supplies the high-frequency alarms at 4 MHz from the 12 MHz reference.
	RP_REG(TICKS_BASE, TICKS_TIMER1_CYCLES_OFFSET) = 3U;
#else
	RP_REG(TICKS_BASE, TICKS_TIMER1_CYCLES_OFFSET) = 12U;
#endif
	RP_REG(TICKS_BASE, TICKS_TIMER1_CTRL_OFFSET) = TICKS_TIMER1_CTRL_ENABLE_BITS;
#else
	RP_REG(WATCHDOG_BASE, WATCHDOG_TICK_OFFSET) = WATCHDOG_TICK_ENABLE_BITS | 12U;
#endif
	RpReleaseReset(RESETS_RESET_IO_BANK0_BITS | RESETS_RESET_PADS_BANK0_BITS);
	SystemCoreClockUpdate();
}

uint32_t SystemCoreClockGet(void) { return SystemCoreClock; }
uint32_t SystemPeriphClockGet(int idx)
{
	uint32_t ctrl = RP_REG(CLOCKS_BASE, CLOCKS_CLK_PERI_CTRL_OFFSET);
	uint32_t hz = RpPllHz();

	if (idx != 0 || !(ctrl & CLOCKS_CLK_PERI_CTRL_ENABLE_BITS)) return 0;
	if ((ctrl & CLOCKS_CLK_PERI_CTRL_AUXSRC_BITS) ==
		(CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_XOSC_CLKSRC << CLOCKS_CLK_PERI_CTRL_AUXSRC_LSB))
	{
		hz = 12000000U;
	}
#ifdef RP2350
	uint32_t div = RP_REG(CLOCKS_BASE, CLOCKS_CLK_PERI_DIV_OFFSET) >> CLOCKS_CLK_PERI_DIV_INT_LSB;
	hz /= div ? div : 4U;
#endif
	return hz;
}

uint32_t SystemPeriphClockSet(int idx, uint32_t hz)
{
	uint32_t source[] = {RpPllHz(), 12000000U};
	uint32_t state = DisableInterrupt();
	uint32_t current = SystemPeriphClockGet(idx);
	uint32_t error = current > hz ? current - hz : hz - current;
	uint32_t selected = 0;
	uint32_t divider = 0;
#ifdef RP2350
	const uint32_t maxDiv = 4;
#else
	const uint32_t maxDiv = 1;
#endif

	// A running UART holds this clock and its configured baud rate.
	if (current && hz && !s_PeriUsers)
	{
		for (unsigned i = 0; i < 2; i++)
		{
			for (unsigned d = 1; d <= maxDiv; d++)
			{
				uint32_t actual = source[i] / d;
				uint32_t diff = actual > hz ? actual - hz : hz - actual;
				if (diff < error)
				{
					error = diff;
					selected = i;
					divider = d;
				}
			}
		}
		if (divider)
		{
			uint32_t mux = selected ? CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_XOSC_CLKSRC :
				CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS;
			uint32_t wait = SystemCoreClock / current + 1U;

			RP_CLR(CLOCKS_BASE, CLOCKS_CLK_PERI_CTRL_OFFSET) = CLOCKS_CLK_PERI_CTRL_ENABLE_BITS;
			// Allow at least three outgoing clk_peri cycles for the gate to close.
			do
			{
				__NOP();
				__NOP();
				__NOP();
			} while (--wait);
#ifdef RP2350
			RP_REG(CLOCKS_BASE, CLOCKS_CLK_PERI_DIV_OFFSET) = (divider % 4U) << CLOCKS_CLK_PERI_DIV_INT_LSB;
#endif
			RP_REG(CLOCKS_BASE, CLOCKS_CLK_PERI_CTRL_OFFSET) = mux << CLOCKS_CLK_PERI_CTRL_AUXSRC_LSB;
			RP_SET(CLOCKS_BASE, CLOCKS_CLK_PERI_CTRL_OFFSET) = CLOCKS_CLK_PERI_CTRL_ENABLE_BITS;
			current = SystemPeriphClockGet(idx);
		}
	}
	EnableInterrupt(state);
	return current;
}

// The system clock runs from the PLL, the PLL from the crystal and the PLL is
// locked: the clock tree SystemOscInit sets up
static bool RpCoreClockRunning(void)
{
	return RP_REG(CLOCKS_BASE, CLOCKS_CLK_REF_SELECTED_OFFSET) == 4U &&
		RP_REG(CLOCKS_BASE, CLOCKS_CLK_SYS_SELECTED_OFFSET) == 2U &&
		(RP_REG(PLL_SYS_BASE, PLL_CS_OFFSET) & PLL_CS_LOCK_BITS) != 0U;
}

/**
 * Select the core clock source. The crystal of 12 MHz is the one source of the
 * part: if the system clock already runs from the PLL it feeds, nothing changes,
 * otherwise the clock tree is set up as SystemInit does. A UART or a timer
 * holding clk_peri refuses it, the PLL stops while the tree is set up again.
 */
bool SystemCoreClockSelect(OSC_TYPE src, uint32_t hz)
{
	uint32_t state;
	bool ok = true;

	if (src != OSC_TYPE_XTAL || hz != RP_XOSC_HZ)
	{
		return false;
	}
	state = DisableInterrupt();
	if (!RpCoreClockRunning())
	{
		if (s_PeriUsers)
		{
			ok = false;
		}
		else
		{
			SystemOscInit();
			SystemCoreClockUpdate();
		}
	}
	if (ok)
	{
		g_McuOsc.CoreOsc.Type = src;
		g_McuOsc.CoreOsc.Freq = hz;
	}
	EnableInterrupt(state);
	return ok;
}

/**
 * Select the low frequency clock source. The part has no separate low frequency
 * oscillator: the timers and the watchdog tick count from the crystal of
 * 12 MHz, which is the one source accepted. It keeps its running state, the
 * counted requests are not changed.
 */
bool SystemLowFreqClockSelect(OSC_TYPE src, uint32_t hz)
{
	if (src != OSC_TYPE_XTAL || hz != RP_XOSC_HZ ||
		(RP_REG(XOSC_BASE, XOSC_STATUS_OFFSET) & XOSC_STATUS_STABLE_BITS) == 0U)
	{
		return false;
	}
	g_McuOsc.LowPwrOsc.Type = src;
	g_McuOsc.LowPwrOsc.Freq = hz;
	return true;
}

// The divider of the running mode. The CPU clock changes, clk_peri keeps its
// source. The caller sets the timing of its devices again, a SysTick driven by
// the CPU clock included.
bool SystemPowerModeSet(SYSTEM_POWER_MODE mode)
{
	if (mode != SYSTEM_POWER_MODE_PERFORMANCE && mode != SYSTEM_POWER_MODE_LOW_POWER)
	{
		return false;
	}
	RP_REG(CLOCKS_BASE, CLOCKS_CLK_SYS_DIV_OFFSET) =
		(mode == SYSTEM_POWER_MODE_LOW_POWER ? 2U : 1U) << CLOCKS_CLK_SYS_DIV_INT_LSB;
	SystemCoreClockUpdate();
	return true;
}
SYSTEM_POWER_MODE SystemPowerModeGet(void)
{
	return RpSysDiv() > 1U ? SYSTEM_POWER_MODE_LOW_POWER : SYSTEM_POWER_MODE_PERFORMANCE;
}
// Both roots also supply the running system. The last user leaves them running.
static bool RpClockRequest(unsigned idx, bool enable)
{
	uint32_t state = DisableInterrupt();
	bool ok = enable ? s_Users[idx] != UINT32_MAX : s_Users[idx] != 0U;
	if (ok)
	{
		s_Users[idx] += enable ? 1U : (uint32_t)-1;
	}
	EnableInterrupt(state);
	return ok;
}
// clk_peri has its own mux below the HF root. Only its consumers hold that mux.
bool RpPeriClockEnable(void)
{
	uint32_t state = DisableInterrupt();
	bool ok = RpClockRequest(0, true);

	if (ok) s_PeriUsers++;
	EnableInterrupt(state);
	return ok;
}

void RpPeriClockDisable(void)
{
	uint32_t state = DisableInterrupt();

	if (s_PeriUsers)
	{
		s_PeriUsers--;
		RpClockRequest(0, false);
	}
	EnableInterrupt(state);
}

bool SystemHighFreqClockEnable(void) { return RpClockRequest(0, true); }
void SystemHighFreqClockDisable(void) { RpClockRequest(0, false); }
bool SystemLowFreqClockEnable(void) { return RpClockRequest(1, true); }
void SystemLowFreqClockDisable(void) { RpClockRequest(1, false); }
uint32_t SystemHighFreqClockStartTime(void) { return 0; }
uint32_t SystemLowFreqClockStartTime(void) { return 0; }
bool SystemLowFreqClockCalibrate(void) { return false; }
bool SystemHighFreqClockCalibrate(void) { return false; }
uint32_t SystemPowerCapabilitiesGet(void)
{
	return SYSTEM_POWER_CAP_SLEEP | SYSTEM_POWER_CAP_TIMER_WAKE | SYSTEM_POWER_CAP_RET_REG | SYSTEM_POWER_CAP_WAKE_PIN | SYSTEM_POWER_CAP_LOW_POWER;
}
void SystemSleep(void)
{
#ifdef __riscv
	__asm volatile ("fence iorw, iorw" ::: "memory");
#else
	__DSB();
#endif
	__WFI();
}
void SystemPowerOff(void) {}
// Pin wake of the light sleep: the pin interrupt of the pin driver with a handler
// that only clears the event. SystemSleep returns after it. The sense is an
// IOPINSENSE value, IOPINSENSE_DISABLE releases the pin. The part has no
// reset-on-wake power off.
static int s_WakePin[4] = { -1, -1, -1, -1 };

static void RpWakeEvent(int IntNo, void *pCtx)
{
	(void)IntNo;
	(void)pCtx;
}

bool SystemWakePin(int port, int pin, int sense)
{
	int i;

	if (pin < 0 || sense < IOPINSENSE_DISABLE || sense > IOPINSENSE_TOGGLE)
	{
		return false;
	}
	for (i = 0; i < 4; i++)
	{
		if (s_WakePin[i] == pin)
		{
			// Released, or armed again with the new sense
			IOPinDisableInterrupt(i);
			s_WakePin[i] = -1;
			break;
		}
	}
	if (sense == IOPINSENSE_DISABLE)
	{
		return i < 4;
	}
	i = IOPinAllocateInterrupt((1 << RP_PRIO_BITS) - 1, port, pin, (IOPINSENSE)sense, RpWakeEvent, NULL);
	if (i < 0)
	{
		return false;
	}
	s_WakePin[i] = pin;
	return true;
}

uint32_t SystemResetReason(void)
{
	uint32_t reason = RP_REG(WATCHDOG_BASE, WATCHDOG_REASON_OFFSET);
	uint32_t flags = 0;

	if (reason & WATCHDOG_REASON_TIMER_BITS) flags |= SYSTEM_RESET_WDT;
	if (reason & WATCHDOG_REASON_FORCE_BITS) flags |= SYSTEM_RESET_SOFT;
#ifdef RP2350
	uint32_t reset = RP_REG(POWMAN_BASE, POWMAN_CHIP_RESET_OFFSET);
	if (reset & (POWMAN_CHIP_RESET_HAD_POR_BITS | POWMAN_CHIP_RESET_HAD_BOR_BITS)) flags |= SYSTEM_RESET_POWERON;
	if (reset & POWMAN_CHIP_RESET_HAD_RUN_LOW_BITS) flags |= SYSTEM_RESET_PIN;
	if (reset & POWMAN_CHIP_RESET_HAD_DP_RESET_REQ_BITS) flags |= SYSTEM_RESET_DEBUG;
#else
	uint32_t reset = RP_REG(VREG_AND_CHIP_RESET_BASE, VREG_AND_CHIP_RESET_CHIP_RESET_OFFSET);
	if (reset & VREG_AND_CHIP_RESET_CHIP_RESET_HAD_POR_BITS) flags |= SYSTEM_RESET_POWERON;
	if (reset & VREG_AND_CHIP_RESET_CHIP_RESET_HAD_RUN_BITS) flags |= SYSTEM_RESET_PIN;
	if (reset & VREG_AND_CHIP_RESET_CHIP_RESET_HAD_PSM_RESTART_BITS) flags |= SYSTEM_RESET_DEBUG;
#endif
	return flags;
}
// The boot ROM uses scratch 4 through 7 for watchdog reboot.
int SystemRetRegCount(void) { return 4; }
uint32_t SystemRetRegRead(int idx) {
	return (unsigned)idx < 4U ? RP_REG(WATCHDOG_BASE, WATCHDOG_SCRATCH0_OFFSET + 4U * idx) : 0U;
}
bool SystemRetRegWrite(int idx, uint32_t value) {
	if ((unsigned)idx >= 4U) return false;
	RP_REG(WATCHDOG_BASE, WATCHDOG_SCRATCH0_OFFSET + 4U * idx) = value;
	return true;
}
bool SystemRamRetain(uintptr_t addr, uint32_t size, bool retain)
{
	(void)addr;
	(void)size;
	(void)retain;
	return false;
}
