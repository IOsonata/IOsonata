// Host register model: real ST peripheral definitions, no hardware timing.
// EXTI allocation of the pin driver. The system clock has its own test,
// tests/stm32f0/run_clock.py, and the UART driver, tests/stm32/run_uart.py.
#include <cassert>
#include <csetjmp>
#include <cstring>
#include <sys/mman.h>
#include "stm32f0xx.h"
#include "coredev/iopincfg.h"
#include "coredev/system_core_clock.h"

static void pin_event(int, void *) {}
#if defined(STM32F030x8)
TestScb g_TestScb;
static std::jmp_buf s_PowerOff;

void __WFI(void)
{
	std::longjmp(s_PowerOff, 1);
}

static void check_power_off(uint32_t wake)
{
	if (setjmp(s_PowerOff) == 0)
	{
		SystemPowerOff();
	}
	assert((PWR->CSR & (PWR_CSR_EWUP1 | PWR_CSR_EWUP2)) == wake);
	assert((PWR->CR & PWR_CR_PDDS) != 0U);
	assert((SCB->SCR & SCB_SCR_SLEEPDEEP_Msk) != 0U);
}
#endif
static void map(unsigned long addr, unsigned long len) {
	assert(mmap((void *)addr, len, PROT_READ | PROT_WRITE,
		MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0) == (void *)addr);
}
int main() {
	map(0x40000000, 0x30000); map(0x48000000, 0x2000);
	assert(IOPinAllocateInterrupt(1,0,13,IOPINSENSE_TOGGLE,pin_event,nullptr) == 13);
	assert(IOPinAllocateInterrupt(1,1,13,IOPINSENSE_TOGGLE,pin_event,nullptr) < 0);
	IOPinDisableInterrupt(13); IOPinDisableInterrupt(13);
	assert(IOPinAllocateInterrupt(1,1,13,IOPINSENSE_TOGGLE,pin_event,nullptr) == 13);
	assert(!IOPinEnableInterrupt(2,1,0,13,IOPINSENSE_TOGGLE,pin_event,nullptr));
#if defined(STM32F030x8)
	assert(IOPinAllocateInterrupt(6, IOPORTA, 0, IOPINSENSE_HIGH_TRANSITION, pin_event, nullptr) < 0);
	check_power_off(0);
	assert(IOPinAllocateInterrupt(3, IOPORTA, 0, IOPINSENSE_HIGH_TRANSITION, pin_event, nullptr) == 0);
	check_power_off(PWR_CSR_EWUP1);
	IOPinDisableInterrupt(0);
	check_power_off(0);
	assert(IOPinAllocateInterrupt(3, IOPORTA, 0, IOPINSENSE_HIGH_TRANSITION, pin_event, nullptr) == 0);
	IOPinDisableInterrupt(13);
	assert(IOPinAllocateInterrupt(3, IOPORTC, 13, IOPINSENSE_TOGGLE, pin_event, nullptr) == 13);
	check_power_off(PWR_CSR_EWUP1 | PWR_CSR_EWUP2);
	IOPinSetSense(IOPORTC, 13, IOPINSENSE_LOW_TRANSITION);
	check_power_off(PWR_CSR_EWUP1);
	IOPinDisableInterrupt(13);
	IOPinSetSense(IOPORTC, 13, IOPINSENSE_HIGH_TRANSITION);
	IOPinDisableInterrupt(0);
	check_power_off(PWR_CSR_EWUP2);
#endif
}
