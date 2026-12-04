// SPDX-License-Identifier: MIT
// EK-RE01 1500KB with the supplied solar panel and supercapacitor.
#include "coredev/system_core_clock.h"
#include "idelay.h"
#include "iopinctrl.h"

#define DCDC_PORT	4
#define DCDC_PIN	4
#define LED_PORT	0
#define LED_PIN		9

extern void r_ehc_Startup(void);
extern void __real_SystemInit(void);
// The Renesas startup copies the port's 100-entry vector table here.
uint32_t __ramvect_start[100] __attribute__((aligned(512), section(".ehc_vectors")));
extern void IEL1_IRQHandler(void);

// Stay on the 2 MHz MOCO selected by the Renesas EHC startup.
McuOsc_t g_McuOsc = {
	{OSC_TYPE_RC, 2000000, 0, 0},
	{OSC_TYPE_RC, 32768, 0, 0},
	false, 0, 2000000
};

void __wrap_SystemInit(void)
{
	r_ehc_Startup();
	// EHC releases ICU slot 1 after charging. Return it to the port's dispatcher.
	// Keep the low-voltage NMI handler and its RAM vector table in service.
	__ramvect_start[17] = (uintptr_t)IEL1_IRQHandler;
	__DSB();
	__ISB();
	__real_SystemInit();
}

int main(void)
{
	IOPinSet(LED_PORT, LED_PIN);
	IOPinConfig(LED_PORT, LED_PIN, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL);
	IOPinClear(DCDC_PORT, DCDC_PIN);
	IOPinConfig(DCDC_PORT, DCDC_PIN, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL);
	for (;;)
	{
		IOPinSet(DCDC_PORT, DCDC_PIN);
		msDelay(5);
		IOPinClear(LED_PORT, LED_PIN);
		msDelay(5);
		IOPinSet(LED_PORT, LED_PIN);
		IOPinClear(DCDC_PORT, DCDC_PIN);
		sDelay(5);
	}
}
