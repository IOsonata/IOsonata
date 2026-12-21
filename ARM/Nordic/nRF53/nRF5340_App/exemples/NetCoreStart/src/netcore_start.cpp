/**-------------------------------------------------------------------------
@example	netcore_start.cpp

@brief	Application core image that only starts the nRF5340 network core.

After every reset the network core is held off until the application core
prepares and enables the board's shared LFXO, then releases it. A network core image flashed alone therefore stops running at the
next reset or power cycle. Flash this image on the application core when the
network core runs by itself (BleAdvertiser, HCI controller on UART, ...).

The board LED turns on after the shared LFXO is enabled and the network
core is released. A dark LED indicates a startup failure or missing image.

@author	Hoang Nguyen Hoan
@date	Oct. 22, 2026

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
#include "nrf.h"

#include "coredev/system_core_clock.h"
#include "coredev/iopincfg.h"
#include "iopinctrl.h"

// Board LED and network-core console pins
#include "board.h"

#ifdef CORE_PINS
// Core pin assignment, {core, port, pin}. On a multi-core MCU each pin is
// owned by one core. CORE_PINS lists the pins of the board that are assigned
// to a core, for example the console UART pins of a network core.
// This only selects which core owns a pin. It is not GPIO control: direction,
// pull and pin function are still set with IOPinCfg by the core that owns
// the pin.
static const IOPinCoreCfg_t s_CorePins[] = CORE_PINS;
#endif

int main()
{
#ifdef CORE_PINS
	// Assign the pins to their core. The main core does it before the other
	// core is started, otherwise that core cannot use them.
	if (!IOPinCoreCfg(s_CorePins, sizeof(s_CorePins) / sizeof(s_CorePins[0])))
	{
		return 1;
	}
#endif

	// SystemInit has configured the board-declared LFXO pins and caps.
	// Keep the shared crystal enabled while the network core is running.
	if (g_McuOsc.LowPwrOsc.Type != OSC_TYPE_XTAL ||
		!SystemLowFreqClockEnable())
	{
		// Do not release the network core without the required LFXO.
		return 2;
	}

#if defined(NRF_RESET_S) && !defined(NRF_TRUSTZONE_NONSECURE)
	NRF_RESET_S->NETWORK.FORCEOFF = RESET_NETWORK_FORCEOFF_FORCEOFF_Release;
#else
	NRF_RESET_NS->NETWORK.FORCEOFF = RESET_NETWORK_FORCEOFF_FORCEOFF_Release;
#endif

	IOPinConfig(LED1_PORT, LED1_PIN, LED1_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL);
#if LED1_ACTIVE_LOW
	IOPinClear(LED1_PORT, LED1_PIN);
#else
	IOPinSet(LED1_PORT, LED1_PIN);
#endif

	while (1)
	{
		__WFI();
	}

	return 0;
}
