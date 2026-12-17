/**-------------------------------------------------------------------------
@file	wifi_irq_esp32c6.cpp

@brief	ESP32-C6 Wi-Fi archive interrupt routing and lock callbacks.

@author	Hoang Nguyen Hoan
@date	Dec. 17, 2026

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

#include "coredev/interrupt.h"
#include "interrupt_esp32.h"
#include "wifi_osi_esp32c6.h"

// ESP-IDF v5.5.1 C6 source IDs, and libpp.a c1f74dcf9151ae21b7a3850b90952796a2806358:
// ic_set_interrupt_handler routes WIFI_MAC (0) and WIFI_PWR (2) to input 1.
// ic_bb_check_noise_init registers WIFI_BB (3) at input 9 without set_intr.
// Input 9 is IOsonata's SYSTIMER vector, so translate only this vendor input.
#define WIFI_MAC_SOURCES ((1U << 0) | (1U << 2))
#define WIFI_BB_SOURCES (1U << 3)
#define WIFI_VENDOR_INPUTS ((1U << 1) | (1U << 9))
#define WIFI_LOCK_COUNT 16

typedef struct {
	uint32_t Input;
	uint32_t Cpu;
	uint32_t Sources;
	uint32_t Requested;
	uint32_t Routed;
	uint32_t Priority;
	void (*Handler)(void *);
	void *pArg;
	bool Enabled;
} WifiIrq_t;

static WifiIrq_t s_Irq[] = {
	{ 1, 1, WIFI_MAC_SOURCES, 0, 0, 1, nullptr, nullptr, false },
	{ 9, 18, WIFI_BB_SOURCES, 0, 0, 1, nullptr, nullptr, false },
};
static uint8_t s_Lock[WIFI_LOCK_COUNT];
static volatile bool s_InIrq;
static bool s_Ready;
static int32_t s_Error;

static void MacIrq(void);
static void BbIrq(void);
static const Esp32IrqHandler s_Handler[] = { MacIrq, BbIrq };

static_assert(offsetof(Esp32WifiOsi_t, _set_intr) == 8, "C6 Wi-Fi interrupt ABI");
static_assert(offsetof(Esp32WifiOsi_t, _wifi_int_restore) == 44, "C6 Wi-Fi lock ABI");

static void Fault(int32_t Error)
{
	if (!s_Error)
	{
		s_Error = Error;
	}
}

static WifiIrq_t *Find(uint32_t Input)
{
	if (!s_Ready)
	{
		return nullptr;
	}
	return Input == 1 ? &s_Irq[0] : Input == 9 ? &s_Irq[1] : nullptr;
}

static void Dispatch(WifiIrq_t *pIrq)
{
	bool previous = s_InIrq;

	// Registration cannot replace the callback while its input is enabled.
	// Save/restore also identifies a nested Wi-Fi interrupt correctly.
	s_InIrq = true;
	if (pIrq->Enabled && pIrq->Handler)
	{
		pIrq->Handler(pIrq->pArg);
	}
	s_InIrq = previous;
}

static void MacIrq(void)
{
	Dispatch(&s_Irq[0]);
}

static void BbIrq(void)
{
	Dispatch(&s_Irq[1]);
}

static void SetIntr(int32_t Core, uint32_t Source, uint32_t Input, int32_t Priority)
{
	WifiIrq_t *irq = Find(Input);

	if (!irq || Core != 0 || Source >= 32 || !(irq->Sources & (1U << Source)) ||
		Priority < 1 || Priority > 15 || irq->Enabled || s_InIrq)
	{
		Fault(-2);
		return;
	}
	irq->Priority = Priority;
	irq->Requested |= 1U << Source;
}

static void ClearIntr(uint32_t Source, uint32_t Input)
{
	WifiIrq_t *irq = Find(Input);
	uintptr_t state;

	if (!irq || Source >= 32 || !(irq->Sources & (1U << Source)) || s_InIrq)
	{
		Fault(-2);
		return;
	}
	// A source must be disconnected before its registration is discarded.
	state = DisableInterrupt();
	if (irq->Routed & (1U << Source))
	{
		Esp32DisableSourceIrq(Source, irq->Cpu);
		irq->Routed &= ~(1U << Source);
	}
	irq->Requested &= ~(1U << Source);
	if (!irq->Routed)
	{
		irq->Enabled = false;
	}
	EnableInterrupt(state);
}

static void SetIsr(int32_t Input, void *pFunction, void *pArg)
{
	WifiIrq_t *irq = Find((uint32_t)Input);

	if (!irq || irq->Enabled || s_InIrq)
	{
		Fault(-2);
		return;
	}
	irq->Handler = (void (*)(void *))pFunction;
	irq->pArg = pArg;
	if (pFunction && Input == 9)
	{
		irq->Requested = WIFI_BB_SOURCES;
	}
}

static bool Available(WifiIrq_t *pIrq)
{
	uint32_t source;
	uint32_t map;
	bool owned;

	for (source = 0; source < ESP32_INTMTX_NUM_SOURCES; source++)
	{
		map = ESP32_INTMTX_SOURCE_MAP_REG(source);
		owned = source < 32 && (pIrq->Routed & (1U << source));
		if (map == pIrq->Cpu && !owned)
		{
			return false;
		}
		if (source < 32 && (pIrq->Requested & (1U << source)) &&
			map != ESP32_INTMTX_DISABLED_MAP && !(owned && map == pIrq->Cpu))
		{
			return false;
		}
	}
	return true;
}

static void IntsOn(uint32_t Mask)
{
	WifiIrq_t *irq;
	uintptr_t state;
	uint32_t i;
	uint32_t source;

	if (!s_Ready || (Mask & ~WIFI_VENDOR_INPUTS))
	{
		Fault(-2);
		return;
	}
	if (!Mask)
	{
		return;
	}
	// Registration spans a callback pointer and several matrix routes. Keep
	// delivery stopped until all routes have their handler, as in the existing
	// Esp32EnableSourceIrq helper. The shared MAC sources use one direct handler.
	state = DisableInterrupt();
	for (i = 0; i < 2; i++)
	{
		irq = &s_Irq[i];
		if (!(Mask & (1U << irq->Input)))
		{
			continue;
		}
		if (!irq->Handler || !irq->Requested)
		{
			Fault(-2);
			continue;
		}
		if (irq->Routed == irq->Requested)
		{
			ESP32_CPU_INT_PRI_REG(irq->Cpu) = irq->Priority;
			ESP32_CPU_INT_ENABLE_REG |= 1U << irq->Cpu;
			irq->Enabled = true;
			continue;
		}
		if (!Available(irq))
		{
			Fault(-3);
			continue;
		}
		for (source = 0; source < 4; source++)
		{
			if (irq->Requested & (1U << source))
			{
				Esp32InstallIrqHandler(source, irq->Cpu, s_Handler[i], ESP32_IRQ_DIRECT);
				if (Esp32RouteSourceIrq(source, irq->Cpu, irq->Priority))
				{
					irq->Routed |= 1U << source;
				}
			}
		}
		irq->Enabled = irq->Routed != 0;
	}
	EnableInterrupt(state);
}

static void IntsOff(uint32_t Mask)
{
	uintptr_t state;
	uint32_t bits = 0;
	uint32_t i;

	if (!s_Ready || (Mask & ~WIFI_VENDOR_INPUTS))
	{
		Fault(-2);
		return;
	}
	if (!Mask)
	{
		return;
	}
	state = DisableInterrupt();
	for (i = 0; i < 2; i++)
	{
		if ((Mask & (1U << s_Irq[i].Input)) && s_Irq[i].Routed)
		{
			bits |= 1U << s_Irq[i].Cpu;
			s_Irq[i].Enabled = false;
		}
	}
	// The enable register is shared with other interrupt owners. Only this
	// read/modify/write needs protection; their bits and global MIE are retained.
	ESP32_CPU_INT_ENABLE_REG &= ~bits;
	EnableInterrupt(state);
}

static bool IsFromIsr(void)
{
	// The station API has one foreground owner. Its ISR calls enter through
	// MacIrq/BbIrq; calling the vendor station API from other ISRs is unsupported.
	return s_InIrq;
}

static void *LockCreate(void)
{
	uint32_t i;

	if (!s_Ready || s_InIrq)
	{
		Fault(-2);
		return nullptr;
	}
	for (i = 0; i < WIFI_LOCK_COUNT; i++)
	{
		if (!s_Lock[i])
		{
			s_Lock[i] = 1;
			return &s_Lock[i];
		}
	}
	Fault(-4);
	return nullptr;
}

static void LockDelete(void *pLock)
{
	uint32_t i;

	if (!pLock)
	{
		return;
	}
	for (i = 0; i < WIFI_LOCK_COUNT; i++)
	{
		if (pLock == &s_Lock[i])
		{
			s_Lock[i] = 0;
			return;
		}
	}
	Fault(-2);
}

static uint32_t Lock(void *)
{
	// The archive and pp_post queue share state between the MAC interrupt and
	// foreground radio processing. The vendor brackets those updates with these
	// callbacks. Return the previous state so nested calls and ISR calls restore
	// it exactly; do not replace this with a non-nestable enable/disable pair.
	return (uint32_t)DisableInterrupt();
}

static void Unlock(void *, uint32_t State)
{
	EnableInterrupt(State);
}

static void YieldFromIsr(void)
{
	// Queue publication already requests WifiEvtQue. There is no RTOS task
	// or alternate stack to schedule from this callback.
}

bool Esp32WifiInterruptInit(Esp32WifiOsi_t *pOsi)
{
	if (!pOsi || s_Ready || !Esp32C3SetCpuIrqHandler ||
		!Esp32C3ClearCpuIrqHandler || !Esp32C3ClearSourceIrqHandler)
	{
		return false;
	}
	s_Error = 0;
	s_Ready = true;
	pOsi->_set_intr = SetIntr;
	pOsi->_clear_intr = ClearIntr;
	pOsi->_set_isr = SetIsr;
	pOsi->_ints_on = IntsOn;
	pOsi->_ints_off = IntsOff;
	pOsi->_is_from_isr = IsFromIsr;
	pOsi->_spin_lock_create = LockCreate;
	pOsi->_spin_lock_delete = LockDelete;
	pOsi->_wifi_int_disable = Lock;
	pOsi->_wifi_int_restore = Unlock;
	pOsi->_task_yield_from_isr = YieldFromIsr;
	return true;
}

void Esp32WifiInterruptShutdown(void)
{
	uintptr_t state;
	uint32_t i;
	uint32_t source;

	if (!s_Ready)
	{
		return;
	}
	state = DisableInterrupt();
	for (i = 0; i < 2; i++)
	{
		for (source = 0; source < 4; source++)
		{
			if (s_Irq[i].Routed & (1U << source))
			{
				Esp32DisableSourceIrq(source, s_Irq[i].Cpu);
			}
		}
		s_Irq[i].Requested = 0;
		s_Irq[i].Routed = 0;
		s_Irq[i].Priority = 1;
		s_Irq[i].Handler = nullptr;
		s_Irq[i].pArg = nullptr;
		s_Irq[i].Enabled = false;
	}
	for (i = 0; i < WIFI_LOCK_COUNT; i++)
	{
		s_Lock[i] = 0;
	}
	s_Ready = false;
	EnableInterrupt(state);
}

int32_t Esp32WifiInterruptStatus(void)
{
	return s_Ready ? s_Error : -1;
}
