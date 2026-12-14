/* SPDX-License-Identifier: MIT */
/* Dedicated matrix inputs for the vendor controller interrupt handlers. */
#include <stddef.h>
#include "coredev/interrupt.h"
#include "esp32xx_irq.h"
#include "esp32_bt_worker.h"

#define BT_IRQ_COUNT 4
#define BT_IRQ_FIRST_CPU 24U
#define ESP_INTR_LEVELS 0xFEU
#define ESP_INTR_IRAM (1U << 10)
#define ESP_INTR_DISABLED (1U << 11)

typedef struct {
	Esp32BtHandler_t Handler;
	void *pArg;
	uint32_t Source;
	uint32_t Cpu;
	uint32_t Priority;
	bool Enabled;
} BtIrq_t;

static BtIrq_t s_Irq[BT_IRQ_COUNT];
static volatile unsigned s_IrqDepth;

static ESP32_BT_IRAM void Dispatch(BtIrq_t *pIrq)
{
	++s_IrqDepth;
	pIrq->Handler(pIrq->pArg);
	Esp32BtWorkerWake();
	--s_IrqDepth;
}

static ESP32_BT_IRAM void Irq0(void) { Dispatch(&s_Irq[0]); }
static ESP32_BT_IRAM void Irq1(void) { Dispatch(&s_Irq[1]); }
static ESP32_BT_IRAM void Irq2(void) { Dispatch(&s_Irq[2]); }
static ESP32_BT_IRAM void Irq3(void) { Dispatch(&s_Irq[3]); }

static const Esp32IrqHandler s_Handlers[BT_IRQ_COUNT] = { Irq0, Irq1, Irq2, Irq3 };

ESP32_BT_IRAM bool Esp32BtInRadioIrq(void)
{
	return s_IrqDepth != 0;
}

static BtIrq_t *FindIrq(void *pHandle)
{
	unsigned i;

	for (i = 0; i < BT_IRQ_COUNT; i++)
	{
		if (pHandle == &s_Irq[i] && s_Irq[i].Handler)
		{
			return &s_Irq[i];
		}
	}
	return NULL;
}

static bool RouteAvailable(uint32_t Source, uint32_t Cpu)
{
	uint32_t i;
	uint32_t map = ESP32_INTMTX_SOURCE_MAP_REG(Source);

	if ((map != 0 && map != ESP32_INTMTX_DISABLED_MAP) ||
		(ESP32_CPU_INT_ENABLE_REG & (1UL << Cpu)))
	{
		return false;
	}
	for (i = 0; i < ESP32_INTMTX_NUM_SOURCES; i++)
	{
		if (ESP32_INTMTX_SOURCE_MAP_REG(i) == Cpu)
		{
			return false;
		}
	}
	return true;
}

int Esp32BtIrqEnable(void *pHandle)
{
	uintptr_t irq = DisableInterrupt();
	BtIrq_t *slot = FindIrq(pHandle);
	int result = -1;

	if (slot)
	{
		if (slot->Enabled)
		{
			result = 0;
		}
		else if (RouteAvailable(slot->Source, slot->Cpu) && Esp32C3SetCpuIrqHandler)
		{
			Esp32InstallIrqHandler(slot->Source, slot->Cpu,
				s_Handlers[slot - s_Irq], ESP32_IRQ_DIRECT);
			slot->Enabled = Esp32RouteSourceIrq(slot->Source, slot->Cpu, slot->Priority);
			result = slot->Enabled ? 0 : -1;
		}
	}
	EnableInterrupt(irq);
	return result;
}

int Esp32BtIrqDisable(void *pHandle)
{
	uintptr_t irq = DisableInterrupt();
	BtIrq_t *slot = FindIrq(pHandle);

	if (slot && slot->Enabled)
	{
		Esp32DisableSourceIrq(slot->Source, slot->Cpu);
		slot->Enabled = false;
	}
	EnableInterrupt(irq);
	return slot ? 0 : -1;
}

static int AllocIrq(int Source, unsigned Flags, Esp32BtHandler_t Handler, void *pArg, void **pHandle)
{
	uintptr_t irq;
	BtIrq_t *slot = NULL;
	unsigned priority = 1;
	unsigned i;

	if ((unsigned)Source >= ESP32_INTMTX_NUM_SOURCES || !Handler || !pHandle ||
		(Flags & ~(ESP_INTR_LEVELS | ESP_INTR_IRAM | ESP_INTR_DISABLED)))
	{
		return -1;
	}
	if (Flags & ESP_INTR_LEVELS)
	{
		while (!(Flags & (1U << priority)))
		{
			++priority;
		}
	}
	irq = DisableInterrupt();
	for (i = 0; i < BT_IRQ_COUNT; i++)
	{
		if (s_Irq[i].Handler && s_Irq[i].Source == (unsigned)Source)
		{
			EnableInterrupt(irq);
			return -1;
		}
		if (!slot && !s_Irq[i].Handler && RouteAvailable(Source, BT_IRQ_FIRST_CPU + i))
		{
			slot = &s_Irq[i];
			slot->Cpu = BT_IRQ_FIRST_CPU + i;
		}
	}
	if (slot)
	{
		slot->Source = Source;
		slot->Handler = Handler;
		slot->pArg = pArg;
		slot->Priority = priority;
		if (!(Flags & ESP_INTR_DISABLED) && Esp32BtIrqEnable(slot) != 0)
		{
			slot->Handler = NULL;
			slot = NULL;
		}
	}
	if (slot)
	{
		*pHandle = slot;
	}
	EnableInterrupt(irq);
	return slot ? 0 : -1;
}

int Esp32BtC3IrqAlloc(int Core, int Source, Esp32BtHandler_t Handler, void *pArg, void **pHandle)
{
	return Core == 0 ? AllocIrq(Source, 1U << 3, Handler, pArg, pHandle) : -1;
}

int Esp32BtC6IrqAlloc(int Source, int Flags, Esp32BtHandler_t Handler, void *pArg, void **pHandle)
{
	return AllocIrq(Source, Flags, Handler, pArg, pHandle);
}

int Esp32BtC3IrqFree(void *pHandle)
{
	uintptr_t irq = DisableInterrupt();
	BtIrq_t *slot = FindIrq(pHandle);

	if (slot)
	{
		Esp32BtIrqDisable(slot);
		slot->Handler = NULL;
	}
	EnableInterrupt(irq);
	return slot ? 0 : -1;
}

/* C6 free receives the address of the vendor's stored handle. */
int Esp32BtC6IrqFree(void **pHandle)
{
	if (!pHandle || Esp32BtC3IrqFree(*pHandle) != 0)
	{
		return -1;
	}
	*pHandle = NULL;
	return 0;
}

/* SYSTIMER unit 0 is clocked at 16 MHz on both parts. Reading a snapshot
 * leaves all comparators available to the application. */
uint32_t Esp32BtMillis(void)
{
	uintptr_t irq = DisableInterrupt();
	uint32_t high;
	uint32_t low;

	ESP32_REG32(ESP32_SYSTIMER_BASE + 0x04U) = 1U << 30;
	while (!(ESP32_REG32(ESP32_SYSTIMER_BASE + 0x04U) & (1U << 29)))
	{
	}
	high = ESP32_REG32(ESP32_SYSTIMER_BASE + 0x40U);
	low = ESP32_REG32(ESP32_SYSTIMER_BASE + 0x44U);
	EnableInterrupt(irq);
	return (uint32_t)((((uint64_t)high << 32) | low) / 16000U);
}
