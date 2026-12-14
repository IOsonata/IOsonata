/* SPDX-License-Identifier: MIT */
#include <stddef.h>
#include "app_evt_handler.h"
#include "coredev/interrupt.h"
#include "esp32_bt_worker.h"

enum {
	WORKER_STOPPED,
	WORKER_READY,
	WORKER_RUNNING,
	WORKER_WAITING,
};

/* Both controller archives are built for the integer ILP32 ABI. */
static _Alignas(16) uintptr_t s_Stack[4096 / sizeof(uintptr_t)];
static uintptr_t *s_WorkerSp;
static uintptr_t *s_HostSp;
static Esp32BtHandler_t s_Entry;
static void *s_Arg;
static unsigned s_HostId;
static volatile unsigned s_State;
static volatile uint32_t s_WakeCount;
static uint32_t s_StartMs;
static uint32_t s_TimeoutMs;
static volatile bool s_OnWorker;
static bool s_EventQueued;

extern void Esp32BtSwitch(uintptr_t **ppSaveSp, uintptr_t *pLoadSp);

static void WorkerEvent(uint32_t Evt, void *pCtx)
{
	uintptr_t irq = DisableInterrupt();

	(void)Evt;
	(void)pCtx;
	s_EventQueued = false;
	EnableInterrupt(irq);
	Esp32BtWorkerPoll();
}

/* Called with interrupts masked. AppRun and synchronous HCI waits also
 * poll the ready flag if the event queue is full. */
static void QueueWorker(void)
{
	if (!s_EventQueued)
	{
		s_EventQueued = AppEvtHandlerQue(0, NULL, WorkerEvent);
	}
}

static void WorkerEntry(void)
{
	s_Entry(s_Arg);
	Esp32BtTaskDelete(NULL);
	__builtin_unreachable();
}

int Esp32BtTaskCreate(void *pEntry, const char *pName, uint32_t StackBytes,
	void *pArg, uint32_t Priority, void *pHandle, uint32_t Core)
{
	uintptr_t irq;
	(void)pName;
	(void)Priority;
	(void)Core; /* Both parts have a single application CPU. */

	irq = DisableInterrupt();
	if (!pEntry || !StackBytes || StackBytes > sizeof(s_Stack) || s_State != WORKER_STOPPED || s_OnWorker)
	{
		EnableInterrupt(irq);
		return 0;
	}
	s_WorkerSp = s_Stack + (sizeof(s_Stack) - 64) / sizeof(uintptr_t);
	s_WorkerSp[0] = (uintptr_t)WorkerEntry;
	s_Entry = (Esp32BtHandler_t)pEntry;
	s_Arg = pArg;
	s_State = WORKER_READY;
	if (pHandle)
	{
		*(void **)pHandle = &s_WorkerSp;
	}
	QueueWorker();
	EnableInterrupt(irq);
	return 1;
}

ESP32_BT_IRAM void *Esp32BtCurrentTask(void)
{
	return s_OnWorker ? (void *)&s_WorkerSp : (void *)&s_HostId;
}

void Esp32BtTaskDelete(void *pHandle)
{
	uintptr_t irq = DisableInterrupt();

	if ((!pHandle && !s_OnWorker) || (pHandle && pHandle != &s_WorkerSp) || Esp32BtInRadioIrq())
	{
		EnableInterrupt(irq);
		return;
	}
	s_State = WORKER_STOPPED;
	EnableInterrupt(irq);
	if (s_OnWorker)
	{
		Esp32BtSwitch(&s_WorkerSp, s_HostSp);
	}
}

ESP32_BT_IRAM uint32_t Esp32BtWakeCount(void)
{
	return s_WakeCount;
}

ESP32_BT_IRAM void Esp32BtWorkerWake(void)
{
	uintptr_t irq = DisableInterrupt();

	++s_WakeCount;
	if (s_State == WORKER_WAITING)
	{
		s_State = WORKER_READY;
		if (!Esp32BtInRadioIrq())
		{
			QueueWorker();
		}
	}
	EnableInterrupt(irq);
}

void Esp32BtWorkerWait(uint32_t Count, uint32_t TimeoutMs)
{
	uintptr_t irq;

	if (Esp32BtInRadioIrq() || TimeoutMs == 0)
	{
		return;
	}
	if (!s_OnWorker)
	{
		Esp32BtWorkerPoll();
		return;
	}
	irq = DisableInterrupt();
	if (!(irq & ESP32_BT_MSTATUS_MIE) || Count != s_WakeCount)
	{
		EnableInterrupt(irq);
		return;
	}
	s_TimeoutMs = TimeoutMs;
	if (TimeoutMs != UINT32_MAX)
	{
		s_StartMs = Esp32BtMillis();
	}
	s_State = WORKER_WAITING;
	EnableInterrupt(irq);
	Esp32BtSwitch(&s_WorkerSp, s_HostSp);
}

void Esp32BtTaskYield(void)
{
	uintptr_t irq;

	if (Esp32BtInRadioIrq())
	{
		Esp32BtWorkerWake();
		return;
	}
	if (!s_OnWorker)
	{
		Esp32BtWorkerPoll();
		return;
	}
	irq = DisableInterrupt();
	if (!(irq & ESP32_BT_MSTATUS_MIE))
	{
		EnableInterrupt(irq);
		return;
	}
	s_State = WORKER_READY;
	QueueWorker();
	EnableInterrupt(irq);
	Esp32BtSwitch(&s_WorkerSp, s_HostSp);
}

ESP32_BT_IRAM bool Esp32BtWorkerPending(void)
{
	return s_State == WORKER_READY || (s_State == WORKER_WAITING && s_TimeoutMs != UINT32_MAX);
}

void Esp32BtWorkerPoll(void)
{
	uintptr_t irq = DisableInterrupt();

	if (!(irq & ESP32_BT_MSTATUS_MIE) || s_OnWorker || Esp32BtInRadioIrq())
	{
		EnableInterrupt(irq);
		return;
	}
	if (s_State == WORKER_WAITING && s_TimeoutMs != UINT32_MAX &&
		(uint32_t)(Esp32BtMillis() - s_StartMs) >= s_TimeoutMs)
	{
		s_State = WORKER_READY;
	}
	if (s_State != WORKER_READY)
	{
		EnableInterrupt(irq);
		return;
	}
	s_State = WORKER_RUNNING;
	s_OnWorker = true;
	EnableInterrupt(irq);
	Esp32BtSwitch(&s_HostSp, s_WorkerSp);
	s_OnWorker = false;
}
