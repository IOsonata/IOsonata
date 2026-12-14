/* SPDX-License-Identifier: MIT */
/* The v5.5.1 C3 controller requests five 8-byte scheduler messages and
 * counting semaphores. OSI queue methods return one on success. */
#include <stddef.h>
#include "coredev/interrupt.h"
#include "esp32_bt_worker_abi.h"

extern int btdm_osi_funcs_register(Esp32BtOsi_t *pOsi);
_Static_assert(sizeof(Esp32BtOsi_t) == 62 * 4, "ESP32-C3 OSI v0x1000a");

#define C3_QUEUE_BYTES 64U

typedef struct {
	uint32_t Capacity;
	uint32_t Count;
	uint32_t ItemSize;
	uint32_t Head;
	uint8_t Data[C3_QUEUE_BYTES];
	void *pOwner;
} C3Queue_t;

static C3Queue_t s_Queues[12];
static unsigned s_CriticalDepth;
static uintptr_t s_SavedIrq;

static ESP32_BT_IRAM void EnterCritical(void)
{
	uintptr_t irq = DisableInterrupt();

	if (s_CriticalDepth++ == 0)
	{
		s_SavedIrq = irq;
	}
}

static ESP32_BT_IRAM void ExitCritical(void)
{
	if (s_CriticalDepth && --s_CriticalDepth == 0)
	{
		EnableInterrupt(s_SavedIrq);
	}
}

static C3Queue_t *Create(uint32_t Capacity, uint32_t Count, uint32_t ItemSize)
{
	uintptr_t irq;
	C3Queue_t *queue = NULL;
	unsigned i;

	if (!Capacity || Count > Capacity || ItemSize > C3_QUEUE_BYTES / Capacity)
	{
		return NULL;
	}
	irq = DisableInterrupt();
	for (i = 0; i < sizeof(s_Queues) / sizeof(s_Queues[0]); i++)
	{
		if (!s_Queues[i].Capacity)
		{
			queue = &s_Queues[i];
			queue->Capacity = Capacity;
			queue->Count = Count;
			queue->ItemSize = ItemSize;
			queue->Head = 0;
			queue->pOwner = NULL;
			break;
		}
	}
	EnableInterrupt(irq);
	return queue;
}

static void *CreateQueue(uint32_t Length, uint32_t ItemSize)
{
	return ItemSize ? Create(Length, 0, ItemSize) : NULL;
}

static void *CreateSem(uint32_t Max, uint32_t Initial)
{
	return Create(Max, Initial, 0);
}

static void Delete(void *pHandle)
{
	C3Queue_t *queue = pHandle;
	uintptr_t irq = DisableInterrupt();

	if (queue)
	{
		queue->Capacity = 0;
		Esp32BtWorkerWake();
	}
	EnableInterrupt(irq);
}

/* All callers hold the interrupt mask. Queue items are short and the ISR
 * must also be able to copy them while the flash cache is off. */
static ESP32_BT_IRAM bool TryTransfer(C3Queue_t *q, void *item, bool put)
{
	uint32_t index;
	uint32_t i;
	volatile uint8_t *data;
	uint8_t *bytes = item;

	if (put ? q->Count == q->Capacity : q->Count == 0)
	{
		return false;
	}
	if (q->ItemSize)
	{
		index = put ? (q->Head + q->Count) % q->Capacity : q->Head;
		data = q->Data + index * q->ItemSize;
		for (i = 0; i < q->ItemSize; i++)
		{
			if (put)
				data[i] = bytes[i];
			else
				bytes[i] = data[i];
		}
		if (!put)
			q->Head = (q->Head + 1) % q->Capacity;
	}
	if (put)
		q->Count++;
	else
		q->Count--;
	Esp32BtWorkerWake();
	return true;
}

static int Transfer(C3Queue_t *q, void *item, uint32_t timeout, bool put)
{
	uint32_t start = 0;
	uint32_t remaining = timeout;
	uint32_t elapsed;
	uint32_t count;
	uintptr_t irq;
	bool transferred;

	if (!q || (q->ItemSize && !item))
	{
		return 0;
	}
	if (Esp32BtInRadioIrq() || s_CriticalDepth)
	{
		timeout = 0;
	}
	if (timeout && timeout != UINT32_MAX)
	{
		start = Esp32BtMillis();
	}
	for (;;)
	{
		irq = DisableInterrupt();
		count = Esp32BtWakeCount();
		transferred = q->Capacity && TryTransfer(q, item, put);
		if (transferred || !q->Capacity || !timeout || !(irq & ESP32_BT_MSTATUS_MIE))
		{
			EnableInterrupt(irq);
			return transferred;
		}
		EnableInterrupt(irq);
		if (timeout != UINT32_MAX)
		{
			elapsed = Esp32BtMillis() - start;
			if (elapsed >= timeout)
			{
				return 0;
			}
			remaining = timeout - elapsed;
		}
		Esp32BtWorkerWait(count, remaining);
	}
}

static int Send(void *q, void *item, uint32_t timeout)
{
	return Transfer(q, item, timeout, true);
}

static int Receive(void *q, void *item, uint32_t timeout)
{
	return Transfer(q, item, timeout, false);
}

static ESP32_BT_IRAM int FromIsr(C3Queue_t *q, void *item, void *woken, bool put)
{
	uintptr_t irq = DisableInterrupt();
	int result = q && q->Capacity && (!q->ItemSize || item) && TryTransfer(q, item, put);

	if (result && woken && Esp32BtWorkerPending())
	{
		*(int *)woken = 1;
	}
	EnableInterrupt(irq);
	return result;
}

static ESP32_BT_IRAM int SendIsr(void *q, void *item, void *woken) { return FromIsr(q, item, woken, true); }
static ESP32_BT_IRAM int ReceiveIsr(void *q, void *item, void *woken) { return FromIsr(q, item, woken, false); }
static ESP32_BT_IRAM int GiveIsr(void *q, void *woken) { return FromIsr(q, NULL, woken, true); }
static ESP32_BT_IRAM int TakeIsr(void *q, void *woken) { return FromIsr(q, NULL, woken, false); }
static int Give(void *q) { return Transfer(q, NULL, 0, true); }
static int Take(void *q, uint32_t timeout) { return Transfer(q, NULL, timeout, false); }
static void *CreateMutex(void) { return Create(1, 1, 0); }

static int Lock(void *pHandle)
{
	C3Queue_t *q = pHandle;
	if (!q || Esp32BtInRadioIrq() || !Take(q, UINT32_MAX))
	{
		return 0;
	}
	q->pOwner = Esp32BtCurrentTask();
	return 1;
}

static int Unlock(void *pHandle)
{
	C3Queue_t *q = pHandle;
	if (!q || Esp32BtInRadioIrq() || q->pOwner != Esp32BtCurrentTask())
	{
		return 0;
	}
	q->pOwner = NULL;
	return Give(q);
}

/* The controller startup code supplies the RF, clock, memory and coexistence
 * callbacks in this same table before btdm_osi_funcs_register(). */
void Esp32BtBindOsiWorker(Esp32BtOsi_t *pOsi)
{
	pOsi->_interrupt_alloc = Esp32BtC3IrqAlloc;
	pOsi->_interrupt_free = Esp32BtC3IrqFree;
	pOsi->_interrupt_enable = Esp32BtIrqEnable;
	pOsi->_interrupt_disable = Esp32BtIrqDisable;
	pOsi->_global_intr_disable = EnterCritical;
	pOsi->_global_intr_restore = ExitCritical;
	pOsi->_is_in_isr = Esp32BtInRadioIrq;
	pOsi->_task_create = Esp32BtTaskCreate;
	pOsi->_task_delete = Esp32BtTaskDelete;
	pOsi->_task_yield = Esp32BtTaskYield;
	pOsi->_task_yield_from_isr = Esp32BtWorkerWake;
	pOsi->_queue_create = CreateQueue;
	pOsi->_queue_delete = Delete;
	pOsi->_queue_send = Send;
	pOsi->_queue_recv = Receive;
	pOsi->_queue_send_from_isr = SendIsr;
	pOsi->_queue_recv_from_isr = ReceiveIsr;
	pOsi->_semphr_create = CreateSem;
	pOsi->_semphr_delete = Delete;
	pOsi->_semphr_take = Take;
	pOsi->_semphr_give = Give;
	pOsi->_semphr_take_from_isr = TakeIsr;
	pOsi->_semphr_give_from_isr = GiveIsr;
	pOsi->_mutex_create = CreateMutex;
	pOsi->_mutex_delete = Delete;
	pOsi->_mutex_lock = Lock;
	pOsi->_mutex_unlock = Unlock;
}

int Esp32BtRegisterOsi(Esp32BtOsi_t *pOsi)
{
	if (!pOsi)
		return -1;
	pOsi->_magic = 0xFADEBEADU;
	pOsi->_version = 0x1000AU;
	Esp32BtBindOsiWorker(pOsi);
	return btdm_osi_funcs_register(pOsi);
}
