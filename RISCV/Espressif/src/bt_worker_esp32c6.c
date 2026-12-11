/* SPDX-License-Identifier: MIT */
/* NPL event and event-queue methods used by the ESP32-C6 link-layer task.
 * The vendor objects contain one pointer. Events carry their own queue
 * links so an interrupt can insert or remove one in constant time. */
#include <stddef.h>
#include "coredev/interrupt.h"
#include "esp32_bt_worker_abi.h"

extern int esp_register_ext_funcs(Esp32BtExt_t *pExt);
extern void esp_unregister_ext_funcs(void);
extern int esp_register_npl_funcs(Esp32BtNpl_t *pNpl);
_Static_assert(sizeof(Esp32BtExt_t) == 13 * 4, "ESP32-C6 ext v0x20250415");
_Static_assert(sizeof(Esp32BtNpl_t) == 45 * 4, "ESP32-C6 NPL v5.5.1");

typedef struct C6Event C6Event_t;
typedef struct {
	struct ble_npl_eventq *pOwner;
	C6Event_t *pFirst;
	C6Event_t *pLast;
} C6Queue_t;

struct C6Event {
	struct ble_npl_event *pOwner;
	ble_npl_event_fn *Fn;
	void *pArg;
	C6Queue_t *pQueue;
	C6Event_t *pPrev;
	C6Event_t *pNext;
};

static C6Event_t s_Events[96];
static C6Queue_t s_Queues[8];
static unsigned s_CriticalDepth;

static ESP32_BT_IRAM void Remove(C6Event_t *e)
{
	C6Queue_t *q = e->pQueue;

	if (q)
	{
		if (e->pPrev)
			e->pPrev->pNext = e->pNext;
		else
			q->pFirst = e->pNext;
		if (e->pNext)
			e->pNext->pPrev = e->pPrev;
		else
			q->pLast = e->pPrev;
		e->pQueue = NULL;
		e->pPrev = NULL;
		e->pNext = NULL;
	}
}

static ESP32_BT_IRAM void EventInit(struct ble_npl_event *ev, ble_npl_event_fn *fn, void *arg)
{
	uintptr_t irq = DisableInterrupt();
	C6Event_t *slot = NULL;
	unsigned i;

	for (i = 0; i < sizeof(s_Events) / sizeof(s_Events[0]); i++)
	{
		if (s_Events[i].pOwner == ev)
		{
			slot = &s_Events[i];
			Remove(slot);
			break;
		}
		if (!slot && !s_Events[i].pOwner)
			slot = &s_Events[i];
	}
	/* NPL init is void. Continuing on exhaustion would lose LL events. */
	if (!slot)
		__builtin_trap();
	slot->pOwner = ev;
	slot->Fn = fn;
	slot->pArg = arg;
	ev->event = slot;
	EnableInterrupt(irq);
}

static ESP32_BT_IRAM void EventReset(struct ble_npl_event *ev)
{
	uintptr_t irq = DisableInterrupt();
	Remove(ev->event);
	EnableInterrupt(irq);
}

static ESP32_BT_IRAM void EventDelete(struct ble_npl_event *ev)
{
	uintptr_t irq = DisableInterrupt();
	C6Event_t *e = ev->event;

	if (e)
	{
		Remove(e);
		e->pOwner = NULL;
		ev->event = NULL;
	}
	EnableInterrupt(irq);
}

static void Clear(C6Queue_t *q)
{
	while (q->pFirst)
		Remove(q->pFirst);
}

static void QueueInit(struct ble_npl_eventq *queue)
{
	uintptr_t irq = DisableInterrupt();
	C6Queue_t *slot = NULL;
	unsigned i;

	for (i = 0; i < sizeof(s_Queues) / sizeof(s_Queues[0]); i++)
	{
		if (s_Queues[i].pOwner == queue)
		{
			slot = &s_Queues[i];
			Clear(slot);
			break;
		}
		if (!slot && !s_Queues[i].pOwner)
			slot = &s_Queues[i];
	}
	if (!slot)
		__builtin_trap();
	slot->pOwner = queue;
	queue->eventq = slot;
	EnableInterrupt(irq);
}

static void QueueDelete(struct ble_npl_eventq *queue)
{
	uintptr_t irq = DisableInterrupt();
	C6Queue_t *q = queue->eventq;

	if (q)
	{
		Clear(q);
		q->pOwner = NULL;
		queue->eventq = NULL;
		Esp32BtWorkerWake();
	}
	EnableInterrupt(irq);
}

static ESP32_BT_IRAM void Insert(struct ble_npl_eventq *queue, struct ble_npl_event *ev, bool front)
{
	uintptr_t irq = DisableInterrupt();
	C6Queue_t *q = queue->eventq;
	C6Event_t *e = ev->event;

	if (!e->pQueue)
	{
		e->pQueue = q;
		e->pPrev = front ? NULL : q->pLast;
		e->pNext = front ? q->pFirst : NULL;
		if (e->pPrev)
			e->pPrev->pNext = e;
		else
			q->pFirst = e;
		if (e->pNext)
			e->pNext->pPrev = e;
		else
			q->pLast = e;
		Esp32BtWorkerWake();
	}
	EnableInterrupt(irq);
}

static ESP32_BT_IRAM ESP32_BT_IRAM void Put(struct ble_npl_eventq *q, struct ble_npl_event *e) { Insert(q, e, false); }
static ESP32_BT_IRAM ESP32_BT_IRAM void PutFront(struct ble_npl_eventq *q, struct ble_npl_event *e) { Insert(q, e, true); }

static ESP32_BT_IRAM struct ble_npl_event *Get(struct ble_npl_eventq *queue, uint32_t timeout)
{
	uint32_t start = 0;
	uint32_t elapsed;
	uint32_t count;
	uint32_t remaining = timeout;
	uintptr_t irq;
	C6Queue_t *q;
	struct ble_npl_event *ev;

	if (Esp32BtInRadioIrq() || s_CriticalDepth)
		timeout = 0;
	if (timeout && timeout != UINT32_MAX)
		start = Esp32BtMillis();
	for (;;)
	{
		irq = DisableInterrupt();
		count = Esp32BtWakeCount();
		q = queue->eventq;
		ev = NULL;
		if (q && q->pFirst)
		{
			ev = q->pFirst->pOwner;
			Remove(q->pFirst);
		}
		EnableInterrupt(irq);
		if (ev)
			return ev;
		if (!q || !timeout || !(irq & ESP32_BT_MSTATUS_MIE))
			return NULL;
		if (timeout != UINT32_MAX)
		{
			elapsed = Esp32BtMillis() - start;
			if (elapsed >= timeout)
				return NULL;
			remaining = timeout - elapsed;
		}
		Esp32BtWorkerWait(count, remaining);
	}
}

static ESP32_BT_IRAM void Cancel(struct ble_npl_eventq *queue, struct ble_npl_event *ev)
{
	uintptr_t irq = DisableInterrupt();
	C6Event_t *e = ev->event;
	if (e->pQueue == queue->eventq)
		Remove(e);
	EnableInterrupt(irq);
}

static ESP32_BT_IRAM bool IsQueued(struct ble_npl_event *ev) { return ((C6Event_t *)ev->event)->pQueue != NULL; }
static ESP32_BT_IRAM bool Empty(struct ble_npl_eventq *q) { return ((C6Queue_t *)q->eventq)->pFirst == NULL; }
static ESP32_BT_IRAM void *GetArg(struct ble_npl_event *ev) { return ((C6Event_t *)ev->event)->pArg; }
static ESP32_BT_IRAM void SetArg(struct ble_npl_event *ev, void *arg) { ((C6Event_t *)ev->event)->pArg = arg; }
static ESP32_BT_IRAM void Run(struct ble_npl_event *ev) { ((C6Event_t *)ev->event)->Fn(ev); }
static ESP32_BT_IRAM bool Started(void) { return true; }
static ESP32_BT_IRAM uint32_t Forever(void) { return UINT32_MAX; }
static ESP32_BT_IRAM uint32_t EnterCritical(void)
{
	uintptr_t irq = DisableInterrupt();
	++s_CriticalDepth;
	return irq;
}
static ESP32_BT_IRAM void ExitCritical(uint32_t irq)
{
	if (s_CriticalDepth)
	{
		--s_CriticalDepth;
		EnableInterrupt(irq);
	}
}
static ESP32_BT_IRAM uint8_t IsCritical(void) { return (uint8_t)s_CriticalDepth; }

void Esp32BtBindNplWorker(Esp32BtExt_t *pExt, Esp32BtNpl_t *pNpl)
{
	pExt->_task_create = Esp32BtTaskCreate;
	pExt->_task_delete = Esp32BtTaskDelete;
	pExt->_esp_intr_alloc = Esp32BtC6IrqAlloc;
	pExt->_esp_intr_free = Esp32BtC6IrqFree;
	pNpl->p_ble_npl_os_started = Started;
	pNpl->p_ble_npl_get_current_task_id = Esp32BtCurrentTask;
	pNpl->p_ble_npl_eventq_init = QueueInit;
	pNpl->p_ble_npl_eventq_deinit = QueueDelete;
	pNpl->p_ble_npl_eventq_get = Get;
	pNpl->p_ble_npl_eventq_put = Put;
	pNpl->p_ble_npl_eventq_put_to_front = PutFront;
	pNpl->p_ble_npl_eventq_remove = Cancel;
	pNpl->p_ble_npl_eventq_is_empty = Empty;
	pNpl->p_ble_npl_event_init = EventInit;
	pNpl->p_ble_npl_event_deinit = EventDelete;
	pNpl->p_ble_npl_event_reset = EventReset;
	pNpl->p_ble_npl_event_is_queued = IsQueued;
	pNpl->p_ble_npl_event_get_arg = GetArg;
	pNpl->p_ble_npl_event_set_arg = SetArg;
	pNpl->p_ble_npl_event_run = Run;
	pNpl->p_ble_npl_hw_enter_critical = EnterCritical;
	pNpl->p_ble_npl_hw_exit_critical = ExitCritical;
	pNpl->p_ble_npl_hw_is_in_critical = IsCritical;
	pNpl->p_ble_npl_get_time_forever = Forever;
}

int Esp32BtRegisterNpl(Esp32BtExt_t *pExt, Esp32BtNpl_t *pNpl)
{
	int status;

	if (!pExt || !pNpl)
		return -1;
	pExt->ext_version = 0x20250415U;
	pExt->magic = 0xA5A5A5A5U;
	Esp32BtBindNplWorker(pExt, pNpl);
	status = esp_register_ext_funcs(pExt);
	if (!status)
	{
		status = esp_register_npl_funcs(pNpl);
		if (status)
			esp_unregister_ext_funcs();
	}
	return status;
}
