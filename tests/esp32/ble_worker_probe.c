/* SPDX-License-Identifier: MIT */
/* Run after the RF check. FROM_CPU3 exercises the same interrupt matrix
 * and OSI/NPL callbacks as a radio interrupt, without needing a BLE peer. */
#include <stddef.h>
#include "coredev/interrupt.h"
#include "esp32xx_irq.h"
#include "esp32_bt_worker_abi.h"

#if defined(ESP32C3)
#define FROM_CPU3 ESP32_REG32(ESP32_SYSTEM_BASE + 0x34U)
#define FROM_CPU3_SOURCE (0xD4U / sizeof(uint32_t))
static Esp32BtOsi_t s_Osi;
static void *s_Queue;
#elif defined(ESP32C6)
#define FROM_CPU3 ESP32_REG32(ESP32_INTPRI_BASE + 0x9CU)
#define FROM_CPU3_SOURCE (0x64U / sizeof(uint32_t))
static Esp32BtExt_t s_Ext;
static Esp32BtNpl_t s_Npl;
static struct ble_npl_eventq s_Queue;
static struct ble_npl_event s_Event;
#endif

static volatile unsigned s_Received;
static volatile unsigned s_Interrupts;
static volatile bool s_Failed;
static void *s_Worker;

#if defined(ESP32C6)
static void Event(struct ble_npl_event *ev)
{
	if (s_Npl.p_ble_npl_event_get_arg(ev) != &s_Worker)
		s_Failed = true;
}
#endif

static void ProbeIrq(void *arg)
{
#if defined(ESP32C3)
	uint32_t message[2];
	int woken = 0;
#endif

	FROM_CPU3 = 0;
	++s_Interrupts;
	if (arg != &s_Worker || !Esp32BtInRadioIrq())
		s_Failed = true;
#if defined(ESP32C3)
	message[0] = s_Interrupts;
	message[1] = ~message[0];
	if (!s_Osi._queue_send_from_isr(s_Queue, message, &woken))
		s_Failed = true;
#else
	s_Npl.p_ble_npl_eventq_put(&s_Queue, &s_Event);
#endif
}

static void ProbeTask(void *arg)
{
	volatile unsigned marker = 0xBA520000U;
	unsigned i;
#if defined(ESP32C3)
	uint32_t message[2];
#else
	struct ble_npl_event *ev;
#endif

	for (i = 1; i <= 3; i++)
	{
#if defined(ESP32C3)
		if (!s_Osi._queue_recv(s_Queue, message, UINT32_MAX) ||
			message[0] != i || message[1] != ~i)
			s_Failed = true;
#else
		ev = s_Npl.p_ble_npl_eventq_get(&s_Queue, UINT32_MAX);
		if (ev == &s_Event)
			s_Npl.p_ble_npl_event_run(ev);
		else
			s_Failed = true;
#endif
		if (arg != &s_Worker || Esp32BtCurrentTask() != s_Worker ||
			Esp32BtInRadioIrq() || marker != 0xBA520000U + i - 1)
			s_Failed = true;
		++marker;
		s_Received = i;
	}
}

bool Esp32BtWorkerProbe(void)
{
	void *handle = NULL;
	uintptr_t previous;
	uint32_t start;
	unsigned i;
	int result;

	s_Failed = false;
	s_Interrupts = 0;
	s_Received = 0;
	s_Worker = NULL;
	FROM_CPU3 = 0;
	previous = DisableInterrupt();
#if defined(ESP32C3)
	Esp32BtBindOsiWorker(&s_Osi);
	s_Queue = s_Osi._queue_create(5, 8);
	if (!s_Queue)
	{
		EnableInterrupt(previous);
		return false;
	}
	result = s_Osi._interrupt_alloc(0, FROM_CPU3_SOURCE, ProbeIrq, &s_Worker, &handle);
	if (!result)
		s_Failed = !s_Osi._task_create(ProbeTask, "probe", 2048, &s_Worker, 1, &s_Worker, 0);
#else
	Esp32BtBindNplWorker(&s_Ext, &s_Npl);
	s_Npl.p_ble_npl_eventq_init(&s_Queue);
	s_Npl.p_ble_npl_event_init(&s_Event, Event, &s_Worker);
	result = s_Ext._esp_intr_alloc(FROM_CPU3_SOURCE, 0, ProbeIrq, &s_Worker, &handle);
	if (!result)
		s_Failed = !s_Ext._task_create(ProbeTask, "probe", 2048, &s_Worker, 1, &s_Worker, 0);
#endif
	if (!result && !s_Failed)
	{
		Esp32GlobalIrqEnable();
		Esp32BtWorkerPoll();
		for (i = 1; i <= 3 && !s_Failed; i++)
		{
			FROM_CPU3 = 1;
			start = Esp32BtMillis();
			while (s_Received < i && !s_Failed && (uint32_t)(Esp32BtMillis() - start) < 100)
				Esp32BtWorkerPoll();
			if (s_Received != i || s_Interrupts != i)
				s_Failed = true;
		}
	}
	(void)DisableInterrupt();
	FROM_CPU3 = 0;
	if (s_Worker)
		Esp32BtTaskDelete(s_Worker);
#if defined(ESP32C3)
	if (handle && s_Osi._interrupt_free(handle))
		s_Failed = true;
	s_Osi._queue_delete(s_Queue);
#else
	if (handle && s_Ext._esp_intr_free(&handle))
		s_Failed = true;
	s_Npl.p_ble_npl_event_deinit(&s_Event);
	s_Npl.p_ble_npl_eventq_deinit(&s_Queue);
#endif
	EnableInterrupt(previous);
	return result == 0 && !s_Failed;
}
