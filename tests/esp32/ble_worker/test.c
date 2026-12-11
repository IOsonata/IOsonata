/* SPDX-License-Identifier: MIT */
#include <stdbool.h>
#include <stddef.h>
#include "app_evt_handler.h"
#include "esp32xx_irq.h"
#include "esp32_bt_worker_abi.h"

#if defined(ESP32C3)
#define SOFT_SOURCE 53
#define SOFT_REG (ESP32_SYSTEM_BASE + 0x34U)
static Esp32BtOsi_t s_Osi;
Esp32BtOsi_t *r_osi_funcs_p;
int g_bt_plf_log_level;
int ets_printf(const char *fmt, ...) { (void)fmt; return 0; }
#else
#define SOFT_SOURCE 25
#define SOFT_REG 0x600C509CU
static Esp32BtExt_t s_Ext;
static Esp32BtNpl_t s_Npl;
extern Esp32BtExt_t *r_ext_funcs_p;
extern Esp32BtNpl_t *r_npl_funcs;
int printf(const char *fmt, ...) { (void)fmt; return 0; }
#endif

extern bool Esp32BtWorkerProbe(void);

static struct {
	uint32_t Address;
	uint32_t Value;
} s_Registers[256];
static unsigned s_NbRegisters;
static Esp32IrqHandler s_Handler[32];
static uintptr_t s_Mie;
static uint32_t s_Ms;
static unsigned s_Passes;
static unsigned s_Wakes;
static bool s_Refuse;
static AppEvtHandler_t s_HandlerQueued;

__attribute__((noreturn)) static void Finish(unsigned result)
{
	register unsigned code __asm("a0") = result;
	register unsigned call __asm("a7") = 93;
	__asm volatile("ecall" : "+r"(code) : "r"(call) : "memory");
	__builtin_unreachable();
}
#define CHECK(x) do { if (!(x)) Finish(__LINE__ % 250U + 1U); } while (0)

volatile uint32_t *TestReg(uint32_t address)
{
	unsigned i;
	for (i = 0; i < s_NbRegisters; i++)
		if (s_Registers[i].Address == address)
			break;
	if (i == s_NbRegisters)
	{
		CHECK(i < 256);
		s_Registers[s_NbRegisters++].Address = address;
	}
	if (address == ESP32_SYSTIMER_BASE + 4 && s_Registers[i].Value == (1U << 30))
		s_Registers[i].Value |= 1U << 29;
	if (address == ESP32_SYSTIMER_BASE + 0x44U)
		s_Registers[i].Value = (++s_Ms) * 16000U;
	return &s_Registers[i].Value;
}

uintptr_t DisableInterrupt(void)
{
	uintptr_t prev = s_Mie;
	uint32_t cpu;
	s_Mie = 0;
	if (prev && ESP32_REG32(SOFT_REG))
	{
		cpu = ESP32_INTMTX_SOURCE_MAP_REG(SOFT_SOURCE);
		if (cpu < 32 && s_Handler[cpu] && (ESP32_CPU_INT_ENABLE_REG & (1UL << cpu)))
			s_Handler[cpu]();
	}
	return prev;
}
void EnableInterrupt(uintptr_t state) { s_Mie = state; }
void Esp32GlobalIrqEnable(void) { s_Mie = 8; }
void Esp32C3SetCpuIrqHandler(uint32_t cpu, Esp32IrqHandler fn) { s_Handler[cpu] = fn; }
void Esp32C3ClearCpuIrqHandler(uint32_t cpu) { s_Handler[cpu] = NULL; }

bool AppEvtHandlerQue(uint32_t event, void *ctx, AppEvtHandler_t handler)
{
	(void)event;
	(void)ctx;
	if (s_Refuse)
		return false;
	s_HandlerQueued = handler;
	return true;
}

static void TimeoutTask(void *arg)
{
	volatile uint32_t local = 0x1234ABCDU;
	uint32_t count = Esp32BtWakeCount();
	(void)arg;
	++s_Passes;
	Esp32BtWorkerWake();
	Esp32BtWorkerWait(count, UINT32_MAX);
	CHECK(local == 0x1234ABCDU);
	++s_Passes;
	Esp32BtWorkerWait(Esp32BtWakeCount(), 6);
	++s_Passes;
	Esp32BtTaskYield();
	CHECK(local == 0x1234ABCDU);
	++s_Passes;
}

static void Irq(void *arg)
{
	CHECK(arg == &s_Wakes && Esp32BtInRadioIrq());
	++s_Wakes;
	Esp32BtWorkerPoll();
}

static void VerifyBindings(void)
{
	void *h = NULL;
	void *other = NULL;
	uint32_t cpu;

	s_Mie = 0;
	ESP32_INTMTX_SOURCE_MAP_REG(1) = 24;
#if defined(ESP32C3)
	CHECK(Esp32BtRegisterOsi(&s_Osi) == 0 && r_osi_funcs_p == &s_Osi);
	CHECK(s_Osi._interrupt_alloc(0, 8, Irq, &s_Wakes, &h) == 0);
	CHECK(s_Osi._interrupt_alloc(0, 8, Irq, &s_Wakes, &other) != 0);
	cpu = ESP32_INTMTX_SOURCE_MAP_REG(8);
	CHECK(s_Osi._interrupt_disable(h) == 0 && s_Handler[cpu] == NULL);
	CHECK(s_Osi._interrupt_enable(h) == 0);
#else
	CHECK(Esp32BtRegisterNpl(&s_Ext, &s_Npl) == 0);
	CHECK(r_ext_funcs_p == &s_Ext && r_npl_funcs == &s_Npl);
	CHECK(s_Ext._esp_intr_alloc(9, (1 << 11) | (1 << 3), Irq, &s_Wakes, &h) == 0);
	CHECK(!(ESP32_CPU_INT_ENABLE_REG & (1UL << 25)));
	CHECK(Esp32BtIrqEnable(h) == 0);
	CHECK(s_Ext._esp_intr_alloc(9, 0, Irq, &s_Wakes, &other) != 0);
	cpu = ESP32_INTMTX_SOURCE_MAP_REG(9);
#endif
	CHECK(!s_Mie && cpu == 25 && s_Handler[cpu]);
	CHECK(ESP32_INTMTX_SOURCE_MAP_REG(1) == 24 && ESP32_CPU_INT_PRI_REG(cpu) == 3);
	s_Handler[cpu]();
	CHECK(s_Wakes == 1 && !Esp32BtInRadioIrq());
#if defined(ESP32C3)
	CHECK(s_Osi._interrupt_free(h) == 0);
#else
	CHECK(s_Ext._esp_intr_free(&h) == 0 && !h);
#endif
	CHECK(!s_Handler[cpu] && !s_Mie);
}

#if defined(ESP32C3)
static void VerifyQueue(void)
{
	void *q = s_Osi._queue_create(2, sizeof(uint32_t));
	void *sem = s_Osi._semphr_create(2, 0);
	void *mutex = s_Osi._mutex_create();
	uint32_t one = 1;
	uint32_t two = 2;
	uint32_t out;
	int woken = 0;

	CHECK(q && sem && mutex);
	CHECK(s_Osi._queue_send(q, &one, 0));
	CHECK(s_Osi._queue_send_from_isr(q, &two, &woken));
	CHECK(!s_Osi._queue_send(q, &one, 0));
	CHECK(s_Osi._queue_recv_from_isr(q, &out, &woken) && out == one);
	CHECK(s_Osi._queue_recv(q, &out, 0) && out == two);
	CHECK(!s_Osi._semphr_take(sem, 2));
	CHECK(s_Osi._semphr_give_from_isr(sem, &woken));
	CHECK(s_Osi._semphr_take(sem, 0));
	CHECK(s_Osi._mutex_lock(mutex) && s_Osi._mutex_unlock(mutex));
	CHECK(!s_Osi._mutex_unlock(mutex));
	s_Osi._global_intr_disable();
	s_Osi._global_intr_disable();
	CHECK(!s_Osi._semphr_take(sem, UINT32_MAX));
	s_Osi._global_intr_restore();
	CHECK(!s_Mie);
	s_Osi._global_intr_restore();
	CHECK(s_Mie);
	s_Osi._queue_delete(q);
	s_Osi._semphr_delete(sem);
	s_Osi._mutex_delete(mutex);
}
#else
static void VerifyQueue(void)
{
	struct ble_npl_eventq q = {0};
	struct ble_npl_event a = {0};
	struct ble_npl_event b = {0};
	uint32_t first;
	uint32_t second;

	s_Npl.p_ble_npl_eventq_init(&q);
	s_Npl.p_ble_npl_event_init(&a, NULL, &a);
	s_Npl.p_ble_npl_event_init(&b, NULL, &b);
	s_Npl.p_ble_npl_eventq_put(&q, &a);
	s_Npl.p_ble_npl_eventq_put_to_front(&q, &b);
	s_Npl.p_ble_npl_eventq_put(&q, &b);
	CHECK(s_Npl.p_ble_npl_eventq_get(&q, 0) == &b);
	s_Npl.p_ble_npl_eventq_remove(&q, &a);
	CHECK(!s_Npl.p_ble_npl_event_is_queued(&a));
	CHECK(s_Npl.p_ble_npl_eventq_is_empty(&q));
	CHECK(!s_Npl.p_ble_npl_eventq_get(&q, 2));
	first = s_Npl.p_ble_npl_hw_enter_critical();
	second = s_Npl.p_ble_npl_hw_enter_critical();
	CHECK(s_Npl.p_ble_npl_hw_is_in_critical() == 2);
	CHECK(!s_Npl.p_ble_npl_eventq_get(&q, UINT32_MAX));
	s_Npl.p_ble_npl_hw_exit_critical(second);
	CHECK(!s_Mie);
	s_Npl.p_ble_npl_hw_exit_critical(first);
	CHECK(s_Mie && !s_Npl.p_ble_npl_hw_is_in_critical());
	s_Npl.p_ble_npl_event_deinit(&a);
	s_Npl.p_ble_npl_event_deinit(&b);
	s_Npl.p_ble_npl_eventq_deinit(&q);
}
#endif

static unsigned s_IdlePass;
static unsigned s_EmptyChecks;
static unsigned s_WfiCount;

static void ClearSoftIrq(void *arg)
{
	(void)arg;
	CHECK(Esp32BtInRadioIrq());
	ESP32_REG32(SOFT_REG) = 0;
}

bool AppEvtHandlerExec(void)
{
	return false;
}

bool AppEvtHandlerPending(void)
{
	/* Raise an IRQ just before AppRun enters AppWait. It will be serviced
	 * at the next DisableInterrupt. AppWait must then skip WFI. */
	if (s_IdlePass == 1 && s_Mie && ++s_EmptyChecks == 2)
		ESP32_REG32(SOFT_REG) = 1;
	return false;
}

void TestWfi(void)
{
	CHECK(s_IdlePass == 2 && !s_Mie && !s_WfiCount);
	++s_WfiCount;
	/* A locally enabled pending source wakes WFI with MIE clear. */
	ESP32_REG32(SOFT_REG) = 1;
}

static void IdleTask(void *arg)
{
	(void)arg;
	s_IdlePass = 1;
	Esp32BtWorkerWait(Esp32BtWakeCount(), UINT32_MAX);
	CHECK(s_EmptyChecks == 2 && !s_WfiCount);
	s_IdlePass = 2;
	Esp32BtWorkerWait(Esp32BtWakeCount(), UINT32_MAX);
	CHECK(s_WfiCount == 1 && s_Mie && !Esp32BtInRadioIrq());
	Finish(0);
}

void _start(void)
{
	void *worker;
	unsigned i;

	VerifyBindings();
	s_Refuse = true;
	CHECK(Esp32BtWorkerProbe());
	CHECK(!s_Mie);
	CHECK(Esp32BtWorkerProbe());
	CHECK(!Esp32BtWorkerPending());
	CHECK(!Esp32BtTaskCreate(TimeoutTask, NULL, 8192, NULL, 0, NULL, 0));
	CHECK(Esp32BtTaskCreate(TimeoutTask, NULL, 4096, NULL, 0, &worker, 0));
	CHECK(!Esp32BtTaskCreate(TimeoutTask, NULL, 2048, NULL, 0, NULL, 0));
	Esp32BtWorkerPoll();
	CHECK(s_Passes == 0);
	Esp32GlobalIrqEnable();
	Esp32BtWorkerPoll();
	CHECK(s_Passes == 2 && Esp32BtWorkerPending());
	s_Refuse = false;
	for (i = 0; i < 12 && s_Passes == 2; i++)
		Esp32BtWorkerPoll();
	CHECK(s_Passes == 3 && s_HandlerQueued);
	s_HandlerQueued(0, NULL);
	CHECK(s_Passes == 4 && !Esp32BtWorkerPending());
	VerifyQueue();
	s_Refuse = true;
#if defined(ESP32C3)
	CHECK(s_Osi._interrupt_alloc(0, SOFT_SOURCE, ClearSoftIrq, NULL, &worker) == 0);
#else
	CHECK(s_Ext._esp_intr_alloc(SOFT_SOURCE, 0, ClearSoftIrq, NULL, &worker) == 0);
#endif
	CHECK(Esp32BtTaskCreate(IdleTask, NULL, 4096, NULL, 0, NULL, 0));
	AppRun();
	Finish(1);
}
