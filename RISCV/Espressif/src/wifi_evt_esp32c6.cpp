/**-------------------------------------------------------------------------
@file	wifi_evt_esp32c6.cpp

@brief	ESP32-C6 Wi-Fi archive callbacks and foreground event processing.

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

#include <string.h>
#include "cfifo.h"
#include "esp32xx.h"
#include "net/wifi.h"
#include "wifi_osi_esp32c6.h"

// Reading elapsed time does not pull the scheduled callback adapter or a
// Timer device into the application. The station links that adapter when it
// initializes the archive's separate arm/disarm callbacks.
void Esp32WifiTimerProcess(void) __attribute__((weak));
void Esp32WifiTimerCheckStatus(void) __attribute__((weak));
void Esp32WifiNotifyCheckStatus(void) __attribute__((weak));

#define WIFI_SYSTIMER_OP_REG (*(volatile uint32_t *)(ESP32_SYSTIMER_BASE + 0x004UL))
#define WIFI_SYSTIMER_HI_REG (*(volatile uint32_t *)(ESP32_SYSTIMER_BASE + 0x040UL))
#define WIFI_SYSTIMER_LO_REG (*(volatile uint32_t *)(ESP32_SYSTIMER_BASE + 0x044UL))
#define WIFI_SYSTIMER_UPDATE (1UL << 30)
#define WIFI_SYSTIMER_VALID (1UL << 29)

// libpp.a c1f74dcf9151ae21b7a3850b90952796a2806358. These symbols
// and message IDs are private to this pinned archive, not a generic Wi-Fi API.
extern "C" {
extern Esp32WifiOsi_t *g_osi_funcs_p;
extern void *xphyQueue;
extern void *s_wifi_queue;
extern void *pp_task_hdl;
extern void *s_pp_task_create_sem;
extern void *s_pp_task_del_sem;
extern void *g_intr_lock_mux;
extern volatile uint8_t pp_sig_cnt[36];
extern void (*g_net80211_tx_func)(void);
extern void (*g_config_func)(void *);
extern void (*g_timer_func)(void *);
void ppTask(void *);
void ppProcessTxQ(uint8_t Queue);
void ppProcTxDone(bool bSuccess);
void ppRxPkt(void);
void ppResortTxAMPDU(uint8_t Queue);
void ppProcessRxPktHdr(void *pHeader);
void pp_timer_do_process(void *pTimer);
void lmacProcessTxTimeout(void);
void lmacProcessTxComplete(void);
void lmacProcessCollisions_task(void);
void wdevProcessRxSucDataAll(void);
void pm_on_beacon_rx(int A, int B, int C, int D);
void pm_on_tbtt(uint32_t Arg);
void pm_on_tsf_timer(uint32_t Arg);
void pm_on_mac_modem_beacon_miss(uint32_t Arg);
void wdevProcessModemStateRxBeacon(uint32_t Arg);
void wifi_process_bsscolor_collision(void);
void bss_color_clear_collision_detection(void);
void wifi_gpio_debug(int Id, int Value);
void wifi_log(int Level, int Mask, int Count, const char *pFormat, ...);
void pp_default_event_handler(uint32_t Event, uint32_t Arg);
}

typedef struct {
	uint32_t Id;
	uint32_t Arg;
} WifiMessage_t;

// pp_create_task requests 200 entries, each containing two RV32 words.
#define WIFI_MESSAGE_COUNT 200

static_assert(sizeof(WifiMessage_t) == 8, "C6 Wi-Fi message ABI");
static_assert(offsetof(Esp32WifiOsi_t, _wifi_int_disable) == 40, "C6 Wi-Fi lock ABI");
static_assert(offsetof(Esp32WifiOsi_t, _queue_recv) == 116, "C6 Wi-Fi queue ABI");
static_assert(offsetof(Esp32WifiOsi_t, _wifi_delete_queue) == 380, "C6 Wi-Fi queue ABI");

typedef struct {
	hCFifo_t Handle;
	void *pStorage;
} WifiQueue_t;

typedef struct {
	bool Used;
	bool Ready;
} WifiCompletion_t;

#define WIFI_COMPLETION_COUNT 4

alignas(CFifo_t) static uint8_t s_QueueMem[CFIFO_TOTAL_MEMSIZE(WIFI_MESSAGE_COUNT, sizeof(WifiMessage_t))];
static WifiQueue_t s_Queue = { nullptr, s_QueueMem };
static WifiCompletion_t s_Completion[WIFI_COMPLETION_COUNT];
static WifiCompletion_t s_CallerCompletion;
static uint8_t s_CallerHandle;
static bool s_Active;
static bool s_Stop;
static bool s_Dispatch;
static volatile bool s_WorkQueued;

static void WifiRun(uint32_t Event, void *pContext);

int64_t Esp32WifiTime(void)
{
	uint32_t hi;
	uint32_t lo;

	// SystemInit already runs SYSTIMER unit 0 at 16 MHz from the crystal.
	// Capture its count without claiming a Timer device or programming an
	// alarm. A reader in an interrupt can replace the capture, so retry if
	// the high word changed between reads, as in the C3 controller clock.
	WIFI_SYSTIMER_OP_REG = WIFI_SYSTIMER_UPDATE;
	while (!(WIFI_SYSTIMER_OP_REG & WIFI_SYSTIMER_VALID))
	{
	}
	do
	{
		hi = WIFI_SYSTIMER_HI_REG;
		lo = WIFI_SYSTIMER_LO_REG;
	} while (hi != WIFI_SYSTIMER_HI_REG);

	return (((uint64_t)(hi & 0xFFFFFUL) << 32) | lo) >> 4;
}

static bool WifiWaitExpired(uint32_t Wait, int64_t Start)
{
	return Wait == 0 || (Wait != UINT32_MAX &&
		(uint64_t)(g_osi_funcs_p->_esp_timer_get_time() - Start) >= (uint64_t)Wait * 1000U);
}

static void WifiRequestWork(bool bRequest)
{
	if (bRequest && !WifiEvtQue(0, nullptr, WifiRun))
	{
		// The default application status check or the Wi-Fi worker retries
		// after its queue drains. The radio messages remain in this FIFO.
		s_WorkQueued = false;
	}
}

void WifiCheckStatus(void)
{
	uint32_t state;
	bool request = false;

	if (Esp32WifiTimerCheckStatus != nullptr)
	{
		Esp32WifiTimerCheckStatus();
	}
	if (Esp32WifiNotifyCheckStatus != nullptr)
	{
		Esp32WifiNotifyCheckStatus();
	}
	if (!s_Active || !s_Queue.Handle)
	{
		return;
	}
	state = g_osi_funcs_p->_wifi_int_disable(g_intr_lock_mux);
	if (!s_WorkQueued && CFifoUsed(s_Queue.Handle))
	{
		s_WorkQueued = true;
		request = true;
	}
	g_osi_funcs_p->_wifi_int_restore(g_intr_lock_mux, state);
	WifiRequestWork(request);
}

static void WifiRun(uint32_t, void *)
{
	Esp32WifiProcess();
	s_WorkQueued = false;
	WifiCheckStatus();
}

static void *WifiQueueCreate(int Count, int Size)
{
	if (s_Queue.Handle || Count != WIFI_MESSAGE_COUNT || Size != sizeof(WifiMessage_t))
	{
		return nullptr;
	}
	s_Queue.Handle = CFifoInit(s_QueueMem, sizeof(s_QueueMem), sizeof(WifiMessage_t), true);

	// ESP-IDF wifi_static_queue_t starts with the queue handle, followed
	// by its storage pointer. pp_create_task copies that handle to xphyQueue.
	return s_Queue.Handle ? &s_Queue : nullptr;
}

static void WifiQueueDelete(void *pQueue)
{
	if (pQueue == &s_Queue)
	{
		// The station owner has stopped radio producers before deleting it.
		// Keep an already queued WifiRun until the application consumes it.
		s_Queue.Handle = nullptr;
	}
}

static int32_t WifiQueueSend(void *pQueue, void *pMessage, uint32_t Wait)
{
	int64_t start = 0;
	uint32_t state;
	void *slot;
	bool request;

	if (!s_Queue.Handle || pQueue != s_Queue.Handle || !pMessage)
	{
		return 0;
	}
	if (Wait && Wait != UINT32_MAX)
	{
		start = g_osi_funcs_p->_esp_timer_get_time();
	}
	while (1)
	{
		request = false;
		// MAC interrupts and foreground pp_post calls share this producer.
		// Only the eight-byte copy/publication and work reservation are locked.
		state = g_osi_funcs_p->_wifi_int_disable(g_intr_lock_mux);
		slot = CFifoResv(s_Queue.Handle);
		if (slot)
		{
			memcpy(slot, pMessage, sizeof(WifiMessage_t));
			CFifoPut(s_Queue.Handle);
			if (s_Active && !s_WorkQueued)
			{
				s_WorkQueued = true;
				request = true;
			}
		}
		g_osi_funcs_p->_wifi_int_restore(g_intr_lock_mux, state);
		WifiRequestWork(request);
		if (slot)
		{
			return 1;
		}
		if (WifiWaitExpired(Wait, start))
		{
			return 0;
		}
		// Only the foreground sender may wait for queue space. Service Wi-Fi
		// on this owner, never the application's unrelated event handlers.
		Esp32WifiProcess();
	}
}

static int32_t WifiQueueSendIrq(void *pQueue, void *pMessage, void *pWake)
{
	if (pWake)
	{
		*(int32_t *)pWake = 0;
	}

	return WifiQueueSend(pQueue, pMessage, 0);
}

static int32_t WifiQueueReceive(void *pQueue, void *pMessage, uint32_t Wait)
{
	const void *slot;

	// The only consumer is Esp32WifiProcess, which always uses zero wait.
	if (!s_Queue.Handle || pQueue != s_Queue.Handle || !pMessage || Wait)
	{
		return 0;
	}
	slot = CFifoPeek(s_Queue.Handle);
	if (!slot)
	{
		return 0;
	}
	// Copy before releasing the slot. An IRQ producer can then reuse it.
	memcpy(pMessage, slot, sizeof(WifiMessage_t));
	CFifoRelease(s_Queue.Handle, 1);

	return 1;
}

static uint32_t WifiQueueWaiting(void *pQueue)
{
	return s_Queue.Handle && pQueue == s_Queue.Handle ? CFifoUsed(s_Queue.Handle) : 0;
}

static WifiCompletion_t *WifiCompletion(void *pHandle)
{
	unsigned i;

	if (pHandle == &s_CallerCompletion)
	{
		return &s_CallerCompletion;
	}
	for (i = 0; i < WIFI_COMPLETION_COUNT; i++)
	{
		if (pHandle == &s_Completion[i] && s_Completion[i].Used)
		{
			return &s_Completion[i];
		}
	}

	return nullptr;
}

static void *WifiCompletionCreate(uint32_t Max, uint32_t Initial)
{
	unsigned i;

	// The pinned create/stop handshakes request binary completions (1, 0).
	// This is not an implementation of RTOS counting semaphores.
	if (Max != 1 || Initial > 1)
	{
		return nullptr;
	}
	for (i = 0; i < WIFI_COMPLETION_COUNT; i++)
	{
		if (!s_Completion[i].Used)
		{
			s_Completion[i].Used = true;
			s_Completion[i].Ready = Initial != 0;
			return &s_Completion[i];
		}
	}

	return nullptr;
}

static void WifiCompletionDelete(void *pHandle)
{
	WifiCompletion_t *completion = WifiCompletion(pHandle);

	if (completion)
	{
		completion->Used = false;
		completion->Ready = false;
	}
}

static int32_t WifiCompletionGive(void *pHandle)
{
	WifiCompletion_t *completion = WifiCompletion(pHandle);
	bool ready;

	if (!completion)
	{
		return 0;
	}
	// Start, stop and configuration completions are given by this same
	// foreground owner. Interrupts only post radio messages to its FIFO.
	ready = completion->Ready;
	completion->Ready = true;

	return !ready;
}

static int32_t WifiCompletionTake(void *pHandle, uint32_t Wait)
{
	WifiCompletion_t *completion = WifiCompletion(pHandle);
	int64_t start = 0;
	bool ready;

	if (!completion)
	{
		return 0;
	}
	if (Wait && Wait != UINT32_MAX)
	{
		start = g_osi_funcs_p->_esp_timer_get_time();
	}
	while (1)
	{
		ready = completion->Ready;
		completion->Ready = false;
		if (ready)
		{
			return 1;
		}
		if (WifiWaitExpired(Wait, start))
		{
			return 0;
		}
		Esp32WifiProcess();
	}
}

static void *WifiCallerCompletion(void)
{
	return &s_CallerCompletion;
}

static void *WifiCurrentTask(void)
{
	// ieee80211_ioctl uses this identity to recognize calls made while
	// handling a radio message and avoid waiting on its own queue.
	return s_Dispatch ? (void *)&s_Active : &s_CallerHandle;
}

static int32_t WifiMaxPriority(void)
{
	// ESP-IDF v5.5.1 configMAX_PRIORITIES. pp_create_task uses this to
	// request/report priority 23; no scheduler or priority is created here.
	return 25;
}

static int32_t WifiMilliseconds(uint32_t Milliseconds)
{
	// One compatibility tick is one millisecond throughout these callbacks.
	return Milliseconds;
}

static void WifiDelay(uint32_t Ticks)
{
	int64_t start = g_osi_funcs_p->_esp_timer_get_time();

	do
	{
		Esp32WifiProcess();
	} while ((uint64_t)(g_osi_funcs_p->_esp_timer_get_time() - start) < (uint64_t)Ticks * 1000U);
}

bool Esp32WifiEventInit(Esp32WifiOsi_t *pOsi)
{
	unsigned i;

	if (!pOsi || !pOsi->_wifi_int_disable || !pOsi->_wifi_int_restore ||
		s_Active || s_Queue.Handle)
	{
		return false;
	}
	for (i = 0; i < WIFI_COMPLETION_COUNT; i++)
	{
		s_Completion[i] = {};
	}
	s_CallerCompletion = { true, false };
	pOsi->_esp_timer_get_time = Esp32WifiTime;
	pOsi->_semphr_create = WifiCompletionCreate;
	pOsi->_semphr_delete = WifiCompletionDelete;
	pOsi->_semphr_take = WifiCompletionTake;
	pOsi->_semphr_give = WifiCompletionGive;
	pOsi->_wifi_thread_semphr_get = WifiCallerCompletion;
	pOsi->_queue_send = WifiQueueSend;
	pOsi->_queue_send_from_isr = WifiQueueSendIrq;
	pOsi->_queue_send_to_back = WifiQueueSend;
	pOsi->_queue_recv = WifiQueueReceive;
	pOsi->_queue_msg_waiting = WifiQueueWaiting;
	pOsi->_task_create_pinned_to_core = Esp32WifiTaskCreate;
	pOsi->_task_delete = Esp32WifiTaskDelete;
	pOsi->_task_delay = WifiDelay;
	pOsi->_task_ms_to_tick = WifiMilliseconds;
	pOsi->_task_get_current_task = WifiCurrentTask;
	pOsi->_task_get_max_priority = WifiMaxPriority;
	pOsi->_wifi_create_queue = WifiQueueCreate;
	pOsi->_wifi_delete_queue = WifiQueueDelete;

	return true;
}

int32_t Esp32WifiTaskCreate(void *pEntry, const char *, uint32_t,
					   void *, uint32_t, void *pHandle, uint32_t)
{
	void **handle = (void **)pHandle;

	if (pEntry != (void *)ppTask || !handle || s_Active)
	{
		return 0;
	}

	// ppTask has no one-time radio setup. Its only action before receiving
	// messages is to acknowledge creation to pp_create_task.
	s_Stop = false;
	s_Active = true;
	*handle = &s_Active;
	g_osi_funcs_p->_semphr_give(s_pp_task_create_sem);
	WifiCheckStatus();

	return 1;
}

void Esp32WifiTaskDelete(void *pHandle)
{
	if (!pHandle || pHandle == &s_Active)
	{
		s_Active = false;
		s_Stop = false;
	}
}

static void WifiDispatch(const WifiMessage_t *pMsg)
{
	uint32_t state;

	// pp_post updates these same counters from the MAC ISR and foreground.
	// Preserve the archive's lock around this single read/modify/write;
	// the handler itself runs after that lock has been released.
	// Message 13 carries an RX header and is never counted by pp_post.
	if (pMsg->Id < sizeof(pp_sig_cnt) && pMsg->Id != 13)
	{
		state = g_osi_funcs_p->_wifi_int_disable(g_intr_lock_mux);
		pp_sig_cnt[pMsg->Id] = pp_sig_cnt[pMsg->Id] - 1;
		g_osi_funcs_p->_wifi_int_restore(g_intr_lock_mux, state);
	}

	switch (pMsg->Id)
	{
		case 0:
		case 1:
		case 2:
		case 3:
		case 4:
			ppProcessTxQ(pMsg->Id);
			break;
		case 5:
			g_net80211_tx_func();
			break;
		case 6:
			if (g_config_func)
			{
				g_config_func((void *)pMsg->Arg);
			}
			break;
		case 7:
			if (g_timer_func)
			{
				g_timer_func((void *)pMsg->Arg);
			}
			break;
		case 8:
			pp_timer_do_process((void *)pMsg->Arg);
			break;
		case 13:
			ppProcessRxPktHdr((void *)pMsg->Arg);
			break;
		case 14:
			wifi_log(6, 2048, 1, "wifi assert: %d", pMsg->Arg);
			while (1)
			{
			}
			break;
		case 15:
			s_Stop = true;
			break;
		case 16:
			ppProcTxDone(true);
			break;
		case 17:
			ppRxPkt();
			break;
		case 18:
			ppResortTxAMPDU(pMsg->Arg);
			break;
		case 19:
		case 20:
		case 21:
			break;
		case 22:
			lmacProcessTxTimeout();
			wifi_gpio_debug(10, 4);
			break;
		case 23:
			lmacProcessTxComplete();
			break;
		case 24:
			lmacProcessCollisions_task();
			wifi_gpio_debug(10, 4);
			break;
		case 25:
			wdevProcessRxSucDataAll();
			break;
		case 26:
			pm_on_tbtt(pMsg->Arg);
			break;
		case 27:
			pm_on_tsf_timer(pMsg->Arg);
			break;
		case 29:
			pm_on_beacon_rx(0, 0, 0, 1);
			break;
		case 30:
			wifi_process_bsscolor_collision();
			bss_color_clear_collision_detection();
			break;
		case 31:
			pm_on_mac_modem_beacon_miss(pMsg->Arg);
			break;
		case 32:
			wdevProcessModemStateRxBeacon(pMsg->Arg);
			break;
		default:
			pp_default_event_handler(pMsg->Id, pMsg->Arg);
			break;
	}
}

bool Esp32WifiProcess(void)
{
	WifiMessage_t msg;
	uint32_t count;
	uint32_t i;
	bool pending;

	if (Esp32WifiTimerProcess != nullptr)
	{
		Esp32WifiTimerProcess();
	}
	if (!s_Active || s_Dispatch)
	{
		return false;
	}
	s_Dispatch = true;
	count = g_osi_funcs_p->_queue_msg_waiting(xphyQueue);
	if (count > WIFI_MESSAGE_COUNT)
	{
		count = WIFI_MESSAGE_COUNT;
	}
	for (i = 0; i < count; i++)
	{
		if (g_osi_funcs_p->_queue_recv(xphyQueue, &msg, 0) != 1)
		{
			break;
		}
		WifiDispatch(&msg);
	}

	pending = g_osi_funcs_p->_queue_msg_waiting(xphyQueue) != 0;
	if (!pending && s_Stop)
	{
		// ppTask drains messages already queued after the stop request before
		// releasing the queue and acknowledging pp_delete_task.
		if (s_pp_task_del_sem)
		{
			g_osi_funcs_p->_semphr_give(s_pp_task_del_sem);
		}
		g_osi_funcs_p->_wifi_delete_queue(s_wifi_queue);
		pp_task_hdl = nullptr;
		s_wifi_queue = nullptr;
		g_osi_funcs_p->_task_delete(nullptr);
	}

	s_Dispatch = false;

	return pending;
}
