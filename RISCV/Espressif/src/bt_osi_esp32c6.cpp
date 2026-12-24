/**-------------------------------------------------------------------------
@file	bt_osi_esp32c6.cpp

@brief	ESP32-C6, ESP32-C61 and ESP32-C5 callbacks required by Espressif BLE controller 898f73c.

The archive registers interrupt, memory, event and timer callbacks through
esp_register_ext_funcs and esp_register_npl_funcs. The task creation callback
performs the one-time radio setup. Deferred events run through BtEvtQue().

@author	Hoang Nguyen Hoan
@date	Dec. 14, 2026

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
#include "bluetooth/bt_app.h"
#include "bluetooth/bt_smp.h"
#include "bluetooth/bt_gatt.h"
#include "bluetooth/bt_hci_ctlr.h"
#include "coredev/interrupt.h"
#include "crypto/icrypto.h"
#include "esp32xx.h"
#include "coredev/system_core_clock.h"
#include "system_modem_esp32c6.h"
#include "phy_esp32.h"
#include "interrupt_esp32.h"
#include "bt_phy_esp32.h"
#include "idelay.h"
#include "rng_esp32c6.h"
#include "bt_osi_esp32c6.h"

typedef struct ble_npl_event Event_t;
typedef struct ble_npl_eventq Queue_t;
typedef struct ble_npl_callout Callout_t;

extern "C" {
extern int esp_register_ext_funcs(Esp32BtExt_t *);
extern int esp_register_npl_funcs(Esp32BtNpl_t *);
extern int ble_osi_coex_funcs_register(Esp32BtCoex_t *);
extern int esp_ble_register_bb_funcs(void);
extern int r_ble_controller_init(esp_bt_controller_config_t *);
extern int r_ble_controller_disable(void);
extern int r_ble_controller_deinit(void);
extern void base_stack_disable(void);
extern void base_stack_deinitEnv(void);
extern void sync_stack_deinitEnv(void);
extern void adv_stack_deinitEnv(void);
extern void conn_stack_deinitEnv(void);
extern void r_esp_ble_msys_deinit(void);
extern int base_stack_initEnv(void);
extern int adv_stack_initEnv(void);
extern int sync_stack_initEnv(void);
extern int conn_stack_initEnv(void);
extern int r_esp_ble_msys_init(int, int, int, int, int);
extern int r_esp_ble_ll_set_public_addr(const uint8_t *);
extern int base_stack_enable(void);
extern int r_ble_controller_enable(int);
extern bool r_ble_ll_ctrl_is_inited_check(void);
extern void r_ble_ll_task(void *);
extern void r_ble_phy_init(void);
extern void r_ble_phy_txpwr_set(int);
extern int r_ble_ll_hci_cmd_rx(uint8_t *, void *);
extern int r_ble_ll_hci_acl_rx(struct os_mbuf *, void *);
extern void r_ble_hci_trans_cfg_ll(int (*)(uint8_t *, void *), void *,
								  int (*)(struct os_mbuf *, void *), void *);
extern void r_ble_ll_hci_cmd_proc(Event_t *);
extern uint32_t r_hal_timer_read(void);
extern void bt_bb_v2_init_cmplx(int Print);
int __real_r_ble_hw_encrypt_block(uint8_t *pBlock);
int __wrap_r_ble_hw_encrypt_block(uint8_t *pBlock);
}

#define BT_MAC_SOURCE 4
#define BT_RTC_SOURCE 7

// Fixed block counts cover the pinned one-set configuration, including
// advertising records released and reused between enable commands.
typedef struct {
	uint8_t *pData;
	uint16_t Size;
	uint16_t Count;
	uint32_t Busy;
	uint32_t Offset;
} BtPool_t;

typedef struct {
	Event_t *pEvent;
	ble_npl_event_fn *Handler;
	void *pArg;
	uint32_t Ticket;
	bool Pending;
} LlEvent_t;

typedef struct {
	Esp32BtHandler_t Handler;
	void *pArg;
	int Source;
	int Cpu;
} BtIrq_t;

// Controller 898f73c keeps its alarms on the same queue as radio wakeup.
// Timer 5 is the archive's modem timer. System Core owns its clock.
typedef struct {
	void *pTimer;
	void (*Handler)(void *);
	void *pArg;
	uint32_t Expiry;
	uint32_t Reserved;
	void *pNext;
	void *pPrev;
} LlAlarm_t;

static_assert(sizeof(LlAlarm_t) == 28, "C6 controller timer ABI");
extern "C" int r_hal_timer_set_cb(int Id, LlAlarm_t *pAlarm, void (*Handler)(void *), void *pArg);
extern "C" int r_hal_timer_start_at(LlAlarm_t *pAlarm, uint32_t Expiry);
extern "C" int r_hal_timer_stop(LlAlarm_t *pAlarm);

typedef struct {
	Callout_t *pOwner;
	Queue_t *pQue;
	Event_t Event;
	LlAlarm_t Alarm;
	bool Active;
} LlCallout_t;

// One contiguous DMA window. Keep allocator metadata outside it.
typedef struct {
	uint64_t Block16x32[16 * 32 / 8];
	uint64_t Block32x32[32 * 32 / 8];
	uint64_t Block32x24[32 * 24 / 8];
	uint64_t Block64x32[64 * 32 / 8];
	uint64_t Block128x32[128 * 32 / 8];
	uint64_t Block320x24[320 * 24 / 8];
	uint64_t Block640x4[640 * 4 / 8];
	uint64_t Block1088x2[1088 * 2 / 8];
	uint64_t Block1536x1[1536 * 1 / 8];
	uint64_t Block2112x1[2112 * 1 / 8];
	uint64_t Block2560x1[2560 * 1 / 8];
	uint64_t AesBlock[48 / 8];
} BtRadioMem_t;

static esp_bt_controller_config_t s_Cfg = {
	.config_version = 0x20250606,
	.ble_ll_resolv_list_size = 4,
	.ble_hci_evt_hi_buf_count = 8,
	.ble_hci_evt_lo_buf_count = 4,
	.ble_ll_sync_list_cnt = 1,
	.ble_ll_sync_cnt = 1,
	.ble_ll_rsp_dup_list_count = 8,
	.ble_ll_adv_dup_list_count = 8,
	.ble_ll_sca = 60,
	.ble_ll_scan_phy_number = 2,
	.ble_ll_conn_def_auth_pyld_tmo = 3000,
	.ble_ll_jitter_usecs = 16,
	.ble_ll_sched_max_adv_pdu_usecs = 376,
	.ble_ll_sched_direct_adv_max_usecs = 502,
	.ble_ll_sched_adv_max_usecs = 852,
	.ble_scan_rsp_data_max_len = 255,
	.ble_ll_cfg_num_hci_cmd_pkts = 1,
	.ble_ll_ctrl_proc_timeout_ms = 40000,
	.ble_whitelist_size = 4,
	.ble_hci_evt_buf_size = 257,
	.ble_multi_adv_instances = 1,
	.ble_ext_adv_max_size = 255,
	.ble_scan_classify_filter_enable = 1,
	.csa2_select = 1,
	.scan_backoff_upperlimitmax = 256,
	// Controller 898f73c can lose the last link when stopping the channel
	// assessment timer. The next LE Extended Create Connection returns 0x09.
	.ble_chan_ass_en = 0,
	.vhci_enabled = 1,
	.adv_rsv_cnt = 1,
	.config_magic = 0x5A5AA5A5,
};

static volatile int s_Status;
static bool s_Started;
static bool s_Stopping;
static bool s_ControllerInitialized;
static bool s_ControllerEnabled;
static bool s_BaseEnabled;
static bool s_MsysInitialized;
static unsigned s_StackCount;
static uint32_t s_LastTick;
static uint32_t s_ElapsedMs;
static bool s_PhyEnabled;
static bool s_RamEnabled;
static int32_t s_PoolSize;

static BtRadioMem_t s_RadioRam;
extern const BtHciCtlrMemPool_t __attribute__((weak)) g_BtHciCtlrMemPool = {
	(uint8_t *)&s_RadioRam, sizeof(s_RadioRam)
};

#define BT_POOL(Size, Count) { NULL, Size, Count, 0, offsetof(BtRadioMem_t, Block##Size##x##Count) }

static BtPool_t s_Pool[] = {
	BT_POOL(16, 32),
	BT_POOL(32, 32),
	BT_POOL(32, 24),
	BT_POOL(64, 32),
	BT_POOL(128, 32),
	BT_POOL(320, 24),
	BT_POOL(640, 4),
	BT_POOL(1088, 2),
	BT_POOL(1536, 1),
	BT_POOL(2112, 1),
	BT_POOL(2560, 1),
};

static LlEvent_t s_Event[32];
static uint32_t s_Ticket;
static volatile bool s_Retry;

static BtIrq_t s_Mac = { NULL, NULL, BT_MAC_SOURCE, 16 };
static BtIrq_t s_Rtc = { NULL, NULL, BT_RTC_SOURCE, 17 };

// Link layer, scanner and up to two connections across both roles.
static LlCallout_t s_Callouts[16];

static uint32_t Enter(void);
static void Leave(uint32_t State);
static void *Reserve(size_t Size);
static void Release(void *pData);
static void EventInit(Event_t *pEvt, ble_npl_event_fn *Handler, void *pArg);
static void EventDelete(Event_t *pEvt);
static void EventReset(Event_t *pEvt);
static void EventRemove(Queue_t *pQue, Event_t *pEvt);
static void EventDispatch(uint32_t Ticket, void *pCtx);
static void EventPut(Queue_t *pQue, Event_t *pEvt);
static bool EventQueued(Event_t *pEvt);
static void *EventArg(Event_t *pEvt);
static void EventSetArg(Event_t *pEvt, void *pArg);
static void QueueInit(Queue_t *pQue);
static void QueueDelete(Queue_t *pQue);
static bool QueueEmpty(Queue_t *pQue);
static Event_t *QueueGet(Queue_t *pQue, uint32_t Wait);
static void MacIrq(void);
static void RtcIrq(void);
static int InstallIrq(int Source, int Flags, Esp32BtHandler_t Handler, void *pArg, void **ppHandle);
static void DisableIrq(BtIrq_t *p);
static int FreeIrq(void **ppHandle);
static uint32_t Random(void);
static uint32_t Milliseconds(void);
static uint32_t Identity(uint32_t Value);
static void CalloutExpired(void *pArg);
static void CalloutStop(Callout_t *pCall);
static void CalloutDelete(Callout_t *pCall);
static int CalloutInit(Callout_t *pCall, Queue_t *pQue, ble_npl_event_fn *Handler, void *pArg);
static int CalloutStart(Callout_t *pCall, uint32_t Ticks);
static bool CalloutActive(Callout_t *pCall);
#if defined(ESP32C6)
static void ResetModem(uint8_t Options, uint8_t Start);
#endif
static void CoexStatus(uint32_t Type, uint32_t Status);
static void ControllerAssert(uint32_t Line, const char *pFile, uint32_t A, uint32_t B);
static int StartLinkLayer(void *pEntry, const char *pName, uint32_t Stack, void *pArg,
						  uint32_t Priority, void *pHandle, uint32_t Cpu);
static int ControllerInit(void);

static Esp32BtExt_t s_Ext = {
	.ext_version = 0x20250415,
	._esp_intr_alloc = InstallIrq,
	._esp_intr_free = FreeIrq,
	._malloc = Reserve,
	._free = Release,
	._task_create = StartLinkLayer,
	._osi_assert = ControllerAssert,
	._os_random = Random,
#if defined(ESP32C6)
	._esp_reset_modem = ResetModem,
#endif
	.magic = 0xA5A5A5A5,
};

static Esp32BtNpl_t s_Npl = {
	.p_ble_npl_eventq_init = QueueInit,
	.p_ble_npl_eventq_deinit = QueueDelete,
	.p_ble_npl_eventq_get = QueueGet,
	.p_ble_npl_eventq_put = EventPut,
	.p_ble_npl_eventq_remove = EventRemove,
	.p_ble_npl_eventq_is_empty = QueueEmpty,
	.p_ble_npl_event_init = EventInit,
	.p_ble_npl_event_deinit = EventDelete,
	.p_ble_npl_event_reset = EventReset,
	.p_ble_npl_event_is_queued = EventQueued,
	.p_ble_npl_event_get_arg = EventArg,
	.p_ble_npl_event_set_arg = EventSetArg,
	.p_ble_npl_callout_init = CalloutInit,
	.p_ble_npl_callout_reset = CalloutStart,
	.p_ble_npl_callout_stop = CalloutStop,
	.p_ble_npl_callout_deinit = CalloutDelete,
	.p_ble_npl_callout_mem_reset = CalloutDelete,
	.p_ble_npl_callout_is_active = CalloutActive,
	.p_ble_npl_time_get = Milliseconds,
	.p_ble_npl_time_ms_to_ticks32 = Identity,
	.p_ble_npl_time_ticks_to_ms32 = Identity,
	.p_ble_npl_hw_enter_critical = Enter,
	.p_ble_npl_hw_exit_critical = Leave,
	.p_ble_npl_eventq_put_to_front = EventPut,
};

static Esp32BtCoex_t s_Coex = { 0xFADEBEAD, 0x10006, NULL, NULL, CoexStatus, CoexStatus };

static uint32_t Enter(void)
{
	return DisableInterrupt();
}

static void Leave(uint32_t State)
{
	EnableInterrupt(State);
}

// Controller 898f73c passes key, plaintext and ciphertext in consecutive
// 16-byte fields. LE Encrypt and address resolution use stack buffers.
// Keep modem DMA inside the same static window as the radio packets.
int __wrap_r_ble_hw_encrypt_block(uint8_t *pBlock)
{
	uint32_t state;
	uint8_t *block;
	int res;

	if (!s_RamEnabled || !pBlock)
	{
		return -1;
	}

	state = Enter();
	block = g_BtHciCtlrMemPool.pMem + offsetof(BtRadioMem_t, AesBlock);
	memcpy(block, pBlock, 32);
	res = __real_r_ble_hw_encrypt_block(block);
	if (res == 0)
	{
		memcpy(pBlock + 32, block + 32, 16);
	}
	CryptoSecureWipe(block, sizeof(BtRadioMem_t::AesBlock));
	Leave(state);

	return res;
}

static void *Reserve(size_t Size)
{
	uint32_t state = Enter();
	BtPool_t *p;
	unsigned i;
	unsigned j;
	void *ptr = NULL;

	for (i = 0; i < sizeof(s_Pool) / sizeof(s_Pool[0]) && !ptr; i++)
	{
		p = &s_Pool[i];
		if (Size > p->Size || !Size)
		{
			continue;
		}
		for (j = 0; j < p->Count; j++)
		{
			if (!(p->Busy & (1U << j)))
			{
				p->Busy |= 1U << j;
				ptr = p->pData + j * p->Size;
				break;
			}
		}
	}
	Leave(state);
	if (ptr)
	{
		memset(ptr, 0, Size);
	}
	else
	{
		s_Status = -2;
	}
	return ptr;
}

static void Release(void *pData)
{
	uint32_t state = Enter();
	BtPool_t *p;
	uintptr_t offset;
	unsigned i;

	for (i = 0; i < sizeof(s_Pool) / sizeof(s_Pool[0]); i++)
	{
		p = &s_Pool[i];
		offset = (uintptr_t)pData - (uintptr_t)p->pData;
		if (offset < p->Size * p->Count && offset % p->Size == 0)
		{
			p->Busy &= ~(1U << (offset / p->Size));
			break;
		}
	}
	Leave(state);
}

static void EventInit(Event_t *pEvt, ble_npl_event_fn *Handler, void *pArg)
{
	unsigned i;
	LlEvent_t *slot = NULL;

	for (i = 0; i < sizeof(s_Event) / sizeof(s_Event[0]); i++)
	{
		if (s_Event[i].pEvent == pEvt)
		{
			slot = &s_Event[i];
			break;
		}
		if (!s_Event[i].pEvent && !slot)
		{
			slot = &s_Event[i];
		}
	}
	pEvt->event = slot;
	if (slot)
	{
		*slot = { pEvt, Handler, pArg, 0, false };
	}
	else
	{
		s_Status = -3;
	}
}

static void EventDelete(Event_t *pEvt)
{
	LlEvent_t *p = (LlEvent_t *)pEvt->event;

	if (p)
	{
		p->Ticket = 0;
		p->Pending = false;
		p->pEvent = NULL;
		pEvt->event = NULL;
	}
}

static void EventReset(Event_t *pEvt)
{
	LlEvent_t *p = (LlEvent_t *)pEvt->event;

	if (p)
	{
		p->Ticket = 0;
		p->Pending = false;
	}
}

static void EventRemove(Queue_t *pQue, Event_t *pEvt)
{
	EventReset(pEvt);
}

static void EventDispatch(uint32_t Ticket, void *pCtx)
{
	LlEvent_t *p = (LlEvent_t *)pCtx;
	uint32_t state = Enter();
	bool run = !s_Stopping && p->Ticket == Ticket;

	if (run)
	{
		p->Ticket = 0;
		p->Pending = false;
	}
	Leave(state);
	if (run)
	{
		p->Handler(p->pEvent);
	}
}

static void EventPut(Queue_t *pQue, Event_t *pEvt)
{
	LlEvent_t *p = (LlEvent_t *)pEvt->event;
	uint32_t state;

	// Commands complete synchronously, including the initial HCI Reset.
	if (!p || s_Stopping)
	{
		return;
	}
	if (p->Handler == r_ble_ll_hci_cmd_proc)
	{
		p->Handler(pEvt);
		return;
	}
	state = Enter();
	if (!p->Ticket)
	{
		s_Ticket++;
		if (s_Ticket == 0)
		{
			s_Ticket++;
		}
		p->Ticket = s_Ticket;
		p->Pending = s_Retry || !BtEvtQue(p->Ticket, p, EventDispatch);
		s_Retry = p->Pending;
	}
	Leave(state);
}

// Retry in ticket order after the application has drained the queue.
void Esp32C6OsiCheckStatus(void)
{
	uint32_t state;
	unsigned i;
	LlEvent_t *p;

	while (s_Retry)
	{
		state = Enter();
		p = NULL;
		for (i = 0; i < sizeof(s_Event) / sizeof(s_Event[0]); i++)
		{
			if (s_Event[i].Pending && (!p || (int32_t)(s_Event[i].Ticket - p->Ticket) < 0))
			{
				p = &s_Event[i];
			}
		}
		if (p)
		{
			p->Pending = !BtEvtQue(p->Ticket, p, EventDispatch);
			if (p->Pending)
			{
				Leave(state);
				return;
			}
		}
		else
		{
			s_Retry = false;
		}
		Leave(state);
	}
}

static bool EventQueued(Event_t *pEvt)
{
	LlEvent_t *p = (LlEvent_t *)pEvt->event;

	return p && p->Ticket;
}

static void *EventArg(Event_t *pEvt)
{
	return ((LlEvent_t *)pEvt->event)->pArg;
}

static void EventSetArg(Event_t *pEvt, void *pArg)
{
	((LlEvent_t *)pEvt->event)->pArg = pArg;
}

static void QueueInit(Queue_t *pQue)
{
	pQue->eventq = pQue;
}

static void QueueDelete(Queue_t *pQue)
{
	pQue->eventq = NULL;
}

// The archive flushes pending events on HCI Reset. Invalidate their
// tickets so a stale BtEvtQue entry cannot run a newly posted event.
static bool QueueEmpty(Queue_t *pQue)
{
	unsigned i;

	for (i = 0; i < sizeof(s_Event) / sizeof(s_Event[0]); i++)
	{
		if (s_Event[i].Ticket)
		{
			return false;
		}
	}
	return true;
}

static Event_t *QueueGet(Queue_t *pQue, uint32_t Wait)
{
	unsigned i;

	for (i = 0; i < sizeof(s_Event) / sizeof(s_Event[0]); i++)
	{
		if (s_Event[i].Ticket)
		{
			s_Event[i].Ticket = 0;
			s_Event[i].Pending = false;
			return s_Event[i].pEvent;
		}
	}
	return NULL;
}

static void MacIrq(void)
{
	s_Mac.Handler(s_Mac.pArg);
}

static void RtcIrq(void)
{
	s_Rtc.Handler(s_Rtc.pArg);
}

static int InstallIrq(int Source, int Flags, Esp32BtHandler_t Handler, void *pArg, void **ppHandle)
{
	BtIrq_t *p = Source == BT_MAC_SOURCE ? &s_Mac : &s_Rtc;

	if (p->Source != Source || p->Handler || !Handler || !ppHandle)
	{
		return -1;
	}
	p->Handler = Handler;
	p->pArg = pArg;
	if (!Esp32EnableSourceIrq(Source, p->Cpu, IRQ_PRIO_LOW, p == &s_Mac ? MacIrq : RtcIrq))
	{
		p->Handler = NULL;
		s_Status = -5;
		return -1;
	}
	*ppHandle = p;
	return 0;
}

static void DisableIrq(BtIrq_t *p)
{
	if (p->Handler)
	{
		Esp32DisableSourceIrq(p->Source, p->Cpu);
		p->Handler = NULL;
	}
}

static int FreeIrq(void **ppHandle)
{
	if (!ppHandle || (*ppHandle != &s_Mac && *ppHandle != &s_Rtc))
	{
		return -1;
	}
	DisableIrq((BtIrq_t *)*ppHandle);
	*ppHandle = NULL;
	return 0;
}

static uint32_t Random(void)
{
	uint32_t word = 0;
	unsigned i;

	// ESP-IDF v5.5.1 hw_random.c samples one byte at a time on C6.
	// The LL checks transitions in bits 10..15 of each candidate.
	for (i = 0; i < 4; i++)
	{
		usDelay(16);
		word = (word << 8) | Esp32C6RngByte();
	}
	return word;
}

// The modem counter rolls over before a 32-bit millisecond counter.
// Keep the sub-millisecond ticks across reads and the counter wrap.
static uint32_t Milliseconds(void)
{
	uintptr_t state = DisableInterrupt();
	uint32_t rate = (uint32_t)s_Cfg.rtc_freq / 1000U;
	uint32_t ticks = r_hal_timer_read();
	uint32_t elapsed = (ticks - s_LastTick) / rate;
	uint32_t now;

	s_LastTick += elapsed * rate;
	s_ElapsedMs += elapsed;
	now = s_ElapsedMs;
	EnableInterrupt(state);

	return now;
}

uint32_t BtSmpMsTick(void)
{
	return s_Started ? Milliseconds() : 0;
}

uint32_t BtGattMsTick(void)
{
	return BtSmpMsTick();
}

static uint32_t Identity(uint32_t Value)
{
	return Value;
}

static void CalloutExpired(void *pArg)
{
	LlCallout_t *p = (LlCallout_t *)pArg;

	p->Active = false;
	EventPut(p->pQue, &p->Event);
}

static void CalloutStop(Callout_t *pCall)
{
	uint32_t state = Enter();
	LlCallout_t *p = (LlCallout_t *)pCall->co;

	if (p)
	{
		if (p->Active)
		{
			r_hal_timer_stop(&p->Alarm);
			p->Active = false;
		}
		EventReset(&p->Event);
	}
	Leave(state);
}

static void CalloutDelete(Callout_t *pCall)
{
	uint32_t state = Enter();
	LlCallout_t *p = (LlCallout_t *)pCall->co;

	if (p)
	{
		CalloutStop(pCall);
		EventDelete(&p->Event);
		p->pOwner = NULL;
		pCall->co = NULL;
	}
	Leave(state);
}

static int CalloutInit(Callout_t *pCall, Queue_t *pQue, ble_npl_event_fn *Handler, void *pArg)
{
	LlCallout_t *p = NULL;
	unsigned i;

	for (i = 0; i < sizeof(s_Callouts) / sizeof(s_Callouts[0]); i++)
	{
		if (s_Callouts[i].pOwner == pCall)
		{
			p = &s_Callouts[i];
			pCall->co = p;
			CalloutStop(pCall);
			break;
		}
		if (!s_Callouts[i].pOwner && !p)
		{
			p = &s_Callouts[i];
		}
	}
	pCall->co = p;
	if (!p)
	{
		s_Status = -6;
		return -1;
	}
	p->pOwner = pCall;
	p->pQue = pQue;
	EventInit(&p->Event, Handler, pArg);
	if (!p->Event.event)
	{
		CalloutDelete(pCall);
		return -1;
	}
	return 0;
}

static int CalloutStart(Callout_t *pCall, uint32_t Ticks)
{
	uint32_t state = Enter();
	LlCallout_t *p = (LlCallout_t *)pCall->co;
	uint32_t rate = (uint32_t)s_Cfg.rtc_freq / 1000U;
	uint32_t expiry;
	int res = -1;

	if (p && rate && Ticks <= INT32_MAX / rate)
	{
		CalloutStop(pCall);
		// Bind after controller initialization, when the timer exists.
		if (r_hal_timer_set_cb(5, &p->Alarm, CalloutExpired, p) == 0)
		{
			expiry = r_hal_timer_read() + (Ticks ? Ticks : 1U) * rate;
			res = r_hal_timer_start_at(&p->Alarm, expiry);
			p->Active = res == 0;
		}
	}
	Leave(state);
	return res;
}

static bool CalloutActive(Callout_t *pCall)
{
	LlCallout_t *p = (LlCallout_t *)pCall->co;

	return p && p->Active;
}

#if defined(ESP32C6)
static void ResetModem(uint8_t Options, uint8_t Start)
{
	if (Options == 5 && Start)
	{
		Esp32C6ModemReset(false);
	}
}
#endif

static void CoexStatus(uint32_t Type, uint32_t Status)
{
	// No Wi-Fi coexistence client.
}

static void ControllerAssert(uint32_t Line, const char *pFile, uint32_t A, uint32_t B)
{
	s_Status = -(int)Line;
	__builtin_trap();
}

// Replace the pinned archive's LL entry with its one-time PHY and HCI
// setup. No stack, task handle or controller loop is created.
static int StartLinkLayer(void *pEntry, const char *pName, uint32_t Stack, void *pArg,
						  uint32_t Priority, void *pHandle, uint32_t Cpu)
{
	if (pEntry != (void *)r_ble_ll_task || s_Status)
	{
		return -1;
	}
	r_ble_phy_init();
	r_ble_phy_txpwr_set(s_Cfg.ble_ll_tx_pwr_dbm);
	r_ble_hci_trans_cfg_ll(r_ble_ll_hci_cmd_rx, NULL, r_ble_ll_hci_acl_rx, NULL);
	s_Started = true;
	return 0;
}

int32_t BtHciCtlrMemPoolSizeNeeded(void)
{
	return s_PoolSize;
}

static int ControllerInit(void)
{
	const uint32_t timerHz = 100000U;
	uint8_t addr[6];
	uint32_t sample;
	uint8_t *mem = g_BtHciCtlrMemPool.pMem;
	unsigned i;
	int res;

	s_Stopping = false;
	s_PoolSize = sizeof(BtRadioMem_t);
	if (!mem || ((uintptr_t)mem & 7U) || g_BtHciCtlrMemPool.Size < sizeof(BtRadioMem_t))
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_MEM_POOL, s_PoolSize);
		return -18;
	}

	if (!Esp32BtPhyEnable())
	{
		return -8;
	}
	s_PhyEnabled = true;
	res = Esp32BtPhyCalibrate();
	// The C6 calibrates on its own modem clocks, which are released here.
	Esp32C6ModemCalibrationEnd();
	if (res)
	{
		return res;
	}
	// ESP-IDF v5.5.1 esp_btbb_enable
	bt_bb_v2_init_cmplx(0);
	// The controller retries indefinitely if the RNG is stopped.
	sample = Random();
	if (sample == Random() && sample == Random())
	{
		return -7;
	}
#if defined(ESP32C6)
	s_Cfg.version_num = Esp32C6Revision();
#endif
	s_Cfg.main_xtal_freq = rtc_clk_xtal_freq_get();
	s_Cfg.cpu_freq_mhz = SystemCoreClockGet() / 1000000U;
	// Reset BTMAC, APB, modem security and BLE timer.
	Esp32C6ModemReset(true);
	s_Cfg.rtc_freq = SystemPeriphClockSet(ESP32_PCLK_MODEM_TIMER, timerHz);
	if (s_Cfg.rtc_freq != timerHz || !s_Cfg.cpu_freq_mhz || !s_Cfg.main_xtal_freq)
	{
		return -9;
	}
	if (!Esp32C6ModemRamEnable((uintptr_t)mem, sizeof(BtRadioMem_t)))
	{
		return -16;
	}
	s_RamEnabled = true;
	for (i = 0; i < sizeof(s_Pool) / sizeof(s_Pool[0]); i++)
	{
		s_Pool[i].pData = mem + s_Pool[i].Offset;
	}
	if (esp_register_ext_funcs(&s_Ext) || esp_register_npl_funcs(&s_Npl) ||
		ble_osi_coex_funcs_register(&s_Coex) || esp_ble_register_bb_funcs())
	{
		return -10;
	}
	res = r_ble_controller_init(&s_Cfg);
	s_ControllerInitialized = res == 0;
	if (res || s_Status || !r_ble_ll_ctrl_is_inited_check())
	{
		return res ? res : -11;
	}
	if (base_stack_initEnv())
	{
		return -12;
	}
	s_StackCount = 1;
	if (sync_stack_initEnv())
	{
		return -12;
	}
	s_StackCount = 2;
	if (adv_stack_initEnv())
	{
		return -12;
	}
	s_StackCount = 3;
	if (conn_stack_initEnv())
	{
		return -12;
	}
	s_StackCount = 4;
	if (r_esp_ble_msys_init(128, 320, 12, 8, 0))
	{
		return -13;
	}
	s_MsysInitialized = true;
	Esp32BtPhyAddress(addr);
	if (r_esp_ble_ll_set_public_addr(addr) || base_stack_enable())
	{
		return -14;
	}
	s_BaseEnabled = true;
	res = r_ble_controller_enable(1);
	s_ControllerEnabled = res == 0;
	if (res || !s_Started || !s_Mac.Handler || !s_Rtc.Handler)
	{
		return res ? res : -15;
	}
	return 0;
}

// Stop controller hardware and timers while the modem clock and DMA window
// are still held. Only stages acquired by this port may be released.
void Esp32C6OsiAbort(void)
{
	unsigned i;
	uint32_t state = Enter();
	int res;

	s_Stopping = true;
	for (i = 0; i < sizeof(s_Event) / sizeof(s_Event[0]); i++)
	{
		s_Event[i].Ticket = 0;
		s_Event[i].Pending = false;
	}
	s_Retry = false;

	for (i = 0; i < sizeof(s_Callouts) / sizeof(s_Callouts[0]); i++)
	{
		if (s_Callouts[i].pOwner)
		{
			CalloutStop(s_Callouts[i].pOwner);
		}
	}
	if (s_ControllerEnabled)
	{
		res = r_ble_controller_disable();
		if (res)
		{
			// Preserve clock and RAM ownership if the radio did not stop.
			s_Status = res;
			BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CTLR_ENABLE, res);
			Leave(state);
			return;
		}
		s_ControllerEnabled = false;
	}
	if (s_BaseEnabled)
	{
		base_stack_disable();
		s_BaseEnabled = false;
	}
	if (s_MsysInitialized)
	{
		r_esp_ble_msys_deinit();
		s_MsysInitialized = false;
	}
	if (s_StackCount >= 4)
	{
		conn_stack_deinitEnv();
	}
	if (s_StackCount >= 3)
	{
		adv_stack_deinitEnv();
	}
	if (s_StackCount >= 2)
	{
		sync_stack_deinitEnv();
	}
	if (s_StackCount >= 1)
	{
		base_stack_deinitEnv();
	}
	s_StackCount = 0;
	if (s_ControllerInitialized)
	{
		r_ble_controller_deinit();
		s_ControllerInitialized = false;
	}
	memset(s_Callouts, 0, sizeof(s_Callouts));
	DisableIrq(&s_Mac);
	DisableIrq(&s_Rtc);
	s_Started = false;
	if (!s_Status)
	{
		s_Status = -17;
	}
	Leave(state);
	if (s_RamEnabled)
	{
		Esp32C6ModemRamDisable();
		s_RamEnabled = false;
	}
	if (s_PhyEnabled)
	{
		Esp32BtPhyDisable();
		s_PhyEnabled = false;
	}
}

int Esp32C6OsiInit(uint8_t Links, uint8_t Buffers, uint16_t DataLen, int8_t Power)
{
	int res;

	if (!s_ControllerInitialized && r_ble_ll_ctrl_is_inited_check())
	{
		return -19;
	}
	if (!s_Started && !s_Status)
	{
		s_Cfg.nimble_max_connections = Links;
		// The controller queues the release of unreserved connection records.
		// Keep each configured slot available for reuse at disconnect.
		s_Cfg.conn_rsv_cnt = Links;
		s_Cfg.ble_acl_buf_count = Buffers;
		s_Cfg.ble_acl_buf_size = DataLen + 4U;
		s_Cfg.ble_ll_tx_pwr_dbm = Power;
		res = ControllerInit();
		if (res || s_Status)
		{
			if (!s_Status)
			{
				s_Status = res;
			}
			Esp32C6OsiAbort();
		}
	}
	return s_Status;
}
