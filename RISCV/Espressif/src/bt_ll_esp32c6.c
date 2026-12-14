/* SPDX-License-Identifier: MIT */
/* ESP32-C6, controller 898f73c. Cold start for the HCI broadcaster. */
#include <string.h>
#include "bluetooth/bt_app.h"
#include "coredev/interrupt.h"
#include "esp32xx.h"
#include "esp32xx_irq.h"
#include "esp32_bt_phy.h"
#include "idelay.h"
#include "bt_ll_esp32c6.h"

typedef struct ble_npl_event Event_t;
typedef struct ble_npl_eventq Queue_t;
typedef struct ble_npl_callout Callout_t;
struct os_mbuf;

extern int esp_register_ext_funcs(Esp32BtExt_t *);
extern int esp_register_npl_funcs(Esp32BtNpl_t *);
extern int ble_osi_coex_funcs_register(Esp32BtCoex_t *);
extern int esp_ble_register_bb_funcs(void);
extern int r_ble_controller_init(esp_bt_controller_config_t *);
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

#define REG32(Addr) (*(volatile uint32_t *)(Addr))
#define MODEM_RESET REG32(0x600A9810U)
#define MODEM_LP_TIMER REG32(0x600AF004U)
#define MODEM_LP_CLOCK REG32(0x600AF018U)
#define BT_MAC_SOURCE 4
#define BT_RTC_SOURCE 7

static esp_bt_controller_config_t s_Cfg = {
	.config_version = 0x20250606,
	.ble_ll_resolv_list_size = 4,
	.ble_hci_evt_hi_buf_count = 8,
	.ble_hci_evt_lo_buf_count = 4,
	.ble_ll_sync_list_cnt = 1,
	.ble_ll_sync_cnt = 1,
	.ble_ll_rsp_dup_list_count = 8,
	.ble_ll_adv_dup_list_count = 8,
	.rtc_freq = 100000,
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
	.nimble_max_connections = 1,
	.ble_whitelist_size = 4,
	.ble_acl_buf_size = 255,
	.ble_acl_buf_count = 4,
	.ble_hci_evt_buf_size = 257,
	.ble_multi_adv_instances = 1,
	.ble_ext_adv_max_size = 255,
	.ble_scan_classify_filter_enable = 1,
	.main_xtal_freq = 40,
	.cpu_freq_mhz = 160,
	.csa2_select = 1,
	.scan_backoff_upperlimitmax = 256,
	.ble_chan_ass_en = 1,
	.vhci_enabled = 1,
	.adv_rsv_cnt = 1,
	.conn_rsv_cnt = 1,
	.config_magic = 0x5A5AA5A5,
};

static volatile int s_Status;
static bool s_Started;

static uint32_t Enter(void)
{
	return DisableInterrupt();
}

static void Leave(uint32_t State)
{
	EnableInterrupt(State);
}

/* Fixed block counts cover the pinned one-set configuration, including
 * advertising records released and reused between enable commands. */
typedef struct {
	uint8_t *pData;
	uint16_t Size;
	uint16_t Count;
	uint32_t Busy;
} BtPool_t;

#define BT_POOL(Size, Count) { (uint8_t *)(uint64_t[(Count) * (Size) / 8]){ 0 }, Size, Count, 0 }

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

typedef struct {
	Event_t *pEvent;
	ble_npl_event_fn *Handler;
	void *pArg;
	uint32_t Ticket;
} LlEvent_t;

static LlEvent_t s_Event[32];
static uint32_t s_Ticket;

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
		*slot = (LlEvent_t){ pEvt, Handler, pArg, 0 };
	}
	else
	{
		s_Status = -3;
	}
}

static void EventDelete(Event_t *pEvt)
{
	LlEvent_t *p = pEvt->event;

	if (p)
	{
		p->Ticket = 0;
		p->pEvent = NULL;
		pEvt->event = NULL;
	}
}

static void EventReset(Event_t *pEvt)
{
	LlEvent_t *p = pEvt->event;

	if (p)
	{
		p->Ticket = 0;
	}
}

static void EventRemove(Queue_t *pQue, Event_t *pEvt)
{
	EventReset(pEvt);
}

static void EventDispatch(uint32_t Ticket, void *pCtx)
{
	LlEvent_t *p = pCtx;
	uint32_t state = Enter();
	bool run = p->Ticket == Ticket;

	if (run)
	{
		p->Ticket = 0;
	}
	Leave(state);
	if (run)
	{
		p->Handler(p->pEvent);
	}
}

static void EventPut(Queue_t *pQue, Event_t *pEvt)
{
	LlEvent_t *p = pEvt->event;
	uint32_t state;

	/* Only the foreground HCI write posts this event. The generic H4
	 * command waits for its response even before AppRun starts. */
	if (!p)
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
		if (++s_Ticket == 0)
		{
			s_Ticket++;
		}
		p->Ticket = s_Ticket;
		if (!BtEvtQue(p->Ticket, p, EventDispatch))
		{
			p->Ticket = 0;
			s_Status = -4;
		}
	}
	Leave(state);
}

static bool EventQueued(Event_t *pEvt)
{
	LlEvent_t *p = pEvt->event;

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

/* The archive flushes pending events on HCI Reset. Invalidate their
 * tickets so a stale BtEvtQue entry cannot run a newly posted event. */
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
			return s_Event[i].pEvent;
		}
	}
	return NULL;
}

typedef struct {
	Esp32BtHandler_t Handler;
	void *pArg;
	int Source;
	int Cpu;
} BtIrq_t;

static BtIrq_t s_Mac = { NULL, NULL, BT_MAC_SOURCE, 16 };
static BtIrq_t s_Rtc = { NULL, NULL, BT_RTC_SOURCE, 17 };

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
	if (!Esp32EnableSourceIrq(Source, p->Cpu, 2, p == &s_Mac ? MacIrq : RtcIrq))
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
	DisableIrq(*ppHandle);
	*ppHandle = NULL;
	return 0;
}

static uint32_t Random(void)
{
	uint32_t word = 0;
	unsigned i;

	/* ESP-IDF v5.5.1 hw_random.c samples one byte at a time on C6.
	 * The LL checks transitions in bits 10..15 of each candidate. */
	for (i = 0; i < 4; i++)
	{
		usDelay(16);
		word = (word << 8) | (REG32(ESP32_LPPERI_BASE + 8) & 0xFFU);
	}
	return word;
}

static uint32_t Milliseconds(void)
{
	return r_hal_timer_read() / 100;
}

static uint32_t Identity(uint32_t Value)
{
	return Value;
}

/* The broadcaster initializes and cancels inactive callouts at reset.
 * Reject modes that require software timeouts. */
static int CalloutInit(Callout_t *pCall, Queue_t *pQue, ble_npl_event_fn *Handler, void *pArg)
{
	pCall->co = NULL;
	return 0;
}

static void CalloutStop(Callout_t *pCall)
{
	pCall->co = NULL;
}

static int CalloutStart(Callout_t *pCall, uint32_t Ticks)
{
	s_Status = -6;
	return -1;
}

static bool CalloutActive(Callout_t *pCall)
{
	return false;
}

static void ResetModem(uint8_t Options, uint8_t Start)
{
	const uint32_t mask = (1U << 16) | (1U << 18);

	if (Options == 5 && Start)
	{
		MODEM_RESET |= mask;
		MODEM_RESET &= ~mask;
	}
}

static void CoexStatus(uint32_t Type, uint32_t Status)
{
	/* No Wi-Fi coexistence client. */
}

static void ControllerAssert(uint32_t Line, const char *pFile, uint32_t A, uint32_t B)
{
	s_Status = -(int)Line;
	__builtin_trap();
}

/* Replace the pinned archive's LL entry with its one-time PHY and HCI
 * setup. No stack, task handle or controller loop is created. */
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

static Esp32BtExt_t s_Ext = {
	.ext_version = 0x20250415,
	._esp_intr_alloc = InstallIrq,
	._esp_intr_free = FreeIrq,
	._malloc = Reserve,
	._free = Release,
	._task_create = StartLinkLayer,
	._osi_assert = ControllerAssert,
	._os_random = Random,
	._esp_reset_modem = ResetModem,
	.magic = 0xA5A5A5A5,
};

static Esp32BtNpl_t s_Npl = {
	.p_ble_npl_eventq_init = QueueInit,
	.p_ble_npl_eventq_get = QueueGet,
	.p_ble_npl_eventq_put = EventPut,
	.p_ble_npl_eventq_put_to_front = EventPut,
	.p_ble_npl_eventq_remove = EventRemove,
	.p_ble_npl_eventq_is_empty = QueueEmpty,
	.p_ble_npl_event_init = EventInit,
	.p_ble_npl_event_reset = EventReset,
	.p_ble_npl_event_deinit = EventDelete,
	.p_ble_npl_event_is_queued = EventQueued,
	.p_ble_npl_event_get_arg = EventArg,
	.p_ble_npl_event_set_arg = EventSetArg,
	.p_ble_npl_callout_init = CalloutInit,
	.p_ble_npl_callout_reset = CalloutStart,
	.p_ble_npl_callout_stop = CalloutStop,
	.p_ble_npl_callout_mem_reset = CalloutStop,
	.p_ble_npl_callout_is_active = CalloutActive,
	.p_ble_npl_time_get = Milliseconds,
	.p_ble_npl_time_ms_to_ticks32 = Identity,
	.p_ble_npl_time_ticks_to_ms32 = Identity,
	.p_ble_npl_hw_enter_critical = Enter,
	.p_ble_npl_hw_exit_critical = Leave,
};

static Esp32BtCoex_t s_Coex = { 0xFADEBEAD, 0x10006, NULL, NULL, CoexStatus, CoexStatus };

static int ControllerInit(void)
{
	const uint32_t reset = (3U << 15) | (3U << 29);
	uint32_t rev = REG32(ESP32_EFUSE_BASE + 0x50);
	uint32_t lo = REG32(ESP32_EFUSE_BASE + 0x44);
	uint32_t hi = REG32(ESP32_EFUSE_BASE + 0x48);
	uint8_t addr[6] = { lo + 2, lo >> 8, lo >> 16, lo >> 24, hi, hi >> 8 };
	uint32_t sample;
	int res = Esp32BtPhyInit();

	if (res)
	{
		return res;
	}
	/* The controller retries indefinitely if the RNG is stopped. */
	REG32(ESP32_LPPERI_BASE) |= 1U << 24;
	sample = Random();
	if (sample == Random() && sample == Random())
	{
		return -7;
	}
	s_Cfg.version_num = ((rev >> 22) & 3) * 100 + ((rev >> 18) & 15);
	/* Reset BTMAC, APB, modem security and BLE timer. Select 40 MHz XTAL / 400 for the BLE RTC. */
	MODEM_RESET |= reset;
	MODEM_RESET &= ~reset;
	MODEM_LP_TIMER = (399U << 4) | (1U << 2);
	MODEM_LP_CLOCK |= 1U << 3;
	if (esp_register_ext_funcs(&s_Ext) || esp_register_npl_funcs(&s_Npl) ||
		ble_osi_coex_funcs_register(&s_Coex) || esp_ble_register_bb_funcs())
	{
		return -10;
	}
	res = r_ble_controller_init(&s_Cfg);
	if (res || s_Status || !r_ble_ll_ctrl_is_inited_check())
	{
		return res ? res : -11;
	}
	if (base_stack_initEnv() || sync_stack_initEnv() || adv_stack_initEnv() || conn_stack_initEnv())
	{
		return -12;
	}
	if (r_esp_ble_msys_init(128, 320, 12, 8, 0))
	{
		return -13;
	}
	if (r_esp_ble_ll_set_public_addr(addr) || base_stack_enable())
	{
		return -14;
	}
	res = r_ble_controller_enable(1);
	if (res || !s_Started || !s_Mac.Handler || !s_Rtc.Handler)
	{
		return res ? res : -15;
	}
	return 0;
}

int Esp32BtLlInit(void)
{
	int res;

	if (!s_Started && !s_Status)
	{
		res = ControllerInit();
		if (res || s_Status)
		{
			DisableIrq(&s_Mac);
			DisableIrq(&s_Rtc);
			if (!s_Status)
			{
				s_Status = res;
			}
		}
	}
	return s_Status;
}
