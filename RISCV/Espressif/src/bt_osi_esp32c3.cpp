/**-------------------------------------------------------------------------
@file	bt_osi_esp32c3.cpp

@brief	ESP32-C3 bare-metal Bluetooth LE broadcaster controller.

@author	Hoang Nguyen Hoan
@date	Dec. 16, 2026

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
#include "bluetooth/bt_hci_ctlr.h"
#include "bluetooth/bt_app.h"
#include "coredev/interrupt.h"
#include "coredev/system_core_clock.h"
#include "interrupt_esp32.h"
#include "rng_esp32c3.h"
#include "phy_esp32.h"
#include "bt_phy_esp32.h"
#include "bt_osi_esp32c3.h"

extern "C" {
void btdm_controller_rom_data_init(void);
int btdm_osi_funcs_register(void *);
bool btdm_lpclk_select_src(uint32_t);
bool btdm_lpclk_set_div(uint32_t);
int btdm_controller_init(BtConfig_t *);
void btdm_controller_deinit(void);
void sdk_config_extend_set_pll_track(bool);
int btdm_controller_enable(int);
bool btdm_controller_is_enabled(void);
void btdm_controller_task(void *);
void ble_base_funcs_reset(void);
void ble_42_adv_funcs_reset(void);
void ble_ext_adv_funcs_reset(void);
void ble_scan_funcs_reset(void);
void ble_ext_scan_funcs_reset(void);
void ble_enc_funcs_reset(void);
void ble_init_funcs_reset(void);
void ble_con_funcs_reset(void);
void rw_schedule(void);
void ble_txpwr_set_inter(uint8_t, uint8_t, uint8_t);
void esp_rom_delay_us(uint32_t);
// System Core, SYSTIMER unit 0 at 16 MHz
uint64_t Esp32SysTimerCount(void);
}

// ROM callback slots used by the C3 controller's foreground dispatcher.
typedef struct {
	uint32_t Signal;
	uint8_t *pData;
} BtMsg_t;

typedef struct {
	void (*Reserved[12])(void);
	void (*Recycle)(BtMsg_t *);
	void (*Unused[56])(void);
	void (*Offload)(uint8_t, void *);
} BtPlatform_t;

typedef struct {
	void (*Reserved[19])(void);
	void (*HciPacket)(void);
} BtIp_t;

extern "C" {
extern BtPlatform_t *r_plf_funcs_p;
extern BtIp_t *r_ip_funcs_p;
}

#if UINTPTR_MAX == UINT32_MAX
static_assert(offsetof(BtPlatform_t, Offload) == 0x114);
static_assert(offsetof(BtIp_t, HciPacket) == 0x4c);
static_assert(sizeof(BtMsg_t) == 8);
#endif

// ESP-IDF v5.5.1 BT_CTRL_BLE_MAX_ACT_LIMIT. One activity is an advertising
// set, a scan or initiation, or a link.
#define BT_ACTIVITY_MAX 10U

static BtConfig_t s_Config;
static uint8_t s_Activities;
static bool s_Link;
static bool s_Scan;
static bool s_Initialized;
static volatile bool s_Active;
static volatile bool s_Failed;
static volatile bool s_Dispatch;
static bool s_WorkQueued;
static uintptr_t s_State;
static unsigned s_Depth;
static volatile unsigned s_Isr;

// Controller allocations live in the IOsonata controller pool. Track runs of
// 32-byte units separately so the vendor receives aligned, zeroed storage.
// The application pool sets the usable size, up to BT_UNITS units. The peak
// in use is what BtHciCtlrMemPoolSizeNeeded reports.
#define BT_UNIT 32U
#define BT_UNITS 1024U
alignas(8) static uint8_t s_Memory[BT_UNIT * BT_UNITS];
extern const BtHciCtlrMemPool_t __attribute__((weak)) g_BtHciCtlrMemPool = {
	s_Memory, sizeof(s_Memory)
};
static uint16_t s_Run[BT_UNITS];
static unsigned s_Units;
static unsigned s_Used;
static unsigned s_Need;
static volatile bool s_PoolShort;

// The archive requests four binary flags in this order. A wait on the
// transition acknowledgement runs the queued init/enable/disable/stop
// message synchronously. Returning zero on an empty work flag exits the
// archive entry point without creating a thread or switching stacks.
enum { ACK, WORK, SLEEP_GUARD, VHCI, FLAG_COUNT };
static bool s_Flags[FLAG_COUNT];
static unsigned s_Count;
static hCFifo_t s_Messages;
alignas(CFifo_t) static uint8_t s_Storage[CFIFO_TOTAL_MEMSIZE(5, sizeof(BtMsg_t))];

typedef struct {
	unsigned Source;
	unsigned Cpu;
	BtHandler_t Handler;
	void *pArg;
	bool Enabled;
} BtIrq_t;

static BtIrq_t s_Mac = { 8, 16, nullptr, nullptr, false };
static BtIrq_t s_Baseband = { 5, 17, nullptr, nullptr, false };

static void Lock(void);
static void Unlock(void);
static void *Reserve(size_t Size);
static void Release(void *pMem);
static void *CreateFlag(uint32_t Max, uint32_t Initial);
static int Take(void *pFlag, uint32_t Wait);
static int Give(void *pFlag);
static void *CreateQueue(uint32_t Count, uint32_t Size);
static int Post(void *, void *pMsg, uint32_t);
static int Receive(void *, void *pMsg, uint32_t);
static int Bind(void *pEntry, const char *, uint32_t, void *pArg, uint32_t,
				void *pHandle, uint32_t Cpu);
static void Dispatch(BtIrq_t *pIrq);
static void MacIrq(void);
static void BasebandIrq(void);
static int Enable(void *pHandle);
static int Install(int Cpu, int Source, BtHandler_t Handler, void *pArg, void **ppHandle);
static int Disable(void *pHandle);
static int Remove(void *pHandle);
static void Tables(void);
static int64_t TimeUs(void);
static int ReadMac(uint8_t *pMac);
static int Init(void);
static void Shutdown(void);
static void WorkQueue(void);
static void WorkPending(uint32_t EvtId, void *pCtx);
static int Random(void);
static void ControllerAssert(void);
void Esp32C3ControllerProcess(void);

// Sleep, Wi-Fi coexistence and task switching are disabled for this port.
static BtOsi_t s_Osi = {
	._magic = 0xFADEBEAD,
	._version = 0x0001000A,
	._interrupt_alloc = Install,
	._interrupt_free = Remove,
	._interrupt_handler_set_rsv = nullptr,
	._global_intr_disable = Lock,
	._global_intr_restore = Unlock,
	._task_yield = []() {},
	._task_yield_from_isr = []() {},
	._semphr_create = CreateFlag,
	._semphr_delete = [](void *) {},
	._semphr_take_from_isr = [](void *p, void *) { return Take(p, 0); },
	._semphr_give_from_isr = [](void *p, void *) { return Give(p); },
	._semphr_take = Take,
	._semphr_give = Give,
	._mutex_create = nullptr,
	._mutex_delete = nullptr,
	._mutex_lock = nullptr,
	._mutex_unlock = nullptr,
	._queue_create = CreateQueue,
	._queue_delete = [](void *) {},
	._queue_send = Post,
	._queue_send_from_isr = [](void *q, void *p, void *) { return Post(q, p, 0); },
	._queue_recv = Receive,
	._queue_recv_from_isr = [](void *q, void *p, void *) { return Receive(q, p, 0); },
	._task_create = Bind,
	._task_delete = [](void *) {},
	._is_in_isr = []() { return s_Isr != 0; },
	._cause_sw_intr_to_core = nullptr,
	._malloc = Reserve,
	._malloc_internal = Reserve,
	._free = Release,
	._read_efuse_mac = ReadMac,
	._srand = [](unsigned) {},
	._rand = Random,
	._btdm_lpcycles_2_hus = [](uint32_t n, uint32_t *) { return n * 2U; },
	._btdm_hus_2_lpcycles = [](uint32_t n) { return n / 2U; },
	._btdm_sleep_check_duration = [](int32_t *) { return false; },
	._btdm_sleep_enter_phase1 = nullptr,
	._btdm_sleep_enter_phase2 = nullptr,
	._btdm_sleep_exit_phase1 = nullptr,
	._btdm_sleep_exit_phase2 = nullptr,
	._btdm_sleep_exit_phase3 = nullptr,
	._coex_wifi_sleep_set = [](bool) {},
	._coex_core_ble_conn_dyn_prio_get = nullptr,
	._coex_schm_register_btdm_callback = [](void *) { return 0; },
	._coex_schm_status_bit_set = [](uint32_t, uint32_t) {},
	._coex_schm_status_bit_clear = [](uint32_t, uint32_t) {},
	._coex_schm_interval_get = []() { return (uint32_t)0; },
	._coex_schm_curr_period_get = []() { return (uint8_t)0; },
	._coex_schm_curr_phase_get = []() { return (void *)nullptr; },
	._interrupt_enable = Enable,
	._interrupt_disable = Disable,
	._esp_hw_power_down = nullptr,
	._esp_hw_power_up = nullptr,
	._ets_backup_dma_copy = nullptr,
	._ets_delay_us = esp_rom_delay_us,
	._btdm_rom_table_ready = Tables,
	._coex_bt_wakeup_request = []() { return false; },
	._coex_bt_wakeup_request_end = []() {},
	._get_time_us = TimeUs,
	._assert = ControllerAssert
};

static void Lock(void)
{
	uintptr_t state = DisableInterrupt();

	if (s_Depth++ == 0)
	{
		s_State = state;
	}
}

static void Unlock(void)
{
	if (--s_Depth == 0)
	{
		EnableInterrupt(s_State);
	}
}

int32_t BtHciCtlrMemPoolSizeNeeded(void)
{
	return s_Need * BT_UNIT;
}

static void *Reserve(size_t Size)
{
	unsigned i;
	unsigned n;
	unsigned count = 0;
	uint8_t *mem = nullptr;
	uintptr_t state;

	if (!Size)
	{
		return nullptr;
	}
	n = (Size + BT_UNIT - 1) / BT_UNIT;
	state = DisableInterrupt();
	for (i = 0; n <= s_Units && i < s_Units; )
	{
		if (s_Run[i])
		{
			count = 0;
			i += s_Run[i];
			continue;
		}
		i++;
		if (++count == n)
		{
			s_Run[i - n] = n;
			mem = g_BtHciCtlrMemPool.pMem + (i - n) * BT_UNIT;
			break;
		}
	}
	// Peak in use, or what the failed request would have taken
	if (s_Used + n > s_Need)
	{
		s_Need = s_Used + n;
	}
	if (mem)
	{
		s_Used += n;
	}
	EnableInterrupt(state);
	if (mem)
	{
		memset(mem, 0, Size);
	}
	else
	{
		s_PoolShort = true;
		s_Failed = true;
	}
	return mem;
}

static void Release(void *pMem)
{
	uintptr_t offset = (uintptr_t)pMem - (uintptr_t)g_BtHciCtlrMemPool.pMem;
	uintptr_t state;

	if (offset < s_Units * BT_UNIT && offset % BT_UNIT == 0)
	{
		state = DisableInterrupt();
		s_Used -= s_Run[offset / BT_UNIT];
		s_Run[offset / BT_UNIT] = 0;
		EnableInterrupt(state);
	}
}

static void *CreateFlag(uint32_t Max, uint32_t Initial)
{
	if (Max != 1 || s_Count >= FLAG_COUNT)
	{
		s_Failed = true;
		return nullptr;
	}
	s_Flags[s_Count] = Initial != 0;
	return &s_Flags[s_Count++];
}

static int Take(void *pFlag, uint32_t Wait)
{
	bool *flag = (bool *)pFlag;
	uintptr_t state;
	bool ready;

	if (flag == &s_Flags[ACK] && Wait && !*flag && !s_Dispatch)
	{
		s_Dispatch = true;
		btdm_controller_task(nullptr);
		s_Dispatch = false;
		if (!*flag)
		{
			s_Failed = true;
		}
	}
	state = DisableInterrupt();
	ready = *flag;
	*flag = false;
	EnableInterrupt(state);
	return ready;
}

static int Give(void *pFlag)
{
	bool *flag = (bool *)pFlag;
	uintptr_t state = DisableInterrupt();
	bool pending = *flag;

	*flag = true;
	if (!pending && flag == &s_Flags[WORK] && s_Active && !s_Dispatch)
	{
		WorkQueue();
	}
	EnableInterrupt(state);
	return !pending;
}

static void *CreateQueue(uint32_t Count, uint32_t Size)
{
	if (Count != 5 || Size != sizeof(BtMsg_t))
	{
		return nullptr;
	}
	s_Messages = CFifoInit(s_Storage, sizeof(s_Storage), Size, true);
	return s_Messages;
}

static int Post(void *, void *pMsg, uint32_t)
{
	uintptr_t state = DisableInterrupt();
	void *slot = CFifoResv(s_Messages);

	if (slot)
	{
		memcpy(slot, pMsg, sizeof(BtMsg_t));
		CFifoPut(s_Messages);
	}
	EnableInterrupt(state);
	return slot != nullptr;
}

static int Receive(void *, void *pMsg, uint32_t)
{
	uintptr_t state = DisableInterrupt();
	const void *slot = CFifoPeek(s_Messages);

	if (slot)
	{
		memcpy(pMsg, slot, sizeof(BtMsg_t));
		CFifoGet(s_Messages);
	}
	EnableInterrupt(state);
	return slot != nullptr;
}

static void WorkQueue(void)
{
	uintptr_t state = DisableInterrupt();

	if (s_Active && !s_Failed && !s_WorkQueued && s_Flags[WORK])
	{
		s_WorkQueued = BtEvtQue(0, nullptr, WorkPending);
	}
	EnableInterrupt(state);
}

static void WorkPending(uint32_t, void *)
{
	if (s_Active)
	{
		s_WorkQueued = false;
		Esp32C3ControllerProcess();
	}
}

void Esp32C3ControllerCheckStatus(void)
{
	WorkQueue();
}

// btdm_controller_task resets state on entry. After enable, dispatch its
// runtime signals and run the link scheduler after each message, as in
// the archive's non-sleeping dispatch. PLL tracking and sleep stay disabled.
void Esp32C3ControllerProcess(void)
{
	BtMsg_t msg;
	unsigned count = 0;

	if (!s_Active || s_Failed || s_Dispatch || !Take(&s_Flags[WORK], 0))
	{
		return;
	}
	s_Dispatch = true;
	do
	{
		if (Receive(s_Messages, &msg, 0))
		{
			switch (msg.Signal & 0xff)
			{
				case 2:
					r_ip_funcs_p->HciPacket();
					break;
				case 11:
					ble_txpwr_set_inter(msg.pData[0], msg.pData[1], msg.pData[2]);
					break;
				case 13:
					r_plf_funcs_p->Offload(msg.Signal >> 8, msg.pData);
					break;
			}
			r_plf_funcs_p->Recycle(&msg);
		}
		rw_schedule();
		count++;
	} while (count < 5 && CFifoPeek(s_Messages));
	if (CFifoPeek(s_Messages))
	{
		s_Flags[WORK] = true;
	}
	s_Dispatch = false;
	WorkQueue();
}

static int Random(void)
{
	// Keep successive radio-entropy reads separated, including repeated
	// requests inside a controller operation. Match the C6 sampling interval.
	esp_rom_delay_us(16);
	return (int)Esp32C3RngWord();
}

static void ControllerAssert(void)
{
	s_Failed = true;
	DisableInterrupt();
	__builtin_trap();
}

static int Bind(void *pEntry, const char *, uint32_t, void *pArg, uint32_t,
				void *pHandle, uint32_t Cpu)
{
	if (pEntry != (void *)btdm_controller_task || pArg || Cpu || !pHandle)
	{
		return 0;
	}
	*(void **)pHandle = s_Flags;
	return 1;
}

static void Dispatch(BtIrq_t *pIrq)
{
	s_Isr = s_Isr + 1;
	pIrq->Handler(pIrq->pArg);
	s_Isr = s_Isr - 1;
}

static void MacIrq(void)
{
	Dispatch(&s_Mac);
}

static void BasebandIrq(void)
{
	Dispatch(&s_Baseband);
}

static int Enable(void *pHandle)
{
	BtIrq_t *irq = (BtIrq_t *)pHandle;

	if ((irq != &s_Mac && irq != &s_Baseband) || !irq->Handler)
	{
		return -1;
	}
	if (!irq->Enabled)
	{
		irq->Enabled = Esp32EnableSourceIrq(irq->Source, irq->Cpu, IRQ_PRIO_LOW,
											irq == &s_Mac ? MacIrq : BasebandIrq);
		if (!irq->Enabled)
		{
			s_Failed = true;
			return -1;
		}
	}
	return 0;
}

static int Install(int Cpu, int Source, BtHandler_t Handler, void *pArg, void **ppHandle)
{
	BtIrq_t *irq = Source == 8 ? &s_Mac : &s_Baseband;

	if (Cpu || (unsigned)Source != irq->Source || !Handler || !ppHandle || irq->Handler)
	{
		s_Failed = true;
		return -1;
	}
	irq->Handler = Handler;
	irq->pArg = pArg;
	*ppHandle = irq;
	return Enable(irq);
}

static int Disable(void *pHandle)
{
	BtIrq_t *irq = (BtIrq_t *)pHandle;

	if (irq != &s_Mac && irq != &s_Baseband)
	{
		return -1;
	}
	if (irq->Enabled)
	{
		Esp32DisableSourceIrq(irq->Source, irq->Cpu);
		irq->Enabled = false;
	}
	return 0;
}

static int Remove(void *pHandle)
{
	BtIrq_t *irq = (BtIrq_t *)pHandle;

	if (Disable(irq))
	{
		return -1;
	}
	irq->Handler = nullptr;
	irq->pArg = nullptr;
	return 0;
}

// The ROM function tables take the archive's entries for each enabled
// feature, in the order of ESP-IDF v5.5.1 btdm_funcs_table_ready_wrapper.
static void Tables(void)
{
	ble_base_funcs_reset();
	ble_42_adv_funcs_reset();
	ble_ext_adv_funcs_reset();
	if (s_Scan)
	{
		ble_scan_funcs_reset();
		ble_ext_scan_funcs_reset();
	}
	if (s_Link)
	{
		ble_enc_funcs_reset();
		ble_init_funcs_reset();
		ble_con_funcs_reset();
	}
}

// Monotonic time as ESP-IDF esp_timer_get_time, independent of the CPU clock
// and of how often the controller reads it
static int64_t TimeUs(void)
{
	return (int64_t)(Esp32SysTimerCount() >> 4);
}

// The controller takes the address in esp_read_mac order, most significant
// byte first.
static int ReadMac(uint8_t *pMac)
{
	uint8_t addr[6];
	int i;

	Esp32BtPhyAddress(addr);
	for (i = 0; i < 6; i++)
	{
		pMac[i] = addr[5 - i];
	}

	return 0;
}

static int Init(void)
{
	int status;

	s_Count = 0;
	s_Failed = false;
	s_PoolShort = false;
	memset(s_Run, 0, sizeof(s_Run));
	s_Used = 0;
	s_Need = 0;
	s_Units = g_BtHciCtlrMemPool.Size / BT_UNIT;
	if (s_Units > BT_UNITS)
	{
		s_Units = BT_UNITS;
	}
	s_Config = {};
	s_Config.magic = 0x5A5AA5A5;
	s_Config.version = 0x02505080;
	s_Config.controller_task_stack_size = 4096;
	s_Config.controller_task_prio = 23;
	s_Config.bluetooth_mode = 1;
	s_Config.ble_max_act = s_Activities;
	s_Config.ble_adv_dup_filt_max = 30;
	s_Config.hci_tl_type = 1;
	s_Config.txpwr_dft = 9;
	s_Config.cfg_mask = 1;
	s_Config.normal_adv_size = 100;
	s_Config.hw_target_code = 0x01010000;
	s_Config.slave_ce_len_min = 5;
	s_Config.ble_50_feat_supp = true;
	s_Config.adv_en = true;
	s_Config.scan_en = s_Scan;
	// Links need the connection and the link encryption features. Channel
	// assessment and LE Ping are on in the ESP-IDF v5.5.1 defaults.
	s_Config.connect_en = s_Link;
	s_Config.enc_en = s_Link;
	s_Config.ble_chan_ass_en = s_Link;
	s_Config.ble_ping_en = s_Link;

	btdm_controller_rom_data_init();
	status = btdm_osi_funcs_register(&s_Osi);
	if (status)
	{
		return status;
	}
	// Main crystal divided to a 1 MHz low power clock, as ESP-IDF v5.5.1.
	// One cycle is two half microseconds. Esp32BtPhyEnable checked the crystal.
	if (!btdm_lpclk_select_src(0) || !btdm_lpclk_set_div(rtc_clk_xtal_freq_get()))
	{
		return -8;
	}
	status = btdm_controller_init(&s_Config);
	if (status)
	{
		return status;
	}
	s_Initialized = true;
	if (s_Failed)
	{
		return -15;
	}
	return Esp32BtPhyCalibrate();
}

static void Shutdown(void)
{
	s_Active = false;
	s_WorkQueued = false;
	if (s_Initialized)
	{
		btdm_controller_deinit();
		s_Initialized = false;
	}
	Remove(&s_Mac);
	Remove(&s_Baseband);
	Esp32BtPhyDisable();
}

void Esp32C3ControllerStop(void)
{
	if (s_Active)
	{
		Shutdown();
	}
}

bool Esp32C3ControllerStart(uint8_t Activities, bool bLink, bool bScan)
{
	int status;
	BtHciCtlrError_t error = BT_HCI_CTLR_ERROR_CTLR_INIT;

	if (!Activities || Activities > BT_ACTIVITY_MAX)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, Activities);
		return false;
	}
	s_Activities = Activities;
	s_Link = bLink;
	s_Scan = bScan;
	if (!g_BtHciCtlrMemPool.pMem || ((uintptr_t)g_BtHciCtlrMemPool.pMem & 7U) ||
		g_BtHciCtlrMemPool.Size < BT_UNIT)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_MEM_POOL, BtHciCtlrMemPoolSizeNeeded());
		return false;
	}
	if (!Esp32BtPhyEnable())
	{
		BtHciCtlrErrorSet(error, -8);
		return false;
	}
	status = Init();
	if (!status)
	{
		error = BT_HCI_CTLR_ERROR_CTLR_ENABLE;
		sdk_config_extend_set_pll_track(false);
		status = btdm_controller_enable(s_Config.bluetooth_mode);
		if (!status && !s_Failed && btdm_controller_is_enabled())
		{
			s_Active = true;
			if (s_Flags[WORK])
			{
				WorkQueue();
			}
			return true;
		}
	}
	Shutdown();
	if (s_PoolShort)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_MEM_POOL, BtHciCtlrMemPoolSizeNeeded());
	}
	else
	{
		BtHciCtlrErrorSet(error, status ? status : -15);
	}
	return false;
}
