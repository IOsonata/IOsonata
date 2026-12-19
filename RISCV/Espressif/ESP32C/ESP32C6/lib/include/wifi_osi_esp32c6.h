/**-------------------------------------------------------------------------
@file	wifi_osi_esp32c6.h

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

#ifndef __WIFI_OSI_ESP32C6_H__
#define __WIFI_OSI_ESP32C6_H__

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Writable storage required by the pinned legacy timer callbacks. Keep this
// separate from the caller's callback/context/deadline data. Expire and pArg
// are owned by the Wi-Fi timer adapter until _timer_done returns.
typedef struct {
	void *pNext;
	uint32_t Expire;
	uint32_t Period;
	void (*Function)(void *);
	void *pArg;
} Esp32WifiEtsTimer_t;

// ESP-IDF v5.5.1, commit fcae32885b0296b32044cb99ecbdc50d98dddb83,
// components/esp_wifi/include/esp_private/wifi_os_adapter.h, C6 layout.
// The following ABI structure is from Espressif Systems (Shanghai) CO LTD,
// Copyright 2018-2023, licensed under Apache-2.0:
// See RISCV/Espressif/LICENSE-wifi-osi.txt.
// Target conditionals have been resolved for ESP32-C6 and the type renamed.
typedef struct Esp32WifiOsi_t {
	int32_t _version;
	bool (* _env_is_chip)(void);
	void (*_set_intr)(int32_t cpu_no, uint32_t intr_source, uint32_t intr_num, int32_t intr_prio);
	void (*_clear_intr)(uint32_t intr_source, uint32_t intr_num);
	void (*_set_isr)(int32_t n, void *f, void *arg);
	void (*_ints_on)(uint32_t mask);
	void (*_ints_off)(uint32_t mask);
	bool (* _is_from_isr)(void);
	void *(* _spin_lock_create)(void);
	void (* _spin_lock_delete)(void *lock);
	uint32_t (*_wifi_int_disable)(void *wifi_int_mux);
	void (*_wifi_int_restore)(void *wifi_int_mux, uint32_t tmp);
	void (*_task_yield_from_isr)(void);
	void *(*_semphr_create)(uint32_t max, uint32_t init);
	void (*_semphr_delete)(void *semphr);
	int32_t (*_semphr_take)(void *semphr, uint32_t block_time_tick);
	int32_t (*_semphr_give)(void *semphr);
	void *(*_wifi_thread_semphr_get)(void);
	void *(*_mutex_create)(void);
	void *(*_recursive_mutex_create)(void);
	void (*_mutex_delete)(void *mutex);
	int32_t (*_mutex_lock)(void *mutex);
	int32_t (*_mutex_unlock)(void *mutex);
	void *(* _queue_create)(uint32_t queue_len, uint32_t item_size);
	void (* _queue_delete)(void *queue);
	int32_t (* _queue_send)(void *queue, void *item, uint32_t block_time_tick);
	int32_t (* _queue_send_from_isr)(void *queue, void *item, void *hptw);
	int32_t (* _queue_send_to_back)(void *queue, void *item, uint32_t block_time_tick);
	int32_t (* _queue_send_to_front)(void *queue, void *item, uint32_t block_time_tick);
	int32_t (* _queue_recv)(void *queue, void *item, uint32_t block_time_tick);
	uint32_t (* _queue_msg_waiting)(void *queue);
	void *(* _event_group_create)(void);
	void (* _event_group_delete)(void *event);
	uint32_t (* _event_group_set_bits)(void *event, uint32_t bits);
	uint32_t (* _event_group_clear_bits)(void *event, uint32_t bits);
	uint32_t (* _event_group_wait_bits)(void *event, uint32_t bits_to_wait_for, int clear_on_exit, int wait_for_all_bits, uint32_t block_time_tick);
	int32_t (* _task_create_pinned_to_core)(void *task_func, const char *name, uint32_t stack_depth, void *param, uint32_t prio, void *task_handle, uint32_t core_id);
	int32_t (* _task_create)(void *task_func, const char *name, uint32_t stack_depth, void *param, uint32_t prio, void *task_handle);
	void (* _task_delete)(void *task_handle);
	void (* _task_delay)(uint32_t tick);
	int32_t (* _task_ms_to_tick)(uint32_t ms);
	void *(* _task_get_current_task)(void);
	int32_t (* _task_get_max_priority)(void);
	void *(* _malloc)(size_t size);
	void (* _free)(void *p);
	int32_t (* _event_post)(const char* event_base, int32_t event_id, void* event_data, size_t event_data_size, uint32_t ticks_to_wait);
	uint32_t (* _get_free_heap_size)(void);
	uint32_t (* _rand)(void);
	void (* _dport_access_stall_other_cpu_start_wrap)(void);
	void (* _dport_access_stall_other_cpu_end_wrap)(void);
	void (* _wifi_apb80m_request)(void);
	void (* _wifi_apb80m_release)(void);
	void (* _phy_disable)(void);
	void (* _phy_enable)(void);
	int (* _phy_update_country_info)(const char* country);
	int (* _read_mac)(uint8_t* mac, unsigned int type);
	void (* _timer_arm)(void *timer, uint32_t tmout, bool repeat);
	void (* _timer_disarm)(void *timer);
	void (* _timer_done)(void *ptimer);
	void (* _timer_setfn)(void *ptimer, void *pfunction, void *parg);
	void (* _timer_arm_us)(void *ptimer, uint32_t us, bool repeat);
	void (* _wifi_reset_mac)(void);
	void (* _wifi_clock_enable)(void);
	void (* _wifi_clock_disable)(void);
	void (* _wifi_rtc_enable_iso)(void);
	void (* _wifi_rtc_disable_iso)(void);
	int64_t (* _esp_timer_get_time)(void);
	int (* _nvs_set_i8)(uint32_t handle, const char* key, int8_t value);
	int (* _nvs_get_i8)(uint32_t handle, const char* key, int8_t* out_value);
	int (* _nvs_set_u8)(uint32_t handle, const char* key, uint8_t value);
	int (* _nvs_get_u8)(uint32_t handle, const char* key, uint8_t* out_value);
	int (* _nvs_set_u16)(uint32_t handle, const char* key, uint16_t value);
	int (* _nvs_get_u16)(uint32_t handle, const char* key, uint16_t* out_value);
	int (* _nvs_open)(const char* name, unsigned int open_mode, uint32_t *out_handle);
	void (* _nvs_close)(uint32_t handle);
	int (* _nvs_commit)(uint32_t handle);
	int (* _nvs_set_blob)(uint32_t handle, const char* key, const void* value, size_t length);
	int (* _nvs_get_blob)(uint32_t handle, const char* key, void* out_value, size_t* length);
	int (* _nvs_erase_key)(uint32_t handle, const char* key);
	int (* _get_random)(uint8_t *buf, size_t len);
	int (* _get_time)(void *t);
	unsigned long (* _random)(void);
	uint32_t (* _slowclk_cal_get)(void);
	void (* _log_write)(unsigned int level, const char* tag, const char* format, ...);
	void (* _log_writev)(unsigned int level, const char* tag, const char* format, va_list args);
	uint32_t (* _log_timestamp)(void);
	void * (* _malloc_internal)(size_t size);
	void * (* _realloc_internal)(void *ptr, size_t size);
	void * (* _calloc_internal)(size_t n, size_t size);
	void * (* _zalloc_internal)(size_t size);
	void * (* _wifi_malloc)(size_t size);
	void * (* _wifi_realloc)(void *ptr, size_t size);
	void * (* _wifi_calloc)(size_t n, size_t size);
	void * (* _wifi_zalloc)(size_t size);
	void * (* _wifi_create_queue)(int queue_len, int item_size);
	void (* _wifi_delete_queue)(void * queue);
	int (* _coex_init)(void);
	void (* _coex_deinit)(void);
	int (* _coex_enable)(void);
	void (* _coex_disable)(void);
	uint32_t (* _coex_status_get)(void);
	void (* _coex_condition_set)(uint32_t type, bool dissatisfy);
	int (* _coex_wifi_request)(uint32_t event, uint32_t latency, uint32_t duration);
	int (* _coex_wifi_release)(uint32_t event);
	int (* _coex_wifi_channel_set)(uint8_t primary, uint8_t secondary);
	int (* _coex_event_duration_get)(uint32_t event, uint32_t *duration);
	int (* _coex_pti_get)(uint32_t event, uint8_t *pti);
	void (* _coex_schm_status_bit_clear)(uint32_t type, uint32_t status);
	void (* _coex_schm_status_bit_set)(uint32_t type, uint32_t status);
	int (* _coex_schm_interval_set)(uint32_t interval);
	uint32_t (* _coex_schm_interval_get)(void);
	uint8_t (* _coex_schm_curr_period_get)(void);
	void * (* _coex_schm_curr_phase_get)(void);
	int (* _coex_schm_process_restart)(void);
	int (* _coex_schm_register_cb)(int, int (* cb)(int));
	int (* _coex_register_start_cb)(int (* cb)(void));
	void (* _regdma_link_set_write_wait_content)(void *, uint32_t, uint32_t);
	void * (* _sleep_retention_find_link_by_id)(int);
	int (*_coex_schm_flexible_period_set)(uint8_t);
	uint8_t (*_coex_schm_flexible_period_get)(void);
	void * (*_coex_schm_get_phase_by_idx)(int);
	int32_t _magic;
} Esp32WifiOsi_t;

// Bind the pinned archive's interrupt and interrupt-lock callbacks. MAC
// sources 0/2 share CPU input 1. The archive's baseband input 9 is translated
// to CPU input 18, leaving the IOsonata system-timer vector at 9 alone.
// Initialization, registration and shutdown run on the foreground owner.
// Enabling an input preserves the caller's global interrupt enable state.
bool Esp32WifiInterruptInit(Esp32WifiOsi_t *pOsi);
void Esp32WifiInterruptShutdown(void);

// The vendor registration callbacks cannot return errors. The station owner
// must check this after initialization/registration and unwind on failure:
// 0 = ready, -1 = uninitialized, -2 = invalid callback arguments/order,
// -3 = interrupt already owned, -4 = fixed lock pool exhausted.
// Errors remain latched until shutdown and initialization.
int32_t Esp32WifiInterruptStatus(void);

// Bind foreground control locks, disabled NVS and Wi-Fi-only coexistence
// callbacks. Call after InterruptInit, before vendor startup. All station
// commands and radio dispatch must share one foreground owner. The 16 fixed
// lock records create no RTOS mutex, wait loop, interrupt mask or heap object.
// Both creation callbacks permit nested acquisition by this owner, matching
// the pinned adapter's use of recursive take/give for both handle kinds.
// Rebinding requires all locks idle and preserves allocated handles: the
// archive retains its API/global handles across stop/deinit/reinitialization.
// A handle is reclaimed only by the vendor's explicit delete callback.
// Use nvs_enable = 0 and WIFI_STORAGE_RAM. NVS callbacks return unsupported;
// application persistence uses NvmRecord. No NVM driver is accessed here.
// Coexistence entries match the pinned adapter with ESP_COEX_ENABLED off.
// Simultaneous Wi-Fi/Bluetooth operation is not supported by these entries.
// Remaining callbacks and version/magic are still the station owner's job.
bool Esp32WifiControlInit(Esp32WifiOsi_t *pOsi);

// Check after each vendor command, whose wrappers can ignore lock failures:
// 0 = ready, -1 = not bound, -2 = invalid lock usage/context,
// -3 = fixed lock records exhausted, -4 = vendor NVS access attempted.
// Keep the first failure until an idle ControlInit. Cleanup can still release
// handles after a fault. Status zero does not mean the radio is initialized.
int32_t Esp32WifiControlStatus(void);

// Read microseconds from the SYSTIMER counter already running after SystemInit.
// No Timer device, trigger or interrupt is allocated for elapsed-time checks.
int64_t Esp32WifiTime(void);

// Bind chip identification, factory station/SoftAP MAC addresses, elapsed
// time, radio random bytes and the pinned C6 adapter's empty DPORT/RTC/
// non-PM APB callbacks. The slow-clock callback reads SystemOscInit's stored
// calibration (Q19 -> Q12), without recalibrating or changing the LF clock.
// Random sampling waits 16 us per byte using SYSTIMER; it temporarily enables
// the RNG clock, preserving its prior state and unrelated clock bits. It does
// not enable SAR entropy. The PHY must be active for RF entropy, as with the
// pinned vendor esp_random. This is not the standalone CryptoRng API.
// Call after SystemInit on the station owner, before radio startup. Time is
// since boot, not a calendar clock. No timer, radio or interrupt is claimed.
// Other OS callbacks and the version/magic remain the station owner's job.
bool Esp32WifiSystemInit(Esp32WifiOsi_t *pOsi);

// Bind vendor log callbacks to the existing global SysLog. Configure that
// logger normally before startup to retain/output vendor diagnostics. The
// archive supplies formatting and filtering; each callback fragment is one
// SysLog record. No logger, transport, timestamp timer or heap is created.
bool Esp32WifiLogInit(Esp32WifiOsi_t *pOsi);

// Bind the PHY, country-table, MAC clock and MAC reset callbacks. Startup,
// commands and shutdown share the foreground station owner. Init acquires no
// hardware. The PHY and MAC callbacks each hold the System Core HF root while
// active; RF calibration/lifetime is shared with the Bluetooth controller.
// This does not implement radio coexistence or modem sleep.
bool Esp32WifiRadioInit(Esp32WifiOsi_t *pOsi);

// The vendor enable callbacks return void. The station must check this after
// each vendor startup/command and unwind on failure: 0 = ready, -1 = not bound,
// -2 = HF crystal unavailable, -3 = RF calibration failed. Errors stay latched
// until shutdown and initialization. Ready does not mean associated.
int32_t Esp32WifiRadioStatus(void);

// Call only after the vendor radio has stopped and callbacks are quiescent.
// Release outstanding PHY/MAC requests, including failed-startup cleanup.
void Esp32WifiRadioShutdown(void);

// Private station event IDs from the pinned esp_wifi_types_generic.h.
// Only these inline-data station notifications are supported initially.
enum ESP32_WIFI_EVT {
	ESP32_WIFI_EVT_READY = 0,
	ESP32_WIFI_EVT_SCAN_DONE = 1,
	ESP32_WIFI_EVT_STA_START = 2,
	ESP32_WIFI_EVT_STA_STOP = 3,
	ESP32_WIFI_EVT_CONNECTED = 4,
	ESP32_WIFI_EVT_DISCONNECTED = 5,
	ESP32_WIFI_EVT_AUTHMODE_CHANGE = 6,
	ESP32_WIFI_EVT_RSSI_LOW = 18,
	ESP32_WIFI_EVT_BEACON_TIMEOUT = 21,
	ESP32_WIFI_EVT_CHANNEL_CHANGE = 43,
	ESP32_WIFI_EVT_BEACON_OFFSET = 46,
};

typedef void (*Esp32WifiNotifyHandler_t)(int32_t Event, const void *pData,
										 size_t Size, void *pContext);

// Bind the station's notification receiver before vendor startup. Post copies
// data into eight fixed records, then queues delivery through WifiEvtQue.
// Posting and delivery belong to the same foreground owner. No callbacks run
// within the vendor post call. Data is valid only during Handler; it is the
// pinned vendor event structure, not a public generic Wi-Fi data format.
bool Esp32WifiNotifyInit(Esp32WifiOsi_t *pOsi, Esp32WifiNotifyHandler_t Handler,
						void *pContext);

// After a vendor command, the station checks for lost/unsupported events:
// 0 = ready, -1 = uninitialized, -2 = invalid arguments/context,
// -3 = notification storage exhausted, -4 = unsupported event.
// Faults stay recorded until shutdown and initialization. A full notification
// queue returns ESP_ERR_NO_MEM immediately, including an infinite vendor wait.
int32_t Esp32WifiNotifyStatus(void);

// Run only after vendor calls have returned, never inside their wait/lock
// callbacks. Deliver at most the records present on entry; true means more
// remain. The handler owns station state and calls Esp32WifiLink as needed.
bool Esp32WifiNotifyProcess(void);
void Esp32WifiNotifyCheckStatus(void);

// After stopping the vendor, discard pending notifications. Refuse while a
// handler runs or in an ISR. A queued delivery must drain before reinitializing;
// it becomes harmless after shutdown and does not retain the old context.
bool Esp32WifiNotifyShutdown(void);

// Own one Timer device for the archive's scheduled callbacks.
// The station supplies an unused DevNo through its normal TimerCfg_t. The
// timer stays running until shutdown; no tick event or extra event handler
// is used. Initialize before radio startup. EventInit and simple wait timeouts
// do not require this adapter. Both initializers bind the same SYSTIMER clock.
struct __Timer_Config;
bool Esp32WifiTimerInit(Esp32WifiOsi_t *pOsi, const struct __Timer_Config *pCfg);
bool Esp32WifiTimerShutdown(void);

// Fixed capacity, including initialized timers that are currently disarmed.
#define ESP32_WIFI_TIMER_COUNT 64

// 0 = ready, -1 = uninitialized, -2 = invalid callback arguments/order,
// -3 = fixed timer storage exhausted, -4 = hardware trigger refused.
// Errors remain recorded until shutdown and initialization.
int32_t Esp32WifiTimerStatus(void);

// Foreground processing/retry, also used during synchronous station waits.
// At most 32 expired callbacks run per call; overdue periodic expirations
// remain pending. CheckStatus only requests work through WifiEvtQue.
void Esp32WifiTimerProcess(void);
void Esp32WifiTimerCheckStatus(void);

// Private station memory configuration. Blocks are eight-byte aligned and
// supplied from exclusively owned HP SRAM. Sizes are in nondecreasing order;
// allocation selects the first pool with a large enough free block. Several
// pools may have the same block size. No general-purpose heap is used.
#define ESP32_WIFI_MEM_POOL_MAX 16
#define ESP32_WIFI_MEM_BLOCK_MAX 32

typedef struct {
	uint8_t *pMem;
	uint32_t BlockSize;
	uint32_t Count;
} Esp32WifiMemPool_t;

// Copy the pool descriptions and bind only the allocation, release and free
// capacity callbacks. The supplied buffers must outlive the radio. The station
// owner calls this before radio startup, or after shutdown with every block
// released and all radio callbacks quiescent. Reconfiguration with outstanding
// blocks or invalid descriptions fails without changing the existing pools or
// OS table. Pool sizes/counts are chosen with the station configuration; this
// function does not provide a default radio memory profile.
bool Esp32WifiMemoryInit(Esp32WifiOsi_t *pOsi,
						 const Esp32WifiMemPool_t *pPools, uint32_t Count);

// Bind the radio queue, binary completion, task and elapsed-time callbacks used
// by the pinned pp_create_task, pp_post and pp_delete_task. The clock reads the
// existing SYSTIMER counter. The owner supplies the interrupt lock callbacks
// first and completes the remaining OS table before radio initialization.
// Init and shutdown run on the single foreground owner.
bool Esp32WifiEventInit(Esp32WifiOsi_t *pOsi);

// Private callbacks for the station OS adapter. They replace only the
// ppTask loop, not radio initialization or the remaining OS callbacks.
// The adapter must provide the complete version-8 table before starting
// the vendor station. It passes these task callbacks to pp_create_task.
int32_t Esp32WifiTaskCreate(void *pEntry, const char *pName, uint32_t Stack,
					   void *pArg, uint32_t Priority, void *pHandle, uint32_t Cpu);
void Esp32WifiTaskDelete(void *pHandle);

// Run from the foreground owner after the radio queue signals work.
// Consume at most the messages present on entry (the archive queue holds
// 200), then return true if more work needs another foreground dispatch.
// The radio queue callbacks request that dispatch through WifiEvtQue;
// net/wifi.h declares the public queue and retry hooks. Do not call from an ISR.
// During synchronous station commands the same owner may call this before
// its application loop starts. Calls must be serialized, as for IpProcess.
bool Esp32WifiProcess(void);

#endif // __WIFI_OSI_ESP32C6_H__
