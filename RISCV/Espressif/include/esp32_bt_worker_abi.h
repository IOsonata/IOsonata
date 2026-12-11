/* SPDX-License-Identifier: Apache-2.0
 * Callback layouts from Espressif Systems and Apache Mynewt, ESP-IDF v5.5.1.
 * These private definitions must match the archives in esp32_ble_files.json.
 */
#ifndef IOSONATA_ESP32_BT_WORKER_ABI_H
#define IOSONATA_ESP32_BT_WORKER_ABI_H
#include <stddef.h>
#include "esp32_bt_worker.h"

#ifdef __cplusplus
extern "C" {
#endif

#if defined(ESP32C3)
typedef struct {
	uint32_t _magic;
	uint32_t _version;
	int (*_interrupt_alloc)(int cpu_id, int source, Esp32BtHandler_t handler, void *arg, void **ret_handle);
	int (*_interrupt_free)(void *handle);
	void (*_interrupt_handler_set_rsv)(int interrupt_no, Esp32BtHandler_t fn, void *arg);
	void (*_global_intr_disable)(void);
	void (*_global_intr_restore)(void);
	void (*_task_yield)(void);
	void (*_task_yield_from_isr)(void);
	void *(*_semphr_create)(uint32_t max, uint32_t init);
	void (*_semphr_delete)(void *semphr);
	int (*_semphr_take_from_isr)(void *semphr, void *hptw);
	int (*_semphr_give_from_isr)(void *semphr, void *hptw);
	int (*_semphr_take)(void *semphr, uint32_t block_time_ms);
	int (*_semphr_give)(void *semphr);
	void *(*_mutex_create)(void);
	void (*_mutex_delete)(void *mutex);
	int (*_mutex_lock)(void *mutex);
	int (*_mutex_unlock)(void *mutex);
	void *(*_queue_create)(uint32_t queue_len, uint32_t item_size);
	void (*_queue_delete)(void *queue);
	int (*_queue_send)(void *queue, void *item, uint32_t block_time_ms);
	int (*_queue_send_from_isr)(void *queue, void *item, void *hptw);
	int (*_queue_recv)(void *queue, void *item, uint32_t block_time_ms);
	int (*_queue_recv_from_isr)(void *queue, void *item, void *hptw);
	int (*_task_create)(void *task_func, const char *name, uint32_t stack_depth, void *param, uint32_t prio, void *task_handle, uint32_t core_id);
	void (*_task_delete)(void *task_handle);
	bool (*_is_in_isr)(void);
	int (*_cause_sw_intr_to_core)(int core_id, int intr_no);
	void *(*_malloc)(size_t size);
	void *(*_malloc_internal)(size_t size);
	void (*_free)(void *p);
	int (*_read_efuse_mac)(uint8_t mac[6]);
	void (*_srand)(unsigned int seed);
	int (*_rand)(void);
	uint32_t (*_btdm_lpcycles_2_hus)(uint32_t cycles, uint32_t *error_corr);
	uint32_t (*_btdm_hus_2_lpcycles)(uint32_t hus);
	bool (*_btdm_sleep_check_duration)(int32_t *slot_cnt);
	void (*_btdm_sleep_enter_phase1)(uint32_t lpcycles);
	void (*_btdm_sleep_enter_phase2)(void);
	void (*_btdm_sleep_exit_phase1)(void);
	void (*_btdm_sleep_exit_phase2)(void);
	void (*_btdm_sleep_exit_phase3)(void);
	void (*_coex_wifi_sleep_set)(bool sleep);
	int (*_coex_core_ble_conn_dyn_prio_get)(bool *low, bool *high);
	int (*_coex_schm_register_btdm_callback)(void *callback);
	void (*_coex_schm_status_bit_set)(uint32_t type, uint32_t status);
	void (*_coex_schm_status_bit_clear)(uint32_t type, uint32_t status);
	uint32_t (*_coex_schm_interval_get)(void);
	uint8_t (*_coex_schm_curr_period_get)(void);
	void *(*_coex_schm_curr_phase_get)(void);
	int (*_interrupt_enable)(void *handle);
	int (*_interrupt_disable)(void *handle);
	void (*_esp_hw_power_down)(void);
	void (*_esp_hw_power_up)(void);
	void (*_ets_backup_dma_copy)(uint32_t reg, uint32_t mem_addr, uint32_t num, bool to_rem);
	void (*_ets_delay_us)(uint32_t us);
	void (*_btdm_rom_table_ready)(void);
	bool (*_coex_bt_wakeup_request)(void);
	void (*_coex_bt_wakeup_request_end)(void);
	int64_t (*_get_time_us)(void);
	void (*_assert)(void);
} Esp32BtOsi_t;

/* Register at cold start, after filling in the remaining vendor callbacks.
 * All registered tables and their callback storage must have static lifetime. */
int Esp32BtRegisterOsi(Esp32BtOsi_t *pOsi);
void Esp32BtBindOsiWorker(Esp32BtOsi_t *pOsi);
#elif defined(ESP32C6)
typedef struct {
	uint32_t ext_version;
	int (*_esp_intr_alloc)(int source, int flags, Esp32BtHandler_t handler, void *arg, void **ret_handle);
	int (*_esp_intr_free)(void **ret_handle);
	void *(*_malloc)(size_t size);
	void (*_free)(void *p);
	int (*_task_create)(void *task_func, const char *name, uint32_t stack_depth, void *param,
	uint32_t prio, void *task_handle, uint32_t core_id);
	void (*_task_delete)(void *task_handle);
	void (*_osi_assert)(const uint32_t ln, const char *fn, uint32_t param1, uint32_t param2);
	uint32_t (*_os_random)(void);
	int (*_ecc_gen_key_pair)(uint8_t *public, uint8_t *priv);
	int (*_ecc_gen_dh_key)(const uint8_t *remote_pub_key_x, const uint8_t *remote_pub_key_y,
	const uint8_t *local_priv_key, uint8_t *dhkey);
	void (*_esp_reset_modem)(uint8_t mdl_opts, uint8_t start);
	uint32_t magic;
} Esp32BtExt_t;

struct ble_npl_event { void *event; };
struct ble_npl_eventq { void *eventq; };
struct ble_npl_sem { void *sem; };
struct ble_npl_mutex { void *mutex; };
struct ble_npl_callout { void *co; };
typedef void ble_npl_event_fn(struct ble_npl_event *);
typedef uint32_t ble_npl_time_t;
typedef int ble_npl_error_t;
typedef struct {
	bool (*p_ble_npl_os_started)(void);
	void *(*p_ble_npl_get_current_task_id)(void);
	void (*p_ble_npl_eventq_init)(struct ble_npl_eventq *);
	void (*p_ble_npl_eventq_deinit)(struct ble_npl_eventq *);
	struct ble_npl_event * (*p_ble_npl_eventq_get)(struct ble_npl_eventq *, ble_npl_time_t);
	void (*p_ble_npl_eventq_put)(struct ble_npl_eventq *, struct ble_npl_event *);
	void (*p_ble_npl_eventq_remove)(struct ble_npl_eventq *, struct ble_npl_event *);
	void (*p_ble_npl_event_run)(struct ble_npl_event *);
	bool (*p_ble_npl_eventq_is_empty)(struct ble_npl_eventq *);
	void (*p_ble_npl_event_init)(struct ble_npl_event *, ble_npl_event_fn *, void *);
	void (*p_ble_npl_event_deinit)(struct ble_npl_event *);
	void (*p_ble_npl_event_reset)(struct ble_npl_event *);
	bool (*p_ble_npl_event_is_queued)(struct ble_npl_event *);
	void * (*p_ble_npl_event_get_arg)(struct ble_npl_event *);
	void (*p_ble_npl_event_set_arg)(struct ble_npl_event *, void *);
	ble_npl_error_t (*p_ble_npl_mutex_init)(struct ble_npl_mutex *);
	ble_npl_error_t (*p_ble_npl_mutex_deinit)(struct ble_npl_mutex *);
	ble_npl_error_t (*p_ble_npl_mutex_pend)(struct ble_npl_mutex *, ble_npl_time_t);
	ble_npl_error_t (*p_ble_npl_mutex_release)(struct ble_npl_mutex *);
	ble_npl_error_t (*p_ble_npl_sem_init)(struct ble_npl_sem *, uint16_t);
	ble_npl_error_t (*p_ble_npl_sem_deinit)(struct ble_npl_sem *);
	ble_npl_error_t (*p_ble_npl_sem_pend)(struct ble_npl_sem *, ble_npl_time_t);
	ble_npl_error_t (*p_ble_npl_sem_release)(struct ble_npl_sem *);
	uint16_t (*p_ble_npl_sem_get_count)(struct ble_npl_sem *);
	int (*p_ble_npl_callout_init)(struct ble_npl_callout *, struct ble_npl_eventq *, ble_npl_event_fn *, void *);
	ble_npl_error_t (*p_ble_npl_callout_reset)(struct ble_npl_callout *, ble_npl_time_t);
	void (*p_ble_npl_callout_stop)(struct ble_npl_callout *);
	void (*p_ble_npl_callout_deinit)(struct ble_npl_callout *);
	void (*p_ble_npl_callout_mem_reset)(struct ble_npl_callout *);
	bool (*p_ble_npl_callout_is_active)(struct ble_npl_callout *);
	ble_npl_time_t (*p_ble_npl_callout_get_ticks)(struct ble_npl_callout *);
	uint32_t (*p_ble_npl_callout_remaining_ticks)(struct ble_npl_callout *, ble_npl_time_t);
	void (*p_ble_npl_callout_set_arg)(struct ble_npl_callout *, void *);
	uint32_t (*p_ble_npl_time_get)(void);
	ble_npl_error_t (*p_ble_npl_time_ms_to_ticks)(uint32_t ms, ble_npl_time_t *);
	ble_npl_error_t (*p_ble_npl_time_ticks_to_ms)(ble_npl_time_t, uint32_t *);
	ble_npl_time_t (*p_ble_npl_time_ms_to_ticks32)(uint32_t);
	uint32_t (*p_ble_npl_time_ticks_to_ms32)(ble_npl_time_t);
	void (*p_ble_npl_time_delay)(ble_npl_time_t);
	void (*p_ble_npl_hw_set_isr)(int, uint32_t);
	uint32_t (*p_ble_npl_hw_enter_critical)(void);
	void (*p_ble_npl_hw_exit_critical)(uint32_t);
	uint32_t (*p_ble_npl_get_time_forever)(void);
	uint8_t (*p_ble_npl_hw_is_in_critical)(void);
	void (*p_ble_npl_eventq_put_to_front)(struct ble_npl_eventq *, struct ble_npl_event *);
} Esp32BtNpl_t;

/* Both tables remain live until controller shutdown. */
int Esp32BtRegisterNpl(Esp32BtExt_t *pExt, Esp32BtNpl_t *pNpl);
void Esp32BtBindNplWorker(Esp32BtExt_t *pExt, Esp32BtNpl_t *pNpl);
#endif
#ifdef __cplusplus
}
#endif
#endif
