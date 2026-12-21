/**-------------------------------------------------------------------------
@file	bt_osi_esp32c3.h

@brief	ESP32-C3 controller callback tables and configuration layouts.

@author	Espressif Systems (Shanghai) CO LTD
@date	ESP-IDF v5.5.1

@license	Apache License 2.0

----------------------------------------------------------------------------*/
/* SPDX-License-Identifier: Apache-2.0 */
/* SPDX-FileCopyrightText: 2015-2025 Espressif Systems (Shanghai) CO LTD */
/* RV32 callback and configuration layouts adapted from ESP-IDF v5.5.1
 * components/bt/controller/esp32c3/bt.c and esp32c3/include/esp_bt.h. */
#ifndef IOSONATA_BT_OSI_ESP32C3_H
#define IOSONATA_BT_OSI_ESP32C3_H

#include <stdint.h>
#include <stddef.h>

typedef void (*BtHandler_t)(void *);

typedef struct {
	uint32_t _magic;
	uint32_t _version;
	int (*_interrupt_alloc)(int cpu_id, int source, BtHandler_t handler, void *arg, void **ret_handle);
	int (*_interrupt_free)(void *handle);
	void (*_interrupt_handler_set_rsv)(int interrupt_no, BtHandler_t fn, void *arg);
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
} BtOsi_t;

typedef struct {
	uint32_t magic;
	uint32_t version;
	uint16_t controller_task_stack_size;
	uint8_t controller_task_prio;
	uint8_t controller_task_run_cpu;
	uint8_t bluetooth_mode;
	uint8_t ble_max_act;
	uint8_t sleep_mode;
	uint8_t sleep_clock;
	uint8_t ble_st_acl_tx_buf_nb;
	uint8_t ble_hw_cca_check;
	uint16_t ble_adv_dup_filt_max;
	bool coex_param_en;
	uint8_t ce_len_type;
	bool coex_use_hooks;
	uint8_t hci_tl_type;
	void *hci_tl_funcs;
	uint8_t txant_dft;
	uint8_t rxant_dft;
	uint8_t txpwr_dft;
	uint32_t cfg_mask;
	uint8_t scan_duplicate_mode;
	uint8_t scan_duplicate_type;
	uint16_t normal_adv_size;
	uint16_t mesh_adv_size;
	uint8_t coex_phy_coded_tx_rx_time_limit;
	uint32_t hw_target_code;
	uint8_t slave_ce_len_min;
	uint8_t hw_recorrect_en;
	uint8_t cca_thresh;
	uint16_t scan_backoff_upperlimitmax;
	uint16_t dup_list_refresh_period;
	bool ble_50_feat_supp;
	uint8_t ble_cca_mode;
	uint8_t ble_data_lenth_zero_aux;
	uint8_t ble_chan_ass_en;
	uint8_t ble_ping_en;
	uint8_t ble_llcp_disc_flag;
	bool run_in_flash;
	bool dtm_en;
	bool enc_en;
	bool qa_test;
	bool connect_en;
	bool scan_en;
	bool ble_aa_check;
	uint32_t ble_log_mode_en;
	uint8_t ble_log_level;
	bool adv_en;
} BtConfig_t;

#if UINTPTR_MAX == UINT32_MAX
static_assert(sizeof(BtOsi_t) == 248);
static_assert(offsetof(BtOsi_t, _task_create) == 0x64);
static_assert(offsetof(BtConfig_t, hw_target_code) == 0x2c);
static_assert(sizeof(BtConfig_t) == 80);
#endif
#endif
