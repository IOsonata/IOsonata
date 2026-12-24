/**-------------------------------------------------------------------------
@file	bt_osi_esp32c6.h

@brief	ESP32-C6, ESP32-C61 and ESP32-C5 controller callback tables and configuration layouts.

@author	Espressif Systems (Shanghai) CO LTD
@date	ESP-IDF v5.5.1

@license	Apache License 2.0

----------------------------------------------------------------------------*/
/* SPDX-License-Identifier: Apache-2.0 */
/* SPDX-FileCopyrightText: 2015-2025 Espressif Systems (Shanghai) CO LTD */
/* Private RV32 layouts from ESP-IDF v5.5.1 esp_bt.h, bt.c and nimble_npl.h.
 * Unused slots preserve offsets in controller 898f73c. */
// The C61 controller is built from the C6 sources without version_num and
// _esp_reset_modem (CONFIG_IDF_TARGET_ESP32C6 only in esp_bt.h and bt.c).
// The C5 controller (esp32c5-bt-lib, also 898f73c) has the C61 layout.
#ifndef IOSONATA_BT_OSI_ESP32C6_H
#define IOSONATA_BT_OSI_ESP32C6_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef void (*Esp32BtHandler_t)(void *);

typedef struct {
	uint32_t config_version;
	uint16_t ble_ll_resolv_list_size;
	uint16_t ble_hci_evt_hi_buf_count;
	uint16_t ble_hci_evt_lo_buf_count;
	uint8_t ble_ll_sync_list_cnt;
	uint8_t ble_ll_sync_cnt;
	uint16_t ble_ll_rsp_dup_list_count;
	uint16_t ble_ll_adv_dup_list_count;
	uint8_t ble_ll_tx_pwr_dbm;
	uint64_t rtc_freq;
	uint16_t ble_ll_sca;
	uint8_t ble_ll_scan_phy_number;
	uint16_t ble_ll_conn_def_auth_pyld_tmo;
	uint8_t ble_ll_jitter_usecs;
	uint16_t ble_ll_sched_max_adv_pdu_usecs;
	uint16_t ble_ll_sched_direct_adv_max_usecs;
	uint16_t ble_ll_sched_adv_max_usecs;
	uint16_t ble_scan_rsp_data_max_len;
	uint8_t ble_ll_cfg_num_hci_cmd_pkts;
	uint32_t ble_ll_ctrl_proc_timeout_ms;
	uint16_t nimble_max_connections;
	uint8_t ble_whitelist_size;
	uint16_t ble_acl_buf_size;
	uint16_t ble_acl_buf_count;
	uint16_t ble_hci_evt_buf_size;
	uint16_t ble_multi_adv_instances;
	uint16_t ble_ext_adv_max_size;
	uint16_t controller_task_stack_size;
	uint8_t controller_task_prio;
	uint8_t controller_run_cpu;
	uint8_t enable_qa_test;
	uint8_t enable_bqb_test;
	uint8_t enable_tx_cca;
	uint8_t cca_rssi_thresh;
	uint8_t sleep_en;
	uint8_t coex_phy_coded_tx_rx_time_limit;
	uint8_t dis_scan_backoff;
	uint8_t ble_scan_classify_filter_enable;
	uint8_t cca_drop_mode;
	int8_t cca_low_tx_pwr;
	uint8_t main_xtal_freq;
#if defined(ESP32C6)
	uint32_t version_num;
#endif
	uint8_t cpu_freq_mhz;
	uint8_t ignore_wl_for_direct_adv;
	uint8_t enable_pcl;
	uint8_t csa2_select;
	uint8_t enable_csr;
	uint8_t ble_aa_check;
	uint8_t ble_llcp_disc_flag;
	uint16_t scan_backoff_upperlimitmax;
	uint8_t ble_chan_ass_en;
	uint8_t ble_data_lenth_zero_aux;
	uint8_t vhci_enabled;
	uint8_t ptr_check_enabled;
	uint8_t ble_adv_tx_options;
	uint8_t skip_unnecessary_checks_en;
	uint8_t fast_conn_data_tx_en;
	int8_t ch39_txpwr;
	uint8_t adv_rsv_cnt;
	uint8_t conn_rsv_cnt;
	uint32_t config_magic;
} esp_bt_controller_config_t;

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
	int (*_ecc_gen_key_pair)(uint8_t *pPublic, uint8_t *priv);
	int (*_ecc_gen_dh_key)(const uint8_t *remote_pub_key_x, const uint8_t *remote_pub_key_y,
	const uint8_t *local_priv_key, uint8_t *dhkey);
#if defined(ESP32C6)
	void (*_esp_reset_modem)(uint8_t mdl_opts, uint8_t start);
#endif
	uint32_t magic;
} Esp32BtExt_t;

struct ble_npl_event { void *event; };
struct ble_npl_eventq { void *eventq; };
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
	void (*unused_sync[9])(void);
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

typedef struct {
	uint32_t Magic;
	uint32_t Version;
	void (*WifiSleep)(bool);
	int (*Priority)(bool *, bool *);
	void (*Set)(uint32_t, uint32_t);
	void (*Clear)(uint32_t, uint32_t);
} Esp32BtCoex_t;

#if defined(ESP32C6)
static_assert(offsetof(esp_bt_controller_config_t, config_magic) == 112, "C6 controller config");
static_assert(sizeof(Esp32BtExt_t) == 52, "C6 external functions");
#elif defined(ESP32C61) || defined(ESP32C5)
// C61 and C5 archives 898f73c read config_magic at 104 and the table magic at 44.
static_assert(offsetof(esp_bt_controller_config_t, config_magic) == 104, "C61 and C5 controller config");
static_assert(sizeof(Esp32BtExt_t) == 48, "C61 and C5 external functions");
#else
#error "Controller layouts for ESP32C6, ESP32C61 and ESP32C5 only"
#endif
static_assert(sizeof(Esp32BtNpl_t) == 180, "C6 NPL functions");

#endif
