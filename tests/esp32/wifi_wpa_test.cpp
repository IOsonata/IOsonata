// SPDX-License-Identifier: MIT
// Copyright (c) 2026 I-SYST inc.
// Radio boundary fixture for the production WPA port and unchanged vendor core.
#include <string.h>
#include "syslog.h"
#include "wifi_wpa_esp32c6.h"
extern "C" {
#include "utils/includes.h"
#include "utils/common.h"
#include "utils/eloop.h"
#include "rsn_supp/wpa.h"
#include "common/ieee802_11_defs.h"
#include "esp_wifi_driver.h"
}
namespace std {
__attribute__((noreturn)) void __glibcxx_assert_fail(const char *, int, const char *, const char *) noexcept
{
	__builtin_trap();
}
}

static Esp32WifiOsi_t s_Osi;
static Esp32WifiCrypto_t s_Crypto;
static wpa_funcs *s_pFuncs;
static eapol_txcb_t s_TxDone;
static wifi_ssid s_Ssid = {4, {'I', 'E', 'E', 'E'}};
static uint8_t s_Password[65] = "f42c6fc52df0ebef9ebb4b90b38a5f902e83fe1b135a70e23aed762e9710a12e";
static uint8_t s_Pmk[32];
static uint8_t s_Mac[6] = {0x02, 0, 0, 0, 0, 1};
static uint8_t s_Bssid[6] = {0x02, 0, 0, 0, 0, 2};
static uint8_t s_Reset = 1;
static int64_t s_Time;
static unsigned s_Random;
alignas(8) static uint8_t s_Memory64[32 * 64];
alignas(8) static uint8_t s_Memory256[32 * 256];
alignas(8) static uint8_t s_Memory2048[8 * 2048];
static Esp32WifiMemPool_t s_Pools[] = {{s_Memory64, 64, 32}, {s_Memory256, 256, 32}, {s_Memory2048, 2048, 8}};
struct TimeoutFixture {
	void *pKey;
	void (*Callback)(void *);
	void *pArg;
	int64_t Due;
	bool Armed;
};
static TimeoutFixture s_Timers[64];

extern "C" {
void *__dso_handle;
unsigned test_heap;
unsigned test_crypto_calls;
unsigned test_logs;
unsigned test_tx_count;
unsigned test_tx_len;
unsigned test_keys;
unsigned test_auth;
unsigned test_deauth;
unsigned test_fail_key;
unsigned test_fail_reg;
unsigned test_isr;
unsigned test_auth_mode = WPA2_AUTH_PSK;
unsigned test_cipher = WIFI_WPA_ALG_CCMP;
unsigned test_pmf;
unsigned test_igtk_count;
uint8_t test_igtk[16];
unsigned test_timeout_count;
unsigned test_timer_period;
unsigned test_timer_fault;
uint8_t test_packet[1024];
uint8_t test_tx[1024];
uint8_t test_key_data[4][16];
unsigned test_key_index[4];
unsigned test_rsn_len;
uint8_t test_rsn[128];
void *_sbrk(int)
{
	test_heap++;
	return (void *)-1;
}
SysLog_t *SysLogGet(void)
{
	return nullptr;
}
int SysLogPrintf(SysLog_t *, const char *, ...)
{
	test_logs++;
	return 0;
}
}

static bool Isr(void)
{
	return test_isr;
}
static int64_t Time(void)
{
	return s_Time;
}
static void Log(unsigned, const char *, const char *, va_list)
{
	test_logs++;
}
static int Random(uint8_t *pData, size_t Size)
{
	size_t i;

	for (i = 0; i < Size; i++)
	{
		pData[i] = (uint8_t)(++s_Random);
	}
	return 0;
}
static TimeoutFixture *FindTimer(void *pKey)
{
	unsigned i;

	for (i = 0; i < 64; i++)
	{
		if (s_Timers[i].pKey == pKey)
		{
			return &s_Timers[i];
		}
	}
	return nullptr;
}
static void SetTimer(void *pKey, void *pFn, void *pArg)
{
	TimeoutFixture *timer = FindTimer(pKey);
	unsigned i;

	if (!timer)
	{
		for (i = 0; i < 64; i++)
		{
			if (!s_Timers[i].pKey)
			{
				timer = &s_Timers[i];
				break;
			}
		}
	}
	if (!timer)
	{
		__builtin_trap();
	}
	*timer = {pKey, (void (*)(void *))pFn, pArg, 0, false};
}
static void ArmTimer(void *pKey, uint32_t Usec, bool Repeat)
{
	TimeoutFixture *timer = FindTimer(pKey);

	if (!timer || !Usec || Repeat)
	{
		__builtin_trap();
	}
	timer->Due = s_Time + Usec;
	timer->Armed = true;
	test_timer_period = Usec;
}
static void DoneTimer(void *pKey)
{
	TimeoutFixture *timer = FindTimer(pKey);

	if (timer)
	{
		*timer = {};
	}
}
int32_t Esp32WifiTimerStatus(void)
{
	return test_timer_fault ? -4 : 0;
}

extern "C" {
int esp_wifi_register_wpa_cb_internal(wpa_funcs *pFuncs)
{
	if (test_fail_reg == 2)
	{
		return -12;
	}
	s_pFuncs = pFuncs;
	return 0;
}
int esp_wifi_unregister_wpa_cb_internal(void)
{
	if (test_fail_reg == 4)
	{
		return -14;
	}
	s_Osi._free(s_pFuncs);
	s_pFuncs = nullptr;
	return 0;
}
int esp_wifi_register_mgmt_frame_internal(uint32_t, uint32_t)
{
	return test_fail_reg == 1 ? -11 : 0;
}
int esp_wifi_register_eapol_txdonecb_internal(eapol_txcb_t Callback)
{
	if (test_fail_reg == 3)
	{
		return -13;
	}
	s_TxDone = Callback;
	return 0;
}
uint16_t esp_wifi_get_spp_attrubute_internal(uint8_t)
{
	return 0;
}
uint8_t esp_wifi_sta_get_prof_authmode_internal(void)
{
	return test_auth_mode;
}
uint8_t esp_wifi_sta_get_pairwise_cipher_internal(void)
{
	return test_cipher;
}
uint8_t esp_wifi_sta_get_group_cipher_internal(void)
{
	return test_cipher;
}
bool esp_wifi_sta_prof_is_rsn_internal(void)
{
	return test_auth_mode != NONE_AUTH;
}
struct wifi_ssid *esp_wifi_sta_get_prof_ssid_internal(void)
{
	return &s_Ssid;
}
uint8_t *esp_wifi_sta_get_prof_password_internal(void)
{
	return s_Password;
}
uint8_t *esp_wifi_sta_get_ap_info_prof_pmk_internal(void)
{
	return s_Pmk;
}
uint8_t esp_wifi_sta_get_reset_nvs_pmk_internal(void)
{
	return s_Reset;
}
uint8_t esp_wifi_sta_set_reset_nvs_pmk_internal(uint8_t Value)
{
	s_Reset = Value;
	return 0;
}
int esp_wifi_sta_update_ap_info_internal(void)
{
	return 0;
}
int esp_wifi_get_macaddr_internal(uint8_t, uint8_t *pMac)
{
	memcpy(pMac, s_Mac, 6);
	return 0;
}
uint16_t esp_wifi_sta_pmf_enabled(void)
{
	return test_pmf;
}
wifi_cipher_type_t esp_wifi_sta_get_mgmt_group_cipher(void)
{
	return WIFI_CIPHER_TYPE_AES_CMAC128;
}
int esp_wifi_get_config(wifi_interface_t, wifi_config_t *pCfg)
{
	*pCfg = {};
	pCfg->sta.pmf_cfg = {true, false};
	return 0;
}
bool esp_wifi_sta_is_ap_notify_completed_rsne_internal(void)
{
	return false;
}
uint8_t esp_wifi_get_config_sae_pwe_h2e_internal(uint8_t)
{
	return 0;
}
bool esp_wifi_skip_supp_pmkcaching(void)
{
	return false;
}
uint8_t *esp_wifi_sta_get_rsnxe(uint8_t *)
{
	return nullptr;
}
void esp_wifi_sta_disable_sae_pk_internal(void)
{
}
int esp_wifi_sta_connect_internal(const uint8_t *)
{
	return 0;
}
int esp_wifi_set_appie_internal(uint8_t, uint8_t *, uint16_t, uint8_t)
{
	return 0;
}
int esp_wifi_unset_appie_internal(uint8_t)
{
	return 0;
}
int esp_wifi_internal_tx(wifi_interface_t, void *pData, uint16_t Size)
{
	if (Size > sizeof(test_tx))
	{
		return -1;
	}
	memcpy(test_tx, pData, Size);
	test_tx_len = Size;
	test_tx_count++;
	return 0;
}
int esp_wifi_set_sta_key_internal(int Alg, uint8_t *, int Index, int, uint8_t *, size_t,
		uint8_t *pKey, size_t Length, enum key_flag)
{
	if (test_fail_key)
	{
		return -1;
	}
	if (Alg != WIFI_WPA_ALG_CCMP || Length != 16 || test_keys == 4)
	{
		__builtin_trap();
	}
	memcpy(test_key_data[test_keys], pKey, 16);
	test_key_index[test_keys++] = Index;
	return 0;
}
int esp_wifi_get_sta_key_internal(uint8_t *, int *, uint8_t *, int *, uint8_t *, size_t, enum key_flag)
{
	return -1;
}
int esp_wifi_set_igtk_internal(uint8_t Interface, const wifi_wpa_igtk_t *pKey)
{
	if (Interface != WIFI_IF_STA || pKey->keyid[0] != 4 || pKey->keyid[1])
	{
		__builtin_trap();
	}
	memcpy(test_igtk, pKey->igtk, 16);
	test_igtk_count++;
	return 0;
}
bool esp_wifi_auth_done_internal(void)
{
	test_auth++;
	return true;
}
void esp_wifi_deauthenticate_internal(uint8_t Reason)
{
	test_deauth = Reason;
}
int esp_wifi_internal_issue_disconnect(uint8_t Reason)
{
	test_deauth = Reason;
	return 0;
}

void test_prepare(void)
{
	if (!Esp32WifiMemoryInit(&s_Osi, s_Pools, 3))
	{
		__builtin_trap();
	}
	s_Osi._is_from_isr = Isr;
	s_Osi._esp_timer_get_time = Time;
	s_Osi._get_random = Random;
	s_Osi._log_writev = Log;
	s_Osi._timer_setfn = SetTimer;
	s_Osi._timer_arm_us = ArmTimer;
	s_Osi._timer_done = DoneTimer;
}
int test_init(void)
{
	if (!Esp32WifiCryptoInit(&s_Crypto, &s_Osi))
	{
		return -10;
	}
	return Esp32WifiWpaInit(&s_Osi, &s_Crypto);
}
int test_attach(void)
{
	return s_pFuncs->wpa_sta_init();
}
int test_connect(void)
{
	int result = s_pFuncs->wpa_sta_connect(s_Bssid);
	if (!result)
	{
		test_rsn_len = gWpaSm.assoc_wpa_ie_len;
		memcpy(test_rsn, gWpaSm.assoc_wpa_ie, test_rsn_len);
	}
	return result;
}
int test_associated(void)
{
	uint8_t frame[6] = {};
	return s_pFuncs->wpa_sta_rx_mgmt(WLAN_FC_STYPE_ASSOC_RESP, frame, 6, s_Bssid, -50, 1, 0);
}
int test_rx(unsigned Size)
{
	return s_pFuncs->wpa_sta_rx_eapol(s_Bssid, test_packet, Size);
}
void test_done(unsigned Failed)
{
	s_TxDone(test_tx + 14, test_tx_len - 14, Failed);
}
void test_disconnected(void)
{
	s_pFuncs->wpa_sta_disconnected_cb(3);
}
int test_stop(void)
{
	int result = Esp32WifiWpaShutdown();
	if (!result)
	{
		Esp32WifiCryptoShutdown();
	}
	return result;
}
unsigned test_free(void)
{
	return s_Osi._get_free_heap_size();
}
int test_status(void)
{
	return Esp32WifiWpaStatus();
}
static void CountTimeout(void *, void *)
{
	test_timeout_count++;
}
int test_timeout(unsigned Seconds)
{
	return eloop_register_timeout(Seconds, 0, CountTimeout, (void *)1, (void *)2);
}
int test_cancel(void)
{
	return eloop_cancel_timeout(CountTimeout, ELOOP_ALL_CTX, (void *)2);
}
void test_advance(unsigned Seconds)
{
	unsigned i;
	TimeoutFixture *timer;

	s_Time += (int64_t)Seconds * 1000000;
	for (i = 0; i < 64; i++)
	{
		timer = &s_Timers[i];
		if (timer->Armed && timer->Due <= s_Time)
		{
			timer->Armed = false;
			timer->Callback(timer->pArg);
		}
	}
}
unsigned test_timers(void)
{
	unsigned count = 0;
	unsigned i;

	for (i = 0; i < 64; i++)
	{
		count += s_Timers[i].pKey != nullptr;
	}
	return count;
}
}
