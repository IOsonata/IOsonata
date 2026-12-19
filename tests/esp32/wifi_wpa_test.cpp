// SPDX-License-Identifier: MIT
// Copyright (c) 2026 I-SYST inc.
// Radio and hardware-timer fixtures for the production WPA port, timer adapter
// and unchanged vendor core.
#include <string.h>
#include "syslog.h"
#include "coredev/timer.h"
#include "net/wifi.h"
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
static TimerDev_t *s_pClock;
static TimerTrigEvtHandler_t s_Alarm;
static void *s_pAlarmArg;
static int64_t s_AlarmDue;
static WifiEvtQueHandler_t s_Run;
static uint32_t s_RunEvent;
static void *s_pRunArg;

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
int64_t Esp32WifiTime(void)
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
// Only the hardware alarm is modeled here. The production Wi-Fi timer
// adapter owns ETSTimer storage, ordering, cancellation and foreground dispatch.
static uint64_t Alarm(TimerDev_t *, int No, uint64_t Period, TIMER_TRIG_TYPE Type,
		TimerTrigEvtHandler_t Handler, void *pArg)
{
	if (No || !Period || Type != TIMER_TRIG_TYPE_SINGLE)
	{
		__builtin_trap();
	}
	s_Alarm = Handler;
	s_pAlarmArg = pArg;
	s_AlarmDue = s_Time + (Period + 999) / 1000;
	test_timer_period = (Period + 999) / 1000;
	return Period;
}
static void AlarmOff(TimerDev_t *, int)
{
	s_Alarm = nullptr;
}
static bool ClockOff(TimerDev_t *)
{
	s_Alarm = nullptr;
	s_pClock = nullptr;
	return true;
}
bool TimerInit(TimerDev_t *pTimer, const TimerCfg_t *)
{
	if (s_pClock)
	{
		return false;
	}
	s_pClock = pTimer;
	*pTimer = {};
	pTimer->EnableTrigger = Alarm;
	pTimer->DisableTrigger = AlarmOff;
	pTimer->PowerOff = ClockOff;
	return true;
}
bool WifiEvtQue(uint32_t Event, void *pArg, WifiEvtQueHandler_t Handler)
{
	if (s_Run)
	{
		return false;
	}
	s_Run = Handler;
	s_RunEvent = Event;
	s_pRunArg = pArg;
	return true;
}
static void Drain(void)
{
	WifiEvtQueHandler_t handler;
	unsigned i;

	for (i = 0; i < 64 && s_Run; i++)
	{
		handler = s_Run;
		s_Run = nullptr;
		handler(s_RunEvent, s_pRunArg);
	}
	if (s_Run)
	{
		__builtin_trap();
	}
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
	TimerCfg_t cfg = {};

	if (!Esp32WifiMemoryInit(&s_Osi, s_Pools, 3))
	{
		__builtin_trap();
	}
	s_Osi._is_from_isr = Isr;
	s_Osi._get_random = Random;
	s_Osi._log_writev = Log;
	if (!Esp32WifiTimerInit(&s_Osi, &cfg))
	{
		__builtin_trap();
	}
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
	Drain();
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
static void CountTimeout(void *pContext, void *pUser)
{
	if (pContext != (void *)1 || pUser != (void *)2)
	{
		__builtin_trap();
	}
	test_timeout_count++;
}
int test_timeout(unsigned Seconds)
{
	int result = eloop_register_timeout(Seconds, 0, CountTimeout, (void *)1, (void *)2);

	Drain();
	return result;
}
int test_cancel(void)
{
	int result = eloop_cancel_timeout(CountTimeout, ELOOP_ALL_CTX, (void *)2);

	Drain();
	return result;
}
void test_advance(unsigned Seconds)
{
	TimerTrigEvtHandler_t handler;

	Drain();
	s_Time += (int64_t)Seconds * 1000000;
	if (s_Alarm && s_AlarmDue <= s_Time)
	{
		handler = s_Alarm;
		s_Alarm = nullptr;
		test_isr = 1;
		handler(s_pClock, 0, s_pAlarmArg);
		test_isr = 0;
	}
	Drain();
}
unsigned test_alarm(void)
{
	return s_Alarm != nullptr;
}
int test_clock_restart(void)
{
	TimerCfg_t cfg = {};

	Drain();
	return Esp32WifiTimerShutdown() && Esp32WifiTimerInit(&s_Osi, &cfg);
}
}
