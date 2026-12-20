/**-------------------------------------------------------------------------
@file	wifi_wpa_driver_esp32c6.cpp

@brief	Connect the pinned WPA supplicant to the IOsonata C6 MAC.

@author	Hoang Nguyen Hoan
@date	Dec. 19, 2026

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
#include "wifi_sta_esp32c6.h"
#include "phy_esp32.h"
extern "C" {
#include "utils/includes.h"
#include "utils/common.h"
#include "rsn_supp/wpa.h"
#include "esp_wpas_glue.h"
#include "esp_wifi_driver.h"
}

// Only the pinned upstream supplicant uses these esp_wifi_* names. They end
// here at the IOsonata station; no Espressif MAC or net80211 binary is linked.
static const Esp32WifiOsi_t *s_pOsi;
static wpa_funcs *s_pFunctions;
static eapol_txcb_t s_TxDone;
static Esp32WifiNetworkCfg_t s_Config;
static wifi_ssid s_Ssid;
static uint8_t s_Pmk[32];
static uint8_t s_Rsn[258];
static uint8_t s_AssocIe[258];
static size_t s_AssocLength;
static uint8_t s_Reset;
static bool s_Pmf;
static bool s_Sha256;
static bool s_Attached;

static void Wipe(void *pData, size_t Length)
{
	volatile uint8_t *p = (volatile uint8_t *)pData;

	while (Length--)
	{
		*p++ = 0;
	}
}

bool Esp32WifiSupplicantBegin(const Esp32WifiOsi_t *pOsi,
	const Esp32WifiNetworkCfg_t *pCfg, const uint8_t *pBssid,
	const uint8_t *pRsn, size_t Length, bool Pmf, bool Sha256)
{
	int result;

	if (!s_pFunctions || Length > sizeof(s_Rsn) || !pOsi || !pCfg || !pRsn)
	{
		return false;
	}
	if (s_Attached && !s_pFunctions->wpa_sta_deinit())
	{
		return false;
	}
	s_Attached = false;
	s_pOsi = pOsi;
	Wipe(s_Pmk, sizeof(s_Pmk));
	s_Config = *pCfg;
	s_Ssid = {};
	s_Ssid.len = strnlen(pCfg->Ssid, 32);
	memcpy(s_Ssid.ssid, pCfg->Ssid, s_Ssid.len);
	s_Pmf = Pmf;
	s_Sha256 = Sha256;
	s_Reset = 1;
	if (!s_pFunctions->wpa_sta_init())
	{
		return false;
	}
	s_Attached = true;
	memcpy(s_Rsn, pRsn, Length);
	gWpaSm.ap_rsn_ie = s_Rsn;
	gWpaSm.ap_rsn_ie_len = Length;
	result = s_pFunctions->wpa_sta_connect((uint8_t *)pBssid);
	if (result || !gWpaSm.assoc_wpa_ie || gWpaSm.assoc_wpa_ie_len > sizeof(s_AssocIe))
	{
		return false;
	}
	// set_assoc_ie registers its backing buffer before wpa_gen_wpa_ie fills
	// it. Copy the completed RSNE here, excluding that buffer's two-byte
	// private prefix, rather than snapshotting the registration callback.
	s_AssocLength = gWpaSm.assoc_wpa_ie_len;
	memcpy(s_AssocIe, gWpaSm.assoc_wpa_ie, s_AssocLength);
	return true;
}

const uint8_t *Esp32WifiSupplicantIe(size_t *pLength)
{
	*pLength = s_AssocLength;
	return s_AssocIe;
}

void Esp32WifiSupplicantDisconnect(uint8_t Reason)
{
	if (s_Attached)
	{
		s_pFunctions->wpa_sta_disconnected_cb(Reason);
		s_pFunctions->wpa_sta_deinit();
		s_Attached = false;
	}
	Wipe(&s_Config, sizeof(s_Config));
	Wipe(s_Pmk, sizeof(s_Pmk));
	s_AssocLength = 0;
}

void Esp32WifiSupplicantRx(const uint8_t *pSource, const uint8_t *pData, size_t Length)
{
	if (s_Attached)
	{
		s_pFunctions->wpa_sta_rx_eapol((uint8_t *)pSource, (uint8_t *)pData, Length);
	}
}

void Esp32WifiSupplicantTx(uint8_t *pData, size_t Length, bool Failed)
{
	if (s_Attached && s_TxDone)
	{
		s_TxDone(pData, Length, Failed);
	}
}

void Esp32WifiSupplicantAssociated(const uint8_t *pBssid, const uint8_t *pBody, size_t Length)
{
	if (s_Attached)
	{
		s_pFunctions->wpa_sta_rx_mgmt(1, (uint8_t *)pBody, Length, (uint8_t *)pBssid, 0, 0, 0);
	}
}

extern "C" {
int esp_wifi_register_wpa_cb_internal(wpa_funcs *pFuncs)
{
	if (s_pFunctions || !pFuncs)
	{
		return -1;
	}
	s_pFunctions = pFuncs;
	return 0;
}

int esp_wifi_unregister_wpa_cb_internal(void)
{
	// Registration storage is allocated by the existing WPA adapter.
	if (s_pFunctions)
	{
		if (!s_pOsi)
		{
			return -1;
		}
		s_pOsi->_free(s_pFunctions);
		s_pFunctions = nullptr;
	}
	Wipe(&s_Config, sizeof(s_Config));
	Wipe(s_Pmk, sizeof(s_Pmk));
	s_pOsi = nullptr;
	s_Attached = false;
	return 0;
}

int esp_wifi_register_mgmt_frame_internal(uint32_t, uint32_t)
{
	return 0; // Management is delivered by the station's single RX owner.
}
int esp_wifi_register_eapol_txdonecb_internal(eapol_txcb_t Callback)
{
	s_TxDone = Callback;
	return 0;
}
uint16_t esp_wifi_get_spp_attrubute_internal(uint8_t)
{
	return 0; // This station does not advertise A-MSDU support.
}
uint8_t esp_wifi_sta_get_prof_authmode_internal(void)
{
	return s_Sha256 ? WPA2_AUTH_PSK_SHA256 : WPA2_AUTH_PSK;
}
uint8_t esp_wifi_sta_get_pairwise_cipher_internal(void)
{
	return WIFI_WPA_ALG_CCMP;
}
uint8_t esp_wifi_sta_get_group_cipher_internal(void)
{
	return WIFI_WPA_ALG_CCMP;
}
bool esp_wifi_sta_prof_is_rsn_internal(void)
{
	return true;
}
bool esp_wifi_sta_prof_is_wpa2_internal(void)
{
	return true;
}
struct wifi_ssid *esp_wifi_sta_get_prof_ssid_internal(void)
{
	return &s_Ssid;
}
uint8_t *esp_wifi_sta_get_prof_password_internal(void)
{
	return (uint8_t *)s_Config.Password;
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
	return 0; // RAM credentials only; no NVM or bond storage ownership.
}
int esp_wifi_get_macaddr_internal(uint8_t Interface, uint8_t *pMac)
{
	if (Interface || !pMac)
	{
		return -1;
	}
	Esp32PhyMac(pMac);
	return 0;
}
uint16_t esp_wifi_sta_pmf_enabled(void)
{
	return s_Pmf;
}
wifi_cipher_type_t esp_wifi_sta_get_mgmt_group_cipher(void)
{
	return WIFI_CIPHER_TYPE_AES_CMAC128;
}
int esp_wifi_get_config(wifi_interface_t Interface, wifi_config_t *pCfg)
{
	if (Interface != WIFI_IF_STA || !pCfg)
	{
		return -1;
	}
	*pCfg = {};
	pCfg->sta.pmf_cfg = {s_Pmf, s_Config.bPmfRequired};
	return 0;
}
bool esp_wifi_sta_is_ap_notify_completed_rsne_internal(void)
{
	// Emit the complete pairwise/AKM/PMF RSNE; there is no binary MAC to
	// append fields to the upstream abbreviated group-cipher-only form.
	return true;
}
uint8_t esp_wifi_get_config_sae_pwe_h2e_internal(uint8_t)
{
	return 0; // SAE is outside this WPA2-Personal profile.
}
bool esp_wifi_skip_supp_pmkcaching(void)
{
	return true; // Each explicit Connect starts a fresh association.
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
	return 0; // IOsonata advances association after this preparation returns.
}
int esp_wifi_set_appie_internal(uint8_t Type, uint8_t *pIe, uint16_t Length, uint8_t)
{
	if (Type == WIFI_APPIE_RSN)
	{
		if (!pIe || Length > sizeof(s_AssocIe))
		{
			return -1;
		}
		// Filled by wpa_set_bss after this registration returns.
		return 0;
	}
	return Length ? -1 : 0; // No FT/SAE/RSNXE extension is advertised.
}
int esp_wifi_unset_appie_internal(uint8_t Type)
{
	if (Type == WIFI_APPIE_RSN)
	{
		s_AssocLength = 0;
	}
	return 0;
}
int esp_wifi_internal_tx(wifi_interface_t Interface, void *pData, uint16_t Length)
{
	return Interface == WIFI_IF_STA ? Esp32WifiFrameSend((const uint8_t *)pData, Length, true) : -1;
}
int esp_wifi_set_sta_key_internal(int Alg, uint8_t *pAddr, int Index, int,
	uint8_t *pSeq, size_t SeqLen, uint8_t *pKey, size_t Length, enum key_flag Flags)
{
	bool pairwise = (Flags & KEY_FLAG_PAIRWISE) != 0;

	if (Alg != WIFI_WPA_ALG_CCMP || Length != 16 || Index < 0 ||
		(pairwise && (!pAddr || memcmp(pAddr, gWpaSm.bssid, 6))) ||
		(!pairwise && !(Flags & KEY_FLAG_GROUP)))
	{
		return -1;
	}
	return Esp32WifiFrameKey(pairwise, Index, pKey, pSeq, SeqLen);
}
int esp_wifi_get_sta_key_internal(uint8_t *, int *, uint8_t *, int *, uint8_t *, size_t, enum key_flag)
{
	return -1; // The RSN supplicant retains its own key state; no key export.
}
int esp_wifi_set_igtk_internal(uint8_t Interface, const wifi_wpa_igtk_t *pKey)
{
	if (Interface || !pKey || !s_Pmf)
	{
		return -1;
	}
	return Esp32WifiFrameIgtk((unsigned)pKey->keyid[0] | ((unsigned)pKey->keyid[1] << 8),
		pKey->igtk, pKey->pn);
}
bool esp_wifi_auth_done_internal(void)
{
	return Esp32WifiStaAuthorize();
}
void esp_wifi_deauthenticate_internal(uint8_t Reason)
{
	Esp32WifiStaFail(Reason);
}
int esp_wifi_internal_issue_disconnect(uint8_t Reason)
{
	Esp32WifiStaFail(Reason);
	return 0;
}
}

void Esp32WifiSupplicantOwner(const Esp32WifiOsi_t *pOsi)
{
	s_pOsi = pOsi;
}
