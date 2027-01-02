/**-------------------------------------------------------------------------
@file	wifi_nrf71.cpp

@brief	nRF7120 Wi-Fi firmware initialization, scanning and station management.

@author	Hoang Nguyen Hoan
@date	Jan. 2, 2027

@license

MIT License

Copyright (c) 2027, I-SYST inc., all rights reserved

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
// Installer/install_nrf71_wifi.py supplies Nordic's firmware message headers.
#if __has_include(<common/fw_if/nrf71_wifi_ctrl.h>)

#include <string.h>
#include "nrf.h"
#include "lib/nrfx_coredep.h"
#include "coredev/timer.h"
#include "crypto/crypto.h"
#include "wifi_nrf71.h"
#include <common/fw_if/nrf71_wifi_ctrl.h>

#define WIFI_BANDS			(NRF_WIFI_OP_BAND_2GHZ | NRF_WIFI_OP_BAND_5GHZ)
#define WIFI_MAX_AP			32

static_assert(sizeof(host_rpu_msg) == 12);
static_assert(sizeof(nrf_wifi_umac_hdr) == 36);
static_assert(sizeof(nrf_wifi_cmd_sys_init) == 268);
static_assert(sizeof(nrf_wifi_cmd_lmac_tuning_params) + sizeof(host_rpu_msg) <= WIFI_CMD_SIZE);
static_assert(sizeof(nrf_wifi_umac_cmd_change_macaddr) + sizeof(host_rpu_msg) <= WIFI_CMD_SIZE);
static_assert(sizeof(nrf_wifi_umac_cmd_chg_vif_state) + sizeof(host_rpu_msg) <= WIFI_CMD_SIZE);
static_assert(sizeof(nrf_wifi_umac_cmd_abort_scan) + sizeof(host_rpu_msg) <= WIFI_CMD_SIZE);
static_assert(sizeof(umac_display_results) * WIFI_MAX_AP <= sizeof(g_nRF71WifiMem.Scan));
static_assert(sizeof(nrf_wifi_umac_cmd_scan) + sizeof(host_rpu_msg) <= WIFI_CMD_SIZE);
static_assert(WIFI_RX_COUNT % MAX_NUM_OF_RX_QUEUES == 0);

static const char * const s_RfParams[] = {
	NRF_WIFI_PARAMS1, NRF_WIFI_PARAMS2, NRF_WIFI_PARAMS3, NRF_WIFI_PARAMS4,
	NRF_WIFI_PARAMS5, NRF_WIFI_PARAMS6, NRF_WIFI_PARAMS7, NRF_WIFI_PARAMS8,
	NRF_WIFI_PARAMS9, NRF_WIFI_PARAMS10, NRF_WIFI_PARAMS11, NRF_WIFI_PARAMS12,
	NRF_WIFI_PARAMS13, NRF_WIFI_PARAMS14, NRF_WIFI_PARAMS15, NRF_WIFI_PARAMS16,
	NRF_WIFI_PARAMS17, NRF_WIFI_PARAMS18, NRF_WIFI_PARAMS19, NRF_WIFI_PARAMS20,
	NRF_WIFI_PARAMS21, NRF_WIFI_PARAMS22
};

static_assert(sizeof(s_RfParams) / sizeof(s_RfParams[0]) == NUM_WIFI_PARAMS);

static const TimerCfg_t s_ClockCfg = {
	.DevNo = -1,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 1000000,
};

static TimerDev_t s_Clock;
static WifiDev_t *s_pDev;
static WifiCfg_t s_Cfg;
static WifiStatus_t s_Status;
static bool s_Notifying;
static bool s_Initialized;
static bool s_InterfaceUp;
static bool s_Scanning;
static bool s_Results;
static uint16_t s_Count;
alignas(4) static uint8_t s_Command[WIFI_AUTH_SIZE];

#define WIFI_TIMEOUT_SCAN_US		25000000UL
#define WIFI_TIMEOUT_AUTH_US		5000000UL
#define WIFI_TIMEOUT_WPA_US			10000000UL
#define WIFI_JOIN_WAIT_US			2000000UL
#define WIFI_JOIN_MAX_US			60000000UL

typedef enum {
	STATION_IDLE,
	STATION_SEARCH,
	STATION_AUTH,
	STATION_ASSOC,
	STATION_WPA,
	STATION_UP,
} WIFI_STATION;

typedef struct {
	const nrf_wifi_umac_event_new_scan_results *pEntry;
	const uint8_t *pIe;
	const uint8_t *pRsn;
	uint32_t IeLen;
	uint32_t RsnLen;
	int Signal;
	uint8_t Channel;
	bool bSha256;
	bool bPmf;
} WifiBss_t;

static_assert(sizeof(nrf_wifi_umac_cmd_auth) + sizeof(host_rpu_msg) <= WIFI_AUTH_SIZE);
static_assert(sizeof(nrf_wifi_umac_cmd_assoc) + sizeof(host_rpu_msg) <= WIFI_CMD_SIZE);
static_assert(sizeof(nrf_wifi_umac_cmd_chg_sta) + sizeof(host_rpu_msg) <= WIFI_CMD_SIZE);
static_assert(sizeof(nrf_wifi_umac_cmd_key) + sizeof(host_rpu_msg) <= WIFI_CMD_SIZE);
static_assert(sizeof(nrf_wifi_umac_cmd_disconn) + sizeof(host_rpu_msg) <= WIFI_CMD_SIZE);

static Crypto s_Crypto;
static WifiWpaDev_t s_Wpa;
static WifiNetworkCfg_t s_Network;
static WIFI_STATION s_State;
static uint32_t s_Frequency;
static uint64_t s_Deadline;
static uint64_t s_JoinTime;
static uint32_t s_JoinWait;
static bool s_Carrier;
static bool s_Authorized;
static bool s_Recover;
static bool s_Pmf;

static void PollLink(NetIntrfDev_t *pDev);
static int Start(void);
static bool Recover(void);
static bool RequestScan(bool bConnect);
static void ScanDone(const nrf_wifi_umac_event_scan_done *pDone);


static void Notify(WIFI_EVT Event, int Status, uint16_t Value)
{
	WifiEvtData_t data = {};

	if (s_Cfg.WifiEvtCB)
	{
		data.Status = Status;
		if (Event == WIFI_EVT_CONNECTED || Event == WIFI_EVT_DISCONNECTED)
		{
			data.Reason = Value;
			data.Channel = s_Network.Channel;
			data.Security = s_Network.Security;
			memcpy(data.Ssid, s_Network.Ssid, sizeof(data.Ssid));
			memcpy(data.Bssid, s_Network.Bssid, sizeof(data.Bssid));
		}
		else
		{
			data.Count = Value;
		}
		s_Notifying = true;
		s_Cfg.WifiEvtCB(s_pDev, Event, &data, s_Cfg.pContext);
		s_Notifying = false;
	}
}

static bool Address(uint8_t *pMac, uint32_t Low, uint32_t High)
{
	if (Low == UINT32_MAX || High == UINT32_MAX || (High & 0x10000) || !((Low | High) & 0xFFFFFF))
	{
		return false;
	}
	pMac[0] = High >> 16;
	pMac[1] = High >> 8;
	pMac[2] = High;
	pMac[3] = Low >> 16;
	pMac[4] = Low >> 8;
	pMac[5] = Low;

	return true;
}

static bool MacAddress(uint8_t *pMac)
{
	uint32_t low;
	uint32_t high;

	if (Address(pMac, NRF_UICR->MACADDR[0].LOW, NRF_UICR->MACADDR[0].HIGH) ||
		Address(pMac, NRF_FICR->MACADDR[0].LOW, NRF_FICR->MACADDR[0].HIGH))
	{
		return true;
	}

	// Parts without a programmed address use a local unicast address.
	low = NRF_FICR->INFO.DEVICEID[0];
	high = NRF_FICR->INFO.DEVICEID[1];
	if ((low == UINT32_MAX && high == UINT32_MAX) || !(low | high))
	{
		return false;
	}
	high = (high & 0xFCFFFFUL) | 0x020000UL;

	return Address(pMac, low & 0xFFFFFFUL, high);
}

static uint8_t HexDigit(char Digit)
{
	if (Digit >= '0' && Digit <= '9')
	{
		return Digit - '0';
	}
	return (Digit & 0xDF) - 'A' + 10;
}

static bool RadioParams(nrf_wifi_cmd_sys_init *pInit)
{
	unsigned int i;
	unsigned int pos = 0;
	const char *p;
	uint8_t *pRf = g_nRF71WifiMem.Rf;
	uint8_t *pLimit;

	for (i = 0; i < NUM_WIFI_PARAMS; i++)
	{
		pos = (pos + 3U) & ~3U;
		p = s_RfParams[i];
		pInit->sys_params.rf_params_addr[i] = (uint32_t)&pRf[pos];
		while (*p)
		{
			if (pos >= sizeof(g_nRF71WifiMem.Rf) || !p[1])
			{
				return false;
			}
			pRf[pos++] = (HexDigit(p[0]) << 4) | HexDigit(p[1]);
			p += 2;
		}
	}

	// DK power limits in dBm. Category 3 has DSSS, MCS7 and MCS0 limits.
	pLimit = (uint8_t *)pInit->sys_params.rf_params_addr[2];
	pLimit[0] = 21;
	pLimit[2] = 16;
	pLimit[3] = 16;
	pLimit[7] = 13;
	pLimit[8] = 13;
	pLimit[9] = 12;
	pLimit[10] = 13;
	pLimit[11] = 13;
	pLimit[12] = 12;

	// DK antenna gain is zero. No additional band edge reduction.
	memset((void *)pInit->sys_params.rf_params_addr[8], 31, 35);
	memset((void *)pInit->sys_params.rf_params_addr[9], 0, 5);

	return true;
}

static void *Command(int Type, uint32_t Id, uint32_t Size)
{
	host_rpu_msg *pMsg = (host_rpu_msg *)s_Command;
	nrf_wifi_sys_head *pSys = (nrf_wifi_sys_head *)(s_Command + sizeof(*pMsg));
	nrf_wifi_umac_hdr *pHdr = (nrf_wifi_umac_hdr *)(s_Command + sizeof(*pMsg));

	memset(s_Command, 0, sizeof(*pMsg) + Size);
	pMsg->hdr.len = sizeof(*pMsg) + Size;
	pMsg->type = Type;
	if (Type == NRF_WIFI_HOST_RPU_MSG_TYPE_SYSTEM)
	{
		pSys->cmd_event = Id;
		pSys->len = Size;
	}
	else
	{
		pHdr->cmd_evnt = Id;
		if (Id != NRF_WIFI_UMAC_CMD_CONFIG_RX_BUF)
		{
			// Station interface 0 is created by UMAC at startup.
			pHdr->ids.valid_fields = NRF_WIFI_INDEX_IDS_WDEV_ID_VALID;
		}
	}
	return s_Command + sizeof(*pMsg);
}

static bool Send(bool bKey = false)
{
	host_rpu_msg *pMsg = (host_rpu_msg *)s_Command;

	return nRF71WifiIpcSend(pMsg, pMsg->hdr.len, bKey);
}

static bool InitCommand(void)
{
	nrf_wifi_cmd_sys_init *pInit;
	unsigned int i;

	pInit = (nrf_wifi_cmd_sys_init *)Command(NRF_WIFI_HOST_RPU_MSG_TYPE_SYSTEM,
											NRF_WIFI_CMD_INIT, sizeof(*pInit));
	if (!RadioParams(pInit))
	{
		return false;
	}
	pInit->sys_params.phy_calib = NRF_WIFI_DEF_PHY_CALIB;
	pInit->sys_params.hw_bringup_time = HW_DELAY;
	pInit->sys_params.sw_bringup_time = SW_DELAY;
	pInit->sys_params.bcn_time_out = BCN_TIMEOUT;
	pInit->sys_params.calib_sleep_clk = CALIB_SLEEP_CLOCK_ENABLE;
	pInit->sys_params.vtf_buffer_addr = (uint32_t)&g_nRF71WifiMem.Vtf[1];
	pInit->discon_timeout = 20;
	pInit->watchdog_timer_val = 0xFFFFFF;
	pInit->op_band = WIFI_BANDS;
	pInit->display_scan_bss_limit = WIFI_MAX_AP;
	pInit->max_ps_poll_fail_cnt = 10;
	pInit->disable_beamforming = 1;
	pInit->ps_exit_strategy = EVERY_TIM;
	memcpy(pInit->country_code, s_Cfg.Country, 2);

	for (i = 0; i < MAX_NUM_OF_RX_QUEUES; i++)
	{
		pInit->rx_buf_pools[i].buf_sz = WIFI_RX_SIZE;
		pInit->rx_buf_pools[i].num_bufs = WIFI_RX_COUNT / MAX_NUM_OF_RX_QUEUES;
	}
	pInit->data_config_params.aggregation = 1;
	pInit->data_config_params.wmm = 1;
	pInit->data_config_params.max_num_tx_agg_sessions = 4;
	pInit->data_config_params.max_num_rx_agg_sessions = 8;
	pInit->data_config_params.max_tx_aggregation = 4;
	pInit->data_config_params.reorder_buf_size = WIFI_RX_COUNT / 2;
	pInit->data_config_params.max_rxampdu_size = MAX_RX_AMPDU_SIZE_64KB;
	pInit->temp_vbat_config_params.temp_based_calib_en = NRF_WIFI_TEMP_CALIB_ENABLE;
	pInit->temp_vbat_config_params.temp_calib_bitmap = NRF_WIFI_DEF_PHY_TEMP_CALIB;
	pInit->temp_vbat_config_params.vbat_calibp_bitmap = NRF_WIFI_DEF_PHY_VBAT_CALIB;
	pInit->temp_vbat_config_params.temp_vbat_mon_period = NRF_WIFI_TEMP_CALIB_PERIOD;
	pInit->temp_vbat_config_params.vth_low = NRF_WIFI_VBAT_LOW;
	pInit->temp_vbat_config_params.vth_hi = NRF_WIFI_VBAT_HIGH;
	pInit->temp_vbat_config_params.vth_very_low = NRF_WIFI_VBAT_VERYLOW;
	pInit->temp_vbat_config_params.temp_threshold = NRF_WIFI_TEMP_CALIB_THRESHOLD;

	return Send();
}

static bool LmacConfig(void)
{
	nrf_wifi_cmd_lmac_tuning_params *pCmd;

	pCmd = (nrf_wifi_cmd_lmac_tuning_params *)Command(NRF_WIFI_HOST_RPU_MSG_TYPE_SYSTEM,
										NRF_WIFI_CMD_LMAC_TUNING_PARAMS, sizeof(*pCmd));
	pCmd->params.ofdm_sifs_value = NRF_WIFI_LMAC_OFDM_SIFS_VALUE;
	pCmd->params.dsss_sifs_value = NRF_WIFI_LMAC_DSSS_SIFS_VALUE;
	pCmd->params.internal_recovery_enable = 1;
	pCmd->params.ack_margin = NRF_WIFI_LMAC_ACK_MARGIN_VALUE;
	pCmd->params.data_path_watch_dog_timer = NRF_WIFI_LMAC_DATA_PATH_WATCH_DOG_TIMER_VALUE;
	pCmd->params.bcst_wait_period = NRF_WIFI_LMAC_BCST_WAIT_PERIOD_VALUE;
	pCmd->params.inactivity_timer_after_rx = NRF_WIFI_LMAC_INACTIVITY_TIMER_AFTER_RX_VALUE;
	pCmd->params.tsf_correction_enable = 1;
	pCmd->params.allowed_bcn_miss_before_wakeup = NRF_WIFI_LMAC_ALLOWED_BCN_MISS_BEFORE_WAKEUP_VALUE;
	pCmd->params.beacon_wait_time = NRF_WIFI_LMAC_BEACON_WAIT_TIME_VALUE;
	pCmd->params.raw_tx_inactivity_timer = NRF_WIFI_LMAC_RAW_TX_INACTIVITY_TIMER_VALUE;
	pCmd->params.connection_inactivity_timer = NRF_WIFI_LMAC_PRE_CONNECTION_INACTIVITY_TIMER_VALUE;

	return Send();
}

static bool RxBuffers(uint32_t Mask)
{
	nrf_wifi_cmd_rx_buf_info *pCmd;
	nrf_wifi_rx_buf *pInfo;
	unsigned int i;
	uint32_t size = sizeof(*pCmd) + __builtin_popcount(Mask) * sizeof(nrf_wifi_rx_buf);

	static_assert(sizeof(*pCmd) + WIFI_RX_COUNT * sizeof(nrf_wifi_rx_buf) + sizeof(host_rpu_msg) <= WIFI_CMD_SIZE);
	pCmd = (nrf_wifi_cmd_rx_buf_info *)Command(NRF_WIFI_HOST_RPU_MSG_TYPE_UMAC,
											  NRF_WIFI_UMAC_CMD_CONFIG_RX_BUF, size);
	pInfo = (nrf_wifi_rx_buf *)(s_Command + sizeof(host_rpu_msg) + sizeof(*pCmd));
	for (i = 0; i < WIFI_RX_COUNT; i++)
	{
		if (Mask & (1UL << i))
		{
			pInfo->skb_pointer = (uint32_t)g_nRF71WifiMem.Packet[i];
			pInfo->skb_desc_no = i;
			pInfo++;
			pCmd->rx_buf_num++;
		}
	}

	return Send();
}

static bool InterfaceEnable(void)
{
	nrf_wifi_umac_cmd_change_macaddr *pAddr;
	nrf_wifi_umac_cmd_chg_vif_state *pState;

	pAddr = (nrf_wifi_umac_cmd_change_macaddr *)Command(NRF_WIFI_HOST_RPU_MSG_TYPE_UMAC,
										NRF_WIFI_UMAC_CMD_CHANGE_MACADDR, sizeof(*pAddr));
	memcpy(pAddr->macaddr_info.mac_addr, s_pDev->MacAddr, NET_INTRF_ADDR_SIZE);
	if (!Send())
	{
		return false;
	}
	pState = (nrf_wifi_umac_cmd_chg_vif_state *)Command(NRF_WIFI_HOST_RPU_MSG_TYPE_UMAC,
										NRF_WIFI_UMAC_CMD_SET_IFFLAGS, sizeof(*pState));
	pState->info.state = 1;

	return Send();
}

static WIFI_SECURITY Security(int Mode)
{
	switch (Mode)
	{
		case NRF_WIFI_OPEN:
			return WIFI_SECURITY_OPEN;
		case NRF_WIFI_WEP:
			return WIFI_SECURITY_WEP;
		case NRF_WIFI_WPA:
			return WIFI_SECURITY_WPA_PSK;
		case NRF_WIFI_WPA2:
		case NRF_WIFI_WPA2_256:
			return WIFI_SECURITY_WPA2_PSK;
		case NRF_WIFI_WPA3_HNP:
		case NRF_WIFI_WPA3_H2E:
		case NRF_WIFI_WPA3_AUTO:
		case NRF_WIFI_WPA3_FT_SAE:
			return WIFI_SECURITY_WPA3_PSK;
		case NRF_WIFI_EAP:
		case NRF_WIFI_FT_EAP:
		case NRF_WIFI_EAP_TLS_SHA256:
		case NRF_WIFI_EAP_SUITEB_SHA256:
		case NRF_WIFI_EAP_SUITEB_SHA384:
		case NRF_WIFI_FT_EAP_SHA384:
			return WIFI_SECURITY_ENTERPRISE;
		case NRF_WIFI_OWE:
			return WIFI_SECURITY_OWE;
		default:
			return WIFI_SECURITY_UNKNOWN;
	}
}

// The IP owner calls PollLink. Read the running 1 MHz system counter
// without taking another timer or compare channel.
static uint64_t Now(void)
{
	uint32_t low;
	uint32_t high;

	do {
		low = NRF_GRTC->SYSCOUNTER[0].SYSCOUNTERL;
		high = NRF_GRTC->SYSCOUNTER[0].SYSCOUNTERH;
	} while (high & (GRTC_SYSCOUNTER_SYSCOUNTERH_BUSY_Msk | GRTC_SYSCOUNTER_SYSCOUNTERH_OVERFLOW_Msk));

	return ((uint64_t)(high & GRTC_SYSCOUNTER_SYSCOUNTERH_VALUE_Msk) << 32) | low;
}

static void Backoff(void)
{
	s_JoinTime = Now() + s_JoinWait;
	s_JoinWait *= 2;
	if (s_JoinWait > WIFI_JOIN_MAX_US)
	{
		s_JoinWait = WIFI_JOIN_MAX_US;
	}
}

static bool Individual(const uint8_t *pAddr)
{
	unsigned int i;
	uint8_t value = 0;

	for (i = 0; i < NET_INTRF_ADDR_SIZE; i++)
	{
		value |= pAddr[i];
	}
	return value && !(pAddr[0] & 1);
}

static bool NetworkValid(const WifiNetworkCfg_t *pNetwork)
{
	size_t len;
	size_t i;
	uint8_t c;

	if (!pNetwork || pNetwork->Security != WIFI_SECURITY_WPA2_PSK || !pNetwork->Ssid[0] ||
		!memchr(pNetwork->Ssid, 0, sizeof(pNetwork->Ssid)) ||
		(pNetwork->bBssid && !Individual(pNetwork->Bssid)) ||
		(pNetwork->Channel > 14 && pNetwork->Channel < 32) || pNetwork->Channel > 177)
	{
		return false;
	}

	len = strnlen(pNetwork->Password, sizeof(pNetwork->Password));
	if (len < 8 || len > 64)
	{
		return false;
	}
	for (i = 0; i < len; i++)
	{
		c = pNetwork->Password[i];
		if (c < 32 || c > 126 || (len == 64 && !(c >= '0' && c <= '9') &&
			!(c >= 'a' && c <= 'f') && !(c >= 'A' && c <= 'F')))
		{
			return false;
		}
	}
	return true;
}

static uint8_t Channel(uint32_t Frequency)
{
	if (Frequency == 2484)
	{
		return 14;
	}
	if (Frequency >= 2412 && Frequency <= 2472 && (Frequency - 2407) % 5 == 0)
	{
		return (Frequency - 2407) / 5;
	}
	if (Frequency >= 5160 && Frequency <= 5885 && Frequency % 5 == 0)
	{
		return (Frequency - 5000) / 5;
	}
	return 0;
}

static bool Match(WifiBss_t *pBss)
{
	const nrf_wifi_umac_event_new_scan_results *pEntry = pBss->pEntry;
	const uint8_t *p = pBss->pIe;
	uint32_t left = pBss->IeLen;
	uint32_t len;
	bool ssid = false;
	WifiRsn_t rsn;

	pBss->Channel = Channel(pEntry->frequency);
	if (!pBss->Channel || (s_Network.Channel && s_Network.Channel != pBss->Channel) ||
		!Individual(pEntry->mac_addr) || (s_Network.bBssid &&
		 memcmp(s_Network.Bssid, pEntry->mac_addr, NET_INTRF_ADDR_SIZE)))
	{
		return false;
	}
	while (left)
	{
		if (left < 2 || p[1] > left - 2)
		{
			return false;
		}
		len = p[1];
		if (p[0] == 0)
		{
			if (ssid || len != strlen(s_Network.Ssid) || memcmp(p + 2, s_Network.Ssid, len))
			{
				return false;
			}
			ssid = true;
		}
		else if (p[0] == 48)
		{
			if (pBss->pRsn || !WifiRsnParse(p, len + 2, &rsn))
			{
				return false;
			}
			pBss->pRsn = p;
			pBss->RsnLen = len + 2;
		}
		p += len + 2;
		left -= len + 2;
	}
	if (!ssid || !pBss->pRsn || rsn.GroupCipher != WIFI_RSN_CIPHER_CCMP ||
		!(rsn.PairwiseCiphers & (1UL << WIFI_RSN_CIPHER_CCMP)))
	{
		return false;
	}
	pBss->bPmf = (rsn.Capabilities & WIFI_RSN_CAP_MFPC) != 0;
	pBss->bSha256 = (rsn.AkmSuites & (1UL << WIFI_RSN_AKM_PSK_SHA256)) != 0;
	if ((!pBss->bPmf && (s_Network.bPmfRequired || (rsn.Capabilities & WIFI_RSN_CAP_MFPR))) ||
		(pBss->bPmf && rsn.MgmtGroupCipher != WIFI_RSN_CIPHER_BIP_CMAC) ||
		(!pBss->bSha256 && !(rsn.AkmSuites & (1UL << WIFI_RSN_AKM_PSK))))
	{
		return false;
	}
	pBss->Signal = -128;
	if (pEntry->signal.signal_type == NRF_WIFI_SIGNAL_TYPE_MBM)
	{
		pBss->Signal = (int32_t)pEntry->signal.signal.mbm_signal / 100;
	}
	else if (pEntry->signal.signal_type == NRF_WIFI_SIGNAL_TYPE_UNSPEC)
	{
		pBss->Signal = (int8_t)pEntry->signal.signal.unspec_signal;
	}
	return true;
}

// Unlike the display scan, a connection scan returns a packed list with
// variable length probe response and beacon information elements.
static bool Select(const nrf_wifi_umac_event_scan_done *pDone, WifiBss_t *pBest)
{
	const uint8_t *p = g_nRF71WifiMem.Scan;
	uint32_t left = sizeof(g_nRF71WifiMem.Scan);
	const nrf_wifi_umac_event_new_scan_results *pEntry;
	WifiBss_t bss;
	unsigned int i;

	if (pDone->status || pDone->scan_type != SCAN_CONNECT || pDone->scan_db_addr != (uint32_t)p)
	{
		return false;
	}
	for (i = 0; i < pDone->scan_results_cnt; i++)
	{
		if (left < sizeof(*pEntry))
		{
			return false;
		}
		pEntry = (const nrf_wifi_umac_event_new_scan_results *)p;
		left -= sizeof(*pEntry);
		if (pEntry->ies_len > left || pEntry->beacon_ies_len > left - pEntry->ies_len)
		{
			return false;
		}
		bss = {};
		bss.pEntry = pEntry;
		bss.pIe = pEntry->ies;
		bss.IeLen = pEntry->ies_len ? pEntry->ies_len : pEntry->beacon_ies_len;
		if (Match(&bss) && (!pBest->pEntry || bss.Signal > pBest->Signal))
		{
			*pBest = bss;
		}
		left -= pEntry->ies_len + pEntry->beacon_ies_len;
		p = pEntry->ies + pEntry->ies_len + pEntry->beacon_ies_len;
	}
	return pBest->pEntry != nullptr;
}

static bool Key(WifiWpaDev_t *pDev, WIFI_WPA_KEY_TYPE Type, uint8_t Id,
				const uint8_t *pKey, const uint8_t *pSeq)
{
	nrf_wifi_umac_cmd_key *pCmd;
	nrf_wifi_umac_key_info *pInfo;
	bool ok;

	if (!nRF71WifiKeyLoad(Type, Id, pKey))
	{
		s_Status.Error = WIFI_ERROR_KEYS;
		return false;
	}
	pCmd = (nrf_wifi_umac_cmd_key *)Command(NRF_WIFI_HOST_RPU_MSG_TYPE_UMAC,
											NRF_WIFI_UMAC_CMD_NEW_KEY, sizeof(*pCmd));
	pInfo = &pCmd->key_info;
	pInfo->valid_fields = NRF_WIFI_KEY_VALID | NRF_WIFI_CIPHER_SUITE_VALID |
		NRF_WIFI_KEY_TYPE_VALID | NRF_WIFI_KEY_IDX_VALID | NRF_WIFI_SEQ_VALID;
	pInfo->key_idx = Id;
	pInfo->cipher_suite = 0x000FAC00UL | WIFI_RSN_CIPHER_CCMP;
	pInfo->key.nrf_wifi_key_len = WIFI_WPA_KEY_SIZE;
	pInfo->seq.nrf_wifi_seq_len = WIFI_WPA_SEQ_SIZE;
	memcpy(pInfo->seq.nrf_wifi_seq, pSeq, WIFI_WPA_SEQ_SIZE);
	if (Type == WIFI_WPA_KEY_PAIRWISE)
	{
		pInfo->key_type = NRF_WIFI_KEYTYPE_PAIRWISE;
		pCmd->valid_fields = NRF_WIFI_CMD_KEY_MAC_ADDR_VALID;
		memcpy(pCmd->mac_addr, s_Network.Bssid, NET_INTRF_ADDR_SIZE);
	}
	else
	{
		pInfo->key_type = NRF_WIFI_KEYTYPE_GROUP;
		pInfo->nrf_wifi_flags = NRF_WIFI_KEY_DEFAULT_TYPE_MULTICAST;
		if (Type == WIFI_WPA_KEY_IGTK)
		{
			// UMAC uses the management key to verify group management frames.
			pInfo->cipher_suite = 0x000FAC00UL | WIFI_RSN_CIPHER_BIP_CMAC;
			memcpy(pInfo->key.nrf_wifi_key, pKey, WIFI_WPA_KEY_SIZE);
		}
	}
	ok = Send(Type == WIFI_WPA_KEY_IGTK);
	CryptoSecureWipe(pCmd, sizeof(*pCmd));
	if (!ok)
	{
		s_Status.Error = WIFI_ERROR_KEYS;
	}
	return ok;
}

static bool Authenticate(const WifiBss_t *pBss)
{
	const nrf_wifi_umac_event_new_scan_results *pEntry = pBss->pEntry;
	WifiWpaCfg_t cfg = { &s_Crypto, &s_Crypto, &s_Crypto, nRF71WifiFrameTx, Key };
	WifiWpaLinkCfg_t link = {};
	nrf_wifi_umac_cmd_auth *pCmd;
	unsigned int ieLen = 0;
	bool ok;

	s_Frequency = pEntry->frequency;
	s_Network.Channel = pBss->Channel;
	s_Pmf = pBss->bPmf;
	memcpy(s_Network.Bssid, pEntry->mac_addr, NET_INTRF_ADDR_SIZE);
	memcpy(link.StaAddr, s_pDev->MacAddr, NET_INTRF_ADDR_SIZE);
	memcpy(link.ApAddr, s_Network.Bssid, NET_INTRF_ADDR_SIZE);
	link.pSsid = (const uint8_t *)s_Network.Ssid;
	link.SsidLen = strlen(s_Network.Ssid);
	link.pPassword = s_Network.Password;
	link.pApRsn = pBss->pRsn;
	link.ApRsnLen = pBss->RsnLen;
	link.bSha256 = pBss->bSha256;
	link.bPmf = s_Pmf;
	link.bPmfRequired = s_Network.bPmfRequired;
	ok = s_Crypto.Init() && WifiWpaInit(&s_Wpa, &cfg) && WifiWpaStart(&s_Wpa, &link);
	CryptoSecureWipe(s_Network.Password, sizeof(s_Network.Password));
	if (!ok)
	{
		return false;
	}
	pCmd = (nrf_wifi_umac_cmd_auth *)Command(NRF_WIFI_HOST_RPU_MSG_TYPE_UMAC,
											 NRF_WIFI_UMAC_CMD_AUTHENTICATE, sizeof(*pCmd));
	pCmd->valid_fields = NRF_WIFI_CMD_AUTHENTICATE_FREQ_VALID | NRF_WIFI_CMD_AUTHENTICATE_SSID_VALID;
	pCmd->info.frequency = s_Frequency;
	pCmd->info.auth_type = NRF_WIFI_AUTHTYPE_OPEN_SYSTEM;
	pCmd->info.ssid.nrf_wifi_ssid_len = link.SsidLen;
	memcpy(pCmd->info.ssid.nrf_wifi_ssid, link.pSsid, link.SsidLen);
	memcpy(pCmd->info.nrf_wifi_bssid, link.ApAddr, NET_INTRF_ADDR_SIZE);
	pCmd->info.nrf_wifi_signal = pBss->Signal;
	pCmd->info.capability = pEntry->capability;
	pCmd->info.beacon_interval = pEntry->beacon_interval;
	pCmd->info.tsf = pEntry->ies_tsf ? pEntry->ies_tsf : pEntry->beacon_ies_tsf;
	pCmd->info.from_beacon = pEntry->ies_len == 0;
	// Pass complete elements to the firmware, including the SSID and RSN.
	while (ieLen < pBss->IeLen && ieLen + 2U + pBss->pIe[ieLen + 1] <= sizeof(pCmd->info.bss_ie.ie))
	{
		ieLen += pBss->pIe[ieLen + 1] + 2U;
	}
	pCmd->info.bss_ie.ie_len = ieLen;
	memcpy(pCmd->info.bss_ie.ie, pBss->pIe, ieLen);
	s_State = STATION_AUTH;
	s_Deadline = Now() + WIFI_TIMEOUT_AUTH_US;

	return Send();
}

static bool Associate(void)
{
	nrf_wifi_umac_cmd_assoc *pCmd;
	nrf_wifi_connect_common_info *pInfo;

	pCmd = (nrf_wifi_umac_cmd_assoc *)Command(NRF_WIFI_HOST_RPU_MSG_TYPE_UMAC,
											  NRF_WIFI_UMAC_CMD_ASSOCIATE, sizeof(*pCmd));
	pInfo = &pCmd->connect_common_info;
	pInfo->valid_fields = NRF_WIFI_CONNECT_COMMON_INFO_MAC_ADDR_VALID |
		NRF_WIFI_CONNECT_COMMON_INFO_SSID_VALID | NRF_WIFI_CONNECT_COMMON_INFO_FREQ_VALID |
		NRF_WIFI_CONNECT_COMMON_INFO_WPA_IE_VALID | NRF_WIFI_CONNECT_COMMON_INFO_USE_MFP_VALID;
	pInfo->frequency = s_Frequency;
	pInfo->control_port = 1;
	pInfo->use_mfp = s_Pmf ? NRF_WIFI_MFP_REQUIRED : 0;
	pInfo->nrf_wifi_flags = NRF_WIFI_CONNECT_COMMON_INFO_SECURITY | NRF_WIFI_CMD_CONNECT_COMMON_INFO_USE_RRM;
	memcpy(pInfo->mac_addr, s_Network.Bssid, NET_INTRF_ADDR_SIZE);
	pInfo->ssid.nrf_wifi_ssid_len = strlen(s_Network.Ssid);
	memcpy(pInfo->ssid.nrf_wifi_ssid, s_Network.Ssid, pInfo->ssid.nrf_wifi_ssid_len);
	pInfo->wpa_ie.ie_len = s_Wpa.RsnLen;
	memcpy(pInfo->wpa_ie.ie, s_Wpa.Rsn, s_Wpa.RsnLen);
	s_State = STATION_ASSOC;
	s_Deadline = Now() + WIFI_TIMEOUT_AUTH_US;

	return Send();
}

static bool Deauthenticate(void)
{
	nrf_wifi_umac_cmd_disconn *pCmd;

	pCmd = (nrf_wifi_umac_cmd_disconn *)Command(NRF_WIFI_HOST_RPU_MSG_TYPE_UMAC,
												NRF_WIFI_UMAC_CMD_DEAUTHENTICATE, sizeof(*pCmd));
	pCmd->valid_fields = NRF_WIFI_CMD_MLME_MAC_ADDR_VALID;
	pCmd->info.reason_code = 3;
	memcpy(pCmd->info.mac_addr, s_Network.Bssid, NET_INTRF_ADDR_SIZE);

	return Send();
}

static void Lost(int Error, uint16_t Reason)
{
	bool up = s_Status.bConnected;

	if (s_State == STATION_IDLE)
	{
		return;
	}
	s_Recover = s_Recover || s_State != STATION_SEARCH || Error == WIFI_ERROR_TIMEOUT;
	s_State = STATION_IDLE;
	s_Carrier = false;
	s_Authorized = false;
	s_Deadline = 0;
	s_Status.bConnected = false;
	s_Status.Error = Error;
	WifiWpaStop(&s_Wpa);
	nRF71WifiFrameStop();
	Backoff();
	if (up)
	{
		nRF71WifiFrameNotify(DEVINTRF_EVT_STATECHG);
	}
	Notify(WIFI_EVT_DISCONNECTED, Error, Reason);
	CryptoSecureWipe(&s_Network, sizeof(s_Network));
}

void nRF71WifiWpaStatus(void)
{
	nrf_wifi_umac_cmd_chg_sta *pCmd;

	if (s_State != STATION_WPA && s_State != STATION_UP)
	{
		return;
	}
	if (s_Wpa.State == WIFI_WPA_STATE_FAILED)
	{
		Deauthenticate();
		Lost(s_Status.Error == WIFI_ERROR_KEYS ? WIFI_ERROR_KEYS : WIFI_ERROR_WPA, s_Wpa.Reason);
		return;
	}
	if (s_Wpa.State != WIFI_WPA_STATE_READY || s_State == STATION_UP)
	{
		return;
	}
	if (!s_Authorized)
	{
		pCmd = (nrf_wifi_umac_cmd_chg_sta *)Command(NRF_WIFI_HOST_RPU_MSG_TYPE_UMAC,
													NRF_WIFI_UMAC_CMD_SET_STATION, sizeof(*pCmd));
		pCmd->valid_fields = NRF_WIFI_CMD_SET_STATION_STA_FLAGS2_VALID;
		memcpy(pCmd->info.mac_addr, s_Network.Bssid, NET_INTRF_ADDR_SIZE);
		pCmd->info.sta_flags2.nrf_wifi_mask = NRF_WIFI_STA_FLAG_AUTHORIZED;
		pCmd->info.sta_flags2.nrf_wifi_set = NRF_WIFI_STA_FLAG_AUTHORIZED;
		if (!Send())
		{
			Lost(WIFI_ERROR_IPC, 0);
			return;
		}
		s_Authorized = true;
	}
	if (s_Carrier)
	{
		s_State = STATION_UP;
		s_Deadline = 0;
		s_JoinWait = WIFI_JOIN_WAIT_US;
		s_Status.Error = 0;
		s_Status.bConnected = true;
		nRF71WifiFrameNotify(DEVINTRF_EVT_STATECHG);
		Notify(WIFI_EVT_CONNECTED, 0, 0);
	}
}

static void Management(const nrf_wifi_umac_hdr *pHdr, uint32_t Len)
{
	const nrf_wifi_umac_event_mlme *pEvent = (const nrf_wifi_umac_event_mlme *)pHdr;
	const nrf_wifi_umac_event_key_cmd_status *pKey = (const nrf_wifi_umac_event_key_cmd_status *)pHdr;
	const uint8_t *pFrame;
	uint32_t header = offsetof(nrf_wifi_umac_event_mlme, frame.frame);
	uint32_t type = pHdr->cmd_evnt;
	uint16_t reason = 0;
	bool auth;
	bool assoc;
	int error;

	if (s_State == STATION_IDLE || s_State == STATION_SEARCH)
	{
		return;
	}
	if (type == NRF_WIFI_UMAC_EVENT_NEW_KEY_STATUS)
	{
		if (Len < sizeof(*pKey) || pKey->cmd_status || pHdr->rpu_ret_val)
		{
			Lost(WIFI_ERROR_KEYS, 0);
		}
		return;
	}
	if (type == NRF_WIFI_UMAC_EVENT_DISCONNECT || type == NRF_WIFI_UMAC_EVENT_DEL_STATION)
	{
		Lost(0, 0);
		return;
	}
	auth = type == NRF_WIFI_UMAC_EVENT_AUTHENTICATE && s_State == STATION_AUTH;
	assoc = type == NRF_WIFI_UMAC_EVENT_ASSOCIATE && s_State == STATION_ASSOC;
	if (!auth && !assoc && type != NRF_WIFI_UMAC_EVENT_DEAUTHENTICATE &&
		type != NRF_WIFI_UMAC_EVENT_DISASSOCIATE)
	{
		return;
	}
	error = auth ? WIFI_ERROR_AUTH : WIFI_ERROR_ASSOC;
	if (Len < header || pHdr->rpu_ret_val || (pEvent->nrf_wifi_flags & NRF_WIFI_EVENT_MLME_TIMED_OUT) ||
		pEvent->frame.frame_len < (auth || assoc ? 30 : 26) ||
		(uint32_t)pEvent->frame.frame_len > sizeof(pEvent->frame.frame) ||
		(uint32_t)pEvent->frame.frame_len > Len - header)
	{
		Lost(auth || assoc ? error : 0, 0);
		return;
	}
	pFrame = (const uint8_t *)pEvent->frame.frame;
	if (memcmp(pFrame + 16, s_Network.Bssid, NET_INTRF_ADDR_SIZE))
	{
		return;
	}
	if (!auth && !assoc)
	{
		reason = pFrame[24] | (pFrame[25] << 8);
		Lost(0, reason);
		return;
	}
	if (memcmp(pFrame + 4, s_pDev->MacAddr, NET_INTRF_ADDR_SIZE) ||
		memcmp(pFrame + 10, s_Network.Bssid, NET_INTRF_ADDR_SIZE))
	{
		return;
	}
	if (auth)
	{
		if (pFrame[0] != 0xB0 || pFrame[24] || pFrame[25] || pFrame[26] != 2 ||
			pFrame[27] || pFrame[28] || pFrame[29])
		{
			Lost(WIFI_ERROR_AUTH, 0);
		}
		else if (!Associate())
		{
			Lost(WIFI_ERROR_ASSOC, 0);
		}
	}
	else if (pFrame[0] != 0x10 || pFrame[26] || pFrame[27])
	{
		Lost(WIFI_ERROR_ASSOC, 0);
	}
	else
	{
		s_State = STATION_WPA;
		s_Deadline = Now() + WIFI_TIMEOUT_WPA_US;
	}
}

static void SearchDone(const nrf_wifi_umac_event_scan_done *pDone)
{
	WifiBss_t bss = {};

	if (!pDone || !Select(pDone, &bss))
	{
		Lost(WIFI_ERROR_NETWORK, 0);
	}
	else if (!Authenticate(&bss))
	{
		Lost(WIFI_ERROR_AUTH, 0);
	}
}

static void ScanDone(const nrf_wifi_umac_event_scan_done *pDone)
{
	if (s_State == STATION_SEARCH)
	{
		SearchDone(pDone);
		return;
	}
	s_Deadline = 0;
	s_Scanning = false;
	s_Results = false;
	s_Count = 0;
	if (pDone && pDone->status == 0 && pDone->scan_type == SCAN_DISPLAY &&
		pDone->scan_db_addr == (uint32_t)g_nRF71WifiMem.Scan &&
		pDone->scan_results_cnt <= WIFI_MAX_AP)
	{
		s_Count = pDone->scan_results_cnt;
		s_Results = true;
		s_Status.Error = 0;
	}
	else
	{
		s_Status.Error = WIFI_ERROR_SCAN;
	}
	Notify(WIFI_EVT_SCAN_DONE, s_Status.Error, s_Count);
}

// Return each buffer once, including batches with several data events.
static bool RxEvent(const uint8_t *pData, uint32_t Len)
{
	const nrf_wifi_umac_head *pHead;
	const nrf_wifi_rx_buff *pRx;
	const nrf_wifi_data_carrier_state *pCarrier;
	const nrf_wifi_rx_buff_info *pInfo;
	uint32_t mask = 0;
	unsigned int i;
	unsigned int id;

	while (Len)
	{
		pHead = (const nrf_wifi_umac_head *)pData;
		if (Len < sizeof(*pHead) || pHead->len < sizeof(*pHead) || pHead->len > Len)
		{
			return false;
		}
		if (pHead->cmd == NRF_WIFI_CMD_RX_BUFF)
		{
			pRx = (const nrf_wifi_rx_buff *)pData;
			if (pHead->len < sizeof(*pRx) ||
				pRx->rx_pkt_cnt > (pHead->len - sizeof(*pRx)) / sizeof(*pInfo))
			{
				return false;
			}
			pInfo = pRx->rx_buff_info;
			for (i = 0; i < pRx->rx_pkt_cnt; i++)
			{
				id = pInfo[i].descriptor_id;
				if (id >= WIFI_RX_COUNT || pInfo[i].rx_pkt_len > WIFI_RX_SIZE || (mask & (1UL << id)))
				{
					return false;
				}
				mask |= 1UL << id;
				if (!pRx->wdev_id && pRx->rx_pkt_type == NRF_WIFI_RX_PKT_DATA &&
					(s_State == STATION_WPA || s_State == STATION_UP))
				{
					nRF71WifiFrameRx(id, pInfo[i].rx_pkt_len, pInfo[i].pkt_type, pRx->mac_header_len);
				}
			}
		}
		else if (pHead->cmd == NRF_WIFI_CMD_TX_BUFF_DONE)
		{
			if (!nRF71WifiFrameDone(pData, pHead->len))
			{
				return false;
			}
		}
		else if (pHead->cmd == NRF_WIFI_CMD_CARRIER_ON || pHead->cmd == NRF_WIFI_CMD_CARRIER_OFF)
		{
			pCarrier = (const nrf_wifi_data_carrier_state *)pHead;
			if (pHead->len < sizeof(*pCarrier))
			{
				return false;
			}
			if (!pCarrier->wdev_id && s_State >= STATION_ASSOC)
			{
				s_Carrier = pHead->cmd == NRF_WIFI_CMD_CARRIER_ON;
				if (s_Carrier)
				{
					nRF71WifiWpaStatus();
				}
				else
				{
					Lost(0, 0);
				}
			}
		}
		pData += pHead->len;
		Len -= pHead->len;
	}

	return !mask || RxBuffers(mask);
}

static void FirmwareError(void)
{
	s_Recover = true;
	Lost(WIFI_ERROR_IPC, 0);
	if (s_Scanning)
	{
		ScanDone(nullptr);
	}
	s_Status.Error = WIFI_ERROR_IPC;
	s_Status.bReady = false;
}

static void Event(const uint8_t *pData, uint32_t Len)
{
	const host_rpu_msg *pMsg = (const host_rpu_msg *)pData;
	const nrf_wifi_sys_head *pSys;
	const nrf_wifi_umac_hdr *pHdr;
	const nrf_wifi_umac_event_vif_state *pState;

	if (!pData || Len < sizeof(*pMsg) || pMsg->hdr.len < sizeof(*pMsg) || pMsg->hdr.len > Len)
	{
		FirmwareError();
		return;
	}
	Len = pMsg->hdr.len - sizeof(*pMsg);
	if (pMsg->type == NRF_WIFI_HOST_RPU_MSG_TYPE_DATA)
	{
		if (!RxEvent(pData + sizeof(*pMsg), Len))
		{
			FirmwareError();
		}
	}
	else if (pMsg->type == NRF_WIFI_HOST_RPU_MSG_TYPE_SYSTEM && Len >= sizeof(*pSys))
	{
		pSys = (const nrf_wifi_sys_head *)(pData + sizeof(*pMsg));
		if (pSys->cmd_event == NRF_WIFI_EVENT_INIT_DONE)
		{
			s_Initialized = true;
		}
	}
	else if (pMsg->type == NRF_WIFI_HOST_RPU_MSG_TYPE_UMAC && Len >= sizeof(*pHdr))
	{
		pHdr = (const nrf_wifi_umac_hdr *)(pData + sizeof(*pMsg));
		if (pHdr->ids.wdev_id != 0)
		{
			return;
		}
		if (pHdr->cmd_evnt == NRF_WIFI_UMAC_EVENT_IFFLAGS_STATUS)
		{
			pState = (const nrf_wifi_umac_event_vif_state *)pHdr;
			if (Len >= sizeof(*pState) && pState->status >= 0 && pHdr->rpu_ret_val == 0)
			{
				s_InterfaceUp = true;
			}
			else
			{
				s_Status.Error = WIFI_ERROR_INTERFACE;
			}
		}
		else if ((s_Scanning || s_State == STATION_SEARCH) && pHdr->cmd_evnt == NRF_WIFI_UMAC_EVENT_SCAN_DONE)
		{
			if (Len >= sizeof(nrf_wifi_umac_event_scan_done) && pHdr->rpu_ret_val == 0)
			{
				ScanDone((const nrf_wifi_umac_event_scan_done *)pHdr);
			}
			else
			{
				ScanDone(nullptr);
			}
		}
		else if ((s_Scanning || s_State == STATION_SEARCH) && pHdr->cmd_evnt == NRF_WIFI_UMAC_EVENT_SCAN_ABORTED)
		{
			ScanDone(nullptr);
		}
		else
		{
			Management(pHdr, Len);
		}
	}
}

// Only firmware startup waits here. Once the interface is up the BELLBOARD
// interrupt queues events for the application or its Wi-Fi thread.
static bool WaitFor(const bool *pFlag)
{
	unsigned int count;

	for (count = 0; count < 50000; count++)
	{
		if (!nRF71WifiIpcProcess() || s_Status.Error)
		{
			return false;
		}
		if (*pFlag)
		{
			return true;
		}
		nrfx_coredep_delay_us(100);
	}
	return false;
}

static int Start(void)
{
	int result;

	s_Initialized = false;
	s_InterfaceUp = false;
	// The GRTC driver leaves the shared counter running after PowerOff.
	// Release the timer group immediately. Wi-Fi uses its own compares.
	if (!(NRF_GRTC->MODE & GRTC_MODE_SYSCOUNTEREN_Msk))
	{
		if (!TimerInit(&s_Clock, &s_ClockCfg) || !TimerPowerOff(&s_Clock))
		{
			return WIFI_ERROR_CONFIG;
		}
	}
	result = nRF71WifiIpcInit(Event);
	if (result)
	{
		return result;
	}
	if (!InitCommand() || !WaitFor(&s_Initialized))
	{
		return WIFI_ERROR_INIT;
	}
	if (!nRF71WifiFrameInit(s_pDev, &s_Wpa, s_Network.Bssid))
	{
		return WIFI_ERROR_INTERFACE;
	}
	if (!LmacConfig() || !RxBuffers((1UL << WIFI_RX_COUNT) - 1U) || !InterfaceEnable() || !WaitFor(&s_InterfaceUp))
	{
		return WIFI_ERROR_INTERFACE;
	}

	return 0;
}

static void PowerOff(DevIntrf_t *pDev)
{
	if (s_pDev && pDev == &s_pDev->DevIntrf)
	{
		WifiClose(s_pDev);
	}
}

static void Reset(DevIntrf_t *pDev)
{
	WifiDev_t *pWifi = s_pDev;
	WifiCfg_t cfg = s_Cfg;

	if (pWifi && pDev == &pWifi->DevIntrf)
	{
		cfg.EvtCB = pDev->EvtCB;
		if (WifiClose(pWifi))
		{
			WifiInit(pWifi, &cfg);
		}
	}
	CryptoSecureWipe(&cfg, sizeof(cfg));
}

static void *Handle(DevIntrf_t *pDev)
{
	return s_Status.bOwned && s_pDev && pDev == &s_pDev->DevIntrf ? s_pDev : nullptr;
}

static bool LinkUp(NetIntrfDev_t *pDev)
{
	return pDev && pDev == s_pDev && s_Status.bReady && s_Status.bConnected &&
		   pDev->DevIntrf.EnCnt != 0;
}

static void Disable(DevIntrf_t *pDev)
{
	if (Handle(pDev) && s_Status.bConnected)
	{
		nRF71WifiFrameNotify(DEVINTRF_EVT_STATECHG);
	}
	if (Handle(pDev) && s_Scanning)
	{
		Command(NRF_WIFI_HOST_RPU_MSG_TYPE_UMAC, NRF_WIFI_UMAC_CMD_ABORT_SCAN,
				sizeof(nrf_wifi_umac_cmd_abort_scan));
		if (!Send())
		{
			s_Status.Error = WIFI_ERROR_IPC;
		}
	}
}

static void Enable(DevIntrf_t *pDev)
{
	if (Handle(pDev))
	{
		if (s_Status.bConnected)
		{
			nRF71WifiFrameNotify(DEVINTRF_EVT_STATECHG);
		}
		WifiCheckStatus();
	}
}

bool WifiInit(WifiDev_t *pDev, const WifiCfg_t *pCfg)
{
	int error;

	if (!pDev || !pCfg || s_Notifying || s_Status.bOwned || pDev->DevIntrf.pDevData)
	{
		return false;
	}
	s_pDev = pDev;
	s_Status = {};
	if (pCfg->DevNo != 0 || (pCfg->Network.Ssid[0] && !NetworkValid(&pCfg->Network)) ||
		pCfg->Country[2] ||
		!((pCfg->Country[0] == '0' && pCfg->Country[1] == '0') ||
		  (pCfg->Country[0] >= 'A' && pCfg->Country[0] <= 'Z' &&
		   pCfg->Country[1] >= 'A' && pCfg->Country[1] <= 'Z')) || !MacAddress(pDev->MacAddr))
	{
		s_Status.Error = WIFI_ERROR_CONFIG;
		return false;
	}

	s_Status.bOwned = true;
	s_Recover = false;
	s_JoinWait = WIFI_JOIN_WAIT_US;
	s_JoinTime = 0;
	s_Cfg = *pCfg;
	error = Start();
	if (error)
	{
		s_Status.Error = error;
		WifiClose(pDev);
		return false;
	}

	pDev->LinkUp = LinkUp;
	pDev->PollLink = PollLink;
	pDev->DevIntrf.Type = DEVINTRF_TYPE_WIFI;
	pDev->DevIntrf.GetHandle = Handle;
	pDev->DevIntrf.Enable = Enable;
	pDev->DevIntrf.Disable = Disable;
	pDev->DevIntrf.EnCnt = 1;
	pDev->DevIntrf.MaxRetry = 0;
	atomic_flag_clear(&pDev->DevIntrf.bBusy);
	pDev->DevIntrf.EvtCB = s_Cfg.EvtCB;
	pDev->DevIntrf.pDevData = pDev;
	pDev->DevIntrf.PowerOff = PowerOff;
	pDev->DevIntrf.Reset = Reset;
	s_Status.bReady = true;
	nRF71WifiIpcEnable();
	Notify(WIFI_EVT_STARTED, 0, 0);
	if (s_Cfg.Network.Ssid[0] && !WifiConnect(pDev, &s_Cfg.Network))
	{
		Backoff();
	}

	return true;
}

bool WifiClose(WifiDev_t *pDev)
{
	if (!pDev || pDev != s_pDev || s_Notifying)
	{
		return false;
	}
	if (!s_Status.bOwned)
	{
		return true;
	}
	s_Status.bReady = false;
	s_Status.bConnected = false;
	s_Recover = false;
	s_State = STATION_IDLE;
	s_Authorized = false;
	s_Carrier = false;
	s_Deadline = 0;
	WifiWpaStop(&s_Wpa);
	nRF71WifiFrameStop();
	CryptoSecureWipe(&s_Network, sizeof(s_Network));
	if (!nRF71WifiIpcClose())
	{
		s_Status.CloseError = WIFI_ERROR_RESET;
		return false;
	}
	s_Status.bOwned = false;
	s_Status.CloseError = 0;
	s_Count = 0;
	s_Scanning = false;
	s_Results = false;
	if (pDev->DevIntrf.pDevData == pDev)
	{
		pDev->DevIntrf.EnCnt = 0;
		pDev->DevIntrf.pDevData = nullptr;
		pDev->DevIntrf.EvtCB = nullptr;
		Notify(WIFI_EVT_STOPPED, 0, 0);
	}
	CryptoSecureWipe(&s_Cfg, sizeof(s_Cfg));

	return true;
}

WifiStatus_t WifiStatus(WifiDev_t *pDev)
{
	WifiStatus_t status = {};

	if (pDev && pDev == s_pDev)
	{
		status = s_Status;
		status.bConnected = LinkUp(pDev);
	}

	return status;
}

static bool Recover(void)
{
	int error;

	if (!s_Recover)
	{
		return s_Status.bReady;
	}
	s_Status.bReady = false;
	if (!nRF71WifiIpcClose())
	{
		s_Status.CloseError = WIFI_ERROR_RESET;
		return false;
	}
	s_Status.CloseError = 0;
	s_Status.Error = 0;
	s_Scanning = false;
	s_Results = false;
	s_Count = 0;
	error = Start();
	if (error)
	{
		s_Status.Error = error;
		return false;
	}
	s_Recover = false;
	s_Status.bReady = true;
	nRF71WifiIpcEnable();

	return true;
}

static bool RequestScan(bool bConnect)
{
	nrf_wifi_umac_cmd_scan *pCmd;
	nrf_wifi_ssid *pSsid;

	pCmd = (nrf_wifi_umac_cmd_scan *)Command(NRF_WIFI_HOST_RPU_MSG_TYPE_UMAC,
											 NRF_WIFI_UMAC_CMD_TRIGGER_SCAN, sizeof(*pCmd));
	pCmd->info.scan_db_addr = (uint32_t)g_nRF71WifiMem.Scan;
	pCmd->info.scan_params.bands = WIFI_BANDS;
	if (bConnect)
	{
		pCmd->info.scan_reason = SCAN_CONNECT;
		pCmd->info.scan_db_len = sizeof(g_nRF71WifiMem.Scan);
		pCmd->info.scan_params.num_scan_ssids = 1;
		pSsid = pCmd->info.scan_params.scan_ssids;
		pSsid->nrf_wifi_ssid_len = strlen(s_Network.Ssid);
		memcpy(pSsid->nrf_wifi_ssid, s_Network.Ssid, pSsid->nrf_wifi_ssid_len);
	}
	else
	{
		pCmd->info.scan_reason = SCAN_DISPLAY;
		pCmd->info.scan_db_len = WIFI_MAX_AP * sizeof(umac_display_results);
		pCmd->info.scan_params.passive_scan = 1;
	}
	memset(g_nRF71WifiMem.Scan, 0, pCmd->info.scan_db_len);
	if (!Send())
	{
		s_Status.Error = WIFI_ERROR_IPC;
		return false;
	}
	s_Status.Error = 0;
	s_Deadline = Now() + WIFI_TIMEOUT_SCAN_US;
	s_Scanning = !bConnect;

	return true;
}

bool WifiConnect(WifiDev_t *pDev, const WifiNetworkCfg_t *pCfg)
{
	if (!pDev || pDev != s_pDev || s_Notifying || !s_Status.bOwned || !pDev->DevIntrf.EnCnt)
	{
		return false;
	}
	if (!NetworkValid(pCfg))
	{
		s_Status.Error = WIFI_ERROR_CONFIG;
		return false;
	}
	if (s_State != STATION_IDLE || s_Scanning || s_Results)
	{
		s_Status.Error = WIFI_ERROR_BUSY;
		return false;
	}
	if (!Recover())
	{
		return false;
	}
	s_Network = *pCfg;
	if (!RequestScan(true))
	{
		CryptoSecureWipe(&s_Network, sizeof(s_Network));
		return false;
	}
	s_State = STATION_SEARCH;

	return true;
}

bool WifiDisconnect(WifiDev_t *pDev)
{
	if (!pDev || pDev != s_pDev || s_Notifying || !s_Status.bReady || s_State == STATION_IDLE)
	{
		return false;
	}
	if (s_State == STATION_SEARCH)
	{
		Command(NRF_WIFI_HOST_RPU_MSG_TYPE_UMAC, NRF_WIFI_UMAC_CMD_ABORT_SCAN,
				sizeof(nrf_wifi_umac_cmd_abort_scan));
		if (!Send())
		{
			s_Status.Error = WIFI_ERROR_IPC;
			return false;
		}
		s_Recover = true;
	}
	else if (!Deauthenticate())
	{
		s_Status.Error = WIFI_ERROR_IPC;
		return false;
	}
	Lost(0, 3);

	return true;
}

static void PollLink(NetIntrfDev_t *pDev)
{
	uint64_t now;

	if (!pDev || pDev != s_pDev || !s_Status.bOwned || s_Notifying || !pDev->DevIntrf.EnCnt)
	{
		return;
	}
	nRF71WifiIpcService();
	now = Now();
	if (s_Deadline && now >= s_Deadline)
	{
		if (s_Scanning)
		{
			s_Recover = true;
			ScanDone(nullptr);
		}
		else
		{
			Lost(WIFI_ERROR_TIMEOUT, 0);
		}
	}
	if (s_State == STATION_IDLE && !s_Scanning && !s_Results && now >= s_JoinTime &&
		s_Cfg.Network.Ssid[0] && !WifiConnect(s_pDev, &s_Cfg.Network))
	{
		Backoff();
	}
}

bool WifiScan(WifiDev_t *pDev)
{
	if (!pDev || pDev != s_pDev || s_Notifying || !s_Status.bOwned || !pDev->DevIntrf.EnCnt)
	{
		return false;
	}
	if (s_Scanning || s_Results || s_State != STATION_IDLE)
	{
		s_Status.Error = WIFI_ERROR_BUSY;
		return false;
	}
	return Recover() && RequestScan(false);
}

bool WifiScanResults(WifiDev_t *pDev, WifiScanResult_t *pRecords, uint16_t *pCount)
{
	const umac_display_results *pScan = (const umac_display_results *)g_nRF71WifiMem.Scan;
	uint16_t capacity;
	uint16_t i;
	uint8_t len;
	int rssi;

	if (!pCount)
	{
		return false;
	}
	capacity = *pCount;
	*pCount = 0;
	if (!pDev || pDev != s_pDev || s_Notifying || !s_Results || !s_Status.bReady ||
		(capacity && !pRecords))
	{
		return false;
	}

	for (i = 0; i < s_Count && *pCount < capacity; i++)
	{
		len = pScan[i].ssid.nrf_wifi_ssid_len;
		if (len >= WIFI_SSID_SIZE || !pScan[i].nwk_channel || pScan[i].nwk_channel > UINT8_MAX)
		{
			continue;
		}

		rssi = 0;
		if (pScan[i].signal.signal_type == NRF_WIFI_SIGNAL_TYPE_MBM)
		{
			rssi = (int32_t)pScan[i].signal.signal.mbm_signal / 100;
		}
		else if (pScan[i].signal.signal_type == NRF_WIFI_SIGNAL_TYPE_UNSPEC)
		{
			rssi = (int8_t)pScan[i].signal.signal.unspec_signal;
		}

		*pRecords = {};
		memcpy(pRecords->Ssid, pScan[i].ssid.nrf_wifi_ssid, len);
		memcpy(pRecords->Bssid, pScan[i].mac_addr, sizeof(pRecords->Bssid));
		pRecords->Channel = pScan[i].nwk_channel;
		pRecords->Rssi = rssi < INT8_MIN || rssi > INT8_MAX ? 0 : rssi;
		pRecords->Security = Security(pScan[i].security_type);
		pRecords++;
		(*pCount)++;
	}
	s_Results = false;
	s_Count = 0;
	s_Status.Error = 0;

	return true;
}

#endif // nRF71 Wi-Fi firmware headers
