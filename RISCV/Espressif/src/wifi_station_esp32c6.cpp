/**-------------------------------------------------------------------------
@file	wifi_station_esp32c6.cpp

@brief	ESP32-C6 station startup and resource ownership.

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
#include "syslog.h"
#include "phy_esp32.h"
#include "wifi_sta_esp32c6.h"
extern "C" {
#include "esp_wifi.h"
#include "utils/includes.h"
#include "utils/common.h"
#include "common/wpa_common.h"
#include "common/defs.h"
extern const char * const WIFI_EVENT;
}

#define STA_SCAN_COUNT 24
#define STA_SCAN_US 300000ULL
#define STA_REPLY_US 1000000ULL
#define STA_HANDSHAKE_US 15000000ULL
#define STA_BEACON_US 10000000ULL

enum StaState {
	STA_IDLE, STA_SCAN, STA_SELECT, STA_AUTH, STA_ASSOC, STA_WPA, STA_ONLINE,
};
typedef struct {
	WifiScanResult_t Public;
	uint8_t Rsn[258];
	uint16_t RsnLength;
	uint16_t Capability;
	bool bPmf;
	bool bSha256;
	bool bUsable;
} StaAp_t;

static Esp32WifiOsi_t s_Osi;
static Esp32WifiCrypto_t s_Crypto;
static const Esp32WifiCrypto_t *s_pCrypto;
static Esp32WifiStationCfg_t s_Cfg;
static Esp32WifiStationStatus_t s_Status;
static NetIntrfDev_t *s_pDev;
static Esp32WifiNetworkCfg_t s_Network;
static StaAp_t s_Aps[STA_SCAN_COUNT];
static StaAp_t s_Peer;
static StaState s_State;
static uint64_t s_Deadline;
static uint64_t s_LastBeacon;
static uint64_t s_QueryStart;
static uint64_t s_QueryNext;
static uint16_t s_Aid;
static uint16_t s_Failure;
static uint8_t s_QueryId[2];
static uint8_t s_Channel;
static uint8_t s_Attempts;
static uint8_t s_ApCount;
static bool s_Connecting;
static bool s_Memory;
static bool s_Timer;
static uint32_t s_MemorySize;
static bool s_Notify;
static bool s_Supplicant;
static bool s_Attached;
static bool s_PublishLink;
static bool s_Probe;
static bool s_Probed;
static bool s_Leaving;
static bool s_LeaveSent;
static uint64_t s_LeaveDeadline;
static uint64_t s_DataReportNext;
static unsigned s_DataReports;

static void Wipe(void *pData, size_t Length)
{
	volatile uint8_t *p = (volatile uint8_t *)pData;

	while (Length--)
	{
		*p++ = 0;
	}
}

static uint16_t Le16(const uint8_t *p)
{
	return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static bool FromIsr(void)
{
	// The independent MAC records IRQ events only. All supplicant calls are
	// made by the existing foreground queue owner, never by its ISR.
	return false;
}

static void Notify(int32_t Event, const void *pData, size_t Size, void *)
{
	if (s_Cfg.Notify)
	{
		s_Cfg.Notify(Event, pData, Size, s_Cfg.pContext);
	}
}

static void Post(int32_t Event, void *pData, size_t Size)
{
	if (s_Notify && s_Osi._event_post(WIFI_EVENT, Event, pData, Size, 0))
	{
		s_Status.Error = -6;
	}
}

void Esp32WifiStaFail(uint16_t Reason)
{
	if (!s_Failure)
	{
		s_Failure = Reason ? Reason : 1;
	}
}

static void RadioFault(const char *pReason)
{
	s_Status.Error = -100;
	SysLogPrintf(SysLogGet(), "Wi-Fi MAC failure: %s\r\n", pReason);
	Esp32WifiStaFail(1);
}

static void Disconnect(void)
{
	wifi_event_sta_disconnected_t event = {};

	event.ssid_len = strnlen(s_Network.Ssid, 32);
	memcpy(event.ssid, s_Network.Ssid, event.ssid_len);
	memcpy(event.bssid, s_Peer.Public.Bssid, 6);
	event.reason = s_Failure;
	event.rssi = s_Peer.Public.Rssi;
	SysLogPrintf(SysLogGet(), "Wi-Fi station disconnect: state=%u reason=%u RX=%lu TX=%lu failed=%lu\r\n",
		(unsigned)s_State, s_Failure, (unsigned long)WifiMacPacketStats()->RxFrames,
		(unsigned long)WifiMacPacketStats()->TxCompleted, (unsigned long)WifiMacPacketStats()->TxFailed);
	if (s_State == STA_ONLINE)
	{
		WifiMacPacketReceiveReport();
		Esp32WifiFrameReport();
		Esp32WifiReceiveReport();
	}
	s_State = STA_IDLE;
	s_Leaving = false;
	s_LeaveSent = false;
	s_Connecting = false;
	s_QueryStart = 0;
	s_PublishLink = false;
	Esp32WifiLink(s_pDev, false);
	Esp32WifiSupplicantDisconnect((uint8_t)s_Failure);
	Esp32WifiFrameClear();
	Wipe(&s_Network, sizeof(s_Network));
	s_Failure = 0;
	Post(ESP32_WIFI_EVT_DISCONNECTED, &event, sizeof(event));
}

static bool Matches(const StaAp_t *pAp)
{
	return pAp->bUsable && !strcmp(pAp->Public.Ssid, s_Network.Ssid) &&
		(!s_Network.bBssid || !memcmp(pAp->Public.Bssid, s_Network.Bssid, 6)) &&
		(!s_Network.Channel || pAp->Public.Channel == s_Network.Channel) &&
		(!s_Network.bPmfRequired || pAp->bPmf);
}

static void Advertisement(const WifiMacRxView_t *pView)
{
	WifiMacAdvertisement_t advertisement;
	StaAp_t ap = {};
	wpa_ie_data rsn = {};
	const uint8_t *p = pView->pFrame;
	size_t pos;
	size_t length;
	unsigned i;
	unsigned slot;
	bool rate1 = false;
	bool validRates = true;
	uint8_t rate;
	static const uint8_t rates[] = {2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108};

	if (WifiMacAdvertisement(p, pView->Length, &advertisement) != WIFI_MAC_FRAME_VALID ||
		(advertisement.Channel && advertisement.Channel != s_Channel) ||
		(advertisement.Bssid[0] & 1) || memcmp(p + 10, advertisement.Bssid, 6))
	{
		return;
	}
	if ((s_State == STA_ONLINE || s_State == STA_WPA) &&
		!memcmp(advertisement.Bssid, s_Peer.Public.Bssid, 6))
	{
		s_LastBeacon = Esp32WifiTime();
	}
	if (s_State != STA_SCAN)
	{
		return;
	}
	ap.Capability = Le16(p + 34);
	memcpy(ap.Public.Ssid, advertisement.Ssid, advertisement.SsidLength);
	memcpy(ap.Public.Bssid, advertisement.Bssid, 6);
	ap.Public.Channel = s_Channel;
	ap.Public.Rssi = pView->Rssi;
	ap.Public.Security = (ap.Capability & 0x10) ? WIFI_SECURITY_UNKNOWN : WIFI_SECURITY_OPEN;
	pos = 36;
	while (pos + 2 <= pView->Length)
	{
		length = p[pos + 1];
		if (length > pView->Length - pos - 2)
		{
			return;
		}
		if (p[pos] == 48)
		{
			if (ap.RsnLength || wpa_parse_wpa_ie_rsn(p + pos, length + 2, &rsn))
			{
				return;
			}
			memcpy(ap.Rsn, p + pos, length + 2);
			ap.RsnLength = length + 2;
			ap.bPmf = (rsn.capabilities & WPA_CAPABILITY_MFPC) != 0;
			ap.bSha256 = (rsn.key_mgmt & WPA_KEY_MGMT_PSK_SHA256) != 0;
			ap.bUsable = rsn.group_cipher == WPA_CIPHER_CCMP &&
				(rsn.pairwise_cipher & WPA_CIPHER_CCMP) &&
				(rsn.key_mgmt & (WPA_KEY_MGMT_PSK | WPA_KEY_MGMT_PSK_SHA256)) &&
				(!(rsn.capabilities & WPA_CAPABILITY_MFPR) || ap.bPmf) &&
				(!ap.bPmf || rsn.mgmt_group_cipher == WPA_CIPHER_AES_128_CMAC);
			if (rsn.key_mgmt & (WPA_KEY_MGMT_PSK | WPA_KEY_MGMT_PSK_SHA256))
			{
				ap.Public.Security = (rsn.key_mgmt & WPA_KEY_MGMT_SAE) ?
					WIFI_SECURITY_WPA2_WPA3_PSK : WIFI_SECURITY_WPA2_PSK;
			}
			else
			{
				ap.Public.Security = (rsn.key_mgmt & WPA_KEY_MGMT_SAE) ?
					WIFI_SECURITY_WPA3_PSK : WIFI_SECURITY_ENTERPRISE;
			}
		}
		if (p[pos] == 1 || p[pos] == 50)
		{
			for (i = 0; i < length; i++)
			{
				rate = p[pos + 2 + i];
				rate1 |= (rate & 0x7F) == 2;
				if ((rate & 0x80) && !memchr(rates, rate & 0x7F, sizeof(rates)))
				{
					validRates = false;
				}
			}
		}
		pos += length + 2;
	}
	ap.bUsable &= rate1 && validRates && (ap.Capability & 0x11) == 0x11 &&
		!(ap.Capability & 2);
	// Once a real AP is observed, a directed-SSID probe can reveal a hidden
	// network on this channel. Scanning remains passive without credentials.
	s_Probe = s_Connecting && !s_Probed;
	slot = s_ApCount;
	for (i = 0; i < s_ApCount; i++)
	{
		if (!memcmp(s_Aps[i].Public.Bssid, ap.Public.Bssid, 6))
		{
			slot = i;
			break;
		}
	}
	if (slot < STA_SCAN_COUNT)
	{
		if (slot == s_ApCount)
		{
			s_ApCount++;
		}
		s_Aps[slot] = ap;
	}
	// Selection is independent of the bounded public scan list.
	if (s_Connecting && Matches(&ap) && (!s_Peer.bUsable || ap.Public.Rssi > s_Peer.Public.Rssi))
	{
		s_Peer = ap;
	}
}

static void Receive(const WifiMacRxView_t *pView)
{
	if (!pView || pView->State || pView->Length < 24)
	{
		return;
	}
	if (pView->pFrame[0] == 0x80 || pView->pFrame[0] == 0x50)
	{
		Advertisement(pView);
	}
	else if (s_State >= STA_AUTH)
	{
		Esp32WifiFrameRx(pView);
	}
}

void Esp32WifiStaManagement(const uint8_t *pFrame, size_t Length, bool Protected)
{
	const uint8_t *body = pFrame + 24;
	uint8_t action[4];
	uint8_t subtype = pFrame[0] >> 4;
	uint16_t status;

	if (Length < 26)
	{
		return;
	}
	if (subtype == 11 && s_State == STA_AUTH)
	{
		if (Length < 30 || Le16(body) || Le16(body + 2) != 2)
		{
			return;
		}
		status = Le16(body + 4);
		if (status)
		{
			SysLogPrintf(SysLogGet(), "Wi-Fi authentication refused: status=%u\r\n", status);
			Esp32WifiStaFail(2);
			return;
		}
		s_State = STA_ASSOC;
		s_Attempts = 0;
		s_Deadline = 0;
	}
	else if (subtype == 1 && s_State == STA_ASSOC)
	{
		if (Length < 30)
		{
			return;
		}
		status = Le16(body + 2);
		s_Aid = Le16(body + 4) & 0x3FFF;
		if (status || !s_Aid || s_Aid > 2007)
		{
			SysLogPrintf(SysLogGet(), "Wi-Fi association refused: status=%u AID=%u\r\n", status, s_Aid);
			Esp32WifiStaFail(2);
			return;
		}
		Esp32WifiSupplicantAssociated(s_Peer.Public.Bssid, body, Length - 24);
		s_State = STA_WPA;
		s_Deadline = (uint64_t)Esp32WifiTime() + STA_HANDSHAKE_US;
		s_LastBeacon = Esp32WifiTime();
		SysLogPrintf(SysLogGet(), "Wi-Fi associated: AID=%u channel=%u; starting WPA2\r\n", s_Aid, s_Channel);
	}
	else if (subtype == 10 || subtype == 12)
	{
		Esp32WifiStaFail(Le16(body));
	}
	else if (subtype == 13 && s_Peer.bPmf && Protected && Length >= 28 && body[0] == 8)
	{
		if (body[1] == 0)
		{
			memcpy(action, body, sizeof(action));
			action[1] = 1;
			Esp32WifiFrameManagement(13, action, sizeof(action), true);
		}
		else if (body[1] == 1 && s_QueryStart && !memcmp(body + 2, s_QueryId, 2))
		{
			s_QueryStart = 0;
		}
	}
}

void Esp32WifiStaUnprotected(void)
{
	if (s_State == STA_ONLINE && !s_QueryStart)
	{
		s_QueryStart = Esp32WifiTime();
		s_QueryNext = 0;
		if (s_Osi._get_random(s_QueryId, sizeof(s_QueryId)))
		{
			Esp32WifiStaFail(1);
		}
	}
}

bool Esp32WifiStaAssociated(void)
{
	return (s_State == STA_WPA || s_State == STA_ONLINE) && !s_Failure;
}

bool Esp32WifiStaAuthorized(void)
{
	return s_State == STA_ONLINE && !s_Failure && !s_Leaving;
}

bool Esp32WifiStaAuthorize(void)
{
	if (!Esp32WifiStaAssociated() || !Esp32WifiFrameKeysReady() || Esp32WifiWpaStatus())
	{
		return false;
	}
	if (s_State != STA_ONLINE)
	{
		s_State = STA_ONLINE;
		s_PublishLink = true;
	}
	return true;
}

static bool SendAssociation(void)
{
	uint8_t body[512] = {};
	const uint8_t *rsn;
	size_t rsnLength;
	size_t length = 4;
	size_t ssidLength = strnlen(s_Network.Ssid, 32);
	static const uint8_t rates[] = {1, 8, 0x82, 0x84, 0x8B, 0x96, 12, 18, 24, 36,
		50, 4, 48, 72, 96, 108};

	// ESS, privacy, short preamble, short slot. No QoS/HT/HE, power save,
	// aggregation, roaming or vendor capabilities are advertised.
	body[0] = 0x31;
	body[1] = 0x04;
	body[2] = 10;
	body[length++] = 0;
	body[length++] = ssidLength;
	memcpy(body + length, s_Network.Ssid, ssidLength);
	length += ssidLength;
	memcpy(body + length, rates, sizeof(rates));
	length += sizeof(rates);
	rsn = Esp32WifiSupplicantIe(&rsnLength);
	if (!rsnLength || length + rsnLength > sizeof(body))
	{
		return false;
	}
	memcpy(body + length, rsn, rsnLength);
	return Esp32WifiFrameManagement(0, body, length + rsnLength, false);
}

bool Esp32WifiStaPending(void)
{
	return s_Status.bOwned && (s_Failure || s_PublishLink || s_QueryStart ||
		(s_State != STA_IDLE) || Esp32WifiFramePending());
}

void Esp32WifiStaProcess(void)
{
	uint64_t now = Esp32WifiTime();
	wifi_event_sta_scan_done_t scan = {};
	wifi_event_sta_connected_t connected = {};
	uint8_t body[4];
	uint8_t probe[128];
	uint8_t mac[6];
	size_t length;
	bool sent;
	const WifiMacPacketStats_t *stats;
	static const uint8_t auth[] = {0, 0, 1, 0, 0, 0};

	if (!s_Status.bReady)
	{
		return;
	}
	if (Esp32WifiWpaStatus() || Esp32WifiTimerStatus() || Esp32WifiNotifyStatus())
	{
		s_Status.Error = -700;
		if (s_State != STA_IDLE)
		{
			Esp32WifiStaFail(1);
		}
	}
	if (s_Failure)
	{
		Esp32WifiLink(s_pDev, false);
		if (!WifiMacPacketBusy())
		{
			Disconnect();
		}
		return;
	}
	Esp32WifiFrameProcess();
	if (s_Leaving)
	{
		Esp32WifiLink(s_pDev, false);
		if (!Esp32WifiFramePending() && !WifiMacPacketBusy())
		{
			if (s_LeaveSent)
			{
				Esp32WifiStaFail(3);
			}
			else
			{
				body[0] = 3;
				body[1] = 0;
				s_LeaveSent = Esp32WifiFrameManagement(12, body, 2,
					s_Peer.bPmf && Esp32WifiFrameKeysReady());
			}
		}
		if (now >= s_LeaveDeadline)
		{
			Esp32WifiStaFail(3);
		}
		Esp32WifiFrameProcess();
		return;
	}
	if (s_State == STA_SCAN && !WifiMacPacketBusy())
	{
		if (now >= s_Deadline)
		{
			if (s_Channel < 11 && !s_Network.Channel)
			{
				s_Channel++;
				if (!WifiMacPacketChannel(s_Channel))
				{
					Esp32WifiStaFail(1);
					return;
				}
				s_Probe = false;
				s_Probed = false;
				s_Deadline = (uint64_t)Esp32WifiTime() + STA_SCAN_US;
			}
			else if (s_Connecting)
			{
				s_State = STA_SELECT;
			}
			else
			{
				s_State = STA_IDLE;
				scan.number = s_ApCount;
				Post(ESP32_WIFI_EVT_SCAN_DONE, &scan, sizeof(scan));
			}
		}
		else if (s_Probe)
		{
			Esp32PhyMac(mac);
			length = WifiMacProbeRequest(probe, sizeof(probe), mac, nullptr,
				(const uint8_t *)s_Network.Ssid, strnlen(s_Network.Ssid, 32), 0, false);
			if (length && WifiMacPacketTx(probe, length, false))
			{
				s_Probe = false;
				s_Probed = true;
			}
		}
	}
	if (s_State == STA_SELECT)
	{
		if (!s_Peer.bUsable)
		{
			SysLogPrintf(SysLogGet(), "Wi-Fi no compatible WPA2-CCMP AP: %s (channels 1-11, legacy 1 Mbps required)\r\n", s_Network.Ssid);
			Esp32WifiStaFail(201);
			return;
		}
		s_Channel = s_Peer.Public.Channel;
		if (!WifiMacPacketChannel(s_Channel) || !WifiMacPacketStation(s_Peer.Public.Bssid))
		{
			Esp32WifiStaFail(1);
			return;
		}
		Esp32PhyMac(mac);
		Esp32WifiFrameInit(&s_Osi, s_pCrypto, mac, s_Peer.Public.Bssid, s_Peer.bPmf);
		if (!Esp32WifiSupplicantBegin(&s_Osi, &s_Network, s_Peer.Public.Bssid,
			s_Peer.Rsn, s_Peer.RsnLength, s_Peer.bPmf, s_Peer.bSha256))
		{
			Esp32WifiStaFail(1);
			return;
		}
		s_State = STA_AUTH;
		s_Attempts = 0;
		s_Deadline = 0;
		SysLogPrintf(SysLogGet(), "Wi-Fi selected %s channel=%u RSSI=%d PMF=%u\r\n",
			s_Peer.Public.Ssid, s_Channel, s_Peer.Public.Rssi, s_Peer.bPmf);
	}
	if ((s_State == STA_AUTH || s_State == STA_ASSOC) && now >= s_Deadline)
	{
		if (s_Attempts == 3)
		{
			Esp32WifiStaFail(s_State == STA_AUTH ? 202 : 203);
			return;
		}
		sent = s_State == STA_AUTH ? Esp32WifiFrameManagement(11, auth, sizeof(auth), false) : SendAssociation();
		if (sent)
		{
			s_Attempts++;
			s_Deadline = (uint64_t)Esp32WifiTime() + STA_REPLY_US;
		}
	}
	if (s_State == STA_WPA && now >= s_Deadline)
	{
		Esp32WifiStaFail(15);
	}
	if (s_State == STA_ONLINE && now - s_LastBeacon >= STA_BEACON_US)
	{
		Esp32WifiStaFail(200);
	}
	if (s_QueryStart)
	{
		if (now - s_QueryStart >= 1000000ULL)
		{
			Esp32WifiStaFail(6);
		}
		else if (now >= s_QueryNext)
		{
			body[0] = 8;
			body[1] = 0;
			memcpy(body + 2, s_QueryId, 2);
			if (Esp32WifiFrameManagement(13, body, sizeof(body), true))
			{
				s_QueryNext = now + 200000;
			}
		}
	}
	if (s_PublishLink && !s_Failure && WifiMacPacketKeysReady())
	{
		s_PublishLink = false;
		connected.ssid_len = strnlen(s_Network.Ssid, 32);
		memcpy(connected.ssid, s_Network.Ssid, connected.ssid_len);
		memcpy(connected.bssid, s_Peer.Public.Bssid, 6);
		connected.channel = s_Channel;
		connected.authmode = WIFI_AUTH_WPA2_PSK;
		connected.aid = s_Aid;
		Esp32WifiLink(s_pDev, true);
		s_DataReports = 0;
		s_DataReportNext = now + 5000000ULL;
		SysLogPrintf(SysLogGet(), "Wi-Fi WPA2 authorized; Ethernet link up\r\n");
		Post(ESP32_WIFI_EVT_CONNECTED, &connected, sizeof(connected));
		Wipe(s_Network.Password, sizeof(s_Network.Password));
	}
	// Bounded bring-up reports use the station's existing foreground deadline
	// checks. They neither allocate a timer nor change radio or IP processing.
	if (s_State == STA_ONLINE && s_DataReports < 6 && now >= s_DataReportNext)
	{
		s_DataReports++;
		s_DataReportNext = now + 5000000ULL;
		stats = WifiMacPacketStats();
		SysLogPrintf(SysLogGet(), "Wi-Fi data report=%u MAC RX=%lu bad-state=%lu bad-header=%lu RX IRQ=%lu TX IRQ=%lu\r\n",
			s_DataReports, (unsigned long)stats->RxFrames, (unsigned long)stats->RxBadState,
			(unsigned long)stats->RxBadHeader, (unsigned long)stats->RxIrqs,
			(unsigned long)stats->TxIrqs);
		WifiMacPacketReceiveReport();
		Esp32WifiFrameReport();
		Esp32WifiReceiveReport();
	}
	Esp32WifiFrameProcess();
}

int Esp32WifiStaBegin(const Esp32WifiNetworkCfg_t *pCfg)
{
	if (!s_Status.bReady || s_Status.Error || s_State != STA_IDLE || !pCfg || pCfg->Channel > 11)
	{
		return -1;
	}
	s_Network = *pCfg;
	s_Connecting = true;
	s_Peer = {};
	s_ApCount = 0;
	s_Probe = false;
	s_Probed = false;
	s_Channel = pCfg->Channel ? pCfg->Channel : 1;
	if (!WifiMacPacketChannel(s_Channel))
	{
		Wipe(&s_Network, sizeof(s_Network));
		return -1;
	}
	s_State = STA_SCAN;
	s_Deadline = (uint64_t)Esp32WifiTime() + STA_SCAN_US;
	return 0;
}

int Esp32WifiStaScan(void)
{
	if (!s_Status.bReady || s_Status.Error || s_State != STA_IDLE)
	{
		return -1;
	}
	Wipe(&s_Network, sizeof(s_Network));
	s_Connecting = false;
	s_Probe = false;
	s_Probed = false;
	s_ApCount = 0;
	s_Channel = 1;
	if (!WifiMacPacketChannel(s_Channel))
	{
		return -1;
	}
	s_State = STA_SCAN;
	s_Deadline = (uint64_t)Esp32WifiTime() + STA_SCAN_US;
	return 0;
}

int Esp32WifiStaScanResults(WifiScanResult_t *pRecords, uint16_t *pCount)
{
	unsigned count;
	unsigned i;

	if (s_State != STA_IDLE || !pCount || (*pCount && !pRecords))
	{
		return -1;
	}
	count = *pCount < s_ApCount ? *pCount : s_ApCount;
	for (i = 0; i < count; i++)
	{
		pRecords[i] = s_Aps[i].Public;
	}
	*pCount = count;
	s_ApCount = 0;
	return 0;
}

int Esp32WifiStationConnect(NetIntrfDev_t *pDev, const Esp32WifiNetworkCfg_t *pCfg)
{
	return pDev == s_pDev ? Esp32WifiRequestConnect(pCfg) : -1;
}
int Esp32WifiStationDisconnect(NetIntrfDev_t *pDev)
{
	if (pDev != s_pDev || !s_Status.bReady)
	{
		return -1;
	}
	if (s_State == STA_ONLINE && !s_Leaving)
	{
		s_Leaving = true;
		s_LeaveSent = false;
		s_LeaveDeadline = (uint64_t)Esp32WifiTime() + STA_REPLY_US;
	}
	else if (s_State != STA_IDLE && !s_Leaving)
	{
		Esp32WifiStaFail(3);
	}
	return 0;
}
int Esp32WifiStationScan(NetIntrfDev_t *pDev)
{
	return pDev == s_pDev ? Esp32WifiStaScan() : -1;
}
int Esp32WifiStationScanResults(NetIntrfDev_t *pDev, WifiScanResult_t *pRecords, uint16_t *pCount)
{
	return pDev == s_pDev ? Esp32WifiStaScanResults(pRecords, pCount) : -1;
}

bool Esp32WifiStationInit(NetIntrfDev_t *pDev, const Esp32WifiStationCfg_t *pCfg)
{
	WifiMacPacketCfg_t packet = {Receive, Esp32WifiFrameTxDone, RadioFault};

	if (!pDev || !pCfg || s_Status.bOwned || WifiMacPacketOwned() || pDev->DevIntrf.pDevData ||
		!pCfg->pPools || !pCfg->PoolCount || !Esp32WifiCountry(pCfg->Country))
	{
		return false;
	}
	s_Status = {};
	s_Status.bOwned = true;
	s_Status.Stage = ESP32_WIFI_START_MEMORY;
	s_pDev = pDev;
	s_Cfg = *pCfg;
	s_Osi = {};
	s_Osi._is_from_isr = FromIsr;
	s_State = STA_IDLE;
	s_Leaving = false;
	s_LeaveSent = false;
	s_Failure = 0;
	s_PublishLink = false;
	s_QueryStart = 0;
	s_Memory = Esp32WifiMemoryInit(&s_Osi, pCfg->pPools, pCfg->PoolCount);
	s_MemorySize = s_Memory ? s_Osi._get_free_heap_size() : 0;
	if (!s_Memory || !Esp32WifiSystemInit(&s_Osi) || !Esp32WifiLogInit(&s_Osi))
	{
		s_Status.Error = -1;
	}
	if (!s_Status.Error)
	{
		s_Timer = Esp32WifiTimerInit(&s_Osi, nullptr);
		s_Notify = Esp32WifiNotifyInit(&s_Osi, Notify, nullptr);
		if (!s_Timer || !s_Notify)
		{
			s_Status.Error = -1;
		}
	}
	if (!s_Status.Error)
	{
		s_Status.Stage = ESP32_WIFI_START_RADIO;
		if (!WifiMacPacketInit(&packet))
		{
			s_Status.Error = -100;
		}
	}
	if (!s_Status.Error)
	{
		s_Status.Stage = ESP32_WIFI_START_CRYPTO;
		s_pCrypto = pCfg->pCrypto;
		if (!s_pCrypto)
		{
			if (!Esp32WifiCryptoInit(&s_Crypto, &s_Osi))
			{
				s_Status.Error = -8;
			}
			s_pCrypto = &s_Crypto;
		}
	}
	if (!s_Status.Error)
	{
		s_Status.Stage = ESP32_WIFI_START_SUPPLICANT;
		Esp32WifiSupplicantOwner(&s_Osi);
		s_Supplicant = true;
		if (Esp32WifiWpaInit(&s_Osi, s_pCrypto))
		{
			s_Status.Error = -700;
		}
	}
	if (!s_Status.Error)
	{
		s_Status.Stage = ESP32_WIFI_START_ATTACH;
		s_Attached = Esp32WifiAttach(pDev, pCfg->EvtCB);
		if (!s_Attached)
		{
			s_Status.Error = -3;
		}
	}
	if (s_Status.Error)
	{
		Esp32WifiStationShutdown(pDev);
		return false;
	}
	s_Status.Stage = ESP32_WIFI_START_READY;
	s_Status.bReady = true;
	Post(ESP32_WIFI_EVT_STA_START, nullptr, 0);
	return true;
}

bool Esp32WifiStationShutdown(NetIntrfDev_t *pDev)
{
	if (!s_Status.bOwned)
	{
		return true;
	}
	if (pDev != s_pDev)
	{
		return false;
	}
	s_Status.bReady = false;
	s_State = STA_IDLE;
	if (s_Attached)
	{
		Esp32WifiLink(pDev, false);
	}
	if (WifiMacPacketOwned() && !WifiMacPacketPowerOff())
	{
		// The packet engine has reset DMA and released its resources, but
		// its guard/clock restoration verification failed. Preserve that
		// diagnostic while completing the remaining cleanup.
		s_Status.CleanupError = -100;
	}
	Esp32WifiFrameClear();
	if (s_Supplicant)
	{
		Esp32WifiSupplicantDisconnect(3);
		if (Esp32WifiWpaShutdown())
		{
			s_Status.CleanupError = -700;
			return false;
		}
		s_Supplicant = false;
	}
	Esp32WifiCryptoShutdown();
	if (s_Timer)
	{
		Esp32WifiTimerShutdown();
		s_Timer = false;
	}
	if (s_Attached)
	{
		Esp32WifiDetach(pDev);
		s_Attached = false;
	}
	if (s_Notify)
	{
		if (!Esp32WifiNotifyShutdown())
		{
			s_Status.CleanupError = -6;
			return false;
		}
		s_Notify = false;
	}
	Wipe(&s_Network, sizeof(s_Network));
	if (s_Memory && s_Osi._get_free_heap_size() != s_MemorySize)
	{
		s_Status.CleanupError = -7;
		return false;
	}
	s_Memory = false;
	s_Status.bOwned = false;
	s_pDev = nullptr;
	return s_Status.CleanupError == 0;
}

Esp32WifiStationStatus_t Esp32WifiStationStatus(void)
{
	return s_Status;
}
