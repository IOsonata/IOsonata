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

#include <stddef.h>
#include <string.h>
#include "syslog.h"
#include "phy_esp32.h"
#include "crypto/crypto.h"
#include "net/wifi_wpa.h"
#include "wifi_sta_esp32c6.h"

#define STA_SCAN_COUNT 24
#define STA_SCAN_US 300000ULL
#define STA_REPLY_US 1000000ULL
#define STA_HANDSHAKE_US 15000000ULL
#define STA_BEACON_US 10000000ULL
#define STA_AKM_PSK ((1UL << WIFI_RSN_AKM_PSK) | (1UL << WIFI_RSN_AKM_PSK_SHA256))
#define STA_AKM_SAE (1UL << WIFI_RSN_AKM_SAE)
// Status code of a refused request (ADDBA)
#define STA_STATUS_DECLINED 37
// HT Capabilities Info: Short GI for 20 MHz
#define STA_HT_SHORT_GI 0x20
// Transmit counters on the console at most this often, when they changed
#define STA_TX_LOG_US 2000000ULL
// Counters of Esp32WifiFrameStats_t compared and printed
#define STA_TX_LOG_SIZE (offsetof(Esp32WifiFrameStats_t, Rate) + 1)

enum StaState {
	STA_IDLE, STA_SCAN, STA_SELECT, STA_AUTH, STA_ASSOC, STA_WPA, STA_ONLINE,
};
typedef struct {
	WifiScanResult_t Public;
	uint8_t Rsn[258];
	uint16_t RsnLength;
	uint16_t Capability;
	uint16_t Rates;			// Bit (1 << WIFI_MAC_RATE)
	uint16_t BasicRates;
	bool bPmf;
	bool bSha256;
	uint8_t Erp;			// ERP element, zero if none
	uint8_t HtMcs;			// MCS 0 to 7 of the HT Capabilities element, zero if none
	bool bWmm;				// WMM Parameter element
	bool bUsable;
} StaAp_t;

static Esp32WifiOsi_t s_Osi;
static Crypto s_Crypto;
static WifiWpaDev_t s_Wpa;
static Esp32WifiStationStatus_t s_Status;
static NetIntrfDev_t *s_pDev;
static WifiNetworkCfg_t s_Network;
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
static bool s_Notify;
static bool s_Supplicant;
static bool s_Attached;
static bool s_PublishLink;
static bool s_Probe;
static bool s_Probed;
static bool s_Leaving;
static bool s_LeaveSent;
static uint64_t s_LeaveDeadline;
static uint64_t s_TxLogTime;
static Esp32WifiFrameStats_t s_TxLogged;	// Counters last printed
static unsigned s_AmpduLogged;			// A-MPDU detail lines printed
// HT Capabilities element of the association request: 20 MHz, SM power save
// disabled, short guard interval, no STBC, LDPC or greenfield, maximum
// A-MSDU 3839 bytes; A-MPDU up to 16383 bytes, no MPDU spacing (the block ack
// window of the station holds less); receive MCS 0 to 7.
static const uint8_t s_HtCapabilities[] = {45, 26, 0x0C | STA_HT_SHORT_GI, 0, 1, 0xFF, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
static_assert(sizeof(s_HtCapabilities) == 28, "HT Capabilities element");
// WMM Information element, no U-APSD
static const uint8_t s_WmmInformation[] = {221, 7, 0, 0x50, 0xF2, 2, 0, 1, 0};

// Nonce source of the key exchange: the radio random number sampler that
// Esp32WifiSystemInit binds. It needs the PHY running, as it is here.
class StaRng : public RngEngine {
public:
	bool Enable() override { return true; }
	void Disable() override {}
	void Reset() override {}
	bool IsSecure() const override { return true; }
	CRYPTO_STATUS Random(uint8_t *pOut, size_t Len) override
	{
		return s_Osi._get_random(pOut, Len) ? CRYPTO_STATUS_FAIL : CRYPTO_STATUS_OK;
	}
};

static StaRng s_Rng;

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

static void Post(int32_t Event, const WifiEvtData_t *pData)
{
	if (s_Notify && !Esp32WifiNotifyPost(Event, pData))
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
	WifiEvtData_t event = {};

	memcpy(event.Ssid, s_Network.Ssid, strnlen(s_Network.Ssid, 32));
	memcpy(event.Bssid, s_Peer.Public.Bssid, 6);
	event.Reason = s_Failure;
	s_State = STA_IDLE;
	s_Leaving = false;
	s_LeaveSent = false;
	s_Connecting = false;
	s_QueryStart = 0;
	s_PublishLink = false;
	Esp32WifiLink(s_pDev, false);
	WifiWpaStop(&s_Wpa);
	Esp32WifiFrameClear();
	Wipe(&s_Network, sizeof(s_Network));
	s_Failure = 0;
	Post(WIFI_EVT_DISCONNECTED, &event);
}

// WMM Parameter element: vendor element, OUI 00:50:F2, type 2, subtype 1
static bool WmmParameter(const uint8_t *pElement)
{
	return pElement[0] == 221 && pElement[1] >= 24 && pElement[2] == 0 && pElement[3] == 0x50 &&
		pElement[4] == 0xF2 && pElement[5] == 2 && pElement[6] == 1;
}

// MCS 0 to 7 of an HT Capabilities element: first byte of the receive MCS
// bitmask, after the capabilities and the A-MPDU parameters
static uint8_t HtMcs(const uint8_t *pElement)
{
	return pElement[0] == 45 && pElement[1] >= 26 ? pElement[5] : 0;
}

// The station asks for HT, with WMM, when the AP has both
static bool PeerHt(void)
{
	return s_Peer.bWmm && s_Peer.HtMcs;
}

static bool Matches(const StaAp_t *pAp)
{
	return pAp->bUsable && !strcmp(pAp->Public.Ssid, s_Network.Ssid) &&
		(!s_Network.bBssid || !memcmp(pAp->Public.Bssid, s_Network.Bssid, 6)) &&
		(!s_Network.Channel || pAp->Public.Channel == s_Network.Channel) &&
		(!s_Network.bPmfRequired || pAp->bPmf);
}

// ERP element of a beacon or probe response, zero if none: bit 1
// Use_Protection, bit 2 Barker_Preamble_Mode
static uint8_t ErpElement(const uint8_t *pFrame, size_t Length)
{
	size_t pos = 36;

	while (pos + 2 <= Length && pFrame[pos + 1] <= Length - pos - 2)
	{
		if (pFrame[pos] == 42 && pFrame[pos + 1] >= 1)
		{
			return pFrame[pos + 2];
		}
		pos += pFrame[pos + 1] + 2;
	}

	return 0;
}

// WMM Parameter element of a beacon, nullptr if none
static const uint8_t *WmmElement(const uint8_t *pFrame, size_t Length)
{
	size_t pos = 36;

	while (pos + 2 <= Length && pFrame[pos + 1] <= Length - pos - 2)
	{
		if (WmmParameter(pFrame + pos))
		{
			return pFrame + pos;
		}
		pos += pFrame[pos + 1] + 2;
	}

	return nullptr;
}

static void Advertisement(const WifiMacRxView_t *pView)
{
	WifiMacAdvertisement_t advertisement;
	StaAp_t ap = {};
	WifiRsn_t rsn = {};
	const uint8_t *p = pView->pFrame;
	const uint8_t *wmm;
	size_t pos;
	size_t length;
	unsigned i;
	unsigned slot;
	unsigned weakest;
	bool validRates = true;
	uint8_t rate;
	uint8_t erp;
	WIFI_MAC_RATE code;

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
		// With protection the station sends no OFDM or HT frame
		erp = ErpElement(p, pView->Length);
		if ((erp ^ s_Peer.Erp) & 2)
		{
			SysLogPrintf(SysLogGet(), "Wi-Fi AP protection %s\r\n", (erp & 2) ? "on" : "off");
		}
		s_Peer.Erp = erp;
		Esp32WifiFrameErp(erp);
		// The AP can change its WMM parameters at any beacon
		wmm = WmmElement(p, pView->Length);
		if (wmm)
		{
			Esp32WifiFrameWmm(wmm);
		}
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
			if (ap.RsnLength || !WifiRsnParse(p + pos, length + 2, &rsn))
			{
				return;
			}
			memcpy(ap.Rsn, p + pos, length + 2);
			ap.RsnLength = length + 2;
			ap.bPmf = (rsn.Capabilities & WIFI_RSN_CAP_MFPC) != 0;
			ap.bSha256 = (rsn.AkmSuites & (1UL << WIFI_RSN_AKM_PSK_SHA256)) != 0;
			ap.bUsable = rsn.GroupCipher == WIFI_RSN_CIPHER_CCMP &&
				(rsn.PairwiseCiphers & (1UL << WIFI_RSN_CIPHER_CCMP)) &&
				(rsn.AkmSuites & STA_AKM_PSK) &&
				(!(rsn.Capabilities & WIFI_RSN_CAP_MFPR) || ap.bPmf) &&
				(!ap.bPmf || rsn.MgmtGroupCipher == WIFI_RSN_CIPHER_BIP_CMAC);
			if (rsn.AkmSuites & STA_AKM_PSK)
			{
				ap.Public.Security = (rsn.AkmSuites & STA_AKM_SAE) ?
					WIFI_SECURITY_WPA2_WPA3_PSK : WIFI_SECURITY_WPA2_PSK;
			}
			else
			{
				ap.Public.Security = (rsn.AkmSuites & STA_AKM_SAE) ?
					WIFI_SECURITY_WPA3_PSK : WIFI_SECURITY_ENTERPRISE;
			}
		}
		if (WmmParameter(p + pos))
		{
			ap.bWmm = true;
		}
		if (HtMcs(p + pos))
		{
			ap.HtMcs = HtMcs(p + pos);
		}
		if (p[pos] == 1 || p[pos] == 50)
		{
			for (i = 0; i < length; i++)
			{
				rate = p[pos + 2 + i];
				if (WifiMacRateFromUnits(rate & 0x7F, &code))
				{
					ap.Rates |= 1U << code;
					if (rate & 0x80)
					{
						ap.BasicRates |= 1U << code;
					}
				}
				else if (rate & 0x80)
				{
					validRates = false;
				}
			}
		}
		pos += length + 2;
	}
	ap.Erp = ErpElement(p, pView->Length);
	ap.bUsable &= (ap.Rates & (1U << WIFI_MAC_RATE_1M)) && validRates &&
		(ap.Capability & 0x11) == 0x11 && !(ap.Capability & 2);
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
	if (slot == STA_SCAN_COUNT)
	{
		// The list is full: keep the strongest. Channels are scanned in order,
		// so the first ones heard would otherwise fill it.
		weakest = 0;
		for (i = 1; i < STA_SCAN_COUNT; i++)
		{
			if (s_Aps[i].Public.Rssi < s_Aps[weakest].Public.Rssi)
			{
				weakest = i;
			}
		}
		if (ap.Public.Rssi > s_Aps[weakest].Public.Rssi)
		{
			slot = weakest;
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
	// 20 bytes: block ack request
	if (!pView || pView->State || pView->Length < 20)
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
	uint8_t action[9];
	uint8_t subtype = pFrame[0] >> 4;
	uint8_t mcs = 0;
	uint8_t ampdu = 0;
	uint16_t status;
	uint16_t params;
	size_t pos;
	unsigned tid;
	unsigned size;
	int reply;
	bool shortGi = false;
	const uint8_t *wmm = nullptr;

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
		// The AP answers with the WMM Parameter and HT Capabilities elements
		// when it has taken them
		for (pos = 30; pos + 2 <= Length && pFrame[pos + 1] <= Length - pos - 2;
			pos += pFrame[pos + 1] + 2)
		{
			if (WmmParameter(pFrame + pos))
			{
				wmm = pFrame + pos;
			}
			if (HtMcs(pFrame + pos))
			{
				mcs = HtMcs(pFrame + pos);
				shortGi = (pFrame[pos + 2] & STA_HT_SHORT_GI) != 0;
				ampdu = pFrame[pos + 4];
			}
		}
		if (!PeerHt())
		{
			wmm = nullptr;
		}
		Esp32WifiFrameAssociated(wmm != nullptr, wmm ? mcs : 0, shortGi, ampdu);
		s_TxLogged = {};
		s_AmpduLogged = 0;
		if (wmm)
		{
			Esp32WifiFrameWmm(wmm);
		}
		SysLogPrintf(SysLogGet(), "Wi-Fi associated: AID=%u %s%s\r\n", s_Aid,
			!wmm || !mcs ? "legacy" : shortGi ? "HT 20 MHz, WMM, short GI" : "HT 20 MHz, WMM",
			(s_Peer.Erp & 2) ? ", AP protection" : "");
		s_State = STA_WPA;
		s_Deadline = (uint64_t)Esp32WifiTime() + STA_HANDSHAKE_US;
		s_LastBeacon = Esp32WifiTime();
	}
	else if (subtype == 10 || subtype == 12)
	{
		Esp32WifiStaFail(Le16(body));
	}
	else if (subtype == 13 && Length >= 33 && body[0] == 3 && body[1] == 0 &&
		Esp32WifiStaAssociated() && (!s_Peer.bPmf || Protected))
	{
		// ADDBA request: block ack parameters (bit 1 immediate, TID in bits
		// 5:2, buffer size in bits 15:6), timeout, starting sequence number
		// in bits 15:4. An immediate block ack is accepted on an HT
		// association, without A-MSDU and timeout. The response has the
		// dialog token, the status, then the parameters and timeout taken,
		// those of the request when refused.
		params = Le16(body + 3);
		tid = (params >> 2) & 15;
		size = (params & 2) ? Esp32WifiFrameBlockAck(tid, Le16(body + 7) >> 4, params >> 6) : 0;
		action[0] = 3;
		action[1] = 1;
		action[2] = body[2];
		action[3] = size ? 0 : STA_STATUS_DECLINED;
		action[4] = 0;
		memcpy(action + 5, body + 3, 4);
		if (size)
		{
			params = (uint16_t)(2 | (tid << 2) | (size << 6));
			action[5] = (uint8_t)params;
			action[6] = (uint8_t)(params >> 8);
			action[7] = 0;
			action[8] = 0;
		}
		if (!Esp32WifiFrameManagement(13, action, sizeof(action), s_Peer.bPmf) && size)
		{
			Esp32WifiFrameBlockAckEnd(tid);
			size = 0;
		}
		if (size)
		{
			SysLogPrintf(SysLogGet(), "Wi-Fi block ack: TID %u, buffer size %u\r\n", tid, size);
		}
	}
	else if (subtype == 13 && Length >= 33 && body[0] == 3 && body[1] == 1 &&
		Esp32WifiStaAssociated() && (!s_Peer.bPmf || Protected))
	{
		// ADDBA response to the request of the station for the QoS data it
		// sends: dialog token, status, block ack parameters, timeout
		reply = Esp32WifiFrameBlockAckReply(body[2], Le16(body + 3), Le16(body + 5));
		if (reply > 0)
		{
			SysLogPrintf(SysLogGet(), "Wi-Fi A-MPDU send: TID 0, buffer size %d\r\n", reply);
		}
		else if (reply == 0)
		{
			SysLogPrintf(SysLogGet(), "Wi-Fi A-MPDU send refused: status %u\r\n", Le16(body + 3));
		}
	}
	else if (subtype == 13 && Length >= 30 && body[0] == 3 && body[1] == 2 &&
		Esp32WifiStaAssociated() && (!s_Peer.bPmf || Protected))
	{
		// DELBA: parameters with the initiator in bit 11 and the TID in bits
		// 15:12. As initiator the AP ends the agreement in which it sends,
		// as recipient the one in which the station sends.
		if ((body[3] & 8) && Esp32WifiFrameBlockAckEnd(body[3] >> 4))
		{
			SysLogPrintf(SysLogGet(), "Wi-Fi block ack ended: TID %u\r\n", body[3] >> 4);
		}
		else if (!(body[3] & 8) && Esp32WifiFrameBlockAckSentEnd(body[3] >> 4))
		{
			SysLogPrintf(SysLogGet(), "Wi-Fi A-MPDU send ended: TID %u\r\n", body[3] >> 4);
		}
	}
	else if (subtype == 13 && s_Peer.bPmf && Protected && Length >= 28 && body[0] == 8)
	{
		if (body[1] == 0)
		{
			memcpy(action, body, 4);
			action[1] = 1;
			Esp32WifiFrameManagement(13, action, 4, true);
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

// The key exchange has installed the keys: open the link for data
static bool Authorize(void)
{
	if (!Esp32WifiStaAssociated() || !Esp32WifiFrameKeysReady() || s_Wpa.State != WIFI_WPA_STATE_READY)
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

// Key exchange handler: send one EAPOL frame to the access point
static bool WpaTx(WifiWpaDev_t * const pDev, const uint8_t *pData, size_t Len)
{
	// Destination, source and EtherType 0x888E come before the EAPOL frame.
	// The longest frame sent is message 2 with the station RSN element.
	uint8_t frame[14 + 99 + sizeof(pDev->Rsn)];

	if (Len > sizeof(frame) - 14)
	{
		return false;
	}
	memcpy(frame, s_Peer.Public.Bssid, 6);
	Esp32PhyMac(frame + 6);
	frame[12] = 0x88;
	frame[13] = 0x8E;
	memcpy(frame + 14, pData, Len);

	return Esp32WifiFrameSend(frame, Len + 14, true) == 0;
}

// Key exchange handler: install one key
static bool WpaKey(WifiWpaDev_t * const, WIFI_WPA_KEY_TYPE Type, uint8_t KeyId,
	const uint8_t *pKey, const uint8_t *pSeq)
{
	if (Type == WIFI_WPA_KEY_IGTK)
	{
		return Esp32WifiFrameIgtk(KeyId, pKey, pSeq) == 0;
	}

	return Esp32WifiFrameKey(Type == WIFI_WPA_KEY_PAIRWISE, KeyId, pKey, pSeq, WIFI_WPA_SEQ_SIZE) == 0;
}

void Esp32WifiStaEapol(const uint8_t *pData, size_t Length)
{
	WifiWpaRx(&s_Wpa, pData, Length);
	if (s_Wpa.State == WIFI_WPA_STATE_FAILED)
	{
		Esp32WifiStaFail(s_Wpa.Reason);
	}
}

void Esp32WifiStaEapolDone(const uint8_t *pData, size_t Length, bool Failed)
{
	WifiWpaTxDone(&s_Wpa, pData, Length, !Failed);
	if (s_Wpa.State == WIFI_WPA_STATE_FAILED)
	{
		Esp32WifiStaFail(s_Wpa.Reason);
	}
	else if (s_Wpa.State == WIFI_WPA_STATE_READY)
	{
		Authorize();
	}
}

static bool SendAssociation(void)
{
	uint8_t body[512] = {};
	size_t rsnLength = s_Wpa.RsnLen;
	size_t length = 4;
	size_t ssidLength = strnlen(s_Network.Ssid, 32);
	static const uint8_t rates[] = {1, 8, 0x82, 0x84, 0x8B, 0x96, 12, 18, 24, 36,
		50, 4, 48, 72, 96, 108};

	// ESS, privacy, short preamble, short slot. HT and WMM when the AP has
	// both. No HE, power save, aggregation or roaming capability.
	body[0] = 0x31;
	body[1] = 0x04;
	body[2] = 10;
	body[length++] = 0;
	body[length++] = ssidLength;
	memcpy(body + length, s_Network.Ssid, ssidLength);
	length += ssidLength;
	memcpy(body + length, rates, sizeof(rates));
	length += sizeof(rates);
	if (!rsnLength || length + rsnLength > sizeof(body))
	{
		return false;
	}
	memcpy(body + length, s_Wpa.Rsn, rsnLength);
	length += rsnLength;
	if (PeerHt())
	{
		memcpy(body + length, s_HtCapabilities, sizeof(s_HtCapabilities));
		length += sizeof(s_HtCapabilities);
		memcpy(body + length, s_WmmInformation, sizeof(s_WmmInformation));
		length += sizeof(s_WmmInformation);
	}
	return Esp32WifiFrameManagement(0, body, length, false);
}

// The first A-MPDUs one by one with their block ack, then the transmit and
// receive counters when the station counters changed
static void TxLog(uint64_t Now)
{
	const Esp32WifiFrameStats_t *stats = Esp32WifiFrameStats();
	const WifiMacPacketStats_t *mac = WifiMacPacketStats();
	const Esp32WifiAmpduDetail_t *detail;

	while (s_AmpduLogged < ESP32_WIFI_AMPDU_DETAIL && stats->Detail[s_AmpduLogged].Count)
	{
		detail = &stats->Detail[s_AmpduLogged];
		s_AmpduLogged++;
		if (detail->bAnswered)
		{
			SysLogPrintf(SysLogGet(), "Wi-Fi A-MPDU %u: %u MPDUs from %u, block ack %u %08x%08x\r\n",
				s_AmpduLogged, detail->Count, detail->Start, detail->Ssn,
				(unsigned)(detail->Bitmap >> 32), (unsigned)detail->Bitmap);
		}
		else
		{
			SysLogPrintf(SysLogGet(), "Wi-Fi A-MPDU %u: %u MPDUs from %u, no block ack, result %08x\r\n",
				s_AmpduLogged, detail->Count, detail->Start, (unsigned)detail->Result);
		}
	}
	if (Now < s_TxLogTime || !memcmp(&s_TxLogged, stats, STA_TX_LOG_SIZE))
	{
		return;
	}
	s_TxLogTime = Now + STA_TX_LOG_US;
	memcpy(&s_TxLogged, stats, STA_TX_LOG_SIZE);
	SysLogPrintf(SysLogGet(), "Wi-Fi TX: %u frames, %u A-MPDU with %u MPDUs, %u in block ack, "
		"%u without block ack, %u block ack requests, %u given up, %u refused\r\n",
		(unsigned)stats->Sent, (unsigned)stats->Ampdu, (unsigned)stats->AmpduMpdu,
		(unsigned)stats->AmpduAcked, (unsigned)stats->AmpduMissed, (unsigned)stats->Bar,
		(unsigned)stats->GivenUp, (unsigned)stats->Refused);
	SysLogPrintf(SysLogGet(), "Wi-Fi TX rate %02x; alone with others waiting: %u rate, "
		"%u window (start %u, first %u), %u queue end, %u other\r\n",
		stats->Rate, (unsigned)stats->AloneRate, (unsigned)stats->AloneWindow,
		stats->Window, stats->First, (unsigned)stats->AloneEnd, (unsigned)stats->AloneOther);
	// MAC counters are from the start of the packet engine
	SysLogPrintf(SysLogGet(), "Wi-Fi RX: MAC %u frames, %u unreadable, %u bad state, "
		"%u buffers full, %u restarts; IP %u in, %u out; dropped %u behind window, %u twice, %u old PN\r\n",
		(unsigned)mac->RxFrames, (unsigned)mac->RxBadHeader, (unsigned)mac->RxBadState,
		(unsigned)mac->RxExhaustions, (unsigned)mac->RxRestarts, (unsigned)stats->RxData,
		(unsigned)stats->TxData, (unsigned)stats->RxOld, (unsigned)stats->RxRepeat,
		(unsigned)stats->RxReplay);
	// Board checks. Queue: a frame refused fails it; it is reached once the
	// queue had no room for a data frame.
	SysLogPrintf(SysLogGet(), "Wi-Fi queue check: %u received held, %u to send waited "
		"(%u without room), %u refused: %s\r\n",
		(unsigned)stats->RxHeld, (unsigned)stats->TxWait, (unsigned)stats->TxWaitFull,
		(unsigned)stats->Refused, stats->Refused ? "FAIL" :
		stats->RxHeld || stats->TxWait ? "PASS" : "not reached");
	// Long A-MPDUs: one with every MPDU in its block ack passes it
	SysLogPrintf(SysLogGet(), "Wi-Fi A-MPDU check: %u over %u bytes, %u with every MPDU "
		"in the block ack: %s\r\n",
		(unsigned)stats->AmpduLong, (unsigned)ESP32_WIFI_AMPDU_CHECK, (unsigned)stats->AmpduLongFull,
		stats->AmpduLongFull ? "PASS" : stats->AmpduLong ? "FAIL" : "not reached");
}

bool Esp32WifiStaPending(void)
{
	return s_Status.bOwned && (s_Failure || s_PublishLink || s_QueryStart ||
		(s_State != STA_IDLE) || Esp32WifiFramePending());
}

void Esp32WifiStaProcess(void)
{
	uint64_t now = Esp32WifiTime();
	WifiEvtData_t scan = {};
	WifiEvtData_t connected = {};
	WifiWpaLinkCfg_t link = {};
	uint8_t body[4];
	uint8_t probe[128];
	uint8_t mac[6];
	size_t length;
	bool sent;
	static const uint8_t auth[] = {0, 0, 1, 0, 0, 0};

	if (!s_Status.bReady)
	{
		return;
	}
	if (Esp32WifiNotifyStatus())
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
	if (s_State == STA_ONLINE)
	{
		TxLog(now);
	}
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
				scan.Count = s_ApCount;
				Post(WIFI_EVT_SCAN_DONE, &scan);
			}
		}
		else if (s_Probe)
		{
			Esp32PhyMac(mac);
			length = WifiMacProbeRequest(probe, sizeof(probe), mac, nullptr,
				(const uint8_t *)s_Network.Ssid, strnlen(s_Network.Ssid, 32), 0, false);
			// A scan probe request waits a fixed 7 slots
			if (length && WifiMacPacketTx(probe, length, false, false, WIFI_MAC_RATE_1M, 7, 2))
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
		Esp32WifiFrameInit(&s_Crypto, mac, s_Peer.Public.Bssid, s_Peer.bPmf,
			s_Peer.Rates, s_Peer.BasicRates, (s_Peer.Capability & 0x20) != 0, s_Peer.Erp);
		memcpy(link.StaAddr, mac, 6);
		memcpy(link.ApAddr, s_Peer.Public.Bssid, 6);
		link.pSsid = (const uint8_t *)s_Network.Ssid;
		link.SsidLen = strnlen(s_Network.Ssid, 32);
		link.pPassword = s_Network.Password;
		link.pApRsn = s_Peer.Rsn;
		link.ApRsnLen = s_Peer.RsnLength;
		link.bSha256 = s_Peer.bSha256;
		link.bPmf = s_Peer.bPmf;
		link.bPmfRequired = s_Network.bPmfRequired;
		if (!WifiWpaStart(&s_Wpa, &link))
		{
			Esp32WifiStaFail(1);
			return;
		}
		s_State = STA_AUTH;
		s_Attempts = 0;
		s_Deadline = 0;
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
		memcpy(connected.Ssid, s_Network.Ssid, strnlen(s_Network.Ssid, 32));
		memcpy(connected.Bssid, s_Peer.Public.Bssid, 6);
		connected.Channel = s_Channel;
		connected.Security = WIFI_SECURITY_WPA2_PSK;
		Esp32WifiLink(s_pDev, true);
		Post(WIFI_EVT_CONNECTED, &connected);
		Wipe(s_Network.Password, sizeof(s_Network.Password));
	}
	Esp32WifiFrameProcess();
}

int Esp32WifiStationConnect(NetIntrfDev_t *pDev, const WifiNetworkCfg_t *pCfg)
{
	if (pDev != s_pDev || !s_Status.bReady || s_Status.Error || s_State != STA_IDLE || !pCfg ||
		pCfg->Channel > 11)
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

int Esp32WifiStationScan(NetIntrfDev_t *pDev)
{
	if (pDev != s_pDev || !s_Status.bReady || s_Status.Error || s_State != STA_IDLE)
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

int Esp32WifiStationScanResults(NetIntrfDev_t *pDev, WifiScanResult_t *pRecords, uint16_t *pCount)
{
	unsigned count;
	unsigned i;

	if (pDev != s_pDev || s_State != STA_IDLE || !pCount || (*pCount && !pRecords))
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

bool Esp32WifiStationInit(NetIntrfDev_t *pDev, const WifiCfg_t *pCfg, Esp32WifiNotifyHandler_t Notify)
{
	WifiMacPacketCfg_t packet = {Receive, Esp32WifiFrameTxDone, RadioFault};
	WifiWpaCfg_t wpa = {};

	if (!pDev || !pCfg || s_Status.bOwned || WifiMacPacketOwned() || pDev->DevIntrf.pDevData ||
		!Esp32WifiCountry(pCfg->Country))
	{
		return false;
	}
	s_Status = {};
	s_Status.bOwned = true;
	s_pDev = pDev;
	s_Osi = {};
	s_Osi._is_from_isr = FromIsr;
	s_State = STA_IDLE;
	s_Leaving = false;
	s_LeaveSent = false;
	s_Failure = 0;
	s_PublishLink = false;
	s_QueryStart = 0;
	if (!Esp32WifiSystemInit(&s_Osi) || !Esp32WifiLogInit(&s_Osi))
	{
		s_Status.Error = -1;
	}
	if (!s_Status.Error)
	{
		s_Notify = Esp32WifiNotifyInit(&s_Osi, Notify, nullptr);
		if (!s_Notify)
		{
			s_Status.Error = -1;
		}
	}
	if (!s_Status.Error)
	{
		if (!WifiMacPacketInit(&packet))
		{
			s_Status.Error = -100;
		}
	}
	if (!s_Status.Error)
	{
		s_Supplicant = s_Crypto.Init();
		if (!s_Supplicant)
		{
			s_Status.Error = -8;
		}
	}
	if (!s_Status.Error)
	{
		wpa.pMac = &s_Crypto;
		wpa.pCipher = &s_Crypto;
		wpa.pRng = &s_Rng;
		wpa.TxHandler = WpaTx;
		wpa.KeyHandler = WpaKey;
		if (!WifiWpaInit(&s_Wpa, &wpa))
		{
			s_Status.Error = -700;
		}
	}
	if (!s_Status.Error)
	{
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
	s_Status.bReady = true;
	Post(WIFI_EVT_STARTED, nullptr);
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
	WifiWpaStop(&s_Wpa);
	if (s_Supplicant)
	{
		s_Crypto.Disable();
		s_Supplicant = false;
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
	s_Status.bOwned = false;
	s_pDev = nullptr;
	return s_Status.CleanupError == 0;
}

Esp32WifiStationStatus_t Esp32WifiStationStatus(void)
{
	return s_Status;
}
