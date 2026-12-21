/**-------------------------------------------------------------------------
@file	wifi_sta_frame_esp32c6.cpp

@brief	ESP32-C6 native station framing, protected frames and key ownership.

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
#include "crypto/icrypto.h"
#include "wifi_sta_esp32c6.h"

#define STA_TX_COUNT 4
#define STA_FRAME_MAX 1600
// Transmissions of a frame, the first one included, as the 802.11 short
// retry limit. The MAC sends a frame once per submission.
#define STA_TX_ATTEMPTS 7

// Rate of data frames (AARF). Ten frames in a row acknowledged at their first
// transmission raise the rate by one step. If the first frame at the raised
// rate is not acknowledged, the rate goes back and the number of frames needed
// doubles, up to 80. Two frames in a row not acknowledged at their first
// transmission lower the rate. A data frame is sent twice at the current rate,
// twice at the rate below, then at the lowest rate. Management and EAPOL frames
// use the lowest basic rate of the AP. On an HT association data frames use
// HT MCS 0 to 7 in place of the OFDM rates.
#define STA_RATE_UP 10
#define STA_RATE_UP_MAX 80
#define STA_RATE_DOWN 2
// Rate at association: MCS 1 (13 Mbps) on an HT association, 12 Mbps
// otherwise, or the highest usable rate below it
#define STA_RATE_START 8

// Contention window 2^n - 1 slots: 15 for the first transmission of a frame,
// doubled for each one after it, up to 1023. The backoff is drawn from it.
#define STA_CW_MIN_EXP 4
#define STA_CW_MAX_EXP 10
// AIFSN of DCF, and the smallest a station may use
#define STA_AIFSN 2

typedef struct {
	uint8_t Key[16];
	uint64_t RxPn[17];
	uint64_t TxPn;
	bool bValid;
} StaKey_t;
// Channel access of one access category: AIFSN and the exponents of the
// contention window, CW = 2^n - 1
typedef struct {
	uint8_t Aifsn;
	uint8_t CwMin;
	uint8_t CwMax;
} StaEdca_t;

// A free slot is all zero: Esp32WifiFrameClear and TxWipe leave it so, and a
// frame writes no byte at or after its Length.
typedef struct {
	uint8_t Frame[STA_FRAME_MAX];
	uint8_t Eapol[NET_INTRF_FRAME_SIZE];
	size_t Length;
	size_t EapolLength;
	unsigned Attempts;
	unsigned PtkGeneration;		// Pairwise key of the packet number in Frame
	unsigned Rate;				// s_RateLadder index of the last transmission
	bool bCcmp;
	bool bProtected;			// Frame holds its packet number
	bool bBase;					// Management or EAPOL frame: lowest basic rate
} StaTx_t;

// Data rates from the slowest. MCS 0 to 7 are 6.5, 13, 19.5, 26, 39, 52,
// 58.5 and 65 Mbps.
static const WIFI_MAC_RATE s_RateLadder[] = {
	WIFI_MAC_RATE_1M, WIFI_MAC_RATE_2M, WIFI_MAC_RATE_5M5, WIFI_MAC_RATE_6M,
	WIFI_MAC_RATE_MCS0, WIFI_MAC_RATE_9M, WIFI_MAC_RATE_11M, WIFI_MAC_RATE_12M,
	WIFI_MAC_RATE_MCS1, WIFI_MAC_RATE_18M, WIFI_MAC_RATE_MCS2, WIFI_MAC_RATE_24M,
	WIFI_MAC_RATE_MCS3, WIFI_MAC_RATE_36M, WIFI_MAC_RATE_MCS4, WIFI_MAC_RATE_48M,
	WIFI_MAC_RATE_MCS5, WIFI_MAC_RATE_54M, WIFI_MAC_RATE_MCS6, WIFI_MAC_RATE_MCS7,
};
#define STA_RATE_COUNT (sizeof(s_RateLadder) / sizeof(s_RateLadder[0]))
// LLC/SNAP header of an MSDU
static const uint8_t s_Llc[] = {0xAA, 0xAA, 3, 0, 0, 0};
static StaKey_t s_Ptk;
static StaKey_t s_Gtk[4];
static StaKey_t s_Igtk[2];
static StaTx_t s_Tx[STA_TX_COUNT];
static uint8_t s_Plain[STA_FRAME_MAX];
static uint8_t s_Mac[6];
static uint8_t s_Bssid[6];
static unsigned s_Head;
static unsigned s_Count;
static uint16_t s_Sequence;		// Management and non-QoS data
static uint16_t s_QosSequence;	// QoS data, TID 0
static unsigned s_PtkGeneration;
static uint32_t s_Rates;		// AP rates, bit (1 << WIFI_MAC_RATE)
static uint32_t s_BasicRates;
static bool s_Qos;				// WMM association: data frames are QoS data, TID 0
static bool s_Ht;				// HT association
// Data frames take AC_BE of the AP, management frames AC_VO. DCF before a
// WMM association.
static StaEdca_t s_DataEdca;
static StaEdca_t s_MgmtEdca;
static unsigned s_Rate;			// s_RateLadder index of data frames
static unsigned s_RateSuccesses;
static unsigned s_RateFailures;
static unsigned s_RateUp;
static bool s_RateProbe;		// s_Rate was raised, no frame sent at it yet
static bool s_Protection;
static bool s_ShortPreamble;	// AP capability
static bool s_LongPreamble;		// ERP Barker_Preamble_Mode
static uint32_t s_Random;		// Backoff draws, xorshift32
static bool s_Busy;
static bool s_Pmf;
static MacEngine *s_pMac;

static void Wipe(void *pData, size_t Length)
{
	volatile uint8_t *p = (volatile uint8_t *)pData;

	while (Length--)
	{
		*p++ = 0;
	}
}

static uint64_t Pn(const uint8_t *pData)
{
	uint64_t value = 0;
	unsigned i;

	for (i = 0; i < 6; i++)
	{
		value |= (uint64_t)pData[i] << (8 * i);
	}
	return value;
}

void Esp32WifiFrameClear(void)
{
	WifiMacPacketKeysClear();
	Wipe(&s_Ptk, sizeof(s_Ptk));
	Wipe(s_Gtk, sizeof(s_Gtk));
	Wipe(s_Igtk, sizeof(s_Igtk));
	Wipe(s_Tx, sizeof(s_Tx));
	Wipe(s_Plain, sizeof(s_Plain));
	s_Count = 0;
	s_Head = 0;
	s_Busy = false;
}

// Rate of the AP that can be sent now
static bool RateSupported(unsigned Index)
{
	WIFI_MAC_RATE rate = s_RateLadder[Index];

	// OFDM codes are 8 to 15, HT codes 16 to 23. ERP protection would need
	// RTS or CTS first.
	return (s_Rates & (1UL << rate)) && !(s_Protection && (unsigned)rate >= 8);
}

// Rate for data frames: on an HT association, MCS in place of OFDM
static bool RateUsable(unsigned Index)
{
	WIFI_MAC_RATE rate = s_RateLadder[Index];

	return RateSupported(Index) && !(s_Ht && (unsigned)rate >= 8 && !WifiMacRateHt(rate));
}

// Highest usable rate at or below Index, the lowest usable rate if none
static unsigned RateDown(unsigned Index)
{
	unsigned i;

	for (i = Index + 1; i > 0; i--)
	{
		if (RateUsable(i - 1))
		{
			return i - 1;
		}
	}
	for (i = 0; i < STA_RATE_COUNT; i++)
	{
		if (RateUsable(i))
		{
			return i;
		}
	}

	return 0;
}

// Next usable rate above Index, Index if none
static unsigned RateUp(unsigned Index)
{
	unsigned i;

	for (i = Index + 1; i < STA_RATE_COUNT; i++)
	{
		if (RateUsable(i))
		{
			return i;
		}
	}

	return Index;
}

// Lowest usable basic rate, the lowest usable rate if none
static unsigned RateBase(void)
{
	unsigned i;

	for (i = 0; i < STA_RATE_COUNT; i++)
	{
		if (RateSupported(i) && (s_BasicRates & (1UL << s_RateLadder[i])))
		{
			return i;
		}
	}

	return RateDown(0);
}

// Rate code of a ladder index. 2, 5.5 and 11 Mbps use the short preamble
// when the AP allows it; 1 Mbps always uses the long one.
static WIFI_MAC_RATE RateCode(unsigned Index)
{
	WIFI_MAC_RATE rate = s_RateLadder[Index];

	if (s_ShortPreamble && !s_LongPreamble)
	{
		switch (rate)
		{
			case WIFI_MAC_RATE_2M:
				return WIFI_MAC_RATE_2M_SHORT;
			case WIFI_MAC_RATE_5M5:
				return WIFI_MAC_RATE_5M5_SHORT;
			case WIFI_MAC_RATE_11M:
				return WIFI_MAC_RATE_11M_SHORT;
			default:
				break;
		}
	}

	return rate;
}

// Rate of the next transmission of a frame
static unsigned RateOf(const StaTx_t *pTx)
{
	if (pTx->bBase)
	{
		return RateBase();
	}
	if (pTx->Attempts < 2)
	{
		return s_Rate;
	}
	if (pTx->Attempts < 4 && s_Rate > 0)
	{
		return RateDown(s_Rate - 1);
	}

	return RateDown(0);
}

// First transmission of a data frame at s_Rate: acknowledged or not
static void RateResult(bool Acked)
{
	unsigned up;

	if (Acked)
	{
		s_RateFailures = 0;
		s_RateProbe = false;
		s_RateSuccesses++;
		if (s_RateSuccesses >= s_RateUp)
		{
			s_RateSuccesses = 0;
			up = RateUp(s_Rate);
			if (up != s_Rate)
			{
				s_Rate = up;
				s_RateProbe = true;
			}
		}
		return;
	}
	s_RateSuccesses = 0;
	if (s_RateProbe)
	{
		s_RateProbe = false;
		s_RateUp = s_RateUp * 2 > STA_RATE_UP_MAX ? STA_RATE_UP_MAX : s_RateUp * 2;
		s_Rate = RateDown(s_Rate - 1);
		return;
	}
	s_RateFailures++;
	if (s_RateFailures >= STA_RATE_DOWN)
	{
		s_RateFailures = 0;
		s_RateUp = STA_RATE_UP;
		if (s_Rate > 0)
		{
			s_Rate = RateDown(s_Rate - 1);
		}
	}
}

// Backoff of the next transmission of a frame, in slots
static const StaEdca_t *Edca(const StaTx_t *pTx)
{
	return (pTx->Frame[0] & 0x0CU) == 0x08U ? &s_DataEdca : &s_MgmtEdca;
}

static unsigned Backoff(const StaTx_t *pTx)
{
	const StaEdca_t *edca = Edca(pTx);
	unsigned exp;

	exp = edca->CwMin + pTx->Attempts;
	if (exp > edca->CwMax)
	{
		exp = edca->CwMax;
	}
	s_Random ^= s_Random << 13;
	s_Random ^= s_Random >> 17;
	s_Random ^= s_Random << 5;

	return s_Random & ((1U << exp) - 1U);
}

void Esp32WifiFrameInit(MacEngine *pMacEngine, const uint8_t *pMac, const uint8_t *pBssid, bool Pmf,
	uint16_t Rates, uint16_t BasicRates, bool ShortPreamble, uint8_t Erp)
{
	Esp32WifiFrameClear();
	s_pMac = pMacEngine;
	s_Pmf = Pmf;
	s_Sequence = 0;
	s_QosSequence = 0;
	s_Qos = false;
	s_Ht = false;
	s_DataEdca = {STA_AIFSN, STA_CW_MIN_EXP, STA_CW_MAX_EXP};
	s_MgmtEdca = s_DataEdca;
	memcpy(s_Mac, pMac, 6);
	memcpy(s_Bssid, pBssid, 6);
	s_Rates = Rates;
	s_BasicRates = BasicRates;
	s_Protection = (Erp & 2) != 0;
	s_ShortPreamble = ShortPreamble;
	s_LongPreamble = (Erp & 4) != 0;
	s_Rate = RateDown(STA_RATE_START);
	s_RateSuccesses = 0;
	s_RateFailures = 0;
	s_RateUp = STA_RATE_UP;
	s_RateProbe = false;
	// Stations differ by their address and the time they associate
	s_Random ^= (uint32_t)Esp32WifiTime() ^ ((uint32_t)pMac[2] << 24) ^
		((uint32_t)pMac[3] << 16) ^ ((uint32_t)pMac[4] << 8) ^ pMac[5];
	if (s_Random == 0)
	{
		s_Random = 1;
	}
}

void Esp32WifiFrameAssociated(bool Qos, uint8_t HtMcs)
{
	s_Qos = Qos;
	s_Ht = Qos && HtMcs != 0;
	if (s_Ht)
	{
		s_Rates |= (uint32_t)HtMcs << WIFI_MAC_RATE_MCS0;
	}
	s_Rate = RateDown(STA_RATE_START);
	s_RateSuccesses = 0;
	s_RateFailures = 0;
	s_RateUp = STA_RATE_UP;
	s_RateProbe = false;
}

void Esp32WifiFrameWmm(const uint8_t *pElement)
{
	const uint8_t *record;
	StaEdca_t *edca;
	unsigned i;

	if (!s_Qos)
	{
		return;
	}
	// Four records after the QoS information and reserved bytes: ACI/AIFSN
	// (AIFSN bits 3:0, ACI bits 6:5: 0 BE, 1 BK, 2 VI, 3 VO), then ECWmin
	// in bits 3:0 and ECWmax in bits 7:4, then the TXOP limit. The
	// contention window is kept to the 1023 slots of the MAC. Admission
	// control is not used.
	for (i = 0; i < 4; i++)
	{
		record = pElement + 10 + i * 4;
		if (((record[0] >> 5) & 3U) == 0)
		{
			edca = &s_DataEdca;
		}
		else if (((record[0] >> 5) & 3U) == 3)
		{
			edca = &s_MgmtEdca;
		}
		else
		{
			continue;
		}
		edca->Aifsn = (record[0] & 15U) < STA_AIFSN ? STA_AIFSN : record[0] & 15U;
		edca->CwMax = (record[1] >> 4) > STA_CW_MAX_EXP ? STA_CW_MAX_EXP : record[1] >> 4;
		edca->CwMin = (record[1] & 15U) > edca->CwMax ? edca->CwMax : record[1] & 15U;
	}
}

void Esp32WifiFrameErp(uint8_t Erp)
{
	bool protection = (Erp & 2) != 0;

	s_LongPreamble = (Erp & 4) != 0;
	if (protection != s_Protection)
	{
		s_Protection = protection;
		s_Rate = RateDown(s_Rate);
		s_RateSuccesses = 0;
		s_RateFailures = 0;
		s_RateProbe = false;
	}
}

static int Install(StaKey_t *pKey, const uint8_t *pData, const uint8_t *pSeq, size_t SeqLen)
{
	uint64_t pn = 0;
	unsigned i;

	if (!pData || SeqLen > 8 || (SeqLen && !pSeq))
	{
		return -1;
	}
	// Repeated installs must never reset transmit or receive packet numbers.
	if (pKey->bValid && !memcmp(pKey->Key, pData, sizeof(pKey->Key)))
	{
		return 0;
	}
	for (i = 6; i < SeqLen; i++)
	{
		if (pSeq[i])
		{
			return -1;
		}
	}
	for (i = 0; i < SeqLen && i < 6; i++)
	{
		pn |= (uint64_t)pSeq[i] << (8 * i);
	}
	Wipe(pKey, sizeof(*pKey));
	memcpy(pKey->Key, pData, sizeof(pKey->Key));
	for (i = 0; i < 17; i++)
	{
		pKey->RxPn[i] = pn;
	}
	pKey->bValid = true;
	return 0;
}

int Esp32WifiFrameKey(bool Pairwise, unsigned Index, const uint8_t *pKey,
	const uint8_t *pSeq, size_t SeqLen)
{
	StaKey_t *key;
	bool same;
	int result;

	if (Index > 3 || (Pairwise && Index))
	{
		return -1;
	}
	key = Pairwise ? &s_Ptk : &s_Gtk[Index];
	same = pKey && key->bValid && !memcmp(key->Key, pKey, sizeof(key->Key));
	result = Install(key, pKey, pSeq, SeqLen);
	if (result || same)
	{
		return result;
	}
	if (Pairwise)
	{
		// A frame sent again after this keeps no packet number of the old key
		s_PtkGeneration++;
	}
	if (!WifiMacPacketKey(Pairwise, Index, pKey, s_Bssid))
	{
		Wipe(key, sizeof(*key));
		return -1;
	}
	return 0;
}

int Esp32WifiFrameIgtk(unsigned Index, const uint8_t *pKey, const uint8_t *pSeq)
{
	return Index >= 4 && Index <= 5 ? Install(&s_Igtk[Index - 4], pKey, pSeq, 6) : -1;
}

bool Esp32WifiFrameKeysReady(void)
{
	return s_Ptk.bValid && (!s_Pmf || s_Igtk[0].bValid || s_Igtk[1].bValid);
}

// 26 bytes for QoS data, with the QoS control field, 24 otherwise
static size_t HeaderLength(const uint8_t *pFrame)
{
	return (pFrame[0] & 0x8CU) == 0x88U ? 26 : 24;
}

// QoS data takes TID 0, normal ACK, no A-MSDU, and the sequence number of
// that TID. Other frames share one sequence number.
static void Header(uint8_t *pFrame, uint8_t Type, uint8_t Flags, const uint8_t *pThird)
{
	bool qos = (Type & 0x8CU) == 0x88U;
	uint16_t *sequence = qos ? &s_QosSequence : &s_Sequence;

	memset(pFrame, 0, qos ? 26 : 24);
	pFrame[0] = Type;
	pFrame[1] = Flags;
	// The duration is set for each transmission, from its rate
	memcpy(pFrame + 4, s_Bssid, 6);
	memcpy(pFrame + 10, s_Mac, 6);
	memcpy(pFrame + 16, pThird, 6);
	pFrame[22] = (uint8_t)(*sequence << 4);
	pFrame[23] = (uint8_t)(*sequence >> 4);
	*sequence = (*sequence + 1) & 0xFFF;
}

// Wipes what a frame used, leaving the slot all zero
static void TxWipe(StaTx_t *pTx)
{
	Wipe(pTx->Frame, pTx->Length);
	Wipe(pTx->Eapol, pTx->EapolLength);
	Wipe(&pTx->Length, sizeof(*pTx) - offsetof(StaTx_t, Length));
}

static bool Protect(StaTx_t *pTx)
{
	uint8_t *iv = pTx->Frame + HeaderLength(pTx->Frame);
	unsigned i;

	if (!s_Ptk.bValid || s_Ptk.TxPn == 0xFFFFFFFFFFFFULL)
	{
		return false;
	}
	s_Ptk.TxPn++;
	iv[0] = (uint8_t)s_Ptk.TxPn;
	iv[1] = (uint8_t)(s_Ptk.TxPn >> 8);
	iv[2] = 0;
	iv[3] = 0x20; // Extended IV, pairwise key ID 0.
	for (i = 2; i < 6; i++)
	{
		iv[i + 2] = (uint8_t)(s_Ptk.TxPn >> (i * 8));
	}
	pTx->Frame[1] |= 0x40;
	// Allocate the PN only when the queued plaintext reaches the MAC. A
	// rekey can therefore replace the PTK without reusing queued old PNs.
	// The MAC appends/authenticates the eight-byte MIC and encrypts the body.
	return true;
}

int Esp32WifiFrameSend(const uint8_t *pData, size_t Length, bool Eapol)
{
	StaTx_t *tx;
	uint8_t *body;
	size_t header;
	size_t plainLength;
	bool protect = s_Ptk.bValid;

	if (!s_pMac || !pData || Length < 14 || Length > NET_INTRF_FRAME_SIZE ||
		!Esp32WifiStaAssociated() || (!Eapol && !Esp32WifiStaAuthorized()) ||
		s_Count >= (Eapol ? STA_TX_COUNT : STA_TX_COUNT - 1) ||
		memcmp(pData + 6, s_Mac, 6) ||
		(Eapol && (pData[12] != 0x88 || pData[13] != 0x8E)))
	{
		return -1;
	}
	tx = &s_Tx[(s_Head + s_Count) % STA_TX_COUNT];
	Header(tx->Frame, s_Qos ? 0x88 : 0x08, 1, pData);
	header = HeaderLength(tx->Frame);
	body = tx->Frame + header + (protect ? 8 : 0);
	memcpy(body, s_Llc, sizeof(s_Llc));
	memcpy(body + 6, pData + 12, Length - 12);
	plainLength = header + 8 + Length - 14;
	tx->Length = plainLength + (protect ? 8 : 0);
	tx->bCcmp = protect;
	tx->bBase = Eapol;
	if (Eapol)
	{
		tx->EapolLength = Length - 14;
		memcpy(tx->Eapol, pData + 14, tx->EapolLength);
	}
	s_Count++;
	return 0;
}

bool Esp32WifiFrameManagement(uint8_t Subtype, const uint8_t *pBody, size_t Length,
	bool ProtectFrame)
{
	StaTx_t *tx;

	if (s_Count == STA_TX_COUNT || Length > 512 || (Length && !pBody))
	{
		return false;
	}
	tx = &s_Tx[(s_Head + s_Count) % STA_TX_COUNT];
	Header(tx->Frame, Subtype << 4, 0, s_Bssid);
	memcpy(tx->Frame + 24 + (ProtectFrame ? 8 : 0), pBody, Length);
	tx->Length = 24 + Length + (ProtectFrame ? 8 : 0);
	tx->bCcmp = ProtectFrame;
	tx->bBase = true;
	s_Count++;
	return true;
}

void Esp32WifiFrameProcess(void)
{
	StaTx_t *tx;
	WIFI_MAC_RATE rate;
	uint16_t duration;

	if (!s_Busy && s_Count && !WifiMacPacketBusy())
	{
		tx = &s_Tx[s_Head];
		if (tx->bCcmp)
		{
			if (!WifiMacPacketKeysReady())
			{
				return;
			}
			// A frame sent again keeps its packet number. After a change of the
			// pairwise key it takes a new one: a packet number of the old key
			// is never used with the new key.
			if (!tx->bProtected || tx->PtkGeneration != s_PtkGeneration)
			{
				if (!Protect(tx))
				{
					Esp32WifiStaFail(1);
					return;
				}
				tx->bProtected = true;
				tx->PtkGeneration = s_PtkGeneration;
			}
		}
		tx->Rate = RateOf(tx);
		rate = RateCode(tx->Rate);
		duration = WifiMacAckDuration(rate);
		tx->Frame[2] = (uint8_t)duration;
		tx->Frame[3] = (uint8_t)(duration >> 8);
		if (WifiMacPacketTx(tx->Frame, tx->Length, true, tx->bCcmp, rate, Backoff(tx), Edca(tx)->Aifsn))
		{
			s_Busy = true;
		}
		else
		{
			Esp32WifiStaFail(1);
		}
	}
}

bool Esp32WifiFramePending(void)
{
	return s_Count != 0;
}

// Completion reason in bits 15:12 of the MAC result, as the pinned
// lmacProcessTxComplete decodes it: 0 success, 1 RTS error, 2 CTS timeout,
// 4 transfer error with its code in bits 7:0, 5 ACK timeout. The vendor sends
// the frame again after each of them, except the transfer error 192, key not
// found. After a lifetime expiry the frame has waited 100 TU for the medium
// and is not sent again.
static bool Resend(uint32_t Result)
{
	return Result != WIFI_MAC_TX_LIFETIME &&
		!(((Result >> 12) & 15U) == 4 && (Result & 255U) == 192);
}

void Esp32WifiFrameTxDone(uint32_t Result, bool)
{
	StaTx_t *tx;
	bool failed;

	if (!s_Busy || !s_Count)
	{
		return;
	}
	tx = &s_Tx[s_Head];
	failed = ((Result >> 12) & 15U) != 0;
	tx->Attempts++;
	// Only an ACK or its absence tells about the rate, not a collision
	if (!tx->bBase && tx->Attempts == 1 && tx->Rate == s_Rate &&
		(!failed || ((Result >> 12) & 15U) == 5))
	{
		RateResult(!failed);
	}
	if (failed && tx->Attempts < STA_TX_ATTEMPTS && Resend(Result))
	{
		// The same frame, sequence number included, with the Retry bit.
		// Esp32WifiFrameProcess submits it again.
		tx->Frame[1] |= 0x08;
		s_Busy = false;
		return;
	}
	if (tx->EapolLength)
	{
		Esp32WifiStaEapolDone(tx->Eapol, tx->EapolLength, failed);
	}
	TxWipe(tx);
	s_Head = (s_Head + 1) % STA_TX_COUNT;
	s_Count--;
	s_Busy = false;
}

static bool Bip(const uint8_t *pFrame, size_t Length)
{
	const uint8_t *mmie;
	StaKey_t *key;
	CryptoKey cmac = {};
	uint8_t mic[16];
	uint8_t difference = 0;
	uint64_t pn;
	unsigned index;
	unsigned i;

	if (Length < 44 || Length > sizeof(s_Plain) || pFrame[Length - 18] != 76 ||
		pFrame[Length - 17] != 16)
	{
		return false;
	}
	mmie = pFrame + Length - 18;
	index = (unsigned)mmie[2] | ((unsigned)mmie[3] << 8);
	if (index < 4 || index > 5)
	{
		return false;
	}
	key = &s_Igtk[index - 4];
	pn = Pn(mmie + 4);
	if (!key->bValid || pn <= key->RxPn[0])
	{
		return false;
	}
	// BIP-CMAC AAD is masked FC plus A1/A2/A3, followed by the body
	// including MMIE with its MIC zeroed. Duration and sequence are omitted.
	s_Plain[0] = pFrame[0];
	s_Plain[1] = pFrame[1] & ~0x38;
	memcpy(s_Plain + 2, pFrame + 4, 18);
	memcpy(s_Plain + 20, pFrame + 24, Length - 24);
	memset(s_Plain + Length - 12, 0, 8);
	cmac.Type = CRYPTO_KEY_AES_128;
	cmac.Loc = CRYPTO_KEY_LOC_PLAIN;
	cmac.Usage = CRYPTO_KEY_USE_SIGN;
	cmac.Plain.pData = key->Key;
	cmac.Plain.Len = sizeof(key->Key);
	if (s_pMac->Mac(CRYPTO_MAC_CMAC, cmac, s_Plain, Length - 4, mic, sizeof(mic)) != CRYPTO_STATUS_OK)
	{
		return false;
	}
	for (i = 0; i < 8; i++)
	{
		difference |= mic[i] ^ mmie[10 + i];
	}
	if (difference)
	{
		return false;
	}
	key->RxPn[0] = pn;
	return true;
}

// One MSDU from the AP, LLC/SNAP header first: EAPOL to the key exchange,
// anything else to IP when protected and authorized
static void Msdu(const uint8_t *pDa, const uint8_t *pSa, const uint8_t *pBody, size_t Length,
	bool Group, bool Protected)
{
	bool eapol;

	if (Length < 8 || Length > NET_INTRF_FRAME_SIZE - 6 || memcmp(pBody, s_Llc, 6))
	{
		return;
	}
	eapol = pBody[6] == 0x88 && pBody[7] == 0x8E;
	if (eapol && !Group && Esp32WifiStaAssociated())
	{
		Esp32WifiStaEapol(pBody + 8, Length - 8);
	}
	else if (!eapol && Protected && Esp32WifiStaAuthorized())
	{
		Esp32WifiReceive(pDa, pSa, pBody + 6, Length - 6);
	}
}

// Protected A-MSDU: subframes of destination, source, MSDU length (big
// endian) and MSDU, each but the last padded to four bytes
static void Amsdu(const uint8_t *pBody, size_t Length, bool Group)
{
	size_t pos = 0;
	size_t msdu;

	// The A-MSDU flag is not authenticated. An MSDU taken for an A-MSDU would
	// start with its LLC header as the first destination: drop such a frame.
	if (Length >= 6 && !memcmp(pBody, s_Llc, 6))
	{
		return;
	}
	while (pos + 14 <= Length)
	{
		msdu = ((size_t)pBody[pos + 12] << 8) | pBody[pos + 13];
		if (msdu > Length - pos - 14)
		{
			return;
		}
		// Destination: a group address in a group frame, else this station
		if (Group ? (pBody[pos] & 1) != 0 : !memcmp(pBody + pos, s_Mac, 6))
		{
			Msdu(pBody + pos, pBody + pos + 6, pBody + pos + 14, msdu, Group, true);
		}
		pos = (pos + 14 + msdu + 3) & ~(size_t)3;
	}
}

void Esp32WifiFrameRx(const WifiMacRxView_t *pView)
{
	const uint8_t *frame = pView->pFrame;
	const uint8_t *body;
	StaKey_t *key;
	size_t header = 24;
	size_t length;
	uint64_t pn;
	unsigned tid = 0;
	unsigned keyid;
	uint8_t subtype;
	bool data;
	bool group;
	bool protectedFrame;
	bool amsdu = false;

	if (pView->Length < 24 || (frame[0] & 3) || (frame[1] & 0x84) || (frame[22] & 15))
	{
		return;
	}
	if (memcmp(frame + 10, s_Bssid, 6))
	{
		return;
	}
	data = (frame[0] & 12) == 8;
	subtype = frame[0] >> 4;
	group = (frame[4] & 1) != 0;
	protectedFrame = (frame[1] & 0x40) != 0;
	if ((!group && memcmp(frame + 4, s_Mac, 6)) ||
		(data ? (frame[1] & 3) != 2 : ((frame[0] & 12) || (frame[1] & 3) ||
			memcmp(frame + 16, s_Bssid, 6))))
	{
		return;
	}
	if (!data && group && (subtype == 1 || subtype == 11))
	{
		return;
	}
	if (data && subtype != 0 && subtype != 8)
	{
		return;
	}
	if (data && subtype == 8)
	{
		header = 26;
		// An HT station accepts A-MSDU; a legacy association has none
		amsdu = pView->Length >= header && (frame[24] & 0x80) != 0;
		if (pView->Length < header || (amsdu && !s_Ht))
		{
			return;
		}
		tid = frame[24] & 15;
	}
	if (!data)
	{
		tid = 16;
	}
	body = frame + header;
	length = pView->Length - header;
	if (protectedFrame)
	{
		if (length < 8 || body[2] || (body[3] & 0x3F) != 0x20)
		{
			return;
		}
		keyid = body[3] >> 6;
		key = group ? &s_Gtk[keyid] : &s_Ptk;
		pn = (uint64_t)body[0] | ((uint64_t)body[1] << 8) |
			((uint64_t)body[4] << 16) | ((uint64_t)body[5] << 24) |
			((uint64_t)body[6] << 32) | ((uint64_t)body[7] << 40);
		if ((!group && keyid) || !key->bValid || (!data && group))
		{
			return;
		}
		if (pn <= key->RxPn[tid])
		{
			return;
		}
		// C6 DMA retains the IV and strips the eight-byte MIC. The packet owner
		// admits only interface0 hardware-authenticated CCMP with RX state 0.
		// Never send this plaintext back through the general decrypt engine.
		if (!pView->bCcmp || pView->State || pView->EndState || !(pView->Match & 1U))
		{
			return;
		}
		key->RxPn[tid] = pn;
		body += 8;
		length -= 8;
	}
	if (data && amsdu)
	{
		if (protectedFrame && Esp32WifiStaAuthorized())
		{
			Amsdu(body, length, group);
		}
	}
	else if (data)
	{
		Msdu(frame + 4, frame + 16, body, length, group, protectedFrame);
	}
	else if (subtype == 10 || subtype == 12 || subtype == 13)
	{
		if (s_Pmf && s_Ptk.bValid && !protectedFrame)
		{
			if (group && Bip(frame, pView->Length))
			{
				Esp32WifiStaManagement(frame, pView->Length - 18, true);
			}
			else if (!group && (subtype == 10 || subtype == 12))
			{
				Esp32WifiStaUnprotected();
			}
		}
		else if (header + length <= sizeof(s_Plain))
		{
			memcpy(s_Plain, frame, header);
			memcpy(s_Plain + header, body, length);
			Esp32WifiStaManagement(s_Plain, header + length, protectedFrame);
		}
	}
	else if (!protectedFrame)
	{
		Esp32WifiStaManagement(frame, pView->Length, false);
	}
}
