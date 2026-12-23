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
#include "cfifo.h"
#include "coredev/interrupt.h"
#include "crypto/icrypto.h"
#include "wifi_sta_esp32c6.h"

// Frames waiting to be sent, the one being sent included. Data frames leave
// the last one for EAPOL. The queue is in the transmit memory of the packet
// engine (WifiMacPacketTxMemory), which sends its frames in place; it drains
// from the transmit completion in the MAC interrupt. While it has no room for
// a data frame, the interface keeps the received frames for IP, whose replies
// would not fit, and a frame from IP waits for room while the MAC sends
// (Esp32WifiFrameTxWait).
#define STA_TX_COUNT 8
#define STA_FRAME_MAX 1600
#define STA_TX_MEMORY CFIFO_TOTAL_MEMSIZE(STA_TX_COUNT, sizeof(StaTx_t))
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
// HT MCS 0 to 7 in place of the OFDM rates, with the short guard interval
// when the AP receives it.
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

// Block ack of received QoS data: on an agreement the AP sends the frames of
// a TID in A-MPDUs and the MAC answers them. A frame that arrives before an
// earlier one of its TID is kept until that one arrives, until the AP gives
// it up with a block ack request, or for STA_BA_TIMEOUT_US. The station gets
// the frames of the TID in sequence order, and checks their packet numbers
// in that order.
#define STA_BA_COUNT 2					// Agreements, MAC entries 0 and 1
#define STA_BA_WINDOW 6					// Largest buffer size given to the AP
#define STA_BA_TIMEOUT_US 100000ULL

// Block ack of the QoS data the station sends, TID 0. On an HT association,
// when a data frame is queued behind another one, the station asks the AP for
// an agreement (ADDBA request). On it, the data frames that wait at the head
// of the queue go in one A-MPDU at an HT rate, up to the buffer size of the
// agreement, and the AP answers with one block ack. An MPDU it does not
// acknowledge is sent again, up to STA_TX_ATTEMPTS transmissions; after one
// is given up, a block ack request tells the AP not to wait for it. Refused,
// not answered within STA_TXBA_REPLY_US or ended by the AP: frames go one by
// one until the next association.
#define STA_TXBA_SIZE 8					// Buffer size asked
#define STA_TXBA_REPLY_US 1000000ULL

enum {
	STA_TXBA_NONE,						// Not asked
	STA_TXBA_ASKED,
	STA_TXBA_ACTIVE,
	STA_TXBA_OFF,						// Refused, not answered or ended
};

typedef struct {
	uint8_t Key[16];
	uint64_t RxPn[17];
	uint64_t TxPn;
	bool bValid;
} StaKey_t;
// A frame of a block ack agreement kept for its turn
typedef struct {
	uint8_t Body[NET_INTRF_FRAME_SIZE - 6];	// After the CCMP header
	uint8_t Source[6];
	uint64_t Pn;
	uint16_t Length;			// Zero: nothing for the station
	bool bHeld;
	bool bProtected;
	bool bAmsdu;
} StaBaFrame_t;
// Receive window of a block ack agreement: Frame[(Head + n) % Size] has
// sequence number Start + n
typedef struct {
	StaBaFrame_t Frame[STA_BA_WINDOW];
	uint64_t Deadline;			// Kept frames wait until then, zero if none
	uint16_t Start;				// Next sequence number for the station
	uint8_t Head;
	uint8_t Size;				// Buffer size of the agreement
	uint8_t Tid;
	uint8_t Held;				// Frames kept
	bool bActive;
} StaBa_t;
// Agreement for the QoS data the station sends, and the sequence numbers of
// that data still to be acknowledged
typedef struct {
	uint64_t Deadline;			// ADDBA response awaited until then
	uint64_t Pending;			// Bit n: sequence number Start + n waits for its acknowledgement
	uint16_t Start;				// Oldest sequence number that waits, s_QosSequence if none
	uint8_t State;
	uint8_t Size;				// Buffer size of the agreement
	uint8_t Token;				// Dialog token of the last request
	uint8_t Spacing;			// Minimum MPDU start spacing code of the AP
	uint8_t LengthExp;			// Longest A-MPDU of the AP: 2^(13 + n) - 1 bytes
	uint8_t BarAttempts;
	bool bBar;					// A block ack request is due
} StaTxBa_t;
// Channel access of one access category: AIFSN and the exponents of the
// contention window, CW = 2^n - 1
typedef struct {
	uint8_t Aifsn;
	uint8_t CwMin;
	uint8_t CwMax;
} StaEdca_t;

// A free block is all zero after Head: Esp32WifiFrameClear and TxWipe leave it
// so, and a frame writes no byte at or after its Length. The MAC reads the
// frame in place: the packet engine writes Head and clears the bytes after
// Length for the FCS or MIC. An EAPOL message stays in Frame as it was given:
// the MAC encrypts the frame as it reads it.
typedef struct {
	uint8_t Head[WIFI_MAC_TX_HEAD];
	uint8_t Frame[STA_FRAME_MAX + WIFI_MAC_TX_TAIL];
	size_t Length;
	size_t EapolLength;			// EAPOL message after the LLC header and EtherType
	unsigned Attempts;
	unsigned PtkGeneration;		// Pairwise key of the packet number in Frame
	unsigned Rate;				// s_RateLadder index of the last transmission
	bool bCcmp;
	bool bProtected;			// Frame holds its packet number
	bool bBase;					// Management or EAPOL frame: lowest basic rate
	bool bAcked;				// In a block ack, or given up: leaves after the frames before it
} StaTx_t;

// Data rates from the slowest. MCS 0 to 7 are 6.5, 13, 19.5, 26, 39, 52,
// 58.5 and 65 Mbps, 7.2 to 72.2 Mbps with the short guard interval.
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
static_assert(sizeof(StaTx_t) % 4 == 0, "Frames in place start on a 4-byte boundary");
static_assert(STA_TX_MEMORY <= WIFI_MAC_TX_QUEUE_BYTES, "Transmit queue in the engine memory");
static hCFifo_t s_TxFifo;
static StaBa_t s_Ba[STA_BA_COUNT];
static StaTxBa_t s_TxBa;
static StaTx_t *s_Ampdu[WIFI_MAC_AMPDU_COUNT];	// A-MPDU being sent
static unsigned s_AmpduCount;
static size_t s_AmpduLength;	// Its HT-SIG length (WifiMacAmpduLength)
static uint8_t s_Bar[20];		// Block ack request being sent
static bool s_BarBusy;
static Esp32WifiFrameStats_t s_Stats;
static uint8_t s_Plain[STA_FRAME_MAX];
static uint8_t s_Mac[6];
static uint8_t s_Bssid[6];
static uint16_t s_Sequence;		// Management and non-QoS data
static uint16_t s_QosSequence;	// QoS data, TID 0
static unsigned s_PtkGeneration;
static uint32_t s_Rates;		// AP rates, bit (1 << WIFI_MAC_RATE)
static uint32_t s_BasicRates;
static bool s_Qos;				// WMM association: data frames are QoS data, TID 0
static bool s_Ht;				// HT association
static bool s_ShortGi;			// HT association, the AP receives the short guard interval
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
// The transmitter (Esp32WifiTxTake) is held while one of these is true: a
// transmission of ours is in the MAC, or an EAPOL frame waits at the head of
// the queue for the foreground to give its result to the supplicant.
static volatile bool s_Busy;
static volatile bool s_EapolWait;
static bool s_EapolFailed;
static bool s_Pmf;
static MacEngine *s_pMac;

static void BaEnd(StaBa_t *pBa);
static void BaDiscard(void);
static void BaExpire(StaBa_t *pBa);
static void TxStart(void);
static void TxFinish(StaTx_t *pTx, bool Failed);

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
	uint8_t *mem;
	uintptr_t state;
	unsigned i;

	// The transmitter is held while the queue is reset. A transmission still
	// in the MAC completes as not ours.
	state = DisableInterrupt();
	(void)Esp32WifiTxTake();
	s_Busy = false;
	s_EapolWait = false;
	s_AmpduCount = 0;
	s_BarBusy = false;
	EnableInterrupt(state);
	for (i = 0; i < STA_BA_COUNT; i++)
	{
		if (s_Ba[i].bActive)
		{
			BaEnd(&s_Ba[i]);
		}
	}
	WifiMacPacketKeysClear();
	Wipe(&s_Ptk, sizeof(s_Ptk));
	Wipe(s_Gtk, sizeof(s_Gtk));
	Wipe(s_Igtk, sizeof(s_Igtk));
	mem = WifiMacPacketTxMemory(nullptr);
	Wipe(mem, STA_TX_MEMORY);
	s_TxFifo = CFifoInit(mem, STA_TX_MEMORY, sizeof(StaTx_t), true);
	Wipe(s_Plain, sizeof(s_Plain));
	Wipe(&s_TxBa, sizeof(s_TxBa));
	s_TxBa.Start = s_QosSequence;
	// Frames dropped, not sent: no empty report
	Esp32WifiTxIdle(false);
}

// Rate of the AP. Under ERP protection the engine sends an RTS before OFDM
// and HT frames (Protect).
static bool RateSupported(unsigned Index)
{
	return (s_Rates & (1UL << s_RateLadder[Index])) != 0;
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
// when the AP allows it; 1 Mbps always uses the long one. MCS take the short
// guard interval when the AP receives it.
static WIFI_MAC_RATE RateCode(unsigned Index)
{
	WIFI_MAC_RATE rate = s_RateLadder[Index];

	if (s_ShortGi && WifiMacRateHt(rate))
	{
		return (WIFI_MAC_RATE)(rate - WIFI_MAC_RATE_MCS0 + WIFI_MAC_RATE_MCS0_SGI);
	}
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

// ERP protection of the AP to the engine: the RTS goes at its highest DSSS or
// CCK basic rate, which every station of the BSS receives, 1 Mbps if none.
static void Protect(void)
{
	static const unsigned ladder[] = {6, 2, 1};	// 11, 5.5 and 2 Mbps
	unsigned index = 0;
	unsigned i;

	for (i = 0; i < sizeof(ladder) / sizeof(ladder[0]) && index == 0; i++)
	{
		if (s_BasicRates & (1UL << s_RateLadder[ladder[i]]))
		{
			index = ladder[i];
		}
	}
	WifiMacPacketProtection(s_Protection, RateCode(index));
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

static unsigned Draw(const StaEdca_t *pEdca, unsigned Attempts)
{
	unsigned exp;

	exp = pEdca->CwMin + Attempts;
	if (exp > pEdca->CwMax)
	{
		exp = pEdca->CwMax;
	}
	s_Random ^= s_Random << 13;
	s_Random ^= s_Random >> 17;
	s_Random ^= s_Random << 5;

	return s_Random & ((1U << exp) - 1U);
}

static unsigned Backoff(const StaTx_t *pTx)
{
	return Draw(Edca(pTx), pTx->Attempts);
}

void Esp32WifiFrameInit(MacEngine *pMacEngine, const uint8_t *pMac, const uint8_t *pBssid, bool Pmf,
	uint16_t Rates, uint16_t BasicRates, bool ShortPreamble, uint8_t Erp)
{
	Esp32WifiFrameClear();
	s_pMac = pMacEngine;
	s_Pmf = Pmf;
	s_Sequence = 0;
	s_QosSequence = 0;
	s_TxBa.Start = 0;
	s_Qos = false;
	s_Ht = false;
	s_ShortGi = false;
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
	Protect();
	// Stations differ by their address and the time they associate
	s_Random ^= (uint32_t)Esp32WifiTime() ^ ((uint32_t)pMac[2] << 24) ^
		((uint32_t)pMac[3] << 16) ^ ((uint32_t)pMac[4] << 8) ^ pMac[5];
	if (s_Random == 0)
	{
		s_Random = 1;
	}
}

void Esp32WifiFrameAssociated(bool Qos, uint8_t HtMcs, bool ShortGi, uint8_t AmpduParams)
{
	// Rate and agreement state are also used by the transmit completion in
	// the MAC interrupt
	uintptr_t state = DisableInterrupt();

	s_Stats = {};
	s_TxBa.State = STA_TXBA_NONE;
	s_TxBa.Spacing = (AmpduParams >> 2) & 7;
	s_TxBa.LengthExp = AmpduParams & 3;
	s_Qos = Qos;
	s_Ht = Qos && HtMcs != 0;
	s_ShortGi = s_Ht && ShortGi;
	if (s_Ht)
	{
		s_Rates |= (uint32_t)HtMcs << WIFI_MAC_RATE_MCS0;
	}
	s_Rate = RateDown(STA_RATE_START);
	s_RateSuccesses = 0;
	s_RateFailures = 0;
	s_RateUp = STA_RATE_UP;
	s_RateProbe = false;
	EnableInterrupt(state);
}

void Esp32WifiFrameWmm(const uint8_t *pElement)
{
	const uint8_t *record;
	StaEdca_t *edca;
	uintptr_t state;
	unsigned i;

	if (!s_Qos)
	{
		return;
	}
	// Read by the transmit completion in the MAC interrupt
	state = DisableInterrupt();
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
	EnableInterrupt(state);
}

void Esp32WifiFrameErp(uint8_t Erp)
{
	uintptr_t state = DisableInterrupt();

	s_LongPreamble = (Erp & 4) != 0;
	s_Protection = (Erp & 2) != 0;
	Protect();
	EnableInterrupt(state);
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
	uintptr_t state;
	bool same;
	int result;

	if (Index > 3 || (Pairwise && Index))
	{
		return -1;
	}
	key = Pairwise ? &s_Ptk : &s_Gtk[Index];
	same = pKey && key->bValid && !memcmp(key->Key, pKey, sizeof(key->Key));
	// The transmit completion in the MAC interrupt takes packet numbers of
	// the pairwise key
	state = DisableInterrupt();
	result = Install(key, pKey, pSeq, SeqLen);
	if (!result && !same && Pairwise)
	{
		// A frame sent again after this keeps no packet number of the old key
		s_PtkGeneration++;
	}
	EnableInterrupt(state);
	if (result || same)
	{
		return result;
	}
	if (Pairwise)
	{
		BaDiscard();
	}
	if (!WifiMacPacketKey(Pairwise, Index, pKey, s_Bssid))
	{
		state = DisableInterrupt();
		Wipe(key, sizeof(*key));
		EnableInterrupt(state);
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
// that TID, which then waits for its acknowledgement (s_TxBa). Other frames
// share one sequence number.
static void Header(uint8_t *pFrame, uint8_t Type, uint8_t Flags, const uint8_t *pThird)
{
	bool qos = (Type & 0x8CU) == 0x88U;
	uint16_t *sequence = qos ? &s_QosSequence : &s_Sequence;
	uintptr_t state;

	memset(pFrame, 0, qos ? 26 : 24);
	pFrame[0] = Type;
	pFrame[1] = Flags;
	// The duration is set for each transmission, from its rate
	memcpy(pFrame + 4, s_Bssid, 6);
	memcpy(pFrame + 10, s_Mac, 6);
	memcpy(pFrame + 16, pThird, 6);
	// The window of QoS data is also moved by the transmit completion in the
	// MAC interrupt (TxBaDone)
	state = qos ? DisableInterrupt() : 0;
	pFrame[22] = (uint8_t)(*sequence << 4);
	pFrame[23] = (uint8_t)(*sequence >> 4);
	if (qos && ((*sequence - s_TxBa.Start) & 0xFFFU) < 64)
	{
		s_TxBa.Pending |= 1ULL << ((*sequence - s_TxBa.Start) & 0xFFFU);
	}
	*sequence = (*sequence + 1) & 0xFFF;
	if (qos)
	{
		EnableInterrupt(state);
	}
}

static uint16_t TxSequence(const uint8_t *pFrame)
{
	return (uint16_t)((pFrame[22] >> 4) | (pFrame[23] << 4));
}

// QoS data of sequence number Number acknowledged or given up: the oldest
// sequence number that waits moves past it, and past the following ones done
// before it
static void TxBaDone(uint16_t Number)
{
	unsigned offset = (Number - s_TxBa.Start) & 0xFFFU;

	if (offset < 64)
	{
		s_TxBa.Pending &= ~(1ULL << offset);
	}
	while (s_TxBa.Start != s_QosSequence && !(s_TxBa.Pending & 1))
	{
		s_TxBa.Start = (s_TxBa.Start + 1) & 0xFFFU;
		s_TxBa.Pending >>= 1;
	}
}

// Wipes what a frame used, leaving the block all zero
static void TxWipe(StaTx_t *pTx)
{
	Wipe(pTx->Frame, pTx->Length);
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

// ADDBA request for the QoS data of TID 0: immediate block ack, buffer size
// STA_TXBA_SIZE, no timeout, from the next sequence number. Protected under
// PMF.
static void TxBaRequest(void)
{
	uint8_t body[9];
	uint16_t params = 2 | (STA_TXBA_SIZE << 6);

	s_TxBa.Token++;
	body[0] = 3;			// Block ack
	body[1] = 0;			// ADDBA request
	body[2] = s_TxBa.Token;
	body[3] = (uint8_t)params;
	body[4] = (uint8_t)(params >> 8);
	body[5] = 0;
	body[6] = 0;
	body[7] = (uint8_t)(s_QosSequence << 4);
	body[8] = (uint8_t)(s_QosSequence >> 4);
	if (Esp32WifiFrameManagement(13, body, sizeof(body), s_Pmf))
	{
		s_TxBa.State = STA_TXBA_ASKED;
		s_TxBa.Deadline = (uint64_t)Esp32WifiTime() + STA_TXBA_REPLY_US;
	}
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
		memcmp(pData + 6, s_Mac, 6) ||
		(Eapol && (pData[12] != 0x88 || pData[13] != 0x8E)))
	{
		return -1;
	}
	if (Eapol ? CFifoAvail(s_TxFifo) < 1 : !Esp32WifiFrameTxRoom())
	{
		s_Stats.Refused++;
		return -1;
	}
	if (s_Ht && !Eapol && s_TxBa.State == STA_TXBA_NONE && CFifoUsed(s_TxFifo) >= 1 &&
		CFifoAvail(s_TxFifo) >= 3)
	{
		TxBaRequest();
	}
	tx = (StaTx_t *)CFifoResv(s_TxFifo);
	Header(tx->Frame, s_Qos ? 0x88 : 0x08, 1, pData);
	header = HeaderLength(tx->Frame);
	body = tx->Frame + header + (protect ? 8 : 0);
	memcpy(body, s_Llc, sizeof(s_Llc));
	memcpy(body + 6, pData + 12, Length - 12);
	plainLength = header + 8 + Length - 14;
	tx->Length = plainLength + (protect ? 8 : 0);
	tx->bCcmp = protect;
	tx->bBase = Eapol;
	tx->EapolLength = Eapol ? Length - 14 : 0;
	CFifoPut(s_TxFifo);
	s_Stats.TxData += Eapol ? 0 : 1;
	// Sent now if the transmitter is free, else from the completion of the
	// transmission before it
	if (Esp32WifiTxTake())
	{
		TxStart();
	}
	return 0;
}

bool Esp32WifiFrameTxRoom(void)
{
	return CFifoAvail(s_TxFifo) >= 2;
}

bool Esp32WifiFrameTxWait(uint32_t TimeoutUs)
{
	int64_t end;

	if (Esp32WifiFrameTxRoom())
	{
		return true;
	}
	if (!WifiMacPacketBusy())
	{
		return false;
	}
	s_Stats.TxWait++;
	end = Esp32WifiTime() + TimeoutUs;
	// The MAC interrupt completes the transmission and starts the next one:
	// the MAC stays busy until the queue has nothing it can send
	while (WifiMacPacketBusy() && !Esp32WifiFrameTxRoom() && Esp32WifiTime() < end)
	{
	}
	if (Esp32WifiFrameTxRoom())
	{
		return true;
	}
	s_Stats.TxWaitFull++;
	return false;
}

void Esp32WifiFrameRxHeld(void)
{
	s_Stats.RxHeld++;
}

bool Esp32WifiFrameManagement(uint8_t Subtype, const uint8_t *pBody, size_t Length,
	bool ProtectFrame)
{
	StaTx_t *tx;

	if (Length > 512 || (Length && !pBody))
	{
		return false;
	}
	tx = (StaTx_t *)CFifoResv(s_TxFifo);
	if (!tx)
	{
		return false;
	}
	Header(tx->Frame, Subtype << 4, 0, s_Bssid);
	memcpy(tx->Frame + 24 + (ProtectFrame ? 8 : 0), pBody, Length);
	tx->Length = 24 + Length + (ProtectFrame ? 8 : 0);
	tx->bCcmp = ProtectFrame;
	tx->bBase = true;
	CFifoPut(s_TxFifo);
	if (Esp32WifiTxTake())
	{
		TxStart();
	}
	return true;
}

// Packet number of a frame for its transmission. A frame sent again keeps its
// packet number. After a change of the pairwise key it takes a new one: a
// packet number of the old key is never used with the new key. False when no
// packet number is left: the station leaves.
static bool TxProtect(StaTx_t *pTx)
{
	if (!pTx->bProtected || pTx->PtkGeneration != s_PtkGeneration)
	{
		if (!Protect(pTx))
		{
			Esp32WifiStaFail(1);
			return false;
		}
		pTx->bProtected = true;
		pTx->PtkGeneration = s_PtkGeneration;
	}

	return true;
}

// Data frame that can go in an A-MPDU: QoS data with CCMP, not EAPOL
static bool Aggregable(const StaTx_t *pTx)
{
	return pTx->Frame[0] == 0x88 && pTx->bCcmp && !pTx->bBase;
}

// The data frames at the head of the queue in one A-MPDU on the agreement,
// when two or more of them can go: those not yet acknowledged, in the window
// of the agreement and in the longest A-MPDU at the rate of the first one
// (WifiMacAmpduLimit) and of the AP. They are next to each other in the queue
// memory (CFifoPeekMultiple), which ends the A-MPDU where the queue wraps; the
// frames after it go in the next one. False if none was sent.
static bool TxAmpdu(void)
{
	WifiMacMpdu_t mpdu[WIFI_MAC_AMPDU_COUNT];
	StaTx_t *tx;
	WIFI_MAC_RATE rate;
	size_t limit;
	unsigned spacing;
	unsigned ladder;
	unsigned count = 0;
	unsigned i;
	uint16_t duration;
	int n = STA_TX_COUNT;

	if (s_TxBa.State != STA_TXBA_ACTIVE)
	{
		return false;
	}
	tx = (StaTx_t *)CFifoPeekMultiple(s_TxFifo, &n);
	if (!tx || !Aggregable(tx))
	{
		return false;
	}
	ladder = RateOf(tx);
	rate = RateCode(ladder);
	// Zero for a rate other than HT: the frame goes alone
	limit = WifiMacAmpduLimit(rate);
	if (CFifoUsed(s_TxFifo) >= 2)
	{
		if (limit == 0)
		{
			s_Stats.AloneRate++;
		}
		else if (((TxSequence(tx->Frame) - s_TxBa.Start) & 0xFFFU) >= s_TxBa.Size)
		{
			s_Stats.AloneWindow++;
			s_Stats.Window = s_TxBa.Start;
			s_Stats.First = TxSequence(tx->Frame);
		}
		else if (n < 2)
		{
			s_Stats.AloneEnd++;
		}
	}
	if (limit > (8192U << s_TxBa.LengthExp) - 1)
	{
		limit = (8192U << s_TxBa.LengthExp) - 1;
	}
	spacing = WifiMacAmpduSpacing(rate, s_TxBa.Spacing);
	for (i = 0; i < (unsigned)n && count < WIFI_MAC_AMPDU_COUNT; i++)
	{
		if (tx[i].bAcked)
		{
			continue;
		}
		if (!Aggregable(&tx[i]) || ((TxSequence(tx[i].Frame) - s_TxBa.Start) & 0xFFFU) >= s_TxBa.Size)
		{
			break;
		}
		mpdu[count].pFrame = tx[i].Frame;
		mpdu[count].Length = tx[i].Length;
		if (WifiMacAmpduLength(mpdu, count + 1, true, spacing) > limit)
		{
			break;
		}
		s_Ampdu[count++] = &tx[i];
	}
	if (count < 2)
	{
		if (count == 1 && n >= 2 && CFifoUsed(s_TxFifo) >= 2)
		{
			s_Stats.AloneOther++;
		}
		return false;
	}
	duration = WifiMacBlockAckDuration(rate);
	for (i = 0; i < count; i++)
	{
		if (!TxProtect(s_Ampdu[i]))
		{
			return true;
		}
		s_Ampdu[i]->Rate = ladder;
		s_Ampdu[i]->Frame[2] = (uint8_t)duration;
		s_Ampdu[i]->Frame[3] = (uint8_t)(duration >> 8);
	}
	// Ours before the MAC can complete it
	s_AmpduCount = count;
	s_AmpduLength = WifiMacAmpduLength(mpdu, count, true, spacing);
	s_Busy = true;
	if (WifiMacPacketTxAmpdu(mpdu, count, true, rate, Backoff(s_Ampdu[0]), Edca(s_Ampdu[0])->Aifsn, spacing))
	{
		s_Stats.Ampdu++;
		s_Stats.AmpduMpdu += count;
	}
	else
	{
		s_AmpduCount = 0;
		s_Busy = false;
		Esp32WifiStaFail(1);
	}

	return true;
}

// Block ack request for TID 0, compressed bitmap, at the lowest basic rate:
// the AP does not wait for the sequence numbers before the oldest one that
// waits
static void TxBar(void)
{
	WIFI_MAC_RATE rate = RateCode(RateBase());
	uint16_t duration = WifiMacBlockAckDuration(rate);

	s_Bar[0] = 0x84;
	s_Bar[1] = 0;
	s_Bar[2] = (uint8_t)duration;
	s_Bar[3] = (uint8_t)(duration >> 8);
	memcpy(s_Bar + 4, s_Bssid, 6);
	memcpy(s_Bar + 10, s_Mac, 6);
	// Control: normal ack policy, compressed bitmap (bit 2), TID 0 in bits
	// 15:12; then the starting sequence number in bits 15:4
	s_Bar[16] = 4;
	s_Bar[17] = 0;
	s_Bar[18] = (uint8_t)(s_TxBa.Start << 4);
	s_Bar[19] = (uint8_t)(s_TxBa.Start >> 4);
	s_BarBusy = true;
	s_Busy = true;
	if (WifiMacPacketTx(s_Bar, sizeof(s_Bar), true, false, rate,
		Draw(&s_DataEdca, s_TxBa.BarAttempts), s_DataEdca.Aifsn))
	{
		s_Stats.Bar++;
	}
	else
	{
		s_BarBusy = false;
		s_Busy = false;
		Esp32WifiStaFail(1);
	}
}

// The head of the queue to the MAC: a block ack request, an A-MPDU or one
// frame. s_Busy is set when one went.
static void TxSubmit(void)
{
	StaTx_t *tx;
	WIFI_MAC_RATE rate;
	uint16_t duration;

	if (s_TxBa.bBar)
	{
		if (s_TxBa.State == STA_TXBA_ACTIVE)
		{
			TxBar();
			return;
		}
		s_TxBa.bBar = false;
	}
	tx = (StaTx_t *)CFifoPeek(s_TxFifo);
	if (!tx || (tx->bCcmp && !WifiMacPacketKeysReady()) || TxAmpdu())
	{
		return;
	}
	if (tx->bCcmp && !TxProtect(tx))
	{
		return;
	}
	tx->Rate = RateOf(tx);
	rate = RateCode(tx->Rate);
	duration = WifiMacAckDuration(rate);
	tx->Frame[2] = (uint8_t)duration;
	tx->Frame[3] = (uint8_t)(duration >> 8);
	s_Busy = true;
	if (WifiMacPacketTx(tx->Frame, tx->Length, true, tx->bCcmp, rate, Backoff(tx), Edca(tx)->Aifsn))
	{
		s_Stats.Sent++;
		if (tx->Frame[0] == 0x88)
		{
			s_Stats.Rate = (uint8_t)rate;
		}
	}
	else
	{
		s_Busy = false;
		Esp32WifiStaFail(1);
	}
}

// Sends the head of the queue. The caller owns the transmitter, as in the
// UART and USB transmit paths: Esp32WifiTxTake gave it, or the transmission
// that just completed held it. When nothing goes out it is given back.
static void TxStart(void)
{
	if (s_Busy || s_EapolWait)
	{
		return;
	}
	if (!WifiMacPacketBusy())
	{
		TxSubmit();
	}
	if (!s_Busy)
	{
		Esp32WifiTxIdle(CFifoUsed(s_TxFifo) == 0);
	}
}

void Esp32WifiFrameProcess(void)
{
	StaTx_t *tx;
	unsigned i;
	bool failed;

	for (i = 0; i < STA_BA_COUNT; i++)
	{
		if (s_Ba[i].bActive && s_Ba[i].Held && (uint64_t)Esp32WifiTime() >= s_Ba[i].Deadline)
		{
			BaExpire(&s_Ba[i]);
		}
	}
	if (s_TxBa.State == STA_TXBA_ASKED && (uint64_t)Esp32WifiTime() >= s_TxBa.Deadline)
	{
		s_TxBa.State = STA_TXBA_OFF;
	}
	if (s_EapolWait)
	{
		// The transmitter is held for this frame: its result to the
		// supplicant, which may queue the next message or install keys
		tx = (StaTx_t *)CFifoPeek(s_TxFifo);
		failed = s_EapolFailed;
		Esp32WifiStaEapolDone(tx->Frame + HeaderLength(tx->Frame) + (tx->bCcmp ? 8 : 0) + 8,
			tx->EapolLength, failed);
		// Unless the supplicant ended the link (Esp32WifiFrameClear)
		if (s_EapolWait)
		{
			TxFinish(tx, failed);
			s_EapolWait = false;
			TxStart();
		}
	}
	else if (CFifoUsed(s_TxFifo) && Esp32WifiTxTake())
	{
		// Frames that waited for the MAC or for keys
		TxStart();
	}
}

const Esp32WifiFrameStats_t *Esp32WifiFrameStats(void)
{
	return &s_Stats;
}

bool Esp32WifiFramePending(void)
{
	return CFifoUsed(s_TxFifo) != 0;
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

// Frames at the head of the queue that are done leave it. A frame kept for IP
// can then go (Esp32WifiTxFreed).
static void TxRelease(void)
{
	StaTx_t *tx = (StaTx_t *)CFifoPeek(s_TxFifo);

	while (tx && tx->bAcked)
	{
		TxWipe(tx);
		CFifoRelease(s_TxFifo, 1);
		tx = (StaTx_t *)CFifoPeek(s_TxFifo);
	}
	Esp32WifiTxFreed();
}

// The frame at the head of the queue, sent alone, is done: acknowledged or
// given up. It leaves the queue, and the frames done after it.
static void TxFinish(StaTx_t *pTx, bool Failed)
{
	if (pTx->Frame[0] == 0x88)
	{
		// The AP is told not to wait for QoS data given up on the agreement
		s_TxBa.bBar |= Failed && s_TxBa.State == STA_TXBA_ACTIVE;
		TxBaDone(TxSequence(pTx->Frame));
	}
	TxWipe(pTx);
	CFifoRelease(s_TxFifo, 1);
	TxRelease();
}

// Completion of an A-MPDU: the MPDUs in the block ack are done. The others
// are sent again with the Retry bit, or given up after STA_TX_ATTEMPTS
// transmissions; the AP is then sent a block ack request.
static void AmpduDone(uint32_t Result)
{
	StaTx_t *tx;
	Esp32WifiAmpduDetail_t *detail;
	uint64_t bitmap = 0;
	uint16_t ssn = 0;
	unsigned reason = (Result >> 12) & 15U;
	unsigned acked = 0;
	unsigned offset;
	unsigned i;
	bool answered;
	bool first = s_Ampdu[0]->Attempts == 0 && s_Ampdu[0]->Rate == s_Rate;

	answered = reason == 0 && WifiMacPacketBlockAck(&ssn, &bitmap);
	if (s_Stats.Ampdu && s_Stats.Ampdu <= ESP32_WIFI_AMPDU_DETAIL)
	{
		detail = &s_Stats.Detail[s_Stats.Ampdu - 1];
		detail->Start = TxSequence(s_Ampdu[0]->Frame);
		detail->Count = (uint16_t)s_AmpduCount;
		detail->Result = Result;
		detail->Ssn = ssn;
		detail->bAnswered = answered;
		detail->Bitmap = bitmap;
	}
	s_Stats.AmpduMissed += answered ? 0 : 1;
	for (i = 0; i < s_AmpduCount; i++)
	{
		tx = s_Ampdu[i];
		offset = (TxSequence(tx->Frame) - ssn) & 0xFFFU;
		if (answered && offset < 64 && ((bitmap >> offset) & 1U))
		{
			acked++;
			s_Stats.AmpduAcked++;
		}
		else
		{
			tx->Attempts++;
			if (tx->Attempts < STA_TX_ATTEMPTS && Resend(Result))
			{
				tx->Frame[1] |= 0x08;
				continue;
			}
			s_TxBa.bBar = true;
			s_Stats.GivenUp++;
		}
		tx->bAcked = true;
		TxBaDone(TxSequence(tx->Frame));
	}
	if (s_AmpduLength > ESP32_WIFI_AMPDU_CHECK)
	{
		s_Stats.AmpduLong++;
		s_Stats.AmpduLongFull += answered && acked == s_AmpduCount ? 1 : 0;
	}
	// A first transmission at the rate counts as acknowledged when the block
	// ack has half of the MPDUs or more. Only a block ack or its absence tells
	// about the rate, not a collision.
	if (first && (answered || reason == 5))
	{
		RateResult(answered && acked * 2 >= s_AmpduCount);
	}
	s_AmpduCount = 0;
	s_Busy = false;
	TxRelease();
}

static void BarDone(uint32_t Result)
{
	s_BarBusy = false;
	s_Busy = false;
	s_TxBa.BarAttempts++;
	if (((Result >> 12) & 15U) == 0 || s_TxBa.BarAttempts >= STA_TX_ATTEMPTS || !Resend(Result))
	{
		s_TxBa.bBar = false;
		s_TxBa.BarAttempts = 0;
	}
}

static void TxComplete(uint32_t Result)
{
	StaTx_t *tx;
	bool failed;

	if (s_Busy && s_BarBusy)
	{
		BarDone(Result);
		return;
	}
	if (s_Busy && s_AmpduCount)
	{
		AmpduDone(Result);
		return;
	}
	tx = (StaTx_t *)CFifoPeek(s_TxFifo);
	if (!s_Busy || !tx)
	{
		return;
	}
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
		// TxStart submits it again.
		tx->Frame[1] |= 0x08;
		s_Busy = false;
		return;
	}
	s_Stats.GivenUp += failed ? 1 : 0;
	if (tx->EapolLength)
	{
		// The supplicant takes the result in the foreground
		// (Esp32WifiFrameProcess). The frame stays at the head of the queue
		// and the transmitter stays held until then.
		s_EapolFailed = failed;
		s_EapolWait = true;
		s_Busy = false;
		return;
	}
	s_Busy = false;
	TxFinish(tx, failed);
}

// Called by the packet engine in the MAC interrupt
void Esp32WifiFrameTxDone(uint32_t Result, bool)
{
	if (!s_Busy)
	{
		// Not a transmission of the queue (a scan probe, or one sent before
		// Esp32WifiFrameClear): the MAC is free for the frames waiting
		if (CFifoUsed(s_TxFifo) && Esp32WifiTxTake())
		{
			TxStart();
		}
		return;
	}
	TxComplete(Result);
	// The next frame, or this one again, goes as soon as the MAC is free
	TxStart();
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
		s_Stats.RxData++;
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

static StaBa_t *BaSession(unsigned Tid)
{
	unsigned i;

	for (i = 0; i < STA_BA_COUNT; i++)
	{
		if (s_Ba[i].bActive && s_Ba[i].Tid == Tid)
		{
			return &s_Ba[i];
		}
	}

	return nullptr;
}

// QoS data of an agreement, in sequence order: replay check, then IP or the
// key exchange
static void BaDeliver(unsigned Tid, const uint8_t *pSource, const uint8_t *pBody, size_t Length,
	uint64_t Pn, bool Protected, bool AmsduFrame)
{
	if (Protected)
	{
		if (Pn <= s_Ptk.RxPn[Tid])
		{
			s_Stats.RxReplay++;
			return;
		}
		s_Ptk.RxPn[Tid] = Pn;
	}
	if (AmsduFrame)
	{
		if (Protected && Esp32WifiStaAuthorized())
		{
			Amsdu(pBody, Length, false);
		}
	}
	else
	{
		Msdu(s_Mac, pSource, pBody, Length, false, Protected);
	}
}

// Moves the window one sequence number, giving the station the frame at its
// start if kept. The window is updated first: the frame can carry a key
// exchange message that installs a pairwise key, which drops the kept frames.
static void BaStep(StaBa_t *pBa)
{
	StaBaFrame_t *frame = &pBa->Frame[pBa->Head];

	pBa->Head = (pBa->Head + 1) % pBa->Size;
	pBa->Start = (pBa->Start + 1) & 0xFFFU;
	if (frame->bHeld)
	{
		frame->bHeld = false;
		pBa->Held--;
		BaDeliver(pBa->Tid, frame->Source, frame->Body, frame->Length, frame->Pn,
			frame->bProtected, frame->bAmsdu);
	}
}

// Gives the station the kept frames that follow the window start. With
// frames still kept after a gap, the missing frame is waited for from now if
// the window has moved since Start, or had no frame kept.
static void BaRelease(StaBa_t *pBa, uint16_t Start)
{
	while (pBa->Held && pBa->Frame[pBa->Head].bHeld)
	{
		BaStep(pBa);
	}
	if (!pBa->Held)
	{
		pBa->Deadline = 0;
	}
	else if (!pBa->Deadline || pBa->Start != Start)
	{
		pBa->Deadline = (uint64_t)Esp32WifiTime() + STA_BA_TIMEOUT_US;
	}
}

// Moves the window start to Sequence, giving the station the kept frames
// before it. Once no frame is kept, the window takes the rest of the move at
// once: the place of its start in Frame no longer matters.
static void BaMove(StaBa_t *pBa, uint16_t Sequence)
{
	unsigned count = (Sequence - pBa->Start) & 0xFFFU;

	for (; count && pBa->Held; count--)
	{
		BaStep(pBa);
	}
	pBa->Start = Sequence & 0xFFFU;
}

// QoS data of an agreement after the CCMP checks. 802.11 receive reordering:
// a frame from the half of the sequence space before the window is old, a
// frame past the window moves the window to end with it.
static void BaRx(StaBa_t *pBa, uint16_t Sequence, const uint8_t *pSource, const uint8_t *pBody,
	size_t Length, uint64_t Pn, bool Protected, bool AmsduFrame)
{
	StaBaFrame_t *frame;
	uint16_t start = pBa->Start;
	unsigned offset = (Sequence - pBa->Start) & 0xFFFU;

	if (offset >= 2048)
	{
		s_Stats.RxOld++;
		return;
	}
	if (offset >= pBa->Size)
	{
		BaMove(pBa, Sequence - pBa->Size + 1);
		offset = pBa->Size - 1;
	}
	frame = &pBa->Frame[(pBa->Head + offset) % pBa->Size];
	if (frame->bHeld)
	{
		// Sent again: the frame is already kept
		s_Stats.RxRepeat++;
		return;
	}
	if (offset == 0)
	{
		// In order: to the station from the receive buffer
		pBa->Head = (pBa->Head + 1) % pBa->Size;
		pBa->Start = (pBa->Start + 1) & 0xFFFU;
		BaDeliver(pBa->Tid, pSource, pBody, Length, Pn, Protected, AmsduFrame);
	}
	else
	{
		// An MSDU longer than the buffer is not given to the station
		frame->Length = Length <= sizeof(frame->Body) ? (uint16_t)Length : 0;
		memcpy(frame->Body, pBody, frame->Length);
		memcpy(frame->Source, pSource, 6);
		frame->Pn = Pn;
		frame->bProtected = Protected;
		frame->bAmsdu = AmsduFrame;
		frame->bHeld = true;
		pBa->Held++;
	}
	BaRelease(pBa, start);
}

// The missing frame at the window start is given up: the window moves to the
// next kept frame
static void BaExpire(StaBa_t *pBa)
{
	uint16_t start = pBa->Start;

	while (pBa->Held && !pBa->Frame[pBa->Head].bHeld)
	{
		pBa->Head = (pBa->Head + 1) % pBa->Size;
		pBa->Start = (pBa->Start + 1) & 0xFFFU;
	}
	BaRelease(pBa, start);
}

static void BaEnd(StaBa_t *pBa)
{
	WifiMacPacketBlockAckEnd(pBa - s_Ba);
	Wipe(pBa, sizeof(*pBa));
}

// A new pairwise key: the kept frames were decrypted with the old one and
// their packet numbers are not those of the new key. They keep their place in
// the window but give the station nothing.
static void BaDiscard(void)
{
	StaBaFrame_t *frame;
	unsigned i;
	unsigned j;

	for (i = 0; i < STA_BA_COUNT; i++)
	{
		for (j = 0; j < STA_BA_WINDOW; j++)
		{
			frame = &s_Ba[i].Frame[j];
			if (frame->bHeld)
			{
				Wipe(frame->Body, frame->Length);
				frame->Length = 0;
				frame->bProtected = false;
			}
		}
	}
}

unsigned Esp32WifiFrameBlockAck(unsigned Tid, uint16_t Ssn, unsigned Size)
{
	StaBa_t *ba = BaSession(Tid);
	unsigned i;

	if (!s_Ht || Tid > 7)
	{
		return 0;
	}
	if (ba)
	{
		// A new agreement for the TID: the kept frames go first, in order
		BaMove(ba, ba->Start + ba->Size);
	}
	for (i = 0; !ba && i < STA_BA_COUNT; i++)
	{
		if (!s_Ba[i].bActive)
		{
			ba = &s_Ba[i];
		}
	}
	if (!ba)
	{
		return 0;
	}
	if (!WifiMacPacketBlockAckStart(ba - s_Ba, s_Bssid, Tid, Ssn))
	{
		if (ba->bActive)
		{
			BaEnd(ba);
		}
		return 0;
	}
	ba->Tid = Tid;
	ba->Start = Ssn & 0xFFFU;
	ba->Head = 0;
	ba->Held = 0;
	ba->Deadline = 0;
	ba->Size = Size && Size < STA_BA_WINDOW ? Size : STA_BA_WINDOW;
	ba->bActive = true;

	return ba->Size;
}

bool Esp32WifiFrameBlockAckEnd(unsigned Tid)
{
	StaBa_t *ba = BaSession(Tid);

	if (!ba)
	{
		return false;
	}
	BaMove(ba, ba->Start + ba->Size);
	BaEnd(ba);

	return true;
}

int Esp32WifiFrameBlockAckReply(uint8_t Token, uint16_t Status, uint16_t Params)
{
	unsigned size = Params >> 6;
	uintptr_t state;

	if (s_TxBa.State != STA_TXBA_ASKED || Token != s_TxBa.Token)
	{
		return -1;
	}
	// Immediate block ack (bit 1) for TID 0 (bits 5:2), with a buffer
	if (Status || (Params & 0x3EU) != 2 || size == 0)
	{
		s_TxBa.State = STA_TXBA_OFF;
		return 0;
	}
	// The window, then the agreement, as the transmit completion in the MAC
	// interrupt reads them
	state = DisableInterrupt();
	s_TxBa.Size = size < STA_TXBA_SIZE ? size : STA_TXBA_SIZE;
	s_TxBa.State = STA_TXBA_ACTIVE;
	EnableInterrupt(state);

	return s_TxBa.Size;
}

bool Esp32WifiFrameBlockAckSentEnd(unsigned Tid)
{
	uintptr_t state;

	if (Tid || (s_TxBa.State != STA_TXBA_ACTIVE && s_TxBa.State != STA_TXBA_ASKED))
	{
		return false;
	}
	// Also used by the transmit completion in the MAC interrupt
	state = DisableInterrupt();
	s_TxBa.State = STA_TXBA_OFF;
	s_TxBa.bBar = false;
	EnableInterrupt(state);

	return true;
}

void Esp32WifiFrameRx(const WifiMacRxView_t *pView)
{
	const uint8_t *frame = pView->pFrame;
	const uint8_t *body;
	StaKey_t *key;
	StaBa_t *ba = nullptr;
	size_t header = 24;
	size_t length;
	uint64_t pn = 0;
	unsigned tid = 0;
	unsigned keyid;
	uint16_t sequence;
	uint16_t start;
	uint8_t subtype;
	bool data;
	bool group;
	bool protectedFrame;
	bool amsdu = false;

	// Block ack request of the AP, one TID (bit 1 of the control clear): the
	// frames before its starting sequence number are not sent again
	if (pView->Length >= 20 && frame[0] == 0x84 && !(frame[16] & 2) &&
		!memcmp(frame + 4, s_Mac, 6) && !memcmp(frame + 10, s_Bssid, 6))
	{
		ba = BaSession(frame[17] >> 4);
		sequence = (uint16_t)(frame[18] | (frame[19] << 8)) >> 4;
		if (ba && ((sequence - ba->Start) & 0xFFFU) < 2048)
		{
			start = ba->Start;
			BaMove(ba, sequence);
			BaRelease(ba, start);
		}
		return;
	}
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
		// Individually addressed QoS data of an agreement goes through its window
		ba = group ? nullptr : BaSession(tid);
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
			s_Stats.RxReplay++;
			return;
		}
		// C6 DMA retains the IV and strips the eight-byte MIC. The packet owner
		// admits only interface0 hardware-authenticated CCMP with RX state 0.
		// Never send this plaintext back through the general decrypt engine.
		if (!pView->bCcmp || pView->State || pView->EndState || !(pView->Match & 1U))
		{
			return;
		}
		// The window of an agreement takes the packet number in sequence order
		if (!ba)
		{
			key->RxPn[tid] = pn;
		}
		body += 8;
		length -= 8;
	}
	if (ba)
	{
		BaRx(ba, (uint16_t)(frame[22] | (frame[23] << 8)) >> 4, frame + 16, body, length, pn,
			protectedFrame, amsdu);
	}
	else if (data && amsdu)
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
