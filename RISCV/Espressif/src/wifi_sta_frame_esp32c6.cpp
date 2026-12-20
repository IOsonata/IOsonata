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

#include <string.h>
#include "syslog.h"
#include "crypto/icrypto.h"
#include "wifi_sta_esp32c6.h"

#define STA_TX_COUNT 4
#define STA_FRAME_MAX 1600

typedef struct {
	uint8_t Key[16];
	uint64_t RxPn[17];
	uint64_t TxPn;
	bool bValid;
} StaKey_t;
typedef struct {
	uint8_t Frame[STA_FRAME_MAX];
	uint8_t Eapol[NET_INTRF_FRAME_SIZE];
	size_t Length;
	size_t EapolLength;
	bool bCcmp;
} StaTx_t;
typedef struct {
	uint32_t TxAccepted;
	uint32_t TxRejected;
	uint32_t TxProtectFailed;
	uint32_t TxCompleted;
	uint32_t TxFailed;
	uint32_t RxProtected;
	uint32_t RxKeyDropped;
	uint32_t RxReplayDropped;
	uint32_t RxDecryptFailed;
	uint32_t RxEthernet;
	uint32_t RxFormatDropped;
	uint32_t RxSeen;
	uint32_t RxDataSeen;
	uint32_t RxProtectedSeen;
	uint32_t RxHeaderDropped;
	uint32_t RxAddressDropped;
	uint32_t RxTypeDropped;
} StaFrameStats_t;

static StaFrameStats_t s_Stats;
static StaKey_t s_Ptk;
static StaKey_t s_Gtk[4];
static StaKey_t s_Igtk[2];
static StaTx_t s_Tx[STA_TX_COUNT];
static uint8_t s_Plain[STA_FRAME_MAX];
static uint8_t s_Mac[6];
static uint8_t s_Bssid[6];
static unsigned s_Head;
static unsigned s_Count;
static uint16_t s_Sequence;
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

void Esp32WifiFrameInit(MacEngine *pMacEngine, const uint8_t *pMac, const uint8_t *pBssid, bool Pmf)
{
	Esp32WifiFrameClear();
	s_pMac = pMacEngine;
	s_Pmf = Pmf;
	s_Sequence = 0;
	s_Stats = {};
	memcpy(s_Mac, pMac, 6);
	memcpy(s_Bssid, pBssid, 6);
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

static void Header(uint8_t *pFrame, uint8_t Type, uint8_t Flags, const uint8_t *pThird)
{
	memset(pFrame, 0, 24);
	pFrame[0] = Type;
	pFrame[1] = Flags;
	pFrame[2] = 314 & 255;
	pFrame[3] = 314 >> 8;
	memcpy(pFrame + 4, s_Bssid, 6);
	memcpy(pFrame + 10, s_Mac, 6);
	memcpy(pFrame + 16, pThird, 6);
	pFrame[22] = (uint8_t)(s_Sequence << 4);
	pFrame[23] = (uint8_t)(s_Sequence >> 4);
	s_Sequence = (s_Sequence + 1) & 0xFFF;
}

static bool Protect(StaTx_t *pTx)
{
	uint8_t *iv = pTx->Frame + 24;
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
	size_t plainLength;
	bool protect = s_Ptk.bValid;
	static const uint8_t llc[] = {0xAA, 0xAA, 3, 0, 0, 0};

	if (!s_pMac || !pData || Length < 14 || Length > NET_INTRF_FRAME_SIZE ||
		!Esp32WifiStaAssociated() || (!Eapol && !Esp32WifiStaAuthorized()) ||
		s_Count >= (Eapol ? STA_TX_COUNT : STA_TX_COUNT - 1) ||
		memcmp(pData + 6, s_Mac, 6) ||
		(Eapol && (pData[12] != 0x88 || pData[13] != 0x8E)))
	{
		if (!Eapol)
		{
			s_Stats.TxRejected++;
		}
		return -1;
	}
	tx = &s_Tx[(s_Head + s_Count) % STA_TX_COUNT];
	*tx = {};
	Header(tx->Frame, 0x08, 1, pData);
	body = tx->Frame + 24 + (protect ? 8 : 0);
	memcpy(body, llc, sizeof(llc));
	memcpy(body + 6, pData + 12, Length - 12);
	plainLength = 24 + 8 + Length - 14;
	tx->Length = plainLength + (protect ? 8 : 0);
	tx->bCcmp = protect;
	if (Eapol)
	{
		tx->EapolLength = Length - 14;
		memcpy(tx->Eapol, pData + 14, tx->EapolLength);
	}
	else
	{
		s_Stats.TxAccepted++;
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
	*tx = {};
	Header(tx->Frame, Subtype << 4, 0, s_Bssid);
	memcpy(tx->Frame + 24 + (ProtectFrame ? 8 : 0), pBody, Length);
	tx->Length = 24 + Length + (ProtectFrame ? 8 : 0);
	tx->bCcmp = ProtectFrame;
	s_Count++;
	return true;
}

void Esp32WifiFrameProcess(void)
{
	StaTx_t *tx;

	if (!s_Busy && s_Count && !WifiMacPacketBusy())
	{
		tx = &s_Tx[s_Head];
		if (tx->bCcmp)
		{
			if (!WifiMacPacketKeysReady())
			{
				return;
			}
			if (!Protect(tx))
			{
				s_Stats.TxProtectFailed++;
				Esp32WifiStaFail(1);
				return;
			}
		}
		if (WifiMacPacketTx(tx->Frame, tx->Length, true, tx->bCcmp))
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

void Esp32WifiFrameTxDone(uint32_t Result, bool)
{
	StaTx_t *tx;

	if (!s_Busy || !s_Count)
	{
		return;
	}
	tx = &s_Tx[s_Head];
	if (tx->EapolLength)
	{
		Esp32WifiStaEapolDone(tx->Eapol, tx->EapolLength, ((Result >> 12) & 15U) != 0);
	}
	else if ((tx->Frame[0] & 12) == 8)
	{
		s_Stats.TxCompleted++;
		if ((Result >> 12) & 15U)
		{
			s_Stats.TxFailed++;
		}
		if (s_Stats.TxCompleted <= 8)
		{
			SysLogPrintf(SysLogGet(), "Wi-Fi data TX complete bytes=%u result=%08lx %s\r\n",
				(unsigned)(tx->Length + (tx->bCcmp ? 8 : 0)), (unsigned long)Result,
				((Result >> 12) & 15U) ? "FAILED" : "ACK received");
		}
	}
	Wipe(tx, sizeof(*tx));
	s_Head = (s_Head + 1) % STA_TX_COUNT;
	s_Count--;
	s_Busy = false;
}

void Esp32WifiFrameReport(void)
{
	SysLogPrintf(SysLogGet(), "Wi-Fi station RX seen=%lu data=%lu protected-seen=%lu header-drop=%lu address-drop=%lu type-drop=%lu\r\n",
		(unsigned long)s_Stats.RxSeen, (unsigned long)s_Stats.RxDataSeen,
		(unsigned long)s_Stats.RxProtectedSeen, (unsigned long)s_Stats.RxHeaderDropped,
		(unsigned long)s_Stats.RxAddressDropped, (unsigned long)s_Stats.RxTypeDropped);
	SysLogPrintf(SysLogGet(), "Wi-Fi data TX accepted=%lu rejected=%lu protect-failed=%lu completed=%lu failed=%lu pending=%u\r\n",
		(unsigned long)s_Stats.TxAccepted, (unsigned long)s_Stats.TxRejected,
		(unsigned long)s_Stats.TxProtectFailed, (unsigned long)s_Stats.TxCompleted,
		(unsigned long)s_Stats.TxFailed, s_Count);
	SysLogPrintf(SysLogGet(), "Wi-Fi protected RX=%lu key-drop=%lu replay-drop=%lu decrypt-failed=%lu Ethernet=%lu format-drop=%lu\r\n",
		(unsigned long)s_Stats.RxProtected, (unsigned long)s_Stats.RxKeyDropped,
		(unsigned long)s_Stats.RxReplayDropped, (unsigned long)s_Stats.RxDecryptFailed,
		(unsigned long)s_Stats.RxEthernet, (unsigned long)s_Stats.RxFormatDropped);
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
	bool eapol;
	static const uint8_t llc[] = {0xAA, 0xAA, 3, 0, 0, 0};

	s_Stats.RxSeen++;
	if (pView->Length >= 2)
	{
		s_Stats.RxDataSeen += (frame[0] & 12) == 8;
		s_Stats.RxProtectedSeen += (frame[1] & 0x40) != 0;
	}
	if (pView->Length >= 24 && (frame[0] & 12) == 8 && s_Stats.RxDataSeen <= 8)
	{
		SysLogPrintf(SysLogGet(), "Wi-Fi data RX FC=%02x%02x bytes=%u RA-match=%u group=%u AP-match=%u\r\n",
			frame[1], frame[0], (unsigned)pView->Length, !memcmp(frame + 4, s_Mac, 6),
			(frame[4] & 1) != 0, !memcmp(frame + 10, s_Bssid, 6));
	}
	if (pView->Length < 24 || (frame[0] & 3) || (frame[1] & 0x84) || (frame[22] & 15))
	{
		s_Stats.RxHeaderDropped++;
		return;
	}
	if (memcmp(frame + 10, s_Bssid, 6))
	{
		s_Stats.RxAddressDropped++;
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
		s_Stats.RxAddressDropped++;
		return;
	}
	if (!data && group && (subtype == 1 || subtype == 11))
	{
		s_Stats.RxAddressDropped++;
		return;
	}
	if (data && subtype != 0 && subtype != 8)
	{
		s_Stats.RxTypeDropped++;
		return;
	}
	if (data && subtype == 8)
	{
		header = 26;
		if (pView->Length < header || (frame[24] & 0x80))
		{
			s_Stats.RxFormatDropped++;
			return; // A-MSDU was not negotiated by this legacy station.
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
		s_Stats.RxProtected++;
		if (length < 8 || body[2] || (body[3] & 0x3F) != 0x20)
		{
			s_Stats.RxFormatDropped++;
			return;
		}
		keyid = body[3] >> 6;
		key = group ? &s_Gtk[keyid] : &s_Ptk;
		pn = (uint64_t)body[0] | ((uint64_t)body[1] << 8) |
			((uint64_t)body[4] << 16) | ((uint64_t)body[5] << 24) |
			((uint64_t)body[6] << 32) | ((uint64_t)body[7] << 40);
		if ((!group && keyid) || !key->bValid || (!data && group))
		{
			s_Stats.RxKeyDropped++;
			return;
		}
		if (pn <= key->RxPn[tid])
		{
			s_Stats.RxReplayDropped++;
			return;
		}
		// C6 DMA retains the IV and strips the eight-byte MIC. The packet owner
		// admits only interface0 hardware-authenticated CCMP with RX state 0.
		// Never send this plaintext back through the general decrypt engine.
		if (!pView->bCcmp || pView->State || pView->EndState || !(pView->Match & 1U))
		{
			s_Stats.RxDecryptFailed++;
			return;
		}
		key->RxPn[tid] = pn;
		body += 8;
		length -= 8;
	}
	if (data)
	{
		eapol = length >= 8 && body[6] == 0x88 && body[7] == 0x8E;
		if (length >= 8 && length <= NET_INTRF_FRAME_SIZE - 6 && !memcmp(body, llc, 6))
		{
			if (eapol && !group && Esp32WifiStaAssociated())
			{
				Esp32WifiStaEapol(body + 8, length - 8);
			}
			else if (!eapol && protectedFrame && Esp32WifiStaAuthorized())
			{
				memcpy(s_Plain, frame + 4, 6);
				memcpy(s_Plain + 6, frame + 16, 6);
				memcpy(s_Plain + 12, body + 6, length - 6);
				s_Stats.RxEthernet++;
				Esp32WifiReceive(s_Plain, length + 6);
			}
		}
		else
		{
			s_Stats.RxFormatDropped++;
		}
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
