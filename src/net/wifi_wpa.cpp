/**-------------------------------------------------------------------------
@file	wifi_wpa.cpp

@brief	Wi-Fi WPA2-Personal key exchange for a station

@author	Hoang Nguyen Hoan
@date	Dec. 21, 2026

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

#include "net/wifi_wpa.h"

// EAPOL-Key frame, IEEE 802.11-2020 12.7.2. Offsets from the EAPOL header.
#define EAPOL_VERSION				1
#define EAPOL_TYPE_KEY				3
#define EAPOL_HDR_SIZE				4
#define KEY_DESC_OFFSET				4
#define KEY_INFO_OFFSET				5
#define KEY_LEN_OFFSET				7
#define KEY_REPLAY_OFFSET			9
#define KEY_NONCE_OFFSET			17
#define KEY_RSC_OFFSET				65
#define KEY_MIC_OFFSET				81
#define KEY_DATALEN_OFFSET			97
#define KEY_DATA_OFFSET				99

#define KEY_REPLAY_SIZE				8
#define KEY_MIC_SIZE				16
#define KEY_DESC_RSN				2

#define KEY_INFO_VERSION_MASK		0x0007
#define KEY_INFO_VERSION_SHA1		2		// HMAC-SHA-1 MIC, AES key wrap
#define KEY_INFO_VERSION_CMAC		3		// AES-CMAC MIC, AES key wrap
#define KEY_INFO_PAIRWISE			0x0008
#define KEY_INFO_ACK				0x0080
#define KEY_INFO_MIC				0x0100
#define KEY_INFO_SECURE				0x0200
#define KEY_INFO_ERROR				0x0400
#define KEY_INFO_REQUEST			0x0800
#define KEY_INFO_ENCRYPTED			0x1000
#define KEY_INFO_SMK				0x2000

#define ELEMENT_RSN					48
#define ELEMENT_VENDOR				221
#define KDE_GTK						1
#define KDE_IGTK					9

#define PTK_KCK_OFFSET				0
#define PTK_KEK_OFFSET				16
#define PTK_TK_OFFSET				32

#define PBKDF2_ROUNDS				4096
#define SHA1_SIZE					20
#define SHA256_SIZE					32
#define PTK_DATA_SIZE				(2 * WIFI_WPA_ADDR_SIZE + 2 * WIFI_WPA_NONCE_SIZE)

static const uint8_t s_RsnOui[3] = { 0x00, 0x0F, 0xAC };
static const char s_PtkLabel[] = "Pairwise key expansion";

static uint16_t Be16(const uint8_t *pData)
{
	return (uint16_t)((pData[0] << 8) | pData[1]);
}

static uint16_t Le16(const uint8_t *pData)
{
	return (uint16_t)(pData[0] | (pData[1] << 8));
}

static void PutBe16(uint8_t *pData, uint16_t Val)
{
	pData[0] = (uint8_t)(Val >> 8);
	pData[1] = (uint8_t)Val;
}

// Comparison time does not depend on where the data differs
static bool Equal(const uint8_t *pA, const uint8_t *pB, size_t Len)
{
	uint8_t diff = 0;
	size_t i;

	for (i = 0; i < Len; i++)
	{
		diff |= pA[i] ^ pB[i];
	}

	return diff == 0;
}

static CryptoKey PlainKey(CRYPTO_KEY_TYPE Type, uint32_t Usage, const uint8_t *pData, size_t Len)
{
	CryptoKey key = {};

	key.Type = Type;
	key.Loc = CRYPTO_KEY_LOC_PLAIN;
	key.Usage = Usage;
	key.Plain.pData = pData;
	key.Plain.Len = Len;

	return key;
}

static void Fail(WifiWpaDev_t * const pDev, uint16_t Reason)
{
	pDev->State = WIFI_WPA_STATE_FAILED;
	pDev->Reason = Reason;
}

// Suite type of an OUI 00-0F-AC selector, 0 for another OUI
static uint32_t Suite(const uint8_t *pData)
{
	return memcmp(pData, s_RsnOui, sizeof(s_RsnOui)) == 0 ? pData[3] : 0;
}

static bool SuiteList(const uint8_t **ppData, size_t *pLeft, uint32_t *pSuites)
{
	const uint8_t *p = *ppData;
	size_t count;
	size_t i;
	uint32_t type;

	if (*pLeft < 2)
	{
		return false;
	}
	count = Le16(p);
	p += 2;
	*pLeft -= 2;
	if (count == 0 || count > *pLeft / 4)
	{
		return false;
	}
	*pSuites = 0;
	for (i = 0; i < count; i++)
	{
		type = Suite(p);
		if (type != 0 && type < 32)
		{
			*pSuites |= 1UL << type;
		}
		p += 4;
	}
	*pLeft -= count * 4;
	*ppData = p;

	return true;
}

bool WifiRsnParse(const uint8_t *pIe, size_t Len, WifiRsn_t *pRsn)
{
	const uint8_t *p;
	size_t left;
	size_t count;

	if (pIe == nullptr || pRsn == nullptr || Len < 4 || Len > WIFI_WPA_RSN_SIZE ||
		pIe[0] != ELEMENT_RSN || pIe[1] != Len - 2 || Le16(pIe + 2) != 1)
	{
		return false;
	}

	pRsn->GroupCipher = WIFI_RSN_CIPHER_CCMP;
	pRsn->PairwiseCiphers = 1UL << WIFI_RSN_CIPHER_CCMP;
	pRsn->AkmSuites = 1UL << WIFI_RSN_AKM_8021X;
	pRsn->MgmtGroupCipher = WIFI_RSN_CIPHER_BIP_CMAC;
	pRsn->Capabilities = 0;

	p = pIe + 4;
	left = Len - 4;
	if (left == 0)
	{
		return true;
	}
	if (left < 4)
	{
		return false;
	}
	pRsn->GroupCipher = Suite(p);
	p += 4;
	left -= 4;
	if (left == 0)
	{
		return true;
	}
	if (SuiteList(&p, &left, &pRsn->PairwiseCiphers) == false)
	{
		return false;
	}
	if (left == 0)
	{
		return true;
	}
	if (SuiteList(&p, &left, &pRsn->AkmSuites) == false)
	{
		return false;
	}
	if (left >= 2)
	{
		pRsn->Capabilities = Le16(p);
		p += 2;
		left -= 2;
	}
	if (left >= 2)
	{
		// PMKID list
		count = Le16(p);
		p += 2;
		left -= 2;
		if (count > left / 16)
		{
			return false;
		}
		p += count * 16;
		left -= count * 16;
	}
	if (left >= 4)
	{
		pRsn->MgmtGroupCipher = Suite(p);
	}

	return true;
}

// PMK = PBKDF2-HMAC-SHA-1(passphrase, SSID, 4096 rounds, 256 bits), or the
// 64 hex digits themselves
static bool Pmk(WifiWpaDev_t * const pDev, const WifiWpaLinkCfg_t *pLink, size_t PasswordLen)
{
	CryptoKey key = PlainKey(CRYPTO_KEY_HMAC, CRYPTO_KEY_USE_SIGN, (const uint8_t *)pLink->pPassword, PasswordLen);
	uint8_t salt[32 + 4];
	uint8_t u[SHA1_SIZE];
	uint8_t t[SHA1_SIZE];
	uint32_t block;
	size_t i;
	int iter;
	char c;
	uint8_t digit;
	bool res = true;

	if (PasswordLen == 2 * WIFI_WPA_PMK_SIZE)
	{
		for (i = 0; i < PasswordLen && res; i++)
		{
			c = pLink->pPassword[i];
			if (c >= '0' && c <= '9')
			{
				digit = (uint8_t)(c - '0');
			}
			else if (c >= 'a' && c <= 'f')
			{
				digit = (uint8_t)(c - 'a' + 10);
			}
			else if (c >= 'A' && c <= 'F')
			{
				digit = (uint8_t)(c - 'A' + 10);
			}
			else
			{
				digit = 0;
				res = false;
			}
			pDev->Pmk[i / 2] = (uint8_t)((pDev->Pmk[i / 2] << 4) | digit);
		}

		return res;
	}

	memcpy(salt, pLink->pSsid, pLink->SsidLen);
	salt[pLink->SsidLen] = 0;
	salt[pLink->SsidLen + 1] = 0;
	salt[pLink->SsidLen + 2] = 0;
	for (block = 1; block <= 2 && res; block++)
	{
		salt[pLink->SsidLen + 3] = (uint8_t)block;
		res = pDev->pMac->Mac(CRYPTO_MAC_HMAC_SHA1, key, salt, pLink->SsidLen + 4, u, sizeof(u)) == CRYPTO_STATUS_OK;
		memcpy(t, u, sizeof(t));
		for (iter = 1; iter < PBKDF2_ROUNDS && res; iter++)
		{
			res = pDev->pMac->Mac(CRYPTO_MAC_HMAC_SHA1, key, u, sizeof(u), u, sizeof(u)) == CRYPTO_STATUS_OK;
			for (i = 0; i < sizeof(t); i++)
			{
				t[i] ^= u[i];
			}
		}
		if (block == 1)
		{
			memcpy(pDev->Pmk, t, SHA1_SIZE);
		}
		else
		{
			memcpy(pDev->Pmk + SHA1_SIZE, t, WIFI_WPA_PMK_SIZE - SHA1_SIZE);
		}
	}
	CryptoSecureWipe(u, sizeof(u));
	CryptoSecureWipe(t, sizeof(t));

	return res;
}

// Tptk = PRF-384(PMK, "Pairwise key expansion", addresses and nonces) with
// HMAC-SHA-1, or KDF-SHA-256-384 of the same data for PSK-SHA256
static bool DerivePtk(WifiWpaDev_t * const pDev)
{
	CryptoKey key = PlainKey(CRYPTO_KEY_HMAC, CRYPTO_KEY_USE_SIGN, pDev->Pmk, sizeof(pDev->Pmk));
	uint8_t msg[2 + sizeof(s_PtkLabel) + PTK_DATA_SIZE + 2];
	uint8_t out[2 * SHA256_SIZE];
	uint8_t *data;
	const uint8_t *low;
	const uint8_t *high;
	size_t label = sizeof(s_PtkLabel) - 1;
	unsigned i;
	bool res = true;

	// SHA-256: counter, label, data, length. SHA-1: label with its
	// terminator, data, counter.
	if (pDev->bSha256)
	{
		memcpy(msg + 2, s_PtkLabel, label);
		data = msg + 2 + label;
	}
	else
	{
		memcpy(msg, s_PtkLabel, label + 1);
		data = msg + label + 1;
	}

	low = memcmp(pDev->StaAddr, pDev->ApAddr, WIFI_WPA_ADDR_SIZE) < 0 ? pDev->StaAddr : pDev->ApAddr;
	high = low == pDev->StaAddr ? pDev->ApAddr : pDev->StaAddr;
	memcpy(data, low, WIFI_WPA_ADDR_SIZE);
	memcpy(data + WIFI_WPA_ADDR_SIZE, high, WIFI_WPA_ADDR_SIZE);
	low = memcmp(pDev->SNonce, pDev->ANonce, WIFI_WPA_NONCE_SIZE) < 0 ? pDev->SNonce : pDev->ANonce;
	high = low == pDev->SNonce ? pDev->ANonce : pDev->SNonce;
	memcpy(data + 2 * WIFI_WPA_ADDR_SIZE, low, WIFI_WPA_NONCE_SIZE);
	memcpy(data + 2 * WIFI_WPA_ADDR_SIZE + WIFI_WPA_NONCE_SIZE, high, WIFI_WPA_NONCE_SIZE);

	if (pDev->bSha256)
	{
		data[PTK_DATA_SIZE] = (uint8_t)(WIFI_WPA_PTK_SIZE * 8);
		data[PTK_DATA_SIZE + 1] = (uint8_t)((WIFI_WPA_PTK_SIZE * 8) >> 8);
		msg[1] = 0;
		for (i = 0; i < 2 && res; i++)
		{
			msg[0] = (uint8_t)(i + 1);
			res = pDev->pMac->Mac(CRYPTO_MAC_HMAC, key, msg, 2 + label + PTK_DATA_SIZE + 2,
								  out + i * SHA256_SIZE, SHA256_SIZE) == CRYPTO_STATUS_OK;
		}
	}
	else
	{
		for (i = 0; i < 3 && res; i++)
		{
			data[PTK_DATA_SIZE] = (uint8_t)i;
			res = pDev->pMac->Mac(CRYPTO_MAC_HMAC_SHA1, key, msg, label + 1 + PTK_DATA_SIZE + 1,
								  out + i * SHA1_SIZE, SHA1_SIZE) == CRYPTO_STATUS_OK;
		}
	}
	if (res)
	{
		memcpy(pDev->Tptk, out, sizeof(pDev->Tptk));
	}
	CryptoSecureWipe(out, sizeof(out));
	CryptoSecureWipe(msg, sizeof(msg));

	return res;
}

// MIC of the frame in pDev->Frame, whose MIC field is zero
static bool Mic(WifiWpaDev_t * const pDev, const uint8_t *pKck, uint8_t *pMic)
{
	CryptoKey key;
	uint8_t digest[SHA1_SIZE];
	bool res;

	if (pDev->bSha256)
	{
		key = PlainKey(CRYPTO_KEY_AES_128, CRYPTO_KEY_USE_SIGN, pKck, WIFI_WPA_KEY_SIZE);
		res = pDev->pMac->Mac(CRYPTO_MAC_CMAC, key, pDev->Frame, pDev->FrameLen, pMic, KEY_MIC_SIZE) == CRYPTO_STATUS_OK;
	}
	else
	{
		key = PlainKey(CRYPTO_KEY_HMAC, CRYPTO_KEY_USE_SIGN, pKck, WIFI_WPA_KEY_SIZE);
		res = pDev->pMac->Mac(CRYPTO_MAC_HMAC_SHA1, key, pDev->Frame, pDev->FrameLen, digest, sizeof(digest)) == CRYPTO_STATUS_OK;
		memcpy(pMic, digest, KEY_MIC_SIZE);
	}

	return res;
}

// Check the MIC of the received frame in pDev->Frame. The MIC field is
// left zero.
static bool MicValid(WifiWpaDev_t * const pDev, const uint8_t *pKck)
{
	uint8_t rx[KEY_MIC_SIZE];
	uint8_t mic[KEY_MIC_SIZE];

	memcpy(rx, pDev->Frame + KEY_MIC_OFFSET, sizeof(rx));
	memset(pDev->Frame + KEY_MIC_OFFSET, 0, KEY_MIC_SIZE);
	if (Mic(pDev, pKck, mic) == false)
	{
		Fail(pDev, WIFI_WPA_REASON_UNSPECIFIED);

		return false;
	}

	return Equal(rx, mic, sizeof(mic));
}

// AES key unwrap, RFC 3394, in place. The plain data starts 8 bytes after
// pData and is 8 bytes shorter than Len.
static bool Unwrap(WifiWpaDev_t * const pDev, const uint8_t *pKek, uint8_t *pData, size_t Len)
{
	static const uint8_t iv[8] = { 0xA6, 0xA6, 0xA6, 0xA6, 0xA6, 0xA6, 0xA6, 0xA6 };
	CryptoKey key = PlainKey(CRYPTO_KEY_AES_128, CRYPTO_KEY_USE_DECRYPT, pKek, WIFI_WPA_KEY_SIZE);
	uint8_t b[16];
	size_t n;
	size_t i;
	size_t t;
	int j;
	bool res = true;

	if (Len < 24 || (Len & 7) != 0)
	{
		return false;
	}
	n = Len / 8 - 1;
	memcpy(b, pData, 8);
	for (j = 5; j >= 0 && res; j--)
	{
		for (i = n; i >= 1 && res; i--)
		{
			t = n * j + i;
			b[7] ^= (uint8_t)t;
			b[6] ^= (uint8_t)(t >> 8);
			memcpy(b + 8, pData + 8 * i, 8);
			res = pDev->pCipher->Cipher(CRYPTO_CIPHER_ECB, 0, key, nullptr, 0, b, sizeof(b), b) == CRYPTO_STATUS_OK;
			memcpy(pData + 8 * i, b + 8, 8);
		}
	}
	if (res == false)
	{
		Fail(pDev, WIFI_WPA_REASON_UNSPECIFIED);
	}
	else
	{
		res = Equal(b, iv, sizeof(iv));
	}
	CryptoSecureWipe(b, sizeof(b));

	return res;
}

// Find an element of the key data. For a KDE, Kde is its data type and the
// result points to its data, after the OUI and type. For the RSN element
// the result points to its ID byte.
static const uint8_t *Find(const uint8_t *pData, size_t Len, uint8_t Id, uint8_t Kde, size_t *pLen)
{
	size_t pos = 0;
	size_t len;

	while (pos + 2 <= Len)
	{
		len = pData[pos + 1];
		if ((pData[pos] == ELEMENT_VENDOR && len == 0) || len > Len - pos - 2)
		{
			// Padding or a cut element ends the list
			break;
		}
		if (pData[pos] == Id)
		{
			if (Id != ELEMENT_VENDOR)
			{
				*pLen = len + 2;

				return pData + pos;
			}
			if (len >= 4 && memcmp(pData + pos + 2, s_RsnOui, sizeof(s_RsnOui)) == 0 && pData[pos + 5] == Kde)
			{
				*pLen = len - 4;

				return pData + pos + 6;
			}
		}
		pos += len + 2;
	}

	return nullptr;
}

// Build an EAPOL-Key frame in pDev->Frame, answering the frame it holds,
// and give it to the Tx handler
static bool Send(WifiWpaDev_t * const pDev, uint16_t Info, const uint8_t *pKck, const uint8_t *pNonce,
				 const uint8_t *pData, size_t DataLen)
{
	uint8_t replay[KEY_REPLAY_SIZE];
	uint8_t mic[KEY_MIC_SIZE];
	uint8_t *p = pDev->Frame;

	memcpy(replay, p + KEY_REPLAY_OFFSET, sizeof(replay));
	pDev->FrameLen = (uint16_t)(KEY_DATA_OFFSET + DataLen);
	memset(p, 0, pDev->FrameLen);
	p[0] = EAPOL_VERSION;
	p[1] = EAPOL_TYPE_KEY;
	PutBe16(p + 2, (uint16_t)(pDev->FrameLen - EAPOL_HDR_SIZE));
	p[KEY_DESC_OFFSET] = KEY_DESC_RSN;
	PutBe16(p + KEY_INFO_OFFSET, Info);
	memcpy(p + KEY_REPLAY_OFFSET, replay, sizeof(replay));
	if (pNonce != nullptr)
	{
		memcpy(p + KEY_NONCE_OFFSET, pNonce, WIFI_WPA_NONCE_SIZE);
	}
	PutBe16(p + KEY_DATALEN_OFFSET, (uint16_t)DataLen);
	if (DataLen > 0)
	{
		memcpy(p + KEY_DATA_OFFSET, pData, DataLen);
	}
	if (Mic(pDev, pKck, mic) == false)
	{
		Fail(pDev, WIFI_WPA_REASON_UNSPECIFIED);

		return false;
	}
	memcpy(p + KEY_MIC_OFFSET, mic, sizeof(mic));

	return pDev->TxHandler(pDev, p, pDev->FrameLen);
}

// Message 1 of the 4-way handshake: ANonce. Answer with SNonce and the
// station RSN element, authenticated with the new key set.
static void Pairwise1(WifiWpaDev_t * const pDev, uint16_t Info)
{
	uint16_t reply = (Info & KEY_INFO_VERSION_MASK) | KEY_INFO_PAIRWISE | KEY_INFO_MIC;

	if (pDev->bSNonce == false)
	{
		if (pDev->pRng->Random(pDev->SNonce, sizeof(pDev->SNonce)) != CRYPTO_STATUS_OK)
		{
			Fail(pDev, WIFI_WPA_REASON_UNSPECIFIED);

			return;
		}
		pDev->bSNonce = true;
	}
	if (pDev->bTptk == false || memcmp(pDev->ANonce, pDev->Frame + KEY_NONCE_OFFSET, sizeof(pDev->ANonce)) != 0)
	{
		// A repeated message 1 keeps the key set it already produced
		memcpy(pDev->ANonce, pDev->Frame + KEY_NONCE_OFFSET, sizeof(pDev->ANonce));
		pDev->bConfirm = false;
		pDev->bTptk = DerivePtk(pDev);
		if (pDev->bTptk == false)
		{
			Fail(pDev, WIFI_WPA_REASON_UNSPECIFIED);

			return;
		}
	}
	if (pDev->bPtk)
	{
		// Renewal of the pairwise keys of a protected link
		reply |= KEY_INFO_SECURE;
	}
	Send(pDev, reply, pDev->Tptk + PTK_KCK_OFFSET, pDev->SNonce, pDev->Rsn, pDev->RsnLen);
}

// Group keys of the decrypted key data. The group key is required, the
// management group key only when management frames are protected.
static bool GroupKeys(WifiWpaDev_t * const pDev, const uint8_t *pData, size_t Len, bool bIgtkRequired)
{
	const uint8_t *kde;
	size_t len;
	unsigned id;

	kde = Find(pData, Len, ELEMENT_VENDOR, KDE_GTK, &len);
	if (kde == nullptr || len != 2 + WIFI_WPA_KEY_SIZE)
	{
		return false;
	}
	pDev->GtkId = kde[0] & 3;
	memcpy(pDev->Gtk, kde + 2, sizeof(pDev->Gtk));
	memcpy(pDev->GtkSeq, pDev->Frame + KEY_RSC_OFFSET, sizeof(pDev->GtkSeq));

	pDev->IgtkId = 0;
	if (pDev->bPmf)
	{
		kde = Find(pData, Len, ELEMENT_VENDOR, KDE_IGTK, &len);
		if (kde != nullptr)
		{
			id = Le16(kde);
			if (len != 2 + WIFI_WPA_SEQ_SIZE + WIFI_WPA_KEY_SIZE || id < 4 || id > 5)
			{
				return false;
			}
			pDev->IgtkId = (uint8_t)id;
			memcpy(pDev->IgtkSeq, kde + 2, sizeof(pDev->IgtkSeq));
			memcpy(pDev->Igtk, kde + 2 + WIFI_WPA_SEQ_SIZE, sizeof(pDev->Igtk));
		}
		else if (bIgtkRequired)
		{
			return false;
		}
	}

	return true;
}

static bool InstallGroupKeys(WifiWpaDev_t * const pDev)
{
	bool res = pDev->KeyHandler(pDev, WIFI_WPA_KEY_GROUP, pDev->GtkId, pDev->Gtk, pDev->GtkSeq);

	if (res && pDev->IgtkId != 0)
	{
		res = pDev->KeyHandler(pDev, WIFI_WPA_KEY_IGTK, pDev->IgtkId, pDev->Igtk, pDev->IgtkSeq);
	}
	CryptoSecureWipe(pDev->Gtk, sizeof(pDev->Gtk));
	CryptoSecureWipe(pDev->Igtk, sizeof(pDev->Igtk));

	return res;
}

// Message 3 of the 4-way handshake: the access point proves it holds the
// PMK and delivers the group keys. Answer with message 4. The keys are
// installed when that answer has been acknowledged, see WifiWpaTxDone.
static void Pairwise3(WifiWpaDev_t * const pDev, uint16_t Info, size_t DataLen)
{
	uint8_t *data = pDev->Frame + KEY_DATA_OFFSET;
	const uint8_t *rsn;
	size_t len;

	if (pDev->bTptk == false || (Info & KEY_INFO_ENCRYPTED) == 0 ||
		Be16(pDev->Frame + KEY_LEN_OFFSET) != WIFI_WPA_KEY_SIZE ||
		memcmp(pDev->Frame + KEY_NONCE_OFFSET, pDev->ANonce, sizeof(pDev->ANonce)) != 0 ||
		MicValid(pDev, pDev->Tptk + PTK_KCK_OFFSET) == false)
	{
		return;
	}
	memcpy(pDev->Replay, pDev->Frame + KEY_REPLAY_OFFSET, sizeof(pDev->Replay));
	pDev->bReplay = true;

	if (Unwrap(pDev, pDev->Tptk + PTK_KEK_OFFSET, data, DataLen) == false)
	{
		return;
	}
	data += 8;
	DataLen -= 8;

	// The element sent under protection must be the one the association
	// was based on
	rsn = Find(data, DataLen, ELEMENT_RSN, 0, &len);
	if (rsn == nullptr || len != pDev->ApRsnLen || memcmp(rsn, pDev->ApRsn, len) != 0)
	{
		Fail(pDev, WIFI_WPA_REASON_IE_DIFFERS);

		return;
	}
	if (GroupKeys(pDev, data, DataLen, true) == false)
	{
		Fail(pDev, WIFI_WPA_REASON_UNSPECIFIED);

		return;
	}

	pDev->bConfirm = Send(pDev, (Info & (KEY_INFO_VERSION_MASK | KEY_INFO_SECURE)) | KEY_INFO_PAIRWISE | KEY_INFO_MIC,
						  pDev->Tptk + PTK_KCK_OFFSET, nullptr, nullptr, 0);
}

// Message 1 of the group key handshake: new group keys for a protected link
static void Group1(WifiWpaDev_t * const pDev, uint16_t Info, size_t DataLen)
{
	uint8_t *data = pDev->Frame + KEY_DATA_OFFSET;

	if (pDev->State != WIFI_WPA_STATE_READY || (Info & KEY_INFO_ENCRYPTED) == 0 ||
		MicValid(pDev, pDev->Ptk + PTK_KCK_OFFSET) == false)
	{
		return;
	}
	memcpy(pDev->Replay, pDev->Frame + KEY_REPLAY_OFFSET, sizeof(pDev->Replay));

	if (Unwrap(pDev, pDev->Ptk + PTK_KEK_OFFSET, data, DataLen) == false)
	{
		return;
	}
	if (GroupKeys(pDev, data + 8, DataLen - 8, false) == false || InstallGroupKeys(pDev) == false)
	{
		Fail(pDev, WIFI_WPA_REASON_UNSPECIFIED);

		return;
	}

	Send(pDev, (Info & KEY_INFO_VERSION_MASK) | KEY_INFO_MIC | KEY_INFO_SECURE, pDev->Ptk + PTK_KCK_OFFSET,
		 nullptr, nullptr, 0);
}

bool WifiWpaInit(WifiWpaDev_t * const pDev, const WifiWpaCfg_t *pCfg)
{
	if (pDev == nullptr || pCfg == nullptr || pCfg->pMac == nullptr || pCfg->pCipher == nullptr ||
		pCfg->pRng == nullptr || pCfg->TxHandler == nullptr || pCfg->KeyHandler == nullptr ||
		pCfg->pMac->IsAsync() || pCfg->pCipher->IsAsync() || pCfg->pRng->IsAsync())
	{
		return false;
	}

	CryptoSecureWipe(pDev, sizeof(WifiWpaDev_t));
	pDev->pMac = pCfg->pMac;
	pDev->pCipher = pCfg->pCipher;
	pDev->pRng = pCfg->pRng;
	pDev->TxHandler = pCfg->TxHandler;
	pDev->KeyHandler = pCfg->KeyHandler;

	return true;
}

void WifiWpaStop(WifiWpaDev_t * const pDev)
{
	WifiWpaCfg_t cfg;

	if (pDev == nullptr)
	{
		return;
	}

	cfg.pMac = pDev->pMac;
	cfg.pCipher = pDev->pCipher;
	cfg.pRng = pDev->pRng;
	cfg.TxHandler = pDev->TxHandler;
	cfg.KeyHandler = pDev->KeyHandler;
	CryptoSecureWipe(pDev, sizeof(WifiWpaDev_t));
	pDev->pMac = cfg.pMac;
	pDev->pCipher = cfg.pCipher;
	pDev->pRng = cfg.pRng;
	pDev->TxHandler = cfg.TxHandler;
	pDev->KeyHandler = cfg.KeyHandler;
}

bool WifiWpaStart(WifiWpaDev_t * const pDev, const WifiWpaLinkCfg_t *pLink)
{
	WifiRsn_t rsn;
	uint8_t *p;
	size_t len;
	uint16_t cap;

	if (pDev == nullptr || pDev->pMac == nullptr || pLink == nullptr || pLink->pSsid == nullptr ||
		pLink->SsidLen == 0 || pLink->SsidLen > 32 || pLink->pPassword == nullptr ||
		(pLink->bPmfRequired && pLink->bPmf == false) ||
		WifiRsnParse(pLink->pApRsn, pLink->ApRsnLen, &rsn) == false)
	{
		return false;
	}
	len = strnlen(pLink->pPassword, 2 * WIFI_WPA_PMK_SIZE + 1);
	if (len < 8 || len > 2 * WIFI_WPA_PMK_SIZE || rsn.GroupCipher != WIFI_RSN_CIPHER_CCMP ||
		(rsn.PairwiseCiphers & (1UL << WIFI_RSN_CIPHER_CCMP)) == 0 ||
		(rsn.AkmSuites & (1UL << (pLink->bSha256 ? WIFI_RSN_AKM_PSK_SHA256 : WIFI_RSN_AKM_PSK))) == 0 ||
		(pLink->bPmf && ((rsn.Capabilities & WIFI_RSN_CAP_MFPC) == 0 ||
						 rsn.MgmtGroupCipher != WIFI_RSN_CIPHER_BIP_CMAC)))
	{
		return false;
	}

	WifiWpaStop(pDev);
	if (Pmk(pDev, pLink, len) == false)
	{
		WifiWpaStop(pDev);

		return false;
	}
	memcpy(pDev->StaAddr, pLink->StaAddr, sizeof(pDev->StaAddr));
	memcpy(pDev->ApAddr, pLink->ApAddr, sizeof(pDev->ApAddr));
	memcpy(pDev->ApRsn, pLink->pApRsn, pLink->ApRsnLen);
	pDev->ApRsnLen = (uint16_t)pLink->ApRsnLen;
	pDev->bSha256 = pLink->bSha256;
	pDev->bPmf = pLink->bPmf;

	// Station RSN element: CCMP-128 group and pairwise ciphers, one key
	// management suite, and BIP-CMAC-128 when management frames are protected
	p = pDev->Rsn;
	*p++ = ELEMENT_RSN;
	*p++ = 0;
	*p++ = 1;
	*p++ = 0;
	memcpy(p, s_RsnOui, sizeof(s_RsnOui));
	p[3] = WIFI_RSN_CIPHER_CCMP;
	p += 4;
	*p++ = 1;
	*p++ = 0;
	memcpy(p, s_RsnOui, sizeof(s_RsnOui));
	p[3] = WIFI_RSN_CIPHER_CCMP;
	p += 4;
	*p++ = 1;
	*p++ = 0;
	memcpy(p, s_RsnOui, sizeof(s_RsnOui));
	p[3] = pLink->bSha256 ? WIFI_RSN_AKM_PSK_SHA256 : WIFI_RSN_AKM_PSK;
	p += 4;
	cap = 0;
	if (pLink->bPmf)
	{
		cap = pLink->bPmfRequired ? WIFI_RSN_CAP_MFPC | WIFI_RSN_CAP_MFPR : WIFI_RSN_CAP_MFPC;
	}
	*p++ = (uint8_t)cap;
	*p++ = (uint8_t)(cap >> 8);
	if (pLink->bPmf)
	{
		// No PMKID, then the group management cipher
		*p++ = 0;
		*p++ = 0;
		memcpy(p, s_RsnOui, sizeof(s_RsnOui));
		p[3] = WIFI_RSN_CIPHER_BIP_CMAC;
		p += 4;
	}
	pDev->RsnLen = (uint8_t)(p - pDev->Rsn);
	pDev->Rsn[1] = (uint8_t)(pDev->RsnLen - 2);
	pDev->State = WIFI_WPA_STATE_HANDSHAKE;

	return true;
}

void WifiWpaRx(WifiWpaDev_t * const pDev, const uint8_t *pData, size_t Len)
{
	size_t body;
	size_t dataLen;
	uint16_t info;

	if (pDev == nullptr || pData == nullptr || Len < KEY_DATA_OFFSET ||
		(pDev->State != WIFI_WPA_STATE_HANDSHAKE && pDev->State != WIFI_WPA_STATE_READY) ||
		pData[1] != EAPOL_TYPE_KEY || pData[KEY_DESC_OFFSET] != KEY_DESC_RSN)
	{
		return;
	}
	body = Be16(pData + 2);
	dataLen = Be16(pData + KEY_DATALEN_OFFSET);
	info = Be16(pData + KEY_INFO_OFFSET);
	if (body + EAPOL_HDR_SIZE > Len || body + EAPOL_HDR_SIZE > WIFI_WPA_FRAME_SIZE ||
		dataLen != body + EAPOL_HDR_SIZE - KEY_DATA_OFFSET ||
		(info & KEY_INFO_VERSION_MASK) != (pDev->bSha256 ? KEY_INFO_VERSION_CMAC : KEY_INFO_VERSION_SHA1) ||
		(info & (KEY_INFO_REQUEST | KEY_INFO_ERROR | KEY_INFO_SMK)) != 0 || (info & KEY_INFO_ACK) == 0 ||
		(pDev->bReplay && memcmp(pData + KEY_REPLAY_OFFSET, pDev->Replay, sizeof(pDev->Replay)) <= 0))
	{
		return;
	}

	pDev->FrameLen = (uint16_t)(body + EAPOL_HDR_SIZE);
	memcpy(pDev->Frame, pData, pDev->FrameLen);
	if ((info & KEY_INFO_PAIRWISE) == 0)
	{
		if (info & KEY_INFO_MIC)
		{
			Group1(pDev, info, dataLen);
		}
	}
	else if (info & KEY_INFO_MIC)
	{
		Pairwise3(pDev, info, dataLen);
	}
	else
	{
		Pairwise1(pDev, info);
	}
}

void WifiWpaTxDone(WifiWpaDev_t * const pDev, const uint8_t *pData, size_t Len, bool bAcked)
{
	static const uint8_t seq[WIFI_WPA_SEQ_SIZE] = { 0, };

	// Only message 4 of the handshake in progress matters: pairwise, no
	// key data, replay counter of message 3
	if (pDev == nullptr || pData == nullptr || pDev->bConfirm == false || Len < KEY_DATA_OFFSET ||
		(Be16(pData + KEY_INFO_OFFSET) & KEY_INFO_PAIRWISE) == 0 || Be16(pData + KEY_DATALEN_OFFSET) != 0 ||
		memcmp(pData + KEY_REPLAY_OFFSET, pDev->Replay, sizeof(pDev->Replay)) != 0 || bAcked == false)
	{
		return;
	}

	pDev->bConfirm = false;
	pDev->bTptk = false;
	pDev->bSNonce = false;
	memcpy(pDev->Ptk, pDev->Tptk, sizeof(pDev->Ptk));
	CryptoSecureWipe(pDev->Tptk, sizeof(pDev->Tptk));
	pDev->bPtk = true;
	if (pDev->KeyHandler(pDev, WIFI_WPA_KEY_PAIRWISE, 0, pDev->Ptk + PTK_TK_OFFSET, seq) && InstallGroupKeys(pDev))
	{
		pDev->State = WIFI_WPA_STATE_READY;
	}
	else
	{
		Fail(pDev, WIFI_WPA_REASON_UNSPECIFIED);
	}
}
