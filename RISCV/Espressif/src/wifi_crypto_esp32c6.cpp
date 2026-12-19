/**-------------------------------------------------------------------------
@file	wifi_crypto_esp32c6.cpp

@brief	ESP32-C6 Wi-Fi crypto callback adapter.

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
#include "crypto/crypto.h"
#include "wifi_crypto_esp32c6.h"

// CCMP AAD/nonce formatting follows Jouni Malinen's ccmp.c (2010-2012)
// in the pinned ESP-IDF v5.5.1 source. See LICENSE-wifi-wpa.txt.
typedef struct {
	alignas(CRYPTO_HASHCTX_ALIGN_MAX) uint8_t Context[CRYPTO_HASHCTX_MAX];
	uint8_t Pad[64];
	uint8_t Digest[32];
} WifiHmac_t;

static Crypto s_Crypto;
static void *(*s_Alloc)(size_t);
static void (*s_Free)(void *);
static bool (*s_Isr)(void);
static bool s_Ready;

static void Wipe(void *pData, size_t Len)
{
	volatile uint8_t *p = (volatile uint8_t *)pData;

	if (p)
	{
		while (Len--)
		{
			*p++ = 0;
		}
	}
}

static bool Ready(void)
{
	return s_Ready && !s_Isr();
}

static CryptoKey AesKey(const uint8_t *pKey, uint32_t Usage)
{
	CryptoKey key = {};

	key.Type = CRYPTO_KEY_AES_128;
	key.Loc = CRYPTO_KEY_LOC_PLAIN;
	key.Usage = Usage;
	key.Plain.pData = pKey;
	key.Plain.Len = 16;
	return key;
}

static bool HmacStart(WifiHmac_t *pState, CRYPTO_HASH_ALG Alg,
					  const uint8_t *pKey, size_t Len)
{
	size_t i;

	memset(pState, 0, sizeof(*pState));
	if (Len > sizeof(pState->Pad))
	{
		if (s_Crypto.Hash(Alg, pKey, Len, pState->Pad) != CRYPTO_STATUS_OK)
		{
			return false;
		}
	}
	else if (Len)
	{
		memcpy(pState->Pad, pKey, Len);
	}
	for (i = 0; i < sizeof(pState->Pad); i++)
	{
		pState->Pad[i] ^= 0x36;
	}
	return s_Crypto.HashInit(Alg, pState->Context) == CRYPTO_STATUS_OK &&
		s_Crypto.HashUpdate(pState->Context, pState->Pad, sizeof(pState->Pad)) == CRYPTO_STATUS_OK;
}

static bool HmacFinish(WifiHmac_t *pState, CRYPTO_HASH_ALG Alg, uint8_t *pOut)
{
	size_t i;
	size_t len = Alg == CRYPTO_HASH_SHA1 ? 20 : 32;

	for (i = 0; i < sizeof(pState->Pad); i++)
	{
		pState->Pad[i] ^= 0x36 ^ 0x5c;
	}
	return s_Crypto.HashFinal(pState->Context, pState->Digest) == CRYPTO_STATUS_OK &&
		s_Crypto.HashInit(Alg, pState->Context) == CRYPTO_STATUS_OK &&
		s_Crypto.HashUpdate(pState->Context, pState->Pad, sizeof(pState->Pad)) == CRYPTO_STATUS_OK &&
		s_Crypto.HashUpdate(pState->Context, pState->Digest, len) == CRYPTO_STATUS_OK &&
		s_Crypto.HashFinal(pState->Context, pOut) == CRYPTO_STATUS_OK;
}

static int HmacSha256(const uint8_t *pKey, int KeyLen, int Count,
					 const uint8_t *pData[], const int *pLen, uint8_t *pOut)
{
	WifiHmac_t state;
	int i;
	bool ok = Ready() && pOut && KeyLen >= 0 && (pKey || !KeyLen) &&
		Count >= 0 && (!Count || (pData && pLen));

	for (i = 0; ok && i < Count; i++)
	{
		ok = pLen[i] >= 0 && (pData[i] || !pLen[i]);
	}
	if (ok)
	{
		ok = HmacStart(&state, CRYPTO_HASH_SHA256, pKey, (size_t)KeyLen);
	}
	for (i = 0; ok && i < Count; i++)
	{
		ok = s_Crypto.HashUpdate(state.Context, pData[i], (size_t)pLen[i]) == CRYPTO_STATUS_OK;
	}
	if (ok)
	{
		ok = HmacFinish(&state, CRYPTO_HASH_SHA256, pOut);
	}
	Wipe(&state, sizeof(state));
	if (!ok)
	{
		Wipe(pOut, 32);
	}
	return ok ? 0 : -1;
}

static int Sha256(size_t Count, const uint8_t *pData[], const size_t *pLen, uint8_t *pOut)
{
	alignas(CRYPTO_HASHCTX_ALIGN_MAX) uint8_t context[CRYPTO_HASHCTX_MAX];
	size_t i;
	bool ok = Ready() && pOut && (!Count || (pData && pLen));

	for (i = 0; ok && i < Count; i++)
	{
		ok = pData[i] || !pLen[i];
	}
	if (ok)
	{
		ok = s_Crypto.HashInit(CRYPTO_HASH_SHA256, context) == CRYPTO_STATUS_OK;
	}
	for (i = 0; ok && i < Count; i++)
	{
		ok = s_Crypto.HashUpdate(context, pData[i], pLen[i]) == CRYPTO_STATUS_OK;
	}
	if (ok)
	{
		ok = s_Crypto.HashFinal(context, pOut) == CRYPTO_STATUS_OK;
	}
	Wipe(context, sizeof(context));
	if (!ok)
	{
		Wipe(pOut, 32);
	}
	return ok ? 0 : -1;
}

static int Pbkdf2Sha1(const char *pPassword, const char *pSsid, unsigned SsidLen,
					 int Iterations, uint8_t *pOut, unsigned OutLen)
{
	WifiHmac_t state;
	CryptoKey key = {};
	uint8_t u[20];
	uint8_t block[20];
	uint8_t counter[4];
	uint32_t index = 1;
	unsigned done = 0;
	unsigned count;
	unsigned j;
	int i;
	bool ok = Ready() && pPassword && (pSsid || !SsidLen) &&
		(pOut || !OutLen) && Iterations > 0;

	if (ok)
	{
		key.Type = CRYPTO_KEY_HMAC;
		key.Loc = CRYPTO_KEY_LOC_PLAIN;
		key.Usage = CRYPTO_KEY_USE_SIGN;
		key.Plain.pData = (const uint8_t *)pPassword;
		key.Plain.Len = strlen(pPassword);
	}
	while (ok && done < OutLen)
	{
		counter[0] = (uint8_t)(index >> 24);
		counter[1] = (uint8_t)(index >> 16);
		counter[2] = (uint8_t)(index >> 8);
		counter[3] = (uint8_t)index;
		ok = HmacStart(&state, CRYPTO_HASH_SHA1, key.Plain.pData, key.Plain.Len) &&
			s_Crypto.HashUpdate(state.Context, (const uint8_t *)pSsid, SsidLen) == CRYPTO_STATUS_OK &&
			s_Crypto.HashUpdate(state.Context, counter, sizeof(counter)) == CRYPTO_STATUS_OK &&
			HmacFinish(&state, CRYPTO_HASH_SHA1, u);
		if (ok)
		{
			memcpy(block, u, sizeof(block));
		}
		for (i = 1; ok && i < Iterations; i++)
		{
			ok = s_Crypto.Mac(CRYPTO_MAC_HMAC_SHA1, key, u, sizeof(u), u, sizeof(u)) == CRYPTO_STATUS_OK;
			for (j = 0; ok && j < sizeof(block); j++)
			{
				block[j] ^= u[j];
			}
		}
		if (ok)
		{
			count = OutLen - done;
			if (count > sizeof(block))
			{
				count = sizeof(block);
			}
			memcpy(pOut + done, block, count);
			done += count;
			index++;
		}
	}
	Wipe(&state, sizeof(state));
	Wipe(&key, sizeof(key));
	Wipe(u, sizeof(u));
	Wipe(block, sizeof(block));
	Wipe(counter, sizeof(counter));
	if (!ok)
	{
		Wipe(pOut, OutLen);
	}
	return ok ? 0 : -1;
}

static int AesCbc(const uint8_t *pKey, const uint8_t *pIv, uint8_t *pData, int Len, int Encrypt)
{
	CryptoKey key = AesKey(pKey, Encrypt ? CRYPTO_KEY_USE_ENCRYPT : CRYPTO_KEY_USE_DECRYPT);
	bool ok = Ready() && pKey && pIv && Len >= 0 && !(Len & 15) && (pData || !Len);

	if (ok && Len)
	{
		ok = s_Crypto.Cipher(CRYPTO_CIPHER_CBC, Encrypt, key, pIv, 16, pData, (size_t)Len, pData) == CRYPTO_STATUS_OK;
	}
	if (!ok && Len > 0)
	{
		Wipe(pData, (size_t)Len);
	}
	return ok ? 0 : -1;
}

static int AesEncrypt(const uint8_t *pKey, const uint8_t *pIv, uint8_t *pData, int Len)
{
	return AesCbc(pKey, pIv, pData, Len, 1);
}

static int AesDecrypt(const uint8_t *pKey, const uint8_t *pIv, uint8_t *pData, int Len)
{
	return AesCbc(pKey, pIv, pData, Len, 0);
}

static int Omac(const uint8_t *pKey, const uint8_t *pData, size_t Len, uint8_t *pOut)
{
	CryptoKey key = AesKey(pKey, CRYPTO_KEY_USE_SIGN);
	bool ok = Ready() && pKey && pOut && (pData || !Len);

	if (ok)
	{
		ok = s_Crypto.Mac(CRYPTO_MAC_CMAC, key, pData, Len, pOut, 16) == CRYPTO_STATUS_OK;
	}
	if (!ok)
	{
		Wipe(pOut, 16);
	}
	return ok ? 0 : -1;
}

static int Gmac(const uint8_t *pKey, size_t KeyLen, const uint8_t *pIv, size_t IvLen,
				const uint8_t *pAad, size_t AadLen, uint8_t *pOut)
{
	CryptoKey key = AesKey(pKey, CRYPTO_KEY_USE_ENCRYPT);
	bool ok = Ready() && pKey && KeyLen == 16 && pIv && IvLen == 12 &&
		pOut && (pAad || !AadLen);

	if (ok)
	{
		ok = s_Crypto.Seal(CRYPTO_AEAD_AES_GCM, key, pIv, IvLen, pAad, AadLen,
				nullptr, 0, nullptr, pOut, 16) == CRYPTO_STATUS_OK;
	}
	if (!ok)
	{
		Wipe(pOut, 16);
	}
	return ok ? 0 : -1;
}

static size_t HeaderSize(const uint8_t *pHeader)
{
	bool data = (pHeader[0] & 0x0c) == 0x08;
	bool qos = data && (pHeader[0] & 0x80);
	bool addr4 = (pHeader[1] & 3) == 3;
	size_t len = 24;

	if ((pHeader[0] & 3) || (!data && (pHeader[0] & 0x0c)))
	{
		return 0;
	}
	if (addr4)
	{
		len += 6;
	}
	if (qos)
	{
		len += 2;
	}
	if ((qos || !data) && (pHeader[1] & 0x80))
	{
		len += 4;
	}
	return len;
}

static size_t AadNonce(const uint8_t *pHeader, const uint8_t *pCcmp, uint8_t *pAad, uint8_t *pNonce)
{
	bool data = (pHeader[0] & 0x0c) == 0x08;
	bool qos = data && (pHeader[0] & 0x80);
	bool addr4 = (pHeader[1] & 3) == 3;
	size_t len = 22;
	size_t offset = 24;

	pAad[0] = data ? pHeader[0] & ~0x70 : pHeader[0];
	pAad[1] = (pHeader[1] & ~0x38) | 0x40;
	pNonce[0] = data ? 0 : 0x10;
	memcpy(pAad + 2, pHeader + 4, 18);
	pAad[20] = pHeader[22] & 0x0f;
	pAad[21] = 0;
	if (addr4)
	{
		memcpy(pAad + len, pHeader + offset, 6);
		len += 6;
		offset += 6;
	}
	if (qos)
	{
		pAad[1] &= ~0x80;
		pAad[len++] = pHeader[offset] & 0x0f;
		pAad[len++] = 0;
		pNonce[0] = pHeader[offset] & 0x0f;
	}
	memcpy(pNonce + 1, pHeader + 10, 6);
	pNonce[7] = pCcmp[7];
	pNonce[8] = pCcmp[6];
	pNonce[9] = pCcmp[5];
	pNonce[10] = pCcmp[4];
	pNonce[11] = pCcmp[1];
	pNonce[12] = pCcmp[0];
	return len;
}

static uint8_t *CcmpEncrypt(const uint8_t *pKey, uint8_t *pFrame, size_t Len,
						   size_t HdrLen, uint8_t *pPn, int KeyId, size_t *pOutLen)
{
	CryptoKey key = AesKey(pKey, CRYPTO_KEY_USE_ENCRYPT);
	uint8_t aad[30];
	uint8_t nonce[13];
	uint8_t *out;
	uint8_t *ccmp;
	size_t aadLen;
	size_t plainLen;

	if (pOutLen)
	{
		*pOutLen = 0;
	}
	if (!Ready() || !pKey || !pFrame || !pPn || !pOutLen || HdrLen < 24 ||
		Len < HdrLen || HdrLen != HeaderSize(pFrame) || Len - HdrLen > 65535 ||
		KeyId < 0 || KeyId > 3)
	{
		return nullptr;
	}
	plainLen = Len - HdrLen;
	out = (uint8_t *)s_Alloc(Len + 16);
	if (!out)
	{
		return nullptr;
	}
	memcpy(out, pFrame, HdrLen);
	out[1] |= 0x40;
	ccmp = out + HdrLen;
	ccmp[0] = pPn[5];
	ccmp[1] = pPn[4];
	ccmp[2] = 0;
	ccmp[3] = 0x20 | (uint8_t)(KeyId << 6);
	ccmp[4] = pPn[3];
	ccmp[5] = pPn[2];
	ccmp[6] = pPn[1];
	ccmp[7] = pPn[0];
	aadLen = AadNonce(out, ccmp, aad, nonce);
	// Espressif's pinned input reserves eight bytes after the MAC header.
	// Len counts header + plaintext, excluding that reserved gap.
	if (s_Crypto.Seal(CRYPTO_AEAD_AES_CCM, key, nonce, sizeof(nonce), aad, aadLen,
			pFrame + HdrLen + 8, plainLen, ccmp + 8, ccmp + 8 + plainLen, 8) != CRYPTO_STATUS_OK)
	{
		Wipe(out, Len + 16);
		s_Free(out);
		return nullptr;
	}
	*pOutLen = Len + 16;
	return out;
}

static uint8_t *CcmpDecrypt(const uint8_t *pKey, const uint8_t *pHeader,
						   const uint8_t *pData, size_t Len, size_t *pOutLen, bool Espnow)
{
	CryptoKey key = AesKey(pKey, CRYPTO_KEY_USE_DECRYPT);
	uint8_t aad[30];
	uint8_t nonce[13];
	uint8_t *out;
	size_t aadLen;
	size_t plainLen;
	size_t allocLen;

	if (pOutLen)
	{
		*pOutLen = 0;
	}
	if (!Ready() || !pKey || !pHeader || !pData || !pOutLen || Espnow ||
		Len < 16 || Len - 16 > 65535 || !HeaderSize(pHeader) ||
		pData[2] || (pData[3] & 0x3f) != 0x20)
	{
		return nullptr;
	}
	plainLen = Len - 16;
	allocLen = plainLen ? plainLen : 1;
	out = (uint8_t *)s_Alloc(allocLen);
	if (!out)
	{
		return nullptr;
	}
	aadLen = AadNonce(pHeader, pData, aad, nonce);
	if (s_Crypto.Open(CRYPTO_AEAD_AES_CCM, key, nonce, sizeof(nonce), aad, aadLen,
			pData + 8, plainLen, out, pData + 8 + plainLen, 8) != CRYPTO_STATUS_OK)
	{
		Wipe(out, allocLen);
		s_Free(out);
		return nullptr;
	}
	*pOutLen = plainLen;
	return out;
}

bool Esp32WifiCryptoInit(Esp32WifiCrypto_t *pFuncs, const Esp32WifiOsi_t *pOsi)
{
	if (s_Ready || !pFuncs || !pOsi || !pOsi->_malloc || !pOsi->_free ||
		!pOsi->_is_from_isr || pOsi->_is_from_isr())
	{
		return false;
	}
	if (!s_Crypto.Init())
	{
		return false;
	}
	if (s_Crypto.IsAsync() || s_Crypto.HashCtxSize() > CRYPTO_HASHCTX_MAX ||
		s_Crypto.HashCtxAlign() > CRYPTO_HASHCTX_ALIGN_MAX)
	{
		s_Crypto.Disable();
		return false;
	}
	s_Alloc = pOsi->_malloc;
	s_Free = pOsi->_free;
	s_Isr = pOsi->_is_from_isr;
	*pFuncs = { sizeof(*pFuncs), 1, HmacSha256, Pbkdf2Sha1, AesEncrypt, AesDecrypt,
		Omac, CcmpDecrypt, CcmpEncrypt, Gmac, Sha256 };
	s_Ready = true;
	return true;
}

void Esp32WifiCryptoShutdown(void)
{
	if (!Ready())
	{
		return;
	}
	s_Ready = false;
	s_Crypto.Disable();
	s_Alloc = nullptr;
	s_Free = nullptr;
	s_Isr = nullptr;
}
