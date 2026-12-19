/**-------------------------------------------------------------------------
@file	wifi_wpa_crypto_esp32c6.cpp

@brief	ESP32-C6 WPA bindings to the IOsonata Crypto object.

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
#include <limits.h>
#include "crypto/crypto.h"
#include "wifi_wpa_esp32c6.h"
#include "wpa/wpa_port.h"

// C declarations match the pinned supplicant crypto headers. This translation
// unit includes IOsonata's crypto/crypto.h, not the vendor header of that name.
static Crypto s_Crypto;
static const Esp32WifiCrypto_t *s_pCallbacks;

static void Wipe(void *pMem, size_t Size)
{
	volatile uint8_t *p = (volatile uint8_t *)pMem;

	if (p)
	{
		while (Size--)
		{
			*p++ = 0;
		}
	}
}

static int Hash(CRYPTO_HASH_ALG Alg, size_t Count, const uint8_t *pData[],
				const size_t *pLen, uint8_t *pOut)
{
	alignas(CRYPTO_HASHCTX_ALIGN_MAX) uint8_t context[CRYPTO_HASHCTX_MAX];
	size_t i;
	bool ok = s_pCallbacks && pOut && (!Count || (pData && pLen));

	for (i = 0; ok && i < Count; i++)
	{
		ok = pData[i] || !pLen[i];
	}
	if (ok)
	{
		ok = s_Crypto.HashInit(Alg, context) == CRYPTO_STATUS_OK;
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
		Wipe(pOut, Alg == CRYPTO_HASH_SHA1 ? 20 : 32);
		Esp32WpaFault(-3);
	}
	return ok ? 0 : -1;
}

extern "C" int sha1_vector(size_t Count, const uint8_t *pData[], const size_t *pLen, uint8_t *pOut)
{
	return Hash(CRYPTO_HASH_SHA1, Count, pData, pLen, pOut);
}

extern "C" int sha256_vector(size_t Count, const uint8_t *pData[], const size_t *pLen, uint8_t *pOut)
{
	return Hash(CRYPTO_HASH_SHA256, Count, pData, pLen, pOut);
}

extern "C" int pbkdf2_sha1(const char *pPassword, const uint8_t *pSsid, size_t SsidLen,
							 int Iterations, uint8_t *pOut, size_t Size)
{
	if (!s_pCallbacks || SsidLen > UINT_MAX || Size > UINT_MAX ||
		s_pCallbacks->Pbkdf2Sha1(pPassword, (const char *)pSsid, (unsigned)SsidLen,
			Iterations, pOut, (unsigned)Size))
	{
		Wipe(pOut, Size);
		Esp32WpaFault(-3);
		return -1;
	}
	return 0;
}

extern "C" int omac1_aes_128(const uint8_t *pKey, const uint8_t *pData, size_t Size, uint8_t *pOut)
{
	if (!s_pCallbacks || s_pCallbacks->Omac(pKey, pData, Size, pOut))
	{
		Wipe(pOut, 16);
		Esp32WpaFault(-3);
		return -1;
	}
	return 0;
}

static void *AesInit(const uint8_t *pKey, size_t Size)
{
	void *key;

	if (!s_pCallbacks || !pKey || Size != 16)
	{
		return nullptr;
	}
	key = Esp32WpaAlloc(Size);
	if (key)
	{
		memcpy(key, pKey, Size);
	}
	return key;
}

static int Aes(void *pKey, const uint8_t *pIn, uint8_t *pOut, int Encrypt)
{
	CryptoKey key = {};
	bool ok = s_pCallbacks && pKey && pIn && pOut;

	key.Type = CRYPTO_KEY_AES_128;
	key.Loc = CRYPTO_KEY_LOC_PLAIN;
	key.Usage = Encrypt ? CRYPTO_KEY_USE_ENCRYPT : CRYPTO_KEY_USE_DECRYPT;
	key.Plain.pData = (const uint8_t *)pKey;
	key.Plain.Len = 16;
	if (ok)
	{
		ok = s_Crypto.Cipher(CRYPTO_CIPHER_ECB, Encrypt, key, nullptr, 0, pIn, 16, pOut) == CRYPTO_STATUS_OK;
	}
	if (!ok)
	{
		Wipe(pOut, 16);
		// Upstream AES wrap/unwrap ignores the block-operation return value.
		// The station refuses transmission, key installation and authorization
		// after this fault, including if a vendor caller ignores its return.
		Esp32WpaFault(-3);
	}
	return ok ? 0 : -1;
}

extern "C" void *aes_encrypt_init(const uint8_t *pKey, size_t Size)
{
	return AesInit(pKey, Size);
}
extern "C" void *aes_decrypt_init(const uint8_t *pKey, size_t Size)
{
	return AesInit(pKey, Size);
}
extern "C" int aes_encrypt(void *pKey, const uint8_t *pIn, uint8_t *pOut)
{
	return Aes(pKey, pIn, pOut, 1);
}
extern "C" int aes_decrypt(void *pKey, const uint8_t *pIn, uint8_t *pOut)
{
	return Aes(pKey, pIn, pOut, 0);
}
extern "C" void aes_encrypt_deinit(void *pKey)
{
	Esp32WpaFree(pKey);
}
extern "C" void aes_decrypt_deinit(void *pKey)
{
	Esp32WpaFree(pKey);
}

// Legacy WPA/TKIP is outside this station profile. These explicit failures
// satisfy references in the shared vendor parser; they never report success.
extern "C" int hmac_md5(const uint8_t *, size_t, const uint8_t *, size_t, uint8_t *pOut)
{
	Wipe(pOut, 16);
	return -1;
}

extern "C" int rc4_skip(const uint8_t *, size_t, size_t, uint8_t *, size_t)
{
	return -1;
}

bool Esp32WpaCryptoInit(const Esp32WifiCrypto_t *pCrypto)
{
	if (s_pCallbacks || !pCrypto || !pCrypto->Pbkdf2Sha1 || !pCrypto->Omac || !s_Crypto.Init())
	{
		return false;
	}
	if (s_Crypto.IsAsync() || s_Crypto.HashCtxSize() > CRYPTO_HASHCTX_MAX ||
		s_Crypto.HashCtxAlign() > CRYPTO_HASHCTX_ALIGN_MAX)
	{
		s_Crypto.Disable();
		return false;
	}
	s_pCallbacks = pCrypto;
	return true;
}

void Esp32WpaCryptoShutdown(void)
{
	s_pCallbacks = nullptr;
	s_Crypto.Disable();
}
