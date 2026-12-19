/**-------------------------------------------------------------------------
@file	crypto_softsha1.cpp

@brief	Software SHA-1 hash and HMAC engines.

@author	Hoang Nguyen Hoan
@date	Dec. 19, 2026

@license

MIT License

Copyright (c) 2026, I-SYST, all rights reserved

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

#include "crypto/crypto_softsha1.h"
#include "crypto/crypto.h"
#include "isha1.h"

#define SHA1_HMAC_BLOCK 64U
#define SHA1_HASH_CONTEXT_MAGIC 0x31416853U

struct SoftSha1Ctx
{
	uint32_t Magic;
	Sha1Context_t State;
};

static_assert(sizeof(SoftSha1Ctx) <= CRYPTO_HASHCTX_MAX,
			  "SHA-1 context exceeds common hash storage");
static_assert(alignof(SoftSha1Ctx) <= CRYPTO_HASHCTX_ALIGN_MAX,
			  "SHA-1 context exceeds common hash alignment");

static const uint8_t s_Sha1Abc[] = {
	0xa9,0x99,0x3e,0x36,0x47,0x06,0x81,0x6a,0xba,0x3e,
	0x25,0x71,0x78,0x50,0xc2,0x6c,0x9c,0xd0,0xd8,0x9d
};
static const uint8_t s_Sha1Empty[] = {
	0xda,0x39,0xa3,0xee,0x5e,0x6b,0x4b,0x0d,0x32,0x55,
	0xbf,0xef,0x95,0x60,0x18,0x90,0xaf,0xd8,0x07,0x09
};
static const uint8_t s_Sha1Hmac[] = {
	0xef,0xfc,0xdf,0x6a,0xe5,0xeb,0x2f,0xa2,0xd2,0x74,
	0x16,0xd5,0xf1,0x84,0xdf,0x9c,0x25,0x9a,0x7c,0x79
};
static const uint8_t s_HmacKey[] = {'J','e','f','e'};
static const char s_HmacMessage[] = "what do ya want for nothing?";

static void SoftSha1Wipe(void *pData, size_t Len)
{
	volatile uint8_t *data = (volatile uint8_t *)pData;

	while (Len > 0U)
	{
		*data++ = 0U;
		Len--;
	}
}

static bool SoftSha1ContextAligned(const void *pCtx)
{
	return pCtx != nullptr &&
		((uintptr_t)pCtx & (alignof(SoftSha1Ctx) - 1U)) == 0U;
}

static bool SoftSha1Context(const void *pCtx)
{
	uint32_t magic;

	if (!SoftSha1ContextAligned(pCtx))
	{
		return false;
	}
	// Read only the tag before interpreting storage belonging to another hash.
	memcpy(&magic, pCtx, sizeof(magic));
	return magic == SHA1_HASH_CONTEXT_MAGIC;
}

static CRYPTO_STATUS SoftSha1Hash(CRYPTO_HASH_ALG Alg,
	const uint8_t *pMsg, size_t Len, uint8_t *pDigest)
{
	Sha1Context_t context;

	if (Alg != CRYPTO_HASH_SHA1 || pDigest == nullptr ||
		(pMsg == nullptr && Len != 0U))
	{
		return CRYPTO_STATUS_UNSUPPORTED;
	}
	Sha1Init(&context);
	if (!Sha1Update(&context, pMsg, Len) || !Sha1Final(&context, pDigest))
	{
		SoftSha1Wipe(&context, sizeof(context));
		memset(pDigest, 0, SHA1_DIGEST_SIZE);
		return CRYPTO_STATUS_FAIL;
	}
	return CRYPTO_STATUS_OK;
}

static CRYPTO_STATUS SoftSha1HashInit(CRYPTO_HASH_ALG Alg, void *pHashCtx)
{
	SoftSha1Ctx *ctx = (SoftSha1Ctx *)pHashCtx;

	if (Alg != CRYPTO_HASH_SHA1 || !SoftSha1ContextAligned(pHashCtx))
	{
		return CRYPTO_STATUS_UNSUPPORTED;
	}
	memset(ctx, 0, sizeof(*ctx));
	Sha1Init(&ctx->State);
	ctx->Magic = SHA1_HASH_CONTEXT_MAGIC;
	return CRYPTO_STATUS_OK;
}

static CRYPTO_STATUS SoftSha1HashUpdate(void *pHashCtx,
	const uint8_t *pMsg, size_t Len)
{
	SoftSha1Ctx *ctx = (SoftSha1Ctx *)pHashCtx;

	if (!SoftSha1Context(pHashCtx) || (pMsg == nullptr && Len != 0U))
	{
		return CRYPTO_STATUS_UNSUPPORTED;
	}
	if (!Sha1Update(&ctx->State, pMsg, Len))
	{
		SoftSha1Wipe(ctx, sizeof(*ctx));
		return CRYPTO_STATUS_FAIL;
	}
	return CRYPTO_STATUS_OK;
}

static CRYPTO_STATUS SoftSha1HashFinal(void *pHashCtx, uint8_t *pDigest)
{
	SoftSha1Ctx *ctx = (SoftSha1Ctx *)pHashCtx;
	bool ok;

	if (!SoftSha1Context(pHashCtx) || pDigest == nullptr)
	{
		return CRYPTO_STATUS_UNSUPPORTED;
	}
	ok = Sha1Final(&ctx->State, pDigest);
	SoftSha1Wipe(ctx, sizeof(*ctx));
	if (!ok)
	{
		SoftSha1Wipe(pDigest, SHA1_DIGEST_SIZE);
		return CRYPTO_STATUS_FAIL;
	}
	return CRYPTO_STATUS_OK;
}

CRYPTO_STATUS CryptoSoftSha1Hash::Hash(CRYPTO_HASH_ALG Alg,
	const uint8_t *pMsg, size_t Len, uint8_t *pDigest)
{
	return SoftSha1Hash(Alg, pMsg, Len, pDigest);
}

size_t CryptoSoftSha1Hash::HashCtxSize() const
{
	return sizeof(SoftSha1Ctx);
}

size_t CryptoSoftSha1Hash::HashCtxAlign() const
{
	return alignof(SoftSha1Ctx);
}

CRYPTO_STATUS CryptoSoftSha1Hash::HashInit(CRYPTO_HASH_ALG Alg, void *pHashCtx)
{
	return SoftSha1HashInit(Alg, pHashCtx);
}

CRYPTO_STATUS CryptoSoftSha1Hash::HashUpdate(void *pHashCtx,
	const uint8_t *pMsg, size_t Len)
{
	return SoftSha1HashUpdate(pHashCtx, pMsg, Len);
}

CRYPTO_STATUS CryptoSoftSha1Hash::HashFinal(void *pHashCtx, uint8_t *pDigest)
{
	return SoftSha1HashFinal(pHashCtx, pDigest);
}

int CryptoSoftSha1Hash::SelfTest()
{
	uint8_t digest[SHA1_DIGEST_SIZE];

	if (Hash(CRYPTO_HASH_SHA1, (const uint8_t *)"abc", 3U, digest) != CRYPTO_STATUS_OK ||
		memcmp(digest, s_Sha1Abc, sizeof(digest)) != 0)
	{
		return -1;
	}
	if (Hash(CRYPTO_HASH_SHA1, nullptr, 0U, digest) != CRYPTO_STATUS_OK ||
		memcmp(digest, s_Sha1Empty, sizeof(digest)) != 0)
	{
		return -2;
	}
	return 0;
}

CRYPTO_STATUS CryptoHmacSha1(HashEngine *pHash, CRYPTO_MAC_ALG Alg, const CryptoKey &Key,
	const uint8_t *pMsg, size_t Len, uint8_t *pMac, size_t MacLen)
{
	uint8_t key[SHA1_HMAC_BLOCK] = {};
	uint8_t inner[SHA1_DIGEST_SIZE];
	alignas(CRYPTO_HASHCTX_ALIGN_MAX) uint8_t ctx[CRYPTO_HASHCTX_MAX];
	CRYPTO_STATUS st = CRYPTO_STATUS_OK;
	size_t i;

	// The generic construction chains the streaming hash synchronously on
	// stack storage; an asynchronous hash engine must provide its own HMAC.
	if (pHash == nullptr || pHash->IsAsync() ||
		(Alg != CRYPTO_MAC_HMAC && Alg != CRYPTO_MAC_HMAC_SHA1) || Key.Type != CRYPTO_KEY_HMAC ||
		Key.Loc != CRYPTO_KEY_LOC_PLAIN ||
		(Key.Usage & CRYPTO_KEY_USE_SIGN) == 0U ||
		(Key.Plain.pData == nullptr && Key.Plain.Len != 0U) ||
		pMac == nullptr || MacLen == 0U || MacLen > SHA1_DIGEST_SIZE ||
		(pMsg == nullptr && Len != 0U) ||
		pHash->HashCtxSize() > CRYPTO_HASHCTX_MAX || pHash->HashCtxAlign() == 0U ||
		pHash->HashCtxAlign() > CRYPTO_HASHCTX_ALIGN_MAX)
	{
		return CRYPTO_STATUS_UNSUPPORTED;
	}

	// Block-sized key: a longer key is first hashed (RFC 2104), a shorter
	// one zero padded.
	if (Key.Plain.Len > SHA1_HMAC_BLOCK)
	{
		if (pHash->HashInit(CRYPTO_HASH_SHA1, ctx) != CRYPTO_STATUS_OK ||
			pHash->HashUpdate(ctx, Key.Plain.pData, Key.Plain.Len) !=
				CRYPTO_STATUS_OK ||
			pHash->HashFinal(ctx, key) != CRYPTO_STATUS_OK)
		{
			st = CRYPTO_STATUS_FAIL;
		}
	}
	else if (Key.Plain.Len > 0U)
	{
		memcpy(key, Key.Plain.pData, Key.Plain.Len);
	}

	if (st == CRYPTO_STATUS_OK)
	{
		// Inner digest: H((K xor ipad) || message).
		for (i = 0; i < SHA1_HMAC_BLOCK; i++)
			key[i] ^= 0x36U;
		if (pHash->HashInit(CRYPTO_HASH_SHA1, ctx) != CRYPTO_STATUS_OK ||
			pHash->HashUpdate(ctx, key, sizeof(key)) != CRYPTO_STATUS_OK ||
			pHash->HashUpdate(ctx, pMsg, Len) != CRYPTO_STATUS_OK ||
			pHash->HashFinal(ctx, inner) != CRYPTO_STATUS_OK)
		{
			st = CRYPTO_STATUS_FAIL;
		}
	}
	if (st == CRYPTO_STATUS_OK)
	{
		// Outer digest: H((K xor opad) || inner).
		// Convert ipad to opad in place. HashUpdate consumes inner before
		// HashFinal reuses it for the outer digest (asynchronous use is rejected).
		for (i = 0; i < SHA1_HMAC_BLOCK; i++)
			key[i] ^= 0x36U ^ 0x5CU;
		if (pHash->HashInit(CRYPTO_HASH_SHA1, ctx) != CRYPTO_STATUS_OK ||
			pHash->HashUpdate(ctx, key, sizeof(key)) != CRYPTO_STATUS_OK ||
			pHash->HashUpdate(ctx, inner, sizeof(inner)) != CRYPTO_STATUS_OK ||
			pHash->HashFinal(ctx, inner) != CRYPTO_STATUS_OK)
		{
			st = CRYPTO_STATUS_FAIL;
		}
		else
		{
			memcpy(pMac, inner, MacLen);
		}
	}

	SoftSha1Wipe(key, sizeof(key));
	SoftSha1Wipe(inner, sizeof(inner));
	SoftSha1Wipe(ctx, sizeof(ctx));
	if (st != CRYPTO_STATUS_OK)
	{
		memset(pMac, 0, MacLen);
	}
	return st;
}

CRYPTO_STATUS CryptoSoftSha1::Mac(CRYPTO_MAC_ALG Alg, const CryptoKey &Key,
	const uint8_t *pMsg, size_t Len, uint8_t *pMac, size_t MacLen)
{
	return CryptoHmacSha1(this, Alg, Key, pMsg, Len, pMac, MacLen);
}

int CryptoSoftSha1::SelfTest()
{
	CryptoKey key = {};
	uint8_t digest[SHA1_DIGEST_SIZE];
	int result;

	result = CryptoSoftSha1Hash::SelfTest();
	if (result != 0)
	{
		return result;
	}
	key.Type = CRYPTO_KEY_HMAC;
	key.Loc = CRYPTO_KEY_LOC_PLAIN;
	key.Usage = CRYPTO_KEY_USE_SIGN;
	key.Plain.pData = s_HmacKey;
	key.Plain.Len = sizeof(s_HmacKey);
	if (Mac(CRYPTO_MAC_HMAC, key, (const uint8_t *)s_HmacMessage,
			sizeof(s_HmacMessage) - 1U, digest, sizeof(digest)) != CRYPTO_STATUS_OK ||
		memcmp(digest, s_Sha1Hmac, sizeof(digest)) != 0)
	{
		return -3;
	}
	return 0;
}

CRYPTO_STATUS Crypto::Sha1Hash(const uint8_t *pMsg, size_t Len, uint8_t *pDigest)
{
	return SoftSha1Hash(CRYPTO_HASH_SHA1, pMsg, Len, pDigest);
}

size_t Crypto::Sha1HashCtxSize(size_t OtherSize)
{
	return OtherSize > sizeof(SoftSha1Ctx) ? OtherSize : sizeof(SoftSha1Ctx);
}

size_t Crypto::Sha1HashCtxAlign(size_t OtherAlign)
{
	return OtherAlign > alignof(SoftSha1Ctx) ? OtherAlign : alignof(SoftSha1Ctx);
}

bool Crypto::Sha1HashContext(const void *pHashCtx)
{
	return SoftSha1Context(pHashCtx);
}

CRYPTO_STATUS Crypto::Sha1HashInit(void *pHashCtx)
{
	return SoftSha1HashInit(CRYPTO_HASH_SHA1, pHashCtx);
}

CRYPTO_STATUS Crypto::Sha1HashUpdate(void *pHashCtx, const uint8_t *pMsg, size_t Len)
{
	return SoftSha1HashUpdate(pHashCtx, pMsg, Len);
}

CRYPTO_STATUS Crypto::Sha1HashFinal(void *pHashCtx, uint8_t *pDigest)
{
	return SoftSha1HashFinal(pHashCtx, pDigest);
}
