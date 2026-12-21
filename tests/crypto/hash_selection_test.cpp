// SPDX-License-Identifier: MIT
// Copyright (c) 2026 I-SYST inc.
// Generic Crypto SHA-1/SHA-256 selection against OpenSSL.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <openssl/evp.h>
#include <openssl/hmac.h>
#include "crypto/crypto.h"

int main()
{
	static const size_t keyLengths[] = {0U, 1U, 20U, 63U, 64U, 65U, 80U, 131U};
	Crypto first;
	Crypto second;
	HashEngine *hash = &first;
	MacEngine *mac = &first;
	alignas(CRYPTO_HASHCTX_ALIGN_MAX) uint8_t ctx[2][CRYPTO_HASHCTX_MAX];
	uint8_t msg[4097];
	uint8_t key[131];
	uint8_t actual[34];
	uint8_t expected[32];
	uint8_t shortOutput[22];
	CryptoKey mk{CRYPTO_KEY_HMAC, CRYPTO_KEY_LOC_PLAIN, CRYPTO_KEY_USE_SIGN, {}};
	size_t i;
	size_t len;
	size_t alg;
	size_t off;
	size_t part;
	size_t size;
	size_t kl;
	size_t ml;
	unsigned written;
	const EVP_MD *md;
	CRYPTO_HASH_ALG hashAlg;
	CRYPTO_MAC_ALG macAlg;

	static_assert(CRYPTO_HASH_SHA256 == 0, "existing hash selector preserved");
	static_assert(CRYPTO_MAC_HMAC == 1, "existing HMAC selector preserved");
	memset(shortOutput, 0xa5, sizeof(shortOutput));
	assert(hash->Hash(CRYPTO_HASH_SHA1, nullptr, 0U, shortOutput + 1) == CRYPTO_STATUS_FAIL);
	for (i = 1U; i <= 20U; i++)
	{
		assert(shortOutput[i] == 0U);
	}
	assert(shortOutput[0] == 0xa5 && shortOutput[21] == 0xa5);
	assert(first.Init() && second.Init());
	assert(hash->HashCtxSize() <= CRYPTO_HASHCTX_MAX);
	assert(hash->HashCtxAlign() <= CRYPTO_HASHCTX_ALIGN_MAX);
	for (i = 0U; i < sizeof(msg); i++)
	{
		msg[i] = (uint8_t)(i * 29U + i / 7U);
	}
	for (i = 0U; i < sizeof(key); i++)
	{
		key[i] = (uint8_t)(i * 47U + 3U);
	}
	for (len = 0U; len <= 4096U; len++)
	{
		assert(hash->HashInit(CRYPTO_HASH_SHA1, ctx[0]) == CRYPTO_STATUS_OK);
		assert(hash->HashInit(CRYPTO_HASH_SHA256, ctx[1]) == CRYPTO_STATUS_OK);
		for (off = 0U; off < len; off += part)
		{
			part = 1U + (off * 13U + len) % 137U;
			if (part > len - off)
			{
				part = len - off;
			}
			assert(hash->HashUpdate(ctx[0], msg + 1U + off, part) == CRYPTO_STATUS_OK);
			assert(hash->HashUpdate(ctx[1], msg + 1U + off, part) == CRYPTO_STATUS_OK);
		}
		for (alg = 0U; alg < 2U; alg++)
		{
			md = alg == 0U ? EVP_sha1() : EVP_sha256();
			hashAlg = alg == 0U ? CRYPTO_HASH_SHA1 : CRYPTO_HASH_SHA256;
			size = alg == 0U ? 20U : 32U;
			assert(EVP_Digest(msg + 1, len, expected, &written, md, nullptr) == 1 && written == size);
			memset(actual, 0xa5, sizeof(actual));
			assert(hash->HashFinal(ctx[alg], actual + 1) == CRYPTO_STATUS_OK);
			assert(memcmp(actual + 1, expected, size) == 0);
			assert(actual[0] == 0xa5 && actual[size + 1U] == 0xa5);
			assert(hash->HashFinal(ctx[alg], actual + 1) != CRYPTO_STATUS_OK);
			assert(actual[size + 1U] == 0xa5);
			memset(actual, 0xa5, sizeof(actual));
			assert(second.Hash(hashAlg, msg + 1, len, actual + 1) == CRYPTO_STATUS_OK);
			assert(memcmp(actual + 1, expected, size) == 0);
			assert(actual[0] == 0xa5 && actual[size + 1U] == 0xa5);
		}
	}
	for (alg = 0U; alg < 2U; alg++)
	{
		md = alg == 0U ? EVP_sha1() : EVP_sha256();
		macAlg = alg == 0U ? CRYPTO_MAC_HMAC_SHA1 : CRYPTO_MAC_HMAC;
		size = alg == 0U ? 20U : 32U;
		for (kl = 0U; kl < sizeof(keyLengths) / sizeof(keyLengths[0]); kl++)
		{
			mk.Plain.pData = key;
			mk.Plain.Len = keyLengths[kl];
			for (len = 0U; len <= 257U; len++)
			{
				assert(HMAC(md, key, (int)mk.Plain.Len, msg + 1, len, expected, &written));
				ml = 1U + len % size;
				memset(actual, 0xa5, sizeof(actual));
				assert(mac->Mac(macAlg, mk, msg + 1, len, actual + 1, ml) == CRYPTO_STATUS_OK);
				assert(memcmp(actual + 1, expected, ml) == 0);
				assert(actual[0] == 0xa5 && actual[ml + 1U] == 0xa5);
			}
		}
	}
	assert(mac->Mac(CRYPTO_MAC_HMAC_SHA1, mk, msg, 1U, actual, 21U) == CRYPTO_STATUS_UNSUPPORTED);
	assert(hash->HashInit(CRYPTO_HASH_SHA1, ctx[0] + 1) == CRYPTO_STATUS_UNSUPPORTED);
	assert(hash->HashInit((CRYPTO_HASH_ALG)255, ctx[0]) == CRYPTO_STATUS_UNSUPPORTED);
	memset(shortOutput, 0xa5, sizeof(shortOutput));
	first.Disable();
	assert(hash->HashFinal(ctx[0], shortOutput + 1) == CRYPTO_STATUS_FAIL);
	for (i = 0U; i < sizeof(shortOutput); i++)
	{
		assert(shortOutput[i] == 0xa5);
	}
	puts("Crypto SHA-1/SHA-256: interleaved lengths 0..4096, OpenSSL HMAC, output guards and invalid calls PASS");
	return 0;
}
