// SPDX-License-Identifier: MIT
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <openssl/evp.h>
#include "isha1.h"

static const char s_Hex[] = "0123456789ABCDEF";

static void Reference(const uint8_t *pMsg, size_t Len, uint8_t *pDigest, char *pHex)
{
	unsigned count;
	unsigned i;

	assert(EVP_Digest(pMsg, Len, pDigest, &count, EVP_sha1(), nullptr) == 1);
	assert(count == SHA1_DIGEST_SIZE);
	for (i = 0; i < count; i++)
	{
		pHex[2U * i] = s_Hex[pDigest[i] >> 4];
		pHex[2U * i + 1U] = s_Hex[pDigest[i] & 15U];
	}
	pHex[SHA1_HEX_SIZE - 1U] = 0;
}

int main(void)
{
	uint8_t msg[4097];
	uint8_t actual[SHA1_DIGEST_SIZE + 2];
	uint8_t expected[SHA1_DIGEST_SIZE];
	char expectedHex[SHA1_HEX_SIZE];
	char actualHex[SHA1_HEX_SIZE + 2];
	Sha1Context_t a;
	Sha1Context_t b;
	Sha1Context_t zero = {};
	size_t len;
	size_t off;
	size_t count;
	size_t i;
	char *result;

	for (i = 0; i < sizeof(msg); i++)
	{
		msg[i] = (uint8_t)(17U * i + (i >> 3));
	}
	for (len = 0; len <= 4096; len++)
	{
		Reference(msg + 1, len, expected, expectedHex);
		memset(actualHex, 0x5a, sizeof(actualHex));
		assert(Sha1(msg + 1, (int)len, true, actualHex + 1) == actualHex + 1);
		assert(strcmp(actualHex + 1, expectedHex) == 0);
		assert(actualHex[0] == 0x5a && actualHex[SHA1_HEX_SIZE + 1] == 0x5a);
		result = Sha1(msg + 1, (int)len, true, nullptr);
		assert(result && strcmp(result, expectedHex) == 0);
		Sha1Init(&a);
		Sha1Init(&b);
		assert(Sha1Update(&a, nullptr, 0));
		for (off = 0; off < len; off += count)
		{
			count = 1U + off % 79U;
			if (count > len - off)
			{
				count = len - off;
			}
			assert(Sha1Update(&a, msg + 1 + off, count));
			assert(Sha1(msg + 1 + off, (int)count, false, nullptr) == nullptr);
		}
		// Another context and the legacy singleton cannot change the first one.
		assert(Sha1Update(&b, (const uint8_t *)"abc", 3));
		assert(Sha1Final(&b, actual + 1));
		assert(memcmp(actual + 1, "\xa9\x99\x3e\x36\x47\x06\x81\x6a\xba\x3e\x25\x71\x78\x50\xc2\x6c\x9c\xd0\xd8\x9d", 20) == 0);
		assert(Sha1(nullptr, 0, true, actualHex + 1) == actualHex + 1);
		assert(strcmp(actualHex + 1, expectedHex) == 0);
		memset(actual, 0x5a, sizeof(actual));
		assert(Sha1Final(&a, actual + 1));
		assert(memcmp(actual + 1, expected, 20) == 0);
		assert(actual[0] == 0x5a && actual[21] == 0x5a);
		assert(memcmp(&a, &zero, sizeof(a)) == 0);
		assert(!Sha1Update(&a, msg, 1));
		assert(!Sha1Final(&a, actual + 1));
	}
	assert(Sha1((uint8_t *)"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq", 56, true, actualHex));
	assert(strcmp(actualHex, "84983E441C3BD26EBAAE4AA1F95129E5E54670F1") == 0);
	memset(msg, 'a', sizeof(msg));
	Sha1Init(&a);
	for (i = 0; i < 1000; i++)
	{
		assert(Sha1Update(&a, msg, 1000));
	}
	assert(Sha1Final(&a, actual));
	assert(memcmp(actual, "\x34\xaa\x97\x3c\xd4\xc4\xda\xa4\xf6\x1e\xeb\x2b\xdb\xad\x27\x31\x65\x34\x01\x6f", 20) == 0);
	Sha1Init(nullptr);
	assert(!Sha1Update(nullptr, msg, 1));
	Sha1Init(&a);
	assert(!Sha1Update(&a, nullptr, 1));
	assert(!Sha1Final(&a, nullptr));
	a.Total = UINT64_MAX / 8U;
	assert(!Sha1Update(&a, msg, 1));
	assert(memcmp(&a, &zero, sizeof(a)) == 0);
	assert(Sha1(msg, -1, true, actualHex) == nullptr);
	assert(Sha1(nullptr, 1, true, actualHex) == nullptr);
	assert(Sha1(nullptr, 0, true, actualHex));
	assert(strcmp(actualHex, "DA39A3EE5E6B4B0D3255BFEF95601890AFD80709") == 0);
	puts("SHA-1: lengths 0..4096, fragmented/interleaved streams, FIPS vectors, digest bounds and context wiping PASS");
}
