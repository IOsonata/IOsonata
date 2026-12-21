// SPDX-License-Identifier: MIT
// Download API regression tests. Production isha256.c is compiled as C17.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <openssl/evp.h>
#include "isha256.h"

static const char s_Hex[] = "0123456789ABCDEF";
static const char s_Msg56[] = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
static const char s_Msg112[] = "abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu";

static void ToHex(const uint8_t *pDigest, char *pHex)
{
	unsigned i;

	for (i = 0; i < 32U; i++)
	{
		pHex[2U * i] = s_Hex[pDigest[i] >> 4];
		pHex[2U * i + 1U] = s_Hex[pDigest[i] & 15U];
	}
	pHex[64] = 0;
}

static void Reference(const uint8_t *pMsg, size_t Len, char *pHex)
{
	uint8_t digest[32];
	unsigned count;

	assert(EVP_Digest(pMsg, Len, digest, &count, EVP_sha256(), nullptr) == 1);
	assert(count == sizeof(digest));
	ToHex(digest, pHex);
}

static void CheckLargeStream(void)
{
	uint8_t block[4096];
	uint8_t digest[32];
	char expected[65];
	char actual[65];
	EVP_MD_CTX *reference = EVP_MD_CTX_new();
	unsigned count;
	unsigned i;

	assert(reference != nullptr);
	assert(EVP_DigestInit_ex(reference, EVP_sha256(), nullptr) == 1);
	for (i = 0; i < sizeof(block); i++)
	{
		block[i] = (uint8_t)(i * 31U + (i >> 5));
	}
	// Cross the 32-bit bit-length boundary with real input: 512 MiB + 1 byte.
	for (i = 0; i < 131072U; i++)
	{
		assert(Sha256(block, sizeof(block), false, nullptr) == nullptr);
		assert(EVP_DigestUpdate(reference, block, sizeof(block)) == 1);
	}
	assert(Sha256(block, 1, true, actual) == actual);
	assert(EVP_DigestUpdate(reference, block, 1) == 1);
	assert(EVP_DigestFinal_ex(reference, digest, &count) == 1);
	assert(count == sizeof(digest));
	EVP_MD_CTX_free(reference);
	ToHex(digest, expected);
	assert(strcmp(actual, expected) == 0);
	puts("Sha256: 512 MiB + 1 byte streamed with fixed 4 KiB storage PASS");
}

int main(int argc, char **argv)
{
	uint8_t msg[4097];
	uint8_t a[1] = {'a'};
	uint8_t b[1] = {'b'};
	uint8_t c[1] = {'c'};
	char expected[65];
	char actual[67];
	char *result;
	size_t len;
	size_t off;
	size_t count;
	size_t i;
	size_t split;

	(void)argv;
	for (i = 0; i < sizeof(msg); i++)
	{
		msg[i] = (uint8_t)(17U * i + (i >> 3));
	}
	for (len = 0; len <= 4096U; len++)
	{
		Reference(msg + 1, len, expected);
		memset(actual, 0x5a, sizeof(actual));
		assert(Sha256(msg + 1, (int)len, true, actual + 1) == actual + 1);
		assert(strcmp(actual + 1, expected) == 0);
		assert(actual[0] == 0x5a && actual[66] == 0x5a);
		result = Sha256(msg + 1, (int)len, true, nullptr);
		assert(result && strcmp(result, expected) == 0);
		memset(actual, 0x5a, sizeof(actual));
		assert(Sha256(nullptr, 0, false, actual + 1) == nullptr);
		for (off = 0; off < len; off += count)
		{
			count = 1U + off % 79U;
			if (count > len - off)
			{
				count = len - off;
			}
			assert(Sha256(msg + 1 + off, (int)count, false, actual + 1) == nullptr);
		}
		for (i = 0; i < sizeof(actual); i++)
		{
			assert(actual[i] == 0x5a);
		}
		assert(Sha256(nullptr, 0, true, actual + 1) == actual + 1);
		assert(strcmp(actual + 1, expected) == 0);
		assert(actual[0] == 0x5a && actual[66] == 0x5a);
	}
	// Every split surrounding the first two padding/block boundaries.
	for (len = 0; len <= 129U; len++)
	{
		Reference(msg + 1, len, expected);
		for (split = 0; split <= len; split++)
		{
			assert(Sha256(msg + 1, (int)split, false, nullptr) == nullptr);
			assert(Sha256(msg + 1 + split, (int)(len - split), true, actual) == actual);
			assert(strcmp(actual, expected) == 0);
		}
		for (off = 0; off < len; off++)
		{
			assert(Sha256(msg + 1 + off, 1, false, nullptr) == nullptr);
		}
		assert(Sha256(nullptr, 0, true, actual) == actual);
		assert(strcmp(actual, expected) == 0);
	}
	// Separate one-byte arrays catch the original fragmented-read overrun.
	assert(Sha256(a, 1, false, nullptr) == nullptr);
	assert(Sha256(b, 1, false, nullptr) == nullptr);
	assert(Sha256(c, 1, true, actual) == actual);
	assert(strcmp(actual, "BA7816BF8F01CFEA414140DE5DAE2223B00361A396177A9CB410FF61F20015AD") == 0);
	assert(Sha256((uint8_t *)s_Msg56, sizeof(s_Msg56) - 1, true, actual) == actual);
	assert(strcmp(actual, "248D6A61D20638B8E5C026930C3E6039A33CE45964FF2167F6ECEDD419DB06C1") == 0);
	assert(Sha256((uint8_t *)s_Msg112, sizeof(s_Msg112) - 1, true, actual) == actual);
	assert(strcmp(actual, "CF5B16A778AF8380036CE59E7B0492370B249B11E8F07A51AFAC45037AFEE9D1") == 0);
	memset(msg, 'a', sizeof(msg));
	for (i = 0; i < 1000U; i++)
	{
		assert(Sha256(msg, 1000, false, nullptr) == nullptr);
	}
	assert(Sha256(nullptr, 0, true, actual) == actual);
	assert(strcmp(actual, "CDC76E5C9914FB9281A1C7E284D73E67F1809A48A497200E046D39CCC7112CD0") == 0);
	assert(Sha256(msg, 3, false, nullptr) == nullptr);
	assert(Sha256(msg, -1, true, actual) == nullptr);
	assert(Sha256(nullptr, 0, true, actual) == actual);
	assert(strcmp(actual, "E3B0C44298FC1C149AFBF4C8996FB92427AE41E4649B934CA495991B7852B855") == 0);
	assert(Sha256(msg, 3, false, nullptr) == nullptr);
	assert(Sha256(nullptr, 1, false, actual) == nullptr);
	assert(Sha256(nullptr, 0, true, actual) == actual);
	assert(strcmp(actual, "E3B0C44298FC1C149AFBF4C8996FB92427AE41E4649B934CA495991B7852B855") == 0);
	puts("Sha256: lengths 0..4096, all short splits, unaligned binary data, FIPS vectors, output bounds and stream reset PASS");
	if (argc > 1)
	{
		CheckLargeStream();
	}
}
