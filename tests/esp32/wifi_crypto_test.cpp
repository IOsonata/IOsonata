// SPDX-License-Identifier: MIT
// Copyright (c) 2026 I-SYST inc.
// Callback interoperability. OpenSSL supplies independent expected values.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <openssl/evp.h>
#include <openssl/hmac.h>
#include <openssl/core_names.h>
#include "wifi_crypto_esp32c6.h"

static Esp32WifiCrypto_t s_Funcs;
static Esp32WifiOsi_t s_Osi;
static uint8_t s_Pool[2][4096];
static size_t s_Length[2];
static bool s_Used[2];
static bool s_Isr;
static bool s_NoMemory;
static bool s_CheckWipe;
static unsigned s_Allocations;
static unsigned s_Frees;

#ifdef WIFI_CRYPTO_C6_MODEL
void WifiCryptoTestTimeout(bool Aes, bool Sha);
#endif

static void *Allocate(size_t Len)
{
	size_t i;

	if (!s_NoMemory && Len <= sizeof(s_Pool[0]))
	{
		for (i = 0; i < 2; i++)
		{
			if (!s_Used[i])
			{
				s_Used[i] = true;
				s_Length[i] = Len;
				memset(s_Pool[i], 0xa5, sizeof(s_Pool[i]));
				s_Allocations++;
				return s_Pool[i];
			}
		}
	}
	return nullptr;
}

static void Release(void *pData)
{
	size_t i;
	size_t j;

	for (i = 0; i < 2; i++)
	{
		if (pData == s_Pool[i])
		{
			assert(s_Used[i]);
			if (s_CheckWipe)
			{
				for (j = 0; j < s_Length[i]; j++)
				{
					assert(s_Pool[i][j] == 0);
				}
			}
			for (j = s_Length[i]; j < sizeof(s_Pool[i]); j++)
			{
				assert(s_Pool[i][j] == 0xa5);
			}
			s_Used[i] = false;
			s_Frees++;
			return;
		}
	}
	assert(false);
}

static bool Isr(void)
{
	return s_Isr;
}

static void Zero(const uint8_t *p, size_t Len)
{
	size_t i;

	for (i = 0; i < Len; i++)
	{
		assert(p[i] == 0);
	}
}

static void HashTests(void)
{
	const size_t lengths[] = {0, 1, 15, 16, 17, 55, 56, 63, 64, 65, 127, 128, 129, 255, 1024, 4096};
	const int keys[] = {0, 1, 20, 63, 64, 65, 80, 131};
	uint8_t data[4097];
	uint8_t key[131];
	uint8_t result[34];
	uint8_t expected[32];
	const uint8_t *parts[4];
	size_t sizes[4];
	int signedSizes[4];
	unsigned written;
	size_t len;
	size_t i;
	size_t n;
	size_t k;
	int kl;

	for (i = 0; i < sizeof(data); i++)
	{
		data[i] = (uint8_t)(i * 29 + 7);
	}
	for (i = 0; i < sizeof(key); i++)
	{
		key[i] = (uint8_t)(i * 47 + 13);
	}
	for (n = 0; n < sizeof(lengths) / sizeof(lengths[0]); n++)
	{
		len = lengths[n];
		parts[0] = data + 1;
		parts[1] = nullptr;
		parts[2] = data + 1 + len / 3;
		parts[3] = data + 1 + 2 * (len / 3);
		sizes[0] = sizes[2] = len / 3;
		sizes[1] = 0;
		sizes[3] = len - 2 * (len / 3);
		for (i = 0; i < 4; i++)
		{
			signedSizes[i] = (int)sizes[i];
		}
		memset(result, 0xa5, sizeof(result));
		assert(EVP_Digest(data + 1, len, expected, &written, EVP_sha256(), nullptr));
		assert(s_Funcs.Sha256(4, parts, sizes, result + 1) == 0);
		assert(memcmp(result + 1, expected, 32) == 0);
		assert(result[0] == 0xa5 && result[33] == 0xa5);
		for (k = 0; k < sizeof(keys) / sizeof(keys[0]); k++)
		{
			kl = keys[k];
			assert(HMAC(EVP_sha256(), key, kl, data + 1, len, expected, &written));
			assert(s_Funcs.HmacSha256(key, kl, 4, parts, signedSizes, result + 1) == 0);
			assert(memcmp(result + 1, expected, 32) == 0);
			assert(result[0] == 0xa5 && result[33] == 0xa5);
		}
	}
	assert(s_Funcs.Sha256(0, nullptr, nullptr, result + 1) == 0);
	assert(EVP_Digest(nullptr, 0, expected, &written, EVP_sha256(), nullptr));
	assert(memcmp(result + 1, expected, 32) == 0);
	assert(s_Funcs.HmacSha256(nullptr, 0, 0, nullptr, nullptr, result + 1) == 0);
	assert(HMAC(EVP_sha256(), key, 0, nullptr, 0, expected, &written));
	assert(memcmp(result + 1, expected, 32) == 0);
	signedSizes[0] = -1;
	assert(s_Funcs.HmacSha256(key, 16, 4, parts, signedSizes, result + 1) == -1);
	Zero(result + 1, 32);
	assert(s_Funcs.HmacSha256(key, -1, 0, nullptr, nullptr, result + 1) == -1);
	assert(s_Funcs.HmacSha256(key, 16, -1, parts, signedSizes, result + 1) == -1);
	sizes[1] = 1;
	assert(s_Funcs.Sha256(4, parts, sizes, result + 1) == -1);
	Zero(result + 1, 32);
	assert(result[0] == 0xa5 && result[33] == 0xa5);
}

static void PbkdfTests(void)
{
	const char *passwords[] = {"password", "password", "password", "ThisIsAPassword", "passwordPASSWORDpassword"};
	const char *salts[] = {"salt", "salt", "IEEE", "ThisIsASSID", "saltSALTsaltSALTsaltSALTsaltSALTsalt"};
	const int iterations[] = {1, 2, 4096, 4096, 4096};
	const unsigned lengths[] = {20, 20, 32, 32, 25};
	uint8_t result[66];
	uint8_t expected[64];
	const char binarySalt[] = {'s', 'a', 0, 'l', 't'};
	size_t i;

	for (i = 0; i < 5; i++)
	{
		memset(result, 0xa5, sizeof(result));
		assert(PKCS5_PBKDF2_HMAC_SHA1(passwords[i], (int)strlen(passwords[i]),
			(const uint8_t *)salts[i], (int)strlen(salts[i]), iterations[i], lengths[i], expected));
		assert(s_Funcs.Pbkdf2Sha1(passwords[i], salts[i], strlen(salts[i]), iterations[i], result + 1, lengths[i]) == 0);
		assert(memcmp(result + 1, expected, lengths[i]) == 0);
		assert(result[0] == 0xa5 && result[lengths[i] + 1] == 0xa5);
	}
	assert(PKCS5_PBKDF2_HMAC_SHA1("", 0, (const uint8_t *)binarySalt, sizeof(binarySalt), 2, 64, expected));
	assert(s_Funcs.Pbkdf2Sha1("", binarySalt, sizeof(binarySalt), 2, result + 1, 64) == 0);
	assert(memcmp(result + 1, expected, 64) == 0);
	assert(s_Funcs.Pbkdf2Sha1("x", nullptr, 0, 1, nullptr, 0) == 0);
	assert(s_Funcs.Pbkdf2Sha1("x", "s", 1, 0, result + 1, 64) == -1);
	Zero(result + 1, 64);
	assert(s_Funcs.Pbkdf2Sha1("x", nullptr, 1, 1, result + 1, 64) == -1);
}

static void AesTests(void)
{
	uint8_t key[16];
	uint8_t iv[16];
	uint8_t savedIv[16];
	uint8_t msg[256];
	uint8_t data[258];
	uint8_t expected[272];
	uint8_t tag[18];
	EVP_CIPHER_CTX *cipher;
	EVP_MAC *cmac;
	EVP_MAC_CTX *mac;
	OSSL_PARAM params[2];
	char name[] = "AES-128-CBC";
	size_t len;
	size_t written;
	size_t i;
	int n;
	int last;

	for (i = 0; i < sizeof(msg); i++)
	{
		msg[i] = (uint8_t)(i * 53 + 5);
	}
	memcpy(key, msg, sizeof(key));
	memcpy(iv, msg + 16, sizeof(iv));
	memcpy(savedIv, iv, sizeof(iv));
	for (len = 0; len <= sizeof(msg); len += 16)
	{
		cipher = EVP_CIPHER_CTX_new();
		assert(cipher);
		assert(EVP_EncryptInit_ex(cipher, EVP_aes_128_cbc(), nullptr, key, iv));
		assert(EVP_CIPHER_CTX_set_padding(cipher, 0));
		assert(EVP_EncryptUpdate(cipher, expected, &n, msg, len));
		assert(EVP_EncryptFinal_ex(cipher, expected + n, &last));
		EVP_CIPHER_CTX_free(cipher);
		memset(data, 0xa5, sizeof(data));
		memcpy(data + 1, msg, len);
		assert(s_Funcs.AesEncrypt(key, iv, data + 1, len) == 0);
		assert(memcmp(data + 1, expected, len) == 0);
		assert(s_Funcs.AesDecrypt(key, iv, data + 1, len) == 0);
		assert(memcmp(data + 1, msg, len) == 0);
		assert(memcmp(iv, savedIv, sizeof(iv)) == 0);
		assert(data[0] == 0xa5 && data[len + 1] == 0xa5);
	}
	assert(s_Funcs.AesEncrypt(key, iv, data, 15) == -1);
	Zero(data, 15);
	assert(s_Funcs.AesDecrypt(key, iv, data, -1) == -1);
	cmac = EVP_MAC_fetch(nullptr, "CMAC", nullptr);
	assert(cmac);
	params[0] = OSSL_PARAM_construct_utf8_string(OSSL_MAC_PARAM_CIPHER, name, 0);
	params[1] = OSSL_PARAM_construct_end();
	for (len = 0; len < 66; len++)
	{
		mac = EVP_MAC_CTX_new(cmac);
		assert(mac);
		assert(EVP_MAC_init(mac, key, 16, params));
		assert(EVP_MAC_update(mac, msg, len));
		assert(EVP_MAC_final(mac, expected, &written, 16));
		EVP_MAC_CTX_free(mac);
		memset(tag, 0xa5, sizeof(tag));
		assert(s_Funcs.Omac(key, msg, len, tag + 1) == 0);
		assert(memcmp(tag + 1, expected, 16) == 0);
		cipher = EVP_CIPHER_CTX_new();
		assert(EVP_EncryptInit_ex(cipher, EVP_aes_128_gcm(), nullptr, key, iv));
		assert(EVP_EncryptUpdate(cipher, nullptr, &n, msg, len));
		assert(EVP_EncryptFinal_ex(cipher, expected, &n));
		assert(EVP_CIPHER_CTX_ctrl(cipher, EVP_CTRL_AEAD_GET_TAG, 16, expected));
		EVP_CIPHER_CTX_free(cipher);
		assert(s_Funcs.Gmac(key, 16, iv, 12, msg, len, tag + 1) == 0);
		assert(memcmp(tag + 1, expected, 16) == 0);
		assert(tag[0] == 0xa5 && tag[17] == 0xa5);
	}
	EVP_MAC_free(cmac);
	assert(s_Funcs.Gmac(key, 32, iv, 12, nullptr, 0, tag + 1) == -1);
	Zero(tag + 1, 16);
	assert(s_Funcs.Gmac(key, 16, iv, 16, nullptr, 0, tag + 1) == -1);
}

static void CcmpTests(void)
{
	// Explicit expected AAD for management, data, and QoS+Addr4+HT-Control.
	// Retry/power/more-data, sequence number and QoS policy bits are masked.
	const uint8_t fcs[][2] = {{0xd0, 0x38}, {0x08, 0x39}, {0x88, 0xbb}};
	const uint8_t aads[][30] = {
		{0xd0,0x40,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,6,0},
		{0x08,0x41,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,6,0},
		{0x88,0x43,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,6,0,24,25,26,27,28,29,5,0}
	};
	const size_t hdrLengths[] = {24, 24, 36};
	const size_t aadLengths[] = {22, 22, 30};
	const size_t lengths[] = {0, 1, 15, 16, 17, 31, 128, 1500};
	uint8_t key[16] = {};
	uint8_t pn[] = {1, 2, 3, 4, 5, 6};
	uint8_t nonce[] = {0,10,11,12,13,14,15,1,2,3,4,5,6};
	uint8_t ccmp[] = {6,5,0,0x20,4,3,2,1};
	uint8_t frame[1600];
	uint8_t expected[1600];
	uint8_t *encrypted;
	uint8_t *plain;
	size_t outLen;
	size_t plainLen;
	size_t hdrLen;
	size_t len;
	size_t i;
	size_t kind;
	size_t l;
	int keyId;
	int n;
	EVP_CIPHER_CTX *ctx;

	for (kind = 0; kind < 3; kind++)
	{
		hdrLen = hdrLengths[kind];
		for (l = 0; l < sizeof(lengths) / sizeof(lengths[0]); l++)
		{
			len = lengths[l];
			for (i = 0; i < sizeof(frame); i++)
			{
				frame[i] = (uint8_t)i;
			}
			memcpy(frame, fcs[kind], 2);
			if (kind == 2)
			{
				frame[30] = 0xf5;
				frame[31] = 0xff;
			}
			nonce[0] = kind == 0 ? 0x10 : kind == 1 ? 0 : 5;
			memset(frame + hdrLen, 0xdd, 8);
			ctx = EVP_CIPHER_CTX_new();
			assert(ctx);
			assert(EVP_EncryptInit_ex(ctx, EVP_aes_128_ccm(), nullptr, nullptr, nullptr));
			assert(EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_AEAD_SET_IVLEN, sizeof(nonce), nullptr));
			assert(EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_AEAD_SET_TAG, 8, nullptr));
			assert(EVP_EncryptInit_ex(ctx, nullptr, nullptr, key, nonce));
			assert(EVP_EncryptUpdate(ctx, nullptr, &n, nullptr, len));
			assert(EVP_EncryptUpdate(ctx, nullptr, &n, aads[kind], aadLengths[kind]));
			assert(EVP_EncryptUpdate(ctx, expected, &n, frame + hdrLen + 8, len));
			assert(EVP_EncryptFinal_ex(ctx, expected + n, &n));
			assert(EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_AEAD_GET_TAG, 8, expected + len));
			EVP_CIPHER_CTX_free(ctx);
			for (keyId = 0; keyId < 4; keyId++)
			{
				outLen = 999;
				encrypted = s_Funcs.CcmpEncrypt(key, frame, hdrLen + len, hdrLen, pn, keyId, &outLen);
				assert(encrypted && outLen == hdrLen + len + 16);
				assert(encrypted[1] == (frame[1] | 0x40));
				assert(memcmp(encrypted + 2, frame + 2, hdrLen - 2) == 0);
				ccmp[3] = 0x20 | (keyId << 6);
				assert(memcmp(encrypted + hdrLen, ccmp, 8) == 0);
				assert(memcmp(encrypted + hdrLen + 8, expected, len + 8) == 0);
				plain = s_Funcs.CcmpDecrypt(key, encrypted, encrypted + hdrLen, len + 16, &plainLen, false);
				assert(plain && plainLen == len);
				assert(memcmp(plain, frame + hdrLen + 8, len) == 0);
				Release(plain);
				encrypted[outLen - 1] ^= 1;
				s_CheckWipe = true;
				assert(!s_Funcs.CcmpDecrypt(key, encrypted, encrypted + hdrLen, len + 16, &plainLen, false));
				assert(plainLen == 0);
				s_CheckWipe = false;
				encrypted[outLen - 1] ^= 1;
				assert(!s_Funcs.CcmpDecrypt(key, encrypted, encrypted + hdrLen, len + 16, &plainLen, true));
				assert(plainLen == 0);
				s_NoMemory = true;
				assert(!s_Funcs.CcmpDecrypt(key, encrypted, encrypted + hdrLen, len + 16, &plainLen, false));
				s_NoMemory = false;
				Release(encrypted);
			}
		}
	}
	outLen = 1;
	assert(!s_Funcs.CcmpEncrypt(key, frame, 12, 24, pn, 0, &outLen) && outLen == 0);
	assert(!s_Funcs.CcmpEncrypt(key, frame, 40, 24, pn, 0, &outLen));
	assert(!s_Funcs.CcmpEncrypt(key, frame, 40, 36, pn, 4, &outLen));
	s_NoMemory = true;
	assert(!s_Funcs.CcmpEncrypt(key, frame, 40, 36, pn, 0, &outLen));
	s_NoMemory = false;
	assert(s_Allocations == s_Frees);
}

static void FailureTests(void)
{
	uint8_t data[80] = {};
	uint8_t out[34];
	const uint8_t *parts[] = {data};
	size_t len[] = {sizeof(data)};
	int signedLen[] = {sizeof(data)};
	size_t resultLen;
	uint8_t *encrypted;

	memset(out, 0xa5, sizeof(out));
	s_Isr = true;
	assert(s_Funcs.Sha256(1, parts, len, out + 1) == -1);
	Zero(out + 1, 32);
	Esp32WifiCryptoShutdown();
	s_Isr = false;
	assert(s_Funcs.Sha256(1, parts, len, out + 1) == 0);
#ifdef WIFI_CRYPTO_C6_MODEL
	WifiCryptoTestTimeout(false, true);
	assert(s_Funcs.Sha256(1, parts, len, out + 1) == -1);
	Zero(out + 1, 32);
	assert(s_Funcs.HmacSha256(data, 80, 1, parts, signedLen, out + 1) == -1);
	Zero(out + 1, 32);
	WifiCryptoTestTimeout(true, false);
	assert(s_Funcs.AesEncrypt(data, data, out + 1, 16) == -1);
	Zero(out + 1, 16);
	assert(s_Funcs.Omac(data, data, 16, out + 1) == -1);
	Zero(out + 1, 16);
	assert(s_Funcs.Gmac(data, 16, data, 12, data, 16, out + 1) == -1);
	Zero(out + 1, 16);
	s_CheckWipe = true;
	assert(!s_Funcs.CcmpEncrypt(data, data, 40, 24, data, 0, &resultLen));
	assert(resultLen == 0);
	s_CheckWipe = false;
	WifiCryptoTestTimeout(false, false);
	encrypted = s_Funcs.CcmpEncrypt(data, data, 40, 24, data, 0, &resultLen);
	assert(encrypted);
	WifiCryptoTestTimeout(true, false);
	s_CheckWipe = true;
	assert(!s_Funcs.CcmpDecrypt(data, encrypted, encrypted + 24, resultLen - 24, &resultLen, false));
	assert(resultLen == 0);
	s_CheckWipe = false;
	Release(encrypted);
	WifiCryptoTestTimeout(false, false);
#else
	(void)signedLen;
	(void)resultLen;
	(void)encrypted;
#endif
	assert(out[0] == 0xa5 && out[33] == 0xa5);
	Esp32WifiCryptoShutdown();
	assert(s_Funcs.Pbkdf2Sha1("password", "IEEE", 4, 4096, out + 1, 32) == -1);
	Zero(out + 1, 32);
	assert(s_Funcs.AesEncrypt(data, data, out + 1, 16) == -1);
	assert(s_Allocations == s_Frees);
	assert(Esp32WifiCryptoInit(&s_Funcs, &s_Osi));
	assert(s_Funcs.Sha256(1, parts, len, out + 1) == 0);
	Esp32WifiCryptoShutdown();
}

int main()
{
	s_Osi._malloc = Allocate;
	s_Osi._free = Release;
	s_Osi._is_from_isr = Isr;
	assert(!Esp32WifiCryptoInit(nullptr, &s_Osi));
	assert(!Esp32WifiCryptoInit(&s_Funcs, nullptr));
	s_Isr = true;
	assert(!Esp32WifiCryptoInit(&s_Funcs, &s_Osi));
	s_Isr = false;
	assert(Esp32WifiCryptoInit(&s_Funcs, &s_Osi));
	assert(!Esp32WifiCryptoInit(&s_Funcs, &s_Osi));
	assert(s_Funcs.Size == sizeof(s_Funcs) && s_Funcs.Version == 1);
	HashTests();
	PbkdfTests();
	AesTests();
	CcmpTests();
	FailureTests();
	printf("Wi-Fi crypto: nine callbacks, OpenSSL vectors, frame layouts, failure wiping and pool ownership PASS (%u allocations)\n", s_Allocations);
	return 0;
}
