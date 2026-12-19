/**-------------------------------------------------------------------------
@file	esp_model.cpp

@brief	Host test support: esp model.

@license

MIT License

Copyright (c) 2019 I-SYST inc. All rights reserved.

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

#include "esp_model.h"
#include "esp32xx.h"
#include "crypto/crypto.h"
#define OPENSSL_SUPPRESS_DEPRECATED
#include <openssl/evp.h>
#include <openssl/sha.h>
#include <assert.h>
#include <string.h>
#include <stdio.h>

static EspReg s_Registers[128];
static uint32_t s_Values[128];
static unsigned s_Count, s_Blocks;
static bool s_Timeout, s_ShaTimeout;
static unsigned s_ShaBlocks;

EspReg &EspRegister(uintptr_t address)
{
	for (unsigned i = 0; i < s_Count; i++) {
		if (s_Registers[i].address == address)
			return s_Registers[i];
	}
	assert(s_Count < 128);
	s_Registers[s_Count].address = address;
	return s_Registers[s_Count++];
}
EspReg::operator uint32_t() const
{
	if (address == ESP32_SHA_BASE + 0x18)
		return s_ShaTimeout ? 1U : 0U;
	if (address == ESP32_AES_BASE + 0x4C)
		return s_Timeout ? 1U : 0U;
	return s_Values[this - s_Registers];
}
EspReg &EspReg::operator=(uint32_t value)
{
	s_Values[this - s_Registers] = value;
	if ((address == ESP32_SHA_BASE + 0x10 || address == ESP32_SHA_BASE + 0x14) && value == 1) {
		SHA256_CTX ctx;
		uint8_t block[64];
		assert(EspRegister(ESP32_SHA_BASE) == 2);
		assert(SHA256_Init(&ctx) == 1);
		for (unsigned i = 0; i < 8; i++) {
			if (address == ESP32_SHA_BASE + 0x14)
				ctx.h[i] = __builtin_bswap32(EspRegister(ESP32_SHA_BASE + 0x40 + i*4));
		}
		for (unsigned i = 0; i < 16; i++) {
			uint32_t word = EspRegister(ESP32_SHA_BASE + 0x80 + i*4);
			memcpy(block + i*4, &word, 4);
		}
		SHA256_Transform(&ctx, block);
		for (unsigned i = 0; i < 8; i++)
			EspRegister(ESP32_SHA_BASE + 0x40 + i*4) = __builtin_bswap32(ctx.h[i]);
		s_ShaBlocks++;
	}
	if (address == ESP32_AES_BASE + 0x48 && value == 1) {
		uint8_t key[32] = {}, input[16], output[32];
		uint32_t mode = EspRegister(ESP32_AES_BASE + 0x40);
		int n = 0, final = 0;
#if defined(ESP32C3)
		assert((EspRegister(ESP32_SYSTEM_BASE + 0x14) & 2U) != 0);
		assert((EspRegister(ESP32_SYSTEM_BASE + 0x1C) & 18U) == 0);
#else
		assert((EspRegister(ESP32_PCR_BASE + 0xC8) & 3U) == 1);
		assert((EspRegister(ESP32_PCR_BASE + 0xE0) & 2U) == 0);
#endif
		assert(EspRegister(ESP32_AES_BASE + 0x44) == 0);
		assert(EspRegister(ESP32_AES_BASE + 0x90) == 0);
		for (unsigned i = 0; i < ((mode & 2U) ? 32U : 16U); i += 4) {
			uint32_t word = EspRegister(ESP32_AES_BASE + i);
			memcpy(key + i, &word, 4);
		}
		for (unsigned i = 0; i < 16; i += 4) {
			uint32_t word = EspRegister(ESP32_AES_BASE + 0x20 + i);
			memcpy(input + i, &word, 4);
		}
		EVP_CIPHER_CTX *ctx = EVP_CIPHER_CTX_new();
		assert(ctx);
		assert(EVP_CipherInit_ex(ctx, (mode & 2) ? EVP_aes_256_ecb() : EVP_aes_128_ecb(),
			nullptr, key, nullptr, (mode & 4) == 0) == 1);
		assert(EVP_CIPHER_CTX_set_padding(ctx, 0) == 1);
		assert(EVP_CipherUpdate(ctx, output, &n, input, 16) == 1);
		assert(EVP_CipherFinal_ex(ctx, output + n, &final) == 1);
		EVP_CIPHER_CTX_free(ctx);
		for (unsigned i = 0; i < 16; i += 4) {
			uint32_t word;
			memcpy(&word, output + i, 4);
			EspRegister(ESP32_AES_BASE + 0x30 + i) = word;
		}
		s_Blocks++;
	}
	return *this;
}
extern int CryptoEngineTest();
int main()
{
	Crypto crypto;
	uint8_t key[16] = {}, input[16] = {}, output[18];
	CryptoKey k = {};
	unsigned shaBlocks;
	assert(CryptoEngineTest() == 0);
	assert(s_Blocks > 1000);
	assert(crypto.Init());
	k.Type = CRYPTO_KEY_AES_128;
	k.Loc = CRYPTO_KEY_LOC_PLAIN;
	k.Usage = CRYPTO_KEY_USE_ENCRYPT;
	k.Plain.pData = key;
	k.Plain.Len = sizeof(key);
	memset(output, 0xA5, sizeof(output));
	s_Timeout = true;
	assert(crypto.Cipher(CRYPTO_CIPHER_ECB, 1, k, nullptr, 0, input, 16, output+1) == CRYPTO_STATUS_FAIL);
	for (unsigned i = 1; i < 17; i++)
		assert(output[i] == 0);
	assert(output[0] == 0xA5 && output[17] == 0xA5);
	for (unsigned i = 0; i < 16; i++)
		assert(EspRegister(ESP32_AES_BASE + i*4) == 0);
	s_Timeout = false;
	assert(crypto.Cipher(CRYPTO_CIPHER_ECB, 1, k, nullptr, 0, input, 16, output+1) == CRYPTO_STATUS_OK);
	alignas(CRYPTO_HASHCTX_ALIGN_MAX) uint8_t a[CRYPTO_HASHCTX_MAX], b[CRYPTO_HASHCTX_MAX];
	uint8_t msg[193], digest[34], expected[32];
	for (unsigned i = 0; i < sizeof(msg); i++)
		msg[i] = i;
	assert(s_ShaBlocks > 1000);
	assert(crypto.HashInit(CRYPTO_HASH_SHA256, a) == CRYPTO_STATUS_OK);
	assert(crypto.HashInit(CRYPTO_HASH_SHA256, b) == CRYPTO_STATUS_OK);
	for (unsigned i = 0; i < sizeof(msg); i++) {
		assert(crypto.HashUpdate(a, msg+i, 1) == CRYPTO_STATUS_OK);
		assert(crypto.HashUpdate(b, msg+i, 1) == CRYPTO_STATUS_OK);
	}
	SHA256(msg, sizeof(msg), expected);
	assert(crypto.HashFinal(a, digest) == CRYPTO_STATUS_OK);
	assert(memcmp(digest, expected, 32) == 0);
	assert(crypto.HashFinal(b, digest) == CRYPTO_STATUS_OK);
	assert(memcmp(digest, expected, 32) == 0);
	memset(digest, 0xA5, sizeof(digest));
	s_ShaTimeout = true;
	assert(crypto.Hash(CRYPTO_HASH_SHA256, msg, sizeof(msg), digest+1) == CRYPTO_STATUS_FAIL);
	for (unsigned i = 1; i <= 32; i++)
		assert(digest[i] == 0);
	assert(digest[0] == 0xA5 && digest[33] == 0xA5);
	// SHA-1 selection does not access the hardware SHA-256 path.
	shaBlocks = s_ShaBlocks;
	assert(crypto.Hash(CRYPTO_HASH_SHA1, msg, sizeof(msg), digest) == CRYPTO_STATUS_OK);
	SHA1(msg, sizeof(msg), expected);
	assert(memcmp(digest, expected, 20) == 0);
	assert(s_ShaBlocks == shaBlocks);
	s_ShaTimeout = false;
	SHA256(msg, sizeof(msg), expected);
	assert(crypto.Hash(CRYPTO_HASH_SHA256, msg, sizeof(msg), digest) == CRYPTO_STATUS_OK);
	assert(memcmp(digest, expected, 32) == 0);
	printf("SHA register model: %u blocks; interleaved streaming and timeout passed\n", s_ShaBlocks);
	printf("ESP register model: %u AES blocks; timeout/output bounds and cleanup passed\n", s_Blocks);
}
