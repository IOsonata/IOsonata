/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Actual CryptoRngEsp32Radio (RISCV/Espressif/src/crypto_rng_esp32radio.cpp)
 * with the PHY state and the radio sampler as host substitutes.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "crypto_rng_esp32radio.h"
#include "phy_esp32.h"
#include "wifi_osi_esp32c6.h"

static bool s_PhyRunning;
static int s_RandomResult;
static unsigned s_RandomCalls;
static size_t s_RandomLen;

bool Esp32PhyRunning(void)
{
	return s_PhyRunning;
}

int Esp32WifiRandom(uint8_t *pData, size_t Size)
{
	s_RandomCalls++;
	s_RandomLen = Size;
	for (size_t i = 0; i < Size; i++)
	{
		pData[i] = (uint8_t)(0x5A + i);
	}
	return s_RandomResult;
}

void CryptoSecureWipe(void *pData, size_t Len)
{
	volatile uint8_t *p = (volatile uint8_t *)pData;

	while (Len--)
	{
		*p++ = 0;
	}
}

static bool Zero(const uint8_t *pData, size_t Len)
{
	for (size_t i = 0; i < Len; i++)
	{
		if (pData[i])
		{
			return false;
		}
	}
	return true;
}

int main()
{
	CryptoRngEsp32Radio *rng = CryptoRngEsp32RadioInstance();
	uint8_t buf[16];

	assert(rng && rng == CryptoRngEsp32RadioInstance() && rng->Valid());

	// PHY off: no RF entropy, no sampling, buffer wiped
	memset(buf, 0xA5, sizeof(buf));
	assert(!rng->IsSecure());
	assert(rng->Random(buf, 8) == CRYPTO_STATUS_FAIL);
	assert(Zero(buf, 8) && buf[8] == 0xA5 && s_RandomCalls == 0);

	// PHY running: bytes of the sampler
	s_PhyRunning = true;
	assert(rng->IsSecure());
	memset(buf, 0xA5, sizeof(buf));
	assert(rng->Random(buf, 8) == CRYPTO_STATUS_OK);
	assert(s_RandomCalls == 1 && s_RandomLen == 8);
	for (size_t i = 0; i < 8; i++)
	{
		assert(buf[i] == (uint8_t)(0x5A + i));
	}
	assert(buf[8] == 0xA5);

	// No bytes asked, or no buffer
	assert(rng->Random(buf, 0) == CRYPTO_STATUS_OK && s_RandomCalls == 1);
	assert(rng->Random(nullptr, 4) == CRYPTO_STATUS_FAIL && s_RandomCalls == 1);

	// A sampler error is a failure with the buffer wiped
	s_RandomResult = -1;
	assert(rng->Random(buf, 8) == CRYPTO_STATUS_FAIL && Zero(buf, 8));
	s_RandomResult = 0;

	// Disabled: refused while the PHY runs; Reset enables it again
	rng->Disable();
	assert(!rng->IsSecure());
	memset(buf, 0xA5, sizeof(buf));
	assert(rng->Random(buf, 8) == CRYPTO_STATUS_FAIL && Zero(buf, 8));
	rng->Reset();
	assert(rng->IsSecure() && rng->Random(buf, 4) == CRYPTO_STATUS_OK);

	// The PHY stopping ends it again
	s_PhyRunning = false;
	assert(!rng->IsSecure() && rng->Random(buf, 4) == CRYPTO_STATUS_FAIL && Zero(buf, 4));

	puts("ESP32 radio RNG: PHY state, sampler bytes, failures, Disable and Reset PASS");
	return 0;
}
