/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Test-only provider: production software AES modes and fixed test entropy.
 * This checks application behavior, not the MCU provider or entropy source.
 */
#ifndef __WIFI_DEMO_TEST_CRYPTO_H__
#define __WIFI_DEMO_TEST_CRYPTO_H__
#include <string.h>
#include "crypto/icrypto.h"
#include "crypto/crypto_softaes.h"
class Crypto : public CryptoSoftAes, public RngEngine
{
public:
	bool Init() { return Enable(); }
	bool Enable() override { return CryptoSoftAes::Enable(); }
	void Disable() override { CryptoSoftAes::Disable(); }
	void Reset() override { CryptoSoftAes::Reset(); }
	CRYPTO_STATUS Random(uint8_t *pOut, size_t Len) override
	{
		memset(pOut, 42, Len);
		return CRYPTO_STATUS_OK;
	}
};
#endif
