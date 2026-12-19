/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Test-only stand-in for the target Crypto device. No entropy is tested here.
 */
#ifndef __WIFI_DEMO_TEST_CRYPTO_H__
#define __WIFI_DEMO_TEST_CRYPTO_H__
#include <string.h>
#include "crypto/icrypto.h"
class Crypto : public RngEngine
{
public:
	bool Enable() override { return true; }
	void Disable() override {}
	void Reset() override {}
	CRYPTO_STATUS Random(uint8_t *pOut, size_t Len) override
	{
		memset(pOut, 42, Len);
		return CRYPTO_STATUS_OK;
	}
};
#endif
