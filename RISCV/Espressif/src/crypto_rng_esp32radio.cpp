/**-------------------------------------------------------------------------
@file	crypto_rng_esp32radio.cpp

@brief	ESP32 radio random bytes on the RngEngine facet.

Bytes come from Esp32WifiRandom(), the sampler of the Wi-Fi station, and only
while the PHY runs.

@author	Hoang Nguyen Hoan
@date	Dec. 25, 2026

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
#include "crypto_rng_esp32radio.h"
#include "phy_esp32.h"
#include "wifi_osi_esp32c6.h"

bool CryptoRngEsp32Radio::Enable()
{
	vbValid = true;

	return true;
}

void CryptoRngEsp32Radio::Disable()
{
	vbValid = false;
}

void CryptoRngEsp32Radio::Reset()
{
	vbValid = true;
}

CRYPTO_STATUS CryptoRngEsp32Radio::Random(uint8_t *pOut, size_t Len)
{
	if (Len == 0U)
	{
		return CRYPTO_STATUS_OK;
	}
	if (pOut == nullptr)
	{
		return CRYPTO_STATUS_FAIL;
	}
	// Without the PHY the sampler gives no RF entropy
	if (!IsSecure() || Esp32WifiRandom(pOut, Len) != 0)
	{
		CryptoSecureWipe(pOut, Len);

		return CRYPTO_STATUS_FAIL;
	}

	return CRYPTO_STATUS_OK;
}

bool CryptoRngEsp32Radio::IsSecure() const
{
	return vbValid && Esp32PhyRunning();
}

CryptoRngEsp32Radio *CryptoRngEsp32RadioInstance(void)
{
	static CryptoRngEsp32Radio s_Instance;
	static bool s_Initialized = false;

	if (!s_Initialized)
	{
		s_Initialized = s_Instance.Enable();
	}

	return &s_Instance;
}
