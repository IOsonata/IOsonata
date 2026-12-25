/**-------------------------------------------------------------------------
@file	crypto_rng_esp32radio.h

@brief	ESP32 radio random bytes on the RngEngine facet.

The radio random number sampler gives RF entropy while the PHY runs for
Wi-Fi or Bluetooth LE. The Wi-Fi station takes its key exchange nonces from
the same sampler. No SAR ADC entropy source is turned on, so the radio is
not disturbed. Random() fails while the PHY is off.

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
#ifndef __CRYPTO_RNG_ESP32RADIO_H__
#define __CRYPTO_RNG_ESP32RADIO_H__

#include <stdint.h>
#include <stddef.h>

#include "crypto/icrypto.h"

/** @addtogroup Crypto
  * @{
  */

#ifdef __cplusplus

class CryptoRngEsp32Radio : public RngEngine {
public:
	CryptoRngEsp32Radio() {
		vbValid = false;
	}

	bool Enable() override;
	void Disable() override;
	void Reset() override;

	/// @brief	Random bytes of the radio, from the foreground, as the station.
	///
	/// @return	CRYPTO_STATUS_OK, or CRYPTO_STATUS_FAIL with the buffer wiped
	///			when the engine is disabled or the PHY is off.
	CRYPTO_STATUS Random(uint8_t *pOut, size_t Len) override;

	/// @brief	True while enabled and the PHY runs: the bytes carry RF entropy.
	bool IsSecure() const override;
};

/// @brief	Return the enabled radio RNG. Its bytes are random once Wi-Fi or
///			Bluetooth LE has started the PHY.
CryptoRngEsp32Radio *CryptoRngEsp32RadioInstance(void);

#endif // __cplusplus

/** @} */

#endif // __CRYPTO_RNG_ESP32RADIO_H__
