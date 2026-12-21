/**-------------------------------------------------------------------------
@file	crypto_softsha1.h

@brief	Software SHA-1 hash and HMAC engines.

		Raw digests and caller-owned streaming contexts for crypto consumers.
		The standalone Sha1() hexadecimal download API remains independent.

@author	Hoang Nguyen Hoan
@date	Dec. 19, 2026

@license

MIT License

Copyright (c) 2026, I-SYST, all rights reserved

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
#ifndef __CRYPTO_SOFTSHA1_H__
#define __CRYPTO_SOFTSHA1_H__

#include "crypto/icrypto.h"

/** @addtogroup Crypto
  * @{
  */

/// Software SHA-1 through HashEngine. Contexts belong to the caller; independent
/// streams and the standalone Sha1() download stream can be interleaved.
class CryptoSoftSha1Hash : public HashEngine {
public:
	CryptoSoftSha1Hash() { vbValid = false; }
	bool Enable() override
	{
		vbValid = true;
		return true;
	}
	void Disable() override {}
	void Reset() override {}
	int SelfTest() override;

	/// Write 20 raw digest bytes. NULL input is allowed for zero length.
	CRYPTO_STATUS Hash(CRYPTO_HASH_ALG Alg, const uint8_t *pMsg,
					   size_t Len, uint8_t *pDigest) override;
	size_t HashCtxSize() const override;
	size_t HashCtxAlign() const override;
	CRYPTO_STATUS HashInit(CRYPTO_HASH_ALG Alg, void *pHashCtx) override;
	CRYPTO_STATUS HashUpdate(void *pHashCtx, const uint8_t *pMsg,
							 size_t Len) override;
	/// Emit 20 bytes and invalidate/wipe the context. Output must be separate
	/// from context storage.
	CRYPTO_STATUS HashFinal(void *pHashCtx, uint8_t *pDigest) override;
};

/// SHA-1 and HMAC-SHA-1. Both CRYPTO_MAC_HMAC_SHA1 and the legacy
/// CRYPTO_MAC_HMAC selector select HMAC-SHA-1 on this concrete engine.
/// HMAC uses the virtual streaming methods, as in CryptoSoftSha256.
class CryptoSoftSha1 : public CryptoSoftSha1Hash, virtual public MacEngine {
public:
	int SelfTest() override;
	CRYPTO_STATUS Mac(CRYPTO_MAC_ALG Alg, const CryptoKey &Key,
					  const uint8_t *pMsg, size_t Len,
					  uint8_t *pMac, size_t MacLen) override;
};

/// HMAC-SHA-1 over a synchronous SHA-1 HashEngine. MacLen may be 1..20 bytes.
CRYPTO_STATUS CryptoHmacSha1(HashEngine *pHash, CRYPTO_MAC_ALG Alg,
	const CryptoKey &Key, const uint8_t *pMsg, size_t Len,
	uint8_t *pMac, size_t MacLen);

/** @} */

#endif // __CRYPTO_SOFTSHA1_H__
