/**-------------------------------------------------------------------------
@file	isha1.c

@brief	SHA-1 computation

@author	Nguyen Hoan Hoang
@date	Aug. 17, 2014

@license

MIT License

Copyright (c) 2014 I-SYST inc. All rights reserved.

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
#include <stdbool.h>
#include <string.h>

#include "isha1.h"

/*
 * Test cases
 * Data   : null, zero length
 * SHA1   : da39a3ee 5e6b4b0d 3255bfef 95601890 afd80709
 *
 * Data   : "abc"
 * SHA1 : a9993e36 4706816a ba3e2571 7850c26c 9cd0d89d
 *
 * Data   : "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"
 * SHA1 : 84983e44 1c3bd26e baae4aa1 f95129e5 e54670f1
 *
 * Data   : repeat 'a' 1000000 times
 * SHA1 : 34aa973c d4c4daa4 f61eeb2b dbad2731 6534016f
 *
 * Data   : "abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu"
 * SHA1 :  a49b2446 a02c645b f419f995 b6709125 3a04a259
 *
 */

#define K0	0x5a827999
#define K1	0x6ed9eba1
#define K2 	0x8f1bbcdc
#define K3	0xca62c1d6

#define H0	0x67452301
#define H1	0xefcdab89
#define H2	0x98badcfe
#define H3	0x10325476
#define H4	0xc3d2e1f0

#define SHA1_CONTEXT_MAGIC 0x53484131U

static char g_Sha1Digest[SHA1_HEX_SIZE];
static Sha1Context_t g_Sha1Context;
static const char s_Hex[] = "0123456789ABCDEF";

static inline uint32_t ROTL(uint32_t x, uint32_t n)
{
	return (x << n) | (x >> (32 - n));
}

static inline uint32_t CH(uint32_t x, uint32_t y, uint32_t z)
{
	return z ^ (x & (y ^ z));
}

static inline uint32_t MAJ(uint32_t x, uint32_t y, uint32_t z)
{
	return (x & y) | (z & (x | y));
}

static inline uint32_t PAR(uint32_t x, uint32_t y, uint32_t z)
{
	return (x ^ y) ^ z;
}

static void Sha1Compute(uint32_t *W, uint32_t *H)
{
	uint32_t a, b, c, d, e;
	uint32_t T;
	unsigned t;
	unsigned i;

	a = H[0];
	b = H[1];
	c = H[2];
	d = H[3];
	e = H[4];

	for (t = 0; t < 80; t++)
	{
		i = t & 15U;
		if (t > 15)
		{
			// The mirror keeps every lookback at a fixed positive offset.
			W[i] = ROTL(W[i + 13U] ^ W[i + 8U] ^ W[i + 2U] ^ W[i], 1);
			W[i + 16U] = W[i];
		}

		if (t < 20)
		{
			T = CH(b, c, d) + K0;
		}
		else if (t < 40)
		{
			T = PAR(b, c, d) + K1;
		}
		else if (t < 60)
		{
			T = MAJ(b, c, d) + K2;
		}
		else
		{
			T = PAR(b, c, d) + K3;
		}

		T += ROTL(a, 5) + e + W[i];

		e = d;
		d = c;
		c = ROTL(b, 30);
		b = a;
		a = T;
	}

	H[0] = (H[0] + a);
	H[1] = (H[1] + b);
	H[2] = (H[2] + c);
	H[3] = (H[3] + d);
	H[4] = (H[4] + e);
}

static void Sha1Wipe(void *pData, size_t Len)
{
	volatile uint8_t *data = (volatile uint8_t *)pData;

	while (Len > 0U)
	{
		*data++ = 0U;
		Len--;
	}
}

static void Sha1Block(Sha1Context_t *pCtx, const uint8_t *pData)
{
	// Two copies of the 16 live schedule words replace the full 80 words.
	uint32_t words[32];
	volatile uint32_t *wipe = words;
	unsigned i;

	for (i = 0; i < 16U; i++)
	{
		words[i] = ((uint32_t)pData[4U * i] << 24) |
			((uint32_t)pData[4U * i + 1U] << 16) |
			((uint32_t)pData[4U * i + 2U] << 8) | pData[4U * i + 3U];
		words[i + 16U] = words[i];
	}
	Sha1Compute(words, pCtx->State);
	for (i = 0; i < 32U; i += 4U)
	{
		wipe[i] = 0U;
		wipe[i + 1U] = 0U;
		wipe[i + 2U] = 0U;
		wipe[i + 3U] = 0U;
	}
}

void Sha1Init(Sha1Context_t *pCtx)
{
	if (pCtx == NULL)
	{
		return;
	}
	memset(pCtx, 0, sizeof(*pCtx));
	pCtx->State[0] = H0;
	pCtx->State[1] = H1;
	pCtx->State[2] = H2;
	pCtx->State[3] = H3;
	pCtx->State[4] = H4;
	pCtx->Magic = SHA1_CONTEXT_MAGIC;
}

bool Sha1Update(Sha1Context_t *pCtx, const uint8_t *pData, size_t Len)
{
	size_t count;

	if (pCtx == NULL || pCtx->Magic != SHA1_CONTEXT_MAGIC ||
		pCtx->Used >= sizeof(pCtx->Buffer) || (pData == NULL && Len != 0U))
	{
		return false;
	}
	if (Len > UINT64_MAX / 8U - pCtx->Total)
	{
		Sha1Wipe(pCtx, sizeof(*pCtx));
		return false;
	}
	pCtx->Total += Len;
	while (Len > 0U)
	{
		if (pCtx->Used == 0U && Len >= sizeof(pCtx->Buffer))
		{
			Sha1Block(pCtx, pData);
			count = sizeof(pCtx->Buffer);
		}
		else
		{
			count = sizeof(pCtx->Buffer) - pCtx->Used;
			if (count > Len)
			{
				count = Len;
			}
			memcpy(pCtx->Buffer + pCtx->Used, pData, count);
			pCtx->Used += count;
			if (pCtx->Used == sizeof(pCtx->Buffer))
			{
				Sha1Block(pCtx, pCtx->Buffer);
				pCtx->Used = 0U;
			}
		}
		pData += count;
		Len -= count;
	}
	return true;
}

bool Sha1Final(Sha1Context_t *pCtx, uint8_t Digest[SHA1_DIGEST_SIZE])
{
	uint64_t bits;
	unsigned i;

	if (pCtx == NULL || pCtx->Magic != SHA1_CONTEXT_MAGIC ||
		pCtx->Used >= sizeof(pCtx->Buffer) || Digest == NULL)
	{
		return false;
	}
	bits = pCtx->Total * 8U;
	pCtx->Buffer[pCtx->Used++] = 0x80U;
	if (pCtx->Used > 56U)
	{
		memset(pCtx->Buffer + pCtx->Used, 0, sizeof(pCtx->Buffer) - pCtx->Used);
		Sha1Block(pCtx, pCtx->Buffer);
		pCtx->Used = 0U;
	}
	memset(pCtx->Buffer + pCtx->Used, 0, 56U - pCtx->Used);
	for (i = 0; i < 8U; i++)
	{
		pCtx->Buffer[63U - i] = (uint8_t)(bits >> (8U * i));
	}
	Sha1Block(pCtx, pCtx->Buffer);
	for (i = 0; i < SHA1_DIGEST_SIZE; i++)
	{
		Digest[i] = (uint8_t)(pCtx->State[i / 4U] >> (24U - 8U * (i % 4U)));
	}
	Sha1Wipe(pCtx, sizeof(*pCtx));
	return true;
}

char *Sha1(uint8_t *pData, int DataLen, bool bLast, char *pRes)
{
	uint8_t digest[SHA1_DIGEST_SIZE];
	char *result = pRes ? pRes : g_Sha1Digest;
	unsigned i;

	if (DataLen < 0 || (pData == NULL && DataLen != 0))
	{
		Sha1Wipe(&g_Sha1Context, sizeof(g_Sha1Context));
		return NULL;
	}
	if (g_Sha1Context.Magic != SHA1_CONTEXT_MAGIC)
	{
		Sha1Init(&g_Sha1Context);
	}
	if (!Sha1Update(&g_Sha1Context, pData, (size_t)DataLen))
	{
		Sha1Wipe(&g_Sha1Context, sizeof(g_Sha1Context));
		return NULL;
	}
	if (!bLast)
	{
		return NULL;
	}
	if (!Sha1Final(&g_Sha1Context, digest))
	{
		return NULL;
	}
	for (i = 0; i < sizeof(digest); i++)
	{
		result[2U * i] = s_Hex[digest[i] >> 4];
		result[2U * i + 1U] = s_Hex[digest[i] & 15U];
	}
	result[SHA1_HEX_SIZE - 1U] = '\0';
	Sha1Wipe(digest, sizeof(digest));
	return result;
}
