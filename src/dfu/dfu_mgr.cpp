/**-------------------------------------------------------------------------
@file	dfu_mgr.cpp

@brief	DFU manager: the one API every DFU protocol uses. See dfu_mgr.h.

@author	Hoang Nguyen Hoan
@date	Sep. 21, 2026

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
#include <string.h>

#include "crc.h"
#include "dfu_nordic_stage.h"

/** @addtogroup DFU
  * @{
  */

// Where a manifest waits: where the writer builds the record, header first,
// TLVs after it, so in direct mode it is already in place.
static inline uint8_t *DfuMgrBody(void)
{
	return DfuRecBody() + sizeof(DfuRecInfo_t);
}

// An image seen through its manifest alone: header and TLVs, no payload.
typedef struct {
	const uint8_t *p;
	uint32_t HdrSize;
	uint32_t ImgSize;
	uint32_t TlvLen;
} DfuMgrMan_t;

static bool DfuMgrManRead(void *pCtx, uint32_t Off, void *pBuf, uint32_t Len)
{
	const DfuMgrMan_t *m = (const DfuMgrMan_t *)pCtx;

	if (Off <= m->HdrSize && Len <= m->HdrSize - Off)
	{
		memcpy(pBuf, m->p + Off, Len);
		return true;
	}

	uint32_t t = m->HdrSize + m->ImgSize;

	if (Off >= t && Off - t <= m->TlvLen && Len <= m->TlvLen - (Off - t))
	{
		memcpy(pBuf, m->p + m->HdrSize + (Off - t), Len);
		return true;
	}

	// The payload is not there yet.
	return false;
}

DfuMgr::DfuMgr()
{
	memset(&vCfg, 0, sizeof(vCfg));
	memset(&vLay, 0, sizeof(vLay));
	memset(&vCurVer, 0, sizeof(vCurVer));
	memset(vSha, 0, sizeof(vSha));
	vbInit = false;
	vState = DFU_MGR_STATE_IDLE;
	vbManifest = false;
	vOff = 0;
	vLen = 0;
	vCrc = 0;
	vHdrSize = 0;
	vTlvLen = 0;
	vCurCnt = 0;
}

bool DfuMgr::Init(const DfuMgrCfg_t &Cfg)
{
	vbInit = false;
	return DfuLayoutGet(&vLay) && InitStore(Cfg);
}

bool DfuMgr::InitExternal(const DfuMgrCfg_t &Cfg)
{
	vbInit = false;
	if (Cfg.bDirect || !DfuLayoutGet(&vLay) ||
		!DfuExternalLayout(vLay, Cfg.pStore))
	{
		return false;
	}
	return InitStore(Cfg);
}

bool DfuMgr::InitStore(const DfuMgrCfg_t &Cfg)
{
	DfuImgInfo_t info;
	bool keys = Cfg.pBoot != nullptr && Cfg.pBoot->NbKey > 0;
	int res;

	vbInit = false;
	vState = DFU_MGR_STATE_IDLE;

	if (Cfg.pStore == nullptr || Cfg.pHash == nullptr)
	{
		return false;
	}
	// Direct mode puts an image in place with nothing after it to check the
	// signature, so it is checked here or not at all.
	if (Cfg.bDirect && (keys == false || Cfg.pBoot->pHash == nullptr ||
						Cfg.pBoot->pSign == nullptr || Cfg.pBoot->pKey == nullptr))
	{
		return false;
	}
	if (vWr.Init(vLay, Cfg.pStore, Cfg.bDirect) == false)
	{
		return false;
	}

	vCfg = Cfg;

	memset(&vCurVer, 0, sizeof(vCurVer));
	res = keys ? DfuSlot0Verify(vLay, *Cfg.pBoot, &info) : DfuSlot0Parse(vLay, &info);
	if (res == DFU_IMG_ERR_CRYPTO)
	{
		return false;
	}
	if (res == DFU_IMG_OK)
	{
		vCurVer = info.Hdr.Ver;
	}
	if (res == DFU_IMG_OK && keys)
	{
		if (info.SecCnt > vCurCnt)
		{
			vCurCnt = info.SecCnt;
		}
		// Provisioned in place: persist the verified floor before recovery
		// can erase its only record.
		if (Cfg.bDirect && DfuSecCntRaise(vLay, vCurCnt) != DFU_IMG_OK)
		{
			return false;
		}
	}

	vbInit = true;

	return true;
}

int DfuMgr::CheckCounter(uint32_t Counter) const
{
	if (Counter < vCurCnt || Counter < DfuSecCntStored(vLay))
	{
		return DFU_IMG_ERR_SECCNT;
	}
	return DFU_IMG_OK;
}

int DfuMgr::BeginManifest(const uint8_t *pMan, uint32_t Len)
{
	Abort();

	if (vbInit == false)
	{
		return DFU_MGR_ERR_STATE;
	}
	if (pMan == nullptr || Len < sizeof(DfuImgHdr_t) ||
		Len > DFU_MGR_MANIFEST_MAX)
	{
		return DFU_MGR_ERR_LEN;
	}

	DfuImgHdr_t h;

	memcpy(&h, pMan, sizeof(h));
	if (h.Magic != DFU_IMG_MAGIC)
	{
		return DFU_IMG_ERR_MAGIC;
	}
	if (h.HdrSize < sizeof(DfuImgHdr_t) || h.HdrSize > DFU_IMG_HDR_MAX ||
		h.HdrSize >= Len)
	{
		return DFU_IMG_ERR_HDR;
	}

	uint32_t tlv = Len - h.HdrSize;
	uint32_t total = h.HdrSize + h.ImgSize + tlv;

	if (h.ImgSize == 0 || h.ImgSize > vLay.Slot0Size || tlv > DFU_IMG_TLV_MAX ||
		total > vWr.MaxLen() ||
		vLay.Unit + sizeof(DfuRecInfo_t) + Len > vLay.RecSize)
	{
		return DFU_IMG_ERR_SIZE;
	}

	// Parsed where it will stay: the record body. A protocol may have
	// gathered it there already (ManifestBuf).
	uint8_t *body = DfuMgrBody();
	memmove(body, pMan, Len);

	DfuMgrMan_t man = { body, h.HdrSize, h.ImgSize, tlv };
	DfuImgInfo_t info;

	int res = DfuImgParse(DfuMgrManRead, &man, total, &info);
	if (res != DFU_IMG_OK)
	{
		return res;
	}
	if (info.TotalLen != total)
	{
		// Bytes after the TLV areas are not the image's.
		return DFU_IMG_ERR_TLV;
	}

	// The signature over the digest the image claims. Nothing has been
	// erased or written yet, and nothing is unless this holds.
	if (vCfg.pBoot != nullptr && vCfg.pBoot->NbKey > 0)
	{
		res = DfuBootVerify(*vCfg.pBoot, nullptr, nullptr, info);
		if (res != DFU_IMG_OK)
		{
			return res;
		}
	}

	if (vCfg.bAllowDowngrade == false && DfuImgVerCmp(h.Ver, vCurVer) < 0)
	{
		return DFU_MGR_ERR_VERSION;
	}

	// Only refused here. The TLVs are not hashed yet, so the counter is not
	// recorded until Finish has matched them with the signed digest.
	res = CheckCounter(info.SecCnt);
	if (res != DFU_IMG_OK)
	{
		return res;
	}

	res = vWr.Begin(total);
	if (res != DFU_IMG_OK)
	{
		return res;
	}

	// The header goes first; the TLVs wait in the body until the payload
	// is in.
	res = vWr.Write(body, h.HdrSize);
	if (res != DFU_IMG_OK)
	{
		return Fail(res);
	}

	memcpy(vSha, info.Sha, sizeof(vSha));
	vHdrSize = h.HdrSize;
	vTlvLen = tlv;
	vbManifest = true;
	vOff = 0;
	vLen = h.ImgSize;
	vCrc = 0;
	vState = DFU_MGR_STATE_RECV;

	return DFU_IMG_OK;
}

int DfuMgr::BeginImage(uint32_t Len)
{
	Abort();

	if (vbInit == false || vCfg.bManifestOnly)
	{
		return DFU_MGR_ERR_STATE;
	}

	// In direct mode the writer checks the version from the header before
	// it erases the record, so an older image leaves slot 0 startable.
	int res = vWr.Begin(Len, vCfg.bAllowDowngrade ? nullptr : &vCurVer);
	if (res != DFU_IMG_OK)
	{
		return res;
	}

	vbManifest = false;
	vOff = 0;
	vLen = Len;
	vCrc = 0;
	vState = DFU_MGR_STATE_RECV;

	return DFU_IMG_OK;
}

int DfuMgr::Write(uint32_t Off, const uint8_t *pData, uint32_t Len)
{
	if (vState != DFU_MGR_STATE_RECV)
	{
		return DFU_MGR_ERR_STATE;
	}
	if (Off > vOff)
	{
		return DFU_MGR_ERR_OFFSET;
	}
	if (pData == nullptr || Len > vLen || Off > vLen - Len)
	{
		return DFU_IMG_ERR_SIZE;
	}

	// A resend: skip what was taken already.
	uint32_t skip = vOff - Off;
	if (skip >= Len)
	{
		return DFU_IMG_OK;
	}
	pData += skip;
	Len -= skip;

	int res = vWr.Write(pData, Len);
	if (res != DFU_IMG_OK)
	{
		return Fail(res);
	}

	vCrc = crc32_ieee_cont(vCrc, pData, (int)Len);
	vOff += Len;

	return DFU_IMG_OK;
}

int DfuMgr::Finish(DfuImgInfo_t *pInfo)
{
	DfuImgInfo_t info;

	if (vState != DFU_MGR_STATE_RECV || vOff != vLen)
	{
		return DFU_MGR_ERR_STATE;
	}

	int res;

	if (vbManifest)
	{
		// The TLVs kept since BeginManifest, now in their place.
		res = vWr.Write(DfuMgrBody() + vHdrSize, vTlvLen);
		if (res != DFU_IMG_OK)
		{
			return Fail(res);
		}
	}

	res = vWr.Finish(vCfg.pHash, &info);
	if (res != DFU_IMG_OK)
	{
		return Fail(res);
	}

	if (vbManifest)
	{
		// The value hashed against is the one whose signature was checked.
		if (memcmp(info.Sha, vSha, sizeof(vSha)) != 0)
		{
			return Fail(DFU_IMG_ERR_HASH);
		}
	}
	else
	{
		if (vCfg.bDirect)
		{
			// In place with nothing after to check it: the signature decides
			// here whether slot 0 becomes startable.
			res = DfuBootVerify(*vCfg.pBoot, DfuWriter::Read, &vWr, info);
			if (res != DFU_IMG_OK)
			{
				return Fail(res);
			}
		}
		if (vCfg.bAllowDowngrade == false &&
			DfuImgVerCmp(info.Hdr.Ver, vCurVer) < 0)
		{
			return Fail(DFU_MGR_ERR_VERSION);
		}
	}

	// The hash covers the protected TLVs, so the counter is the signed one
	// here. In direct mode it is recorded now, before Commit makes the image
	// startable; in slot 1 mode stage 0 records it when it installs.
	res = CheckCounter(info.SecCnt);
	if (res == DFU_IMG_OK && vCfg.bDirect)
	{
		res = DfuSecCntRaise(vLay, info.SecCnt);
	}
	if (res != DFU_IMG_OK)
	{
		return Fail(res);
	}

	// Preserve the authenticated value even if the record write is retried.
	if (vCfg.bDirect)
	{
		vCurCnt = info.SecCnt;
	}
	if (pInfo != nullptr)
	{
		*pInfo = info;
	}
	vState = DFU_MGR_STATE_DONE;

	return DFU_IMG_OK;
}

int DfuMgr::MarkPending(void)
{
	DfuImgInfo_t info;

	if (vbInit == false || vCfg.bDirect || Active())
	{
		return DFU_MGR_ERR_STATE;
	}
	int res = vWr.Slot1Parse(&info);
	if (res != DFU_IMG_OK)
	{
		return res;
	}
	if (vCfg.bAllowDowngrade == false && DfuImgVerCmp(info.Hdr.Ver, vCurVer) < 0)
	{
		return DFU_MGR_ERR_VERSION;
	}
	res = CheckCounter(info.SecCnt);
	if (res != DFU_IMG_OK)
	{
		return res;
	}
	if (vWr.Commit() == false)
	{
		return DFU_IMG_ERR_READ;
	}
	vState = DFU_MGR_STATE_IDLE;

	return DFU_IMG_OK;
}

bool DfuMgr::Commit(void)
{
	if (vbInit == false || vState == DFU_MGR_STATE_RECV)
	{
		return false;
	}
	// In place, only the image just checked. In slot 1 the boot checks
	// again, so an image left there by an earlier session may be marked.
	if (vCfg.bDirect == false)
	{
		return MarkPending() == DFU_IMG_OK;
	}
	if (vState != DFU_MGR_STATE_DONE)
	{
		return false;
	}
	if (vWr.Commit() == false)
	{
		return false;
	}

	DfuImgInfo_t info;
	if (DfuSlot0Parse(vLay, &info) == DFU_IMG_OK)
	{
		vCurVer = info.Hdr.Ver;
	}
	vState = DFU_MGR_STATE_IDLE;

	return true;
}

void DfuMgr::Abort(void)
{
	vWr.Abort();
	vState = DFU_MGR_STATE_IDLE;
	vbManifest = false;
	vOff = 0;
	vLen = 0;
	vCrc = 0;
}

void DfuMgr::Reset(bool bRecovery)
{
	if (bRecovery)
	{
		DfuRecoveryRequest();
	}

	DfuTgtReset();
}

uint8_t *DfuMgr::ManifestBuf(void)
{
	return DfuMgrBody();
}

bool DfuMgr::Read(void *pCtx, uint32_t Off, void *pBuf, uint32_t Len)
{
	DfuMgr *m = (DfuMgr *)pCtx;

	return m != nullptr && DfuWriter::Read(&m->vWr, Off, pBuf, Len);
}

// Unwrap a 128- or 256-bit image key using RFC 3394. The engine may keep
// the product's key-encryption key in a hardware slot.
static int DfuUnwrap(CipherEngine &Cipher, const CryptoKey &Kek, uint8_t *pWrapped,
					 uint32_t KeyLen)
{
	uint8_t block[16];
	uint8_t diff = 0;
	uint32_t n = KeyLen / 8;
	int res = DFU_IMG_OK;

	for (unsigned t = 6 * n; t && res == DFU_IMG_OK; --t)
	{
		uint8_t *r = pWrapped + 8 * (1 + (t - 1) % n);
		memcpy(block, pWrapped, 8);
		block[7] ^= (uint8_t)t;
		memcpy(block + 8, r, 8);
		if (Cipher.Cipher(CRYPTO_CIPHER_ECB, false, Kek, nullptr, 0,
						  block, sizeof(block), block) != CRYPTO_STATUS_OK)
		{
			res = DFU_IMG_ERR_CRYPTO;
		}
		else
		{
			memcpy(pWrapped, block, 8);
			memcpy(r, block + 8, 8);
		}
	}
	CryptoSecureWipe(block, sizeof(block));
	for (unsigned i = 0; i < 8; ++i)
	{
		diff |= pWrapped[i] ^ 0xa6;
	}
	return res == DFU_IMG_OK && diff ? DFU_IMG_ERR_KEY : res;
}

struct DfuEncrypted {
	DfuImgRead_t Read;
	void *pCtx;
	CipherEngine *pCipher;
	CryptoKey Key;
	uint32_t Start;
	uint32_t End;
};

static bool DfuDecryptRead(void *pCtx, uint32_t Off, void *pBuf, uint32_t Len)
{
	DfuEncrypted *img = (DfuEncrypted *)pCtx;
	uint8_t *p = (uint8_t *)pBuf;
	uint8_t iv[16] = {};
	uint8_t stream[16];
	uint32_t first = Off < img->Start ? img->Start : Off;
	uint32_t end;

	if (Len > UINT32_MAX - Off || !img->Read(img->pCtx, Off, pBuf, Len))
	{
		return false;
	}
	end = Off + Len < img->End ? Off + Len : img->End;
	while (first < end)
	{
		uint32_t index = (first - img->Start) / 16;
		unsigned pos = (first - img->Start) % 16;
		for (int i = 15; i >= 12; --i)
		{
			iv[i] = (uint8_t)index;
			index >>= 8;
		}
		if (img->pCipher->Cipher(CRYPTO_CIPHER_ECB, true, img->Key, nullptr,
								 0, iv, sizeof(iv), stream) != CRYPTO_STATUS_OK)
		{
			CryptoSecureWipe(stream, sizeof(stream));
			return false;
		}
		while (pos < sizeof(stream) && first < end)
		{
			p[first - Off] ^= stream[pos++];
			++first;
		}
	}
	CryptoSecureWipe(stream, sizeof(stream));
	return true;
}

static int DfuWrappedKey(DfuImgRead_t Read, void *pCtx, const DfuImgInfo_t &Info,
						 uint32_t Len, uint8_t *pKey)
{
	uint32_t off = Info.TlvOff + Info.Hdr.ProtTlvSize + sizeof(DfuImgTlvInfo_t);
	bool found = false;

	while (off < Info.TotalLen)
	{
		DfuImgTlv_t tlv;
		if (sizeof(tlv) > Info.TotalLen - off || !Read(pCtx, off, &tlv, sizeof(tlv)))
		{
			return DFU_IMG_ERR_READ;
		}
		off += sizeof(tlv);
		if (tlv.Len > Info.TotalLen - off)
		{
			return DFU_IMG_ERR_TLV;
		}
		if (tlv.Type == DFU_IMG_TLV_ENCKW)
		{
			if (found || tlv.Len != Len)
			{
				return DFU_IMG_ERR_TLV;
			}
			if (!Read(pCtx, off, pKey, Len))
			{
				return DFU_IMG_ERR_READ;
			}
			found = true;
		}
		off += tlv.Len;
	}
	return found ? DFU_IMG_OK : DFU_IMG_ERR_KEY;
}

// The input is separate from the destination and remains readable throughout
// import. Finish checks the actual destination before Commit marks it usable.
int DfuMgr::ImportEncrypted(DfuImgRead_t Read, void *pCtx, uint32_t Len,
							CipherEngine &Cipher, const CryptoKey &Kek)
{
	DfuImgInfo_t info;
	uint8_t wrapped[40] = {};
	uint8_t buf[256];
	uint8_t *man = ManifestBuf();
	DfuEncrypted img = {};
	uint32_t keylen;
	int res;

	if (!vbInit || !vCfg.pBoot || !vCfg.pBoot->pHash || !vCfg.pBoot->pSign ||
		!vCfg.pBoot->pKey || vCfg.pBoot->NbKey <= 0 || Active())
	{
		return DFU_MGR_ERR_STATE;
	}
	res = DfuImgParse(Read, pCtx, Len, &info);
	if (res != DFU_IMG_OK)
	{
		return res;
	}
	if (info.Hdr.Flags != DFU_IMG_F_ENC_AES128 && info.Hdr.Flags != DFU_IMG_F_ENC_AES256)
	{
		return DFU_IMG_ERR_HDR;
	}
	keylen = info.Hdr.Flags == DFU_IMG_F_ENC_AES128 ? 16 : 32;
	if (info.TotalLen > MaxLen() || info.Hdr.ImgSize > vLay.Slot0Size ||
		info.TlvLen > DFU_IMG_TLV_MAX)
	{
		return DFU_IMG_ERR_SIZE;
	}
	res = DfuWrappedKey(Read, pCtx, info, keylen + 8, wrapped);
	if (res == DFU_IMG_OK)
	{
		res = DfuUnwrap(Cipher, Kek, wrapped, keylen);
	}
	if (res == DFU_IMG_OK)
	{
		img.Read = Read;
		img.pCtx = pCtx;
		img.pCipher = &Cipher;
		img.Start = info.Hdr.HdrSize;
		img.End = info.TlvOff;
		img.Key = { keylen == 16 ? CRYPTO_KEY_AES_128 : CRYPTO_KEY_AES_256,
					CRYPTO_KEY_LOC_PLAIN, CRYPTO_KEY_USE_ENCRYPT, { .Plain = { wrapped + 8, keylen } } };
		res = DfuBootVerify(*vCfg.pBoot, DfuDecryptRead, &img, info);
	}
	if (res == DFU_IMG_OK)
	{
		if (!Read(pCtx, 0, man, img.Start) ||
			!Read(pCtx, img.End, man + img.Start, info.TlvLen))
		{
			res = DFU_IMG_ERR_READ;
		}
		else
		{
			res = BeginManifest(man, img.Start + info.TlvLen);
			if (res == DFU_IMG_OK && memcmp(info.Sha, vSha, sizeof(vSha)))
			{
				res = DFU_IMG_ERR_HASH;
			}
		}
	}
	for (uint32_t off = 0; res == DFU_IMG_OK && off < info.Hdr.ImgSize; )
	{
		uint32_t len = info.Hdr.ImgSize - off;
		if (len > sizeof(buf))
		{
			len = sizeof(buf);
		}
		res = DfuDecryptRead(&img, img.Start + off, buf, len) ?
			  Write(off, buf, len) : DFU_IMG_ERR_READ;
		off += len;
	}
	CryptoSecureWipe(wrapped, sizeof(wrapped));
	CryptoSecureWipe(buf, sizeof(buf));
	if (res == DFU_IMG_OK)
	{
		res = Finish(nullptr);
	}
	if (res != DFU_IMG_OK)
	{
		Abort();
	}
	return res;
}

// The Nordic SDK boot profile owns this staging partition. Publish its two
// lengths and magic only after both files have reached flash. SDK stage 0
// authenticates the original init packet and validates its payload.
static bool DfuNordicCopy(const DfuStore_t &Store, uint32_t Offset, const DfuSource_t &Source)
{
	alignas(16) uint8_t buf[256];
	uint32_t gran = Store.WriteGran;

	for (uint32_t off = 0; off < Source.Size; )
	{
		uint32_t len = Source.Size - off;
		uint32_t padded;
		if (len > sizeof(buf))
		{
			len = sizeof(buf);
		}
		padded = (len + gran - 1) / gran * gran;
		memset(buf + len, 0xff, padded - len);
		if (!Source.Read(Source.pCtx, off, buf, len) ||
			!Store.Write(&Store, Offset + off, buf, padded))
		{
			return false;
		}
		off += len;
	}
	return true;
}

int DfuNordicBegin(const DfuStore_t &Store, const DfuSource_t &Init, uint32_t BinSize,
				   DfuNordicStage_t &header)
{
	uint32_t gran = Store.WriteGran;

	if (!Store.Write || !Store.Erase ||
		!Store.Read || gran == 0 || sizeof(header) % gran || gran > 16 ||
		(gran & (gran - 1)) || !Store.EraseSize ||
		Store.Addr % Store.EraseSize || Store.EraseSize % gran ||
		Store.Size % Store.EraseSize || Store.EraseSize < sizeof(header) ||
		!Init.Read || !Init.Size || Init.Size > DFU_NORDIC_INIT_MAX || !BinSize ||
		Store.Size < DFU_NORDIC_FILES_OFF || Init.Size > Store.Size - DFU_NORDIC_FILES_OFF)
	{
		return DFU_IMG_ERR_SIZE;
	}
	header.Magic = DFU_NORDIC_STAGE_MAGIC;
	header.InitSize = Init.Size;
	header.DataOff = DFU_NORDIC_FILES_OFF + ((Init.Size + 15) & ~15U);
	header.DataSize = BinSize;
	if (header.DataOff > Store.Size || BinSize > Store.Size - header.DataOff)
	{
		return DFU_IMG_ERR_SIZE;
	}
	for (uint32_t off = 0; Store.UnitAt && off < header.DataOff + BinSize; off += Store.EraseSize)
	{
		if (Store.UnitAt(&Store, off) != Store.EraseSize)
		{
			return DFU_IMG_ERR_SIZE;
		}
	}
	if (!Store.Erase(&Store, 0, header.DataOff) ||
		!DfuNordicCopy(Store, DFU_NORDIC_FILES_OFF, Init))
	{
		return DFU_IMG_ERR_READ;
	}
	return DFU_IMG_OK;
}

// The previous object (or the init packet) already erased the page it
// ended in. Erase only the new pages reached by this sequential write.
bool DfuNordicWriteData(const DfuStore_t &Store, uint32_t Offset, const DfuSource_t &Source)
{
	uint32_t inPage = Offset % Store.EraseSize;
	uint32_t available = inPage ? Store.EraseSize - inPage : 0;

	if (Source.Size > available && !Store.Erase(&Store, Offset + available, Source.Size - available))
	{
		return false;
	}
	return DfuNordicCopy(Store, Offset, Source);
}

int DfuMgr::StageNordic(const DfuStore_t &Store, const DfuSource_t &Init,
						const DfuSource_t &Firmware)
{
	DfuNordicStage_t header;
	int res;

	if (!Init.Read || !Firmware.Read)
	{
		return DFU_IMG_ERR_READ;
	}
	res = DfuNordicBegin(Store, Init, Firmware.Size, header);
	if (res != DFU_IMG_OK)
	{
		return res;
	}
	if (!DfuNordicWriteData(Store, header.DataOff, Firmware))
	{
		return DFU_IMG_ERR_READ;
	}
	return Store.Write(&Store, 0, &header, sizeof(header)) ? DFU_IMG_OK : DFU_IMG_ERR_READ;
}

/** @} */
