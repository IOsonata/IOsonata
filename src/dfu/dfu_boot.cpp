/**-------------------------------------------------------------------------
@file	dfu_boot.cpp

@brief	Stage 0 boot: install a pending slot 1 image, then start slot 0.

Install is an overwrite, never a swap: the payload is copied to slot 0, the
header and TLV areas to the record. There is no revert, so an image is
verified, signature included, before anything in slot 0 is touched.

The order of the writes is what makes a power loss safe, see dfu_boot.h.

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

#include "dfu/dfu_writer.h"

/** @addtogroup DFU
  * @{
  */

// Verify with each key until one takes the image. The key hash TLV, when the
// image has one, already says which, so a wrong key fails fast on it.
int DfuBootVerify(const DfuBootCfg_t &Cfg, DfuImgRead_t Read, void *pCtx,
				  const DfuImgInfo_t &Info)
{
	int res = DFU_IMG_ERR_KEY;

	for (int i = 0; i < Cfg.NbKey; i++)
	{
		res = DfuImgVerify(Cfg.pHash, Cfg.pSign, Cfg.pKey[i], Read, pCtx,
						   Info);
		if (res != DFU_IMG_ERR_KEY && res != DFU_IMG_ERR_SIG)
		{
			// Success, or a failure no other key changes.
			break;
		}
	}

	return res;
}

int DfuSlot0Verify(const DfuLayout_t &Lay, const DfuBootCfg_t &Cfg,
					  DfuImgInfo_t *pInfo)
{
	if (Cfg.pKey == nullptr || Cfg.NbKey <= 0 || Cfg.pHash == nullptr ||
		Cfg.pSign == nullptr)
	{
		return DFU_IMG_ERR_CRYPTO;
	}
	int res = DfuSlot0Parse(Lay, pInfo);

	if (res == DFU_IMG_OK)
	{
		res = DfuBootVerify(Cfg, DfuSlot0Read, (void *)&Lay, *pInfo);
	}
	return res;
}

// Slot 1 to slot 0. Returns DFU_IMG_OK once slot 0 verifies from the record.
static int DfuBootInstall(const DfuBootCfg_t &Cfg, const DfuLayout_t &Lay)
{
	uintptr_t done = Lay.Slot1 + DfuTrailerOff(Lay) + Lay.Unit;
	DfuMap_t map = { Lay.Slot1, DfuSlot1Room(Lay) };
	DfuImgInfo_t info;

	int res = DfuImgParse(DfuMapRead, &map, map.Size, &info);
	if (res == DFU_IMG_OK)
	{
		if (info.Hdr.ImgSize > Lay.Slot0Size ||
			sizeof(DfuRecInfo_t) + info.Hdr.HdrSize + info.TlvLen >
			DFU_REC_BODY_MAX ||
			Lay.Unit + sizeof(DfuRecInfo_t) + info.Hdr.HdrSize + info.TlvLen >
			Lay.RecSize)
		{
			res = DFU_IMG_ERR_SIZE;
		}
		else
		{
			// Copied out: the header size need not keep the payload word
			// aligned in slot 1.
			uint32_t vec[2];

			memcpy(vec, (const void *)(Lay.Slot1 + info.Hdr.HdrSize),
				   sizeof(vec));
			if (DfuTgtEntryValid(vec, Lay.Slot0, info.Hdr.ImgSize) == false)
			{
				res = DFU_IMG_ERR_VECTOR;
			}
		}
		if (res == DFU_IMG_OK)
		{
			res = DfuBootVerify(Cfg, DfuMapRead, &map, info);
		}
	}

	if (res == DFU_IMG_OK)
	{
		DfuImgInfo_t current;

		// After an interrupted install the old record may already be erased.
		int check = DfuSlot0Verify(Lay, Cfg, &current);
		if (check == DFU_IMG_ERR_CRYPTO)
		{
			return check;
		}
		if (check == DFU_IMG_OK)
		{
			if (Cfg.bAllowDowngrade == false &&
				DfuImgVerCmp(info.Hdr.Ver, current.Hdr.Ver) < 0)
			{
				res = DFU_IMG_ERR_VERSION;
			}
			else if (info.SecCnt < current.SecCnt)
			{
				res = DFU_IMG_ERR_SECCNT;
			}
		}
	}

	// The counter is its own rule: the downgrade setting does not lift it.
	// It is recorded once the image is known good, before slot 0 is touched,
	// so a power loss from here on cannot leave a lower counter acceptable.
	if (res == DFU_IMG_OK && info.SecCnt < DfuSecCntStored(Lay))
	{
		res = DFU_IMG_ERR_SECCNT;
	}
	if (res == DFU_IMG_OK)
	{
		res = DfuSecCntRaise(Lay, info.SecCnt);
		if (res == DFU_IMG_ERR_READ)
		{
			// The write failed, which retrying may change.
			return res;
		}
	}

	if (res != DFU_IMG_OK)
	{
		// Refused for good: nothing about this image changes by retrying,
		// and slot 0 has not been touched. Should the Done write fail, the
		// next boot refuses the image again the same way.
		(void)DfuWriteState(done, Lay.Unit, DFU_TRAILER_DONE);

		return res;
	}

	uint32_t wu = DfuTgtWriteUnit();
	uint32_t len = (info.Hdr.ImgSize + wu - 1) / wu * wu;

	// The record goes first, so a power loss from here on leaves no
	// startable slot 0 and the next boot copies again.
	if (DfuRecClear(Lay) == false)
	{
		return DFU_IMG_ERR_READ;
	}

	// The payload is copied straight from slot 1, which is memory mapped.
	// A payload whose size is not a unit multiple takes the bytes after it
	// in slot 1 into the last unit; they are outside the hashed range.
	if (DfuEraseRange(Lay.Slot0, len) == false ||
		DfuTgtWrite(Lay.Slot0, (const void *)(Lay.Slot1 + info.Hdr.HdrSize),
					len) == false)
	{
		return DFU_IMG_ERR_READ;
	}

	// Record body: information, then the header and TLV areas from slot 1.
	uint8_t *body = DfuRecBody();
	DfuRecInfo_t ri = {
		.HdrLen = info.Hdr.HdrSize,
		.TlvLen = (uint16_t)info.TlvLen,
	};

	memcpy(body, &ri, sizeof(ri));
	memcpy(body + sizeof(ri), (const void *)Lay.Slot1, info.Hdr.HdrSize);
	memcpy(body + sizeof(ri) + info.Hdr.HdrSize,
		   (const void *)(Lay.Slot1 + info.TlvOff), info.TlvLen);

	if (DfuRecWrite(Lay, sizeof(ri) + info.Hdr.HdrSize + info.TlvLen) == false)
	{
		return DFU_IMG_ERR_READ;
	}

	// Read back through the record, the way every later boot will.
	DfuImgInfo_t chk;
	res = DfuSlot0Parse(Lay, &chk);
	if (res == DFU_IMG_OK)
	{
		res = DfuBootVerify(Cfg, DfuSlot0Read, (void *)&Lay, chk);
	}
	if (res != DFU_IMG_OK)
	{
		// Not what was verified in slot 1: no record, so nothing starts,
		// and slot 1 stays pending so the next boot copies again.
		DfuRecClear(Lay);

		return res;
	}

	// Should the Done write fail, slot 1 stays pending and the next boot
	// installs it again; slot 0 is good either way.
	(void)DfuWriteState(done, Lay.Unit, DFU_TRAILER_DONE);

	return DFU_IMG_OK;
}

static int DfuBootStart(const DfuBootCfg_t &Cfg, const DfuLayout_t &lay,
						bool installed)
{
	// Asked by the application: stay, whatever slot 0 holds. After an
	// install, so an update the application received is not held back.
	if (DfuRecoveryAsked())
	{
		return DFU_IMG_OK;
	}

	DfuImgInfo_t info;
	int res = DfuSlot0Parse(lay, &info);

	uint32_t stored = DfuSecCntStored(lay);

	if (res == DFU_IMG_ERR_MAGIC)
	{
		// No record: only a debugger puts an application there that way.
		if (Cfg.bAllowNoRec && stored == 0 &&
			DfuTgtEntryValid((const void *)lay.Slot0, lay.Slot0, lay.Slot0Size))
		{
			DfuTgtStart(lay.Slot0);
		}

		return res;
	}
	if (res != DFU_IMG_OK)
	{
		return res;
	}

	if (DfuTgtEntryValid((const void *)lay.Slot0, lay.Slot0,
						 info.Hdr.ImgSize) == false)
	{
		return DFU_IMG_ERR_VECTOR;
	}

	// Every start must meet the counter already recorded in flash.
	if (info.SecCnt < stored)
	{
		return DFU_IMG_ERR_SECCNT;
	}
	if (installed == false && (Cfg.bVerifySlot0 || stored != 0 ||
		(lay.CntSize != 0 && info.SecCnt != 0)))
	{
		res = DfuBootVerify(Cfg, DfuSlot0Read, (void *)&lay, info);
		if (res != DFU_IMG_OK)
		{
			return res;
		}
	}

	// A verified record whose counter the area does not hold yet: a device
	// provisioned with the image in place, or one that gained an area later.
	// Never from an image that was not verified, see DfuSecCntRaise.
	if (lay.CntSize != 0 && info.SecCnt > stored)
	{
		res = DfuSecCntRaise(lay, info.SecCnt);
		if (res != DFU_IMG_OK)
		{
			return res;
		}
	}

	DfuTgtStart(lay.Slot0);
}

int DfuBootRun(const DfuBootCfg_t &Cfg)
{
	DfuLayout_t lay;

	if (DfuLayoutGet(&lay) == false)
	{
		return DFU_IMG_ERR_SIZE;
	}
	if (Cfg.pHash == nullptr || Cfg.pSign == nullptr || Cfg.pKey == nullptr ||
		Cfg.NbKey <= 0)
	{
		return DFU_IMG_ERR_CRYPTO;
	}

	bool installed = false;

	// Done is anything but erased: a Done unit whose write was cut by a power
	// loss counts as done, since on ECC flash it cannot be written again
	// without an erase.
	if (lay.Slot1Size != 0 && DfuTrailerPending(lay) == DFU_TRAILER_PENDING &&
		DfuTrailerDone(lay) == DFU_ERASED_WORD)
	{
		installed = DfuBootInstall(Cfg, lay) == DFU_IMG_OK;
	}

	return DfuBootStart(Cfg, lay, installed);
}

// The external slot has no CPU address. Verify it before the first erase,
// then read the installed image independently and match the signed digest.
static bool DfuStoreReadImage(void *pCtx, uint32_t Off, void *pBuf, uint32_t Len)
{
	const DfuStore_t *store = (const DfuStore_t *)pCtx;

	return Off <= store->Size && Len <= store->Size - Off &&
		   store->Read(store, Off, pBuf, Len);
}

static int DfuCheckSource(const DfuBootCfg_t &Cfg, const DfuLayout_t &Lay,
						  DfuImgRead_t Read, void *pCtx, uint32_t Limit,
						  DfuImgInfo_t &Info)
{
	uint32_t vec[2];
	int res = DfuImgParse(Read, pCtx, Limit, &Info);

	if (res != DFU_IMG_OK)
	{
		return res;
	}
	if (Info.Hdr.ImgSize < sizeof(vec) || Info.Hdr.ImgSize > Lay.Slot0Size ||
		sizeof(DfuRecInfo_t) + Info.Hdr.HdrSize + Info.TlvLen > DFU_REC_BODY_MAX ||
		Lay.Unit + sizeof(DfuRecInfo_t) + Info.Hdr.HdrSize + Info.TlvLen > Lay.RecSize)
	{
		return DFU_IMG_ERR_SIZE;
	}
	if (!Read(pCtx, Info.Hdr.HdrSize, vec, sizeof(vec)))
	{
		return DFU_IMG_ERR_READ;
	}
	if (!DfuTgtEntryValid(vec, Lay.Slot0, Info.Hdr.ImgSize))
	{
		return DFU_IMG_ERR_VECTOR;
	}
	return DfuBootVerify(Cfg, Read, pCtx, Info);
}

static int DfuCopyVerified(const DfuBootCfg_t &Cfg, const DfuLayout_t &Lay,
						   DfuImgRead_t Read, void *pCtx, const DfuImgInfo_t &Info)
{
	uint8_t *buf = DfuRecBody();
	uint32_t unit = DfuTgtWriteUnit();
	uint32_t off = 0;
	DfuRecInfo_t ri = { Info.Hdr.HdrSize, (uint16_t)Info.TlvLen };
	DfuImgInfo_t check;
	int res;

	if (!DfuRecClear(Lay) || !DfuEraseRange(Lay.Slot0, Info.Hdr.ImgSize))
	{
		return DFU_IMG_ERR_READ;
	}
	while (off < Info.Hdr.ImgSize)
	{
		uint32_t len = Info.Hdr.ImgSize - off;
		uint32_t chunk = DFU_REC_BODY_MAX / unit * unit;
		uint32_t written;

		if (len > chunk)
		{
			len = chunk;
		}
		written = (len + unit - 1) / unit * unit;
		memset(buf + len, 0xff, written - len);
		if (!Read(pCtx, Info.Hdr.HdrSize + off, buf, len) ||
			!DfuTgtWrite(Lay.Slot0 + off, buf, written))
		{
			return DFU_IMG_ERR_READ;
		}
		off += len;
	}
	memcpy(buf, &ri, sizeof(ri));
	if (!Read(pCtx, 0, buf + sizeof(ri), ri.HdrLen) ||
		!Read(pCtx, Info.TlvOff, buf + sizeof(ri) + ri.HdrLen, ri.TlvLen))
	{
		return DFU_IMG_ERR_READ;
	}
	if (memcmp(buf + sizeof(ri), &Info.Hdr, sizeof(Info.Hdr)) != 0)
	{
		return DFU_IMG_ERR_HDR;
	}
	// Authenticate the installed payload against this record before committing
	// its magic. A reset cannot expose a substituted or incomplete image.
	DfuSplit_t split = { (const DfuRecInfo_t *)buf, Lay.Slot0 };
	res = DfuImgParse(DfuSplitRead, &split, Info.TotalLen, &check);
	if (res == DFU_IMG_OK)
	{
		res = DfuBootVerify(Cfg, DfuSplitRead, &split, check);
	}
	if (res != DFU_IMG_OK || memcmp(check.Sha, Info.Sha, sizeof(check.Sha)) != 0)
	{
		return res == DFU_IMG_OK ? DFU_IMG_ERR_HASH : res;
	}
	if (!DfuRecWrite(Lay, sizeof(ri) + ri.HdrLen + ri.TlvLen))
	{
		return DFU_IMG_ERR_READ;
	}
	return DfuSlot0Verify(Lay, Cfg, &check);
}

static int DfuCandidatePolicy(const DfuBootCfg_t &Cfg, const DfuLayout_t &Lay,
							  const DfuImgInfo_t &Info)
{
	DfuImgInfo_t current;
	int res = DfuSlot0Verify(Lay, Cfg, &current);

	if (res == DFU_IMG_ERR_CRYPTO || res == DFU_IMG_ERR_READ)
	{
		return res;
	}
	if (Info.SecCnt < DfuSecCntStored(Lay) ||
		(res == DFU_IMG_OK && Info.SecCnt < current.SecCnt))
	{
		return DFU_IMG_ERR_SECCNT;
	}
	if (res == DFU_IMG_OK && !Cfg.bAllowDowngrade &&
		DfuImgVerCmp(Info.Hdr.Ver, current.Hdr.Ver) < 0)
	{
		return DFU_IMG_ERR_VERSION;
	}
	return DFU_IMG_OK;
}

static bool DfuStoreDone(const DfuStore_t &Stage, const DfuLayout_t &Lay)
{
	uint32_t *state = (uint32_t *)DfuRecBody();

	memset(state, 0xff, Lay.Unit);
	state[0] = DFU_TRAILER_DONE;
	return Stage.Write(&Stage, Stage.Size - Lay.Unit, state, Lay.Unit);
}

int DfuBootRun(const DfuBootCfg_t &Cfg, const DfuStore_t &Stage)
{
	DfuLayout_t lay;
	DfuImgInfo_t info;
	uint32_t pending, done;
	int res;

	if (!DfuLayoutGet(&lay) || !DfuExternalLayout(lay, &Stage))
	{
		return DFU_IMG_ERR_SIZE;
	}
	if (!Cfg.pHash || !Cfg.pSign || !Cfg.pKey || Cfg.NbKey <= 0)
	{
		return DFU_IMG_ERR_CRYPTO;
	}
	if (!Stage.Read(&Stage, DfuTrailerOff(lay), &pending, sizeof(pending)) ||
		!Stage.Read(&Stage, Stage.Size - lay.Unit, &done, sizeof(done)))
	{
		return DFU_IMG_ERR_READ;
	}
	if (pending != DFU_TRAILER_PENDING || done != DFU_ERASED_WORD)
	{
		return DfuBootStart(Cfg, lay, false);
	}
	res = DfuCheckSource(Cfg, lay, DfuStoreReadImage, (void *)&Stage,
						 DfuSlot1Room(lay), info);
	if (res == DFU_IMG_OK)
	{
		res = DfuCandidatePolicy(Cfg, lay, info);
	}
	if (res == DFU_IMG_OK)
	{
		res = DfuSecCntRaise(lay, info.SecCnt);
	}
	if (res == DFU_IMG_ERR_READ || res == DFU_IMG_ERR_CRYPTO)
	{
		return res;
	}
	if (res == DFU_IMG_OK)
	{
		res = DfuCopyVerified(Cfg, lay, DfuStoreReadImage, (void *)&Stage, info);
		if (res != DFU_IMG_OK)
		{
			return res;
		}
	}
	if (!DfuStoreDone(Stage, lay))
	{
		return DFU_IMG_ERR_READ;
	}
	return DfuBootStart(Cfg, lay, res == DFU_IMG_OK);
}

// The first two erase units of internal slot 1 belong to the transaction.
// The first holds its identity, committed last. The second holds three
// separately programmed state words. The remaining units hold the signed
// previous release. Only a closed transaction's identity may be erased.
#define DFU_TRIAL_VALID 0x4c414952U
#define DFU_TRIAL_RAN 0x204e4152U
#define DFU_TRIAL_CONFIRM 0x4d464e43U
#define DFU_TRIAL_CLOSED 0x534f4c43U

struct DfuTrial {
	uintptr_t Id;
	uintptr_t State;
	DfuMap_t Backup;
};

struct DfuTrialImages {
	uint8_t Previous[32];
	uint8_t Candidate[32];
};

static bool DfuTrialLayout(const DfuLayout_t &Lay, DfuTrial &Trial)
{
	uintptr_t end = Lay.Slot1 + Lay.Slot1Size;
	uint32_t sector, next;

	if (Lay.CntSize == 0 || Lay.Slot1Size == 0)
	{
		return false;
	}
	Trial.Id = Lay.Slot1;
	sector = DfuTgtEraseUnit(Trial.Id);
	if (!sector || Trial.Id % sector || sector >= Lay.Slot1Size ||
		sector < Lay.Unit + sizeof(DfuTrialImages))
	{
		return false;
	}
	Trial.State = Trial.Id + sector;
	next = DfuTgtEraseUnit(Trial.State);
	if (!next || Trial.State % next || next < 3 * Lay.Unit || next >= end - Trial.State)
	{
		return false;
	}
	Trial.Backup.Addr = Trial.State + next;
	Trial.Backup.Size = end - Trial.Backup.Addr;
	sector = DfuTgtEraseUnit(Trial.Backup.Addr);
	return sector && Trial.Backup.Addr % sector == 0 &&
		   DfuTgtEraseUnit(end - 1) && end % DfuTgtEraseUnit(end - 1) == 0;
}

static uint32_t DfuTrialWord(uintptr_t Addr)
{
	return *(const volatile uint32_t *)Addr;
}

static bool DfuTrialSet(uintptr_t Addr, uint32_t Unit, uint32_t Value)
{
	return DfuWriteState(Addr, Unit, Value) && DfuTrialWord(Addr) == Value;
}

bool DfuTrialConfirm(const DfuStore_t &InternalSlot1)
{
	DfuLayout_t lay;
	DfuTrial trial;
	uint32_t off, word;
	uint32_t *buf = (uint32_t *)DfuRecBody();

	if (!DfuLayoutGet(&lay) || !DfuTrialLayout(lay, trial) ||
		InternalSlot1.Size != lay.Slot1Size || !InternalSlot1.Write ||
		DfuTrialWord(trial.Id) != DFU_TRIAL_VALID ||
		DfuTrialWord(trial.State) != DFU_TRIAL_RAN ||
		DfuTrialWord(trial.State + 2 * lay.Unit) != DFU_ERASED_WORD)
	{
		return false;
	}
	off = trial.State - lay.Slot1 + lay.Unit;
	word = DfuTrialWord(lay.Slot1 + off);
	if (word == DFU_TRIAL_CONFIRM)
	{
		return true;
	}
	memset(buf, 0xff, lay.Unit);
	buf[0] = DFU_TRIAL_CONFIRM;
	return word == DFU_ERASED_WORD &&
		   InternalSlot1.Write(&InternalSlot1, off, buf, lay.Unit) &&
		   DfuTrialWord(lay.Slot1 + off) == DFU_TRIAL_CONFIRM;
}

static int DfuTrialPrepare(const DfuBootCfg_t &Cfg, const DfuLayout_t &Lay,
						   DfuTrial &Trial, const DfuImgInfo_t &Candidate)
{
	DfuImgInfo_t old, check;
	DfuTrialImages images;
	uint32_t unit = DfuTgtWriteUnit();
	uint32_t chunk = DFU_REC_BODY_MAX / unit * unit;
	uint8_t *buf = DfuRecBody();
	int res = DfuSlot0Verify(Lay, Cfg, &old);

	if (res != DFU_IMG_OK)
	{
		return res;
	}
	if (old.SecCnt < DfuSecCntStored(Lay) || old.TotalLen > Trial.Backup.Size)
	{
		return old.TotalLen > Trial.Backup.Size ? DFU_IMG_ERR_SIZE : DFU_IMG_ERR_SECCNT;
	}
	res = DfuSecCntRaise(Lay, old.SecCnt);
	if (res != DFU_IMG_OK)
	{
		return res;
	}
	if (!DfuEraseRange(Trial.Id, 1) || !DfuEraseRange(Trial.State, 1) ||
		!DfuEraseRange(Trial.Backup.Addr, old.TotalLen))
	{
		return DFU_IMG_ERR_READ;
	}
	for (uint32_t off = 0; off < old.TotalLen; )
	{
		uint32_t len = old.TotalLen - off;
		uint32_t padded;

		if (len > chunk)
		{
			len = chunk;
		}
		padded = (len + unit - 1) / unit * unit;
		memset(buf + len, 0xff, padded - len);
		if (!DfuSlot0Read((void *)&Lay, off, buf, len) ||
			!DfuTgtWrite(Trial.Backup.Addr + off, buf, padded))
		{
			return DFU_IMG_ERR_READ;
		}
		off += len;
	}
	res = DfuCheckSource(Cfg, Lay, DfuMapRead, &Trial.Backup, Trial.Backup.Size, check);
	if (res != DFU_IMG_OK || memcmp(check.Sha, old.Sha, sizeof(old.Sha)))
	{
		return res == DFU_IMG_OK ? DFU_IMG_ERR_HASH : res;
	}
	memcpy(images.Previous, old.Sha, sizeof(old.Sha));
	memcpy(images.Candidate, Candidate.Sha, sizeof(Candidate.Sha));
	memset(buf, 0xff, (sizeof(images) + unit - 1) / unit * unit);
	memcpy(buf, &images, sizeof(images));
	if (!DfuTgtWrite(Trial.Id + Lay.Unit, buf, (sizeof(images) + unit - 1) / unit * unit) ||
		memcmp((const void *)(Trial.Id + Lay.Unit), &images, sizeof(images)) ||
		!DfuTrialSet(Trial.Id, Lay.Unit, DFU_TRIAL_VALID))
	{
		return DFU_IMG_ERR_READ;
	}
	return DFU_IMG_OK;
}

static int DfuTrialRestore(const DfuBootCfg_t &Cfg, const DfuLayout_t &Lay,
						   DfuTrial &Trial, const DfuTrialImages &Images)
{
	DfuImgInfo_t old;
	int res = DfuCheckSource(Cfg, Lay, DfuMapRead, &Trial.Backup, Trial.Backup.Size, old);

	if (res != DFU_IMG_OK)
	{
		return res;
	}
	if (memcmp(old.Sha, Images.Previous, sizeof(old.Sha)))
	{
		return DFU_IMG_ERR_HASH;
	}
	if (old.SecCnt < DfuSecCntStored(Lay))
	{
		return DFU_IMG_ERR_SECCNT;
	}
	return DfuCopyVerified(Cfg, Lay, DfuMapRead, &Trial.Backup, old);
}

int DfuBootTrial(const DfuBootCfg_t &Cfg, const DfuStore_t &Stage)
{
	DfuLayout_t lay;
	DfuTrial trial;
	DfuImgInfo_t info;
	const DfuTrialImages *images;
	uint32_t pending, done;
	bool active;
	int res;

	if (!DfuLayoutGet(&lay) || !DfuTrialLayout(lay, trial) ||
		!DfuExternalLayout(lay, &Stage))
	{
		return DFU_IMG_ERR_SIZE;
	}
	if (!Cfg.pHash || !Cfg.pSign || !Cfg.pKey || Cfg.NbKey <= 0 || Cfg.bAllowNoRec)
	{
		return DFU_IMG_ERR_CRYPTO;
	}
	images = (const DfuTrialImages *)(trial.Id + lay.Unit);
	active = DfuTrialWord(trial.Id) == DFU_TRIAL_VALID &&
			 DfuTrialWord(trial.State + 2 * lay.Unit) == DFU_ERASED_WORD;
	if (active && DfuTrialWord(trial.State) != DFU_ERASED_WORD)
	{
		// No external storage needed to recover a failed first boot.
		if (DfuTrialWord(trial.State + lay.Unit) == DFU_TRIAL_CONFIRM)
		{
			res = DfuSlot0Verify(lay, Cfg, &info);
			if (res == DFU_IMG_OK && !memcmp(info.Sha, images->Candidate, sizeof(info.Sha)) &&
				info.SecCnt >= DfuSecCntStored(lay))
			{
				res = DfuSecCntRaise(lay, info.SecCnt);
				if (res == DFU_IMG_ERR_READ)
				{
					return res;
				}
			}
			else
			{
				res = DFU_IMG_ERR_HASH;
			}
		}
		else
		{
			res = DFU_IMG_ERR_MAGIC;
		}
		if (res != DFU_IMG_OK)
		{
			res = DfuTrialRestore(Cfg, lay, trial, *images);
		}
		if (res != DFU_IMG_OK)
		{
			return res;
		}
		if (!DfuTrialSet(trial.State + 2 * lay.Unit, lay.Unit, DFU_TRIAL_CLOSED))
		{
			return DFU_IMG_ERR_READ;
		}
		return DfuBootStart(Cfg, lay, true);
	}

	if (!Stage.Read(&Stage, DfuTrailerOff(lay), &pending, sizeof(pending)) ||
		!Stage.Read(&Stage, Stage.Size - lay.Unit, &done, sizeof(done)))
	{
		return DFU_IMG_ERR_READ;
	}
	if (!active && (pending != DFU_TRAILER_PENDING || done != DFU_ERASED_WORD))
	{
		return DfuBootStart(Cfg, lay, false);
	}
	res = DfuCheckSource(Cfg, lay, DfuStoreReadImage, (void *)&Stage,
						 DfuSlot1Room(lay), info);
	if (!active && res == DFU_IMG_OK)
	{
		res = DfuCandidatePolicy(Cfg, lay, info);
		if (res == DFU_IMG_OK)
		{
			res = DfuTrialPrepare(Cfg, lay, trial, info);
		}
	}
	if (res == DFU_IMG_ERR_READ || res == DFU_IMG_ERR_CRYPTO)
	{
		return res;
	}
	if (res != DFU_IMG_OK || memcmp(info.Sha, images->Candidate, sizeof(info.Sha)) ||
		info.SecCnt < DfuSecCntStored(lay))
	{
		if (active)
		{
			res = DfuTrialRestore(Cfg, lay, trial, *images);
			if (res != DFU_IMG_OK)
			{
				return res;
			}
		}
		if (done == DFU_ERASED_WORD && !DfuStoreDone(Stage, lay))
		{
			return DFU_IMG_ERR_READ;
		}
		if (active && !DfuTrialSet(trial.State + 2 * lay.Unit, lay.Unit, DFU_TRIAL_CLOSED))
		{
			return DFU_IMG_ERR_READ;
		}
		return DfuBootStart(Cfg, lay, false);
	}
	res = DfuCopyVerified(Cfg, lay, DfuStoreReadImage, (void *)&Stage, info);
	if (res != DFU_IMG_OK)
	{
		return res;
	}
	if ((done == DFU_ERASED_WORD && !DfuStoreDone(Stage, lay)) ||
		!DfuTrialSet(trial.State, lay.Unit, DFU_TRIAL_RAN))
	{
		return DFU_IMG_ERR_READ;
	}
	// Returning into recovery with the candidate installed would allow direct
	// recovery to persist its counter. Consume a recovery request on revert.
	if (DfuRecoveryAsked())
	{
		res = DfuTrialRestore(Cfg, lay, trial, *images);
		if (res == DFU_IMG_OK &&
			!DfuTrialSet(trial.State + 2 * lay.Unit, lay.Unit, DFU_TRIAL_CLOSED))
		{
			return DFU_IMG_ERR_READ;
		}
		return res;
	}
	DfuTgtStart(lay.Slot0);
}

/** @} */
