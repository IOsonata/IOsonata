// Import signed imgtool LZMA2 images using caller-owned memory.
// SPDX-License-Identifier: MIT
#include <string.h>
#include "dfu/dfu_mgr.h"
#include "7zip/Lzma2Dec.h"
#include "7zip/Bra.h"

namespace {
struct Workspace {
	ISzAlloc Alloc;
	void *pBuf;
	size_t Size;
};

void *Allocate(ISzAllocPtr Alloc, size_t Size)
{
	const Workspace *work = (const Workspace *)Alloc;

	// The single-call decoder allocates only its probability table.
	return Size <= work->Size ? work->pBuf : nullptr;
}

void Release(ISzAllocPtr, void *)
{
}

bool Overlap(const void *A, size_t Asize, const void *B, size_t Bsize)
{
	uintptr_t a = (uintptr_t)A;
	uintptr_t b = (uintptr_t)B;

	return a <= b ? b - a < Asize : a - b < Bsize;
}

// Only the container parser sees the normalized header. Authentication
// reads the original signed bytes, including the compression flags.
bool ReadContainer(void *pCtx, uint32_t Off, void *pBuf, uint32_t Len)
{
	if (!DfuMapRead(pCtx, Off, pBuf, Len))
	{
		return false;
	}
	if (!Off && Len == sizeof(DfuImgHdr_t))
	{
		((DfuImgHdr_t *)pBuf)->Flags = 0;
	}
	return true;
}

struct CompressionInfo {
	uint32_t Size;
	const uint8_t *pHash;
	const uint8_t *pSig;
	uint16_t SigSize;
};

// The common parser has already checked every TLV boundary.
bool InnerManifest(const uint8_t *pInput, const DfuImgInfo_t &Info,
				   uint8_t *pManifest, CompressionInfo &Comp, uint32_t &Length)
{
	DfuImgHdr_t header = Info.Hdr;
	const uint8_t *prot = pInput + Info.TlvOff;
	uint32_t used = sizeof(DfuImgTlvInfo_t);
	uint8_t *out = pManifest + header.HdrSize;
	DfuImgTlvInfo_t area;
	DfuImgTlv_t tlv;

	memcpy(pManifest, pInput, header.HdrSize);
	for (uint32_t off = sizeof(area); off < header.ProtTlvSize; off += tlv.Len)
	{
		memcpy(&tlv, prot + off, sizeof(tlv));
		off += sizeof(tlv);
		switch (tlv.Type)
		{
			case 0x70: // DECOMP_SIZE
				if (Comp.Size || tlv.Len != sizeof(Comp.Size))
				{
					return false;
				}
				memcpy(&Comp.Size, prot + off, tlv.Len);
				if (!Comp.Size)
				{
					return false;
				}
				break;
			case 0x71: // DECOMP_SHA
				if (Comp.pHash || tlv.Len != 32)
				{
					return false;
				}
				Comp.pHash = prot + off;
				break;
			case 0x72: // DECOMP_SIGNATURE
				if (Comp.pSig || !tlv.Len || tlv.Len > 72)
				{
					return false;
				}
				Comp.pSig = prot + off;
				Comp.SigSize = tlv.Len;
				break;
			default:
				memcpy(out + used, prot + off - sizeof(tlv), sizeof(tlv) + tlv.Len);
				used += sizeof(tlv) + tlv.Len;
				break;
		}
	}
	if (!Comp.pSig || !Comp.pHash || !Comp.Size)
	{
		return false;
	}
	header.Flags = 0;
	header.ImgSize = Comp.Size;
	header.ProtTlvSize = used == sizeof(area) ? 0 : used;
	memcpy(pManifest, &header, sizeof(header));
	if (header.ProtTlvSize)
	{
		area = { DFU_IMG_TLV_PROT_MAGIC, header.ProtTlvSize };
		memcpy(out, &area, sizeof(area));
		out += header.ProtTlvSize;
	}
	area = { DFU_IMG_TLV_INFO_MAGIC, (uint16_t)(sizeof(area) + 2 * sizeof(tlv) + 32 + Comp.SigSize) };
	if (header.ProtTlvSize + area.Len > DFU_IMG_TLV_MAX)
	{
		return false;
	}
	memcpy(out, &area, sizeof(area));
	out += sizeof(area);
	tlv = { DFU_IMG_TLV_SHA256, 32 };
	memcpy(out, &tlv, sizeof(tlv));
	memcpy(out + sizeof(tlv), Comp.pHash, tlv.Len);
	out += sizeof(tlv) + tlv.Len;
	tlv = { DFU_IMG_TLV_ECDSA_SIG, Comp.SigSize };
	memcpy(out, &tlv, sizeof(tlv));
	memcpy(out + sizeof(tlv), Comp.pSig, tlv.Len);
	Length = header.HdrSize + header.ProtTlvSize + area.Len;
	return true;
}
}

int DfuMgr::ImportCompressed(const void *pImage, uint32_t Size, void *pExpanded,
							 uint32_t Capacity, void *pWorkspace, uint32_t WorkspaceSize)
{
	const uint8_t *input = (const uint8_t *)pImage;
	uint8_t *expanded = (uint8_t *)pExpanded;
	uint8_t *manifest = ManifestBuf();
	DfuMap_t map = { (uintptr_t)pImage, Size };
	DfuImgInfo_t info;
	CompressionInfo comp = {};
	Workspace work = { { Allocate, Release }, pWorkspace, WorkspaceSize };
	ELzmaStatus status;
	uint32_t manlen;
	DfuImgHdr_t outer;
	size_t outlen, inlen;
	int res;

	if (!vbInit || Active() || !vCfg.pBoot || !vCfg.pBoot->pSign || !vCfg.pBoot->pHash ||
		!vCfg.pBoot->pKey || vCfg.pBoot->NbKey <= 0)
	{
		return DFU_MGR_ERR_STATE;
	}
	if (!input || !expanded || !pWorkspace || ((uintptr_t)pWorkspace % alignof(uint32_t)) ||
		Overlap(input, Size, expanded, Capacity) || Overlap(input, Size, pWorkspace, WorkspaceSize) ||
		Overlap(expanded, Capacity, pWorkspace, WorkspaceSize) ||
		Overlap(input, Size, manifest, DFU_MGR_MANIFEST_MAX) ||
		Overlap(expanded, Capacity, manifest, DFU_MGR_MANIFEST_MAX) ||
		Overlap(pWorkspace, WorkspaceSize, manifest, DFU_MGR_MANIFEST_MAX))
	{
		return DFU_IMG_ERR_SIZE;
	}
	if (!DfuMapRead(&map, 0, &outer, sizeof(outer)) ||
		(outer.Flags != DFU_IMG_F_LZMA2 && outer.Flags != (DFU_IMG_F_LZMA2 | DFU_IMG_F_ARM_THUMB)))
	{
		return DFU_IMG_ERR_HDR;
	}
	res = DfuImgParse(ReadContainer, &map, Size, &info);
	info.Hdr.Flags = outer.Flags;
	if (res == DFU_IMG_OK)
	{
		res = DfuBootVerify(*vCfg.pBoot, DfuMapRead, &map, info);
	}
	if (res != DFU_IMG_OK)
	{
		return res;
	}
	if (!InnerManifest(input, info, manifest, comp, manlen))
	{
		return DFU_IMG_ERR_TLV;
	}
	if (info.Hdr.ImgSize <= 2 || manlen > Capacity || comp.Size > Capacity - manlen ||
		comp.Size > vLay.Slot0Size || manlen > MaxLen() || comp.Size > MaxLen() - manlen)
	{
		return DFU_IMG_ERR_SIZE;
	}
	const uint32_t hdr = info.Hdr.HdrSize;
	const uint8_t *stream = input + hdr;
	outlen = comp.Size;
	inlen = info.Hdr.ImgSize - 2;
	res = Lzma2Decode(expanded + hdr, &outlen, stream + 2, &inlen, stream[0],
					  LZMA_FINISH_END, &status, &work.Alloc);
	if (res != SZ_OK || status != LZMA_STATUS_FINISHED_WITH_MARK ||
		outlen != comp.Size || inlen != info.Hdr.ImgSize - 2)
	{
		return res == SZ_ERROR_MEM ? DFU_IMG_ERR_SIZE : DFU_IMG_ERR_HDR;
	}
	if (info.Hdr.Flags & DFU_IMG_F_ARM_THUMB)
	{
		Z7_BRANCH_CONV_DEC(ARMT)(expanded + hdr, outlen, 0);
	}
	memcpy(expanded, manifest, hdr);
	memcpy(expanded + hdr + comp.Size, manifest + hdr, manlen - hdr);
	map = { (uintptr_t)expanded, comp.Size + manlen };
	res = DfuImgParse(DfuMapRead, &map, map.Size, &info);
	if (res == DFU_IMG_OK)
	{
		res = DfuBootVerify(*vCfg.pBoot, DfuMapRead, &map, info);
	}
	if (res == DFU_IMG_OK)
	{
		res = BeginManifest(manifest, manlen);
	}
	if (res == DFU_IMG_OK)
	{
		res = Write(0, expanded + hdr, comp.Size);
	}
	if (res == DFU_IMG_OK)
	{
		res = Finish(nullptr);
	}
	return res;
}
