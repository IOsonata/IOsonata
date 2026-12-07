// Install the companion images embedded in one signed release.
// SPDX-License-Identifier: MIT
#include <string.h>
#include "dfu/dfu_group.h"

namespace {
struct Member {
	uint32_t Id;
	uint32_t Offset;
	uint32_t Size;
};

struct Footer {
	uint32_t Magic;
	uint32_t Count;
};

bool Overlaps(uintptr_t A, uint32_t Asize, uintptr_t B, uint32_t Bsize)
{
	return Asize && Bsize && (A <= B ? B - A < Asize : A - B < Bsize);
}

bool ValidStore(const DfuStore_t &St, const DfuLayout_t &Layout,
				const DfuGroupTarget_t *pTargets, unsigned Index)
{
	if (St.Addr && ((St.EraseSize && St.Addr % St.EraseSize) ||
		Overlaps(St.Addr, St.Size, Layout.Slot0, Layout.Slot0Size) ||
		Overlaps(St.Addr, St.Size, Layout.Slot1, Layout.Slot1Size) ||
		Overlaps(St.Addr, St.Size, Layout.Rec, Layout.RecSize) ||
		Overlaps(St.Addr, St.Size, Layout.VerArea, Layout.VerAreaSize)))
	{
		return false;
	}
	for (unsigned i = 0; i < Index; i++)
	{
		const DfuStore_t *other = pTargets[i].pStore;
		if (other == &St || (St.Addr && other->Addr && Overlaps(St.Addr, St.Size, other->Addr, other->Size)))
		{
			return false;
		}
	}
	return true;
}

int Compare(const DfuStore_t &Store, const uint8_t *pData, uint32_t Size)
{
	uint8_t buf[256];

	for (uint32_t off = 0; off < Size; )
	{
		uint32_t n = Size - off;
		if (n > sizeof(buf))
		{
			n = sizeof(buf);
		}
		if (!Store.Read(&Store, off, buf, n))
		{
			return DFU_IMG_ERR_READ;
		}
		if (memcmp(buf, pData + off, n))
		{
			return DFU_IMG_ERR_HASH;
		}
		off += n;
	}
	return DFU_IMG_OK;
}

int Install(const DfuStore_t &Store, const uint8_t *pData, uint32_t Size)
{
	alignas(16) uint8_t buf[DFU_TGT_WRITE_UNIT_MAX];
	int res = Compare(Store, pData, Size);

	if (res != DFU_IMG_ERR_HASH)
	{
		return res;
	}
	if (!Store.Erase(&Store, 0, Size))
	{
		return DFU_IMG_ERR_READ;
	}
	for (uint32_t off = 0; off < Size; )
	{
		uint32_t n = Size - off;
		uint32_t padded;
		if (n > sizeof(buf))
		{
			n = sizeof(buf);
		}
		padded = (n + Store.WriteGran - 1) / Store.WriteGran * Store.WriteGran;
		memcpy(buf, pData + off, n);
		memset(buf + n, 0xff, padded - n);
		if (!Store.Write(&Store, off, buf, padded))
		{
			return DFU_IMG_ERR_READ;
		}
		off += n;
	}
	return Compare(Store, pData, Size);
}
}

int DfuGroupInstall(const DfuBootCfg_t &Cfg, const DfuGroupTarget_t *pTargets, uint32_t Count)
{
	DfuLayout_t layout;
	DfuImgInfo_t info;
	Footer footer;
	Member entry;
	uint32_t directory, next;
	const uint8_t *payload;
	int res;

	if (!pTargets || !Count || !DfuLayoutGet(&layout))
	{
		return DFU_IMG_ERR_SIZE;
	}
	res = DfuSlot0Verify(layout, Cfg, &info);
	if (res != DFU_IMG_OK)
	{
		return res;
	}
	if (DfuImgVerCmp(info.Hdr.Ver, DfuVersionStored(layout)) < 0)
	{
		return DFU_IMG_ERR_VERSION;
	}
	payload = (const uint8_t *)layout.Slot0;
	if (info.Hdr.ImgSize < 8 + sizeof(footer) ||
		Count > (info.Hdr.ImgSize - 8 - sizeof(footer)) / sizeof(entry))
	{
		return DFU_IMG_ERR_SIZE;
	}
	memcpy(&footer, payload + info.Hdr.ImgSize - sizeof(footer), sizeof(footer));
	if (footer.Magic != DFU_GROUP_MAGIC || footer.Count != Count)
	{
		return DFU_IMG_ERR_HDR;
	}
	directory = info.Hdr.ImgSize - sizeof(footer) - Count * sizeof(entry);
	next = 0;
	// Validate the whole directory against the board's ordered target list
	// before changing any component. Packages contain no destination addresses.
	for (uint32_t i = 0; i < Count; i++)
	{
		const DfuStore_t *st = pTargets[i].pStore;
		memcpy(&entry, payload + directory + i * sizeof(entry), sizeof(entry));
		if (entry.Id != pTargets[i].Id || (i && pTargets[i-1].Id >= entry.Id) ||
			entry.Offset < 8 || (i && entry.Offset != next) || entry.Offset > directory ||
			!entry.Size || entry.Size > directory - entry.Offset || !st ||
			!st->Read || !st->Write || !st->Erase || !st->WriteGran ||
			DFU_TGT_WRITE_UNIT_MAX % st->WriteGran ||
			st->Size % st->WriteGran || entry.Size > st->Size ||
			(st->EraseSize && st->Size % st->EraseSize) || !ValidStore(*st, layout, pTargets, i))
		{
			return DFU_IMG_ERR_SIZE;
		}
		next = entry.Offset + entry.Size;
	}
	if (next != directory)
	{
		return DFU_IMG_ERR_SIZE;
	}
	for (uint32_t i = 0; i < Count; i++)
	{
		memcpy(&entry, payload + directory + i * sizeof(entry), sizeof(entry));
		res = Install(*pTargets[i].pStore, payload + entry.Offset, entry.Size);
		if (res != DFU_IMG_OK)
		{
			return res;
		}
	}
	return DFU_IMG_OK;
}
