/**-------------------------------------------------------------------------
@file	nvm_record.cpp

@brief	Persistent records over Nvm.

		Log-structured, id-keyed record store over a fixed NVM region divided
		into sectors. One sector is kept erased for sector-at-a-time garbage
		collection. Records never cross a sector boundary.

		Garbage collection copies only the globally newest records from one
		victim sector into the erased destination sector. The victim is erased
		only after a completion marker is committed. If power is lost during the
		copy or erase, NvmRecord::Init resumes or safely discards the interrupted
		operation before the store accepts new writes. Until the completion
		marker commits, the victim still owns every record, so an unusable
		destination is simply erased and the collection retried later.

		Format 3. Record sequence numbers are 32 bit and never wrap within the
		endurance of any supported medium, so newest-record selection is a plain
		compare. Record and sector headers are protected by CRC16. Each sector
		header records a clear epoch: NvmRecord::Clear commits by writing one sector
		header under the next epoch, and sectors under an older epoch are
		ignored and erased at the next init.

		The implementation uses a single record-sized scratch buffer. It does
		not allocate a live-record table or use the heap.

@author	Hoang Nguyen Hoan
@date	Jul 2026

@license MIT, (c) 2016-2026 I-SYST inc.
----------------------------------------------------------------------------*/
#include <string.h>
#include <errno.h>
#include <limits.h>

#include "storage/nvm.h"
#include "storage/nvm_record.h"
#include "syslog.h"

#define NVM_RECORD_MAGIC			0x53445042UL	// "BPDS"
#define NVM_RECORD_SECTOR_MAGIC		0x32534450UL	// "PDS2"
#define NVM_RECORD_TOMBSTONE			0xFFFFU
#define NVM_RECORD_FORMAT_VERSION		3U
#define NVM_RECORD_NO_SECTOR			0xFFFFU
#define NVM_RECORD_CTRL_GC_DONE_ID		0xFFFFFFFEUL
#define NVM_RECORD_ERASED_U32			0xFFFFFFFFUL

// Widest write unit the store is built for. The staging buffers below are
// sized at compile time, so this is what NvmRecord::Init will accept. 16 covers the
// 128 bit quad word programming on STM32WBA; raise it for a part that
// programs wider.
#ifndef NVM_RECORD_MAX_WRITE_GRAN
#define NVM_RECORD_MAX_WRITE_GRAN		16U
#endif

// Round x up to a multiple of u. u must be a power of two.
#define NVM_RECORD_PAD_TO(x, u)			((((x) + (u) - 1U)) & ~((u) - 1U))


#define NVM_RECORD_SECTOR_HDR_SIZE	((uint32_t)sizeof(NvmRecordSectorHdr_t))
#define NVM_RECORD_HDR_SIZE		((uint32_t)sizeof(NvmRecordHdr_t))

// Chunk used to write the erased pattern on a medium that has no erase.
#ifndef NVM_RECORD_FILL_CHUNK
#define NVM_RECORD_FILL_CHUNK		64
#endif

// After persistent I/O failure the scan cannot establish which sector owns
// the latest value. Inhibit programming and erasing until a new mount.
#ifndef NVM_RECORD_READ_TRIES
#define NVM_RECORD_READ_TRIES		3
#endif

// Report only failed I/O, before a caller folds the result into -EIO. Off is
// relative to the Nvm region; raw is its byte count or original error.
static void NvmRecordTraceFailure(const char *pOp, uint32_t Off, uint32_t Len,
								 int Raw, int Res)
{
	SysLogPrintf(SysLogGet(),
		"NVM record: op=%s off=%08lx len=%lu raw=%d res=%d\r\n",
		pOp, (unsigned long)Off, (unsigned long)Len, Raw, Res);
}

// The store works in whole results: a transfer either moved everything asked
// for or it failed. Nvm reports the byte count, so fold that here once.
int NvmRecord::MemRead(uint32_t Off, void *pBuf, uint32_t Len)
{
	int r = -EIO;
	int raw = -EIO;

	for (int i = 0; i < NVM_RECORD_READ_TRIES; i++)
	{
		r = vpMem->Read(Off, pBuf, Len);
		raw = r;
		r = r < 0 ? r : (r == (int)Len ? 0 : -EIO);
		if (r == 0)
		{
			return 0;
		}
	}

	vbReadFailed = true;
	NvmRecordTraceFailure("read", Off, Len, raw, r);
	return r;
}

int NvmRecord::MemWrite(uint32_t Off, const void *pData, uint32_t Len)
{
	int r;

	if (vbReadFailed)
	{
		SysLogPrintf(SysLogGet(),
			"NVM record: op=write-inhibited off=%08lx len=%lu res=%d\r\n",
			(unsigned long)Off, (unsigned long)Len, -EIO);
		return -EIO;
	}
	r = vpMem->Write(Off, pData, Len);
	if (r < 0)
	{
		NvmRecordTraceFailure("write", Off, Len, r, r);
		return r;
	}
	if (r != (int)Len)
	{
		NvmRecordTraceFailure("write", Off, Len, r, -EIO);
		return -EIO;
	}

	// The data has to be on the medium before the store moves on. Sync drains
	// an interrupt driven memory and returns at once on a polling one.
	r = vpMem->Sync();
	if (r != 0)
	{
		NvmRecordTraceFailure("write-sync", Off, Len, r, r);
	}
	return r;
}

// One sector. A medium with no erase, RRAM, FRAM or EEPROM, gets the erased
// pattern written over it: Nvm answers such an erase as a no op success,
// which is right for a driver preparing a write, but the store reads the
// erased pattern to find free space so the sector has to hold it.
int NvmRecord::MemErase(uint32_t Off)
{
	int r;

	if (vpMem->EraseSize() != 0)
	{
		r = vpMem->Erase(Off, vSectorSize);
		if (r < 0)
		{
			NvmRecordTraceFailure("erase", Off, vSectorSize, r, r);
			return r;
		}

		r = vpMem->Sync();
		if (r != 0)
		{
			NvmRecordTraceFailure("erase-sync", Off, vSectorSize, r, r);
		}
		return r;
	}

	alignas(NVM_RECORD_MAX_WRITE_GRAN) uint8_t ones[NVM_RECORD_FILL_CHUNK];
	memset(ones, 0xFF, sizeof(ones));

	uint32_t left = vSectorSize;
	while (left > 0)
	{
		uint32_t n = left < sizeof(ones) ? left : (uint32_t)sizeof(ones);

		r = MemWrite(Off, ones, n);
		if (r != 0)
		{
			NvmRecordTraceFailure("erase-fill", Off, n, r, r);
			return r;
		}

		Off += n;
		left -= n;
	}

	return 0;
}
uint32_t NvmRecord::UnitPad(uint32_t x)
{
	return NVM_RECORD_PAD_TO(x, vWriteGran);
}

uint32_t NvmRecord::SectorBase(uint16_t Sector)
{
	return (uint32_t)Sector * vSectorSize;
}

uint32_t NvmRecord::SectorEnd(uint16_t Sector)
{
	return SectorBase(Sector) + vSectorSize;
}

uint32_t NvmRecord::SectorDataStart(uint16_t Sector)
{
	return SectorBase(Sector) + vSectorHdrSize;
}

uint16_t NvmRecord::Crc16(const void *pData, uint32_t Len, uint16_t Seed)
{
	// CRC16-CCITT, polynomial 0x1021.
	const uint8_t *p = (const uint8_t *)pData;
	uint16_t crc = Seed;

	for (uint32_t i = 0; i < Len; i++)
	{
		crc ^= (uint16_t)((uint16_t)p[i] << 8);
		for (int b = 0; b < 8; b++)
		{
			crc = (crc & 0x8000U) ?
				(uint16_t)((crc << 1) ^ 0x1021U) :
				(uint16_t)(crc << 1);
		}
	}
	return crc;
}

uint16_t NvmRecord::SectorHdrCrc(const NvmRecordSectorHdr_t *pHdr)
{
	uint16_t crc = Crc16(&pHdr->Generation, sizeof(pHdr->Generation), 0xFFFFU);
	crc = Crc16(&pHdr->SourceGeneration, sizeof(pHdr->SourceGeneration), crc);
	crc = Crc16(&pHdr->Epoch, sizeof(pHdr->Epoch), crc);
	crc = Crc16(&pHdr->SourceSector, sizeof(pHdr->SourceSector), crc);
	crc = Crc16(&pHdr->Version, sizeof(pHdr->Version), crc);
	return crc;
}

uint16_t NvmRecord::RecCrc(const NvmRecordHdr_t *pHdr, const void *pData)
{
	uint16_t crc = Crc16(&pHdr->Id, sizeof(pHdr->Id), 0xFFFFU);
	crc = Crc16(&pHdr->Len, sizeof(pHdr->Len), crc);
	crc = Crc16(&pHdr->Seq, sizeof(pHdr->Seq), crc);
	if (pHdr->Len != NVM_RECORD_TOMBSTONE && pHdr->Len > 0U)
	{
		crc = Crc16(pData, pHdr->Len, crc);
	}
	return crc;
}

uint32_t NvmRecord::RecSize(uint16_t Len)
{
	uint32_t dataLen = Len == NVM_RECORD_TOMBSTONE ? 0U : Len;

	// The header and the data go down in one write, so the whole record is
	// padded once. The data does not start on a unit boundary of its own.
	return UnitPad(NVM_RECORD_HDR_SIZE + dataLen);
}

bool NvmRecord::IsErased(const void *pData, uint32_t Len)
{
	const uint8_t *p = (const uint8_t *)pData;

	for (uint32_t i = 0; i < Len; i++)
	{
		if (p[i] != 0xFFU)
		{
			return false;
		}
	}
	return true;
}

bool NvmRecord::ReadSectorHdr(uint16_t Sector, NvmRecordSectorHdr_t *pHdr)
{
	if (MemRead(SectorBase(Sector), pHdr, sizeof(*pHdr)) != 0)
	{
		return false;
	}

	return pHdr->Magic == NVM_RECORD_SECTOR_MAGIC &&
		pHdr->Version == NVM_RECORD_FORMAT_VERSION &&
		(pHdr->SourceSector == NVM_RECORD_NO_SECTOR ||
		 pHdr->SourceSector < vSectorCount) &&
		SectorHdrCrc(pHdr) == pHdr->Crc;
}

bool NvmRecord::ReadRecord(uint16_t Sector, uint32_t Off, NvmRecordHdr_t *pHdr,
					   uint8_t *pData)
{
	uint32_t end = SectorEnd(Sector);

	if (Off < SectorDataStart(Sector) ||
		Off + NVM_RECORD_HDR_SIZE > end ||
		MemRead(Off, pHdr, NVM_RECORD_HDR_SIZE) != 0 ||
		pHdr->Magic != NVM_RECORD_MAGIC)
	{
		return false;
	}

	uint16_t dataLen = pHdr->Len == NVM_RECORD_TOMBSTONE ? 0U : pHdr->Len;
	if (dataLen > NVM_RECORD_DATA_MAX ||
		Off + RecSize(pHdr->Len) > end)
	{
		return false;
	}

	if (dataLen > 0U &&
		MemRead(Off + NVM_RECORD_HDR_SIZE, pData, dataLen) != 0)
	{
		return false;
	}

	return RecCrc(pHdr, pData) == pHdr->Crc;
}

void NvmRecord::SectorInfoReset(uint16_t Sector)
{
	memset(&vSectors[Sector], 0, sizeof(vSectors[Sector]));
	vSectors[Sector].Erased = true;
	vSectors[Sector].Writable = true;
	vSectors[Sector].SourceSector = NVM_RECORD_NO_SECTOR;
	vSectors[Sector].Head = SectorBase(Sector);
}

// Whether everything after the sector header reads erased
bool NvmRecord::SectorBodyErased(uint16_t Sector)
{
	uint8_t buf[64];
	uint32_t off = SectorBase(Sector) + sizeof(NvmRecordSectorHdr_t);

	while (off < SectorEnd(Sector))
	{
		uint32_t len = SectorEnd(Sector) - off;

		if (len > sizeof(buf))
		{
			len = sizeof(buf);
		}
		if (MemRead(off, buf, len) != 0 || !IsErased(buf, len))
		{
			return false;
		}
		off += len;
	}
	return true;
}

int NvmRecord::ScanSector(uint16_t Sector)
{
	NvmRecordSectorHdr_t sectorHdr;
	NvmRecordSectorInfo_t *pInfo = &vSectors[Sector];

	memset(pInfo, 0, sizeof(*pInfo));
	pInfo->SourceSector = NVM_RECORD_NO_SECTOR;
	pInfo->Head = SectorBase(Sector);

	bool readable = true;

	if (MemRead(SectorBase(Sector), &sectorHdr, sizeof(sectorHdr)) != 0)
	{
		return -EIO;
	}

	// An erase cut by a power loss can leave the header erased and older
	// records after it. Taken as erased, the sector would get a new header
	// over them and those records would be read again under it: records a
	// clear or a collection had already taken away. It is erased only when
	// all of it is; otherwise it is damaged and init erases it.
	if (readable && IsErased(&sectorHdr, sizeof(sectorHdr)))
	{
		if (SectorBodyErased(Sector))
		{
			SectorInfoReset(Sector);
			return 0;
		}
		readable = false;
	}

	if (!readable || !ReadSectorHdr(Sector, &sectorHdr))
	{
		pInfo->Valid = false;
		pInfo->Erased = false;
		pInfo->Writable = false;
		pInfo->Head = SectorEnd(Sector);
		return 0;
	}

	if (sectorHdr.Epoch != vEpoch)
	{
		// Sector under an earlier epoch: cleared by NvmRecord::Clear but not yet
		// erased. Its records are ignored and it is erased at init.
		pInfo->Valid = false;
		pInfo->Erased = false;
		pInfo->Writable = false;
		pInfo->Head = SectorEnd(Sector);
		return 0;
	}

	pInfo->Valid = true;
	pInfo->Erased = false;
	pInfo->Writable = true;
	pInfo->Generation = sectorHdr.Generation;
	pInfo->SourceGeneration = sectorHdr.SourceGeneration;
	pInfo->SourceSector = sectorHdr.SourceSector;
	pInfo->Head = SectorDataStart(Sector);

	uint32_t off = pInfo->Head;
	uint8_t data[NVM_RECORD_DATA_MAX];

	while (off + NVM_RECORD_HDR_SIZE <= SectorEnd(Sector))
	{
		uint32_t word;
		if (MemRead(off, &word, sizeof(word)) != 0)
		{
			return -EIO;
		}

		if (word == NVM_RECORD_ERASED_U32)
		{
			pInfo->Head = off;
			return 0;
		}

		NvmRecordHdr_t hdr;
		if (!ReadRecord(Sector, off, &hdr, data))
		{
			// Never append over a partial record on one-way programmable media.
			pInfo->Writable = false;
			pInfo->Head = SectorEnd(Sector);
			return 0;
		}

		if (hdr.Id == NVM_RECORD_CTRL_GC_DONE_ID && hdr.Len == 0U)
		{
			pInfo->GcDone = true;
		}

		if (!vSeqFound || hdr.Seq > vMaxSeq)
		{
			vSeqFound = true;
			vMaxSeq = hdr.Seq;
		}

		off += RecSize(hdr.Len);
		pInfo->Head = off;
	}

	pInfo->Writable = false;
	pInfo->Head = SectorEnd(Sector);
	return 0;
}

int NvmRecord::EraseSector(uint16_t Sector)
{
	if (vbReadFailed || MemErase(SectorBase(Sector)) != 0)
	{
		return -EIO;
	}
	SectorInfoReset(Sector);
	return 0;
}

int NvmRecord::WriteSectorHdr(uint16_t Sector, uint16_t SourceSector,
						  uint32_t SourceGeneration)
{
	NvmRecordSectorHdr_t hdr;
	memset(&hdr, 0xFF, sizeof(hdr));

	hdr.Magic = NVM_RECORD_SECTOR_MAGIC;
	hdr.Generation = vNextGeneration++;
	hdr.SourceGeneration = SourceGeneration;
	hdr.Epoch = vEpoch;
	hdr.SourceSector = SourceSector;
	hdr.Version = NVM_RECORD_FORMAT_VERSION;
	hdr.Rsvd[0] = hdr.Rsvd[1] = 0U;
	hdr.Crc = SectorHdrCrc(&hdr);

	// The header is 24 bytes and the medium may take nothing narrower than
	// its write unit, so it goes down padded with the erased pattern.
	alignas(NVM_RECORD_MAX_WRITE_GRAN) uint8_t buf[
		NVM_RECORD_PAD_TO(sizeof(NvmRecordSectorHdr_t), NVM_RECORD_MAX_WRITE_GRAN)];

	memset(buf, 0xFF, sizeof(buf));
	memcpy(buf, &hdr, sizeof(hdr));

	if (MemWrite(SectorBase(Sector), buf, vSectorHdrSize) != 0)
	{
		// The header may have been part written. Left marked erased,
		// FindErasedSector hands it out again, and a second header over a
		// torn one cannot be read back on a medium that only clears bits.
		// Not usable until it has been erased.
		NvmRecordSectorInfo_t *pBad = &vSectors[Sector];

		memset(pBad, 0, sizeof(*pBad));
		pBad->Head = SectorEnd(Sector);

		return -EIO;
	}

	NvmRecordSectorInfo_t *pInfo = &vSectors[Sector];
	memset(pInfo, 0, sizeof(*pInfo));
	pInfo->Valid = true;
	pInfo->Erased = false;
	pInfo->Writable = true;
	pInfo->Generation = hdr.Generation;
	pInfo->SourceGeneration = SourceGeneration;
	pInfo->SourceSector = SourceSector;
	pInfo->Head = SectorDataStart(Sector);
	return 0;
}

int NvmRecord::AppendToSector(uint16_t Sector, uint32_t Id, uint16_t Len,
						  const void *pData)
{
	NvmRecordSectorInfo_t *pInfo = &vSectors[Sector];
	uint16_t dataLen = Len == NVM_RECORD_TOMBSTONE ? 0U : Len;
	uint32_t total = RecSize(Len);

	if (!pInfo->Valid || !pInfo->Writable ||
		pInfo->Head + total > SectorEnd(Sector))
	{
		return -ENOMEM;
	}

	// The sequence number is used up before the write. A write that reports
	// an error may still have reached the medium; the next record must not
	// carry the same number, or the newest of the two would depend on which
	// sector a scan reads first.
	NvmRecordHdr_t hdr;
	memset(&hdr, 0, sizeof(hdr));
	hdr.Magic = NVM_RECORD_MAGIC;
	hdr.Id = Id;
	hdr.Len = Len;
	hdr.Seq = vNextSeq++;
	hdr.Crc = RecCrc(&hdr, pData);

	alignas(NVM_RECORD_MAX_WRITE_GRAN) uint8_t rec[
		NVM_RECORD_PAD_TO(NVM_RECORD_HDR_SIZE + NVM_RECORD_DATA_MAX,
					  NVM_RECORD_MAX_WRITE_GRAN)];
	memset(rec, 0xFF, sizeof(rec));
	memcpy(rec, &hdr, sizeof(hdr));
	if (dataLen > 0U && pData != nullptr)
	{
		memcpy(rec + NVM_RECORD_HDR_SIZE, pData, dataLen);
	}

	if (MemWrite(pInfo->Head, rec, total) != 0)
	{
		pInfo->Writable = false;
		return -EIO;
	}

	pInfo->Head += total;
	return 0;
}

bool NvmRecord::FindLatest(uint32_t Id, NvmRecordLatest_t *pLatest)
{
	NvmRecordLatest_t latest;
	memset(&latest, 0, sizeof(latest));
	uint8_t data[NVM_RECORD_DATA_MAX];

	for (uint16_t sector = 0; sector < vSectorCount; sector++)
	{
		if (!vSectors[sector].Valid)
		{
			continue;
		}

		uint32_t off = SectorDataStart(sector);
		while (off < vSectors[sector].Head &&
			   off + NVM_RECORD_HDR_SIZE <= SectorEnd(sector))
		{
			NvmRecordHdr_t hdr;
			if (!ReadRecord(sector, off, &hdr, data))
			{
				break;
			}

			if (hdr.Id == Id && hdr.Id != NVM_RECORD_CTRL_GC_DONE_ID &&
				(!latest.Found || hdr.Seq > latest.Seq))
			{
				latest.Found = true;
				latest.Tombstone = hdr.Len == NVM_RECORD_TOMBSTONE;
				latest.Seq = hdr.Seq;
				latest.Len = hdr.Len;
				latest.Sector = sector;
				latest.Off = off;
			}
			off += RecSize(hdr.Len);
		}
	}

	if (pLatest != nullptr)
	{
		*pLatest = latest;
	}
	return latest.Found;
}

bool NvmRecord::HasRecordOutsideSector(uint32_t Id, uint16_t ExcludedSector)
{
	uint8_t data[NVM_RECORD_DATA_MAX];

	for (uint16_t sector = 0; sector < vSectorCount; sector++)
	{
		if (sector == ExcludedSector || !vSectors[sector].Valid)
		{
			continue;
		}

		uint32_t off = SectorDataStart(sector);
		while (off < vSectors[sector].Head &&
			   off + NVM_RECORD_HDR_SIZE <= SectorEnd(sector))
		{
			NvmRecordHdr_t hdr;
			if (!ReadRecord(sector, off, &hdr, data))
			{
				break;
			}
			if (hdr.Id == Id && hdr.Id != NVM_RECORD_CTRL_GC_DONE_ID)
			{
				return true;
			}
			off += RecSize(hdr.Len);
		}
	}
	return false;
}

uint32_t NvmRecord::SectorCopyBytes(uint16_t Victim)
{
	uint32_t bytes = 0U;
	uint8_t data[NVM_RECORD_DATA_MAX];
	uint32_t off = SectorDataStart(Victim);

	while (off < vSectors[Victim].Head &&
		   off + NVM_RECORD_HDR_SIZE <= SectorEnd(Victim))
	{
		NvmRecordHdr_t hdr;
		if (!ReadRecord(Victim, off, &hdr, data))
		{
			break;
		}

		if (hdr.Id != NVM_RECORD_CTRL_GC_DONE_ID)
		{
			NvmRecordLatest_t latest;
			if (FindLatest(hdr.Id, &latest) &&
				latest.Sector == Victim && latest.Off == off &&
				(hdr.Len != NVM_RECORD_TOMBSTONE ||
				 HasRecordOutsideSector(hdr.Id, Victim)))
			{
				bytes += RecSize(hdr.Len);
			}
		}
		off += RecSize(hdr.Len);
	}
	return bytes;
}

int NvmRecord::CopyLatestFromSector(uint16_t Victim, uint16_t Destination)
{
	uint8_t data[NVM_RECORD_DATA_MAX];
	uint32_t off = SectorDataStart(Victim);

	while (off < vSectors[Victim].Head &&
		   off + NVM_RECORD_HDR_SIZE <= SectorEnd(Victim))
	{
		NvmRecordHdr_t hdr;
		if (!ReadRecord(Victim, off, &hdr, data))
		{
			// An unreadable record ends the sector log, exactly as it does
			// for ScanSector, FindLatest and SectorCopyBytes. A victim that
			// was closed by a torn append ends this way and everything
			// after the tear is uncommitted, so the copy is complete here.
			break;
		}

		uint32_t next = off + RecSize(hdr.Len);
		if (hdr.Id != NVM_RECORD_CTRL_GC_DONE_ID)
		{
			NvmRecordLatest_t latest;
			if (FindLatest(hdr.Id, &latest) &&
				latest.Sector == Victim && latest.Off == off &&
				(hdr.Len != NVM_RECORD_TOMBSTONE ||
				 HasRecordOutsideSector(hdr.Id, Victim)))
			{
				const void *pData =
					hdr.Len == NVM_RECORD_TOMBSTONE ? nullptr : data;
				int result = AppendToSector(Destination, hdr.Id, hdr.Len, pData);
				if (result != 0)
				{
					return result;
				}
			}
		}
		off = next;
	}
	return 0;
}

int NvmRecord::CompleteGc(uint16_t Destination)
{
	NvmRecordSectorInfo_t *pDest = &vSectors[Destination];
	uint16_t source = pDest->SourceSector;

	if (source == NVM_RECORD_NO_SECTOR || source >= vSectorCount ||
		!vSectors[source].Valid ||
		vSectors[source].Generation != pDest->SourceGeneration)
	{
		return 0;
	}

	if (!pDest->GcDone)
	{
		int result;

		if (!pDest->Writable)
		{
			// A torn record from the interrupted copy closed the destination.
			result = -EIO;
		}
		else
		{
			result = CopyLatestFromSector(source, Destination);
			if (result == 0)
			{
				result = AppendToSector(Destination, NVM_RECORD_CTRL_GC_DONE_ID,
										0U, nullptr);
			}
		}

		if (result != 0)
		{
			// Until the completion marker commits, the source sector still
			// owns every record and the destination holds only value-identical
			// duplicates. No user write can land in the destination before the
			// collection completes, so it is erased and the collection is
			// retried later instead of leaving the store unmountable.
			result = EraseSector(Destination);
			return result != 0 ? result : -EAGAIN;
		}
		pDest->GcDone = true;
	}

	return EraseSector(source);
}

int NvmRecord::ScanAll(void)
{
	vSeqFound = false;
	vMaxSeq = 0U;
	vNextGeneration = 1U;
	vEpoch = 0U;

	// The current epoch is the highest one present on the medium. Sectors
	// under an earlier epoch were cleared by NvmRecord::Clear before power was
	// lost and must stay invisible.
	for (uint16_t sector = 0; sector < vSectorCount; sector++)
	{
		NvmRecordSectorHdr_t hdr;
		if (ReadSectorHdr(sector, &hdr) && hdr.Epoch > vEpoch)
		{
			vEpoch = hdr.Epoch;
		}
	}

	for (uint16_t sector = 0; sector < vSectorCount; sector++)
	{
		int result = ScanSector(sector);
		if (result != 0)
		{
			return result;
		}
		if (vSectors[sector].Valid &&
			vSectors[sector].Generation >= vNextGeneration)
		{
			vNextGeneration = vSectors[sector].Generation + 1U;
		}
	}

	// Seq is 32 bit in the record header and both comparisons that pick the
	// newest record use the full width. Narrowing it here restarted the
	// counter low after 65535 records, and a record written afterwards then
	// lost to an older one in FindLatest.
	vNextSeq = vSeqFound ? vMaxSeq + 1U : 0U;
	return vbReadFailed ? -EIO : 0;
}

int NvmRecord::RecoverGc(void)
{
	// Only one GC can be active because normal operation keeps one erased
	// sector. Completed historical headers are ignored when their source sector
	// has already been erased or reused with a different generation.
	for (uint16_t sector = 0; sector < vSectorCount; sector++)
	{
		if (vSectors[sector].Valid &&
			vSectors[sector].SourceSector != NVM_RECORD_NO_SECTOR)
		{
			int result = CompleteGc(sector);
			if (result != 0 && result != -EAGAIN)
			{
				return result;
			}
		}
	}
	return ScanAll();
}

uint16_t NvmRecord::FindErasedSector(void)
{
	uint16_t first = vActiveSector == NVM_RECORD_NO_SECTOR ? 0U : vActiveSector + 1U;
	uint16_t sector;

	for (uint16_t i = 0; i < vSectorCount; i++)
	{
		sector = (first + i) % vSectorCount;
		if (vSectors[sector].Erased)
		{
			return sector;
		}
	}
	return NVM_RECORD_NO_SECTOR;
}

uint16_t NvmRecord::ErasedSectorCount(void)
{
	uint16_t count = 0U;
	for (uint16_t sector = 0; sector < vSectorCount; sector++)
	{
		if (vSectors[sector].Erased)
		{
			count++;
		}
	}
	return count;
}

void NvmRecord::SelectActiveSector(void)
{
	vActiveSector = NVM_RECORD_NO_SECTOR;
	uint32_t newestGeneration = 0U;

	for (uint16_t sector = 0; sector < vSectorCount; sector++)
	{
		if (vSectors[sector].Valid &&
			(vActiveSector == NVM_RECORD_NO_SECTOR ||
			 vSectors[sector].Generation > newestGeneration))
		{
			vActiveSector = sector;
			newestGeneration = vSectors[sector].Generation;
		}
	}
}

int NvmRecord::StartSector(uint16_t Sector)
{
	if (Sector == NVM_RECORD_NO_SECTOR)
	{
		return -ENOMEM;
	}
	int result = WriteSectorHdr(Sector, NVM_RECORD_NO_SECTOR, 0U);
	if (result == 0)
	{
		vActiveSector = Sector;
	}
	return result;
}

// Finds an erased sector, erasing one only if that loses no record. Used by
// the collection for its destination and by NvmRecord::Clear for its commit sector.
// Returns 0 with *pSector set, the erase error, or -ENOMEM with nothing
// changed when every sector still owns a newest record.
int NvmRecord::ReclaimSector(uint16_t *pSector)
{
	*pSector = FindErasedSector();
	if (*pSector != NVM_RECORD_NO_SECTOR)
	{
		return 0;
	}

	// A sector with no valid header under this epoch, such as one left
	// unusable by a failed header write or one a committed clear did not get
	// to erase, holds nothing to keep: NvmRecord::Init erases the same sectors at
	// mount. Erase it now rather than waiting for a reset.
	for (uint16_t sector = 0; sector < vSectorCount; sector++)
	{
		if (!vSectors[sector].Valid && !vSectors[sector].Erased)
		{
			int result = EraseSector(sector);
			if (result == 0)
			{
				*pSector = sector;
			}
			return result;
		}
	}

	// Expected only after an interrupted or refused erase, such as the
	// source of a collection that could not be erased. A sector owning no
	// globally newest record can be reclaimed without copying.
	for (uint16_t sector = 0; sector < vSectorCount; sector++)
	{
		if (vSectors[sector].Valid && SectorCopyBytes(sector) == 0U)
		{
			int result = EraseSector(sector);
			if (result == 0)
			{
				*pSector = sector;
			}
			return result;
		}
	}

	return -ENOMEM;
}

int NvmRecord::Relocate(uint16_t Source, uint16_t Destination)
{
	int result = WriteSectorHdr(Destination, Source, vSectors[Source].Generation);

	if (result == 0)
	{
		result = CompleteGc(Destination);
		if (result == 0)
		{
			vActiveSector = Destination;
		}
	}

	return result == -EAGAIN ? -EIO : result;
}

// Generation order survives a remount. Select the oldest sector that can
// take the pending record after collection. A sector full of unchanged data
// would never qualify. Move at most one such sector through the spare first,
// then use its erased source for the pending collection. Each move commits
// independently so recovery never has two copies in progress.
int NvmRecord::GarbageCollect(uint32_t Need)
{
	uint32_t capacity = vSectorSize - vSectorHdrSize;
	uint32_t doneSize = RecSize(0U);
	uint32_t copyBytes;
	uint16_t destination;
	uint16_t oldest = NVM_RECORD_NO_SECTOR;
	uint16_t victim = NVM_RECORD_NO_SECTOR;
	int result = ReclaimSector(&destination);

	if (result != 0)
	{
		return result;
	}

	for (uint16_t sector = 0; sector < vSectorCount; sector++)
	{
		if (!vSectors[sector].Valid || sector == destination)
		{
			continue;
		}

		copyBytes = SectorCopyBytes(sector);
		if (copyBytes + doneSize > capacity)
		{
			continue;
		}

		if (oldest == NVM_RECORD_NO_SECTOR ||
			vSectors[sector].Generation < vSectors[oldest].Generation)
		{
			oldest = sector;
		}

		if (copyBytes + doneSize + Need <= capacity &&
			(victim == NVM_RECORD_NO_SECTOR ||
			 vSectors[sector].Generation < vSectors[victim].Generation))
		{
			victim = sector;
		}
	}

	if (vbReadFailed)
	{
		return -EIO;
	}

	if (victim == NVM_RECORD_NO_SECTOR)
	{
		return -ENOMEM;
	}

	if (oldest != victim && vpMem->EraseSize() != 0U)
	{
		result = Relocate(oldest, destination);
		if (result != 0)
		{
			return result;
		}
		destination = oldest;
	}

	return Relocate(victim, destination);
}

int NvmRecord::EnsureSpace(uint32_t Need)
{
	// A fresh log must leave room for the completion marker when all its
	// values are still live. A collected log already contains that marker.
	uint32_t reserve = RecSize(0U);

	if (Need + reserve > vSectorSize - vSectorHdrSize)
	{
		return -ENOMEM;
	}

	if (vActiveSector != NVM_RECORD_NO_SECTOR &&
		vSectors[vActiveSector].Valid &&
		vSectors[vActiveSector].Writable &&
		Need + (vSectors[vActiveSector].GcDone ? 0U : reserve) <=
			SectorEnd(vActiveSector) - vSectors[vActiveSector].Head)
	{
		return 0;
	}

	// Start another sector only while two erased sectors remain. This preserves
	// one spare for the next sector-at-a-time garbage collection.
	if (ErasedSectorCount() >= 2U)
	{
		return StartSector(FindErasedSector());
	}

	return GarbageCollect(Need);
}

int NvmRecord::FormatStore(void)
{
	for (uint16_t sector = 0; sector < vSectorCount; sector++)
	{
		int result = EraseSector(sector);
		if (result != 0)
		{
			return result;
		}
	}

	vNextSeq = 0U;
	vNextGeneration = 1U;
	vEpoch = 0U;
	return StartSector(0U);
}

int NvmRecord::Mount(Nvm *pMem)
{
	if (pMem == nullptr)
	{
		return -EINVAL;
	}

	uint32_t sectorSize = pMem->LogicalSectorSize();
	uint64_t regionSize = pMem->Size();
	uint32_t writeGran = pMem->WriteGran();

	// A write unit has to be a power of two so the padding is a mask, at
	// least a word so the erased pattern probe and the header fields land
	// whole, and no wider than the staging buffers were built for. It also
	// has to divide the chunk used to write the erased pattern over a medium
	// that has no erase, or the last chunk of a sector would be short.
	if (writeGran < 4U || writeGran > NVM_RECORD_MAX_WRITE_GRAN ||
		(writeGran & (writeGran - 1U)) != 0U ||
		(NVM_RECORD_FILL_CHUNK % writeGran) != 0U)
	{
		return -EINVAL;
	}

	uint32_t sectorHdrSize = NVM_RECORD_PAD_TO(NVM_RECORD_SECTOR_HDR_SIZE, writeGran);

	// The sector has to be a whole number of write units, otherwise the last
	// record in it would end past the sector.
	if (sectorSize <= sectorHdrSize ||
		(sectorSize % writeGran) != 0U ||
		regionSize > UINT32_MAX ||
		regionSize < (uint64_t)sectorSize * 2U ||
		(regionSize % sectorSize) != 0U)
	{
		return -EINVAL;
	}

	uint64_t sectorCount = regionSize / sectorSize;
	if (sectorCount > NVM_RECORD_MAX_SECTORS)
	{
		return -EINVAL;
	}

	vpMem = pMem;
	vWriteGran = writeGran;
	vSectorHdrSize = sectorHdrSize;
	vSectorSize = sectorSize;
	vSectorCount = (uint16_t)sectorCount;
	vActiveSector = NVM_RECORD_NO_SECTOR;

	// Development format 1 began directly with a record and had no
	// recoverable sector transaction; it is detected here and cleared once.
	// Development format 2 sectors fail header validation (layout and
	// version changed) and are erased by the sweep below. Neither can be
	// upgraded in place while preserving the power loss guarantee.
	uint32_t firstWord = NVM_RECORD_ERASED_U32;
	if (MemRead(0U, &firstWord, sizeof(firstWord)) != 0)
	{
		return -EIO;
	}
	if (firstWord == NVM_RECORD_MAGIC)
	{
		return FormatStore();
	}

	int result = ScanAll();
	if (result != 0)
	{
		return result;
	}

	// A partial sector header contains no committed records and its source
	// sector still owns the data, so the partial destination can be erased
	// safely. Sectors under an earlier epoch were cleared by NvmRecord::Clear and
	// are erased here as well.
	for (uint16_t sector = 0; sector < vSectorCount; sector++)
	{
		if (!vSectors[sector].Valid && !vSectors[sector].Erased)
		{
			result = EraseSector(sector);
			if (result != 0)
			{
				return result;
			}
		}
	}

	result = RecoverGc();
	if (result != 0)
	{
		return result;
	}

	SelectActiveSector();
	if (vActiveSector == NVM_RECORD_NO_SECTOR)
	{
		return StartSector(FindErasedSector());
	}
	return 0;
}

// A mount that fails leaves no store behind. One that stopped part way
// leaves the sector table half filled, a sector can be marked valid before
// its records were read, and a store still usable after that could take
// such a sector as holding nothing: the next write could collect and erase
// it with the data still in it.
int NvmRecord::Init(Nvm *pMem)
{
	int result;

	vbReadFailed = false;
	result = Mount(pMem);

	if (result != 0)
	{
		vpMem = nullptr;
	}

	return result;
}

ssize_t NvmRecord::Read(uint32_t Id, void *pBuf, size_t Len)
{
	if (vpMem == nullptr || Id == NVM_RECORD_CTRL_GC_DONE_ID)
	{
		return -EINVAL;
	}

	NvmRecordLatest_t latest;
	FindLatest(Id, &latest);
	if (vbReadFailed)
	{
		return -EIO;
	}
	if (!latest.Found || latest.Tombstone)
	{
		return -ENOENT;
	}

	uint16_t copyLen = latest.Len > Len ? (uint16_t)Len : latest.Len;
	if (copyLen > 0U)
	{
		if (pBuf == nullptr ||
			MemRead(latest.Off + NVM_RECORD_HDR_SIZE,
						 pBuf, copyLen) != 0)
		{
			return -EIO;
		}
	}
	return (ssize_t)latest.Len;
}

ssize_t NvmRecord::Write(uint32_t Id, const void *pData, size_t Len)
{
	uint8_t previous[NVM_RECORD_DATA_MAX];
	ssize_t length;
	uint32_t need;
	int result;

	if (vpMem == nullptr || Id == NVM_RECORD_CTRL_GC_DONE_ID ||
		Len > NVM_RECORD_DATA_MAX ||
		(Len > 0U && pData == nullptr))
	{
		return -EINVAL;
	}

	length = Read(Id, previous, Len);
	if (length < 0 && length != -ENOENT)
	{
		return length;
	}
	if (length == (ssize_t)Len && (Len == 0U || memcmp(previous, pData, Len) == 0))
	{
		return length;
	}

	need = RecSize((uint16_t)Len);
	result = EnsureSpace(need);
	if (result != 0)
	{
		return result;
	}

	result = AppendToSector(vActiveSector, Id, (uint16_t)Len, pData);
	return result == 0 ? (ssize_t)Len : result;
}

int NvmRecord::Delete(uint32_t Id)
{
	if (vpMem == nullptr || Id == NVM_RECORD_CTRL_GC_DONE_ID)
	{
		return -EINVAL;
	}

	NvmRecordLatest_t latest;
	FindLatest(Id, &latest);
	if (vbReadFailed)
	{
		return -EIO;
	}
	if (!latest.Found || latest.Tombstone)
	{
		return 0;
	}

	int result = EnsureSpace(RecSize(NVM_RECORD_TOMBSTONE));
	if (result != 0)
	{
		return result;
	}

	return AppendToSector(vActiveSector, Id, NVM_RECORD_TOMBSTONE, nullptr);
}

int NvmRecord::Clear(void)
{
	if (vpMem == nullptr)
	{
		return -EINVAL;
	}
	if (vbReadFailed)
	{
		return -EIO;
	}

	// The clear commits on an erased sector. Without one, a sector is erased
	// for it only if that loses nothing before the commit: a sector holding
	// nothing under this epoch, which after a clear whose erase failed is a
	// sector the commit already took away, or one whose records all have a
	// newer copy elsewhere. Erasing any other sector, or every sector in
	// order, would lose records, or bring cleared ones back, if the power
	// went before the commit header is written. With no such sector the
	// clear is refused and the store is left as it was.
	uint16_t spare;
	int result = ReclaimSector(&spare);
	if (result != 0)
	{
		return result;
	}

	// Commit point of the clear. Once a sector header under the next epoch
	// is on the medium, every sector under an earlier epoch is ignored and
	// erased at the next init, so a power loss after this write cannot bring
	// cleared records back. A power loss before it leaves the store
	// unchanged.
	// Moved on only for as long as the header write needs it. Advancing it
	// and leaving it advanced meant a failed StartSector returned an error
	// with the store still under the old epoch, and the next sector header
	// written for any reason would carry the new one and discard every
	// sector that had not been cleared.
	uint32_t prev = vEpoch;

	vEpoch = prev + 1U;

	result = StartSector(spare);
	if (result != 0)
	{
		vEpoch = prev;

		return result;
	}

	// The clear is committed: the new header is on the medium and a mount
	// would take its epoch and treat everything older as gone. Say so here
	// too, before the erasing starts. Left valid, an erase that fails would
	// return an error with the old records still readable until the next
	// reboot made them disappear, so the same medium answered two ways.
	for (uint16_t sector = 0; sector < vSectorCount; sector++)
	{
		if (sector != spare)
		{
			vSectors[sector].Valid = false;
			vSectors[sector].Writable = false;
		}
	}

	for (uint16_t sector = 0; sector < vSectorCount; sector++)
	{
		if (sector != spare && !vSectors[sector].Erased)
		{
			result = EraseSector(sector);
			if (result != 0)
			{
				return result;
			}
		}
	}
	return 0;
}
