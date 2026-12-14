/**-------------------------------------------------------------------------
@file	nvm_record.h

@brief	Persistent records over Nvm.

		A small, id-keyed, variable-length record store over a fixed NVM region.
		The region is divided into erase sectors. Records are appended inside
		sectors, and one erased sector is retained for garbage collection.

		Garbage collection is transactional at sector level. Live records are
		copied to the spare sector one at a time, a completion marker is committed,
		and only then is the source sector erased. NvmRecord::Init resumes an interrupted
		copy or erase. No heap or live-record staging array is used.

		The store is platform independent. It runs on an Nvm instance, so the
		same store serves MCU internal memory, serial flash, EEPROM and FRAM,
		and the arbitration a live radio needs stays inside the memory driver.
		The current on-medium format supports 4, 8 and 16 byte write units.

		Operations are synchronous: when a call returns successfully, the medium
		contains the committed result.

@author	Hoang Nguyen Hoan
@date	Jul 2026

@license MIT, (c) 2016-2026 I-SYST inc.
----------------------------------------------------------------------------*/
#ifndef __NVM_RECORD_H__
#define __NVM_RECORD_H__

#include <stdint.h>
#include <stddef.h>
#include <sys/types.h>

#ifndef NVM_RECORD_MAX_SECTORS
#define NVM_RECORD_MAX_SECTORS			16U
#endif

#ifndef NVM_RECORD_DATA_MAX
#define NVM_RECORD_DATA_MAX		192
#endif

#ifdef __cplusplus

class Nvm;

// Each instance owns one exclusive region. The caller owns the Nvm and
// serializes access to this store for the lifetime of the mount.
class NvmRecord {
public:
	NvmRecord() = default;
	NvmRecord(const NvmRecord &) = delete;
	NvmRecord &operator=(const NvmRecord &) = delete;

	/**
	 * @brief Mount the store on a memory.
	 *
	 * Scans every sector, recovers or safely discards an interrupted garbage
	 * collection, and selects the newest writable sector. Earlier development
	 * formats are cleared once because they cannot be upgraded in place while
	 * preserving the power-loss guarantee.
	 *
	 * The memory supplies the geometry, so the region is set once where it is
	 * initialised. Its write unit must be a power of two from 4 up to
	 * 16 and must divide the sector, its region must hold at
	 * least two whole sectors, and the sector size is the erase and garbage
	 * collection unit. Either completion mode works; each write and erase is
	 * drained before the store moves on.
	 *
	 * @return 0 on success, negative errno on failure.
	 */
	int Init(Nvm *pMem);

	/**
	 * @brief Read the latest live value stored under Id.
	 *
	 * Up to Len bytes are copied. The return value is the full stored length, so a
	 * caller can detect that its destination was smaller than the record.
	 *
	 * @return Stored length, -ENOENT when absent/deleted, or negative errno.
	 */
	ssize_t Read(uint32_t Id, void *pBuf, size_t Len);

	/**
	 * @brief Append a changed value for Id. Identical writes leave the medium untouched.
	 *
	 * Triggers sector garbage collection when the active sector cannot hold the
	 * record. Id 0xFFFFFFFE is reserved internally.
	 *
	 * @return Len on success or negative errno. -ENOMEM means the live set plus
	 * the requested record cannot fit while retaining a spare sector.
	 */
	ssize_t Write(uint32_t Id, const void *pData, size_t Len);

	/**
	 * @brief Delete Id by appending a tombstone.
	 *
	 * Deleting an absent value succeeds without writing.
	 *
	 * @return 0 on success or negative errno.
	 */
	int Delete(uint32_t Id);

	/**
	 * @brief Erase all records and create a new empty active sector.
	 *
	 * The clear commits when one sector header under a new clear epoch reaches
	 * the medium. A power loss after that point cannot bring cleared records
	 * back; a power loss before it leaves the store unchanged.
	 *
	 * @return 0 on success or negative errno. -ENOMEM means no sector could be
	 * erased for the commit without losing a record before it, a state only a
	 * refused or interrupted erase leaves; the store is unchanged and a remount
	 * normally restores the spare sector.
	 */
	int Clear(void);

private:
	#pragma pack(push, 4)
	typedef struct __NvmRecord_Sector_Hdr {
		uint32_t	Magic;
		uint32_t	Generation;
		uint32_t	SourceGeneration;
		uint32_t	Epoch;
		uint16_t	SourceSector;
		uint16_t	Version;
		uint16_t	Crc;
		uint8_t		Rsvd[2];
	} NvmRecordSectorHdr_t;

	typedef struct __NvmRecord_Hdr {
		uint32_t	Magic;
		uint32_t	Id;
		uint32_t	Seq;
		uint16_t	Len;
		uint16_t	Crc;
	} NvmRecordHdr_t;
	#pragma pack(pop)

	static_assert(sizeof(NvmRecordSectorHdr_t) == 24, "sector header layout");
	static_assert(sizeof(NvmRecordHdr_t) == 16, "record header layout");

	typedef struct __NvmRecord_Sector_Info {
		bool		Valid;
		bool		Erased;
		bool		Writable;
		bool		GcDone;
		uint32_t	Generation;
		uint32_t	SourceGeneration;
		uint16_t	SourceSector;
		uint32_t	Head;
	} NvmRecordSectorInfo_t;

	typedef struct __NvmRecord_Latest {
		bool		Found;
		bool		Tombstone;
		uint32_t	Seq;
		uint16_t	Len;
		uint16_t	Sector;
		uint32_t	Off;
	} NvmRecordLatest_t;


	int MemRead(uint32_t Off, void *pBuf, uint32_t Len);
	int MemWrite(uint32_t Off, const void *pData, uint32_t Len);
	int MemErase(uint32_t Off);
	uint32_t UnitPad(uint32_t x);
	uint32_t SectorBase(uint16_t Sector);
	uint32_t SectorEnd(uint16_t Sector);
	uint32_t SectorDataStart(uint16_t Sector);
	uint16_t Crc16(const void *pData, uint32_t Len, uint16_t Seed);
	uint16_t SectorHdrCrc(const NvmRecordSectorHdr_t *pHdr);
	uint16_t RecCrc(const NvmRecordHdr_t *pHdr, const void *pData);
	uint32_t RecSize(uint16_t Len);
	bool IsErased(const void *pData, uint32_t Len);
	bool ReadSectorHdr(uint16_t Sector, NvmRecordSectorHdr_t *pHdr);
	bool ReadRecord(uint16_t Sector, uint32_t Off, NvmRecordHdr_t *pHdr, uint8_t *pData);
	void SectorInfoReset(uint16_t Sector);
	bool SectorBodyErased(uint16_t Sector);
	int ScanSector(uint16_t Sector);
	int EraseSector(uint16_t Sector);
	int WriteSectorHdr(uint16_t Sector, uint16_t SourceSector, uint32_t SourceGeneration);
	int AppendToSector(uint16_t Sector, uint32_t Id, uint16_t Len, const void *pData);
	bool FindLatest(uint32_t Id, NvmRecordLatest_t *pLatest);
	bool HasRecordOutsideSector(uint32_t Id, uint16_t ExcludedSector);
	uint32_t SectorCopyBytes(uint16_t Victim);
	int CopyLatestFromSector(uint16_t Victim, uint16_t Destination);
	int CompleteGc(uint16_t Destination);
	int ScanAll(void);
	int RecoverGc(void);
	uint16_t FindErasedSector(void);
	uint16_t ErasedSectorCount(void);
	void SelectActiveSector(void);
	int StartSector(uint16_t Sector);
	int ReclaimSector(uint16_t *pSector);
	int Relocate(uint16_t Source, uint16_t Destination);
	int GarbageCollect(uint32_t Need);
	int EnsureSpace(uint32_t Need);
	int FormatStore(void);
	int Mount(Nvm *pMem);

	Nvm *vpMem = nullptr;
	bool vbReadFailed = false;
	uint32_t vSectorSize;
	uint32_t vWriteGran;
	uint32_t vSectorHdrSize;
	NvmRecordSectorInfo_t vSectors[NVM_RECORD_MAX_SECTORS];
	uint16_t vSectorCount;
	uint16_t vActiveSector;
	uint32_t vNextSeq;
	uint32_t vNextGeneration;
	uint32_t vEpoch;
	bool vSeqFound;
	uint32_t vMaxSeq;
};

#endif
#endif
