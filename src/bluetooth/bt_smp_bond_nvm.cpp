/**-------------------------------------------------------------------------
@file	bt_smp_bond_nvm.cpp

@brief	Persistent bond storage glue over an Nvm.

		The generic SMP bond table keeps bonds in RAM and calls the weak
		BtSmpBondSave / BtSmpBondLoad / BtSmpBondErase hooks. This file
		provides strong overrides backed by the generic transactional NvmRecord.

@author	Hoang Nguyen Hoan
@date	Jun 09, 2026

@license MIT, (c) 2026 I-SYST.
----------------------------------------------------------------------------*/
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <errno.h>
#include <atomic>

#include "bluetooth/bt_smp.h"
#include "bluetooth/bt_bond_store.h"
#include "crypto/icrypto.h"
#include "storage/nvm.h"
#include "storage/nvm_mcu_intrf.h"
#include "storage/nvm_region.h"
#include "bluetooth/bt_app.h"

extern "C" void BtSmpBondPersistComplete(int Slot, const void *pBond,
											 size_t Len, bool Success);

#define BT_SMP_BOND_TRACE

#ifdef BT_SMP_BOND_TRACE
#include "syslog.h"
#define BOND_PRINTF(...)		SysLogPrintf(SysLogGet(), __VA_ARGS__)
#else
#define BOND_PRINTF(...)
#endif

#define BT_SMP_BOND_KEY_BASE	0x42440000u
#define BT_SMP_LOCALID_KEY		(BT_SMP_BOND_KEY_BASE + 0x100u)

static bool s_BondStoreReady;
static bool s_BondStoreArmed;

#ifndef BT_SMP_BOND_REGION_NO
#define BT_SMP_BOND_REGION_NO		0
#endif

static NvmMcuIntrf s_BondIntrf;
static Nvm s_BondMem;

static int BondStoreEnsureReady(void)
{
	if (s_BondStoreArmed == false)
	{
		return -EPERM;
	}
	if (s_BondStoreReady)
	{
		return 0;
	}

	BOND_PRINTF("Bond store: mounting NVM records\r\n");

	if (s_BondIntrf.Init() == false)
	{
		BOND_PRINTF("Bond store: memory interface init failed\r\n");
		return -EIO;
	}

	NvmCfg_t cfg = {};

	if (NvmMcuCfgInit(cfg, BT_SMP_BOND_REGION_NO) == false)
	{
		BOND_PRINTF("Bond store: invalid or absent reserved NVM%d region\r\n",
					BT_SMP_BOND_REGION_NO);

		return -ENODEV;
	}

	BOND_PRINTF("Bond store: linker NVM%d at %08lX size %08lX\r\n",
				BT_SMP_BOND_REGION_NO, (unsigned long)cfg.BaseAddr,
				(unsigned long)cfg.TotalSize);

	BOND_PRINTF("Bond store: dev %lu bytes, erase %lu, sect %lu, page %lu, wr %lu, addr %lu\r\n",
				(unsigned long)cfg.TotalSize, (unsigned long)cfg.EraseSize,
				(unsigned long)cfg.SectorSize, (unsigned long)cfg.PageSize,
				(unsigned long)cfg.WriteGran, (unsigned long)cfg.AddrSize);

	if (s_BondMem.Init(cfg, &s_BondIntrf, 0, 0) == false)
	{
		BOND_PRINTF("Bond store: Nvm init failed\r\n");
		return -EIO;
	}

	BOND_PRINTF("Bond store: Nvm ok, size %lu, sector %lu, wr %lu\r\n",
				(unsigned long)s_BondMem.Size(),
				(unsigned long)s_BondMem.LogicalSectorSize(),
				(unsigned long)s_BondMem.WriteGran());

	uint32_t first = 0;
	int rd = s_BondMem.Read(0, &first, sizeof(first));
	BOND_PRINTF("Bond store: raw [0] = %08lX (read %d)\r\n",
				(unsigned long)first, rd);

	int r = BtBondStoreInit(&s_BondMem);
	if (r != 0)
	{
		BOND_PRINTF("Bond store: mount failed %d\r\n", r);
		return r;
	}

	size_t rsz = BtSmpBondRecordSize();
	if (rsz > BT_BOND_STORE_RECORD_DATA_MAX)
	{
		BOND_PRINTF("Bond store: bond record %u exceeds BT_BOND_STORE_RECORD_DATA_MAX %u, "
					"nothing will persist\r\n",
					(unsigned)rsz, (unsigned)BT_BOND_STORE_RECORD_DATA_MAX);
		return -EINVAL;
	}

	BOND_PRINTF("Bond store: mounted, bond record %u of max %u\r\n",
				(unsigned)rsz, (unsigned)BT_BOND_STORE_RECORD_DATA_MAX);

	s_BondStoreReady = true;
	return 0;
}

#define BT_SMP_BOND_PEND_MAX		32
// Storage failure backoff, in BtSmpBondNvmPoll calls. The ports call it once
// per second from their timer event.
#ifndef BT_SMP_BOND_RETRY_IDLE_CYCLES
#define BT_SMP_BOND_RETRY_IDLE_CYCLES	2
#endif

static std::atomic<uint32_t> s_PendMask;
static std::atomic<bool> s_LocalIdPend;
static std::atomic<bool> s_SaveHandlerQueued;
static std::atomic<uint8_t> s_RetryIdleCycles;
static uint32_t s_PendDropCnt;
static uint32_t s_PendFailCnt;

static void BondSaveHandler(uint32_t Evt, void *pCtx);

static bool BondSavePending(void)
{
	return s_PendMask.load(std::memory_order_acquire) != 0 ||
		s_LocalIdPend.load(std::memory_order_acquire);
}

static void BondSaveDeferRetry(void)
{
	s_RetryIdleCycles.store(BT_SMP_BOND_RETRY_IDLE_CYCLES,
			std::memory_order_release);
}

static void BondSaveSchedule(void)
{
	if (!BondSavePending())
	{
		return;
	}

	bool expected = false;
	if (!s_SaveHandlerQueued.compare_exchange_strong(expected, true,
			std::memory_order_acq_rel, std::memory_order_acquire))
	{
		return;
	}

	if (!BtEvtQue(0, nullptr, BondSaveHandler))
	{
		s_SaveHandlerQueued.store(false, std::memory_order_release);
	}
}

// Declared in bt_bond_store.h. Called by the security module of the port once per
// second. A save that could not be queued is scheduled again on the next call;
// a storage failure waits BT_SMP_BOND_RETRY_IDLE_CYCLES calls first.
void BtSmpBondNvmPoll(void)
{
	uint8_t delay = s_RetryIdleCycles.load(std::memory_order_acquire);
	if (delay != 0)
	{
		s_RetryIdleCycles.store((uint8_t)(delay - 1),
				std::memory_order_release);
		return;
	}

	BondSaveSchedule();
}

void BtSmpBondNvmCheckStatus(void)
{
	if (s_RetryIdleCycles.load(std::memory_order_acquire) == 0)
	{
		BondSaveSchedule();
	}
}

static void BondSaveHandler(uint32_t Evt, void *pCtx)
{
	(void)Evt;
	(void)pCtx;

	s_SaveHandlerQueued.store(false, std::memory_order_release);

	int r = BondStoreEnsureReady();
	if (r != 0)
	{
		uint32_t left = s_PendMask.load(std::memory_order_acquire);
		if (left != 0)
		{
			BOND_PRINTF("Bond store: save mask %08lX held, store not ready %d\r\n",
						(unsigned long)left, r);
		}
		BondSaveDeferRetry();
		return;
	}

	uint8_t rec[BT_BOND_STORE_RECORD_DATA_MAX];
	bool failed = false;

	if (s_LocalIdPend.exchange(false, std::memory_order_acq_rel))
	{
		size_t len = BtSmpLocalIdSerialize(rec, sizeof(rec));
		if (len != 0)
		{
			ssize_t w = BtBondStoreWrite(BT_SMP_LOCALID_KEY, rec, len);
			if (w != (ssize_t)len)
			{
				s_LocalIdPend.store(true, std::memory_order_release);
				failed = true;
				BOND_PRINTF("Bond store: local id save len %u failed %d, still marked\r\n",
							(unsigned)len, (int)w);
			}
		}
	}

	if (!failed)
	{
		for (int slot = 0; slot < BT_SMP_BOND_PEND_MAX; slot++)
		{
			if (s_PendMask.load(std::memory_order_acquire) == 0)
			{
				break;
			}

			uint32_t bit = 1UL << slot;
			uint32_t id = BT_SMP_BOND_KEY_BASE + (uint32_t)slot;
			size_t len;
			ssize_t result;

			if ((s_PendMask.fetch_and(~bit, std::memory_order_acq_rel) & bit) == 0)
			{
				continue;
			}

			// A queued save, delete or retry always uses the current slot.
			// A newly paired peer can already have reused a deleted slot.
			len = BtSmpBondSerialize(slot, rec, sizeof(rec));
			if (len == 0)
			{
				result = BtBondStoreDelete(id);
			}
			else
			{
				result = BtBondStoreWrite(id, rec, len);
				BtSmpBondPersistComplete(slot, rec, len, result == (ssize_t)len);
			}

			if (result != (ssize_t)len)
			{
				s_PendMask.fetch_or(bit, std::memory_order_release);
				s_PendFailCnt++;
				failed = true;
				BOND_PRINTF("Bond store: %s slot %d failed %d, retry pending (%lu)\r\n",
							len ? "save" : "delete", slot, (int)result,
							(unsigned long)s_PendFailCnt);
				break;
			}

			if (len == 0)
			{
				BOND_PRINTF("Bond store: deleted slot %d\r\n", slot);
			}
			else
			{
				BOND_PRINTF("Bond store: save slot %d len %u -> %d\r\n", slot,
							(unsigned)len, (int)result);
			}
		}
	}

	CryptoSecureWipe(rec, sizeof(rec));

	if (failed)
	{
		BondSaveDeferRetry();
	}
	else
	{
		s_RetryIdleCycles.store(0, std::memory_order_release);
	}
}

void BtSmpBondSave(int Slot, const void *pBond, size_t Len)
{
	// The pending mask represents a change, including deletion. Read the
	// actual slot in the queued handler so a later change takes precedence.
	if ((pBond == nullptr && Len != 0) || (pBond != nullptr && !BtSmpBondRecordSizeValid(Len)))
	{
		return;
	}

	if (Slot < 0 || Slot >= BtSmpBondSlotCount() || Slot >= BT_SMP_BOND_PEND_MAX)
	{
		s_PendDropCnt++;
		BOND_PRINTF("Bond store: save slot %d dropped, past the %d that can be "
					"marked, %lu so far\r\n", Slot, BT_SMP_BOND_PEND_MAX,
					(unsigned long)s_PendDropCnt);
		return;
	}

	s_PendMask.fetch_or(1UL << Slot, std::memory_order_release);
	// A new mutation is useful progress and deserves an immediate attempt even
	// when an older storage failure was backing off.
	s_RetryIdleCycles.store(0, std::memory_order_release);
	BondSaveSchedule();
}

void BtSmpLocalIdSave(void)
{
	s_LocalIdPend.store(true, std::memory_order_release);
	s_RetryIdleCycles.store(0, std::memory_order_release);
	BondSaveSchedule();
}

void BtSmpBondLoad(void)
{
	int r;

	// BtSmpInit calls the load hook before the HCI security checks.
	// BtSmpBondNvmInit calls it again after mounting the reserved region.
	if (!s_BondStoreArmed)
	{
		return;
	}
	r = BondStoreEnsureReady();
	if (r != 0)
	{
		BOND_PRINTF("Bond store: load skipped, store not ready %d\r\n", r);
		return;
	}

	int slots = BtSmpBondSlotCount();
	size_t rsz = BtSmpBondRecordSize();
	if (rsz == 0 || rsz > 256)
	{
		BOND_PRINTF("Bond store: load refused, record size %u\r\n", (unsigned)rsz);
		return;
	}

	uint8_t blob[256];
	int found = 0;
	for (int s = 0; s < slots; s++)
	{
		ssize_t n = BtBondStoreRead(BT_SMP_BOND_KEY_BASE + (uint32_t)s, blob, rsz);
		if (n > 0 && BtSmpBondRecordSizeValid((size_t)n))
		{
			BtSmpBondRestore(s, blob, (size_t)n);
			found++;
		}
		else if (n != -ENOENT)
		{
			BOND_PRINTF("Bond store: load slot %d -> %d (want %u)\r\n", s,
						(int)n, (unsigned)rsz);
		}
	}

	size_t isz = BtSmpLocalIdRecordSize();
	ssize_t n = BtBondStoreRead(BT_SMP_LOCALID_KEY, blob, isz);
	if (n == (ssize_t)isz)
	{
		if (BtSmpLocalIdRestore(blob, isz))
		{
			BOND_PRINTF("Bond store: local identity restored\r\n");
		}
		else
		{
			BOND_PRINTF("Bond store: local identity record rejected\r\n");
		}
	}
	else if (n != -ENOENT)
	{
		BOND_PRINTF("Bond store: local identity load -> %d (want %u)\r\n",
					(int)n, (unsigned)isz);
	}

	BOND_PRINTF("Bond store: load done, %d of %d slots restored\r\n", found, slots);
}

void BtSmpBondErase(void)
{
	if (BondStoreEnsureReady() != 0)
	{
		return;
	}

	int r = BtBondStoreClear();
	if (r != 0)
	{
		BOND_PRINTF("Bond store: clear failed %d, the stored bonds may or may not "
					"be gone\r\n", r);
	}
}

int BtSmpBondNvmInit(void)
{
	BOND_PRINTF("Bond store: BtSmpBondNvmInit, arming the store\r\n");

	if (BtSmpBondSlotCount() > BT_SMP_BOND_PEND_MAX)
	{
		BOND_PRINTF("Bond store: %d bond slots, only %d can be marked, refusing\r\n",
					BtSmpBondSlotCount(), BT_SMP_BOND_PEND_MAX);
		return -ENOTSUP;
	}

	s_BondStoreArmed = true;

	int r = BondStoreEnsureReady();
	if (r != 0)
	{
		BOND_PRINTF("Bond store: init failed %d, bonds will not survive a reset\r\n", r);
		return r;
	}

	BtSmpBondLoad();
	BondSaveHandler(0, nullptr);

	return 0;
}
