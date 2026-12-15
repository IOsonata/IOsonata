/**-------------------------------------------------------------------------
@file	bt_smp_bond.cpp

@brief	Simple bond store for the SMP layer.

Persists the keys produced by a successful pairing so a later reconnection
can re-encrypt the link with the stored LTK instead of pairing again.

This implementation keeps the bond table in RAM. A platform that wants the
bonds to survive a reset replaces BtSmpBondSave / BtSmpBondLoad with a
flash-backed implementation. The stored blob is versioned and protected by a
CRC, and the restore path copies it into aligned storage before validation.

For LE Secure Connections the LTK is derived (EDIV and Rand are zero), so a
bond is matched by the peer address used on the link. Legacy bonds carry the
distributed EDIV/Rand and are matched on those first.

@author	Hoang Nguyen Hoan
@date	Jul. 17, 2026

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
#include <stdint.h>
#include <string.h>
#include <atomic>

#include "coredev/interrupt.h"
#include "bluetooth/bt_smp.h"
#include "bluetooth/bt_peer.h"
#include "bluetooth/bt_dev.h"
#include "bluetooth/bt_gap.h"

#ifndef BT_SMP_BOND_MAX
#define BT_SMP_BOND_MAX		8
#endif

// Signed-write counters cannot be written from a high-priority Bluetooth event
// on targets whose NVM needs a lower-priority radio-arbitration callback. Reserve
// a small range ahead of the receive counter instead. The exclusive range end
// is committed before any counter in the range is accepted; after reset the
// receiver starts at that end, so every counter that might have been accepted
// before the reset is skipped.
#ifndef BT_SMP_SIGN_COUNTER_WINDOW
#define BT_SMP_SIGN_COUNTER_WINDOW		32U
#endif

#ifndef BT_SMP_SIGN_COUNTER_REFILL
#define BT_SMP_SIGN_COUNTER_REFILL		8U
#endif

#if BT_SMP_SIGN_COUNTER_WINDOW == 0 || \
	BT_SMP_SIGN_COUNTER_REFILL >= BT_SMP_SIGN_COUNTER_WINDOW
#error "BT_SMP_SIGN_COUNTER_WINDOW must be nonzero and REFILL must be smaller"
#endif

#define BT_SMP_BOND_RECORD_MAGIC		0x424D5053U	// "SMPB" little-endian
#define BT_SMP_BOND_RECORD_VERSION_V1	1U
#define BT_SMP_BOND_RECORD_VERSION_V2	2U
#define BT_SMP_BOND_RECORD_VERSION		3U

// Versions 1 and 2 predate the second legacy LTK direction. Keep their exact
// target-ABI layout here so an installed 0.13 prerelease can migrate its bond
// records instead of forcing every peer to pair again.
typedef struct __Bt_Smp_Keys_V2 {
	uint8_t  Ltk[16];
	uint8_t  Irk[16];
	uint8_t  Csrk[16];
	uint64_t Rand;
	uint16_t Ediv;
	uint8_t  EncKeySize;
	uint8_t  IdAddrType;
	uint8_t  IdAddr[6];
	bool     bAuthenticated;
	bool     bSc;
	bool     bValid;
} BtSmpKeysV2_t;

typedef struct __Bt_Smp_Bond_V2 {
	bool		bValid;
	uint8_t		PeerAddrType;
	uint8_t		PeerAddr[6];
	BtSmpKeysV2_t Keys;
	uint8_t		NbCccd;
	BtGattCccdState_t Cccd[BT_GATT_CCCD_STATE_MAX];
	uint32_t	SignCounter;
} BtSmpBondV2_t;

typedef struct __Bt_Smp_Bond_Record_V2 {
	uint32_t	Magic;
	uint16_t	Version;
	uint16_t	Length;
	uint32_t	Crc;
	BtSmpBondV2_t Bond;
} BtSmpBondRecordV2_t;

typedef struct __Bt_Smp_Bond {
	bool		bValid;			//!< Slot in use
	uint8_t		PeerAddrType;	//!< Peer address type used on the link
	uint8_t		PeerAddr[6];	//!< Peer address used on the link (match key)
	BtSmpKeys_t	Keys;			//!< Stored key set (LTK, IRK, identity, ...)
	uint8_t		NbCccd;			//!< Number of persisted CCCD entries
	BtGattCccdState_t Cccd[BT_GATT_CCCD_STATE_MAX];
	uint32_t	SignCounter;	//!< Exclusive durable signed-write counter high-water mark
} BtSmpBond_t;

typedef struct __Bt_Smp_Bond_Record {
	uint32_t	Magic;
	uint16_t	Version;
	uint16_t	Length;
	uint32_t	Crc;
	BtSmpBond_t	Bond;
} BtSmpBondRecord_t;

typedef struct __Bt_Smp_Sign_State {
	std::atomic<uint32_t> Next;		//!< Lowest counter accepted in this boot
	std::atomic<uint32_t> DurableHigh;	//!< Exclusive end already committed to NVM
	std::atomic<uint32_t> PendingHigh;	//!< Exclusive end included in the next save
	std::atomic<bool> Ready;			//!< At least one durably reserved counter remains
} BtSmpSignState_t;

// Bond table storage. It is reached only through the two pointers below,
// which BtSmpBondTableAttach sets. The functions that can put a bond in the
// table (BtSmpBondAdd, BtSmpBondRestore) are the only callers, so a build
// that never stores a bond does not link the storage. The lookups called by
// the generic GATT, GAP and ATT layers find no bond while it is not attached.
static BtSmpBond_t s_BtSmpBondMem[BT_SMP_BOND_MAX];
static BtSmpSignState_t s_BtSmpSignMem[BT_SMP_BOND_MAX];
static BtSmpBond_t *s_pBtSmpBondTable = nullptr;
static BtSmpSignState_t *s_pBtSmpSignState = nullptr;

#if !defined(__arm__)
static std::atomic_flag s_BtSmpBondTableLock = ATOMIC_FLAG_INIT;
#endif

static uint32_t BtSmpBondTableEnter(void)
{
#if defined(__arm__)
	return DisableInterrupt();
#else
	while (s_BtSmpBondTableLock.test_and_set(std::memory_order_acquire))
	{
	}
	return 0;
#endif
}

static void BtSmpBondTableExit(uint32_t State)
{
#if defined(__arm__)
	EnableInterrupt(State);
#else
	(void)State;
	s_BtSmpBondTableLock.clear(std::memory_order_release);
#endif
}

static bool BtSmpBondEqualCT(const uint8_t *a, const uint8_t *b, size_t len)
{
	uint8_t diff = 0;
	for (size_t i = 0; i < len; i++)
	{
		diff |= (uint8_t)(a[i] ^ b[i]);
	}
	return diff == 0;
}

static uint32_t BtSmpBondCrc32(const void *pData, size_t Len)
{
	const uint8_t *p = (const uint8_t *)pData;
	uint32_t crc = 0xFFFFFFFFU;
	for (size_t i = 0; i < Len; i++)
	{
		crc ^= p[i];
		for (int bit = 0; bit < 8; bit++)
		{
			uint32_t mask = 0U - (crc & 1U);
			crc = (crc >> 1) ^ (0xEDB88320U & mask);
		}
	}
	return ~crc;
}

static bool BtSmpBondKeyPresent(const uint8_t Key[16])
{
	if (Key == nullptr)
	{
		return false;
	}
	uint8_t nz = 0;
	for (int i = 0; i < 16; i++)
	{
		nz |= Key[i];
	}
	return nz != 0;
}

static bool BtSmpBondHasCsrk(const BtSmpBond_t *pBond)
{
	if (pBond == nullptr)
	{
		return false;
	}

	uint8_t nz = 0;
	for (int i = 0; i < 16; i++)
	{
		nz |= pBond->Keys.Csrk[i];
	}
	return nz != 0;
}

static bool BtSmpBondHasIrk(const BtSmpBond_t *pBond)
{
	if (pBond == nullptr)
	{
		return false;
	}

	uint8_t nz = 0;
	for (int i = 0; i < 16; i++)
	{
		nz |= pBond->Keys.Irk[i];
	}
	return nz != 0;
}

static void BtSmpBondOpsAttach(void);

static void BtSmpBondTableAttach(void)
{
	s_pBtSmpSignState = s_BtSmpSignMem;
	s_pBtSmpBondTable = s_BtSmpBondMem;
	BtSmpBondOpsAttach();
}

static void BtSmpSignStateReset(int Slot, uint32_t Next, uint32_t DurableHigh)
{
	if (Slot < 0 || Slot >= BT_SMP_BOND_MAX || s_pBtSmpSignState == nullptr)
	{
		return;
	}

	s_pBtSmpSignState[Slot].Next.store(Next);
	s_pBtSmpSignState[Slot].DurableHigh.store(DurableHigh);
	s_pBtSmpSignState[Slot].PendingHigh.store(0U);
	s_pBtSmpSignState[Slot].Ready.store(false);
}

static uint32_t BtSmpSignNextHigh(uint32_t High)
{
	if (High >= UINT32_MAX - BT_SMP_SIGN_COUNTER_WINDOW)
	{
		return UINT32_MAX;
	}
	return High + BT_SMP_SIGN_COUNTER_WINDOW;
}

__attribute__((weak)) void BtSmpBondSave(int Slot, const void *pBond, size_t Len)
{
	(void)Slot;
	(void)pBond;
	(void)Len;
}

__attribute__((weak)) void BtSmpBondLoad(void)
{
}

__attribute__((weak)) void BtSmpBondErase(void)
{
}

int BtSmpBondSlotCount(void)
{
	return BT_SMP_BOND_MAX;
}

size_t BtSmpBondRecordSize(void)
{
	return sizeof(BtSmpBondRecord_t);
}

bool BtSmpBondRecordSizeValid(size_t Len)
{
	return Len == sizeof(BtSmpBondRecord_t) ||
		   Len == sizeof(BtSmpBondRecordV2_t);
}

// Build one coherent slot image. The deferred persistence path can run from a
// different context than the Bluetooth event that changes the slot. On Arm,
// the short copy window masks interrupts; host tests use an atomic flag. CRC
// calculation and NVM work remain outside the protected window.
size_t BtSmpBondSerialize(int Slot, void *pBuff, size_t BuffLen)
{
	if (Slot < 0 || Slot >= BT_SMP_BOND_MAX || pBuff == nullptr ||
		BuffLen < sizeof(BtSmpBondRecord_t) || s_pBtSmpBondTable == nullptr)
	{
		return 0;
	}

	BtSmpBondRecord_t record;
	memset(&record, 0, sizeof(record));
	record.Magic = BT_SMP_BOND_RECORD_MAGIC;
	record.Version = BT_SMP_BOND_RECORD_VERSION;
	record.Length = (uint16_t)sizeof(record);

	uint32_t state = BtSmpBondTableEnter();
	if (!s_pBtSmpBondTable[Slot].bValid)
	{
		BtSmpBondTableExit(state);
		return 0;
	}
	memcpy(&record.Bond, &s_pBtSmpBondTable[Slot], sizeof(record.Bond));
	uint32_t durable = s_pBtSmpSignState[Slot].DurableHigh.load();
	uint32_t pending = s_pBtSmpSignState[Slot].PendingHigh.load();
	record.Bond.SignCounter = pending > durable ? pending : durable;
	BtSmpBondTableExit(state);

	record.Crc = 0U;
	record.Crc = BtSmpBondCrc32(&record, sizeof(record));

	memcpy(pBuff, &record, sizeof(record));
	CryptoSecureWipe(&record, sizeof(record));

	return sizeof(record);
}

static void BtSmpBondPersist(int Slot)
{
	BtSmpBondRecord_t record;

	size_t len = BtSmpBondSerialize(Slot, &record, sizeof(record));
	if (len > 0)
	{
		BtSmpBondSave(Slot, &record, len);
	}
	CryptoSecureWipe(&record, sizeof(record));
}

static bool BtSmpSignCounterPrepare(int Slot)
{
	if (Slot < 0 || Slot >= BT_SMP_BOND_MAX || s_pBtSmpBondTable == nullptr ||
		!BtSmpBondHasCsrk(&s_pBtSmpBondTable[Slot]))
	{
		return false;
	}

	BtSmpSignState_t &state = s_pBtSmpSignState[Slot];
	uint32_t durable = state.DurableHigh.load();
	uint32_t pending = state.PendingHigh.load();
	uint32_t next = state.Next.load();

	if (pending > durable || durable == UINT32_MAX)
	{
		return false;
	}

	if (state.Ready.load() && next < durable &&
		(durable - next) > BT_SMP_SIGN_COUNTER_REFILL)
	{
		return false;
	}

	uint32_t high = BtSmpSignNextHigh(durable);
	if (high <= durable)
	{
		return false;
	}

	state.PendingHigh.store(high);
	return true;
}

extern "C" void BtSmpBondPersistComplete(int Slot, const void *pBond,
											 size_t Len, bool Success)
{
	if (!Success || Slot < 0 || Slot >= BT_SMP_BOND_MAX || pBond == nullptr ||
		Len != sizeof(BtSmpBondRecord_t) || s_pBtSmpBondTable == nullptr)
	{
		return;
	}

	BtSmpBondRecord_t record;
	memcpy(&record, pBond, sizeof(record));
	uint32_t savedCrc = record.Crc;
	record.Crc = 0U;

	bool valid = record.Magic == BT_SMP_BOND_RECORD_MAGIC &&
		record.Version == BT_SMP_BOND_RECORD_VERSION &&
		record.Length == sizeof(record) &&
		savedCrc == BtSmpBondCrc32(&record, sizeof(record));

	uint32_t state = BtSmpBondTableEnter();
	BtSmpBond_t *pLive = &s_pBtSmpBondTable[Slot];
	if (valid)
	{
		valid = pLive->bValid &&
			pLive->PeerAddrType == record.Bond.PeerAddrType &&
			memcmp(pLive->PeerAddr, record.Bond.PeerAddr, 6) == 0 &&
			memcmp(pLive->Keys.Csrk, record.Bond.Keys.Csrk, 16) == 0;
	}

	if (valid)
	{
		BtSmpSignState_t &signState = s_pBtSmpSignState[Slot];
		uint32_t committed = record.Bond.SignCounter;
		uint32_t durable = signState.DurableHigh.load();

		if (committed > durable)
		{
			signState.DurableHigh.store(committed);
			pLive->SignCounter = committed;
			durable = committed;
		}

		uint32_t pending = signState.PendingHigh.load();
		if (pending != 0U && pending <= durable)
		{
			signState.PendingHigh.store(0U);
		}

		signState.Ready.store(BtSmpBondHasCsrk(pLive) &&
							 signState.Next.load() < durable);
	}
	BtSmpBondTableExit(state);

	CryptoSecureWipe(&record, sizeof(record));
}

static bool BtSmpBondFieldsValid(const BtSmpBond_t *p)
{
	return p != nullptr && p->bValid && p->Keys.bValid &&
		p->NbCccd <= BT_GATT_CCCD_STATE_MAX &&
		p->PeerAddrType <= BTADDR_TYPE_RANDOM_STATIC &&
		p->Keys.EncKeySize >= BT_SMP_CFG_MIN_ENC_KEY_SIZE &&
		p->Keys.EncKeySize <= BT_SMP_MAX_ENC_KEY_SIZE;
}

static bool BtSmpBondFieldsV2Valid(const BtSmpBondV2_t *p)
{
	return p != nullptr && p->bValid && p->Keys.bValid &&
		p->NbCccd <= BT_GATT_CCCD_STATE_MAX &&
		p->PeerAddrType <= BTADDR_TYPE_RANDOM_STATIC &&
		p->Keys.EncKeySize >= BT_SMP_CFG_MIN_ENC_KEY_SIZE &&
		p->Keys.EncKeySize <= BT_SMP_MAX_ENC_KEY_SIZE;
}

static void BtSmpBondV2Convert(BtSmpBond_t *pDst, const BtSmpBondV2_t *pSrc)
{
	memset(pDst, 0, sizeof(*pDst));
	pDst->bValid = pSrc->bValid;
	pDst->PeerAddrType = pSrc->PeerAddrType;
	memcpy(pDst->PeerAddr, pSrc->PeerAddr, sizeof(pDst->PeerAddr));
	memcpy(pDst->Keys.Ltk, pSrc->Keys.Ltk, sizeof(pDst->Keys.Ltk));
	memcpy(pDst->Keys.Irk, pSrc->Keys.Irk, sizeof(pDst->Keys.Irk));
	memcpy(pDst->Keys.Csrk, pSrc->Keys.Csrk, sizeof(pDst->Keys.Csrk));
	pDst->Keys.Rand = pSrc->Keys.Rand;
	pDst->Keys.Ediv = pSrc->Keys.Ediv;
	pDst->Keys.EncKeySize = pSrc->Keys.EncKeySize;
	pDst->Keys.IdAddrType = pSrc->Keys.IdAddrType;
	memcpy(pDst->Keys.IdAddr, pSrc->Keys.IdAddr, sizeof(pDst->Keys.IdAddr));
	pDst->Keys.bAuthenticated = pSrc->Keys.bAuthenticated;
	pDst->Keys.bSc = pSrc->Keys.bSc;
	pDst->Keys.bValid = pSrc->Keys.bValid;
	pDst->NbCccd = pSrc->NbCccd;
	memcpy(pDst->Cccd, pSrc->Cccd, sizeof(pDst->Cccd));
	pDst->SignCounter = pSrc->SignCounter;
}

void BtSmpBondRestore(int Slot, const void *pBond, size_t Len)
{
	if (Slot < 0 || Slot >= BT_SMP_BOND_MAX || pBond == nullptr ||
		!BtSmpBondRecordSizeValid(Len))
	{
		return;
	}

	BtSmpBondTableAttach();

	BtSmpBond_t restored;
	memset(&restored, 0, sizeof(restored));
	bool valid = false;
	bool migrate = false;
	bool retireCsrk = false;

	if (Len == sizeof(BtSmpBondRecord_t))
	{
		BtSmpBondRecord_t record;
		memcpy(&record, pBond, sizeof(record));
		uint32_t savedCrc = record.Crc;
		record.Crc = 0U;
		valid = record.Magic == BT_SMP_BOND_RECORD_MAGIC &&
			record.Version == BT_SMP_BOND_RECORD_VERSION &&
			record.Length == sizeof(record) &&
			savedCrc == BtSmpBondCrc32(&record, sizeof(record)) &&
			BtSmpBondFieldsValid(&record.Bond);
		if (valid)
		{
			restored = record.Bond;
		}
		CryptoSecureWipe(&record, sizeof(record));
	}
	else
	{
		BtSmpBondRecordV2_t record;
		memcpy(&record, pBond, sizeof(record));
		uint32_t savedCrc = record.Crc;
		record.Crc = 0U;
		bool oldVersion = record.Version == BT_SMP_BOND_RECORD_VERSION_V1 ||
			record.Version == BT_SMP_BOND_RECORD_VERSION_V2;
		valid = record.Magic == BT_SMP_BOND_RECORD_MAGIC && oldVersion &&
			record.Length == sizeof(record) &&
			savedCrc == BtSmpBondCrc32(&record, sizeof(record)) &&
			BtSmpBondFieldsV2Valid(&record.Bond);
		if (valid)
		{
			BtSmpBondV2Convert(&restored, &record.Bond);
			migrate = true;
			retireCsrk = record.Version == BT_SMP_BOND_RECORD_VERSION_V1;
		}
		CryptoSecureWipe(&record, sizeof(record));
	}

	bool persist = false;
	uint32_t state = BtSmpBondTableEnter();
	memset(&s_pBtSmpBondTable[Slot], 0, sizeof(s_pBtSmpBondTable[Slot]));
	BtSmpSignStateReset(Slot, 0U, 0U);

	if (valid)
	{
		memcpy(&s_pBtSmpBondTable[Slot], &restored, sizeof(restored));

		if (retireCsrk)
		{
			CryptoSecureWipe(s_pBtSmpBondTable[Slot].Keys.Csrk, 16);
			s_pBtSmpBondTable[Slot].SignCounter = 0U;
		}
		else
		{
			uint32_t high = s_pBtSmpBondTable[Slot].SignCounter;
			BtSmpSignStateReset(Slot, high, high);
			persist = BtSmpSignCounterPrepare(Slot);
		}
		persist = persist || migrate;
	}
	BtSmpBondTableExit(state);
	CryptoSecureWipe(&restored, sizeof(restored));

	if (persist)
	{
		BtSmpBondPersist(Slot);
	}
}

static bool BtSmpAddrIsRpa(uint8_t AddrType, const uint8_t Addr[6])
{
	if (Addr == nullptr || AddrType != BTADDR_TYPE_RAND)
	{
		return false;
	}
	return (Addr[5] & 0xC0) == 0x40;
}

static bool BtSmpAddrIdentityType(uint8_t AddrType, const uint8_t Addr[6],
								 uint8_t *pIdentityType)
{
	if (Addr == nullptr || pIdentityType == nullptr)
	{
		return false;
	}

	switch (AddrType)
	{
		case BTADDR_TYPE_PUBLIC:
		case BTADDR_TYPE_RESOLV:
			*pIdentityType = BTADDR_TYPE_PUBLIC;
			return true;

		case BTADDR_TYPE_RANDOM_STATIC:
			*pIdentityType = BTADDR_TYPE_RAND;
			return true;

		case BTADDR_TYPE_RAND:
			if ((Addr[5] & 0xC0) == 0xC0)
			{
				*pIdentityType = BTADDR_TYPE_RAND;
				return true;
			}
			break;

		default:
			break;
	}

	return false;
}

// The caller holds the bond table lock.
static bool BtSmpBondPeerCopy(const BtSmpBond_t *pBond, uint8_t *pType,
							  uint8_t Addr[6], uint8_t *pIrk)
{
	uint8_t type;
	const uint8_t *addr;
	static const uint8_t zero[6] = {};

	if (!pBond->bValid || (pIrk && !BtSmpBondHasIrk(pBond)))
	{
		return false;
	}

	addr = pBond->PeerAddr;
	if (BtSmpBondHasIrk(pBond) && memcmp(pBond->Keys.IdAddr, zero, 6) &&
		BtSmpAddrIdentityType(pBond->Keys.IdAddrType, pBond->Keys.IdAddr, &type))
	{
		addr = pBond->Keys.IdAddr;
	}
	else if (!memcmp(addr, zero, 6) ||
			 !BtSmpAddrIdentityType(pBond->PeerAddrType, addr, &type))
	{
		if (pIrk)
		{
			return false;
		}
		type = pBond->PeerAddrType;
	}

	*pType = type;
	memcpy(Addr, addr, 6);
	if (pIrk)
	{
		memcpy(pIrk, pBond->Keys.Irk, 16);
	}
	return true;
}

static bool BtSmpBondPeerRead(int Slot, uint8_t *pType, uint8_t Addr[6], uint8_t *pIrk)
{
	uint32_t state;
	bool valid;

	if (Slot < 0 || Slot >= BT_SMP_BOND_MAX || !pType || !Addr || !s_pBtSmpBondTable)
	{
		return false;
	}
	state = BtSmpBondTableEnter();
	valid = BtSmpBondPeerCopy(&s_pBtSmpBondTable[Slot], pType, Addr, pIrk);
	BtSmpBondTableExit(state);
	return valid;
}

bool BtSmpBondIdentityGet(int Slot, uint8_t *pAddrType, uint8_t Addr[6],
						 uint8_t Irk[16])
{
	return Irk && BtSmpBondPeerRead(Slot, pAddrType, Addr, Irk);
}

bool BtSmpBondPeerGet(int Slot, uint8_t *pAddrType, uint8_t Addr[6])
{
	return BtSmpBondPeerRead(Slot, pAddrType, Addr, nullptr);
}

static int BtSmpBondFindByAddr(uint8_t AddrType, const uint8_t Addr[6])
{
	if (s_pBtSmpBondTable == nullptr)
	{
		// No bond was ever added or restored
		return -1;
	}

	for (int i = 0; i < BT_SMP_BOND_MAX; i++)
	{
		if (s_pBtSmpBondTable[i].bValid &&
			s_pBtSmpBondTable[i].PeerAddrType == AddrType &&
			memcmp(s_pBtSmpBondTable[i].PeerAddr, Addr, 6) == 0)
		{
			return i;
		}
	}

	uint8_t identityType;
	if (BtSmpAddrIdentityType(AddrType, Addr, &identityType))
	{
		for (int i = 0; i < BT_SMP_BOND_MAX; i++)
		{
			BtSmpBond_t *pBond = &s_pBtSmpBondTable[i];
			if (!pBond->bValid)
			{
				continue;
			}

			uint8_t storedType;
			if (BtSmpAddrIdentityType(pBond->PeerAddrType,
									  pBond->PeerAddr, &storedType) &&
				storedType == identityType &&
				memcmp(pBond->PeerAddr, Addr, 6) == 0)
			{
				return i;
			}

			if (BtSmpBondHasIrk(pBond) &&
				pBond->Keys.IdAddrType == identityType &&
				memcmp(pBond->Keys.IdAddr, Addr, 6) == 0)
			{
				return i;
			}
		}
	}

	if (BtSmpAddrIsRpa(AddrType, Addr))
	{
		for (int i = 0; i < BT_SMP_BOND_MAX; i++)
		{
			if (s_pBtSmpBondTable[i].bValid &&
				BtSmpRpaResolve(s_pBtSmpBondTable[i].Keys.Irk, Addr))
			{
				return i;
			}
		}
	}
	return -1;
}

static int BtSmpBondFind(uint16_t ConnHdl, uint64_t Rand, uint16_t Ediv)
{
	if (s_pBtSmpBondTable == nullptr)
	{
		// No bond was ever added or restored
		return -1;
	}

	if (Ediv != 0U || Rand != 0U)
	{
		// A controller LTK request names the LTK this device distributed
		// while it was the peripheral. The peer-distributed tuple is used
		// when this device later acts as the central and starts encryption.
		for (int i = 0; i < BT_SMP_BOND_MAX; i++)
		{
			if (s_pBtSmpBondTable[i].bValid &&
				!s_pBtSmpBondTable[i].Keys.bSc &&
				s_pBtSmpBondTable[i].Keys.LocalEdiv == Ediv &&
				s_pBtSmpBondTable[i].Keys.LocalRand == Rand)
			{
				return i;
			}
		}
		return -1;
	}

	BtDevice_t *pPeer = BtPeerFindByHdl(ConnHdl);
	return pPeer != nullptr ?
		BtSmpBondFindByAddr(pPeer->Conn.PeerAddrType, pPeer->Conn.PeerAddr) : -1;
}

// ---------------------------------------------------------------------------
// Repeated pairing attempts (Core Vol 3 Part H 2.3.6)
// ---------------------------------------------------------------------------
// The Core rule is claimant/identity scoped, not connection-handle scoped.
// Keep the backoff in RAM across disconnects. This deliberately is not written
// to NVM: an unauthenticated radio peer must not be able to consume flash
// endurance by intentionally failing pairing.

typedef struct __Bt_Smp_Repeat_Entry {
	bool InUse;
	uint8_t AddrType;
	uint8_t Addr[6];
	uint8_t Level;			//!< exponent for the next failed pairing
	uint32_t LastFailure;
	uint32_t NextAllowed;
} BtSmpRepeatEntry_t;

static BtSmpRepeatEntry_t s_BtSmpRepeat[BT_SMP_REPEAT_TRACK_MAX];
// Used only when every exact identity slot still has an active penalty. This
// prevents address churn from evicting a claimant that is inside its required
// waiting interval. It is intentionally shared: saturation is already an
// attack condition, so fail closed briefly rather than weaken an existing
// identity penalty.
static BtSmpRepeatEntry_t s_BtSmpRepeatOverflow;

static bool BtSmpTimeBefore(uint32_t Now, uint32_t Deadline)
{
	return (int32_t)(Now - Deadline) < 0;
}

static bool BtSmpRepeatAddrZero(const uint8_t Addr[6])
{
	uint8_t v = 0;
	for (int i = 0; i < 6; i++) { v |= Addr[i]; }
	return v == 0;
}

static uint32_t BtSmpRepeatWait(uint8_t Level)
{
	uint32_t wait = BT_SMP_REPEAT_MIN_WAIT_MS;
	while (Level-- != 0U && wait < BT_SMP_REPEAT_MAX_WAIT_MS)
	{
		if (wait > BT_SMP_REPEAT_MAX_WAIT_MS / 2U)
		{
			return BT_SMP_REPEAT_MAX_WAIT_MS;
		}
		wait *= 2U;
	}
	return wait > BT_SMP_REPEAT_MAX_WAIT_MS ? BT_SMP_REPEAT_MAX_WAIT_MS : wait;
}

// Reduce the future penalty exponentially after quiet periods. The current
// deadline is never extended by maintenance; with the default one-hour decay
// and one-hour maximum it has already expired before the first decay step.
static void BtSmpRepeatDecay(BtSmpRepeatEntry_t *p, uint32_t Now)
{
	if (p == nullptr || !p->InUse || p->Level == 0U)
	{
		return;
	}

	uint32_t quiet = Now - p->LastFailure;
	uint32_t steps = quiet / BT_SMP_REPEAT_DECAY_MS;
	if (steps == 0U)
	{
		return;
	}

	uint8_t dec = steps > p->Level ? p->Level : (uint8_t)steps;
	p->Level = (uint8_t)(p->Level - dec);
	p->LastFailure += (uint32_t)dec * BT_SMP_REPEAT_DECAY_MS;
}

// An identity address names the same claimant whatever HCI type reports it:
// public and resolved public as BTADDR_TYPE_PUBLIC, random static as
// BTADDR_TYPE_RAND. Private addresses are left as they are.
static void BtSmpRepeatCanonical(uint8_t *pType, const uint8_t Addr[6])
{
	uint8_t idType;
	if (BtSmpAddrIdentityType(*pType, Addr, &idType))
	{
		*pType = idType;
	}
}

// Caller holds the bond/attempt lock. A known RPA is resolved by the bond
// table. Once an identity address was distributed use that stable identity,
// so a later connection on a different RPA reaches the same penalty. Without
// a bond the address is used in its canonical form, so that a penalty moved
// to an identity distributed without an IRK (or with a zero IRK) is found
// again when the peer connects with that identity address.
static void BtSmpRepeatNormalizeLocked(uint8_t *pType, uint8_t Addr[6])
{
	int slot = BtSmpBondFindByAddr(*pType, Addr);
	if (slot < 0 || s_pBtSmpBondTable == nullptr)
	{
		BtSmpRepeatCanonical(pType, Addr);
		return;
	}

	const BtSmpBond_t *pBond = &s_pBtSmpBondTable[slot];
	uint8_t idType;
	if (!BtSmpRepeatAddrZero(pBond->Keys.IdAddr) &&
		BtSmpAddrIdentityType(pBond->Keys.IdAddrType, pBond->Keys.IdAddr, &idType))
	{
		*pType = idType;
		memcpy(Addr, pBond->Keys.IdAddr, 6);
	}
	else if (BtSmpAddrIdentityType(pBond->PeerAddrType, pBond->PeerAddr, &idType))
	{
		*pType = idType;
		memcpy(Addr, pBond->PeerAddr, 6);
	}
}

static bool BtSmpRepeatRawIdentity(uint16_t ConnHdl, uint8_t *pType, uint8_t Addr[6])
{
	BtDevice_t *pPeer = BtPeerFindByHdl(ConnHdl);
	if (pPeer == nullptr || pType == nullptr || Addr == nullptr)
	{
		return false;
	}
	*pType = pPeer->Conn.PeerAddrType;
	memcpy(Addr, pPeer->Conn.PeerAddr, 6);
	return true;
}

static int BtSmpRepeatFind(uint8_t Type, const uint8_t Addr[6])
{
	for (int i = 0; i < BT_SMP_REPEAT_TRACK_MAX; i++)
	{
		if (s_BtSmpRepeat[i].InUse && s_BtSmpRepeat[i].AddrType == Type &&
			memcmp(s_BtSmpRepeat[i].Addr, Addr, 6) == 0)
		{
			return i;
		}
	}
	return -1;
}

static void BtSmpRepeatRecordFailure(BtSmpRepeatEntry_t *p, uint32_t Now)
{
	BtSmpRepeatDecay(p, Now);
	uint32_t wait = BtSmpRepeatWait(p->Level);
	p->LastFailure = Now;
	p->NextAllowed = Now + wait;

	if (p->Level != 0xFFU)
	{
		uint8_t next = (uint8_t)(p->Level + 1U);
		if (BtSmpRepeatWait(next) > wait)
		{
			p->Level = next;
		}
	}
}

bool BtSmpPairingAttemptAllowed(uint16_t ConnHdl, uint32_t Now)
{
	uint8_t type;
	uint8_t addr[6];
	if (!BtSmpRepeatRawIdentity(ConnHdl, &type, addr))
	{
		return false;
	}

	uint32_t state = BtSmpBondTableEnter();
	BtSmpRepeatNormalizeLocked(&type, addr);
	int i = BtSmpRepeatFind(type, addr);
	bool allowed;
	if (i >= 0)
	{
		BtSmpRepeatDecay(&s_BtSmpRepeat[i], Now);
		allowed = !BtSmpTimeBefore(Now, s_BtSmpRepeat[i].NextAllowed);
	}
	else
	{
		BtSmpRepeatDecay(&s_BtSmpRepeatOverflow, Now);
		allowed = !s_BtSmpRepeatOverflow.InUse ||
			!BtSmpTimeBefore(Now, s_BtSmpRepeatOverflow.NextAllowed);
	}
	BtSmpBondTableExit(state);
	return allowed;
}

void BtSmpPairingAttemptFailed(uint16_t ConnHdl, uint32_t Now)
{
	uint8_t type;
	uint8_t addr[6];
	if (!BtSmpRepeatRawIdentity(ConnHdl, &type, addr))
	{
		return;
	}

	uint32_t state = BtSmpBondTableEnter();
	BtSmpRepeatNormalizeLocked(&type, addr);
	int i = BtSmpRepeatFind(type, addr);
	if (i < 0)
	{
		// Never evict a claimant whose waiting interval is still active. A
		// different-address attacker could otherwise cycle through the bounded
		// table and erase its own earlier penalty. Prefer a free slot, then the
		// oldest expired slot.
		uint32_t oldestAge = 0;
		int victim = -1;
		for (int n = 0; n < BT_SMP_REPEAT_TRACK_MAX; n++)
		{
			if (!s_BtSmpRepeat[n].InUse)
			{
				victim = n;
				break;
			}

			BtSmpRepeatDecay(&s_BtSmpRepeat[n], Now);
			if (!BtSmpTimeBefore(Now, s_BtSmpRepeat[n].NextAllowed))
			{
				uint32_t age = Now - s_BtSmpRepeat[n].LastFailure;
				if (victim < 0 || age > oldestAge)
				{
					victim = n;
					oldestAge = age;
				}
			}
		}

		if (victim < 0)
		{
			if (!s_BtSmpRepeatOverflow.InUse)
			{
				memset(&s_BtSmpRepeatOverflow, 0, sizeof(s_BtSmpRepeatOverflow));
				s_BtSmpRepeatOverflow.InUse = true;
			}
			BtSmpRepeatRecordFailure(&s_BtSmpRepeatOverflow, Now);
			BtSmpBondTableExit(state);
			return;
		}

		i = victim;
		memset(&s_BtSmpRepeat[i], 0, sizeof(s_BtSmpRepeat[i]));
		s_BtSmpRepeat[i].InUse = true;
		s_BtSmpRepeat[i].AddrType = type;
		memcpy(s_BtSmpRepeat[i].Addr, addr, 6);
	}

	BtSmpRepeatRecordFailure(&s_BtSmpRepeat[i], Now);
	BtSmpBondTableExit(state);
}

void BtSmpPairingAttemptSucceeded(uint16_t ConnHdl)
{
	uint8_t type;
	uint8_t addr[6];
	if (!BtSmpRepeatRawIdentity(ConnHdl, &type, addr))
	{
		return;
	}

	uint8_t rawType = type;
	uint8_t rawAddr[6];
	memcpy(rawAddr, addr, 6);
	// The failures were recorded under the canonical form of the address
	BtSmpRepeatCanonical(&rawType, rawAddr);

	uint32_t state = BtSmpBondTableEnter();
	BtSmpRepeatNormalizeLocked(&type, addr);

	// Success does not erase the history. Core Vol 3 Part H 2.3.6 requires
	// the waiting interval to decrease exponentially only after a period with
	// no new failures. A successful attempt may, however, reveal the claimant's
	// stable identity (IRK / identity address). Move the existing raw-address
	// penalty to that identity so an RPA change cannot bypass the history.
	if (rawType != type || memcmp(rawAddr, addr, 6) != 0)
	{
		int raw = BtSmpRepeatFind(rawType, rawAddr);
		int normalized = BtSmpRepeatFind(type, addr);

		if (raw >= 0 && normalized < 0)
		{
			s_BtSmpRepeat[raw].AddrType = type;
			memcpy(s_BtSmpRepeat[raw].Addr, addr, 6);
		}
		else if (raw >= 0 && normalized >= 0 && raw != normalized)
		{
			// Both names already have history. Keep the stronger history on
			// the stable identity. At equal level the more recent failure is
			// stricter for the subsequent quiet-time decay.
			BtSmpRepeatEntry_t *pRaw = &s_BtSmpRepeat[raw];
			BtSmpRepeatEntry_t *pNorm = &s_BtSmpRepeat[normalized];
			if (pRaw->Level > pNorm->Level ||
				(pRaw->Level == pNorm->Level &&
				 (int32_t)(pRaw->LastFailure - pNorm->LastFailure) > 0))
			{
				uint8_t idType = pNorm->AddrType;
				uint8_t idAddr[6];
				memcpy(idAddr, pNorm->Addr, 6);
				*pNorm = *pRaw;
				pNorm->AddrType = idType;
				memcpy(pNorm->Addr, idAddr, 6);
			}
			memset(pRaw, 0, sizeof(*pRaw));
		}
	}

	BtSmpBondTableExit(state);
}

static int BtSmpBondAllocSlot(void)
{
	for (int i = 0; i < BT_SMP_BOND_MAX; i++)
	{
		if (!s_pBtSmpBondTable[i].bValid)
		{
			return i;
		}
	}
	return -1;
}

bool BtSmpBondAdd(uint16_t ConnHdl, const BtSmpKeys_t *pKeys)
{
	if (pKeys == nullptr || !pKeys->bValid)
	{
		return false;
	}

	BtDevice_t *pPeer = BtPeerFindByHdl(ConnHdl);
	if (pPeer == nullptr)
	{
		return false;
	}

	uint8_t addrType = pPeer->Conn.PeerAddrType;
	uint8_t addr[6];
	memcpy(addr, pPeer->Conn.PeerAddr, sizeof(addr));

	BtSmpBondTableAttach();

	int slot = BtSmpBondFindByAddr(addrType, addr);
	const bool freshSlot = slot < 0;
	if (freshSlot)
	{
		slot = BtSmpBondAllocSlot();
		if (slot < 0)
		{
			// Every slot holds a valid bond. Nothing is stored, and the caller
			// has to know: the peer keeps a bond this device will not be able
			// to answer on reconnect.
			return false;
		}
	}

	uint32_t state = BtSmpBondTableEnter();
	bool sameCsrk = !freshSlot && s_pBtSmpBondTable[slot].bValid &&
		memcmp(s_pBtSmpBondTable[slot].Keys.Csrk, pKeys->Csrk, 16) == 0;

	uint32_t keepHigh = sameCsrk ?
		s_pBtSmpSignState[slot].DurableHigh.load() : 0U;
	uint32_t keepNext = sameCsrk ?
		s_pBtSmpSignState[slot].Next.load() : 0U;
	uint32_t keepPending = sameCsrk ?
		s_pBtSmpSignState[slot].PendingHigh.load() : 0U;
	bool keepReady = sameCsrk && s_pBtSmpSignState[slot].Ready.load();

	memset(&s_pBtSmpBondTable[slot], 0, sizeof(s_pBtSmpBondTable[slot]));
	s_pBtSmpBondTable[slot].SignCounter = keepHigh;
	s_pBtSmpBondTable[slot].bValid = true;
	s_pBtSmpBondTable[slot].PeerAddrType = addrType;
	memcpy(s_pBtSmpBondTable[slot].PeerAddr, addr, sizeof(addr));
	memcpy(&s_pBtSmpBondTable[slot].Keys, pKeys, sizeof(BtSmpKeys_t));

	if (sameCsrk)
	{
		s_pBtSmpSignState[slot].Next.store(keepNext);
		s_pBtSmpSignState[slot].DurableHigh.store(keepHigh);
		s_pBtSmpSignState[slot].PendingHigh.store(keepPending);
		s_pBtSmpSignState[slot].Ready.store(keepReady);
	}
	else
	{
		BtSmpSignStateReset(slot, 0U, 0U);
	}

	uint8_t nc = pPeer->Conn.NbCccd;
	if (nc > BT_GATT_CCCD_STATE_MAX)
	{
		nc = BT_GATT_CCCD_STATE_MAX;
	}
	for (uint8_t i = 0; i < nc; i++)
	{
		s_pBtSmpBondTable[slot].Cccd[i] = pPeer->Conn.Cccd[i];
	}
	s_pBtSmpBondTable[slot].NbCccd = nc;

	(void)BtSmpSignCounterPrepare(slot);
	BtSmpBondTableExit(state);
	BtSmpBondPersist(slot);

	return true;
}

static void BtSmpBondCccdSaveImpl(uint16_t ConnHdl, uint16_t CccdHdl, uint16_t Value)
{
	BtDevice_t *pPeer = BtPeerFindByHdl(ConnHdl);
	if (pPeer == nullptr)
	{
		return;
	}

	int slot = BtSmpBondFindByAddr(pPeer->Conn.PeerAddrType,
		pPeer->Conn.PeerAddr);
	if (slot < 0)
	{
		return;
	}

	bool changed = false;
	uint32_t state = BtSmpBondTableEnter();
	BtSmpBond_t *p = &s_pBtSmpBondTable[slot];
	int idx = -1;
	for (uint8_t i = 0; i < p->NbCccd; i++)
	{
		if (p->Cccd[i].Hdl == CccdHdl)
		{
			idx = i;
			break;
		}
	}

	if (Value == 0U)
	{
		if (idx >= 0)
		{
			p->Cccd[idx] = p->Cccd[p->NbCccd - 1U];
			p->NbCccd--;
			changed = true;
		}
	}
	else if (idx >= 0)
	{
		if (p->Cccd[idx].Value != Value)
		{
			p->Cccd[idx].Value = Value;
			changed = true;
		}
	}
	else if (p->NbCccd < BT_GATT_CCCD_STATE_MAX)
	{
		idx = p->NbCccd++;
		p->Cccd[idx].Hdl = CccdHdl;
		p->Cccd[idx].Value = Value;
		changed = true;
	}
	BtSmpBondTableExit(state);

	if (changed)
	{
		BtSmpBondPersist(slot);
	}
}

static uint8_t BtSmpBondCccdGetImpl(uint16_t ConnHdl, uint16_t *pHdl,
		uint16_t *pValue, uint8_t Max)
{
	BtDevice_t *pPeer = BtPeerFindByHdl(ConnHdl);
	if (pPeer == nullptr || pHdl == nullptr || pValue == nullptr)
	{
		return 0;
	}

	int slot = BtSmpBondFindByAddr(pPeer->Conn.PeerAddrType,
		pPeer->Conn.PeerAddr);
	if (slot < 0)
	{
		return 0;
	}

	BtSmpBond_t *p = &s_pBtSmpBondTable[slot];
	uint8_t n = p->NbCccd;
	if (n > Max)
	{
		n = Max;
	}
	for (uint8_t i = 0; i < n; i++)
	{
		pHdl[i] = p->Cccd[i].Hdl;
		pValue[i] = p->Cccd[i].Value;
	}
	return n;
}

static bool BtSmpBondKeysLookupImpl(uint16_t ConnHdl, uint64_t Rand, uint16_t Ediv,
							BtSmpKeys_t *pKeys)
{
	if (pKeys == nullptr)
	{
		return false;
	}
	CryptoSecureWipe(pKeys, sizeof(*pKeys));
	int slot = BtSmpBondFind(ConnHdl, Rand, Ediv);
	if (slot < 0)
	{
		return false;
	}
	memcpy(pKeys, &s_pBtSmpBondTable[slot].Keys, sizeof(*pKeys));
	return pKeys->bValid;
}

bool BtSmpBondLtkLookup(uint16_t ConnHdl, uint64_t Rand,
							   uint16_t Ediv, uint8_t Ltk[16])
{
	if (Ltk == nullptr)
	{
		return false;
	}

	BtSmpKeys_t keys;
	bool found = BtSmpBondKeysLookup(ConnHdl, Rand, Ediv, &keys);
	bool usable = false;
	if (found)
	{
		if (keys.bSc)
		{
			// Secure Connections has one derived LTK and a zero master id.
			if (Rand == 0U && Ediv == 0U &&
				BtSmpBondKeyPresent(keys.Ltk))
			{
				memcpy(Ltk, keys.Ltk, 16);
				usable = true;
			}
		}
		else if (keys.LocalRand == Rand && keys.LocalEdiv == Ediv &&
				 BtSmpBondKeyPresent(keys.LocalLtk))
		{
			// Controller LTK requests arrive when this device is the
			// peripheral, so answer with the LTK this device distributed.
			memcpy(Ltk, keys.LocalLtk, 16);
			usable = true;
		}
	}

	if (!usable)
	{
		CryptoSecureWipe(Ltk, 16);
	}
	CryptoSecureWipe(&keys, sizeof(keys));
	return usable;
}

static bool BtSmpBondedImpl(uint16_t ConnHdl)
{
	return BtSmpBondFind(ConnHdl, 0U, 0U) >= 0;
}

static bool BtSmpSignVerifyImpl(uint16_t ConnHdl, const uint8_t *pMsg, size_t MsgLen,
					 const uint8_t *pSig)
{
	if (pSig == nullptr || (pMsg == nullptr && MsgLen > 0U))
	{
		return false;
	}

	BtDevice_t *pPeer = BtPeerFindByHdl(ConnHdl);
	if (pPeer == nullptr)
	{
		return false;
	}

	int slot = BtSmpBondFindByAddr(pPeer->Conn.PeerAddrType,
		pPeer->Conn.PeerAddr);
	if (slot < 0)
	{
		return false;
	}

	BtSmpBond_t *pBond = &s_pBtSmpBondTable[slot];
	BtSmpSignState_t &state = s_pBtSmpSignState[slot];
	if (!BtSmpBondHasCsrk(pBond) || !state.Ready.load())
	{
		return false;
	}

	uint32_t cnt = (uint32_t)pSig[0] | ((uint32_t)pSig[1] << 8) |
				   ((uint32_t)pSig[2] << 16) | ((uint32_t)pSig[3] << 24);
	uint32_t next = state.Next.load();
	uint32_t high = state.DurableHigh.load();

	if (cnt < next || cnt >= high || cnt == UINT32_MAX)
	{
		return false;
	}

	uint8_t mac[8];
	BtSmpSignMac(pBond->Keys.Csrk, pMsg, MsgLen, mac);
	if (!BtSmpBondEqualCT(mac, &pSig[4], sizeof(mac)))
	{
		CryptoSecureWipe(mac, sizeof(mac));
		return false;
	}
	CryptoSecureWipe(mac, sizeof(mac));

	next = cnt + 1U;
	state.Next.store(next);
	if (next >= high)
	{
		state.Ready.store(false);
	}

	if (high - next <= BT_SMP_SIGN_COUNTER_REFILL &&
		BtSmpSignCounterPrepare(slot))
	{
		BtSmpBondPersist(slot);
	}

	return true;
}

static bool BtSmpBondRemove(int Slot, BtDevice_t *pPeer,
							uint8_t AddrType, const uint8_t Addr[6])
{
	uint8_t type;
	uint8_t addr[6];
	uint32_t state = BtSmpBondTableEnter();

	// Check the selection and erase under the same lock.
	if (Addr && (!BtSmpBondPeerCopy(&s_pBtSmpBondTable[Slot], &type, addr, nullptr) ||
				 type != AddrType || memcmp(addr, Addr, sizeof(addr))))
	{
		BtSmpBondTableExit(state);
		return false;
	}

	CryptoSecureWipe(&s_pBtSmpBondTable[Slot], sizeof(BtSmpBond_t));
	BtSmpSignStateReset(Slot, 0U, 0U);
	if (pPeer)
	{
		pPeer->Conn.Sec.Flags &= ~BT_GAP_SEC_FLAG_BONDED;
	}
	BtSmpBondTableExit(state);
	BtSmpBondSave(Slot, nullptr, 0);
	return true;
}

bool BtSmpBondDelete(uint16_t ConnHdl)
{
	BtDevice_t *pPeer = BtPeerFindByHdl(ConnHdl);
	int slot;

	if (!pPeer)
	{
		return false;
	}
	slot = BtSmpBondFindByAddr(pPeer->Conn.PeerAddrType, pPeer->Conn.PeerAddr);
	if (slot < 0)
	{
		return false;
	}
	return BtSmpBondRemove(slot, pPeer, 0, nullptr);
}

bool BtSmpBondDeleteSlot(int Slot, uint8_t AddrType, const uint8_t Addr[6])
{
	BtDevice_t *pPeer;
	uint16_t count = BtPeerCount();

	if (!Addr || Slot < 0 || Slot >= BT_SMP_BOND_MAX || !s_pBtSmpBondTable)
	{
		return false;
	}

	// A connected peer may be using a different private address.
	for (uint16_t i = 0; i < count; i++)
	{
		pPeer = BtPeerSlot(i);
		if (pPeer && pPeer->Conn.Hdl != BT_CONN_HDL_INVALID &&
			BtSmpBondFindByAddr(pPeer->Conn.PeerAddrType, pPeer->Conn.PeerAddr) == Slot)
		{
			return BtSmpBondRemove(Slot, pPeer, AddrType, Addr);
		}
	}
	return BtSmpBondRemove(Slot, nullptr, AddrType, Addr);
}

void BtSmpBondClearAll(void)
{
	uint32_t state = BtSmpBondTableEnter();
	if (s_pBtSmpBondTable != nullptr)
	{
		CryptoSecureWipe(s_pBtSmpBondTable, sizeof(BtSmpBond_t) * BT_SMP_BOND_MAX);
	}
	for (int i = 0; i < BT_SMP_BOND_MAX; i++)
	{
		BtSmpSignStateReset(i, 0U, 0U);
	}
	BtSmpBondTableExit(state);
	BtSmpBondErase();
}

// Bond lookups called by the generic GATT, GAP and ATT layers on every link,
// secure or not. They reach the bond table code only through this table,
// which is installed when the bond table is attached, that is when a bond is
// added or restored. An application without security never does either, so
// the lookups below find nothing and the code behind them is not linked.
typedef struct {
	void (*CccdSave)(uint16_t ConnHdl, uint16_t CccdHdl, uint16_t Value);
	uint8_t (*CccdGet)(uint16_t ConnHdl, uint16_t *pHdl, uint16_t *pValue, uint8_t Max);
	bool (*KeysLookup)(uint16_t ConnHdl, uint64_t Rand, uint16_t Ediv, BtSmpKeys_t *pKeys);
	bool (*Bonded)(uint16_t ConnHdl);
	bool (*SignVerify)(uint16_t ConnHdl, const uint8_t *pMsg, size_t MsgLen, const uint8_t *pSig);
} BtSmpBondOps_t;

static const BtSmpBondOps_t s_BtSmpBondOps = {
	.CccdSave = BtSmpBondCccdSaveImpl,
	.CccdGet = BtSmpBondCccdGetImpl,
	.KeysLookup = BtSmpBondKeysLookupImpl,
	.Bonded = BtSmpBondedImpl,
	.SignVerify = BtSmpSignVerifyImpl,
};

static const BtSmpBondOps_t *s_pBtSmpBondOps = nullptr;

static void BtSmpBondOpsAttach(void)
{
	s_pBtSmpBondOps = &s_BtSmpBondOps;
}

void BtSmpBondCccdSave(uint16_t ConnHdl, uint16_t CccdHdl, uint16_t Value)
{
	if (s_pBtSmpBondOps != nullptr)
	{
		s_pBtSmpBondOps->CccdSave(ConnHdl, CccdHdl, Value);
	}
}

uint8_t BtSmpBondCccdGet(uint16_t ConnHdl, uint16_t *pHdl,
		uint16_t *pValue, uint8_t Max)
{
	if (s_pBtSmpBondOps == nullptr)
	{
		// No bond exists
		return 0;
	}

	return s_pBtSmpBondOps->CccdGet(ConnHdl, pHdl, pValue, Max);
}

bool BtSmpBondKeysLookup(uint16_t ConnHdl, uint64_t Rand, uint16_t Ediv,
							BtSmpKeys_t *pKeys)
{
	if (s_pBtSmpBondOps == nullptr)
	{
		// No bond exists. The caller still gets a cleared key set.
		if (pKeys != nullptr)
		{
			CryptoSecureWipe(pKeys, sizeof(*pKeys));
		}

		return false;
	}

	return s_pBtSmpBondOps->KeysLookup(ConnHdl, Rand, Ediv, pKeys);
}

bool BtSmpBonded(uint16_t ConnHdl)
{
	if (s_pBtSmpBondOps == nullptr)
	{
		// No bond exists
		return false;
	}

	return s_pBtSmpBondOps->Bonded(ConnHdl);
}

bool BtSmpSignVerify(uint16_t ConnHdl, const uint8_t *pMsg, size_t MsgLen,
					 const uint8_t *pSig)
{
	if (s_pBtSmpBondOps == nullptr)
	{
		// No bond exists, so there is no key to verify a signature with
		return false;
	}

	return s_pBtSmpBondOps->SignVerify(ConnHdl, pMsg, MsgLen, pSig);
}
