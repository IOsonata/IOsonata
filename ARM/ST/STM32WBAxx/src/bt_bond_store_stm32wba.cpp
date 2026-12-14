/**-------------------------------------------------------------------------
@file	bt_bond_store_stm32wba.cpp

@brief	Mount the bt_bond_store record store on the STM32WBA on chip flash.

		The store runs on the same Nvm driver every other target uses, over
		the WBA memory controller interface (nvm_stm32wba.cpp). Where the
		store lives comes from the linker script: the project reserves an
		NVM0 region on a flash page boundary, sized a whole number of pages
		and at least two of them, and this file asks nvm_region for it. On a
		dual bank part put the region in the bank the code does not run
		from, so a program or erase does not stall the core that the ST
		link layer's interrupts run on.

		Layering:
		    BLEPLAT_NvmStore / restore (bt_smp_bond_stm32wba.cpp)
		      -> bt_bond_store.cpp (log structured KV over a region)
		        -> Nvm (src/storage/nvm.cpp)
		          -> NvmMcuIntrf (nvm_stm32wba.cpp, the WBA flash controller)

@author	Hoang Nguyen Hoan
@date	July 29, 2026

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
#include <stdint.h>
#include <string.h>
#include <errno.h>

#include "storage/nvm.h"
#include "storage/nvm_mcu_intrf.h"
#include "storage/nvm_region.h"
#include "bluetooth/bt_bond_store.h"
#include "bt_wba_bond.h"

// Store trace, unconditional for the same reason the Nordic stores' is: a
// release build is where bond data has to survive a reset, and a mount that
// silently did not happen looks exactly like data that was written and not
// found again.
#define BT_BOND_STORE_WBA_TRACE

#ifdef BT_BOND_STORE_WBA_TRACE
#include "syslog.h"
#define BOND_STORE_PRINTF(...)			SysLogPrintf(SysLogGet(), __VA_ARGS__)
#else
#define BOND_STORE_PRINTF(...)
#endif

// Which linker region holds the store.
#ifndef BT_BOND_STORE_WBA_REGION_NO
#define BT_BOND_STORE_WBA_REGION_NO	0
#endif

static NvmMcuIntrf s_BondStoreIntrf;
static Nvm s_BondStoreMem;
static bool s_bBondStoreMounted;

// Bring up the memory and mount the store on it. Safe to call more than
// once; the first caller does the work.
extern "C" int BtBondStoreWbaInit(void)
{
	uint64_t chunks;
	uint64_t unit;
	uint64_t record;
	if (s_bBondStoreMounted)
	{
		return 0;
	}

	NvmCfg_t cfg = {};

	if (NvmMcuCfgInit(cfg, BT_BOND_STORE_WBA_REGION_NO) == false)
	{
		BOND_STORE_PRINTF("Bond store: invalid or absent reserved NVM%d region\r\n",
				BT_BOND_STORE_WBA_REGION_NO);

		return -ENODEV;
	}

	BOND_STORE_PRINTF("Bond store: linker NVM%d at %08lX size %08lX\r\n",
			   BT_BOND_STORE_WBA_REGION_NO, (unsigned long)cfg.BaseAddr,
			   (unsigned long)cfg.TotalSize);

	if (s_BondStoreIntrf.Init() == false)
	{
		BOND_STORE_PRINTF("Bond store: memory interface init failed\r\n");

		return -EIO;
	}

	if (s_BondStoreMem.Init(cfg, &s_BondStoreIntrf, 0, 0) == false)
	{
		BOND_STORE_PRINTF("Bond store: Nvm init failed\r\n");

		return -EIO;
	}

	BOND_STORE_PRINTF("Bond store: Nvm ok, size %lu, sector %lu, wr %lu\r\n",
			   (unsigned long)s_BondStoreMem.Size(),
			   (unsigned long)s_BondStoreMem.LogicalSectorSize(),
			   (unsigned long)s_BondStoreMem.WriteGran());

	// Conservative NvmRecord budget: 32-byte record headers, full final chunks,
	// and four additional records for manifest, sector/GC markers and append.
	chunks = ((uint64_t)CFG_BLE_NVM_MAX_SIZE * sizeof(uint64_t) +
		BT_BOND_STORE_RECORD_DATA_MAX - 1U) / BT_BOND_STORE_RECORD_DATA_MAX;
	unit = s_BondStoreMem.WriteGran();
	if (unit == 0)
	{
		return -EINVAL;
	}
	record = ((BT_BOND_STORE_RECORD_DATA_MAX + 32U + unit - 1U) / unit) * unit;
	if ((2U * chunks + 4U) * record > s_BondStoreMem.LogicalSectorSize())
	{
		BOND_STORE_PRINTF("Bond store: WBA bond cache exceeds the erase-sector budget\r\n");
		return -ENOMEM;
	}

	int r = BtBondStoreInit(&s_BondStoreMem);
	if (r != 0)
	{
		BOND_STORE_PRINTF("Bond store: mount failed %d\r\n", r);

		return r;
	}

	BOND_STORE_PRINTF("Bond store: mounted\r\n");

	s_bBondStoreMounted = true;

	return 0;
}
