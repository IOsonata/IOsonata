/**-------------------------------------------------------------------------
@file	wifi_mem_esp32c6.cpp

@brief	ESP32-C6 Wi-Fi archive allocation from fixed station memory pools.

@author	Hoang Nguyen Hoan
@date	Dec. 17, 2026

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
#include "wifi_osi_esp32c6.h"

// ESP32-C6 TRM, System and Memory: HP SRAM address range. The caller owns
// the buffers; linker-reserved, cache, ROM and other live data are not pools.
#define WIFI_SRAM_START 0x40800000U
#define WIFI_SRAM_END 0x40880000U

typedef struct {
	Esp32WifiMemPool_t Mem;
	uint32_t Busy;
	uint32_t Length[ESP32_WIFI_MEM_BLOCK_MAX];
} WifiMemPool_t;

static WifiMemPool_t s_Pool[ESP32_WIFI_MEM_POOL_MAX];
static uint32_t s_PoolCount;

static_assert(sizeof(size_t) == 4, "C6 Wi-Fi allocation ABI");
static_assert(offsetof(Esp32WifiOsi_t, _malloc) == 172, "C6 Wi-Fi allocation ABI");
static_assert(offsetof(Esp32WifiOsi_t, _wifi_zalloc) == 372, "C6 Wi-Fi allocation ABI");

// The C6 HP CPU implements A instructions (TRM 1.15). Use its native OR/AND
// here even when the surrounding library is built as rv32imc. Compiler atomic
// read-modify-write calls in that build would enter the interrupt-masking
// fallback in RISCV/src/iatomic.c. These two instructions change only a pool's
// ownership bitmap. Searches, clearing and copies do not change interrupt
// enable state either.
static uint32_t Claim(uint32_t *pBusy, uint32_t Mask)
{
	uint32_t previous;

	__asm volatile (
		".option push\n"
		".option arch, +a\n"
		"amoor.w.aq %0, %2, %1\n"
		".option pop\n"
		: "=r"(previous), "+A"(*pBusy) : "r"(Mask) : "memory");
	return previous;
}

static void Release(uint32_t *pBusy, uint32_t Mask)
{
	__asm volatile (
		".option push\n"
		".option arch, +a\n"
		"amoand.w.rl zero, %1, %0\n"
		".option pop\n"
		: "+A"(*pBusy) : "r"(~Mask) : "memory");
}

static void *Reserve(size_t Size)
{
	WifiMemPool_t *pool;
	uint32_t busy;
	uint32_t mask;
	uint32_t i;
	uint32_t j;

	if (!Size)
	{
		return nullptr;
	}
	for (i = 0; i < s_PoolCount; i++)
	{
		pool = &s_Pool[i];
		if (Size > pool->Mem.BlockSize)
		{
			continue;
		}
		busy = __atomic_load_n(&pool->Busy, __ATOMIC_RELAXED);
		for (j = 0; j < pool->Mem.Count; j++)
		{
			mask = 1U << j;
			if (!(busy & mask) && !(Claim(&pool->Busy, mask) & mask))
			{
				pool->Length[j] = Size;
				return pool->Mem.pMem + j * pool->Mem.BlockSize;
			}
		}
	}
	return nullptr;
}

static WifiMemPool_t *Find(void *pData, uint32_t *pIndex)
{
	WifiMemPool_t *pool;
	uintptr_t offset;
	uint32_t i;
	uint32_t index;

	for (i = 0; i < s_PoolCount; i++)
	{
		pool = &s_Pool[i];
		offset = (uintptr_t)pData - (uintptr_t)pool->Mem.pMem;
		if (offset >= pool->Mem.BlockSize * pool->Mem.Count ||
			offset % pool->Mem.BlockSize)
		{
			continue;
		}
		index = offset / pool->Mem.BlockSize;
		if (__atomic_load_n(&pool->Busy, __ATOMIC_RELAXED) & (1U << index))
		{
			*pIndex = index;
			return pool;
		}
		break;
	}
	return nullptr;
}

static void Free(void *pData)
{
	WifiMemPool_t *pool;
	uint32_t index;

	pool = Find(pData, &index);
	if (pool)
	{
		pool->Length[index] = 0;
		Release(&pool->Busy, 1U << index);
	}
}

static void *Resize(void *pData, size_t Size)
{
	WifiMemPool_t *pool;
	uint32_t index;
	void *ptr;

	if (!pData)
	{
		return Reserve(Size);
	}
	if (!Size)
	{
		Free(pData);
		return nullptr;
	}
	pool = Find(pData, &index);
	if (!pool)
	{
		return nullptr;
	}
	if (Size <= pool->Mem.BlockSize)
	{
		pool->Length[index] = Size;
		return pData;
	}
	ptr = Reserve(Size);
	if (ptr)
	{
		memcpy(ptr, pData, pool->Length[index]);
		Free(pData);
	}
	return ptr;
}

static void *ReserveZero(size_t Size)
{
	void *ptr = Reserve(Size);

	if (ptr)
	{
		memset(ptr, 0, Size);
	}
	return ptr;
}

static void *ReserveArray(size_t Count, size_t Size)
{
	if (!Size || Count > SIZE_MAX / Size)
	{
		return nullptr;
	}
	return ReserveZero(Count * Size);
}

static uint32_t FreeSize(void)
{
	WifiMemPool_t *pool;
	uint32_t busy;
	uint32_t total = 0;
	uint32_t i;
	uint32_t j;

	// A per-pool snapshot, not a promise that a single block of this size
	// can be allocated. It does not lock out radio interrupts.
	for (i = 0; i < s_PoolCount; i++)
	{
		pool = &s_Pool[i];
		busy = __atomic_load_n(&pool->Busy, __ATOMIC_RELAXED);
		for (j = 0; j < pool->Mem.Count; j++)
		{
			if (!(busy & (1U << j)))
			{
				total += pool->Mem.BlockSize;
			}
		}
	}
	return total;
}

bool Esp32WifiMemoryInit(Esp32WifiOsi_t *pOsi,
						 const Esp32WifiMemPool_t *pPools, uint32_t Count)
{
	uintptr_t start;
	uintptr_t end;
	uintptr_t other;
	uint32_t i;
	uint32_t j;

	if (!pOsi || !pPools || !Count || Count > ESP32_WIFI_MEM_POOL_MAX)
	{
		return false;
	}
	for (i = 0; i < s_PoolCount; i++)
	{
		if (s_Pool[i].Busy)
		{
			return false;
		}
	}
	for (i = 0; i < Count; i++)
	{
		start = (uintptr_t)pPools[i].pMem;
		if (start < WIFI_SRAM_START || start >= WIFI_SRAM_END || (start & 7U) ||
			!pPools[i].BlockSize || (pPools[i].BlockSize & 7U) ||
			!pPools[i].Count || pPools[i].Count > ESP32_WIFI_MEM_BLOCK_MAX ||
			pPools[i].BlockSize > (WIFI_SRAM_END - start) / pPools[i].Count ||
			(i && pPools[i].BlockSize < pPools[i - 1].BlockSize))
		{
			return false;
		}
		end = start + pPools[i].BlockSize * pPools[i].Count;
		for (j = 0; j < i; j++)
		{
			other = (uintptr_t)pPools[j].pMem;
			if (start < other + pPools[j].BlockSize * pPools[j].Count && other < end)
			{
				return false;
			}
		}
	}
	for (i = 0; i < Count; i++)
	{
		s_Pool[i].Mem = pPools[i];
		s_Pool[i].Busy = 0;
		memset(s_Pool[i].Length, 0, sizeof(s_Pool[i].Length));
	}
	s_PoolCount = Count;
	pOsi->_malloc = Reserve;
	pOsi->_free = Free;
	pOsi->_get_free_heap_size = FreeSize;
	pOsi->_malloc_internal = Reserve;
	pOsi->_realloc_internal = Resize;
	pOsi->_calloc_internal = ReserveArray;
	pOsi->_zalloc_internal = ReserveZero;
	pOsi->_wifi_malloc = Reserve;
	pOsi->_wifi_realloc = Resize;
	pOsi->_wifi_calloc = ReserveArray;
	pOsi->_wifi_zalloc = ReserveZero;
	return true;
}
