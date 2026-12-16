/**-------------------------------------------------------------------------
@file	nvm_esp32c6.cpp

@brief	ESP32-C6 direct-boot flash interface for linker-reserved NVM.

@author	IOsonata contributors
@date	Dec. 2026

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
#include <errno.h>
#include <string.h>
#include "coredev/interrupt.h"
#include "storage/nvm_mcu_intrf.h"
#include "nvm_esp32c6.h"

#define NVM_BASE		0x42000000UL
#define NVM_ERASE_SIZE	4096U
#define NVM_PAGE_SIZE	256U

static NvmDevIntrf_t s_NvmDev;
static NvmMcuIntrfStat_t s_Stat;
static NvmMcuIntrfArb_t s_Arbiter;
static bool s_Claimed;

static_assert(NVM_INTRF_XFER_SIZE <= NVM_PAGE_SIZE &&
			  NVM_PAGE_SIZE % NVM_INTRF_XFER_SIZE == 0 &&
			  NVM_INTRF_XFER_SIZE % 4 == 0, "Invalid flash transfer size");

DevIntrf_t *NvmMcuDevIntrf(void)
{
	return &s_NvmDev.DevIntrf;
}

uint64_t NvmMcuCeiling(void)
{
	const Esp32FlashInfo_t *pInfo = rom_spiflash_legacy_data;

	if (!pInfo || !pInfo->ChipSize || pInfo->ChipSize % NVM_ERASE_SIZE ||
		pInfo->SectorSize != NVM_ERASE_SIZE ||
		pInfo->PageSize != NVM_PAGE_SIZE || ets_efuse_cache_encryption_enabled())
	{
		return 0;
	}

	return (uint64_t)NVM_BASE + pInfo->ChipSize;
}

// Check the raw controller entry points too, in particular NvmMcuErase.
// A region never authorizes the executable image or a neighbouring sector.
static bool InRange(uintptr_t Addr, size_t Len)
{
	uintptr_t base;
	size_t size;
	uint64_t ceiling = NvmMcuCeiling();
	int i;

	for (i = 0; i < NVM_REGION_MAX; i++)
	{
		base = NvmRegionAddr(i);
		size = NvmRegionSize(i);
		if (base > NVM_BASE && base % NVM_ERASE_SIZE == 0 &&
			size % NVM_ERASE_SIZE == 0 && (uint64_t)base + size <= ceiling &&
			Addr >= base && Addr - base < size && Len <= size - (Addr - base))
		{
			return true;
		}
	}

	return false;
}

// The C6 executes from the same chip. Only this routine, its SRAM buffer
// and ROM calls may be used between suspending and resuming the cache.
__attribute__((section(".iram.text.nvm"), noinline))
static int FlashRun(uint32_t Offset, uint32_t *pData, int Len, bool Write)
{
	uintptr_t irq = DisableInterrupt();
	uint32_t state = Cache_Suspend_ICache();
	int res;

	if (!pData)
	{
		res = esp_rom_spiflash_erase_sector(Offset / NVM_ERASE_SIZE);
	}
	else if (Write)
	{
		res = esp_rom_spiflash_write(Offset, pData, Len);
	}
	else
	{
		res = esp_rom_spiflash_read(Offset, pData, Len);
	}
	if (Write)
	{
		Cache_Invalidate_ICache_All();
	}
	Cache_Resume_ICache(state);
	EnableInterrupt(irq);

	return res;
}

// Keep the ownership check and synchronous submission together. FlashRun
// restores the cache before control returns to the arbiter.
static int FlashTransfer(uint32_t Offset, uint32_t *pData, int Len, bool Write, bool *pDirect = nullptr)
{
	Esp32C6NvmRequest_t req = { FlashRun, Offset, pData, Len, Write };
	uintptr_t state = DisableInterrupt();
	int res;

	if (pDirect)
	{
		*pDirect = !s_Arbiter;
	}
	if (s_Arbiter)
	{
		res = s_Arbiter(&req);
		if (res == -EBUSY)
		{
			s_Stat.Busy++;
		}
	}
	else
	{
		res = FlashRun(Offset, pData, Len, Write);
	}
	EnableInterrupt(state);

	return res > 0 ? -EIO : res;
}

// Read back the whole sector. A protected sector can ignore a command.
static int BlankCheck(uintptr_t Addr)
{
	uint32_t words[NVM_INTRF_XFER_SIZE / 4];
	uint32_t off;
	unsigned i;
	int res;

	for (off = 0; off < NVM_ERASE_SIZE; off += sizeof(words))
	{
		res = FlashTransfer(Addr - NVM_BASE + off, words, sizeof(words), false);
		if (res)
		{
			return res;
		}
		for (i = 0; i < sizeof(words) / sizeof(words[0]); i++)
		{
			if (words[i] != UINT32_MAX)
			{
				return 0;
			}
		}
	}

	return 1;
}

int NvmMcuErase(uintptr_t Addr)
{
	int res;
	bool direct;

	if (Addr % NVM_ERASE_SIZE || !InRange(Addr, NVM_ERASE_SIZE))
	{
		return -EINVAL;
	}
	res = BlankCheck(Addr);
	if (res < 0)
	{
		return res;
	}
	if (res)
	{
		s_Stat.Skipped++;
		return 0;
	}
	res = FlashTransfer(Addr - NVM_BASE, nullptr, 0, true, &direct);
	if (res)
	{
		return res;
	}
	if (BlankCheck(Addr) != 1)
	{
		return -EIO;
	}
	s_Stat.Ops++;
	if (direct)
	{
		s_Stat.Direct++;
	}

	return 0;
}

static uint32_t NvmMcuWriteChunkSize(void)
{
	return NVM_INTRF_XFER_SIZE;
}

bool NvmMcuCfgInit(NvmCfg_t &Cfg, uintptr_t BaseAddr, size_t Size)
{
	Cfg = {};
	if (!Size || BaseAddr % NVM_ERASE_SIZE || Size % NVM_ERASE_SIZE ||
		!InRange(BaseAddr, Size))
	{
		return false;
	}

	Cfg.DevNo = 0;
	Cfg.BaseAddr = BaseAddr;
	Cfg.TotalSize = Size;
	Cfg.EraseSize = NVM_ERASE_SIZE;
	Cfg.SectorSize = NVM_ERASE_SIZE;
	Cfg.PageSize = NVM_PAGE_SIZE;
	Cfg.GetWriteChunkSize = NvmMcuWriteChunkSize;
	Cfg.WriteGran = 4;
	Cfg.AddrSize = 4;
	Cfg.RdCmd = { 0x03, 0 };
	Cfg.WrCmd = { 0x02, 0 };
	Cfg.WrProtPin = { -1, -1, 0, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL };

	return true;
}

static uintptr_t FrameAddr(void)
{
	uintptr_t addr = 0;
	int i;

	for (i = 1; i < NVM_INTRF_FRAME_SIZE; i++)
	{
		addr = (addr << 8) | s_NvmDev.Hdr[i];
	}

	return addr;
}

static void FrameAdvance(uint32_t Len)
{
	uintptr_t addr = FrameAddr() + Len;
	int i;

	for (i = NVM_INTRF_FRAME_SIZE - 1; i > 0; i--)
	{
		s_NvmDev.Hdr[i] = (uint8_t)addr;
		addr >>= 8;
	}
}

static bool NvmStartTx(DevIntrf_t *, uint32_t)
{
	s_NvmDev.HdrLen = 0;

	return true;
}

static bool NvmStartRx(DevIntrf_t *, uint32_t)
{
	// Keep the command/address across the repeated start in DeviceIntrfRead.

	return true;
}

static int NvmTxData(DevIntrf_t *, const uint8_t *pData, int Len)
{
	uint32_t words[NVM_INTRF_XFER_SIZE / 4];
	uint32_t check[NVM_INTRF_XFER_SIZE / 4];
	int i;
	uintptr_t addr;
	int n = 0;
	int count;
	bool direct;

	if (!pData || Len <= 0)
	{
		return 0;
	}
	while (n < Len && s_NvmDev.HdrLen < NVM_INTRF_FRAME_SIZE)
	{
		s_NvmDev.Hdr[s_NvmDev.HdrLen++] = pData[n++];
	}
	if (n == Len || s_NvmDev.Hdr[0] != 0x02)
	{
		return n;
	}

	addr = FrameAddr();
	count = Len - n;
	if ((addr & 3) || (count & 3) || count > (int)sizeof(words) ||
		addr % NVM_PAGE_SIZE + count > NVM_PAGE_SIZE ||
		!InRange(addr, count))
	{
		return n;
	}

	// Check the whole transfer before programming. A zero bit cannot
	// become a one without an explicit erase by the caller.
	if (FlashTransfer(addr - NVM_BASE, check, count, false))
	{
		return n;
	}
	// The ROM requires aligned SRAM even for a flash-backed source.
	memcpy(words, pData + n, count);
	for (i = 0; i < count / 4; i++)
	{
		if ((words[i] & check[i]) != words[i])
		{
			return n;
		}
	}

	if (FlashTransfer(addr - NVM_BASE, words, count, true, &direct) ||
		FlashTransfer(addr - NVM_BASE, check, count, false) ||
		memcmp(words, check, count))
	{
		return n;
	}
	s_Stat.Ops++;
	if (direct)
	{
		s_Stat.Direct++;
	}
	FrameAdvance(count);

	return Len;
}

static int NvmRxData(DevIntrf_t *, uint8_t *pBuff, int Len)
{
	uint32_t words[NVM_INTRF_XFER_SIZE / 4];
	uintptr_t addr = FrameAddr();
	int skip;
	int count;
	int n = 0;

	if (!pBuff || Len <= 0 || s_NvmDev.HdrLen != NVM_INTRF_FRAME_SIZE ||
		s_NvmDev.Hdr[0] != 0x03 || !InRange(addr, Len))
	{
		return 0;
	}
	while (n < Len)
	{
		skip = addr & 3;
		count = Len - n;
		if (count > (int)sizeof(words) - skip)
		{
			count = sizeof(words) - skip;
		}
		if (FlashTransfer(addr - NVM_BASE - skip, words, (skip + count + 3) & ~3, false))
		{
			break;
		}
		memcpy(pBuff + n, (uint8_t *)words + skip, count);
		addr += count;
		n += count;
	}
	FrameAdvance(n);

	return n;
}

static void NvmNoOp(DevIntrf_t *)
{
}

static uint32_t NvmGetRate(DevIntrf_t *)
{
	return 0;
}

static uint32_t NvmSetRate(DevIntrf_t *, uint32_t)
{
	return 0;
}

static void *NvmGetHandle(DevIntrf_t *pDev)
{
	return pDev->pDevData;
}

bool NvmMcuIntrf::Init(DevIntrfEvtHandler_t EvtCB, bool bIntEn)
{
	DevIntrf_t &dev = s_NvmDev.DevIntrf;

	// This port completes inside the call; it cannot promise an IRQ event.
	if (bIntEn)
	{
		return false;
	}

	// Do not reinitialize a controller while another object has a transfer.
	if (atomic_flag_test_and_set(&s_NvmDev.DevIntrf.bBusy))
	{
		return false;
	}

	if (NvmMcuCeiling() <= NVM_BASE)
	{
		atomic_flag_clear(&s_NvmDev.DevIntrf.bBusy);

		return false;
	}
	s_NvmDev.HdrLen = 0;
	dev.pDevData = &s_NvmDev;
	dev.Type = DEVINTRF_TYPE_MEMCTRL;
	dev.Enable = NvmNoOp;
	dev.Disable = NvmNoOp;
	dev.GetRate = NvmGetRate;
	dev.SetRate = NvmSetRate;
	dev.StartRx = NvmStartRx;
	dev.RxData = NvmRxData;
	dev.StopRx = NvmNoOp;
	dev.StartTx = NvmStartTx;
	dev.TxData = NvmTxData;
	dev.TxSrData = NvmTxData;
	dev.StopTx = NvmNoOp;
	dev.PowerOff = NvmNoOp;
	dev.GetHandle = NvmGetHandle;
	dev.MaxRetry = 0;
	dev.EnCnt = 1;
	dev.EvtCB = EvtCB;
	dev.bIntEn = false;
	atomic_flag_clear(&dev.bBusy);

	return true;
}

void NvmMcuIntrfSetArbiter(NvmMcuIntrfArb_t pArb)
{
	uintptr_t state = DisableInterrupt();

	if (!s_Claimed)
	{
		s_Arbiter = pArb;
	}
	EnableInterrupt(state);
}

// A radio cannot replace an application arbiter or release another owner.
bool Esp32C6NvmClaim(NvmMcuIntrfArb_t Arbiter)
{
	uintptr_t state = DisableInterrupt();
	bool ok = Arbiter && !s_Arbiter;

	if (ok)
	{
		s_Arbiter = Arbiter;
		s_Claimed = true;
	}
	EnableInterrupt(state);

	return ok;
}

void Esp32C6NvmRelease(NvmMcuIntrfArb_t Arbiter)
{
	uintptr_t state = DisableInterrupt();

	if (s_Claimed && s_Arbiter == Arbiter)
	{
		s_Arbiter = nullptr;
		s_Claimed = false;
	}
	EnableInterrupt(state);
}

void NvmMcuIntrfGetStat(NvmMcuIntrfStat_t *pStat)
{
	if (pStat)
	{
		*pStat = s_Stat;
	}
}
