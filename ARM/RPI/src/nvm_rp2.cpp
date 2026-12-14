/**-------------------------------------------------------------------------
@file	nvm_rp2.cpp

@brief	RP2040 and RP235x core 0 XIP flash interface for linker-reserved NVM.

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
#include "rp2.h"
#ifdef RP2350
#include "hardware/regs/bootram.h"
#endif

#define NVM_BASE		XIP_BASE
#define NVM_ERASE_SIZE	4096U
#define NVM_PAGE_SIZE	256U
#define ROM_CODE(a,b)	((uint32_t)(a) | ((uint32_t)(b) << 8))

#ifdef __riscv
#define NVM_RAM		__attribute__((section(".iram.text.nvm"), noinline))
#else
#define NVM_RAM		__attribute__((section(".fastrun.nvm"), noinline))
#endif

extern char __rp_flash_end[];

#ifdef RP2040
typedef void *(*RomLookup_t)(const uint16_t *, uint32_t);
#else
typedef void *(*RomLookup_t)(uint32_t, uint32_t);
#ifdef __riscv
typedef struct {
	uint32_t *pBase;
	uint32_t Size;
} RomStack_t;
#endif
#endif

typedef struct {
	void (*Connect)(void);
	void (*Exit)(void);
	void (*Flush)(void);
	void (*Enter)(void);
#ifdef RP2040
	void (*Erase)(uint32_t, size_t, uint32_t, uint8_t);
	void (*Program)(uint32_t, const uint8_t *, size_t);
#else
	int (*Op)(uint32_t, uintptr_t, uint32_t, uint8_t *);
#ifdef __riscv
	int (*Stack)(RomStack_t *);
#endif
#endif
} FlashRom_t;

static FlashRom_t s_Rom;
static NvmDevIntrf_t s_NvmDev;
static NvmMcuIntrfStat_t s_Stat;
static NvmMcuIntrfArb_t s_Arbiter;

DevIntrf_t *NvmMcuDevIntrf(void)
{
	return &s_NvmDev.DevIntrf;
}

uint64_t NvmMcuCeiling(void)
{
	return (uintptr_t)__rp_flash_end;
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

// The ROM table contains halfword pointers. The lookup ABI differs between
// RP2040, RP235x secure Arm and Hazard3.
static void *RomLookup(uint32_t Code)
{
#ifdef RP2040
	RomLookup_t lookup = (RomLookup_t)RpRomPtr(0x18);
	const uint16_t *table = (const uint16_t *)RpRomPtr(0x14);

	return lookup && table ? lookup(table, Code) : nullptr;
#elif defined(__riscv)
	RomLookup_t lookup = (RomLookup_t)RpRomPtr(0x7dfa);

	return lookup ? lookup(Code, 1U) : nullptr;
#else
	RomLookup_t lookup = (RomLookup_t)RpRomPtr(0x16);

	return lookup ? lookup(Code, 4U) : nullptr;
#endif
}

static bool FlashInit(void)
{
	s_Rom.Connect = (decltype(s_Rom.Connect))RomLookup(ROM_CODE('I','F'));
	s_Rom.Exit = (decltype(s_Rom.Exit))RomLookup(ROM_CODE('E','X'));
	s_Rom.Flush = (decltype(s_Rom.Flush))RomLookup(ROM_CODE('F','C'));
	s_Rom.Enter = (decltype(s_Rom.Enter))RomLookup(ROM_CODE('C','X'));

	if (!s_Rom.Connect || !s_Rom.Exit || !s_Rom.Flush || !s_Rom.Enter)
	{
		return false;
	}
#ifdef RP2040
	s_Rom.Erase = (decltype(s_Rom.Erase))RomLookup(ROM_CODE('R','E'));
	s_Rom.Program = (decltype(s_Rom.Program))RomLookup(ROM_CODE('R','P'));
	return s_Rom.Erase && s_Rom.Program;
#else
	s_Rom.Op = (decltype(s_Rom.Op))RomLookup(ROM_CODE('F','O'));
#ifdef __riscv
	s_Rom.Stack = (decltype(s_Rom.Stack))RomLookup(ROM_CODE('S','S'));
	if (!s_Rom.Stack)
	{
		return false;
	}
#endif
	return s_Rom.Op != nullptr;
#endif
}

// Core 1 stays in the boot ROM. No DMA channel may read XIP during this
// operation. Only SRAM and ROM are accessible until command XIP resumes.
NVM_RAM static int FlashOp(uintptr_t Addr, uint8_t *pPage)
{
	int res = 0;
#ifdef RP2040
	uint32_t off = Addr - NVM_BASE;
#else
	// FO checks the translated runtime address and secure write permission.
	uint32_t flags = 0x101U;
	uint32_t len = NVM_ERASE_SIZE;
#ifdef __riscv
	alignas(8) uint32_t stack[256];
	RomStack_t ctx = { stack, sizeof(stack) };
#endif

	if (!RP_REG(BOOTRAM_BASE, BOOTRAM_BOOTLOCK1_OFFSET))
	{
		return -EBUSY;
	}
	if (pPage)
	{
		flags |= 1U << 16;
		len = NVM_PAGE_SIZE;
	}
#ifdef __riscv
	// Exchange the Arm emulation stack for the duration of the ROM calls.
	if (s_Rom.Stack(&ctx) != 0)
	{
		RP_REG(BOOTRAM_BASE, BOOTRAM_BOOTLOCK1_OFFSET) = 1;
		return -EIO;
	}
#endif
#endif
	s_Rom.Connect();
	s_Rom.Exit();
#ifdef RP2040
	if (pPage)
	{
		s_Rom.Program(off, pPage, NVM_PAGE_SIZE);
	}
	else
	{
		s_Rom.Erase(off, NVM_ERASE_SIZE, 65536U, 0xd8);
	}
#else
	res = s_Rom.Op(flags, Addr, len, pPage);
#endif
	s_Rom.Flush();
	s_Rom.Enter();
#ifdef RP2350
#ifdef __riscv
	if (s_Rom.Stack(&ctx) != 0)
	{
		res = -EIO;
	}
#endif
	RP_REG(BOOTRAM_BASE, BOOTRAM_BOOTLOCK1_OFFSET) = 1;
#endif
	return res == 0 ? 0 : -EIO;
}

static int FlashTransfer(uintptr_t Addr, uint8_t *pPage)
{
	uintptr_t irq = DisableInterrupt();
	int res = FlashOp(Addr, pPage);

	EnableInterrupt(irq);
	return res;
}

static bool Available(void)
{
	if (s_Arbiter || !s_NvmDev.DevIntrf.pDevData)
	{
		s_Stat.Busy++;
		return false;
	}

	return true;
}

// Read back the whole sector. A protected sector can ignore a command.
static bool Blank(uintptr_t Addr)
{
	const volatile uint32_t *p = (const volatile uint32_t *)Addr;

	for (unsigned i = 0; i < NVM_ERASE_SIZE / sizeof(*p); i++)
	{
		if (p[i] != UINT32_MAX)
		{
			return false;
		}
	}
	return true;
}

int NvmMcuErase(uintptr_t Addr)
{
	int res;

	if (Addr % NVM_ERASE_SIZE || !InRange(Addr, NVM_ERASE_SIZE))
	{
		return -EINVAL;
	}
	if (!Available())
	{
		return -EBUSY;
	}
	if (Blank(Addr))
	{
		s_Stat.Skipped++;
		return 0;
	}
	res = FlashTransfer(Addr, nullptr);
	if (res != 0)
	{
		return res;
	}
	if (!Blank(Addr))
	{
		return -EIO;
	}
	s_Stat.Ops++;
	s_Stat.Direct++;
	return 0;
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
	alignas(4) uint8_t page[NVM_PAGE_SIZE];
	uintptr_t addr;
	uintptr_t base;
	int n = 0;
	int count;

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
	if ((addr & 3) || (count & 3) || addr % NVM_PAGE_SIZE + count > NVM_PAGE_SIZE ||
		!InRange(addr, count) || !Available())
	{
		return n;
	}

	// The ROM programs a complete page. Preserve bytes outside the request
	// and reject any transition that would require erasing the sector.
	base = addr - addr % NVM_PAGE_SIZE;
	memcpy(page, (const void *)base, sizeof(page));
	if (memcmp(page + (addr - base), pData + n, count) != 0)
	{
		for (int i = 0; i < count; i++)
		{
			if ((page[addr - base + i] & pData[n + i]) != pData[n + i])
			{
				return n;
			}
		}
		memcpy(page + (addr - base), pData + n, count);
		if (FlashTransfer(base, page) || memcmp((const void *)base, page, sizeof(page)))
		{
			return n;
		}
		s_Stat.Ops++;
		s_Stat.Direct++;
	}
	else
	{
		s_Stat.Skipped++;
	}
	FrameAdvance(count);
	return Len;
}

static int NvmRxData(DevIntrf_t *, uint8_t *pBuff, int Len)
{
	uintptr_t addr = FrameAddr();

	if (!pBuff || Len <= 0 || s_NvmDev.HdrLen != NVM_INTRF_FRAME_SIZE ||
		s_NvmDev.Hdr[0] != 0x03 || !InRange(addr, Len) || !Available())
	{
		return 0;
	}
	memcpy(pBuff, (const void *)addr, Len);
	FrameAdvance(Len);
	return Len;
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

	dev.pDevData = nullptr;
	if (NvmMcuCeiling() <= NVM_BASE || !FlashInit())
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
	s_Arbiter = pArb;
}

void NvmMcuIntrfGetStat(NvmMcuIntrfStat_t *pStat)
{
	if (pStat)
	{
		*pStat = s_Stat;
	}
}
