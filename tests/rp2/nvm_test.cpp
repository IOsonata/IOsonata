/**-------------------------------------------------------------------------
@file	nvm_test.cpp

@brief	Exercise RP2 flash through Nvm and NvmDiskIO.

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
#include <cstdio>
#include "storage/diskio_nvm.h"
#include <cassert>
#include <cstring>
#include <sys/mman.h>
#include "hardware/regs/addressmap.h"

#define IOSONATA_RP2_H
#define RP_REG(base, off) s_Lock
static uint32_t s_Lock = 2;
static uintptr_t RpRomPtr(uintptr_t Offset);
#include "../../ARM/RPI/src/nvm_rp2.cpp"

static unsigned s_Events;
static unsigned s_Step;
static unsigned s_Erases;
static unsigned s_Programs;
static bool s_IgnoreErase;
static bool s_Fail;
static bool s_NotFound;
static uint8_t * const s_Scratch = (uint8_t *)((uintptr_t)__rp_flash_end - 8192);
#ifdef __riscv
static bool s_Stack;
#endif

static void Connect(void)
{
	assert(s_Step == 0);
#ifdef __riscv
	assert(s_Stack);
#endif
	s_Step++;
}

static void ExitXip(void)
{
	assert(s_Step == 1);
	s_Step++;
}

static void Flush(void)
{
	assert(s_Step == 3);
	s_Step++;
}

static void Enter(void)
{
	assert(s_Step == 4);
	s_Step = 0;
}

static int Op(uint32_t Flags, uintptr_t Addr, size_t Len, const uint8_t *pPage)
{
	uint8_t *dest = (uint8_t *)Addr;

	assert(s_Step == 2);
	s_Step++;
	assert(dest >= s_Scratch && dest + Len <= s_Scratch + 8192);
	assert(Addr % Len == 0);
	if (s_Fail)
	{
		return -1;
	}
	if (pPage)
	{
		assert(Flags == 0x10101 && Len == 256);
		for (size_t i = 0; i < Len; i++)
		{
			dest[i] &= pPage[i];
		}
		s_Programs++;
	}
	else
	{
		assert(Flags == 0x101 && Len == 4096);
		if (!s_IgnoreErase)
		{
			memset(dest, 0xff, Len);
		}
		s_Erases++;
	}
	return 0;
}

#ifdef RP2040
static void Erase(uint32_t Off, size_t Len, uint32_t Block, uint8_t Cmd)
{
	assert(Block == 65536 && Cmd == 0xd8);
	Op(0x101, XIP_BASE + Off, Len, nullptr);
}

static void Program(uint32_t Off, const uint8_t *pPage, size_t Len)
{
	Op(0x10101, XIP_BASE + Off, Len, pPage);
}
#else
static int CheckedOp(uint32_t Flags, uintptr_t Addr, uint32_t Len, uint8_t *pPage)
{
	return Op(Flags, Addr, Len, pPage);
}
#ifdef __riscv
static int Stack(RomStack_t *pStack)
{
	assert(s_Step == 0);
	assert(s_Stack || pStack->Size >= 1024);
	s_Stack = !s_Stack;
	return 0;
}
#endif
#endif

#ifdef RP2040
static void *Lookup(const uint16_t *pTable, uint32_t Code)
{
	assert((uintptr_t)pTable == 0x234);
#else
static void *Lookup(uint32_t Code, uint32_t Mask)
{
#ifdef __riscv
	assert(Mask == 1);
#else
	assert(Mask == 4);
#endif
#endif
	switch (Code)
	{
		case 0x4649: return (void *)Connect;
		case 0x5845: return (void *)ExitXip;
		case 0x4346: return (void *)Flush;
		case 0x5843: return (void *)Enter;
#ifdef RP2040
		case 0x4552: return (void *)Erase;
		case 0x5052: return (void *)Program;
#else
		case 0x4f46: return (void *)CheckedOp;
#ifdef __riscv
		case 0x5353: return (void *)Stack;
#endif
#endif
		default: return nullptr;
	}
}

static uintptr_t RpRomPtr(uintptr_t Offset)
{
#ifdef RP2040
	if (Offset == 0x14)
	{
		return 0x234;
	}
	assert(Offset == 0x18);
#elif defined(__riscv)
	assert(Offset == 0x7dfa);
#else
	assert(Offset == 0x16);
#endif
	return s_NotFound ? 0 : (uintptr_t)Lookup;
}


void IOPinConfig(int, int, int, IOPINDIR, IOPINRES, IOPINTYPE)
{
	assert(false);
}

static int Arbiter(void *)
{
	assert(false);
	return -1;
}

static void Complete(Nvm *, NVM_EVT Evt, uint64_t Off, uint32_t Len, int Res)
{
	assert(Evt == NVM_EVT_WRITE_DONE && Off == 252 && Len == 512 && Res == 0);
	s_Events++;
}

int main()
{
	NvmMcuIntrf intrf;
	NvmCfg_t cfg = {};
	NvmMcuIntrfStat_t stat = {};
	Nvm mem;
	Nvm deferred;
	NvmDiskIO disk;
	uint8_t work[4096];
	uint8_t data[513];
	uint8_t rd[513];
	uintptr_t base = (uintptr_t)s_Scratch;
	unsigned i;
	void *p = mmap(s_Scratch, 8192, PROT_READ | PROT_WRITE,
				   MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);

	assert(p == s_Scratch);
	memset(s_Scratch, 0x5a, 8192);
	assert(!intrf.Init(nullptr, true));
	s_NotFound = true;
	assert(!intrf.Init());
	s_NotFound = false;
	assert(!NvmMcuCfgInit(cfg, 0));
	assert(intrf.Init());
	assert(!NvmMcuCfgInit(cfg, base, 12288));
	assert(!NvmMcuCfgInit(cfg, base + 1, 4096));
	assert(!NvmMcuCfgInit(cfg, base, 4095));
	assert(NvmMcuErase(base - 4096) < 0);
	assert(NvmMcuErase(base + 4) < 0);
	assert(NvmMcuCfgInit(cfg, 1));
	assert(cfg.PageSize == 256 && cfg.WriteGran == 4);
	assert(mem.Init(cfg, &intrf, 0, 0));
	NvmMcuIntrfSetArbiter(Arbiter);
	assert(NvmMcuErase(base) < 0);
	NvmMcuIntrfSetArbiter(nullptr);
	s_IgnoreErase = true;
	assert(NvmMcuErase(base) < 0);
	s_IgnoreErase = false;
	assert(mem.Erase(0, 8192) == 0);
	assert(mem.Erase(0, 8192) == 0);
	NvmMcuIntrfGetStat(&stat);
	assert(stat.Skipped == 2 && stat.Busy == 1 && s_Erases == 3);

	for (i = 0; i < sizeof(data); i++)
	{
		data[i] = (uint8_t)i;
	}
	s_Fail = true;
	assert(mem.Write(4032, data + 1, 128) != 128);
	assert(s_Step == 0);
	s_Fail = false;
#ifdef RP2350
	s_Lock = 0;
	assert(mem.Write(4032, data + 1, 128) != 128);
	s_Lock = 2;
#endif
	assert(mem.Write(4032, data + 1, 128) == 128);
	assert(mem.Write(4032, data + 1, 128) == 128);
	assert(s_Programs == 2);
	assert(mem.Read(4033, rd + 1, 127) == 127);
	assert(!memcmp(rd + 1, data + 2, 127));
	assert(mem.Write(8188, data, 8) != 8);
	memset(rd, 0xff, sizeof(rd));
	assert(mem.Write(4032, rd, 64) != 64);
	assert(!memcmp(s_Scratch + 4032, data + 1, 128));

	assert(disk.Init(mem, 512, work, sizeof(work), true));
	assert(disk.SectWrite(0, data));
	assert(disk.Commit());
	assert(disk.SectRead(0, rd));
	assert(!memcmp(data, rd, 512));
	assert(!memcmp(s_Scratch + 4032, data + 1, 128));
	assert(!disk.SectWrite(16, data));
	assert(mem.Erase(0, 4096) == 0);
	cfg.bIntEn = true;
	cfg.EvtHandler = Complete;
	assert(deferred.Init(cfg, &intrf, 0, 0));
	assert(deferred.Write(252, data, 512) == 512);
	assert(!s_Events && s_Scratch[256] == 0xff);
	assert(deferred.Sync() == 0 && s_Events == 1);
	assert(!memcmp(s_Scratch + 252, data, 512));
	assert(s_Step == 0);
#ifdef __riscv
	assert(!s_Stack);
#endif
	munmap(p, 8192);
	puts("RP2 NVM PASS");
	return 0;
}
