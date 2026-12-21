/**-------------------------------------------------------------------------
@file	nvm_test.cpp

@brief	Exercise C6 flash through Nvm and NvmDiskIO.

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
#include "nvm_flash_model.h"

static unsigned s_Events;

void IOPinConfig(int, int, int, IOPINDIR, IOPINRES, IOPINTYPE)
{
	assert(false);
}

static int IntrfEvent(DevIntrf_t *, DEVINTRF_EVT, uint8_t *, int)
{
	assert(false);
	return -1;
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
	NvmMcuIntrf other;
	DevIntrf_t *dev = intrf;
	NvmCfg_t cfg = {};
	NvmMcuIntrfStat_t stat = {};
	Nvm mem;
	Nvm deferred;
	NvmDiskIO disk;
	uint8_t work[4096];
	uint8_t data[513];
	uint8_t rd[513];
	uintptr_t base = NVM_BASE + s_Offset - sizeof(s_Scratch);
	unsigned i;

	memset(s_Flash, 0x5a, sizeof(s_Flash));
	s_Region1 = true;
	assert(!intrf.Init(nullptr, true));
	s_Info.PageSize = 64;
	assert(!intrf.Init());
	s_Info.PageSize = 256;
	s_Info.ChipSize = 0x100000;
	assert(!NvmMcuCfgInit(cfg, 1));
	s_Info.ChipSize = 0x200000;
	assert(intrf.Init(IntrfEvent));
	assert(intrf.StartTx(0));
	assert(!other.Init());
	assert(!other.StartTx(0));
	intrf.StopTx();
	assert(other.Init());
	assert(dev->EvtCB == IntrfEvent);
	assert(other.Init(IntrfEvent));
	assert(dev->EvtCB == IntrfEvent);
	assert(atomic_load(&dev->EnCnt) == 1);
	DeviceIntrfDisable(dev);
	assert(atomic_load(&dev->EnCnt) == 0);
	assert(intrf.Init());
	assert(dev->EvtCB == nullptr);
	assert(atomic_load(&dev->EnCnt) == 1);
	assert(!other.Init(IntrfEvent));
	assert(dev->EvtCB == nullptr);
	assert(!NvmMcuCfgInit(cfg, base, 12288));
	assert(!NvmMcuCfgInit(cfg, base + 1, 4096));
	assert(!NvmMcuCfgInit(cfg, base, 4095));
	assert(NvmMcuErase(base - 4096) < 0);
	assert(NvmMcuErase(base + 4) < 0);
	assert(NvmMcuCfgInit(cfg, 1));
	assert(cfg.PageSize == 256 && cfg.WriteGran == 4 && cfg.GetWriteChunkSize() == 64);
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
	assert(mem.Write(4032, data + 1, 128) == 128);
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
	assert(!s_Suspended);
	for (i = 0; i < sizeof(s_Flash); i++)
	{
		assert(s_Flash[i] == 0x5a);
	}
	puts("ESP32-C6 NVM PASS");
	return 0;
}
