/**-------------------------------------------------------------------------
@file	nvm_flash_model.h

@brief	Host model of the ESP32-C6 ROM flash calls and reserved sectors.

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
#ifndef NVM_FLASH_MODEL_H
#define NVM_FLASH_MODEL_H

#include <cassert>
#include <cstring>
#include "storage/nvm_mcu_intrf.h"
#include "../../RISCV/Espressif/src/nvm_esp32c6.h"

static const uintptr_t NVM_BASE = 0x42000000;
static uint8_t s_Scratch[8192];
static bool s_Region1;
static bool s_IgnoreErase;
static const uint32_t s_Offset = 0x1fc000;
static uint8_t s_Flash[16384];
static Esp32FlashInfo_t s_Info = { 0, 0x200000, 65536, 4096, 256, 0 };
const Esp32FlashInfo_t *rom_spiflash_legacy_data = &s_Info;
static bool s_Encrypted;
static bool s_Suspended;
static bool s_Fail;
static unsigned s_Erases;

uintptr_t NvmRegionAddr(int Region)
{
	if (Region == 1 && s_Region1)
	{
		return NVM_BASE + s_Offset - sizeof(s_Scratch);
	}
	return Region == 0 ? NVM_BASE + s_Offset : 0;
}

size_t NvmRegionSize(int Region)
{
	if (Region == 1 && s_Region1)
	{
		return sizeof(s_Scratch);
	}
	return Region == 0 ? sizeof(s_Flash) : 0;
}

bool ets_efuse_cache_encryption_enabled(void)
{
	return s_Encrypted;
}

uint32_t Cache_Suspend_ICache(void)
{
	assert(!s_Suspended);
	s_Suspended = true;
	return 42;
}

void Cache_Resume_ICache(uint32_t State)
{
	assert(s_Suspended && State == 42);
	s_Suspended = false;
}

void Cache_Invalidate_ICache_All(void)
{
	assert(s_Suspended);
}

static uint8_t *Flash(uint32_t Offset, int Len)
{
	assert(s_Suspended && Len > 0);
	if (s_Region1 && Offset < s_Offset)
	{
		assert(Offset >= s_Offset - sizeof(s_Scratch) && Offset + Len <= s_Offset);
		return s_Scratch + (Offset - (s_Offset - sizeof(s_Scratch)));
	}
	assert(Offset >= s_Offset);
	assert(!(Offset & 3) && !(Len & 3) && Offset + Len <= s_Offset + sizeof(s_Flash));
	return s_Flash + (Offset - s_Offset);
}

int esp_rom_spiflash_read(uint32_t Offset, uint32_t *pData, int32_t Len)
{
	memcpy(pData, Flash(Offset, Len), Len);
	return 0;
}

int esp_rom_spiflash_write(uint32_t Offset, const uint32_t *pData, int32_t Len)
{
	uint8_t *p = Flash(Offset, Len);
	int i;

	assert((Offset % 256) + Len <= 256);
	if (s_Fail)
	{
		return 1;
	}
	for (i = 0; i < Len; i++)
	{
		p[i] &= ((const uint8_t *)pData)[i];
	}
	return 0;
}

int esp_rom_spiflash_erase_sector(uint32_t Sector)
{
	if (!s_IgnoreErase)
	{
		memset(Flash(Sector * 4096, 4096), 0xff, 4096);
	}
	s_Erases++;
	return 0;
}

#endif
