/**-------------------------------------------------------------------------
@file	nvm_esp32c6.h

@brief	ESP32-C6 SPI flash ROM interface for the direct-boot NVM port.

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
#ifndef IOSONATA_NVM_ESP32C6_H
#define IOSONATA_NVM_ESP32C6_H

#include <stdint.h>

// Synchronous request. Only the driver touches flash. The arbiter must
// run the operation before returning or refuse it without retaining it.
typedef struct {
	int (*Run)(uint32_t Offset, uint32_t *pData, int Len, bool Write);
	uint32_t Offset;
	uint32_t *pData;
	int Len;
	bool Write;
} Esp32C6NvmRequest_t;

bool Esp32C6NvmClaim(int (*Arbiter)(void *));
void Esp32C6NvmRelease(int (*Arbiter)(void *));

// ESP32-C6 ROM ABI, ESP-IDF v5.5.1 esp_rom_spiflash.h. The first
// member of rom_spiflash_legacy_data is the SPI flash descriptor.
typedef struct {
	uint32_t DeviceId;
	uint32_t ChipSize;
	uint32_t BlockSize;
	uint32_t SectorSize;
	uint32_t PageSize;
	uint32_t StatusMask;
} Esp32FlashInfo_t;

extern "C" {
extern const Esp32FlashInfo_t *rom_spiflash_legacy_data;
bool ets_efuse_cache_encryption_enabled(void);
uint32_t Cache_Suspend_ICache(void);
void Cache_Resume_ICache(uint32_t State);
void Cache_Invalidate_ICache_All(void);
int esp_rom_spiflash_read(uint32_t Offset, uint32_t *pData, int32_t Len);
int esp_rom_spiflash_write(uint32_t Offset, const uint32_t *pData, int32_t Len);
int esp_rom_spiflash_erase_sector(uint32_t Sector);
}

#endif
