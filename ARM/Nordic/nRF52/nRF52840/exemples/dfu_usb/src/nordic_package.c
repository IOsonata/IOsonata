// IOsonata package handoff to the nRF5 SDK secure bootloader.
// SPDX-License-Identifier: MIT
#ifdef IOSONATA_NORDIC_PACKAGE
#include <string.h>
#include "sdk_config.h"
#include "crc32.h"
#include "nrf_bootloader_info.h"
#include "nrf_dfu_settings.h"
#include "nrf_dfu_validation.h"
#include "nrf_dfu_utils.h"
#include "nrf_dfu_flash.h"
#include "dfu/dfu_nordic.h"

#if !NRF_DFU_REQUIRE_SIGNED_APP_UPDATE || !NRF_DFU_APP_DOWNGRADE_PREVENTION || !NRF_DFU_FORCE_DUAL_BANK_APP_UPDATES || NRF_DFU_IN_APP || NRF_DFU_SINGLE_BANK_APP_UPDATES || defined(NRF_DFU_DEBUG_VERSION)
#error Secure package import requires release signature, version and dual-bank checks
#endif

extern const uint8_t __dfu_nordic_stage_start[];
extern const uint8_t __dfu_nordic_stage_end[];

static void PackageConsumed(void)
{
	const uint32_t consumed = 0;
	nrf_dfu_flash_store((uint32_t)__dfu_nordic_stage_start + sizeof(DfuNordicStage_t),
						&consumed, sizeof(consumed), NULL);
}

void NordicPackageInstall(void)
{
	const uint8_t *stage = __dfu_nordic_stage_start;
	uint32_t size = (uintptr_t)__dfu_nordic_stage_end - (uintptr_t)stage;
	DfuNordicStage_t header;
	uint32_t dst, len, padded, pages;
	uint32_t block[64];
	const uint8_t *data;
	nrf_dfu_result_t res;

	memcpy(&header, stage, sizeof(header));
	if (header.Magic != DFU_NORDIC_STAGE_MAGIC ||
		*(const volatile uint32_t *)(stage + sizeof(header)) != UINT32_MAX)
	{
		return;
	}
	if (DFU_REGION_END(BOOTLOADER_START_ADDR) != (uintptr_t)stage ||
		nrf_dfu_settings_init(false) != NRF_SUCCESS)
	{
		return;
	}
	if (!header.InitSize || header.InitSize > INIT_COMMAND_MAX_SIZE ||
		header.DataOff != DFU_NORDIC_FILES_OFF + ((header.InitSize + 15U) & ~15U) ||
		header.DataOff > size || !header.DataSize || header.DataSize > size - header.DataOff)
	{
		PackageConsumed();
		return;
	}
	data = stage + header.DataOff;
	// After a power cut, let the SDK finish an already accepted bank.
	if (s_dfu_settings.bank_1.bank_code != NRF_DFU_BANK_INVALID)
	{
		if (header.DataSize == s_dfu_settings.bank_1.image_size &&
			crc32_compute(data, header.DataSize, NULL) == s_dfu_settings.bank_1.image_crc)
		{
			PackageConsumed();
		}
		return;
	}
	nrf_dfu_validation_init();
	res = nrf_dfu_validation_init_cmd_create(header.InitSize);
	if (res == NRF_DFU_RES_CODE_SUCCESS)
	{
		res = nrf_dfu_validation_init_cmd_append(stage + DFU_NORDIC_FILES_OFF, header.InitSize);
	}
	if (res == NRF_DFU_RES_CODE_SUCCESS)
	{
		res = nrf_dfu_validation_init_cmd_execute(&dst, &len);
	}
	if (res != NRF_DFU_RES_CODE_SUCCESS || len != header.DataSize ||
		dst % CODE_PAGE_SIZE || dst < MBR_SIZE || dst >= (uintptr_t)stage ||
		len > (uintptr_t)stage - dst)
	{
		PackageConsumed();
		return;
	}
	pages = (len + CODE_PAGE_SIZE - 1) / CODE_PAGE_SIZE;
	if (nrf_dfu_flash_erase(dst, pages, NULL) != NRF_SUCCESS)
	{
		return;
	}
	for (uint32_t off = 0; off < len; )
	{
		uint32_t count = len - off;
		if (count > sizeof(block))
		{
			count = sizeof(block);
		}
		padded = (count + 3) & ~3U;
		memset((uint8_t *)block + count, 0xff, padded - count);
		memcpy(block, data + off, count);
		if (nrf_dfu_flash_store(dst + off, block, padded, NULL) != NRF_SUCCESS ||
			memcmp((void *)(dst + off), block, count))
		{
			return;
		}
		off += count;
	}
	// The synchronous NVMC backend is active. SDK postvalidation checks the
	// actual bank against the signed hash and records the authenticated type.
	if (nrf_dfu_validation_activation_prepare(dst, len) != NRF_DFU_RES_CODE_SUCCESS)
	{
		PackageConsumed();
		return;
	}
	if (nrf_dfu_settings_write_and_backup(NULL) == NRF_SUCCESS &&
		!memcmp((void *)BOOTLOADER_SETTINGS_ADDRESS, &s_dfu_settings, sizeof(s_dfu_settings)) &&
		!memcmp((void *)BOOTLOADER_SETTINGS_BACKUP_ADDRESS, &s_dfu_settings, sizeof(s_dfu_settings)))
	{
		PackageConsumed();
	}
}
#endif
