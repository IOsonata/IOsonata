/**-------------------------------------------------------------------------
@file	wifi_kmu_nrf71.cpp

@brief	Load nRF71 station keys through the key management unit.

@author	Hoang Nguyen Hoan
@date	Jan. 2, 2027

@license

MIT License

Copyright (c) 2027, I-SYST inc., all rights reserved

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
#if __has_include(<common/fw_if/nrf71_wifi_ctrl.h>)

#include <string.h>
#include "nrf.h"
#include "nrfx_kmu.h"
#include "wifi_nrf71.h"

// Nordic's nRF71 Wi-Fi KMU allocation. Transfer keys through empty rotating
// slots only. Slots 180 and above are reserved.
#define WIFI_SLOT_FIRST			128U
#define WIFI_SLOT_END			180U
#define WIFI_SICR_PAGE			3U
#define WIFI_PEER_PTK			0x28400010UL
#define WIFI_PEER_IGTK			0x28400030UL
#define WIFI_PEER_GTK			0x28400070UL

static_assert(KMU_KEYSLOTBITS == WIFI_WPA_KEY_SIZE * 8);

static uint32_t s_NextSlot = WIFI_SLOT_FIRST;

static bool Ready(void)
{
	unsigned int i;

	for (i = 0; i < 10000; i++)
	{
		if (NRF_MRAMC->READY & MRAMC_READY_READY_Msk)
		{
			return true;
		}
	}
	return false;
}

static bool FindSlots(uint32_t Count, uint32_t *pSlot)
{
	uint32_t i;
	uint32_t slot;
	bool empty;

	for (i = WIFI_SLOT_FIRST; i < WIFI_SLOT_END; i++)
	{
		slot = s_NextSlot++;
		if (s_NextSlot == WIFI_SLOT_END)
		{
			s_NextSlot = WIFI_SLOT_FIRST;
		}
		if (slot + Count > WIFI_SLOT_END)
		{
			continue;
		}
		if (nrfx_kmu_key_slots_empty_check(slot, Count, &empty))
		{
			return false;
		}
		if (empty)
		{
			*pSlot = slot;
			s_NextSlot = slot + Count;
			if (s_NextSlot == WIFI_SLOT_END)
			{
				s_NextSlot = WIFI_SLOT_FIRST;
			}
			return true;
		}
	}
	return false;
}

static bool Load(uint32_t Addr, const uint8_t *pKey, uint32_t Count)
{
	alignas(4) nrfx_kmu_key_slot_data_t data = {};
	nrfx_kmu_key_slot_metadata_t metadata;
	uint8_t *pValue = (uint8_t *)data.keyslot_value;
	uint32_t slot;
	uint32_t i;
	uint32_t used = 0;
	bool ok = false;

	if (!FindSlots(Count, &slot))
	{
		return false;
	}
	// Each KMU slot takes one reversed 128-bit block. The high half of
	// a CCMP-128 entry in the Wi-Fi key RAM is zero.
	for (i = 0; i < WIFI_WPA_KEY_SIZE; i++)
	{
		pValue[i] = pKey[WIFI_WPA_KEY_SIZE - 1 - i];
	}
	data.revoke_policy = NRFX_KMU_RPOLICY_ROTATING;
	for (i = 0; i < Count; i++)
	{
		data.keyslot_dest = Addr + i * WIFI_WPA_KEY_SIZE;
		data.metadata.metadata = 15U | (Count << 4) | ((Count - i - 1) << 12);
		ok = nrfx_kmu_key_slot_provision(&data, slot + i) == 0;
		CryptoSecureWipe(pValue, WIFI_WPA_KEY_SIZE);
		if (!ok)
		{
			break;
		}
		used++;
		if (nrfx_kmu_key_slot_metadata_read(slot + i, &metadata) ||
			metadata.metadata != data.metadata.metadata)
		{
			ok = false;
			break;
		}
	}
	if (ok)
	{
		ok = nrfx_kmu_key_slots_push(slot, Count) == 0;
	}
	// Only revoke slots provisioned by this call, including a partial pair.
	for (i = 0; i < used; i++)
	{
		if (nrfx_kmu_key_slots_revoke(slot + i, 1))
		{
			ok = false;
		}
	}
	return ok;
}

bool nRF71WifiKeyLoad(WIFI_WPA_KEY_TYPE Type, uint8_t Id, const uint8_t *pKey)
{
	uint32_t addr;
	uint32_t count = 2;
	uint32_t page = NRF_MRAMC->CONFIGNVR.PAGE[WIFI_SICR_PAGE];
	uint32_t timeout = NRF_MRAMC->READYNEXTTIMEOUT;
	bool ok;

	if (Type == WIFI_WPA_KEY_PAIRWISE && Id == 0)
	{
		addr = WIFI_PEER_PTK;
	}
	else if (Type == WIFI_WPA_KEY_GROUP && Id >= 1 && Id <= 3)
	{
		addr = WIFI_PEER_GTK + Id * 32U;
	}
	else if (Type == WIFI_WPA_KEY_IGTK && Id >= 4 && Id <= 5)
	{
		addr = WIFI_PEER_IGTK + (Id - 4U) * 16U;
		count = 1;
	}
	else
	{
		return false;
	}
	if (!pKey || (page & MRAMC_CONFIGNVR_PAGE_LOCK_Msk) || !Ready() || nrfx_kmu_init(nullptr))
	{
		return false;
	}
	NRF_MRAMC->READYNEXTTIMEOUT = MRAMC_READYNEXTTIMEOUT_DW_Msk;
	NRF_MRAMC->CONFIGNVR.PAGE[WIFI_SICR_PAGE] =
		(MRAMC_CONFIGNVR_PAGE_WEN_EnableDirectWrite << MRAMC_CONFIGNVR_PAGE_WEN_Pos) |
		(MRAMC_CONFIGNVR_PAGE_EEN_EnableWordErase << MRAMC_CONFIGNVR_PAGE_EEN_Pos) |
		MRAMC_CONFIGNVR_PAGE_UREN_Msk | MRAMC_CONFIGNVR_PAGE_UWEN_Msk |
		MRAMC_CONFIGNVR_PAGE_LREN_Msk | MRAMC_CONFIGNVR_PAGE_LWEN_Msk |
		MRAMC_CONFIGNVR_PAGE_LRSIZE_Msk | MRAMC_CONFIGNVR_PAGE_LWSIZE_Msk;
	__DSB();
	ok = Load(addr, pKey, count);
	ok = Ready() && ok;
	NRF_MRAMC->CONFIGNVR.PAGE[WIFI_SICR_PAGE] = page;
	NRF_MRAMC->READYNEXTTIMEOUT = timeout;
	__DSB();
	nrfx_kmu_uninit();

	return ok;
}

#endif
