/**-------------------------------------------------------------------------
@file	bt_bond_test.cpp

@brief	Exercise SMP bond persistence through the C6 flash interface.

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
#include <cassert>
#include "bluetooth/bt_app.h"
#include "bluetooth/bt_bond_store.h"
#include "bluetooth/bt_peer.h"
#include "bluetooth/bt_smp.h"
#include "crypto/crypto_softaes.h"
#include "nvm_flash_model.h"

static uint32_t s_IrqStatus;
#define ESP32_REG32(Addr) s_IrqStatus
#include "../../RISCV/Espressif/src/bt_nvm_esp32c6.cpp"
#undef ESP32_REG32

static bool s_Active;
static bool s_Alarm;
static uint32_t s_Now;
static uint32_t s_Entry[14];
static const void *s_First;
static CryptoSoftAes s_Aes;
static NvmMcuIntrf s_BondIntrf;
static Nvm s_BondMem;
static uint8_t s_Image[sizeof(s_Flash)];

void Dispatch();

extern "C" const void *r_ble_lll_sched_get_first_item(void)
{
	return s_First;
}

extern "C" const void *r_ble_lll_sched_get_cur_entry(void)
{
	return s_Active ? s_Entry : nullptr;
}

extern "C" uint32_t r_ble_lll_timer_current_tick_get(void)
{
	return s_Now;
}

extern "C" uint32_t r_os_cputime_usecs_to_ticks(uint32_t Us)
{
	return Us;
}

bool Esp32C6BtAlarmPending(uint32_t)
{
	return s_Alarm;
}

static int OtherOwner(void *)
{
	return -EBUSY;
}

static void TestArbitration(Nvm &Mem, uint8_t *pData)
{
	NvmMcuIntrfStat_t before = {};
	NvmMcuIntrfStat_t after = {};

	NvmMcuIntrfSetArbiter(OtherOwner);
	assert(!Esp32C6BtNvmEnable());
	Esp32C6BtNvmDisable();
	assert(NvmMcuErase(NVM_BASE + s_Offset) == -EBUSY);
	NvmMcuIntrfSetArbiter(nullptr);
	assert(Esp32C6BtNvmEnable());
	assert(Esp32C6BtNvmEnable());
	NvmMcuIntrfSetArbiter(nullptr);
	Esp32C6NvmRelease(OtherOwner);
	NvmMcuIntrfGetStat(&before);
	s_Active = true;
	assert(Mem.Write(0, pData, 4) != 4);
	s_Active = false;
	s_Alarm = true;
	assert(Mem.Write(0, pData, 4) != 4);
	s_Alarm = false;
	s_IrqStatus = 1U << BT_MAC_SOURCE;
	assert(Mem.Write(0, pData, 4) != 4);
	s_IrqStatus = 1U << BT_RTC_SOURCE;
	assert(Mem.Write(0, pData, 4) != 4);
	s_IrqStatus = 0;
	s_First = s_Entry;
	s_Now = UINT32_MAX - 100;
	s_Entry[11] = s_Now - 1;
	assert(Mem.Write(0, pData, 4) != 4);
	s_Entry[11] = s_Now + 5000;
	assert(Mem.Write(0, pData, 4) != 4);
	assert(s_Flash[0] == 0xff && !s_Suspended);
	s_Entry[11]++;
	assert(Mem.Write(0, pData, 4) == 4);
	assert(NvmMcuErase(NVM_BASE + s_Offset) == -EBUSY);
	assert(!s_Erases && s_Flash[0] == pData[0]);
	NvmMcuIntrfGetStat(&after);
	assert(after.Busy == before.Busy + 7 && after.Direct == before.Direct);
	s_First = nullptr;
	Esp32C6BtNvmDisable();
	assert(Esp32C6NvmClaim(OtherOwner));
	Esp32C6NvmRelease(OtherOwner);
	assert(Esp32C6BtNvmEnable());
}

void EncryptBlock(const uint8_t *pParam, uint8_t *pReply)
{
	CryptoKey key = {};
	uint8_t k[16];
	uint8_t in[16];
	uint8_t out[16];
	int i;

	for (i = 0; i < 16; i++)
	{
		k[i] = pParam[15 - i];
		in[i] = pParam[31 - i];
	}
	key.Type = CRYPTO_KEY_AES_128;
	key.Loc = CRYPTO_KEY_LOC_PLAIN;
	key.Usage = CRYPTO_KEY_USE_ENCRYPT;
	key.Plain.pData = k;
	key.Plain.Len = sizeof(k);
	assert(s_Aes.Cipher(CRYPTO_CIPHER_ECB, 1, key, nullptr, 0, in, 16, out) == CRYPTO_STATUS_OK);
	for (i = 0; i < 16; i++)
	{
		pReply[i] = out[15 - i];
	}
}

void BtAppInitUserData()
{
	assert(BtAppSecInit());
}

void TestFlash()
{
	NvmMcuIntrf intrf;
	NvmCfg_t cfg = {};
	Nvm mem;
	uint8_t data[132] = {};
	uint8_t readback[132] = {};
	unsigned i;

	memset(s_Flash, 0xff, sizeof(s_Flash));
	s_Encrypted = true;
	assert(!intrf.Init());
	s_Encrypted = false;
	assert(intrf.Init());
	assert(!NvmMcuCfgInit(cfg, 1));
	assert(!NvmMcuCfgInit(cfg, NVM_BASE, 4096));
	assert(NvmMcuErase(NVM_BASE + s_Offset + sizeof(s_Flash)) < 0);
	assert(!s_Erases);
	assert(NvmMcuCfgInit(cfg, 0));
	assert(mem.Init(cfg, &intrf, 0, 0));
	for (i = 0; i < sizeof(data); i++)
	{
		data[i] = (uint8_t)i;
	}
	TestArbitration(mem, data);
	s_Fail = true;
	assert(mem.Write(0, data, sizeof(data)) != sizeof(data));
	assert(!s_Suspended);
	s_Fail = false;
	assert(mem.Write(0, data, sizeof(data)) == sizeof(data));
	assert(mem.Read(1, readback, 129) == 129);
	assert(!memcmp(readback, data + 1, 129));
	assert(mem.Erase(0, 4096) >= 0 && s_Erases == 1);
}

void TestBond()
{
	NvmCfg_t cfg = {};
	BtSmpKeys_t keys = {};
	BtSmpKeys_t restored = {};
	uint8_t irk[16] = { 1 };
	uint8_t addr[6] = { 0, 2, 3, 4, 5, 6 };
	unsigned i;

	assert(s_BondIntrf.Init());
	assert(NvmMcuCfgInit(cfg, 0));
	assert(s_BondMem.Init(cfg, &s_BondIntrf, 0, 0));
	memcpy(s_Image, s_Flash, sizeof(s_Image));
	s_Active = true;
	assert(BtSmpLocalIrkSet(irk));
	Dispatch();
	assert(!memcmp(s_Image, s_Flash, sizeof(s_Image)));
	s_Active = false;
	BtSmpBondNvmPoll();
	BtSmpBondNvmPoll();
	BtSmpBondNvmPoll();
	Dispatch();
	assert(memcmp(s_Image, s_Flash, sizeof(s_Image)));
	assert(!BtSmpBonded(0) && !BtSmpBonded(1));
	keys.bValid = true;
	keys.bSc = true;
	keys.bAuthenticated = true;
	keys.EncKeySize = 16;
	memcpy(keys.IdAddr, addr, sizeof(addr));
	// Allocate in handle order. On reconnect, handle 1 will refer to slot 0.
	memset(keys.Ltk, 0x52, sizeof(keys.Ltk));
	assert(BtSmpBondAdd(0, &keys));
	Dispatch();

	// Leave one peer unchanged as the other peer rotates through the store.
	keys.IdAddr[0] = 1;
	memset(keys.Ltk, 0xa5, sizeof(keys.Ltk));
	assert(BtSmpBondAdd(1, &keys));
	Dispatch();
	keys.IdAddr[0] = 0;
	for (i = 0; i < 128; i++)
	{
		memset(keys.Ltk, i + 1, sizeof(keys.Ltk));
		assert(BtSmpBondAdd(0, &keys));
		Dispatch();
	}
	assert(s_Erases > 1);
	assert(BtSmpBondKeysLookup(1, 0, 0, &restored));
	assert(restored.Ltk[0] == 0xa5);
	memcpy(s_Image, s_Flash, sizeof(s_Image));
	irk[0] = 2;
	assert(BtSmpLocalIrkSet(irk));
	Dispatch();
	BtSmpBondClearAll();
	assert(!BtSmpBonded(0) && !BtSmpBonded(1));
	memcpy(s_Flash, s_Image, sizeof(s_Image));
	assert(BtBondStoreInit(&s_BondMem) == 0);
	BtSmpBondLoad();
	assert(BtSmpLocalIrkGet(irk) && irk[0] == 1);
	assert(BtSmpBondKeysLookup(0, 0, 0, &restored));
	assert(restored.bSc && restored.bAuthenticated && restored.EncKeySize == 16);
	assert(!memcmp(keys.Ltk, restored.Ltk, sizeof(keys.Ltk)));
	assert(BtSmpBondKeysLookup(1, 0, 0, &restored));
	assert(restored.Ltk[0] == 0xa5);
	assert(!s_Suspended);
}

static void RemountBonds()
{
	uint8_t changed[16] = { 2 };

	memcpy(s_Image, s_Flash, sizeof(s_Image));
	assert(BtSmpLocalIrkSet(changed));
	Dispatch();
	BtSmpBondClearAll();
	memcpy(s_Flash, s_Image, sizeof(s_Image));
	assert(BtBondStoreInit(&s_BondMem) == 0);
	BtSmpBondLoad();
}

void TestOfflineDelete()
{
	uint8_t addr[6];
	uint8_t other[6];
	uint8_t type;
	uint8_t irk[16];
	uint8_t otherType;

	assert(!BtSmpBondPeerGet(-1, &type, addr));
	assert(!BtSmpBondPeerGet(BtSmpBondSlotCount(), &type, addr));
	assert(!BtSmpBondPeerGet(0, nullptr, addr));
	assert(!BtSmpBondPeerGet(0, &type, nullptr));
	assert(!BtSmpBondIdentityGet(0, &type, addr, irk));
	assert(BtSmpBondPeerGet(0, &type, addr));
	assert(BtSmpBondPeerGet(1, &otherType, other));
	assert(!BtSmpBondDeleteSlot(0, type, nullptr));
	assert(!BtSmpBondDeleteSlot(0, type ^ 1, addr));
	assert(!BtSmpBondDeleteSlot(0, otherType, other));
	assert(BtSmpBondDeleteSlot(0, type, addr));
	assert(!BtSmpBondDeleteSlot(0, type, addr));
	Dispatch();
	RemountBonds();
	assert(!BtSmpBondPeerGet(0, &type, addr));
	assert(BtSmpBondPeerGet(1, &type, addr));
	assert(type == otherType && !memcmp(addr, other, sizeof(addr)));
	assert(BtSmpLocalIrkGet(irk) && irk[0] == 1);
}

static void TestBondDelete()
{
	BtSmpKeys_t kept = {};
	BtSmpKeys_t removed = {};
	BtSmpKeys_t restored = {};
	BtConnSec_t sec = {};
	uint8_t irk[16] = {};
	uint16_t handle;
	uint16_t value;

	assert(BtSmpBondKeysLookup(0, 0, 0, &kept));
	assert(BtSmpBondKeysLookup(1, 0, 0, &removed));
	assert(!BtSmpBondDelete(BT_CONN_HDL_INVALID));
	BtSmpBondCccdSave(0, 12, 1);
	Dispatch();

	// Delete while a subscription save is queued. Fail the first flash write.
	BtSmpBondCccdSave(1, 13, 1);
	assert(BtSmpBondDelete(1));
	assert(!BtSmpBondDelete(1));
	assert(BtSmpBonded(0) && !BtSmpBonded(1));
	assert(BtGapConnSecGet(1, &sec));
	assert(sec.Level == BT_GAP_SEC_LEVEL_LESC_AUTH);
	assert(!(sec.Flags & BT_GAP_SEC_FLAG_BONDED));
	assert(BtGapConnSecGet(0, &sec) && (sec.Flags & BT_GAP_SEC_FLAG_BONDED));
	memcpy(s_Image, s_Flash, sizeof(s_Image));
	s_Fail = true;
	Dispatch();
	s_Fail = false;
	assert(!memcmp(s_Image, s_Flash, sizeof(s_Image)));
	BtSmpBondNvmPoll();
	BtSmpBondNvmPoll();
	BtSmpBondNvmPoll();
	Dispatch();
	assert(memcmp(s_Image, s_Flash, sizeof(s_Image)));

	RemountBonds();
	assert(BtSmpLocalIrkGet(irk) && irk[0] == 1);
	assert(!BtSmpBondKeysLookup(1, 0, 0, &restored));
	assert(BtSmpBondKeysLookup(0, 0, 0, &restored));
	assert(!memcmp(kept.Ltk, restored.Ltk, sizeof(kept.Ltk)));
	assert(BtSmpBondCccdGet(0, &handle, &value, 1) == 1);
	assert(handle == 12 && value == 1);

	// Reuse the slot and replace it again before a pending delete runs.
	assert(BtSmpBondAdd(1, &removed));
	Dispatch();
	assert(BtSmpBondDelete(1));
	memset(removed.Ltk, 0x7b, sizeof(removed.Ltk));
	assert(BtSmpBondAdd(1, &removed));
	Dispatch();
	RemountBonds();
	assert(BtSmpBondKeysLookup(1, 0, 0, &restored));
	assert(!memcmp(removed.Ltk, restored.Ltk, sizeof(removed.Ltk)));
	assert(BtSmpBondCccdGet(1, &handle, &value, 1) == 0);
	assert(BtSmpBonded(0));
}

void TestBondClear()
{
	BtSmpKeys_t keys = {};
	BtSmpKeys_t replacement = {};

	TestBondDelete();
	assert(BtSmpBondKeysLookup(1, 0, 0, &replacement));

	assert(BtSmpBonded(0) && BtSmpBonded(1));
	BtSmpBondClearAll();
	assert(!BtSmpBonded(0) && !BtSmpBonded(1));
	assert(BtBondStoreInit(&s_BondMem) == 0);
	BtSmpBondLoad();
	assert(!BtSmpBondKeysLookup(0, 0, 0, &keys));
	assert(!BtSmpBondKeysLookup(1, 0, 0, &keys));

	// Save a replacement for just one peer and reload with an empty RAM table.
	memset(replacement.Ltk, 0x37, sizeof(replacement.Ltk));
	assert(BtSmpBondAdd(1, &replacement));
	Dispatch();
	memcpy(s_Image, s_Flash, sizeof(s_Image));
	BtSmpBondClearAll();
	memcpy(s_Flash, s_Image, sizeof(s_Image));
	assert(BtBondStoreInit(&s_BondMem) == 0);
	BtSmpBondLoad();
	assert(!BtSmpBondKeysLookup(0, 0, 0, &keys));
	assert(BtSmpBondKeysLookup(1, 0, 0, &keys));
	assert(!memcmp(keys.Ltk, replacement.Ltk, sizeof(keys.Ltk)));
	assert(!s_Suspended);
}
