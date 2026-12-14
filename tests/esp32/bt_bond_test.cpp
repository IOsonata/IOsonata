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
#include "bluetooth/bt_pds.h"
#include "bluetooth/bt_peer.h"
#include "bluetooth/bt_smp.h"
#include "crypto/crypto_softaes.h"
#include "nvm_flash_model.h"

static CryptoSoftAes s_Aes;

void Dispatch();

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
	static uint8_t image[sizeof(s_Flash)];
	NvmMcuIntrf intrf;
	NvmCfg_t cfg = {};
	Nvm mem;
	BtSmpKeys_t keys = {};
	BtSmpKeys_t restored = {};
	uint8_t irk[16] = { 1 };
	uint8_t addr[6] = { 0, 2, 3, 4, 5, 6 };
	unsigned i;

	assert(intrf.Init());
	assert(NvmMcuCfgInit(cfg, 0));
	assert(mem.Init(cfg, &intrf, 0, 0));
	assert(BtSmpLocalIrkSet(irk));
	Dispatch();
	assert(!BtSmpBonded(0));
	assert(BtSmpBondCount() == 0);
	keys.bValid = true;
	keys.bSc = true;
	keys.bAuthenticated = true;
	keys.EncKeySize = 16;
	memcpy(keys.IdAddr, addr, sizeof(addr));
	for (i = 0; i < 128; i++)
	{
		memset(keys.Ltk, i + 1, sizeof(keys.Ltk));
		assert(BtSmpBondAdd(0, &keys));
		Dispatch();
	}
	assert(BtSmpBondCount() == 1);
	assert(s_Erases > 1);
	memcpy(image, s_Flash, sizeof(image));
	irk[0] = 2;
	assert(BtSmpLocalIrkSet(irk));
	Dispatch();
	BtSmpBondClearAll();
	assert(!BtSmpBonded(0));
	assert(BtSmpBondCount() == 0);
	memcpy(s_Flash, image, sizeof(image));
	assert(BtPdsInit(&mem) >= 0);
	BtSmpBondLoad();
	assert(BtSmpBondCount() == 1);
	assert(BtSmpLocalIrkGet(irk) && irk[0] == 1);
	assert(BtSmpBondKeysLookup(0, 0, 0, &restored));
	assert(restored.bSc && restored.bAuthenticated && restored.EncKeySize == 16);
	assert(!memcmp(keys.Ltk, restored.Ltk, sizeof(keys.Ltk)));
	assert(!s_Suspended);
}
