/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Host harness for the WPA2 key exchange. Commands arrive on stdin, one per
 * line; the frames and keys the key exchange produces are printed. The access
 * point side is the independent model in run_wifi_wpa.py.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "crypto/crypto.h"
#include "net/wifi_wpa.h"

// Counting fixture in place of an entropy source, so that runs repeat
class TestRng : public RngEngine {
public:
	bool Enable() override { return true; }
	void Disable() override {}
	void Reset() override {}
	CRYPTO_STATUS Random(uint8_t *pOut, size_t Len) override
	{
		size_t i;

		for (i = 0; i < Len; i++)
		{
			pOut[i] = vNext++;
		}
		vCount++;

		return CRYPTO_STATUS_OK;
	}
	uint8_t vNext = 0x40;
	unsigned vCount = 0;
};

static Crypto s_Crypto;
static TestRng s_Rng;
static WifiWpaDev_t s_Wpa;
static bool s_TxResult = true;
static bool s_KeyResult = true;

static void Hex(const char *pName, const uint8_t *pData, size_t Len)
{
	size_t i;

	printf("%s", pName);
	for (i = 0; i < Len; i++)
	{
		printf("%02x", pData[i]);
	}
}

static size_t Bytes(const char *pText, uint8_t *pOut, size_t Max)
{
	size_t len = strlen(pText) / 2;
	size_t i;
	unsigned value;

	if (strcmp(pText, "-") == 0)
	{
		return 0;
	}
	if (len > Max)
	{
		abort();
	}
	for (i = 0; i < len; i++)
	{
		sscanf(pText + 2 * i, "%2x", &value);
		pOut[i] = (uint8_t)value;
	}

	return len;
}

static bool Tx(WifiWpaDev_t * const, const uint8_t *pData, size_t Len)
{
	Hex("tx ", pData, Len);
	printf(" %d\n", s_TxResult);

	return s_TxResult;
}

static bool Key(WifiWpaDev_t * const, WIFI_WPA_KEY_TYPE Type, uint8_t KeyId, const uint8_t *pKey, const uint8_t *pSeq)
{
	printf("key %d %u ", (int)Type, KeyId);
	Hex("", pKey, WIFI_WPA_KEY_SIZE);
	Hex(" ", pSeq, WIFI_WPA_SEQ_SIZE);
	printf(" %d\n", s_KeyResult);

	return s_KeyResult;
}

int main(void)
{
	static char line[8192];
	static char field[8][4096];
	static uint8_t data[2048];
	static uint8_t ssid[64];
	static uint8_t rsn[512];
	WifiWpaCfg_t cfg = { &s_Crypto, &s_Crypto, &s_Rng, Tx, Key };
	WifiWpaLinkCfg_t link;
	size_t len;
	int count;
	bool res;

	if (!s_Crypto.Init() || !WifiWpaInit(&s_Wpa, &cfg))
	{
		return 2;
	}
	while (fgets(line, sizeof(line), stdin))
	{
		count = sscanf(line, "%4095s %4095s %4095s %4095s %4095s %4095s %4095s %4095s", field[0], field[1],
					   field[2], field[3], field[4], field[5], field[6], field[7]);
		if (count < 1)
		{
			continue;
		}
		switch (field[0][0])
		{
			case 'S':
				link = {};
				Bytes(field[1], link.StaAddr, sizeof(link.StaAddr));
				Bytes(field[2], link.ApAddr, sizeof(link.ApAddr));
				link.SsidLen = Bytes(field[3], ssid, sizeof(ssid));
				link.pSsid = ssid;
				link.pPassword = field[4];
				link.ApRsnLen = Bytes(field[5], rsn, sizeof(rsn));
				link.pApRsn = rsn;
				link.bSha256 = field[6][0] == '1';
				link.bPmf = field[6][1] == '1';
				link.bPmfRequired = field[6][2] == '1';
				res = WifiWpaStart(&s_Wpa, &link);
				printf("start %d ", res);
				Hex("", s_Wpa.Rsn, s_Wpa.RsnLen);
				printf("\n");
				break;
			case 'R':
				len = Bytes(field[1], data, sizeof(data));
				WifiWpaRx(&s_Wpa, data, len);
				break;
			case 'D':
				len = Bytes(field[1], data, sizeof(data));
				WifiWpaTxDone(&s_Wpa, data, len, field[2][0] == '1');
				break;
			case 'T':
				s_TxResult = field[1][0] == '1';
				break;
			case 'K':
				s_KeyResult = field[1][0] == '1';
				break;
			case 'X':
				WifiWpaStop(&s_Wpa);
				break;
			default:
				return 3;
		}
		printf("state %d %u %u\n", (int)s_Wpa.State, s_Wpa.Reason, s_Rng.vCount);
		fflush(stdout);
	}

	return 0;
}
