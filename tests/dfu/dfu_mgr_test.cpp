// DfuMgr, the API every DFU protocol uses, on simulated memory.
//
// Manifest first: every bad manifest is refused with no memory operation at
// all, good ones install in pieces of any size with resends, older versions
// are refused, a tampered payload never becomes startable, and power lost at
// any memory operation leaves either the old image, no image, or the new one.
// Image in order: refused when manifest only, signature checked at Finish.
// On every memory kind, direct (stage 0) and slot 1 (application).

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <random>
#include <string>
#include <vector>

#include "dfu_host.h"
#include "crc.h"
#include "crypto/crypto_softaes.h"
#include "dfu/dfu_mgr.h"
#include "dfu/dfu_group.h"
#include "dfu/dfu_nordic_objects.h"
#include "crypto/crypto_softsha256.h"
#include "crypto/crypto_uecc.h"

static int s_Fail = 0;
static int s_Pass = 0;

#define CHECK(c) do { if (c) { s_Pass++; } else { s_Fail++; \
	fprintf(stderr, "%s:%d: CHECK(%s)\n", __FILE__, __LINE__, #c); } } while (0)

static std::string s_Dir;

alignas(16) static uint8_t s_ShaMem[CRYPTO_SOFTSHA256_MEMSIZE];
alignas(16) static uint8_t s_EccMem[CRYPTO_UECC_MEMSIZE];
static HashEngine *s_Sha;
static std::vector<uint8_t> s_Key1;
static DfuImgKey_t s_Key;
static DfuBootCfg_t s_BootCfg;

static std::vector<uint8_t> Img(const char *pName)
{
	return HostReadFile(s_Dir + "/" + pName);
}

// An image as the host tool splits it: manifest (header + TLVs), payload.
struct Split {
	std::vector<uint8_t> Man;
	std::vector<uint8_t> Pay;
};

static Split SplitImg(const std::vector<uint8_t> &F)
{
	DfuImgHdr_t h;
	memcpy(&h, F.data(), sizeof(h));

	Split s;
	s.Man.assign(F.begin(), F.begin() + h.HdrSize);
	s.Man.insert(s.Man.end(), F.begin() + h.HdrSize + h.ImgSize, F.end());
	s.Pay.assign(F.begin() + h.HdrSize, F.begin() + h.HdrSize + h.ImgSize);

	return s;
}

// The boot, as after a reset. Returns the address started, 0 when none.
static uintptr_t Reboot(void)
{
	if (setjmp(g_HostStartJmp) != 0)
	{
		return g_HostStartAddr;
	}
	(void)DfuBootRun(s_BootCfg);
	return 0;
}

// Version of slot 0 through its record, major only, -1 when none.
static int Slot0Major(void)
{
	DfuImgInfo_t info;
	DfuLayout_t lay = HostLayout();

	return DfuSlot0Parse(lay, &info) == DFU_IMG_OK ? info.Hdr.Ver.Major : -1;
}

// A whole manifest upload in random pieces, some sent twice or overlapping.
static int Send(DfuMgr &Mgr, const Split &S, std::mt19937 &Rng, bool bCommit)
{
	int res = Mgr.BeginManifest(S.Man.data(), (uint32_t)S.Man.size());
	if (res != DFU_IMG_OK)
	{
		return res;
	}

	uint32_t off = 0;

	while (off < S.Pay.size())
	{
		uint32_t l = 1 + Rng() % 700;
		if (l > S.Pay.size() - off)
		{
			l = (uint32_t)(S.Pay.size() - off);
		}

		// Now and then back up a little, as a host resending would.
		uint32_t from = off;
		if (off > 64 && Rng() % 5 == 0)
		{
			from = off - 1 - Rng() % 64;
		}
		uint32_t len = l + (off - from);

		res = Mgr.Write(from, S.Pay.data() + from, len);
		if (res != DFU_IMG_OK)
		{
			return res;
		}
		off += l;
		CHECK(Mgr.Offset() == off);
		CHECK(Mgr.Crc() == crc32_ieee((uint8_t *)S.Pay.data(), (int)off));
	}

	res = Mgr.Finish(nullptr);
	if (res != DFU_IMG_OK)
	{
		return res;
	}

	return bCommit ? (Mgr.Commit() ? DFU_IMG_OK : DFU_IMG_ERR_READ) : res;
}

// Each bad manifest: refused, and not one erase or write.
static void BadManifests(DfuMgr &Mgr)
{
	std::vector<std::vector<uint8_t>> bad;

	bad.push_back(SplitImg(Img("v1_badsig.bin")).Man);
	bad.push_back(SplitImg(Img("v2_key2.bin")).Man);
	bad.push_back(SplitImg(Img("v2_nosig.bin")).Man);

	std::vector<uint8_t> m = SplitImg(Img("v2.bin")).Man;
	std::vector<uint8_t> t;

	t = m; t[0] ^= 1; bad.push_back(t);					// magic
	t = m; t.push_back(0); bad.push_back(t);			// junk after TLVs
	t = m; t.pop_back(); bad.push_back(t);				// TLVs cut short
	t.assign(m.begin(), m.begin() + 32); bad.push_back(t);	// header alone
	t.assign(m.begin(), m.begin() + 16); bad.push_back(t);	// half a header
	t = m; t[12] = 0xFF; t[13] = 0xFF; t[14] = 0xFF; t[15] = 0x7F;
	bad.push_back(t);									// ImgSize huge
	t = m; t[8] = 0x10; t[9] = 0; bad.push_back(t);		// HdrSize 16
	t = m; t[t.size() - 5] ^= 0x40; bad.push_back(t);	// signature bytes

	for (size_t i = 0; i < bad.size(); i++)
	{
		int ops = g_HostMemOps;
		int res = Mgr.BeginManifest(bad[i].data(), (uint32_t)bad[i].size());

		CHECK(res != DFU_IMG_OK);
		CHECK(g_HostMemOps == ops);
		CHECK(Mgr.State() == DFU_MGR_STATE_IDLE);
		if (res == DFU_IMG_OK || g_HostMemOps != ops)
		{
			fprintf(stderr, "  bad manifest %zu: res %d, ops %d\n", i, res,
					g_HostMemOps - ops);
		}
	}

	int ops = g_HostMemOps;
	CHECK(Mgr.BeginManifest(nullptr, 100) != DFU_IMG_OK);
	CHECK(Mgr.BeginManifest(m.data(), DFU_MGR_MANIFEST_MAX + 1) != DFU_IMG_OK);
	CHECK(g_HostMemOps == ops);
}

// Power lost at the n-th memory operation of a manifest upload. Nothing that
// owns memory is live across the jump.
static bool CutSend(DfuMgr &Mgr, const Split &S, int n)
{
	static uint32_t off;

	off = 0;
	g_HostFailAfter = n;
	if (setjmp(g_HostPowerJmp) != 0)
	{
		g_HostFailAfter = -1;
		Mgr.Abort();
		return true;
	}
	if (Mgr.BeginManifest(S.Man.data(), (uint32_t)S.Man.size()) == DFU_IMG_OK)
	{
		while (off < S.Pay.size())
		{
			uint32_t l = S.Pay.size() - off < 512 ? (uint32_t)(S.Pay.size() - off)
												  : 512;
			(void)Mgr.Write(off, S.Pay.data() + off, l);
			off += l;
		}
		if (Mgr.Finish(nullptr) == DFU_IMG_OK)
		{
			(void)Mgr.Commit();
		}
	}
	g_HostFailAfter = -1;

	return false;
}

static void TestDirect(HostMem Kind)
{
	HostFlashInit(Kind);
	printf("direct %s\n", HostMemName(Kind));

	DfuStore_t st;
	CHECK(DfuStoreTgt(&st, HOST_SLOT0, HOST_SLOT0_SIZE));

	DfuMgrCfg_t cfg = {
		.pStore = &st, .bDirect = true, .bManifestOnly = true,
		.bAllowDowngrade = false, .pHash = s_Sha, .pBoot = &s_BootCfg,
	};
	DfuMgr mgr;

	// Direct mode without keys is refused.
	DfuMgrCfg_t nokey = cfg;
	nokey.pBoot = nullptr;
	CHECK(mgr.Init(nokey) == false);

	CHECK(mgr.Init(cfg));

	std::mt19937 rng(100 + (unsigned)Kind);
	Split s1 = SplitImg(Img("v1.bin")), s2 = SplitImg(Img("v2.bin")),
		  sp = SplitImg(Img("v2_prot.bin")), s3 = SplitImg(Img("v3.bin"));

	// Nothing there: every bad manifest still touches nothing.
	BadManifests(mgr);
	CHECK(Reboot() == 0);

	// v1, then it boots.
	CHECK(Send(mgr, s1, rng, true) == DFU_IMG_OK);
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(Slot0Major() == 1);
	CHECK(mgr.CurVer().Major == 1);

	// With v1 in place, bad manifests leave it startable.
	BadManifests(mgr);
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(Slot0Major() == 1);

	// State rules.
	CHECK(mgr.Write(0, s1.Pay.data(), 4) == DFU_MGR_ERR_STATE);
	CHECK(mgr.Finish(nullptr) == DFU_MGR_ERR_STATE);
	CHECK(mgr.Commit() == false);
	CHECK(mgr.BeginImage(1000) == DFU_MGR_ERR_STATE);

	// Offset rules.
	CHECK(mgr.BeginManifest(s2.Man.data(), (uint32_t)s2.Man.size()) ==
		  DFU_IMG_OK);
	CHECK(mgr.Write(4, s2.Pay.data() + 4, 4) == DFU_MGR_ERR_OFFSET);
	CHECK(mgr.Write(0, s2.Pay.data(), 100) == DFU_IMG_OK);
	CHECK(mgr.Write(0, s2.Pay.data(), 50) == DFU_IMG_OK);	// resend
	CHECK(mgr.Offset() == 100);
	CHECK(mgr.Write(100, s2.Pay.data(), (uint32_t)s2.Pay.size()) ==
		  DFU_IMG_ERR_SIZE);
	CHECK(mgr.Finish(nullptr) == DFU_MGR_ERR_STATE);		// not all in
	mgr.Abort();
	// The record went at BeginManifest: nothing startable now.
	CHECK(Reboot() == 0);

	// v2 with a padded header, then v2 with protected TLVs.
	CHECK(Send(mgr, s2, rng, true) == DFU_IMG_OK);
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(Slot0Major() == 2);
	CHECK(Send(mgr, sp, rng, true) == DFU_IMG_OK);
	CHECK(Reboot() == HOST_SLOT0);

	// Older: refused before anything is touched, v2 stays.
	int ops = g_HostMemOps;
	CHECK(mgr.BeginManifest(s1.Man.data(), (uint32_t)s1.Man.size()) ==
		  DFU_MGR_ERR_VERSION);
	CHECK(g_HostMemOps == ops);
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(Slot0Major() == 2);

	// Tampered payload, good manifest: never startable.
	{
		Split t = s3;
		t.Pay[t.Pay.size() / 2] ^= 0x01;
		CHECK(Send(mgr, t, rng, true) == DFU_IMG_ERR_HASH);
		CHECK(mgr.Commit() == false);
		CHECK(Reboot() == 0);
	}

	// Checked but not committed: not startable either.
	CHECK(Send(mgr, s3, rng, false) == DFU_IMG_OK);
	CHECK(Reboot() == 0);
	CHECK(mgr.Commit());
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(Slot0Major() == 3);

	// Downgrade allowed by configuration.
	DfuMgrCfg_t dcfg = cfg;
	dcfg.bAllowDowngrade = true;
	DfuMgr dm;
	CHECK(dm.Init(dcfg));
	CHECK(dm.CurVer().Major == 3);
	CHECK(Send(dm, s1, rng, true) == DFU_IMG_OK);
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(Slot0Major() == 1);

	// Power lost at every memory operation of a v2 upload over v1.
	int cuts = 0;
	for (int n = 0; ; n++)
	{
		CHECK(Send(dm, s1, rng, true) == DFU_IMG_OK);
		CHECK(Slot0Major() == 1);

		bool cut = CutSend(dm, s2, n);
		uintptr_t a = Reboot();
		int maj = Slot0Major();

		// Old, none, or new; never anything else.
		CHECK(a == 0 || a == HOST_SLOT0);
		CHECK(a == 0 || maj == 1 || maj == 2);
		if (cut == false)
		{
			CHECK(a == HOST_SLOT0 && maj == 2);
			break;
		}
		cuts++;

		// A new upload always recovers.
		CHECK(Send(dm, s2, rng, true) == DFU_IMG_OK);
		CHECK(Reboot() == HOST_SLOT0);
		CHECK(Slot0Major() == 2);
	}
	CHECK(cuts > 10);
	printf("  %d power cuts\n", cuts);

	// Image in order, allowed by configuration: signature checked at Finish.
	DfuMgrCfg_t icfg = cfg;
	icfg.bManifestOnly = false;
	icfg.bAllowDowngrade = true;
	DfuMgr im;
	CHECK(im.Init(icfg));

	std::vector<uint8_t> f = Img("v3.bin");
	CHECK(im.BeginImage((uint32_t)f.size()) == DFU_IMG_OK);
	CHECK(im.Write(0, f.data(), 100) == DFU_IMG_OK);
	CHECK(im.Write(100, f.data() + 100, (uint32_t)f.size() - 100) == DFU_IMG_OK);
	CHECK(im.Finish(nullptr) == DFU_IMG_OK);
	CHECK(im.Commit());
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(Slot0Major() == 3);

	f = Img("v1_badsig.bin");
	CHECK(im.BeginImage((uint32_t)f.size()) == DFU_IMG_OK);
	CHECK(im.Write(0, f.data(), (uint32_t)f.size()) == DFU_IMG_OK);
	CHECK(im.Finish(nullptr) == DFU_IMG_ERR_SIG);
	CHECK(im.Commit() == false);
	CHECK(Reboot() == 0);
}

// Slot 1, as an application does: the boot installs.
static void TestSlot1(HostMem Kind)
{
	HostFlashInit(Kind);
	printf("slot 1 %s\n", HostMemName(Kind));

	DfuStore_t st;
	CHECK(DfuStoreTgt(&st, HOST_SLOT1, HOST_SLOT1_SIZE));

	DfuMgrCfg_t cfg = {
		.pStore = &st, .bDirect = false, .bManifestOnly = false,
		.bAllowDowngrade = false, .pHash = s_Sha, .pBoot = &s_BootCfg,
	};
	DfuMgr mgr;
	CHECK(mgr.Init(cfg));

	std::mt19937 rng(200 + (unsigned)Kind);
	Split s1 = SplitImg(Img("v1.bin")), s2 = SplitImg(Img("v2.bin"));

	// With keys given, a bad signature touches nothing here either.
	BadManifests(mgr);

	CHECK(Send(mgr, s1, rng, true) == DFU_IMG_OK);
	CHECK(HostPending() == DFU_TRAILER_PENDING);
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(Slot0Major() == 1);

	// A new DfuMgr, as after the application restarts, sees v1.
	DfuMgr m2;
	CHECK(m2.Init(cfg));
	CHECK(m2.CurVer().Major == 1);
	CHECK(Send(m2, s2, rng, true) == DFU_IMG_OK);
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(Slot0Major() == 2);

	// Without keys the manifest is only checked for form; the boot still
	// refuses a bad signature at install.
	DfuMgrCfg_t ncfg = cfg;
	ncfg.pBoot = nullptr;
	ncfg.bAllowDowngrade = true;
	DfuMgr nm;
	CHECK(nm.Init(ncfg));
	Split sb = SplitImg(Img("v1_badsig.bin"));
	CHECK(Send(nm, sb, rng, true) == DFU_IMG_OK);
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(Slot0Major() == 2);
}

// A whole image sent in order.
static int SendImage(DfuMgr &Mgr, const std::vector<uint8_t> &F, bool bCommit)
{
	int res = Mgr.BeginImage((uint32_t)F.size());

	if (res == DFU_IMG_OK)
	{
		res = Mgr.Write(0, F.data(), (uint32_t)F.size());
	}
	if (res == DFU_IMG_OK)
	{
		res = Mgr.Finish(nullptr);
	}
	if (res == DFU_IMG_OK && bCommit && Mgr.Commit() == false)
	{
		res = DFU_IMG_ERR_READ;
	}

	return res;
}

static uint32_t Stored(void)
{
	DfuLayout_t lay = HostLayout();

	return DfuSecCntStored(lay);
}

// Security counter through DfuMgr, direct mode. Downgrade is allowed so the
// counter is the only rule at work.
static void TestSecCntDirect(HostMem Kind)
{
	HostFlashInit(Kind);
	printf("security counter, direct %s\n", HostMemName(Kind));

	DfuStore_t st;
	CHECK(DfuStoreTgt(&st, HOST_SLOT0, HOST_SLOT0_SIZE));

	DfuMgrCfg_t cfg = {
		.pStore = &st, .bDirect = true, .bManifestOnly = false,
		.bAllowDowngrade = true, .pHash = s_Sha, .pBoot = &s_BootCfg,
	};
	DfuMgr mgr;
	bool area = HostLayout().CntSize != 0;
	CHECK(mgr.Init(cfg));

	std::mt19937 rng(300 + (unsigned)Kind);
	Split c1 = SplitImg(Img("cnt1.bin")), c3 = SplitImg(Img("cnt3.bin")),
		  c3b = SplitImg(Img("cnt3b.bin")), tam = SplitImg(Img("cnt9_tamper.bin"));

	CHECK(Send(mgr, c3, rng, true) == DFU_IMG_OK);
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(Stored() == (area ? 3U : 0U));

	CHECK(mgr.Init(cfg));

	// A lower counter is refused from the manifest, before any memory
	// operation: what runs keeps running.
	int ops = g_HostMemOps;
	CHECK(mgr.BeginManifest(c1.Man.data(), (uint32_t)c1.Man.size()) ==
		  DFU_IMG_ERR_SECCNT);
	CHECK(g_HostMemOps == ops);
	CHECK(Reboot() == HOST_SLOT0);

	// A counter changed in the manifest passes its signature, which covers
	// the hash, and fails the hash at the end. It is not recorded.
	CHECK(Send(mgr, tam, rng, true) == DFU_IMG_ERR_HASH);
	CHECK(mgr.Commit() == false);
	CHECK(Stored() == (area ? 3U : 0U));

	// Image in order: the signature is checked at the end, then the counter.
	CHECK(SendImage(mgr, Img("cnt9_badsig.bin"), true) == DFU_IMG_ERR_SIG);
	CHECK(Stored() == (area ? 3U : 0U));
	CHECK(SendImage(mgr, Img("cnt1.bin"), true) == DFU_IMG_ERR_SECCNT);
	CHECK(mgr.Commit() == false);
	CHECK(Stored() == (area ? 3U : 0U));
	CHECK(Reboot() == 0);

	// The same counter is taken, a higher one raises the floor before the
	// image can start.
	CHECK(Send(mgr, c3b, rng, true) == DFU_IMG_OK);
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(Stored() == (area ? 3U : 0U));
	CHECK(SendImage(mgr, Img("cnt9.bin"), false) == DFU_IMG_OK);
	CHECK(Stored() == (area ? 9U : 0U));
	CHECK(Reboot() == 0);
	CHECK(mgr.Commit());
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(Slot0Major() == 4);

	CHECK(g_HostNorViolations == 0);
}

// The same through slot 1, as an application: it refuses what stage 0 would
// refuse, and records nothing, only stage 0 does.
static void TestSecCntSlot1(HostMem Kind)
{
	HostFlashInit(Kind);
	printf("security counter, slot 1 %s\n", HostMemName(Kind));

	DfuStore_t st;
	CHECK(DfuStoreTgt(&st, HOST_SLOT1, HOST_SLOT1_SIZE));

	DfuMgrCfg_t cfg = {
		.pStore = &st, .bDirect = false, .bManifestOnly = false,
		.bAllowDowngrade = true, .pHash = s_Sha, .pBoot = &s_BootCfg,
	};
	DfuMgr mgr;
	bool area = HostLayout().CntSize != 0;
	CHECK(mgr.Init(cfg));

	std::mt19937 rng(400 + (unsigned)Kind);
	Split c1 = SplitImg(Img("cnt1.bin")), c3 = SplitImg(Img("cnt3.bin"));

	CHECK(Send(mgr, c3, rng, true) == DFU_IMG_OK);
	CHECK(Stored() == 0);			// the application records nothing
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(Stored() == (area ? 3U : 0U));

	CHECK(mgr.Init(cfg));
	int ops = g_HostMemOps;
	CHECK(mgr.BeginManifest(c1.Man.data(), (uint32_t)c1.Man.size()) ==
		  DFU_IMG_ERR_SECCNT);
	CHECK(g_HostMemOps == ops);

	// An image already in slot 1, from an earlier session.
	HostPutSlot1(Img("cnt1.bin"), false);
	CHECK(mgr.MarkPending() == DFU_IMG_ERR_SECCNT);
	CHECK(HostPending() != DFU_TRAILER_PENDING);
	HostPutSlot1(Img("cnt3b.bin"), false);
	CHECK(mgr.MarkPending() == DFU_IMG_OK);
	CHECK(HostPending() == DFU_TRAILER_PENDING);
	CHECK(Stored() == (area ? 3U : 0U));

	// Without keys the application can enforce the persistent counter.
	DfuMgrCfg_t ncfg = cfg;
	ncfg.pBoot = nullptr;
	DfuMgr nm;
	CHECK(nm.Init(ncfg));
	CHECK(nm.BeginManifest(c1.Man.data(), (uint32_t)c1.Man.size()) ==
		  (area ? DFU_IMG_ERR_SECCNT : DFU_IMG_OK));

	if (area == false)
	{
		CHECK(Send(nm, c1, rng, true) == DFU_IMG_OK);
		CHECK(Reboot() == HOST_SLOT0);
		CHECK(Slot0Major() == 3);
	}

	CHECK(g_HostNorViolations == 0);
}

// SPI-like store: different capacity from the linker slot, accessed only
// through Nvm. Leave a valid pending image in internal slot 1 as a sentinel.
static void TestExternal(void)
{
	HostFlashInit(HOST_MEM_NOR);
	HostNvm nvm(HOST_FLASH_BASE + 0x23000, 0x18000);
	DfuStore_t store;
	DfuMgr mgr;
	DfuMgrCfg_t cfg = { &store, false, false, false, s_Sha, &s_BootCfg };
	std::vector<uint8_t> image = Img("cnt2.bin");
	DfuLayout_t lay = HostLayout();
	uint32_t word;

	CHECK(DfuStoreNvm(&store, &nvm));
	CHECK(!mgr.Init(cfg));
	CHECK(mgr.InitExternal(cfg));
	CHECK(SendImage(mgr, image, true) == DFU_IMG_OK);
	HostPutSlot1(Img("v3.bin"), true);
	if (setjmp(g_HostStartJmp) == 0)
	{
		CHECK(DfuBootRun(s_BootCfg, store) == DFU_IMG_OK);
		CHECK(false);
	}
	CHECK(HostPending() == DFU_TRAILER_PENDING && HostDone() == DFU_ERASED_WORD);
	CHECK(store.Read(&store, store.Size - lay.Unit, &word, sizeof(word)));
	CHECK(word == DFU_TRAILER_DONE);
	CHECK(DfuSecCntStored(lay) == (lay.CntSize ? 2U : 0U));
	CHECK(Slot0Major() == 2);
	CHECK(g_HostNorViolations == 0);
}

static int BootTrial(const DfuStore_t &Store)
{
	if (setjmp(g_HostStartJmp))
	{
		return (int)g_HostStartAddr;
	}
	return DfuBootTrial(s_BootCfg, Store);
}

static void TestTrial(void)
{
	HostFlashInit(HOST_MEM_NOR);
	HostNvm nvm(HOST_FLASH_BASE + 0x23000, 0x18000);
	DfuStore_t stage, internal;
	DfuMgr mgr;
	DfuMgrCfg_t cfg = { &stage, false, false, false, s_Sha, &s_BootCfg };
	DfuLayout_t lay = HostLayout();
	const std::vector<uint8_t> old = Img("cnt2.bin");
	const std::vector<uint8_t> next = Img("cnt3.bin");

	CHECK(DfuStoreNvm(&stage, &nvm));
	CHECK(DfuStoreTgt(&internal, HOST_SLOT1, HOST_SLOT1_SIZE));
	if (!lay.CntSize)
	{
		CHECK(BootTrial(stage) == DFU_IMG_ERR_SIZE);
		return;
	}
	HostPutSlot1(old, true);
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(!DfuTrialConfirm(internal));
	for (int confirm = 0; confirm <= 1; confirm++)
	{
		CHECK(mgr.InitExternal(cfg));
		CHECK(SendImage(mgr, next, true) == DFU_IMG_OK);
		CHECK(BootTrial(stage) == HOST_SLOT0);
		CHECK(Slot0Major() == 3);
		CHECK(DfuSecCntStored(lay) == 2);
		if (confirm)
		{
			CHECK(DfuTrialConfirm(internal));
			CHECK(DfuTrialConfirm(internal));
		}
		CHECK(BootTrial(stage) == HOST_SLOT0);
		CHECK(Slot0Major() == (confirm ? 3 : 2));
		CHECK(DfuSecCntStored(lay) == (confirm ? 3U : 2U));
		CHECK(!DfuTrialConfirm(internal));
		CHECK(BootTrial(stage) == HOST_SLOT0);
	}
	CHECK(g_HostNorViolations == 0);
}

// Exercise every internal NOR write and erase of trial launch, rollback and
// counter promotion. Each iteration starts with the same durable bytes.
static void TestTrialCuts(void)
{
	HostFlashInit(HOST_MEM_NOR);
	HostNvm nvm(HOST_FLASH_BASE + 0x23000, 0x18000);
	DfuStore_t stage, internal;
	DfuMgr mgr;
	DfuMgrCfg_t cfg = { &stage, false, false, false, s_Sha, &s_BootCfg };
	DfuLayout_t lay = HostLayout();
	std::vector<uint8_t> baseline(HOST_FLASH_SIZE);
	std::vector<uint8_t> state(HOST_FLASH_SIZE);

	if (!lay.CntSize)
	{
		return;
	}
	CHECK(DfuStoreNvm(&stage, &nvm));
	CHECK(DfuStoreTgt(&internal, HOST_SLOT1, HOST_SLOT1_SIZE));
	HostPutSlot1(Img("cnt2.bin"), true);
	CHECK(Reboot() == HOST_SLOT0);
	CHECK(mgr.InitExternal(cfg));
	CHECK(SendImage(mgr, Img("cnt3.bin"), true) == DFU_IMG_OK);
	memcpy(baseline.data(), HostFlash(HOST_FLASH_BASE), baseline.size());
	for (int phase = 0; phase < 3; phase++)
	{
		memcpy(HostFlash(HOST_FLASH_BASE), baseline.data(), baseline.size());
		if (phase > 0)
		{
			CHECK(BootTrial(stage) == HOST_SLOT0);
		}
		if (phase == 2)
		{
			CHECK(DfuTrialConfirm(internal));
		}
		memcpy(state.data(), HostFlash(HOST_FLASH_BASE), state.size());
		for (volatile int cut = 0; ; cut = cut + 1)
		{
			memcpy(HostFlash(HOST_FLASH_BASE), state.data(), state.size());
			g_HostFailAfter = cut;
			if (setjmp(g_HostPowerJmp) == 0)
			{
				CHECK(BootTrial(stage) == HOST_SLOT0);
				g_HostFailAfter = -1;
				break;
			}
			g_HostFailAfter = -1;
			CHECK(BootTrial(stage) == HOST_SLOT0);
			CHECK(BootTrial(stage) == HOST_SLOT0);
			CHECK(Slot0Major() == (phase == 2 ? 3 : 2));
			CHECK(DfuSecCntStored(lay) == (phase == 2 ? 3U : 2U));
			CHECK(g_HostNorViolations == 0);
		}
	}
}

static void TestNordicPackage(void)
{
	HostFlashInit(HOST_MEM_NOR);
	DfuStore_t stage;
	std::vector<uint8_t> dat(33, 0xa5);
	std::vector<uint8_t> bin(4197, 0x18);
	DfuMap_t dm = { (uintptr_t)dat.data(), (uint32_t)dat.size() };
	DfuMap_t bm = { (uintptr_t)bin.data(), (uint32_t)bin.size() };
	DfuSource_t init = { DfuMapRead, &dm, dm.Size };
	DfuSource_t firmware = { DfuMapRead, &bm, bm.Size };
	const DfuNordicStage_t *h = (const DfuNordicStage_t *)HOST_SLOT1;

	CHECK(DfuStoreTgt(&stage, HOST_SLOT1, HOST_SLOT1_SIZE));
	firmware.Size = stage.Size;
	CHECK(DfuMgr::StageNordic(stage, init, firmware) == DFU_IMG_ERR_SIZE);
	firmware.Size = bm.Size + 1;
	CHECK(DfuMgr::StageNordic(stage, init, firmware) == DFU_IMG_ERR_READ);
	CHECK(h->Magic != DFU_NORDIC_STAGE_MAGIC);
	firmware.Size = bm.Size;
	for (volatile int cut = 0; ; cut = cut + 1)
	{
		HostFlashErase();
		g_HostFailAfter = cut;
		if (!setjmp(g_HostPowerJmp))
		{
			CHECK(DfuMgr::StageNordic(stage, init, firmware) == DFU_IMG_OK);
			g_HostFailAfter = -1;
			break;
		}
		g_HostFailAfter = -1;
		CHECK(h->Magic != DFU_NORDIC_STAGE_MAGIC);
	}
	CHECK(h->Magic == DFU_NORDIC_STAGE_MAGIC && h->InitSize == dm.Size);
	CHECK(h->DataSize == bm.Size && h->DataOff == DFU_NORDIC_FILES_OFF + 48);
	CHECK(!memcmp((void *)(HOST_SLOT1 + DFU_NORDIC_FILES_OFF), dat.data(), dat.size()));
	CHECK(!memcmp((void *)(HOST_SLOT1 + h->DataOff), bin.data(), bin.size()));
	CHECK(*(const uint32_t *)(HOST_SLOT1 + sizeof(*h)) == UINT32_MAX);
	CHECK(g_HostNorViolations == 0);
}

static void TestNordicObjects(void)
{
	HostFlashInit(HOST_MEM_NOR);
	DfuStore_t stage;
	DfuNordicObjects server;
	alignas(16) uint8_t object[4096];
	uint8_t reply[15];
	const std::vector<uint8_t> image = Img("app1.bin");

	CHECK(DfuStoreTgt(&stage, HOST_SLOT1, HOST_SLOT1_SIZE));
	for (int kind = 0; kind < 4; kind++)
	{
		std::string file = "nordic" + std::to_string(kind) + ".dat";
		std::vector<uint8_t> dat = Img(file.c_str());
		auto request = [&](std::vector<uint8_t> pkt) {
			return server.Request(pkt.data(), pkt.size(), reply);
		};
		auto send = [&](unsigned type, const std::vector<uint8_t> &data, uint32_t start, unsigned n) {
			CHECK(request({1, (uint8_t)type, (uint8_t)n, (uint8_t)(n >> 8), 0, 0}) == 3);
			CHECK(reply[2] == 1);
			uint32_t end = start + n;
			for (uint32_t off = start; off < end; )
			{
				uint32_t count = std::min(100U, end - off);
				std::vector<uint8_t> pkt = {8};
				pkt.insert(pkt.end(), data.begin() + off, data.begin() + off + count);
				CHECK(request(pkt) == 0);
				off += count;
			}
			CHECK(request({3}) == 11);
			uint32_t checksum;
			memcpy(&checksum, reply + 7, 4);
			CHECK(checksum == crc32_ieee_cont(0, data.data(), end));
			CHECK(request({4}) == 3);
			return reply[2];
		};
		// Reuse a staging partition containing an old package.
		memset(HostFlash(stage.Addr), 0, stage.Size);
		CHECK(server.Init(stage, s_BootCfg, object, sizeof(object), 128));
		CHECK(request({9, 0xc0}) == 4 && reply[3] == 0xc0);
		CHECK(request({7}) == 5 && reply[3] == 128);
		CHECK(request({6, 1}) == 15 && reply[2] == 1);
		int ops = g_HostMemOps;
		dat.back() ^= 1;
		CHECK(send(1, dat, 0, dat.size()) == 5);
		CHECK(g_HostMemOps == ops);
		dat.back() ^= 1;
		CHECK(send(1, dat, 0, dat.size()) == 1);
		CHECK(*HostFlash(stage.Addr + stage.EraseSize) == 0);
		if (!kind)
		{
			std::vector<uint8_t> corrupt = image;
			corrupt.back() ^= 1;
			for (uint32_t off = 0; off < corrupt.size(); )
			{
				uint32_t n = std::min((uint32_t)sizeof(object), (uint32_t)corrupt.size() - off);
				CHECK(send(2, corrupt, off, n) == (off + n == corrupt.size() ? 5 : 1));
				off += n;
			}
			CHECK(!server.Pending());
			DfuNordicStage_t h;
			CHECK(stage.Read(&stage, 0, &h, sizeof(h)) && h.Magic != DFU_NORDIC_STAGE_MAGIC);
			CHECK(send(1, dat, 0, dat.size()) == 1);
		}
		for (uint32_t off = 0; off < image.size(); )
		{
			uint32_t count = std::min((uint32_t)sizeof(object), (uint32_t)image.size() - off);
			CHECK(send(2, image, off, count) == 1);
			off += count;
			CHECK(request({6, 2}) == 15);
			uint32_t reported;
			memcpy(&reported, reply + 7, 4);
			CHECK(reported == off);
		}
		CHECK(server.Pending());
		CHECK(request({4}) == 3 && reply[2] == 1);
		DfuNordicStage_t h;
		CHECK(stage.Read(&stage, 0, &h, sizeof(h)));
		CHECK(h.Magic == DFU_NORDIC_STAGE_MAGIC && h.DataSize == image.size());
		CHECK(!memcmp(HostFlash(stage.Addr + DFU_NORDIC_FILES_OFF), dat.data(), dat.size()));
		CHECK(!memcmp(HostFlash(stage.Addr + h.DataOff), image.data(), image.size()));
	}
	CHECK(g_HostNorViolations == 0);
}

static void TestGroup(void)
{
	HostFlashInit(HOST_MEM_NOR);
	HostNvm nvm(HOST_FLASH_BASE + 0x23000, 0x10000);
	DfuStore_t stage, first, second;
	DfuMgr mgr;
	DfuMgrCfg_t cfg = { &stage, false, false, false, s_Sha, &s_BootCfg };
	DfuGroupTarget_t members[] = { { 2, &first }, { 7, &second } };
	const std::vector<uint8_t> a = Img("app1.bin");
	const std::vector<uint8_t> b = Img("app4.bin");
	std::vector<uint8_t> baseline(HOST_FLASH_SIZE);

	if (!HostLayout().CntSize)
	{
		return;
	}
	CHECK(DfuStoreTgt(&first, HOST_FLASH_BASE + 0x33000, 0x4000));
	CHECK(DfuStoreTgt(&second, HOST_FLASH_BASE + 0x37000, 0x4000));
	CHECK(DfuStoreNvm(&stage, &nvm));
	HostPutSlot1(Img("group2.bin"), true);
	CHECK(Reboot() == HOST_SLOT0);
	members[1].Id++;
	int initial = g_HostMemOps;
	CHECK(DfuGroupInstall(s_BootCfg, members, 2) == DFU_IMG_ERR_SIZE);
	CHECK(g_HostMemOps == initial);
	members[1].Id--;
	CHECK(DfuGroupInstall(s_BootCfg, members, 2) == DFU_IMG_OK);
	CHECK(!memcmp(HostFlash(first.Addr), a.data(), a.size()));
	CHECK(!memcmp(HostFlash(second.Addr), b.data(), b.size()));
	CHECK(mgr.InitExternal(cfg));
	CHECK(SendImage(mgr, Img("group3.bin"), true) == DFU_IMG_OK);
	CHECK(BootTrial(stage) == HOST_SLOT0);
	memcpy(baseline.data(), HostFlash(HOST_FLASH_BASE), baseline.size());
	for (volatile int cut = 0; ; cut = cut + 1)
	{
		memcpy(HostFlash(HOST_FLASH_BASE), baseline.data(), baseline.size());
		g_HostFailAfter = cut;
		if (!setjmp(g_HostPowerJmp))
		{
			CHECK(DfuGroupInstall(s_BootCfg, members, 2) == DFU_IMG_OK);
			g_HostFailAfter = -1;
			break;
		}
		g_HostFailAfter = -1;
		CHECK(BootTrial(stage) == HOST_SLOT0);
		CHECK(DfuGroupInstall(s_BootCfg, members, 2) == DFU_IMG_OK);
		CHECK(Slot0Major() == 2 && !memcmp(HostFlash(first.Addr), a.data(), a.size()));
		CHECK(!memcmp(HostFlash(second.Addr), b.data(), b.size()));
	}
	CHECK(!memcmp(HostFlash(first.Addr), b.data(), b.size()));
	CHECK(!memcmp(HostFlash(second.Addr), a.data(), a.size()));
	initial = g_HostMemOps;
	CHECK(DfuGroupInstall(s_BootCfg, members, 2) == DFU_IMG_OK);
	CHECK(g_HostMemOps == initial && g_HostNorViolations == 0);
}

static void TestCompressed(void)
{
	HostFlashInit(HOST_MEM_NOR);
	DfuStore_t store;
	DfuMgr mgr;
	DfuMgrCfg_t cfg = { &store, true, true, false, s_Sha, &s_BootCfg };
	std::vector<uint32_t> workspace(8192);
	std::vector<uint8_t> expanded(16384);
	const std::vector<uint8_t> raw = Img("app4.bin");

	CHECK(DfuStoreTgt(&store, HOST_SLOT0, HOST_SLOT0_SIZE));
	CHECK(mgr.Init(cfg));
	for (const char *file : { "lzma2.bin", "lzma2armthumb.bin" })
	{
		std::vector<uint8_t> compressed = Img(file);
		auto import = [&](uint32_t size) {
			return mgr.ImportCompressed(compressed.data(), compressed.size(), expanded.data(),
										expanded.size(), workspace.data(), size);
		};
		int ops = g_HostMemOps;

		CHECK(import(32) == DFU_IMG_ERR_SIZE);
		compressed[520] ^= 1;
		CHECK(import(32768) == DFU_IMG_ERR_HASH);
		CHECK(g_HostMemOps == ops);
		compressed[520] ^= 1;
		CHECK(import(32768) == DFU_IMG_OK);
		CHECK(mgr.Commit());
		CHECK(Reboot() == HOST_SLOT0);
		CHECK(!memcmp(HostFlash(HOST_SLOT0), raw.data(), raw.size()));
	}
}

static void TestEncrypted(void)
{
	CryptoSoftAes cipher;
	uint8_t key[32];
	HostFlashInit(HOST_MEM_NOR);
	DfuStore_t store;
	DfuMgr mgr;
	DfuMgrCfg_t cfg = { &store, true, true, false, s_Sha, &s_BootCfg };

	CHECK(DfuStoreTgt(&store, HOST_SLOT0, HOST_SLOT0_SIZE));
	CHECK(mgr.Init(cfg));
	for (unsigned i = 0; i < sizeof(key); ++i)
	{
		key[i] = i;
	}
	for (unsigned len : { 16U, 32U })
	{
		std::vector<uint8_t> enc = Img(len == 16 ? "enc128.bin" : "enc256.bin");
		DfuMap_t map = { (uintptr_t)enc.data(), (uint32_t)enc.size() };
		CryptoKey kek = { len == 16 ? CRYPTO_KEY_AES_128 : CRYPTO_KEY_AES_256,
						  CRYPTO_KEY_LOC_PLAIN, CRYPTO_KEY_USE_DECRYPT, { .Plain = { key, len } } };
		int ops = g_HostMemOps;

		key[0] ^= 1;
		CHECK(mgr.ImportEncrypted(DfuMapRead, &map, map.Size, cipher, kek) == DFU_IMG_ERR_KEY);
		key[0] ^= 1;
		enc[90] ^= 1;
		CHECK(mgr.ImportEncrypted(DfuMapRead, &map, map.Size, cipher, kek) == DFU_IMG_ERR_HASH);
		enc[90] ^= 1;
		CHECK(g_HostMemOps == ops);
		CHECK(mgr.ImportEncrypted(DfuMapRead, &map, map.Size, cipher, kek) == DFU_IMG_OK);
		CHECK(mgr.Commit());
		CHECK(Reboot() == HOST_SLOT0);
		CHECK(Slot0Major() == 2);
	}
}

int main(int argc, char **argv)
{
	s_Dir = argc > 1 ? argv[1] : "build/img";

	s_Sha = CryptoSoftSha256Create(s_ShaMem, sizeof(s_ShaMem));
	s_Key1 = Img("key1.der");
	s_Key = { s_Key1.data(), (uint32_t)s_Key1.size() };
	s_BootCfg.pHash = s_Sha;
	s_BootCfg.pSign = CryptoUeccCreate(s_EccMem, sizeof(s_EccMem), nullptr);
	s_BootCfg.pKey = &s_Key;
	s_BootCfg.NbKey = 1;
	s_BootCfg.bVerifySlot0 = true;
	s_BootCfg.bAllowNoRec = false;

	TestNordicPackage();
	TestNordicObjects();
	TestGroup();
	TestCompressed();
	TestEncrypted();
	TestExternal();
	TestTrial();
	TestTrialCuts();

	const HostMem direct[] = {
		HOST_MEM_NOR, HOST_MEM_RRAM, HOST_MEM_ECC16, HOST_MEM_BIG256,
		HOST_MEM_SECT,
	};
	for (HostMem k : direct)
	{
		TestDirect(k);
	}

	const HostMem slot1[] = { HOST_MEM_NOR, HOST_MEM_RRAM, HOST_MEM_ECC16 };
	for (HostMem k : slot1)
	{
		TestSlot1(k);
	}

	for (HostMem k : direct)
	{
		TestSecCntDirect(k);
	}
	for (HostMem k : slot1)
	{
		TestSecCntSlot1(k);
	}

	CHECK(g_HostNorViolations == 0);

	printf("dfu_mgr_test: %d passed, %d failed\n", s_Pass, s_Fail);

	return s_Fail ? 1 : 0;
}
