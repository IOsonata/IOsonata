// Security counter on simulated memory: the floor, refusals whatever the
// downgrade setting says, a counter recorded only from a verified image, an
// area that is full or torn, and a power loss at every memory operation of an
// install. Built twice: with a counter area in the layout, and with
// -DSECCNT_NO_AREA without one, where the floor is the record of slot 0.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>

#include "dfu_host.h"
#include "crypto/crypto_softsha256.h"
#include "crypto/crypto_uecc.h"

#ifdef SECCNT_NO_AREA
#define HAS_AREA		false
#else
#define HAS_AREA		true
#endif

static int s_Fail = 0;
static int s_Pass = 0;

#define CHECK(c) do { if (c) { s_Pass++; } else { s_Fail++; \
	fprintf(stderr, "%s:%d: CHECK(%s)\n", __FILE__, __LINE__, #c); } } while (0)

static std::string s_Dir;

alignas(16) static uint8_t s_ShaMem[CRYPTO_SOFTSHA256_MEMSIZE];
alignas(16) static uint8_t s_EccMem[CRYPTO_UECC_MEMSIZE];
static std::vector<uint8_t> s_Key1;
static DfuImgKey_t s_Keys[1];
static DfuBootCfg_t s_Cfg;

static std::vector<uint8_t> Img(const char *pName)
{
	return HostReadFile(s_Dir + "/" + pName);
}

// One boot. Returns 1 when it started slot 0, 0 when it stayed, -1 when the
// simulated power went.
static volatile int s_Res;

static int Boot(void)
{
	g_HostStartAddr = 0;
	if (setjmp(g_HostStartJmp) != 0)
	{
		return 1;
	}
	if (setjmp(g_HostPowerJmp) != 0)
	{
		return -1;
	}
	s_Res = DfuBootRun(s_Cfg);

	return 0;
}

// Slot 0 holds this signed image, checked against the file itself.
static bool Slot0Is(const std::vector<uint8_t> &File)
{
	const DfuImgHdr_t *h = (const DfuImgHdr_t *)File.data();
	DfuLayout_t lay;
	DfuImgInfo_t info;

	if (DfuLayoutGet(&lay) == false || DfuSlot0Parse(lay, &info) != DFU_IMG_OK)
	{
		return false;
	}
	if (memcmp(HostFlash(HOST_SLOT0), File.data() + h->HdrSize, h->ImgSize) != 0)
	{
		return false;
	}
	return DfuImgVerify(s_Cfg.pHash, s_Cfg.pSign, s_Keys[0], DfuSlot0Read, &lay,
						info) == DFU_IMG_OK;
}

// The payload of this image is in slot 0, whatever the record says.
static bool PayloadIs(const std::vector<uint8_t> &File)
{
	const DfuImgHdr_t *h = (const DfuImgHdr_t *)File.data();

	return memcmp(HostFlash(HOST_SLOT0), File.data() + h->HdrSize,
				  h->ImgSize) == 0;
}

static uint32_t Floor(void)
{
	DfuLayout_t lay = HostLayout();

	DfuImgInfo_t info;
	uint32_t floor = DfuSecCntStored(lay);

	if (DfuSlot0Verify(lay, s_Cfg, &info) == DFU_IMG_OK && info.SecCnt > floor)
	{
		return info.SecCnt;
	}
	return floor;
}

static uint32_t Stored(void)
{
	DfuLayout_t lay = HostLayout();

	return DfuSecCntStored(lay);
}

static void Install(const std::vector<uint8_t> &File)
{
	HostPutSlot1(File, true);
	CHECK(Boot() == 1);
	CHECK(g_HostStartAddr == HOST_SLOT0);
	CHECK(Slot0Is(File));
	CHECK(HostDone() == DFU_TRAILER_DONE);
}

// Marked pending, refused for good: done is set, and what ran still does.
static void Refused(const std::vector<uint8_t> &File,
					const std::vector<uint8_t> &Running)
{
	HostPutSlot1(File, true);
	CHECK(Boot() == 1);
	CHECK(HostDone() == DFU_TRAILER_DONE);
	CHECK(Slot0Is(Running));
}

// The record gone, as after an interrupted install or a recovery that erased
// it, with the payload where it was.
static void EraseRecord(void)
{
	CHECK(DfuEraseRange(HOST_REC, HOST_REC_SIZE));
}

// Erased through the target layer, so the memory model knows its units are
// free to program again.
static void EraseArea(void)
{
	if (HAS_AREA)
	{
		CHECK(DfuEraseRange(HOST_CNT, HOST_CNT_SIZE));
	}
}

static void TestBasic(HostMem Kind)
{
	s_Cfg.bAllowDowngrade = true;
	s_Cfg.bVerifySlot0 = true;
	HostFlashInit(Kind);

	DfuLayout_t lay = HostLayout();

	CHECK(lay.CntSize == (HAS_AREA ? HOST_CNT_SIZE : 0));
	CHECK(lay.Cnt == (HAS_AREA ? HOST_CNT : 0));
	CHECK(Floor() == 0 && Stored() == 0);

	std::vector<uint8_t> v1 = Img("v1.bin"), c1 = Img("cnt1.bin"),
						 c2 = Img("cnt2.bin"), c3 = Img("cnt3.bin"),
						 c3b = Img("cnt3b.bin"), c9 = Img("cnt9.bin"),
						 c9old = Img("cnt9_old.bin"), unp = Img("v1_unp_cnt.bin");

	// A counter in the unprotected area is not signed: it counts for nothing.
	Install(unp);
	CHECK(Floor() == 0 && Stored() == 0);

	// An image with no counter is counter 0, and goes on top of one.
	Install(v1);
	Install(c1);
	CHECK(Floor() == 1);
	CHECK(Stored() == (HAS_AREA ? 1U : 0U));
	Install(c3);
	CHECK(Floor() == 3);
	CHECK(Stored() == (HAS_AREA ? 3U : 0U));

	// Lower counters are refused although downgrade is allowed, and so is an
	// image with no counter.
	Refused(c1, c3);
	Refused(c2, c3);
	Refused(v1, c3);
	CHECK(Floor() == 3);

	// The same counter is taken.
	Install(c3b);
	CHECK(Floor() == 3);

	// A counter check and a version check are two rules: with downgrade
	// refused, a higher counter does not make an older version acceptable.
	s_Cfg.bAllowDowngrade = false;
	Refused(c9old, c3b);
	CHECK(Floor() == 3);
	s_Cfg.bAllowDowngrade = true;

	// An older version with a higher counter is taken when downgrade is
	// allowed, and raises the floor.
	Install(c9old);
	CHECK(Floor() == 9);
	CHECK(Stored() == (HAS_AREA ? 9U : 0U));
	Refused(c3b, c9old);
	Install(c9);
	CHECK(Floor() == 9);

	CHECK(g_HostNorViolations == 0);

	// Images that do not verify never raise the floor, whatever counter they
	// carry: the counter is only ever raised, so one taken from an altered
	// image would lock out every real update.
	HostFlashErase();
	Install(c1);
	const char *bad[] = {
		"cnt9_tamper.bin", "cnt9_badsig.bin", "cnt9_tamper_pl.bin",
	};
	for (const char *b : bad)
	{
		Refused(Img(b), c1);
		CHECK(Floor() == 1);
		CHECK(Stored() == (HAS_AREA ? 1U : 0U));
	}
	Install(c3);
	CHECK(g_HostNorViolations == 0);
}

// The record is erased in the middle of an install, or by a recovery. With a
// counter area the floor survives; without one it goes with the record, which
// is what the area is for.
static void TestRecordErased(HostMem Kind)
{
	s_Cfg.bAllowDowngrade = true;
	s_Cfg.bVerifySlot0 = true;
	HostFlashInit(Kind);

	std::vector<uint8_t> c1 = Img("cnt1.bin"), c3 = Img("cnt3.bin");

	Install(c3);
	EraseRecord();
	CHECK(Floor() == (HAS_AREA ? 3U : 0U));

	HostPutSlot1(c1, true);
	int r = Boot();
	CHECK(HostDone() == DFU_TRAILER_DONE);
	if (HAS_AREA)
	{
		CHECK(r == 0);
		CHECK(PayloadIs(c3));
		CHECK(Floor() == 3);
	}
	else
	{
		CHECK(r == 1);
		CHECK(Slot0Is(c1));
		CHECK(Floor() == 1);
	}
	CHECK(g_HostNorViolations == 0);
}

// A device whose area is blank but whose slot 0 holds a verified image: the
// next boot records its counter. Not from a record that does not verify.
static void TestSync(HostMem Kind)
{
	s_Cfg.bAllowDowngrade = true;
	s_Cfg.bVerifySlot0 = true;
	HostFlashInit(Kind);

	DfuLayout_t lay = HostLayout();
	std::vector<uint8_t> c3 = Img("cnt3.bin");

	Install(c3);
	EraseArea();
	CHECK(Stored() == 0);
	CHECK(Floor() == 3);

	// An area requires authentication even when routine boot verification is off.
	s_Cfg.bVerifySlot0 = false;
	CHECK(Boot() == 1);
	CHECK(Stored() == (HAS_AREA ? 3U : 0U));
	s_Cfg.bVerifySlot0 = true;

	// Verified: recorded.
	CHECK(Boot() == 1);
	CHECK(Stored() == (HAS_AREA ? 3U : 0U));
	CHECK(Boot() == 1);
	CHECK(Stored() == (HAS_AREA ? 3U : 0U));

	// A record whose counter was changed does not verify, and is not
	// recorded.
	EraseArea();
	const DfuRecInfo_t *ri = (const DfuRecInfo_t *)HostFlash(HOST_REC + lay.Unit);
	uint8_t *tlv = HostFlash(HOST_REC + lay.Unit) + sizeof(DfuRecInfo_t) +
				   ri->HdrLen;

	// The record holds the header, then the protected area: info word, TLV
	// header, value.
	tlv[4 + 4] ^= 0x7F;
	CHECK(Boot() == 0 && s_Res == DFU_IMG_ERR_HASH);
	CHECK(Stored() == 0);
	Install(c3);
	CHECK(g_HostNorViolations == 0);
}

// The area is full, and a unit is torn.
static void TestArea(HostMem Kind)
{
	s_Cfg.bAllowDowngrade = true;
	s_Cfg.bVerifySlot0 = true;
	HostFlashInit(Kind);

	DfuLayout_t lay = HostLayout();
	std::vector<uint8_t> c1 = Img("cnt1.bin"), c2 = Img("cnt2.bin"),
						 c3 = Img("cnt3.bin");

	if (HAS_AREA == false)
	{
		// Nothing to record in: raising is not an error, and nothing changes.
		CHECK(DfuSecCntRaise(lay, 7) == DFU_IMG_OK);
		CHECK(Stored() == 0);
		return;
	}

	uint32_t nunit = lay.CntSize / lay.Unit;

	CHECK(nunit >= 4);

	// Torn unit: the magic only. Skipped, and the next counter goes after it.
	uint32_t magic = DFU_CNT_MAGIC;

	Install(c1);
	CHECK(Stored() == 1);
	memcpy(HostFlash(HOST_CNT + lay.Unit), &magic, 4);
	CHECK(Stored() == 1);
	CHECK(DfuSecCntRaise(lay, 3) == DFU_IMG_OK);
	CHECK(Stored() == 3);
	CHECK(Boot() == 0 && s_Res == DFU_IMG_ERR_SECCNT);
	s_Cfg.bVerifySlot0 = false;
	CHECK(Boot() == 0 && s_Res == DFU_IMG_ERR_SECCNT);
	s_Cfg.bVerifySlot0 = true;
	CHECK(*(const uint32_t *)HostFlash(HOST_CNT + 2 * lay.Unit) == DFU_CNT_MAGIC);
	CHECK(*(const uint32_t *)HostFlash(HOST_CNT + 2 * lay.Unit + 4) == 3);

	// Mismatched inverse: not a counter.
	uint32_t w[3] = { DFU_CNT_MAGIC, 77, 77 };
	memcpy(HostFlash(HOST_CNT + 3 * lay.Unit), w, sizeof(w));
	CHECK(Stored() == 3);

	// Full: every unit holds counter 2. A raise has nowhere to go.
	HostFlashErase();
	Install(c3);
	EraseArea();
	uint32_t two[3] = { DFU_CNT_MAGIC, 2, ~2U };
	for (uint32_t i = 0; i < nunit; i++)
	{
		memcpy(HostFlash(HOST_CNT + i * lay.Unit), two, sizeof(two));
	}
	CHECK(Stored() == 2);
	CHECK(DfuSecCntRaise(lay, 3) == DFU_IMG_ERR_SECCNT);
	CHECK(DfuSecCntRaise(lay, 2) == DFU_IMG_OK);
	CHECK(DfuSecCntRaise(lay, 0) == DFU_IMG_OK);

	// The provisioned image cannot record its higher counter in the full area.
	CHECK(Boot() == 0 && s_Res == DFU_IMG_ERR_SECCNT);
	EraseRecord();

	// An image with the counter the area holds installs, a higher one is
	// refused for good and what ran keeps running.
	Install(c2);
	Refused(c3, c2);
	CHECK(Stored() == 2);
	CHECK(g_HostNorViolations == 0);
}

// One install of cnt3 over cnt1 cut at the n-th memory operation. Returns
// false when it finished before that operation. The next boot finishes the
// install. With bRollback and an area, an older image put in slot 1 right
// after the cut is refused when the counter was already recorded, so there is
// no point in the install where a lower counter gets in.
static bool CutRun(HostMem Kind, int n, bool bRollback, int *pRecorded)
{
	std::vector<uint8_t> c1 = Img("cnt1.bin"), c3 = Img("cnt3.bin");

	HostFlashInit(Kind);
	Install(c1);
	HostPutSlot1(c3, true);

	g_HostFailAfter = n;
	int r = Boot();
	bool cut = r == -1;
	g_HostFailAfter = -1;
	if (cut == false)
	{
		CHECK(r == 1 && Slot0Is(c3));
		CHECK(Floor() == 3);
		return false;
	}

	if (bRollback)
	{
		uint32_t stored = Stored();

		HostPutSlot1(c1, true);
		(void)Boot();
		CHECK(HostDone() == DFU_TRAILER_DONE);
		if (stored == 3)
		{
			(*pRecorded)++;
			CHECK(Slot0Is(c1) == false);
			CHECK(Floor() == 3);
		}

		return true;
	}

	CHECK(Boot() == 1);
	CHECK(Slot0Is(c3));
	CHECK(Floor() == 3);
	CHECK(HostDone() == DFU_TRAILER_DONE);
	CHECK(Boot() == 1);

	return true;
}

static void TestPowerLoss(HostMem Kind)
{
	int cuts = 0;
	int recorded = 0;

	s_Cfg.bAllowDowngrade = true;
	s_Cfg.bVerifySlot0 = true;

	for (int n = 0; ; n++)
	{
		if (CutRun(Kind, n, false, &recorded) == false)
		{
			break;
		}
		cuts++;
		if (HAS_AREA)
		{
			(void)CutRun(Kind, n, true, &recorded);
		}
	}

	CHECK(cuts > 5);
	CHECK(g_HostNorViolations == 0);
	printf("  %s: %d power cut points, counter already recorded at %d\n",
		   HostMemName(Kind), cuts, recorded);
}

int main(int argc, char **argv)
{
	s_Dir = argc > 1 ? argv[1] : "build/img";

	s_Key1 = Img("key1.der");
	s_Keys[0] = { s_Key1.data(), (uint32_t)s_Key1.size() };

	s_Cfg.pHash = CryptoSoftSha256Create(s_ShaMem, sizeof(s_ShaMem));
	s_Cfg.pSign = CryptoUeccCreate(s_EccMem, sizeof(s_EccMem), nullptr);
	s_Cfg.pKey = s_Keys;
	s_Cfg.NbKey = 1;
	s_Cfg.bVerifySlot0 = true;
	s_Cfg.bAllowNoRec = false;

	const HostMem kinds[] = {
		HOST_MEM_NOR, HOST_MEM_RRAM, HOST_MEM_ECC16, HOST_MEM_BIG256,
	};

	printf("security counter, %s\n", HAS_AREA ? "with a counter area" :
		   "no counter area");
	for (HostMem k : kinds)
	{
		TestBasic(k);
		TestRecordErased(k);
		TestSync(k);
		TestArea(k);
	}
	for (HostMem k : kinds)
	{
		TestPowerLoss(k);
	}

	printf("dfu_seccnt_test: %d passed, %d failed\n", s_Pass, s_Fail);

	return s_Fail != 0;
}
