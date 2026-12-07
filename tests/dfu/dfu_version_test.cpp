// Full signed release version record on simulated memory.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>

#include "dfu_host.h"
#include "crypto/crypto_softsha256.h"
#include "crypto/crypto_uecc.h"

#ifdef VERSION_NO_AREA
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

static bool StoredIs(const DfuImgVer_t &Ver)
{
	return DfuImgVerCmp(DfuVersionStored(HostLayout()), Ver) == 0;
}

static void Install(const std::vector<uint8_t> &File)
{
	HostPutSlot1(File, true);
	CHECK(Boot() == 1);
	CHECK(g_HostStartAddr == HOST_SLOT0);
	CHECK(Slot0Is(File));
	CHECK(HostDone() == DFU_TRAILER_DONE);
}

static void TestVersions(HostMem Kind)
{
	const DfuImgVer_t zero = {};
	const DfuImgVer_t v1 = { 1, 0, 0, 0 };
	const DfuImgVer_t v2 = { 2, 1, 3, 7 };
	const DfuImgVer_t v2next = { 2, 1, 3, 8 };
	std::vector<uint8_t> one = Img("v1.bin");
	std::vector<uint8_t> two = Img("v2.bin");
	std::vector<uint8_t> three = Img("v2_build8.bin");

	HostFlashInit(Kind);
	DfuLayout_t lay = HostLayout();
	CHECK(lay.VerAreaSize == (HAS_AREA ? HOST_CNT_SIZE : 0));
	CHECK(StoredIs(zero));
	Install(one);
	CHECK(StoredIs(HAS_AREA ? v1 : zero));
	Install(two);
	CHECK(StoredIs(HAS_AREA ? v2 : zero));
	CHECK(Boot() == 1 && Slot0Is(two));
	Install(three);
	CHECK(Boot() == 1 && Slot0Is(three));
	CHECK(StoredIs(HAS_AREA ? v2next : zero));
	CHECK(DfuImgVerCmp(v2next, v2) > 0);
	HostPutSlot1(two, true);
	CHECK(Boot() == 1 && Slot0Is(three));
	CHECK(StoredIs(HAS_AREA ? v2next : zero));
	CHECK(g_HostNorViolations == 0);
}

static void TestVersionRecord(HostMem Kind)
{
	const DfuImgVer_t zero = {};
	const DfuImgVer_t first = { 1, 2, 3, 4 };
	const DfuImgVer_t next = { 1, 2, 3, 5 };

	HostFlashInit(Kind);
	DfuLayout_t lay = HostLayout();
	CHECK(DfuVersionRaise(lay, first) == DFU_IMG_OK);
	CHECK(StoredIs(HAS_AREA ? first : zero));
	int ops = g_HostMemOps;
	CHECK(DfuVersionRaise(lay, first) == DFU_IMG_OK);
	CHECK(g_HostMemOps == ops);
	CHECK(DfuVersionRaise(lay, next) == DFU_IMG_OK);
	CHECK(StoredIs(HAS_AREA ? next : zero));
	if (HAS_AREA)
	{
		CHECK(DfuVersionRaise(lay, first) == DFU_IMG_ERR_VERSION);
		CHECK(StoredIs(next));
	}
	CHECK(g_HostNorViolations == 0);
}

static void TestCapacity(HostMem Kind)
{
	HostFlashInit(Kind);
	DfuLayout_t lay = HostLayout();
	if (!HAS_AREA)
	{
		return;
	}
	DfuImgVer_t version = { 1, 0, 0, 0 };
	uint32_t count = lay.VerAreaSize / lay.Unit;
	for (uint32_t n = 1; n <= count; n++)
	{
		version.Build = n;
		CHECK(DfuVersionRaise(lay, version) == DFU_IMG_OK);
	}
	CHECK(StoredIs(version));
	CHECK(DfuVersionRaise(lay, version) == DFU_IMG_OK);
	version.Build++;
	CHECK(DfuVersionRaise(lay, version) == DFU_IMG_ERR_VERSION);
	version.Build--;
	CHECK(StoredIs(version));
	CHECK(g_HostNorViolations == 0);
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

	printf("release version, %s\n", HAS_AREA ? "with a version area" :
		   "no version area");
	for (HostMem k : kinds)
	{
		TestVersions(k);
		TestVersionRecord(k);
		TestCapacity(k);
	}

	printf("dfu_version_test: %d passed, %d failed\n", s_Pass, s_Fail);

	return s_Fail != 0;
}
