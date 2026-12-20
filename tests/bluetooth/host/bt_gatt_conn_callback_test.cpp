// Connection attribution through the production ATT, GATT and peer records.
// Only the controller transport and security dependencies are replaced.

#include <cstdint>
#include <cstring>

#include "bt_test_harness.h"
#include "bluetooth/bt_app.h"
#include "bluetooth/bt_gatt.h"
#include "bluetooth/bt_gap.h"
#include "bluetooth/bt_peer.h"
#include "bluetooth/bt_smp.h"

namespace {

bttest::Context s_Test("GATT connection callback host tests");
constexpr uint16_t kLinkA = 0x0021;
constexpr uint16_t kLinkB = 0x0042;
const uint8_t s_UuidBase[16] = {
	0x31, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
	0x88, 0x99, 0xAA, 0xBB, 0, 0, 0xCC, 0xDD
};
alignas(BtDevice_t) uint8_t s_PeerMem[BT_PEER_POOL_MEMSIZE(2)];
uint8_t s_LongWrMem[512];
uint8_t s_Values[2][64];
BtGattChar_t s_Chars[2];
BtGattSrvc_t s_Service;
BtHciDevice_t s_Hci;
bool s_Registered;

struct WriteEvent {
	uint16_t ConnHdl;
	BtChar_t *pChar;
	int Offset;
	int Len;
	uint8_t Data[64];
};
struct TxEvent {
	uint16_t ConnHdl;
	BtChar_t *pChar;
	int CharIdx;
};
struct SubscriptionEvent {
	uint16_t ConnHdl;
	bool Enable;
};
WriteEvent s_Writes[16];
TxEvent s_Tx[16];
SubscriptionEvent s_Subscriptions[16];
int s_WriteCount;
int s_TxCount;
int s_SubscriptionCount;
int s_LegacyWrites;
int s_LegacyTx;

void WriteConn(uint16_t ConnHdl, BtChar_t *pChar, uint8_t *pData,
		int Offset, int Len)
{
	BT_CHECK(s_Test, s_WriteCount < 16 && Len <= 64);
	if (s_WriteCount >= 16 || Len > 64)
	{
		return;
	}
	s_Writes[s_WriteCount] = {ConnHdl, pChar, Offset, Len, {0}};
	if (Len > 0)
	{
		std::memcpy(s_Writes[s_WriteCount].Data, pData, Len);
	}
	s_WriteCount++;
}

void WriteLegacy(BtChar_t *pChar, uint8_t *pData, int Offset, int Len)
{
	s_LegacyWrites++;
	WriteConn(BT_CONN_HDL_INVALID, pChar, pData, Offset, Len);
}

void TxConn(uint16_t ConnHdl, BtChar_t *pChar, int CharIdx)
{
	BT_CHECK(s_Test, s_TxCount < 16);
	if (s_TxCount < 16)
	{
		s_Tx[s_TxCount++] = {ConnHdl, pChar, CharIdx};
	}
}

void TxLegacy(BtChar_t *pChar, int CharIdx)
{
	s_LegacyTx++;
	TxConn(BT_CONN_HDL_INVALID, pChar, CharIdx);
}

void SetNotify(BtChar_t *, bool Enable, uint16_t ConnHdl)
{
	BT_CHECK(s_Test, s_SubscriptionCount < 16);
	if (s_SubscriptionCount < 16)
	{
		s_Subscriptions[s_SubscriptionCount++] = {ConnHdl, Enable};
	}
}

uint32_t SendData(void *, uint32_t Len) { return Len; }

void Setup()
{
	BtDevice_t *pPeer;
	int i;

	BT_CHECK(s_Test, BtPeerInit(s_PeerMem, sizeof(s_PeerMem)));
	BtPeerLongWrInit(s_LongWrMem, sizeof(s_LongWrMem));
	std::memset(s_LongWrMem, 0, sizeof(s_LongWrMem));
	std::memset(&s_Hci, 0, sizeof(s_Hci));
	s_Hci.AclMaxLen = 20;
	s_Hci.SendData = SendData;
	for (i = 0; i < 2; i++)
	{
		pPeer = BtPeerAlloc(i == 0 ? kLinkA : kLinkB);
		BT_CHECK(s_Test, pPeer != nullptr);
		pPeer->Conn.MaxMtu = 247;
		pPeer->pHciDev = &s_Hci;
	}

	// The service list has no reset. Register one permanent service once.
	if (!s_Registered)
	{
		BtAttDBInit(4096);
		BtAttSetMtu(247);
		for (i = 0; i < 2; i++)
		{
			s_Chars[i].Uuid = 0xFFF1 + i;
			s_Chars[i].MaxDataLen = sizeof(s_Values[i]);
			s_Chars[i].Property = BT_GATT_CHAR_PROP_READ |
				BT_GATT_CHAR_PROP_WRITE | BT_GATT_CHAR_PROP_WRITE_WORESP |
				BT_GATT_CHAR_PROP_NOTIFY | BT_GATT_CHAR_PROP_INDICATE;
			s_Chars[i].pValue = s_Values[i];
		}
		s_Chars[1].pUuidBase = s_UuidBase;
		s_Service.UuidSrvc = 0xFFF0;
		s_Service.pCharArray = s_Chars;
		s_Service.NbChar = 2;
		BT_CHECK(s_Test, BtGattSrvcAdd(&s_Service));
		BT_CHECK(s_Test, s_Chars[0].BaseUuidIdx == 0);
		BT_CHECK(s_Test, s_Chars[1].BaseUuidIdx != 0);
		s_Registered = true;
	}
	for (i = 0; i < 2; i++)
	{
		s_Chars[i].WrCB = WriteLegacy;
		s_Chars[i].WrConnCB = WriteConn;
		s_Chars[i].TxCompleteCB = TxLegacy;
		s_Chars[i].TxCompleteConnCB = TxConn;
		s_Chars[i].SetNotifCB = SetNotify;
		s_Chars[i].ValueLen = 8;
		s_Chars[i].bNotify = false;
		s_Chars[i].bIndic = false;
	}
	std::memset(s_Values, 0, sizeof(s_Values));
	std::memset(s_Writes, 0, sizeof(s_Writes));
	std::memset(s_Tx, 0, sizeof(s_Tx));
	s_WriteCount = 0;
	s_TxCount = 0;
	s_SubscriptionCount = 0;
	s_LegacyWrites = 0;
	s_LegacyTx = 0;
}

void PutLe16(uint8_t *pData, uint16_t Value)
{
	pData[0] = (uint8_t)Value;
	pData[1] = (uint8_t)(Value >> 8);
}

void Write(uint16_t ConnHdl, uint16_t AttrHdl, const uint8_t *pData,
		int Len, bool Command = false)
{
	uint8_t req[67] = {BT_ATT_OPCODE_ATT_WRITE_REQ};
	uint8_t rsp[247] = {};
	uint32_t len;

	req[0] = Command ? BT_ATT_OPCODE_ATT_CMD : BT_ATT_OPCODE_ATT_WRITE_REQ;
	PutLe16(req + 1, AttrHdl);
	std::memcpy(req + 3, pData, Len);
	len = BtAttProcessReq(ConnHdl, (BtAttReqRsp_t *)req, Len + 3,
		(BtAttReqRsp_t *)rsp);
	BT_CHECK(s_Test, len == (Command ? 0U : 1U));
	BT_CHECK(s_Test, Command || rsp[0] == BT_ATT_OPCODE_ATT_WRITE_RSP);
}

void Prepare(uint16_t ConnHdl, BtChar_t *pChar, uint16_t Offset,
		const uint8_t *pData, int Len)
{
	uint8_t req[69] = {BT_ATT_OPCODE_ATT_PREPARE_WRITE_REQ};
	uint8_t rsp[247] = {};
	uint32_t len;

	PutLe16(req + 1, pChar->ValHdl);
	PutLe16(req + 3, Offset);
	std::memcpy(req + 5, pData, Len);
	len = BtAttProcessReq(ConnHdl, (BtAttReqRsp_t *)req, Len + 5,
		(BtAttReqRsp_t *)rsp);
	BT_CHECK(s_Test, len == (uint32_t)Len + 5);
	BT_CHECK(s_Test, rsp[0] == BT_ATT_OPCODE_ATT_PREPARE_WRITE_RSP);
}

void Execute(uint16_t ConnHdl, bool Commit = true)
{
	uint8_t req[2] = {BT_ATT_OPCODE_ATT_EXECUTE_WRITE_REQ, (uint8_t)Commit};
	uint8_t rsp[247] = {};

	BT_CHECK(s_Test, BtAttProcessReq(ConnHdl, (BtAttReqRsp_t *)req,
		sizeof(req), (BtAttReqRsp_t *)rsp) == 1);
	BT_CHECK(s_Test, rsp[0] == BT_ATT_OPCODE_ATT_EXECUTE_WRITE_RSP);
}

void CheckWrite(int Index, uint16_t ConnHdl, BtChar_t *pChar, int Offset,
		const uint8_t *pData, int Len)
{
	BT_CHECK(s_Test, Index < s_WriteCount);
	BT_CHECK(s_Test, s_Writes[Index].ConnHdl == ConnHdl);
	BT_CHECK(s_Test, s_Writes[Index].pChar == pChar);
	BT_CHECK(s_Test, s_Writes[Index].Offset == Offset);
	BT_CHECK(s_Test, s_Writes[Index].Len == Len);
	BT_CHECK(s_Test, std::memcmp(s_Writes[Index].Data, pData, Len) == 0);
}

void CheckTx(int Index, uint16_t ConnHdl, int CharIdx)
{
	BT_CHECK(s_Test, Index < s_TxCount);
	BT_CHECK(s_Test, s_Tx[Index].ConnHdl == ConnHdl);
	BT_CHECK(s_Test, s_Tx[Index].pChar == &s_Chars[CharIdx]);
	BT_CHECK(s_Test, s_Tx[Index].CharIdx == CharIdx);
}

void Subscribe(uint16_t ConnHdl, int CharIdx, uint8_t Value)
{
	uint8_t cccd[2] = {Value, 0};

	Write(ConnHdl, s_Chars[CharIdx].CccdHdl, cccd, sizeof(cccd));
}

void TestWrites()
{
	uint8_t a[] = {1, 2, 3};
	uint8_t b[] = {4, 5, 6, 7};
	BtChar_t *pChar;
	uint16_t expectedA;
	uint16_t expectedB;
	int i;
	int mode;

	// Exercise both standard and custom UUID value dispatch, with new-only,
	// both callbacks, legacy-only, and no callbacks.
	for (i = 0; i < 2; i++)
	{
		for (mode = 0; mode < 4; mode++)
		{
			Setup();
			pChar = &s_Chars[i];
			pChar->WrConnCB = mode < 2 ? WriteConn : nullptr;
			pChar->WrCB = mode == 1 || mode == 2 ? WriteLegacy : nullptr;
			Write(kLinkA, pChar->ValHdl, a, sizeof(a));
			Write(kLinkB, pChar->ValHdl, b, sizeof(b), true);
			BT_CHECK(s_Test, s_WriteCount == (mode == 3 ? 0 : 2));
			BT_CHECK(s_Test, s_LegacyWrites == (mode == 2 ? 2 : 0));
			if (mode != 3)
			{
				expectedA = mode == 2 ? BT_CONN_HDL_INVALID : kLinkA;
				expectedB = mode == 2 ? BT_CONN_HDL_INVALID : kLinkB;
				CheckWrite(0, expectedA, pChar, 0, a, sizeof(a));
				CheckWrite(1, expectedB, pChar, 0, b, sizeof(b));
			}
			BT_CHECK(s_Test, std::memcmp(pChar->pValue, b, sizeof(b)) == 0);
		}
	}
}

void TestQueuedWrites()
{
	uint8_t a[] = {1, 2, 3, 4};
	uint8_t b[] = {5, 6, 7, 8};
	BtChar_t *pChar;
	int i;

	for (i = 0; i < 2; i++)
	{
		Setup();
		pChar = &s_Chars[i];
		pChar->WrCB = nullptr;
		Prepare(kLinkA, pChar, 2, a, 2);
		Prepare(kLinkB, pChar, 0, b, 2);
		Prepare(kLinkA, pChar, 4, a + 2, 2);
		Prepare(kLinkB, pChar, 2, b + 2, 2);
		BT_CHECK(s_Test, s_WriteCount == 0);
		Execute(kLinkB);
		BT_CHECK(s_Test, s_WriteCount == 1);
		CheckWrite(0, kLinkB, pChar, 0, b, sizeof(b));
		BT_CHECK(s_Test, BtPeerFindByHdl(kLinkA)->Conn.LongWrLen > 0);
		Execute(kLinkA);
		BT_CHECK(s_Test, s_WriteCount == 2 && s_LegacyWrites == 0);
		CheckWrite(1, kLinkA, pChar, 2, a, sizeof(a));

		Prepare(kLinkA, pChar, 0, a, 2);
		Prepare(kLinkB, pChar, 0, b, 2);
		Execute(kLinkB, false);
		BT_CHECK(s_Test, s_WriteCount == 2);
		pChar->WrConnCB = nullptr;
		pChar->WrCB = WriteLegacy;
		Execute(kLinkA);
		BT_CHECK(s_Test, s_WriteCount == 3 && s_LegacyWrites == 1);
		CheckWrite(2, BT_CONN_HDL_INVALID, pChar, 0, a, 2);
	}
}

void TestNotifications()
{
	Setup();
	Subscribe(kLinkA, 0, BT_DESC_CLIENT_CHAR_CONFIG_NOTIFICATION);
	Subscribe(kLinkA, 1, BT_DESC_CLIENT_CHAR_CONFIG_NOTIFICATION);
	Subscribe(kLinkB, 1, BT_DESC_CLIENT_CHAR_CONFIG_NOTIFICATION);
	s_Chars[1].TxCompleteCB = nullptr;
	BT_CHECK(s_Test, BtGattCharNotify(kLinkA, &s_Chars[1], s_Values[1], 60));
	BT_CHECK(s_Test, BtGattCharNotify(kLinkB, &s_Chars[1], s_Values[1], 60));
	BT_CHECK(s_Test, BtGattCharNotify(kLinkA, &s_Chars[0], s_Values[0], 60));
	BtGattSendCompleted(kLinkA, 3);
	BT_CHECK(s_Test, s_TxCount == 0);
	BtGattSendCompleted(kLinkB, 4);
	BT_CHECK(s_Test, s_TxCount == 1);
	CheckTx(0, kLinkB, 1);
	BtGattSendCompleted(kLinkA, 1);
	CheckTx(1, kLinkA, 1);
	BtGattSendCompleted(kLinkA, 4);
	CheckTx(2, kLinkA, 0);
	BT_CHECK(s_Test, s_TxCount == 3 && s_LegacyTx == 0);

	s_Chars[0].TxCompleteConnCB = nullptr;
	BT_CHECK(s_Test, BtGattCharNotify(kLinkA, &s_Chars[0], s_Values[0], 4));
	BtGattSendCompleted(kLinkA, 1);
	CheckTx(3, BT_CONN_HDL_INVALID, 0);
	BT_CHECK(s_Test, s_LegacyTx == 1);

	s_Chars[0].TxCompleteCB = nullptr;
	BT_CHECK(s_Test, BtGattCharNotify(kLinkA, &s_Chars[0], s_Values[0], 4));
	BT_CHECK(s_Test, BtGattCharNotify(kLinkA, &s_Chars[1], s_Values[1], 4));
	BtGattSendCompleted(kLinkA, 1);
	BT_CHECK(s_Test, s_TxCount == 4);
	BtGattSendCompleted(kLinkA, 1);
	CheckTx(4, kLinkA, 1);
	BT_CHECK(s_Test, s_TxCount == 5);
}

void Confirm(uint16_t ConnHdl)
{
	uint8_t req = BT_ATT_OPCODE_ATT_HANDLE_VALUE_CFM;
	uint8_t rsp[247] = {};

	BT_CHECK(s_Test, BtAttProcessReq(ConnHdl, (BtAttReqRsp_t *)&req, 1,
		(BtAttReqRsp_t *)rsp) == 0);
}

void TestIndications()
{
	Setup();
	Subscribe(kLinkA, 1, BT_DESC_CLIENT_CHAR_CONFIG_INDICATION);
	Subscribe(kLinkB, 1, BT_DESC_CLIENT_CHAR_CONFIG_INDICATION);
	BT_CHECK(s_Test, BtGattCharIndicate(kLinkA, &s_Chars[1], s_Values[1], 4));
	BT_CHECK(s_Test, BtGattCharIndicate(kLinkB, &s_Chars[1], s_Values[1], 4));
	BtGattSendCompleted(kLinkA, 1);
	BtGattSendCompleted(kLinkB, 1);
	BT_CHECK(s_Test, s_TxCount == 0);
	Confirm(kLinkB);
	CheckTx(0, kLinkB, 1);
	BT_CHECK(s_Test, BtPeerFindByHdl(kLinkA)->Conn.bIndCfmPending);
	Confirm(kLinkA);
	CheckTx(1, kLinkA, 1);
	Confirm(kLinkA);
	BT_CHECK(s_Test, s_TxCount == 2 && s_LegacyTx == 0);
	s_Chars[1].TxCompleteConnCB = nullptr;
	BT_CHECK(s_Test, BtGattCharIndicate(kLinkA, &s_Chars[1], s_Values[1], 4));
	Confirm(kLinkA);
	CheckTx(2, BT_CONN_HDL_INVALID, 1);
	BT_CHECK(s_Test, s_LegacyTx == 1);
}

void TestDisconnect()
{
	Setup();
	Subscribe(kLinkA, 1, BT_DESC_CLIENT_CHAR_CONFIG_NOTIFICATION);
	Subscribe(kLinkB, 1, BT_DESC_CLIENT_CHAR_CONFIG_NOTIFICATION);
	BT_CHECK(s_Test, BtGattCharNotify(kLinkA, &s_Chars[1], s_Values[1], 4));
	BT_CHECK(s_Test, BtGattCharNotify(kLinkB, &s_Chars[1], s_Values[1], 4));
	s_SubscriptionCount = 0;
	BtPeerFreeByHdl(kLinkA);
	BT_CHECK(s_Test, s_SubscriptionCount == 1);
	BT_CHECK(s_Test, !s_Subscriptions[0].Enable);
	BT_CHECK(s_Test, s_Subscriptions[0].ConnHdl == kLinkA);
	BT_CHECK(s_Test, BtGattCccdGet(kLinkA, s_Chars[1].CccdHdl) == 0);
	BT_CHECK(s_Test, BtGattCharNotifyEnabled(kLinkB, &s_Chars[1]));
	BT_CHECK(s_Test, s_Chars[1].bNotify);
	BtGattSendCompleted(kLinkA, 1);
	BT_CHECK(s_Test, s_TxCount == 0);
	BtGattSendCompleted(kLinkB, 1);
	CheckTx(0, kLinkB, 1);
	BT_CHECK(s_Test, s_TxCount == 1);
}

} // namespace

uint32_t BtHciSendAcl(BtHciDevice_t * const, BtHciACLDataPacket_t * const pAcl)
{
	return pAcl->Hdr.Len + sizeof(BtHciACLDataPacketHdr_t);
}

bool BtAppConnInit(void) { return true; }
void BtGattSrvcEvtHandler(BtGattSrvc_t * const, uint32_t, void * const) {}
uint8_t BtSmpBondCccdGet(uint16_t, uint16_t *, uint16_t *, uint8_t) { return 0; }
void BtSmpBondCccdSave(uint16_t, uint16_t, uint16_t) {}
bool BtSmpSignVerify(uint16_t, const uint8_t *, size_t, const uint8_t *) { return false; }
bool BtGapConnSecGet(uint16_t, BtConnSec_t *) { return false; }

int main()
{
	s_Test.Run("two-link writes, UUID forms and callback preference", TestWrites);
	s_Test.Run("queued write execute and cancel remain per link", TestQueuedWrites);
	s_Test.Run("two-link notification order and fragmentation", TestNotifications);
	s_Test.Run("two-link indication confirmation and legacy fallback", TestIndications);
	s_Test.Run("disconnect preserves the remaining subscription and TX", TestDisconnect);
	return s_Test.Finish();
}
