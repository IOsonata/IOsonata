// Client-side ATT transaction coverage.
//
// ATT permits one outstanding request per bearer. A normal response must match
// the expected response opcode and its complete structure; an Error Response
// must name the outstanding request opcode and contain all five bytes. The
// bearer remains unusable after the 30-second transaction timeout. Read By Type
// and Read By Group Type carry only 16- or 128-bit Attribute Types, so IOsonata
// 32-bit UUIDs are expanded to the Bluetooth base.

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "bluetooth/bt_app.h"
#include "bluetooth/bt_att.h"
#include "bluetooth/bt_dev.h"
#include "bluetooth/bt_gatt.h"
#include "bluetooth/bt_hci.h"
#include "bluetooth/bt_l2cap.h"
#include "bluetooth/bt_peer.h"
#include "bluetooth/bt_uuid.h"

void BtAttTransactionTimeoutCheck(void);

namespace {

constexpr uint16_t kConnHdl = 0x0042;

BtDevice_t s_Peer;
BtHciDevice_t s_Hci;
uint8_t s_LastAcl[BT_HCI_BUFFER_MAX_SIZE];
uint32_t s_Now;
int s_SendCount;
int s_ReserveCount;
int s_ReleaseCount;
int s_DisconnectCount;
int s_WriteCompleteCount;
int s_MtuCompleteCount;
uint16_t s_WriteCompleteHdl;
bool s_WriteCompleteSuccess;
bool s_ReserveOk;
bool s_SendOk;
int s_Checks;
int s_Failures;

#define CHECK(expr) do { \
	++s_Checks; \
	if (!(expr)) { \
		std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
		++s_Failures; \
	} \
} while (0)

uint32_t DummySend(void *, uint32_t Len)
{
	return Len;
}

uint8_t DummyCommand(BtHciDevice_t * const, uint16_t OpCode,
		const void *pParam, uint8_t ParamLen, void *, uint8_t)
{
	if (OpCode == BT_HCI_CMD_LINKCTRL_DISCONNECT &&
		pParam != nullptr && ParamLen == 3)
	{
		const uint8_t *p = static_cast<const uint8_t *>(pParam);
		uint16_t hdl = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
		if (hdl == kConnHdl && p[2] == BT_HCI_ERR_CONN_TERMINATED_USER)
		{
			s_DisconnectCount++;
		}
	}
	return BT_HCI_SUCCESS;
}

void Setup()
{
	std::memset(&s_Peer, 0, sizeof(s_Peer));
	std::memset(&s_Hci, 0, sizeof(s_Hci));
	std::memset(s_LastAcl, 0, sizeof(s_LastAcl));

	s_Peer.Conn.Hdl = kConnHdl;
	s_Peer.Conn.MaxMtu = 247;
	s_Peer.pHciDev = &s_Hci;
	s_Hci.SendData = DummySend;
	s_Hci.Command = DummyCommand;
	s_Hci.AclMaxLen = 251;

	s_Now = 100;
	s_SendCount = 0;
	s_ReserveCount = 0;
	s_ReleaseCount = 0;
	s_DisconnectCount = 0;
	s_WriteCompleteCount = 0;
	s_MtuCompleteCount = 0;
	s_WriteCompleteHdl = BT_CONN_HDL_INVALID;
	s_WriteCompleteSuccess = false;
	s_ReserveOk = true;
	s_SendOk = true;
}

BtL2CapPdu_t *LastPdu()
{
	return (BtL2CapPdu_t *)((BtHciACLDataPacket_t *)s_LastAcl)->Data;
}

void TestMatchingResponseOwnsBearer()
{
	Setup();
	uint8_t value = 0x5A;

	CHECK(BtAttWriteRequest(&s_Hci, kConnHdl, 0x0020, &value, 1));
	CHECK(s_Peer.bAttReqPending);
	CHECK(s_Peer.AttReqOpcode == BT_ATT_OPCODE_ATT_WRITE_REQ);
	CHECK(s_Peer.AttRspOpcode == BT_ATT_OPCODE_ATT_WRITE_RSP);
	CHECK(s_SendCount == 1);

	CHECK(BtAttReadRequest(&s_Hci, kConnHdl, 0x0021) == false);
	CHECK(s_SendCount == 1);

	BtAttReqRsp_t rsp = {};
	rsp.OpCode = BT_ATT_OPCODE_ATT_READ_RSP;
	BtAttProcessRsp(kConnHdl, &rsp, 1);
	CHECK(s_Peer.bAttReqPending);

	std::memset(&rsp, 0, sizeof(rsp));
	rsp.OpCode = BT_ATT_OPCODE_ATT_ERROR_RSP;
	rsp.ErrorRsp.ReqOpCode = BT_ATT_OPCODE_ATT_READ_REQ;
	rsp.ErrorRsp.Error = BT_ATT_ERROR_INVALID_HANDLE;
	BtAttProcessRsp(kConnHdl, &rsp, 5);
	CHECK(s_Peer.bAttReqPending);

	CHECK(s_WriteCompleteCount == 0);
	std::memset(&rsp, 0, sizeof(rsp));
	rsp.OpCode = BT_ATT_OPCODE_ATT_WRITE_RSP;
	BtAttProcessRsp(kConnHdl, &rsp, 1);
	CHECK(s_Peer.bAttReqPending == false);
	CHECK(s_Peer.AttReqOpcode == 0);
	CHECK(s_Peer.AttRspOpcode == 0);
	CHECK(s_WriteCompleteCount == 1);
	CHECK(s_WriteCompleteHdl == kConnHdl);
	CHECK(s_WriteCompleteSuccess);
	CHECK(BtAttReadRequest(&s_Hci, kConnHdl, 0x0021));
	CHECK(s_SendCount == 2);
}

void TestMatchingErrorResponseReleasesBearer()
{
	Setup();
	uint8_t value = 0xA5;
	CHECK(BtAttWriteRequest(&s_Hci, kConnHdl, 0x0020, &value, 1));

	BtAttReqRsp_t rsp = {};
	rsp.OpCode = BT_ATT_OPCODE_ATT_ERROR_RSP;
	rsp.ErrorRsp.ReqOpCode = BT_ATT_OPCODE_ATT_WRITE_REQ;
	rsp.ErrorRsp.Hdl = 0x0020;
	rsp.ErrorRsp.Error = BT_ATT_ERROR_WRITE_NOT_PERMITTED;
	BtAttProcessRsp(kConnHdl, &rsp, 5);

	CHECK(s_Peer.bAttReqPending == false);
	CHECK(s_WriteCompleteCount == 1);
	CHECK(s_WriteCompleteHdl == kConnHdl);
	CHECK(!s_WriteCompleteSuccess);
	CHECK(BtAttReadRequest(&s_Hci, kConnHdl, 0x0021));
}

void TestMalformedMatchedResponseKeepsBearer()
{
	Setup();
	CHECK(BtAttExchangeMtuRequest(&s_Hci, kConnHdl, 247));

	BtAttReqRsp_t rsp = {};
	rsp.OpCode = BT_ATT_OPCODE_ATT_EXCHANGE_MTU_RSP;
	BtAttProcessRsp(kConnHdl, &rsp, 1);
	CHECK(s_Peer.bAttReqPending);
	CHECK(s_Peer.Conn.MaxMtu == 247);

	rsp.ExchgMtuReqRsp.RxMtu = BT_ATT_MTU_MIN - 1;
	BtAttProcessRsp(kConnHdl, &rsp, 3);
	CHECK(s_Peer.bAttReqPending);
	CHECK(s_Peer.Conn.MaxMtu == 247);

	rsp.ExchgMtuReqRsp.RxMtu = BT_ATT_MTU_MIN;
	BtAttProcessRsp(kConnHdl, &rsp, 3);
	CHECK(s_Peer.bAttReqPending == false);
	CHECK(s_Peer.Conn.MaxMtu == BT_ATT_MTU_MIN);

	Setup();
	uint8_t value = 0x31;
	CHECK(BtAttWriteRequest(&s_Hci, kConnHdl, 0x0020, &value, 1));
	std::memset(&rsp, 0, sizeof(rsp));
	rsp.OpCode = BT_ATT_OPCODE_ATT_ERROR_RSP;
	BtAttProcessRsp(kConnHdl, &rsp, 1);
	CHECK(s_Peer.bAttReqPending);

	rsp.ErrorRsp.ReqOpCode = BT_ATT_OPCODE_ATT_WRITE_REQ;
	rsp.ErrorRsp.Hdl = 0x0020;
	rsp.ErrorRsp.Error = BT_ATT_ERROR_WRITE_NOT_PERMITTED;
	BtAttProcessRsp(kConnHdl, &rsp, 5);
	CHECK(s_Peer.bAttReqPending == false);

	Setup();
	BtUuid_t charDecl = {};
	charDecl.BaseIdx = 0;
	charDecl.Type = BT_UUID_TYPE_16;
	charDecl.Uuid16 = BT_UUID_DECLARATIONS_CHARACTERISTIC;
	s_Peer.Discovery.UuidType = charDecl;
	CHECK(BtAttReadByTypeRequest(&s_Hci, kConnHdl, 1, 0xFFFF,
		&charDecl));

	std::memset(&rsp, 0, sizeof(rsp));
	rsp.OpCode = BT_ATT_OPCODE_ATT_READ_BY_TYPE_RSP;
	rsp.ReadByTypeRsp.Len = 8;
	BtAttProcessRsp(kConnHdl, &rsp, 10);
	CHECK(s_Peer.bAttReqPending);
	CHECK(s_Peer.NbSrvc == 0);

	std::memset(&rsp, 0, sizeof(rsp));
	rsp.OpCode = BT_ATT_OPCODE_ATT_ERROR_RSP;
	rsp.ErrorRsp.ReqOpCode = BT_ATT_OPCODE_ATT_READ_BY_TYPE_REQ;
	rsp.ErrorRsp.Hdl = 1;
	rsp.ErrorRsp.Error = BT_ATT_ERROR_ATT_NOT_FOUND;
	BtAttProcessRsp(kConnHdl, &rsp, 5);
	CHECK(s_Peer.bAttReqPending == false);
}

void TestTransactionTimeoutLocksBearer()
{
	Setup();
	uint8_t value = 0x11;
	CHECK(BtAttWriteRequest(&s_Hci, kConnHdl, 0x0020, &value, 1));

	s_Now += 29999;
	BtAttTransactionTimeoutCheck();
	CHECK(s_Peer.bAttReqPending);
	CHECK(s_DisconnectCount == 0);

	s_Now += 1;
	BtAttTransactionTimeoutCheck();
	CHECK(s_Peer.bAttReqPending == false);
	CHECK(s_Peer.bAttTimedOut);
	CHECK(s_DisconnectCount == 1);

	BtAttTransactionTimeoutCheck();
	CHECK(s_DisconnectCount == 1);
	CHECK(BtAttReadRequest(&s_Hci, kConnHdl, 0x0021) == false);
	CHECK(s_SendCount == 1);
}

void TestReservationAndSendRollback()
{
	Setup();
	s_ReserveOk = false;
	CHECK(BtAttReadRequest(&s_Hci, kConnHdl, 0x0021) == false);
	CHECK(s_SendCount == 0);
	CHECK(s_Peer.bAttReqPending == false);

	Setup();
	s_SendOk = false;
	CHECK(BtAttReadRequest(&s_Hci, kConnHdl, 0x0021) == false);
	CHECK(s_ReserveCount == 1);
	CHECK(s_ReleaseCount == 1);
	CHECK(s_Peer.bAttReqPending == false);
}

void CheckUuid32Pdu(bool Group)
{
	Setup();
	BtUuid_t uuid = {};
	uuid.BaseIdx = 0;
	uuid.Type = BT_UUID_TYPE_32;
	uuid.Uuid32 = 0x11223344;

	bool ok = Group ?
		BtAttReadByGroupTypeRequest(&s_Hci, kConnHdl, 1, 0xFFFF, &uuid) :
		BtAttReadByTypeRequest(&s_Hci, kConnHdl, 1, 0xFFFF, &uuid);
	CHECK(ok);

	BtL2CapPdu_t *pdu = LastPdu();
	CHECK(pdu->Hdr.Len == 21);
	CHECK(pdu->Att.OpCode ==
		(Group ? BT_ATT_OPCODE_ATT_READ_BY_GROUP_TYPE_REQ :
		 BT_ATT_OPCODE_ATT_READ_BY_TYPE_REQ));

	uint8_t expected[16];
	CHECK(BtUuidTo128(&uuid, expected));
	const uint8_t *actual = Group ?
		pdu->Att.ReadByGroupTypeReq.Uuid.Uuid128 :
		pdu->Att.ReadByTypeReq.Uuid.Uuid128;
	CHECK(std::memcmp(actual, expected, sizeof(expected)) == 0);
}

void TestUuid32ExpandsTo128()
{
	CheckUuid32Pdu(false);
	CheckUuid32Pdu(true);
}

} // namespace


extern "C" BtDevice_t *BtPeerFindByHdl(uint16_t Hdl)
{
	return Hdl == kConnHdl ? &s_Peer : nullptr;
}

extern "C" uint16_t BtPeerCount(void)
{
	return 1;
}

extern "C" BtDevice_t *BtPeerSlot(uint16_t Idx)
{
	return Idx == 0 ? &s_Peer : nullptr;
}

extern "C" bool BtGattTxPendReserve(uint16_t, BtGattChar_t *, uint16_t)
{
	++s_ReserveCount;
	return s_ReserveOk;
}

extern "C" void BtGattTxPendRelease(uint16_t)
{
	++s_ReleaseCount;
}

extern "C" uint32_t BtGattMsTick(void)
{
	return s_Now;
}

extern "C" uint32_t BtHciSendAcl(BtHciDevice_t *, BtHciACLDataPacket_t *pAcl)
{
	if (!s_SendOk)
	{
		return 0;
	}

	uint32_t len = (uint32_t)sizeof(pAcl->Hdr) + pAcl->Hdr.Len;
	std::memcpy(s_LastAcl, pAcl, len);
	++s_SendCount;
	return len;
}

extern "C" uint16_t BtAttGetMtu(void)
{
	return 247;
}

extern "C" void BtAppEvtWriteCompleted(uint16_t ConnHdl, bool Success)
{
	++s_WriteCompleteCount;
	s_WriteCompleteHdl = ConnHdl;
	s_WriteCompleteSuccess = Success;
	CHECK(!s_Peer.bAttReqPending);
}

void BtAppHciMtuExchanged(uint16_t ConnHdl)
{
	CHECK(ConnHdl == kConnHdl);
	CHECK(!s_Peer.bAttReqPending);
	++s_MtuCompleteCount;
}

static unsigned s_Discovered;

extern "C" void BtDeviceDiscovered(BtDevice_t *pPeer)
{
	CHECK(pPeer == &s_Peer);
	CHECK(!pPeer->bAttReqPending);
	s_Discovered++;
}

static void Reply(const uint8_t *pData, size_t Len)
{
	alignas(4) uint8_t rsp[BT_HCI_BUFFER_MAX_SIZE] = {};

	CHECK(s_Peer.bAttReqPending);
	if (Len > sizeof(rsp))
	{
		CHECK(false);
		return;
	}
	std::memcpy(rsp, pData, Len);
	BtAttProcessRsp(kConnHdl, (BtAttReqRsp_t *)rsp, Len);
}

static void CheckRead(uint16_t Type, uint16_t Start, uint16_t End)
{
	BtL2CapPdu_t *pdu = LastPdu();

	CHECK(s_Peer.bAttReqPending);
	CHECK(pdu->Att.OpCode == BT_ATT_OPCODE_ATT_READ_BY_TYPE_REQ);
	CHECK(pdu->Att.ReadByTypeReq.Uuid.Uuid16 == Type);
	CHECK(pdu->Att.ReadByTypeReq.StartHdl == Start);
	CHECK(pdu->Att.ReadByTypeReq.EndHdl == End);
}

static void TestDiscovery()
{
	BtGattDBSrvc_t services[3] = {};
	BtUuid_t uuid = {};
	const uint8_t groups[] = { 0x11, 6,
		1, 0, 3, 0, 0, 0x18,
		4, 0, 7, 0, 1, 0x18,
		0, 1, 0xff, 0xff, 0x0f, 0x18 };
	const uint8_t readOnly[] = { 9, 7, 2, 0, 2, 3, 0, 0, 0x2a };
	const uint8_t indicate[] = { 9, 7, 5, 0, 0x20, 6, 0, 5, 0x2a };
	const uint8_t first[] = { 9, 7, 1, 1, 0x10, 2, 1, 0x19, 0x2a };
	const uint8_t second[] = { 9, 21, 4, 1, 0x10, 5, 1,
		0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 2, 1, 14, 15 };
	const uint8_t last[] = { 9, 7, 8, 1, 0x10, 9, 1, 0x1a, 0x2a };
	const uint8_t done[] = { 1, 8, 10, 1, 0x0a };
	const uint8_t cccd[] = { 9, 4, 7, 0, 0, 0 };
	const uint8_t later[] = { 9, 4, 7, 1, 0, 0 };
	const uint8_t final[] = { 9, 4, 10, 1, 0, 0 };

	Setup();
	s_Discovered = 0;
	s_Peer.pServices = services;
	uuid.Type = BT_UUID_TYPE_16;
	uuid.Uuid16 = BT_UUID_DECLARATIONS_PRIMARY_SERVICE;
	CHECK(BtAttStartReadByGroupTypeRequest(&s_Hci, kConnHdl, 1, 0xffff, &uuid));
	Reply(groups, sizeof(groups));
	CheckRead(0x2803, 2, 3);
	Reply(readOnly, sizeof(readOnly));
	CheckRead(0x2803, 5, 7);
	Reply(indicate, sizeof(indicate));
	CheckRead(0x2803, 0x101, 0xffff);
	Reply(first, sizeof(first));
	CheckRead(0x2803, 0x103, 0xffff);
	Reply(second, sizeof(second));
	CheckRead(0x2803, 0x106, 0xffff);
	Reply(last, sizeof(last));
	CheckRead(0x2803, 0x10a, 0xffff);
	Reply(done, sizeof(done));
	CheckRead(0x2902, 7, 7);
	Reply(cccd, sizeof(cccd));
	CheckRead(0x2902, 0x103, 0xffff);
	// No CCCD for the first notify characteristic. The next one owns 0x107.
	Reply(later, sizeof(later));
	CheckRead(0x2902, 0x10a, 0xffff);
	CHECK(s_Discovered == 0);
	Reply(final, sizeof(final));
	CHECK(s_Discovered == 1 && s_SendCount == 10);
	CHECK(services[1].characteristics[0].cccd_handle == 7);
	CHECK(services[2].characteristics[0].cccd_handle == BT_ATT_HANDLE_INVALID);
	CHECK(services[2].characteristics[1].cccd_handle == 0x107);
	CHECK(services[2].characteristics[2].cccd_handle == 0x10a);
}



static void TestReadOnlyDiscovery()
{
	BtGattDBSrvc_t service = {};
	BtUuid_t uuid = {};
	const uint8_t group[] = { 0x11, 6, 1, 0, 3, 0, 0, 0x18 };
	const uint8_t done[] = { 1, 0x10, 4, 0, 0x0a };
	const uint8_t readOnly[] = { 9, 7, 2, 0, 2, 3, 0, 0, 0x2a };

	Setup();
	s_Discovered = 0;
	s_Peer.pServices = &service;
	uuid.Type = BT_UUID_TYPE_16;
	uuid.Uuid16 = BT_UUID_DECLARATIONS_PRIMARY_SERVICE;
	CHECK(BtAttStartReadByGroupTypeRequest(&s_Hci, kConnHdl, 1, 0xffff, &uuid));
	Reply(group, sizeof(group));
	Reply(done, sizeof(done));
	CheckRead(0x2803, 2, 3);
	Reply(readOnly, sizeof(readOnly));
	CHECK(s_Discovered == 1 && s_SendCount == 3);
	CHECK(service.char_count == 1);
	CHECK(service.characteristics[0].cccd_handle == BT_ATT_HANDLE_INVALID);
}

static void TestMtuContinuation()
{
	BtAttReqRsp_t rsp = {};

	Setup();
	s_Peer.Conn.MaxMtu = 23;
	CHECK(BtAttExchangeMtuRequest(&s_Hci, kConnHdl, 247));
	rsp.OpCode = BT_ATT_OPCODE_ATT_EXCHANGE_MTU_RSP;
	rsp.ExchgMtuReqRsp.RxMtu = 247;
	BtAttProcessRsp(kConnHdl, &rsp, 1);
	CHECK(s_MtuCompleteCount == 0);
	BtAttProcessRsp(kConnHdl, &rsp, 3);
	CHECK(s_MtuCompleteCount == 1 && s_Peer.Conn.MaxMtu == 247);
	BtAttProcessRsp(kConnHdl, &rsp, 3);
	CHECK(s_MtuCompleteCount == 1);

	Setup();
	s_Peer.Conn.MaxMtu = 23;
	CHECK(BtAttExchangeMtuRequest(&s_Hci, kConnHdl, 247));
	rsp = {};
	rsp.OpCode = BT_ATT_OPCODE_ATT_ERROR_RSP;
	rsp.ErrorRsp.ReqOpCode = BT_ATT_OPCODE_ATT_EXCHANGE_MTU_REQ;
	rsp.ErrorRsp.Error = BT_ATT_ERROR_REQUEST_NOT_SUPP;
	BtAttProcessRsp(kConnHdl, &rsp, 5);
	CHECK(s_MtuCompleteCount == 1 && s_Peer.Conn.MaxMtu == 23);
}

int main()
{
	TestDiscovery();
	TestReadOnlyDiscovery();
	TestMtuContinuation();
	TestMatchingResponseOwnsBearer();
	TestMatchingErrorResponseReleasesBearer();
	TestMalformedMatchedResponseKeepsBearer();
	TestTransactionTimeoutLocksBearer();
	TestReservationAndSendRollback();
	TestUuid32ExpandsTo128();

	if (s_Failures != 0)
	{
		std::printf("ATT client transaction tests: %d failure(s), %d checks\n",
			s_Failures, s_Checks);
		return 1;
	}

	std::printf("ATT client transaction tests: PASS (%d checks)\n", s_Checks);
	return 0;
}
