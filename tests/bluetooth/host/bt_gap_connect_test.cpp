// Exercise real GAP initiation and HCI event dispatch with a controlled clock
// and controller command responses. Application callbacks never cancel links.
#include <cstdint>
#include <cstring>

#include "bt_test_harness.h"
#include "bluetooth/bt_app.h"
#include "bluetooth/bt_gap.h"
#include "bluetooth/bt_gatt.h"
#include "bluetooth/bt_hci.h"
#include "bluetooth/bt_hcievt.h"
#include "bluetooth/bt_smp.h"
#include "syslog.h"

// Internal hook called by the real host's BtAppCheckStatus.
void BtGapHciConnectCheckStatus(void);

static bttest::Context s_Test("GAP connection cancellation");
static BtHciDevice_t s_Dev;
static BtGapPeerAddr_t s_Peer = {};
static BtGapConnParams_t s_Params = {30.0f, 50.0f, 0, 4000};
static uint32_t s_Ms;
static unsigned s_Creates;
static unsigned s_Cancels;
static unsigned s_Disconnects;
static unsigned s_Connected;
static unsigned s_Failed;
static uint16_t s_LastHandle;
static uint8_t s_CreateStatus;
static uint8_t s_CancelStatus;
static bool s_CompleteInCommand;
static bool s_SuccessInCommand;
static bool s_CheckInCommand;
static bool s_RestartOnFailure;
static bool s_RestartResult;
static uint8_t s_Event = BT_HCI_EVT_LE_ENHANCED_CONN_COMPLETE_V1;

static void FeedConnection(BtHciDevice_t *pDev, uint8_t Status, uint8_t Role,
	uint16_t Handle = 7, bool Truncated = false)
{
	alignas(4) uint8_t raw[sizeof(BtHciEvtPacket_t) + 40] = {};
	BtHciEvtPacket_t *event = (BtHciEvtPacket_t *)raw;
	BtHciLeEvtPacket_t *le = (BtHciLeEvtPacket_t *)event->Data;
	BtHciLeEvtConnComplete_t *legacy;
	BtHciLeEvtEnhConnComplete_t *enhanced;

	event->Hdr.Evt = BT_HCI_EVT_LE;
	le->Evt = s_Event;
	if (s_Event == BT_HCI_EVT_LE_CONN_COMPLETE)
	{
		event->Hdr.Len = 1 + sizeof(BtHciLeEvtConnComplete_t);
		legacy = (BtHciLeEvtConnComplete_t *)le->Data;
		legacy->Status = Status;
		legacy->Role = Role;
		legacy->ConnHdl = Handle;
	}
	else
	{
		event->Hdr.Len = 1 + sizeof(BtHciLeEvtEnhConnComplete_t);
		enhanced = (BtHciLeEvtEnhConnComplete_t *)le->Data;
		enhanced->Status = Status;
		enhanced->Role = Role;
		enhanced->ConnHdl = Handle;
		if (s_Event == BT_HCI_EVT_LE_ENHANCED_CONN_COMPLETE_V2)
		{
			// V2 adds Advertising_Handle and Sync_Handle after the V1 fields.
			event->Hdr.Len += 3;
		}
	}
	if (Truncated)
	{
		event->Hdr.Len = 2;
	}
	BtHciProcessEvent(pDev, event);
}

static void Connected(uint16_t Hdl, uint8_t, uint8_t, uint8_t[6])
{
	s_Connected++;
	s_LastHandle = Hdl;
}

static void Failed(void)
{
	s_Failed++;
	if (s_RestartOnFailure)
	{
		s_RestartOnFailure = false;
		s_RestartResult = BtGapConnect(&s_Peer, &s_Params);
	}
}

static uint8_t Command(BtHciDevice_t *pDev, uint16_t Opcode, const void *pParam,
	uint8_t ParamLen, void *, uint8_t)
{
	alignas(4) uint8_t raw[sizeof(BtHciEvtPacket_t) + 4] = {};
	BtHciEvtPacket_t *event = (BtHciEvtPacket_t *)raw;
	uint8_t status = 0;
	unsigned cancels;

	if (Opcode == BT_HCI_CMD_CTLR_EXT_CREATE_CONN)
	{
		s_Creates++;
		status = s_CreateStatus;
		BT_CHECK(s_Test, ParamLen == 26 && pParam != nullptr);
		// The 4-second link supervision timeout is independent of initiation.
		BT_CHECK(s_Test, ((const uint8_t *)pParam)[20] == 0x90);
		BT_CHECK(s_Test, ((const uint8_t *)pParam)[21] == 0x01);
		if (s_CheckInCommand)
		{
			cancels = s_Cancels;
			s_Ms += 60000;
			BtGapHciConnectCheckStatus();
			BT_CHECK(s_Test, s_Cancels == cancels);
			BT_CHECK(s_Test, !BtGapConnect(&s_Peer, &s_Params));
		}
		event->Hdr.Evt = BT_HCI_EVT_COMMAND_STATUS;
		event->Data[0] = status;
		event->Data[1] = 1;
		event->Data[2] = (uint8_t)Opcode;
		event->Data[3] = (uint8_t)(Opcode >> 8);
	}
	else
	{
		if (Opcode == BT_HCI_CMD_CTLR_CREATE_CONN_CANCEL)
		{
			s_Cancels++;
			status = s_CancelStatus;
			BT_CHECK(s_Test, ParamLen == 0 && pParam == nullptr);
			cancels = s_Cancels;
			BtGapHciConnectCheckStatus();
			BT_CHECK(s_Test, s_Cancels == cancels);
			BT_CHECK(s_Test, !BtGapConnect(&s_Peer, &s_Params));
		}
		if (Opcode == BT_HCI_CMD_LINKCTRL_DISCONNECT)
		{
			s_Disconnects++;
		}
		event->Hdr.Evt = BT_HCI_EVT_COMMAND_COMPLETE;
		event->Data[0] = 1;
		event->Data[1] = (uint8_t)Opcode;
		event->Data[2] = (uint8_t)(Opcode >> 8);
		event->Data[3] = status;
	}
	event->Hdr.Len = 4;
	pDev->CmdOpCode = Opcode;
	pDev->CmdDone = false;
	BtHciProcessEvent(pDev, event);
	BT_CHECK(s_Test, pDev->CmdDone && pDev->CmdStatus == status);
	pDev->CmdOpCode = 0;
	if (s_CompleteInCommand &&
		(Opcode == BT_HCI_CMD_CTLR_CREATE_CONN_CANCEL || Opcode == BT_HCI_CMD_CTLR_EXT_CREATE_CONN))
	{
		s_CompleteInCommand = false;
		FeedConnection(pDev, s_SuccessInCommand ? 0 : 2, BT_CONN_ROLE_CENTRAL);
	}
	return status;
}

static void Configure(uint32_t Seconds = 45, uint32_t Now = 100)
{
	BtGapScanCfg_t cfg = {};

	// Finish the previous emulated controller procedure through its real event.
	s_RestartOnFailure = false;
	FeedConnection(&s_Dev, 2, BT_CONN_ROLE_CENTRAL);
	s_Dev = {};
	s_Dev.Command = Command;
	s_Dev.Connected = Connected;
	s_Dev.ConnectFailed = Failed;
	s_Ms = Now;
	s_Creates = 0;
	s_Cancels = 0;
	s_Disconnects = 0;
	s_Connected = 0;
	s_Failed = 0;
	s_CreateStatus = 0;
	s_CancelStatus = 0;
	s_CompleteInCommand = false;
	s_SuccessInCommand = false;
	s_CheckInCommand = false;
	s_RestartResult = false;
	cfg.Param.Phy = BT_GAP_PHY_1MBITS;
	cfg.Param.Interval = 200;
	cfg.Param.Duration = 50;
	cfg.Param.Timeout = Seconds;
	BT_CHECK(s_Test, BtGapScanInit(&cfg));
}

static void TestTimeout(void)
{
	Configure();
	BT_CHECK(s_Test, BtGapConnect(&s_Peer, &s_Params));
	BT_CHECK(s_Test, !BtGapConnect(&s_Peer, &s_Params));
	s_Ms += 44999;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 0 && s_Creates == 1);
	s_Ms++;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 1 && s_Failed == 0);
	s_Ms += 60000;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, !BtGapConnect(&s_Peer, &s_Params));
	BT_CHECK(s_Test, s_Cancels == 1 && s_Creates == 1);
	FeedConnection(&s_Dev, 2, 0xff, 0xffff, true);
	BT_CHECK(s_Test, s_Failed == 0 && !BtGapConnect(&s_Peer, &s_Params));
	// Role and handle are undefined on a failed event; they must be ignored.
	FeedConnection(&s_Dev, 2, 0xff, 0xffff);
	BT_CHECK(s_Test, s_Failed == 1 && s_Connected == 0);
	BT_CHECK(s_Test, BtGapConnect(&s_Peer, &s_Params));
	BT_CHECK(s_Test, s_Disconnects == 0);
}

static void TestCancelRetryAndRace(void)
{
	Configure();
	BT_CHECK(s_Test, BtGapConnect(&s_Peer, &s_Params));
	s_CancelStatus = BT_HCI_ERR_COMMAND_DISALLOWED;
	s_Ms += 45000;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 1 && s_Failed == 0);
	s_Ms += 999;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 1 && !BtGapConnect(&s_Peer, &s_Params));
	s_CancelStatus = 0;
	s_Ms++;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 2);
	FeedConnection(&s_Dev, 2, 0xff);
	BT_CHECK(s_Test, s_Failed == 1);

	Configure();
	BT_CHECK(s_Test, BtGapConnect(&s_Peer, &s_Params));
	s_CancelStatus = BT_HCI_ERR_COMMAND_DISALLOWED;
	s_Ms += 45000;
	s_CompleteInCommand = true;
	s_SuccessInCommand = true;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Connected == 1 && s_Failed == 0 && s_LastHandle == 7);
	s_Ms += 60000;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 1 && s_Disconnects == 0);
	BT_CHECK(s_Test, BtGapConnect(&s_Peer, &s_Params));
}

static void TestUnrelatedEvents(void)
{
	BtHciDevice_t other = {};

	Configure();
	BT_CHECK(s_Test, BtGapConnect(&s_Peer, &s_Params));
	FeedConnection(&s_Dev, 0, BT_CONN_ROLE_PERIPHERAL, 12);
	FeedConnection(&s_Dev, BT_HCI_ERR_ADV_TIMEOUT, 0xff);
	FeedConnection(&other, 2, 0xff);
	BT_CHECK(s_Test, s_Connected == 1 && s_LastHandle == 12 && s_Failed == 0);
	BT_CHECK(s_Test, !BtGapConnect(&s_Peer, &s_Params));
	s_Ms += 45000;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 1);
	FeedConnection(&s_Dev, 2, 0xff);
	BT_CHECK(s_Test, s_Failed == 1 && s_Disconnects == 0);
}

static void TestCommandCompletionAndRestart(void)
{
	Configure(1);
	s_CreateStatus = BT_HCI_ERR_COMMAND_DISALLOWED;
	BT_CHECK(s_Test, !BtGapConnect(&s_Peer, &s_Params));
	s_Ms += 5000;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 0 && s_Failed == 0);
	s_CreateStatus = 0;
	s_CheckInCommand = true;
	BT_CHECK(s_Test, BtGapConnect(&s_Peer, &s_Params));
	s_CheckInCommand = false;
	s_CompleteInCommand = true;
	s_RestartOnFailure = true;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Failed == 1 && s_RestartResult && s_Creates == 3);
	// The old cancel return must not clear the new initiation or its deadline.
	BT_CHECK(s_Test, !BtGapConnect(&s_Peer, &s_Params));
	s_Ms += 999;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 1);
	s_Ms++;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 2);

	Configure();
	s_CompleteInCommand = true;
	s_SuccessInCommand = true;
	BT_CHECK(s_Test, BtGapConnect(&s_Peer, &s_Params));
	BT_CHECK(s_Test, s_Connected == 1);
	s_Ms += 60000;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 0);
	BT_CHECK(s_Test, BtGapConnect(&s_Peer, &s_Params));
}

static void TestClockAndUnlimited(void)
{
	Configure(1, UINT32_MAX - 499);
	BT_CHECK(s_Test, BtGapConnect(&s_Peer, &s_Params));
	s_Ms += 999;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 0);
	s_Ms++;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 1);
	Configure(UINT32_MAX);
	BT_CHECK(s_Test, BtGapConnect(&s_Peer, &s_Params));
	s_Ms += 1000;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 0);
	s_Ms += INT32_MAX;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 1);
	Configure(0);
	BT_CHECK(s_Test, BtGapConnect(&s_Peer, &s_Params));
	s_Ms += 3600000;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 0 && !BtGapConnect(&s_Peer, &s_Params));
	Configure(45, 0);
	BT_CHECK(s_Test, BtGapConnect(&s_Peer, &s_Params));
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 0);
	s_Ms = 45000;
	BtGapHciConnectCheckStatus();
	BT_CHECK(s_Test, s_Cancels == 1);
}

BtHciDevice_t *BtAppHciDevice(void) { return &s_Dev; }
bool BtAppConnInit(void) { return true; }
uint32_t BtGattMsTick(void) { return s_Ms; }
void BtSmpLocalAddrGet(uint8_t *pType, uint8_t pAddr[6])
{
	*pType = BTADDR_TYPE_PUBLIC;
	std::memset(pAddr, 0, 6);
}
SysLog_t *SysLogGet(void) { return nullptr; }
int SysLogPrintf(SysLog_t * const, const char *, ...) { return 0; }

int main(void)
{
	const uint8_t events[] = {BT_HCI_EVT_LE_CONN_COMPLETE,
		BT_HCI_EVT_LE_ENHANCED_CONN_COMPLETE_V1, BT_HCI_EVT_LE_ENHANCED_CONN_COMPLETE_V2};
	unsigned i;

	for (i = 0; i < sizeof(events); i++)
	{
		s_Event = events[i];
		s_Test.Run("timeout waits for terminal event", TestTimeout);
		s_Test.Run("cancel retry and connection race", TestCancelRetryAndRace);
		s_Test.Run("unrelated links and advertising", TestUnrelatedEvents);
		s_Test.Run("command completion and callback restart", TestCommandCompletionAndRestart);
		s_Test.Run("clock wrap and unlimited attempt", TestClockAndUnlimited);
	}
	return s_Test.Finish();
}
