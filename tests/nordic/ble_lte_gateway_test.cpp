// The actual example, generic BLE queries/peer pool, DeviceIntrf and event queue
// run on the host. Only physical peripherals, HCI procedures and LTE are replaced.
#include <algorithm>
#include <cassert>
#include <cstdarg>
#include <cstring>
#include <deque>
#include <string>
#include <vector>
#include "coredev/i2c.h"

#define main BleLteGatewayMain
#include "../../exemples/gateway/ble_lte_gateway.cpp"
#undef main

static std::vector<std::string> calls;
static std::vector<std::string> packets;
static std::vector<std::pair<uint16_t, uint16_t>> subscriptions;
static std::deque<std::string> incoming;
static std::string console;
static std::string failAt;
static bool enteredAppRun;
static bool registered;
static bool signalAvailable;
static bool inDataCallback;
static uint32_t nowMs;
static uint32_t openDelayMs;
static unsigned connectCount;
static unsigned discoveryCount;
static unsigned closeCount;
static unsigned signalCount;
static int txResult = -1;
static BtHciDevice_t hci;
static SysLog_t logDevice;

static bool Step(const char *Name)
{
	calls.emplace_back(Name);
	return failAt != Name;
}

static void NoOp(DevIntrf_t *) {}
static uint32_t GetRate(DevIntrf_t *) { return 115200; }
static uint32_t SetRate(DevIntrf_t *, uint32_t Rate) { return Rate; }
static bool Start(DevIntrf_t *, uint32_t) { return true; }
static int EmptyRx(DevIntrf_t *, uint8_t *, int) { return 0; }
static int SinkTx(DevIntrf_t *, const uint8_t *, int Len) { return Len; }
static void InitIntrf(DevIntrf_t *Dev)
{
	Dev->Disable = NoOp;
	Dev->Enable = NoOp;
	Dev->Reset = NoOp;
	Dev->GetRate = GetRate;
	Dev->SetRate = SetRate;
	Dev->StartRx = Start;
	Dev->StopRx = NoOp;
	Dev->RxData = EmptyRx;
	Dev->StartTx = Start;
	Dev->StopTx = NoOp;
	Dev->TxData = SinkTx;
	Dev->MaxRetry = 0;
	Dev->EnCnt = 0;
	atomic_flag_clear(&Dev->bBusy);
}

bool UARTInit(UARTDev_t *Dev, const UARTCfg_t *Cfg)
{
	assert(Cfg->DevNo == 0 && Cfg->Rate == 115200);
	assert(((const IOPinCfg_t *)Cfg->pIOPinMap)[0].PinNo == (BOARD == THINGY91X ? 0 : 3) && ((const IOPinCfg_t *)Cfg->pIOPinMap)[1].PinNo == (BOARD == THINGY91X ? 1 : 2));
	InitIntrf(&Dev->DevIntrf);
	return Step("uart");
}
void UARTSetCtrlLineState(UARTDev_t *, uint32_t) {}
bool I2CInit(I2CDev_t *Dev, const I2CCfg_t *Cfg)
{
	assert(Cfg->DevNo == 2 && ((const IOPinCfg_t *)Cfg->pIOPinMap)[0].PinNo == (BOARD == THINGY91X ? 9 : 11) && ((const IOPinCfg_t *)Cfg->pIOPinMap)[1].PinNo == (BOARD == THINGY91X ? 8 : 12));
	InitIntrf(&Dev->DevIntrf);
	return Step("i2c");
}
void I2CSetReadRqstData(I2CDev_t *, int, uint8_t *, int) {}
void I2CSetWriteRqstBuffer(I2CDev_t *, int, uint8_t *, int) {}
#ifdef PMIC_DEV
bool PmnPM1300::Init(const PwrMgntCfg_t &Cfg, DeviceIntrf *Intrf)
{
	assert(Intrf && Cfg.ChrgCurr == 0 && Cfg.NbVout == 0 && !Cfg.pBatProf);
	return Step("pmic");
}
bool PmnPM1300::SetInputCurrentLimit(uint32_t Current)
{
	assert(Current == 500);
	return Step("limit");
}
#endif
SysLog_t *SysLogGet() { return &logDevice; }
bool SysLogInitNoTimer(SysLog_t *, const SysLogCfg_t *, DevIntrf_t *, uint32_t, uint32_t)
{
	return Step("log");
}
int SysLogPrintf(SysLog_t *, const char *Format, ...)
{
	char buffer[1024];
	va_list args;
	int len;
	va_start(args, Format);
	len = vsnprintf(buffer, sizeof(buffer), Format, args);
	va_end(args);
	assert(len >= 0 && len < (int)sizeof(buffer));
	console += buffer;
	return len;
}
static uint64_t Tick(TimerDev_t *) { return nowMs; }
static uint64_t Trigger(TimerDev_t *, int No, uint64_t Period, TIMER_TRIG_TYPE,
	TimerTrigEvtHandler_t Handler, void *)
{
	assert((No == 1 && Handler == GatewayReportTimer) || (No == 2 && Handler == GatewayBleTimer));
	return Step("trigger") ? Period : 0;
}
bool TimerInit(TimerDev_t *Dev, const TimerCfg_t *Cfg)
{
	assert(Cfg->DevNo == 0 && Cfg->Freq == 0);
	Dev->Freq = 1000;
	Dev->GetTickCount = Tick;
	Dev->EnableTrigger = Trigger;
	return Step("timer");
}
bool BtAppInit(const BtAppCfg_t *Cfg)
{
	assert(Cfg->Role == BTAPP_ROLE_CENTRAL && Cfg->PeriphDevMax == GATEWAY_GATT_MAX_PEERS);
	assert(g_BtHciUartCfg.DevNo == 1 && g_BtHciUartCfg.Rate == 1000000);
	assert(g_BtHciUartCfg.FlowControl == UART_FLWCTRL_NONE);
	assert(((const IOPinCfg_t *)g_BtHciUartCfg.pIOPinMap)[0].PinNo == (BOARD == THINGY91X ? 4 : 1) && ((const IOPinCfg_t *)g_BtHciUartCfg.pIOPinMap)[1].PinNo == (BOARD == THINGY91X ? 5 : 0));
	assert(g_BtDevSrvcCacheCfg.Count == GATEWAY_GATT_MAX_PEERS);
	assert(BtPeerInit(nullptr, 0));
	return Step("ble");
}
bool BtAppConnInit() { return Step("conn"); }
bool BtAppScanInit(BtGapScanCfg_t *Cfg)
{
	assert(Cfg->Param.Phy == BT_GAP_PHY_1MBITS && Cfg->Param.Timeout == GATEWAY_GATT_CONNECT_TIMEOUT_SEC);
	return Step("scan-init");
}
bool BtGapScanStart(uint8_t *, uint16_t) { return Step("scan-start"); }
void BtGapScanStop() { Step("scan-stop"); }
void BtAppCheckStatus() {}
void BtAppConnLedOn() {}
void BtAppConnLedOff() {}
void BtGattCccdClear(uint16_t) {}
BtGattSrvc_t *BtGattGetSrvcList() { return nullptr; }
void BtGattSrvcDisconnected(BtGattSrvc_t *) {}
bool BtGapConnect(BtGapPeerAddr_t *, BtGapConnParams_t *)
{
	assert(!inDataCallback && !s_Scanning);
	connectCount++;
	return Step("connect");
}
bool BtAppDiscoverDevice(BtDevice_t *Dev)
{
	assert(!inDataCallback);
	discoveryCount++;
	return Step("discover") && BtDeviceSrvcCacheAttach(Dev);
}
bool BtAppEnableNotify(uint16_t Conn, uint16_t Cccd)
{
	assert(!inDataCallback);
	subscriptions.emplace_back(Conn, Cccd);
	return Step("subscribe");
}
void BtAppDisconnectConn(uint16_t Conn)
{
	Step("disconnect");
	BtPeerFreeByHdl(Conn);
	BtAppEvtDisconnected(Conn);
}
bool LteInit(const LteCfg_t *Cfg)
{
	assert(Cfg->pTimer == &s_Timer && Cfg->TimerTrigNo == 0 && Cfg->EvtHandler == GatewayLteEvent);
	return Step("lte");
}
bool LteRegistered() { return registered; }
bool LteGetSignal(int *Rsrp, int *)
{
	assert(!inDataCallback && !s_Scanning);
	signalCount++;
	if (signalAvailable)
	{
		*Rsrp = -121;
	}
	return signalAvailable;
}
bool LteDisconnect() { return Step("lte-off"); }
void LteCheckStatus() {}
static int SocketTx(DevIntrf_t *, const uint8_t *Data, int Len)
{
	assert(!inDataCallback && !s_Scanning);
	if (txResult >= 0)
	{
		return txResult;
	}
	packets.emplace_back((const char *)Data, Len);
	return Len;
}
static int SocketRx(DevIntrf_t *, uint8_t *Data, int Len)
{
	std::string packet;
	assert(!inDataCallback);
	if (incoming.empty())
	{
		return 0;
	}
	packet = incoming.front();
	incoming.pop_front();
	Len = std::min(Len, (int)packet.size());
	memcpy(Data, packet.data(), Len);
	return Len;
}
bool SockIntrfInit(SockIntrfDev_t *Dev, const SockIntrfCfg_t *Cfg)
{
	assert(!inDataCallback && !s_Scanning && registered);
	assert(Cfg->Proto == SOCKINTRF_PROTO_UDP && Cfg->Timeout == 1000);
	InitIntrf(&Dev->DevIntrf);
	Dev->DevIntrf.TxData = SocketTx;
	Dev->DevIntrf.RxData = SocketRx;
	nowMs += openDelayMs;
	Dev->bConnected = Step("socket");
	return Dev->bConnected;
}
void SockIntrfClose(SockIntrfDev_t *Dev)
{
	Dev->bConnected = false;
	closeCount++;
}
void AppRun() { enteredAppRun = true; }

static void Drain()
{
	unsigned count = 0;
	while (!AppCheckStatus() || AppEvtHandlerPending())
	{
		AppEvtHandlerExec();
		assert(++count < 2000);
	}
}
static void Reset()
{
	assert(AppEvtHandlerInit(g_AppEvtHandlerQueMem, sizeof(g_AppEvtHandlerQueMem)));
	s_WorkPending = 0;
	s_WorkQueued = false;
	s_SendMask = 0;
	s_pInitiating = nullptr;
	s_Scanning = true;
	s_ModemFault = false;
	s_TableFull = 0;
	s_Oversized = 0;
	s_Sequence = 0;
	memset(s_Reports, 0, sizeof(s_Reports));
	memset(s_Gatt, 0, sizeof(s_Gatt));
	memset(s_GattCaches, 0, sizeof(s_GattCaches));
	BtPeerInit(nullptr, 0);
	s_Socket.Close();
	calls.clear();
	packets.clear();
	subscriptions.clear();
	incoming.clear();
	console.clear();
	failAt.clear();
	nowMs = 1000;
	assert(BtGattMsTick() == nowMs);
	openDelayMs = 0;
	txResult = -1;
	registered = false;
	signalAvailable = false;
	connectCount = 0;
	discoveryCount = 0;
	closeCount = 0;
	signalCount = 0;
}
static void Adv(uint8_t Id, uint8_t Type = 0, uint8_t Sensor = 0x7e)
{
	uint8_t addr[6] = {Id, 2, 3, 4, 5, 6};
	uint8_t data[] = {5, 0xff, 0x77, 0x01, Sensor, 0x42};
	inDataCallback = true;
	BtAppScanReport(-61, Type, addr, sizeof(data), data);
	inDataCallback = false;
}
static void GattCandidate(uint8_t Id)
{
	uint8_t addr[6] = {Id, 2, 3, 4, 5, 6};
	uint8_t data[] = {3, 3, (uint8_t)GATEWAY_GATT_SERVICE, (uint8_t)(GATEWAY_GATT_SERVICE >> 8)};
	inDataCallback = true;
	BtAppScanReport(-62, 0, addr, sizeof(data), data);
	inDataCallback = false;
}
static BtDevice_t *Connected(uint16_t Handle)
{
	BtDevice_t *peer;
	assert(s_pInitiating);
	peer = BtPeerConnected(Handle, BT_CONN_ROLE_CENTRAL, s_pInitiating->Addr.Type,
		s_pInitiating->Addr.Addr, 0, nullptr);
	assert(peer);
	peer->pHciDev = &hci;
	BtAppEvtConnected(Handle);
	Drain();
	return peer;
}
static void Discovered(BtDevice_t *Peer, uint16_t Base)
{
	unsigned i;
	assert(Peer->pServices);
	Peer->NbSrvc = 1;
	Peer->pServices[0].srv_uuid.Uuid = GATEWAY_GATT_SERVICE;
	Peer->pServices[0].srv_uuid.Type = BT_UUID_TYPE_16;
	Peer->pServices[0].char_count = GATEWAY_GATT_CHAR_COUNT;
	for (i = 0; i < GATEWAY_GATT_CHAR_COUNT; i++)
	{
		Peer->pServices[0].characteristics[i].characteristic.uuid.Uuid = s_GattUuids[i];
		Peer->pServices[0].characteristics[i].characteristic.uuid.Type = BT_UUID_TYPE_16;
		Peer->pServices[0].characteristics[i].characteristic.char_props.notify = 1;
		Peer->pServices[0].characteristics[i].characteristic.handle_value = Base + i * 3;
		Peer->pServices[0].characteristics[i].cccd_handle = Base + i * 3 + 1;
	}
	BtDeviceDiscovered(Peer);
	Drain();
}
static void Report()
{
	GatewayReportTimer(&s_Timer, 1, nullptr);
	Drain();
}
static void NoWork(uint32_t, void *) {}

int main()
{
	std::vector<std::string> expected = {"uart", "log"};
	std::vector<std::string> failures = {"uart", "log", "timer", "ble", "conn", "scan-init", "lte"};
	BtDevice_t *peer;
	BtDevice_t *peer2;
	LteStatus_t status = {};
	uint8_t addr[] = {1, 2, 3, 4, 5, 6};
	uint8_t tph[] = {12, 0xff, 0x77, 1, BT_ADV_MANDATA_TYPE_TPH,
		0xcd, 0x8b, 1, 0, 0xd4, 0xfe, 0x88, 0x13};
	uint8_t value[] = {0x17, 0x32};
	uint8_t name[] = {13, 9, 'B', 'l', 'u', 'e', 'I', 'O', 'T', 'h', 'i', 'n', 'g', 'y'};
	char output[GATEWAY_MESSAGE_MAX];
	unsigned i;
	size_t before;
#ifdef PMIC_DEV
	expected.insert(expected.end(), {"i2c", "pmic"});
	failures.insert(failures.end(), {"i2c", "pmic"});
#if PMIC_INPUT_CURRENT_MA > 0
	expected.push_back("limit");
	failures.push_back("limit");
#endif
#endif
	expected.insert(expected.end(), {"timer", "ble", "conn", "scan-init", "lte", "trigger", "trigger", "scan-start"});
	for (i = 0; i < failures.size(); i++)
	{
		calls.clear();
		failAt = failures[i];
		enteredAppRun = false;
		assert(BleLteGatewayMain() == 1 && !enteredAppRun);
		assert(calls.back() == failures[i]);
	}
	calls.clear();
	failAt.clear();
	assert(BleLteGatewayMain() == 0 && enteredAppRun && calls == expected);

	Reset();
	Adv(1);
	Adv(1);
	Adv(1, 1);
	assert(s_Reports[0].Reports == 2 && s_Reports[1].Reports == 1);
	Report();
	assert(packets.empty() && s_Reports[0].Dirty);
	registered = true;
	signalAvailable = true;
	Report();
	assert(packets.size() == 2 && signalCount == 1 && s_Scanning);
	assert(packets[0].find("source=adv") != std::string::npos);
	assert(packets[0].find("rsrp=-121") != std::string::npos);
	assert(packets[0].find("company=0177 data=7e42") != std::string::npos);
	signalAvailable = false;
	Adv(1);
	Report();
	assert(packets.size() == 3 && packets.back().find("rsrp=unavailable") != std::string::npos);
	Report();
	assert(packets.size() == 3);

	// One datagram per dispatch leaves BLE events room between network sends.
	Reset();
	registered = true;
	Adv(1);
	Adv(2);
	GatewayReportTimer(&s_Timer, 1, nullptr);
	AppEvtHandlerDispatch();
	assert(packets.size() == 1 && AppEvtHandlerPending());
	Drain();
	assert(packets.size() == 2);

	// Current data supersedes older values; malformed and oversized data cannot overrun storage.
	Reset();
	BtAppScanReport(127, 0, addr, sizeof(tph), tph);
	assert(GatewayFormat(&s_Reports[0], "unavailable", nowMs, output, sizeof(output)) > 0);
	assert(std::string(output).find("temperature_centi_c=-300") != std::string::npos);
	assert(std::string(output).find("pressure_pa=101325") != std::string::npos);
	assert(std::string(output).find("rssi=unavailable") != std::string::npos);
	assert(GatewayFormat(&s_Reports[0], "unavailable", nowMs, output, 8) == 0);
	for (i = 0; i < sizeof(tph); i++)
	{
		BtAppScanReport(0, 0, addr, i, tph);
	}
	assert(s_Reports[0].Reports == 1);
	Drain();
	assert(connectCount == 0); // A TPH broadcaster is never a GATT candidate.
	s_Reports[0].Data[s_Reports[0].Len++] = 0; // Existing tag has one trailing byte.
	assert(GatewayFormat(&s_Reports[0], "unavailable", nowMs, output, sizeof(output)) > 0);
	assert(std::string(output).find("pressure_pa=101325") != std::string::npos);
	GatewayStore(false, 0x177, 0, addr, 0, value, GATEWAY_DATA_MAX + 1);
	assert(s_Oversized == 1);
	Reset();
	for (i = 0; i < GATEWAY_MAX_REPORTS + 1; i++)
	{
		Adv(i);
	}
	assert(s_TableFull == 1);
	nowMs += GATEWAY_STALE_MS;
	Adv(99);
	assert(s_Reports[0].Addr[0] == 99);
	Reset();
	nowMs = 0xfffffff0U;
	Adv(1);
	nowMs = 0x10U;
	Adv(1);
	assert(s_Reports[0].Reports == 2);

	// Failed opens/sends retain readings; long DNS waits must not send expired data.
	Reset();
	registered = true;
	Adv(1);
	failAt = "socket";
	Report();
	assert(packets.empty() && s_Reports[0].Dirty && s_Scanning);
	failAt.clear();
	txResult = 0;
	Report();
	assert(packets.empty() && s_Reports[0].Dirty && s_Scanning && closeCount > 0);
	txResult = -1;
	Report();
	assert(packets.size() == 1 && !s_Reports[0].Dirty);
	s_Socket.Close();
	Adv(1);
	openDelayMs = GATEWAY_STALE_MS;
	Report();
	assert(packets.size() == 1 && !s_Reports[0].Used);

	// The default connectable BlueIOThingy is also selected by its complete name.
	Reset();
	BtAppScanReport(-55, 0, addr, sizeof(name), name);
	Drain();
	assert(connectCount == 1);

	// Two discoveries/subscriptions progress independently, one CCCD per response.
	Reset();
	GattCandidate(1);
	assert(connectCount == 0);
	Drain();
	assert(connectCount == 1 && !s_Scanning);
	peer = Connected(10);
	assert(discoveryCount == 1 && s_Scanning);
	Discovered(peer, 0x100);
	assert(subscriptions.size() == 1 && subscriptions.back().second == 0x101);
	GattCandidate(2);
	Drain();
	peer2 = Connected(11);
	Discovered(peer2, 0x200);
	assert(subscriptions.size() == 2 && subscriptions.back().first == 11);
	for (i = 0; i < GATEWAY_GATT_CHAR_COUNT; i++)
	{
		BtAppEvtWriteCompleted(10, true);
		Drain();
		BtAppEvtWriteCompleted(11, true);
		Drain();
	}
	assert(s_Gatt[0].State == GATEWAY_GATT_READY && s_Gatt[1].State == GATEWAY_GATT_READY);
	assert(subscriptions.size() == GATEWAY_GATT_CHAR_COUNT * 2);
	inDataCallback = true;
	BtGattClientNotified(10, 0x100, value, sizeof(value));
	BtGattClientNotified(11, 0x200, value, sizeof(value));
	BtGattClientNotified(10, 0x103, value, sizeof(value));
	BtGattClientNotified(10, 0x999, value, sizeof(value));
	BtGattClientNotified(99, 0x100, value, sizeof(value));
	inDataCallback = false;
	Adv(1);
	assert(packets.empty());
	registered = true;
	Report();
	assert(packets.size() == 4);
	assert(packets[0].find("source=gatt") != std::string::npos);
	assert(packets[0].find("characteristic=0201 data=1732") != std::string::npos);
	assert(packets[0].find("rssi=unavailable") != std::string::npos);
	BtAppDisconnectConn(10);
	GattCandidate(1);
	Drain();
	assert(connectCount == 2 && s_Gatt[1].State == GATEWAY_GATT_READY);
	nowMs += GATEWAY_GATT_RETRY_MS;
	GattCandidate(1);
	Drain();
	assert(connectCount == 3);
	peer = Connected(12);
	assert(peer->pServices && peer2->pServices && peer->pServices != peer2->pServices);
	Discovered(peer, 0x300);
	BtAppEvtWriteCompleted(12, false);
	Drain();
	assert(s_Gatt[0].State == GATEWAY_GATT_BACKOFF);
	before = packets.size();
	BtGattClientNotified(12, 0x300, value, sizeof(value));
	Report();
	assert(packets.size() == before);

	// Missing service, refused connection and stalled discovery recover without replacing the stack.
	Reset();
	GattCandidate(1);
	Drain();
	peer = Connected(20);
	peer->NbSrvc = 0;
	BtDeviceDiscovered(peer);
	Drain();
	assert(s_Gatt[0].State == GATEWAY_GATT_BACKOFF && s_Scanning);
	Reset();
	failAt = "connect";
	GattCandidate(1);
	Drain();
	assert(!s_pInitiating && s_Scanning && s_Gatt[0].State == GATEWAY_GATT_BACKOFF);
	Reset();
	GattCandidate(1);
	Drain();
	Connected(21);
	nowMs += GATEWAY_GATT_SETUP_MS;
	GatewayBleTimer(&s_Timer, 2, nullptr);
	Drain();
	assert(s_Gatt[0].State == GATEWAY_GATT_BACKOFF);

	// Full queue: pending send survives and is retried by AppCheckStatus.
	Reset();
	registered = true;
	Adv(1);
	for (i = 0; i < 16; i++)
	{
		assert(AppEvtHandlerQue(0, nullptr, NoWork));
	}
	GatewayReportTimer(&s_Timer, 1, nullptr);
	assert(s_WorkPending && !s_WorkQueued);
	Drain();
	assert(packets.size() == 1);
	for (i = 0; i < 10; i++)
	{
		incoming.emplace_back("echo");
	}
	GatewayReceive();
	assert(incoming.size() == 6);
	Drain();
	assert(incoming.empty());
	GatewayLteEvent(LTE_EVT_MODEM_FAULT, nullptr);
	assert(s_ModemFault && !s_Scanning);
	GatewayBleTimer(&s_Timer, 2, nullptr);
	Drain();
	assert(!s_Scanning);
	status.RegStat = LTE_REG_ROAMING;
	GatewayLteEvent(LTE_EVT_REGISTERED, &status);
	Drain();
	assert(!s_ModemFault && s_Scanning);
	puts("PASS BleLteGateway startup, advertisement/GATT forwarding, retries and queue handling");
}

