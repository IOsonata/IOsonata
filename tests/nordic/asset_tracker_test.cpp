// Real AssetTracker, MQTT, LTE core, GnssNrf91, DeviceIntrf and event queue.
// Only physical peripherals, modem IPC/AT and socket transport are substituted.
#include <algorithm>
#include <cassert>
#include <cstdarg>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <limits>
#include <string>
#include <vector>
#include "coredev/i2c.h"

#define main AssetTrackerMain
#include "../../exemples/asset_tracker/asset_tracker.cpp"
#undef main

static std::vector<std::string> calls;
static std::vector<std::string> reports;
static std::vector<uint16_t> reportIds;
static std::vector<uint8_t> wire;
static std::deque<uint8_t> incoming;
static std::string console;
static std::string failAt;
static uint64_t nowMs;
static uint32_t openDelay;
static int modemMode;
static bool modemAlive;
static bool caPresent = true;
static bool signalAvailable;
static bool enteredAppRun;
static bool inIrq;
static bool shuttingDown;
static bool autoAck = true;
static bool refuseConnack;
static unsigned fragment = 4096;
static unsigned opens;
static unsigned gnssStarts;
static unsigned pings;
static DevIntrfEvtHandler_t ipcCallback;
static DevIntrfEvtHandler_t socketCallback;
static TimerTrigEvtHandler_t restartHandler;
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
	Dev->TxSrData = nullptr;
	Dev->MaxRetry = 0;
	Dev->EnCnt = 0;
	atomic_flag_clear(&Dev->bBusy);
}

bool UARTInit(UARTDev_t *Dev, const UARTCfg_t *Cfg)
{
	assert(Cfg->DevNo == 0 && Cfg->Rate == 115200);
	assert(((const IOPinCfg_t *)Cfg->pIOPinMap)[0].PinNo == (BOARD == THINGY91X ? 0 : 3));
	assert(((const IOPinCfg_t *)Cfg->pIOPinMap)[1].PinNo == (BOARD == THINGY91X ? 1 : 2));
	InitIntrf(&Dev->DevIntrf);
	return Step("uart");
}
void UARTSetCtrlLineState(UARTDev_t *, uint32_t) {}
bool I2CInit(I2CDev_t *Dev, const I2CCfg_t *Cfg)
{
	assert(Cfg->DevNo == 2 && Cfg->Rate == 100000);
	assert(((const IOPinCfg_t *)Cfg->pIOPinMap)[0].PinNo == (BOARD == THINGY91X ? 9 : 11));
	assert(((const IOPinCfg_t *)Cfg->pIOPinMap)[1].PinNo == (BOARD == THINGY91X ? 8 : 12));
	InitIntrf(&Dev->DevIntrf);
	return Step("i2c");
}
void I2CSetReadRqstData(I2CDev_t *, int, uint8_t *, int) {}
void I2CSetWriteRqstBuffer(I2CDev_t *, int, uint8_t *, int) {}
#ifdef PMIC_DEV
bool PmnPM1300::Init(const PwrMgntCfg_t &Cfg, DeviceIntrf *Intrf)
{
	assert(Intrf && Cfg.DevAddr == 0x6b && Cfg.ChrgCurr == 0 && Cfg.NbVout == 0 && !Cfg.pBatProf);
	return Step("pmic");
}
bool PmnPM1300::SetInputCurrentLimit(uint32_t Current)
{
	assert(Current == 500);
	return Step("limit");
}
#endif
SysLog_t *SysLogGet() { return &logDevice; }
bool SysLogInit(SysLog_t *, const SysLogCfg_t *, DevIntrf_t *, uint32_t, TimerDev_t *, uint32_t)
{
	return Step("log");
}
int SysLogPrintf(SysLog_t *, const char *Format, ...)
{
	char buffer[1024];
	va_list args;
	int len;
	assert(!inIrq);
	va_start(args, Format);
	len = vsnprintf(buffer, sizeof(buffer), Format, args);
	va_end(args);
	assert(len >= 0 && len < (int)sizeof(buffer));
	console += buffer;
	return len;
}
static uint64_t Tick(TimerDev_t *) { return nowMs; }
static uint64_t Trigger(TimerDev_t *, int No, uint64_t Period, TIMER_TRIG_TYPE Type,
	TimerTrigEvtHandler_t Handler, void *)
{
	if (No == TRACKER_MODEM_TRIG)
	{
		assert(Type == TIMER_TRIG_TYPE_SINGLE);
		restartHandler = Handler;
		return Period;
	}
	assert(No == TRACKER_WORK_TRIG && Handler == TrackerTimer && Period == 1000000000ULL);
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
int TimerEnablePeiTrigger(TimerDev_t *, PeiDev_t *, PeiEvent_t *, uint32_t, TIMER_TRIG_TYPE) { return -1; }
bool TimerEnablePeiEvent(TimerDev_t *, PeiDev_t *, PeiEvent_t *, uint32_t) { return false; }
bool TimerDisablePeiEvent(TimerDev_t *, PeiDev_t *, PeiEvent_t) { return false; }

int LteAtCmd(const char *Cmd, char *Resp, int Size)
{
	const char *reply = "OK\r\n";
	assert(!inIrq);
	if (!modemAlive)
	{
		return -1;
	}
	if (strcmp(Cmd, "AT+CFUN?") == 0)
	{
		snprintf(Resp, Size, "+CFUN: %d\r\n", modemMode);
		return 0;
	}
	if (strcmp(Cmd, "AT+CESQ") == 0)
	{
		reply = signalAvailable ? "+CESQ: 99,99,255,255,10,20\r\n" : "+CESQ: 99,99,255,255,255,255\r\n";
	}
	if (Resp && Size > 0)
	{
		snprintf(Resp, Size, "%s", reply);
	}
	return 0;
}
bool LteConnect()
{
	if (!Step("lte-on"))
	{
		return false;
	}
	modemMode = 1;
	return true;
}
bool LteDisconnect()
{
	if (!Step("lte-off"))
	{
		return false;
	}
	modemMode = 4;
	return true;
}
bool LteInit(const LteCfg_t *Cfg)
{
	assert(!inIrq && Cfg->bGnss && Cfg->pTimer == (TimerDev_t *)s_Timer);
	assert(Cfg->TimerTrigNo == 0 && !Cfg->bPsm && !Cfg->EdrxCycle);
	if (!Step("lte") || !LteCoreInit(Cfg))
	{
		return false;
	}
	modemAlive = true;
	return LteCoreConfig() && LteConnect();
}
bool SockIntrfCredExists(int Tag, SOCKINTRF_CRED Type)
{
	assert(!inIrq && modemMode == 4 && Tag == TRACKER_TLS_SEC_TAG && Type == SOCKINTRF_CRED_CA_CERT);
	Step("ca-check");
	return caPresent;
}
bool SockIntrfCredWrite(int Tag, SOCKINTRF_CRED Type, const char *Data)
{
	assert(!inIrq && modemMode == 4 && Tag == TRACKER_TLS_SEC_TAG && Type == SOCKINTRF_CRED_CA_CERT && Data[0]);
	caPresent = Step("ca-write");
	return caPresent;
}

static bool IpcStart(DevIntrf_t *Dev, uint32_t Addr)
{
	((ModemIpcIntrfDev_t *)Dev)->DevAddr = Addr;
	return modemAlive;
}
static int IpcTx(DevIntrf_t *Dev, const uint8_t *Data, int Len)
{
	ModemIpcIntrfDev_t *ipc = (ModemIpcIntrfDev_t *)Dev;
	assert(!inIrq && modemAlive);
	if (ipc->DevAddr == MODEM_IPC_ADDR_AT)
	{
		assert(Len < (int)sizeof(ipc->Cmd));
		memcpy(ipc->Cmd, Data, Len);
		ipc->Cmd[Len] = 0;
		if (strcmp(ipc->Cmd, "AT+CFUN=31") == 0)
		{
			assert(modemMode == 1);
			Step("gnss-on");
		}
	}
	else if (Data[0] == MODEM_IPC_GNSS_START)
	{
		if (!Step("gnss-start"))
		{
			return 0;
		}
		gnssStarts++;
	}
	return Len;
}
static int IpcRx(DevIntrf_t *Dev, uint8_t *Data, int Len)
{
	ModemIpcIntrfDev_t *ipc = (ModemIpcIntrfDev_t *)Dev;
	const char *reply = strcmp(ipc->Cmd, "AT+CGMR") == 0 ? "mfw_nrf91x1_2.0.4\r\n" : "%XSYSTEMMODE: 1,0,1,0\r\n";
	assert(!inIrq && modemAlive);
	return snprintf((char *)Data, Len, "%s", reply);
}
bool ModemIpcIntrfInit(ModemIpcIntrfDev_t *Dev, const ModemIpcIntrfCfg_t *Cfg)
{
	assert(!inIrq && modemAlive && modemMode == 1);
	assert(Cfg->pTimer == (TimerDev_t *)s_Timer && Cfg->TimerTrigNo == 0);
	InitIntrf(&Dev->DevIntrf);
	Dev->DevIntrf.Type = DEVINTRF_TYPE_CEL;
	Dev->DevIntrf.StartTx = IpcStart;
	Dev->DevIntrf.StartRx = IpcStart;
	Dev->DevIntrf.TxData = IpcTx;
	Dev->DevIntrf.RxData = IpcRx;
	ipcCallback = Cfg->EvtCB;
	return Step("ipc");
}

static void Reply(std::initializer_list<uint8_t> Bytes)
{
	incoming.insert(incoming.end(), Bytes.begin(), Bytes.end());
	inIrq = true;
	socketCallback((DevIntrf_t *)s_Socket, DEVINTRF_EVT_RX_DATA, nullptr, 0);
	inIrq = false;
}
static void Ack(uint16_t Id)
{
	Reply({0x40, 2, (uint8_t)(Id >> 8), (uint8_t)Id});
}
static int SocketTx(DevIntrf_t *, const uint8_t *Data, int Len)
{
	size_t pos;
	size_t size;
	size_t scale;
	size_t topic;
	uint16_t id;
	assert(!inIrq);
	Len = std::min(Len, (int)fragment);
	wire.insert(wire.end(), Data, Data + Len);
	while (wire.size() >= 2)
	{
		pos = 1;
		size = 0;
		scale = 1;
		do
		{
			if (pos >= wire.size())
			{
				return Len;
			}
			size += (wire[pos] & 127) * scale;
			scale *= 128;
		} while (wire[pos++] & 128);
		if (wire.size() < pos + size)
		{
			return Len;
		}
		if (wire[0] == 0x10)
		{
			Reply({0x20, 2, 0, (uint8_t)(refuseConnack ? 5 : 0)});
		}
		else if (wire[0] == 0x32)
		{
			topic = ((size_t)wire[pos] << 8) | wire[pos + 1];
			assert(std::string((char *)&wire[pos + 2], topic) == TRACKER_TOPIC);
			id = ((uint16_t)wire[pos + 2 + topic] << 8) | wire[pos + 3 + topic];
			reportIds.push_back(id);
			reports.emplace_back((char *)&wire[pos + 4 + topic], size - topic - 4);
			if (autoAck)
			{
				Ack(id);
			}
		}
		else if (wire[0] == 0xc0)
		{
			pings++;
			Reply({0xd0, 0});
		}
		else
		{
			assert(false);
		}
		wire.erase(wire.begin(), wire.begin() + pos + size);
	}
	return Len;
}
static int SocketRx(DevIntrf_t *, uint8_t *Data, int Len)
{
	int count = 0;
	assert(!inIrq);
	while (count < Len && count < (int)fragment && !incoming.empty())
	{
		Data[count++] = incoming.front();
		incoming.pop_front();
	}
	return count;
}
bool SockIntrfInit(SockIntrfDev_t *Dev, const SockIntrfCfg_t *Cfg)
{
	assert(!inIrq && LteRegistered());
	assert(Cfg->Proto == SOCKINTRF_PROTO_TLS && Cfg->bPeerVerify && Cfg->Port == 8883);
	assert(Cfg->SecTag == TRACKER_TLS_SEC_TAG && Cfg->Timeout == 100);
	InitIntrf(&Dev->DevIntrf);
	Dev->DevIntrf.TxData = SocketTx;
	Dev->DevIntrf.RxData = SocketRx;
	socketCallback = Cfg->EvtCB;
	nowMs += openDelay;
	opens++;
	Dev->bConnected = Step("socket");
	return Dev->bConnected;
}
void SockIntrfClose(SockIntrfDev_t *Dev)
{
	Dev->bConnected = false;
	if (shuttingDown)
	{
		return;
	}
	wire.clear();
	incoming.clear();
}
void SockIntrfNetDown(bool)
{
	SockIntrfClose((SockIntrfDev_t *)s_Socket);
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
static void Advance(uint32_t Ms)
{
	nowMs += Ms;
	inIrq = true;
	TrackerTimer(s_Timer, 1, nullptr);
	inIrq = false;
	Drain();
}
static void Register()
{
	LteUrcPut("+CEREG: 5,\"61E4\",\"00C5327A\",7");
	Drain();
	assert(LteRegistered());
}
static void Fix(double Lat, double Lon, bool Valid = true)
{
	nrf_modem_gnss_pvt_data_frame pvt = {};
	ModemIpcEvt_t evt = {MODEM_IPC_ADDR_GNSS, NRF_MODEM_GNSS_EVT_PVT, &pvt, sizeof(pvt)};
	pvt.flags = Valid ? NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID : 0;
	pvt.latitude = Lat;
	pvt.longitude = Lon;
	pvt.accuracy = 4.25;
	pvt.datetime.year = 2026;
	pvt.datetime.month = 12;
	pvt.datetime.day = 29;
	pvt.datetime.hour = 12;
	pvt.datetime.minute = 34;
	pvt.datetime.seconds = 56;
	inIrq = true;
	ipcCallback((DevIntrf_t *)s_GnssIntrf, DEVINTRF_EVT_RX_DATA, (uint8_t *)&evt, sizeof(evt));
	inIrq = false;
}
static void GnssEvent(int Id)
{
	ModemIpcEvt_t evt = {MODEM_IPC_ADDR_GNSS, Id, nullptr, 0};
	inIrq = true;
	ipcCallback((DevIntrf_t *)s_GnssIntrf, DEVINTRF_EVT_STATECHG, (uint8_t *)&evt, sizeof(evt));
	inIrq = false;
	Drain();
}
static size_t Call(const char *Name)
{
	return (size_t)(std::find(calls.begin(), calls.end(), Name) - calls.begin());
}
static void Has(const char *Text)
{
	assert(!reports.empty() && reports.back().find(Text) != std::string::npos);
}
static void EmptyEvent(uint32_t, void *) {}

int main(int argc, char **argv)
{
	std::string scenario = argc > 1 ? argv[1] : "reports";
	int result;
	unsigned before;
	unsigned i;
	std::string first;
	uint32_t deadline;

	// The example's static socket is destroyed after these host containers.
	std::atexit([] { shuttingDown = true; });
	if (scenario == "missing-ca" || scenario == "ca-write" || scenario == "provision")
	{
		caPresent = false;
	}
	if (scenario == "i2c" || scenario == "pmic" || scenario == "limit" || scenario == "timer" ||
		scenario == "lte" || scenario == "lte-off" || scenario == "ca-write" || scenario == "trigger")
	{
		failAt = scenario;
	}
	if (scenario == "gnss-retry" || scenario == "ipc-retry")
	{
		failAt = scenario == "gnss-retry" ? "gnss-start" : "ipc";
	}
	result = AssetTrackerMain();
	if (scenario == "gnss-retry" || scenario == "ipc-retry")
	{
		assert(result == 0 && enteredAppRun && !gnssStarts && !s_GnssStarted);
		failAt.clear();
		Advance(4999);
		assert(!gnssStarts);
		Advance(1);
		assert(gnssStarts == 1 && s_GnssStarted);
		assert(std::count(calls.begin(), calls.end(), "lte") == 1);
		Register();
		assert(reports.size() == 1);
		return 0;
	}
	if (!failAt.empty() || scenario == "missing-ca" || scenario == "unconfigured")
	{
		assert(result == 1 && !enteredAppRun && !gnssStarts && !opens);
		if (scenario == "i2c" || scenario == "pmic" || scenario == "limit" || scenario == "timer" || scenario == "unconfigured")
		{
			assert(Call("lte") == calls.size());
		}
		return 0;
	}
	assert(result == 0 && enteredAppRun && gnssStarts == 1);
#ifdef PMIC_DEV
	assert(Call("i2c") < Call("pmic") && Call("pmic") < Call("lte"));
#if PMIC_INPUT_CURRENT_MA > 0
	assert(Call("limit") < Call("lte"));
#else
	assert(Call("limit") == calls.size());
#endif
#else
	assert(Call("i2c") == calls.size() && Call("pmic") == calls.size());
#endif
	assert(Call("lte-off") < Call("ca-check") && Call("ca-check") < Call("ipc"));
	assert(Call("ipc") < Call("gnss-on") && Call("gnss-on") < Call("gnss-start"));
	assert(s_GnssStarted && !s_HaveFix);
	Drain();
	assert(!opens);

	if (scenario == "provision" || scenario == "replace")
	{
		assert(Call("ca-write") < Call("ipc") && caPresent);
		return 0;
	}
	if (scenario == "reports" || scenario == "fragments")
	{
		fragment = scenario == "fragments" ? 1 : 4096;
		autoAck = false;
		Register();
		assert(reports.size() == 1 && s_WaitPuback && s_ReportPending);
		Has("\"fix_valid\":false");
		Has("\"latitude\":null");
		Has("\"rsrp_dbm\":null");
		assert(console.find("acknowledged") == std::string::npos);
		Ack(reportIds.back());
		Drain();
		assert(!s_ReportPending && console.find("Report 1 acknowledged") != std::string::npos);
		autoAck = true;
		signalAvailable = true;
		Fix(45.1234567, -73.7654321);
		Fix(0, 0, false);
		Drain();
		Advance(TRACKER_REPORT_MS);
		Has("\"latitude\":45.1234567");
		Has("\"longitude\":-73.7654321");
		Has("\"utc\":\"2026-12-29T12:34:56Z\"");
		Has("\"accuracy_m\":4.3");
		Has("\"rsrp_dbm\":-120");
		Has("\"fix_age_ms\":60000");
		Advance(TRACKER_FIX_MAX_AGE_MS + 1);
		Has("\"fix_valid\":false");
		Has("\"latitude\":null");
		Fix(0, 0);
		Drain();
		Advance(TRACKER_REPORT_MS);
		Has("\"latitude\":0.0000000");
		Fix(std::numeric_limits<double>::infinity(), 0);
		Drain();
		Advance(TRACKER_REPORT_MS);
		Has("\"latitude\":null");
		Fix(-91, 181);
		Drain();
		Advance(TRACKER_REPORT_MS);
		Has("\"fix_valid\":false");
		GnssEvent(NRF_MODEM_GNSS_EVT_BLOCKED);
		Advance(TRACKER_REPORT_MS);
		Has("\"gnss\":\"blocked\"");
		GnssEvent(NRF_MODEM_GNSS_EVT_UNBLOCKED);
		Advance(TRACKER_REPORT_MS);
		Has("\"gnss\":\"running\"");
		assert(pings && !s_ReportPending);
	}
	else if (scenario == "stale" || scenario == "wrap")
	{
		nowMs = scenario == "wrap" ? 0xfffffff0ULL : 5000000ULL;
		// Set the pending deadline near wrap as it would be during a long run.
		s_RetryAt = (uint32_t)nowMs;
		s_ReportAt = (uint32_t)nowMs - TRACKER_REPORT_MS;
		Fix(-89.9999999, 180.0);
		if (scenario == "stale")
		{
			nowMs += TRACKER_FIX_MAX_AGE_MS + 1000;
		}
		Drain();
		Register();
		Has(scenario == "stale" ? "\"fix_valid\":false" : "\"latitude\":-89.9999999");
		Advance(TRACKER_REPORT_MS);
		assert(reports.size() == 2);
		if (scenario == "wrap")
		{
			Has("\"fix_age_ms\":60000");
		}
	}
	else if (scenario == "retry" || scenario == "expiry")
	{
		autoAck = false;
		Register();
		first = reports.back();
		((SockIntrfDev_t *)s_Socket)->bConnected = false;
		TrackerQueue();
		Drain();
		assert(s_ReportPending && !s_WaitPuback);
		before = opens;
		Advance(4999);
		assert(opens == before);
		autoAck = true;
		Advance(scenario == "expiry" ? TRACKER_REPORT_MAX_AGE_MS : 1);
		assert(opens == before + 1 && !s_ReportPending);
		assert((reports.back() == first) == (scenario == "retry"));
	}
	else if (scenario == "timeout" || scenario == "refused" || scenario == "tls-failure")
	{
		autoAck = false;
		refuseConnack = scenario == "refused";
		if (scenario == "tls-failure")
		{
			failAt = "socket";
			openDelay = 30000;
		}
		Register();
		if (scenario == "timeout")
		{
			Advance(TRACKER_MQTT_TIMEOUT_MS);
		}
		assert(s_Mqtt.State == MQTT_IDLE && s_RetryMs == 10000);
		before = opens;
		Advance(4999);
		assert(opens == before);
		Advance(1);
		assert(opens == before + 1);
		if (scenario == "tls-failure")
		{
			assert(reports.empty());
			for (i = 0; i < 6; i++)
			{
				deadline = s_RetryAt;
				Advance(deadline - (uint32_t)nowMs);
			}
			assert(s_RetryMs == 60000 && s_RetryAt - (uint32_t)nowMs == 60000);
		}
	}
	else if (scenario == "fault")
	{
		Register();
		Fix(12, 34);
		Drain();
		assert(s_HaveFix);
		modemAlive = false;
		LteFaultPut();
		Drain();
		assert(!s_ModemReady && !s_GnssStarted && !s_HaveFix && restartHandler);
		Advance(5000);
		assert(gnssStarts == 1);
		inIrq = true;
		restartHandler(s_Timer, 0, nullptr);
		inIrq = false;
		Drain();
		assert(modemAlive && !LteRegistered());
		Advance(5000);
		assert(s_GnssStarted && gnssStarts == 2 && !LteRegistered());
		Register();
		LteUrcPut("+CEREG: 2");
		Drain();
		assert(!LteRegistered() && s_GnssStarted && gnssStarts == 2);
		Register();
		Advance(5000);
		assert(opens >= 2);
	}
	else if (scenario == "queue-full")
	{
		for (i = 0; i < 8; i++)
		{
			assert(AppEvtHandlerQue(0, nullptr, EmptyEvent));
		}
		TrackerQueue();
		Fix(1, 2);
		assert(s_WorkPending && !s_WorkQueued);
		Drain();
		assert(!s_WorkPending && s_HaveFix);
		Register();
		Has("\"latitude\":1.0000000");
	}
	else
	{
		assert(false);
	}
	return 0;
}
