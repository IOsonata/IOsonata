/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Exercise the real generic station console at its public device boundaries.
 * This checks application input, not UART hardware or radio behavior.
 */
#include <assert.h>
#include <stdio.h>
#include <string>

#define main StationExampleMain
#include "../../exemples/net/wifi_station_demo.cpp"
#undef main

static WifiStatus_t s_TestStatus = {true, true, false, 0, 0};
static WifiNetworkCfg_t s_Captured;
static std::string s_TestLog;
static std::string s_TestRx;
static std::string s_CloseOrder;
static size_t s_RxOffset;
static unsigned s_Connects;
static uint64_t s_Ticks;
static AppEvtHandler_t s_TestQueued;
static TimerTrigEvtHandler_t s_TestTimerCallback;
static uint64_t s_TestTimerPeriod;
static unsigned s_TestIpTicks;
static bool s_TestAlarm;
static bool s_TestQueueWorks = true;

static uint64_t TickCount(TimerDev_t *pTimer)
{
	return s_Ticks * pTimer->Freq / 1000U;
}

static int MaxTrigger(TimerDev_t *) { return 1; }
static int FindTrigger(TimerDev_t *) { return s_TestAlarm ? -1 : 0; }
static void DisableTrigger(TimerDev_t *, int Trigger)
{
	assert(Trigger == 0);
	s_TestAlarm = false;
}
static uint64_t EnableTrigger(TimerDev_t *, int Trigger, uint64_t Period,
	TIMER_TRIG_TYPE Type, TimerTrigEvtHandler_t Handler, void *)
{
	// Match the C6's supported alarm number. Never accept an invented trigger 1.
	if (Trigger != 0)
	{
		return 0;
	}
	assert(Type == TIMER_TRIG_TYPE_CONTINUOUS);
	s_TestAlarm = true;
	s_TestTimerCallback = Handler;
	s_TestTimerPeriod = Period;
	return Period;
}
bool TimerInit(TimerDev_t *pTimer, const TimerCfg_t *pCfg)
{
	assert(pCfg->DevNo == 1 && pCfg->Freq == 1000000);
	pTimer->Freq = pCfg->Freq;
	pTimer->EvtHandler = pCfg->EvtHandler;
	pTimer->GetTickCount = TickCount;
	pTimer->GetMaxTrigger = MaxTrigger;
	pTimer->FindAvailTrigger = FindTrigger;
	pTimer->EnableTrigger = EnableTrigger;
	pTimer->DisableTrigger = DisableTrigger;
	return true;
}
bool AppEvtHandlerInit(uint8_t *, size_t) { return true; }
bool AppEvtHandlerQue(uint32_t, void *, AppEvtHandler_t Handler)
{
	assert(!s_TestQueued);
	if (!s_TestQueueWorks)
	{
		return false;
	}
	s_TestQueued = Handler;
	return true;
}
static void Tick(unsigned Milliseconds)
{
	assert(s_TestAlarm);
	s_Ticks += Milliseconds;
	if (s_TestTimerCallback)
	{
		s_TestTimerCallback(&s_IpTimer, 0, nullptr);
	}
	if (s_IpTimer.EvtHandler)
	{
		s_IpTimer.EvtHandler(&s_IpTimer, TIMER_EVT_TRIGGER(0));
	}
}
static void Dispatch()
{
	AppEvtHandler_t handler = s_TestQueued;

	assert(handler);
	s_TestQueued = nullptr;
	handler(0, nullptr);
}
void AppRun()
{
	WifiEvtData_t data = {};
	unsigned i;

	// Exercise real main() startup before input tests. The old demo fails here.
	assert(s_IpStarted && s_TestAlarm && s_TestTimerPeriod == 10000000U);
	assert(s_TestLog.find("Crypto CCM check: encrypt=PASS decrypt=PASS reject-bad-tag=PASS") != std::string::npos);
	StationEvent((WifiDev_t *)s_Wifi, WIFI_EVT_SCAN_DONE, &data, nullptr);
	for (i = 0; i < 9; i++)
	{
		Tick(10);
		assert(!s_TestQueued);
	}
	Tick(10);
	assert(s_TestIpTicks == 10);
	Dispatch();
}

SysLog_t *SysLogGet() { return nullptr; }
bool SysLogInit(SysLog_t *, const SysLogCfg_t *, DevIntrf_t *, uint32_t, TimerDev_t *, uint32_t)
{
	return true;
}
int SysLogPrintf(SysLog_t *, const char *pFormat, ...)
{
	char text[256];
	va_list args;
	int count;

	va_start(args, pFormat);
	count = vsnprintf(text, sizeof(text), pFormat, args);
	va_end(args);
	assert(count >= 0 && (size_t)count < sizeof(text));
	s_TestLog += text;
	return count;
}

bool UARTInit(UARTDev_t *, const UARTCfg_t *) { return true; }
void UARTSetCtrlLineState(UARTDev_t *, uint32_t) {}
bool WifiInit(WifiDev_t *, const WifiCfg_t *) { return true; }
WifiStatus_t WifiStatus(WifiDev_t *) { return s_TestStatus; }
bool WifiScan(WifiDev_t *) { return true; }
bool WifiScanResults(WifiDev_t *, WifiScanResult_t *, uint16_t *pCount)
{
	*pCount = 0;
	return true;
}
bool WifiConnect(WifiDev_t *, const WifiNetworkCfg_t *pCfg)
{
	assert(s_TestStatus.bReady && !s_TestStatus.bConnected);
	assert(pCfg->Security == WIFI_SECURITY_WPA2_PSK);
	s_Captured = *pCfg;
	s_Connects++;
	return true;
}
bool WifiDisconnect(WifiDev_t *pDev)
{
	WifiEvtData_t data = {};

	s_TestStatus.bConnected = false;
	StationEvent(pDev, WIFI_EVT_DISCONNECTED, &data, nullptr);
	return true;
}
bool WifiClose(WifiDev_t *)
{
	assert(!s_IpStarted);
	if (!s_TestStatus.bOwned)
	{
		return true;
	}
	s_CloseOrder += 'W';
	s_TestStatus = {};
	return true;
}
static void IpTick(TimerDev_t *, int, void *) { s_TestIpTicks++; }
bool IpInit(const IpCfg_t *, NetIntrfDev_t *, TimerDev_t *pTimer, int Trigger)
{
	return msTimerEnableTrigger(pTimer, Trigger, 10,
		TIMER_TRIG_TYPE_CONTINUOUS, IpTick, nullptr) != 0;
}
void IpClose()
{
	TimerDisableTrigger(&s_IpTimer, 0);
	s_CloseOrder += 'I';
}
bool IpReady() { return false; }
bool IpAddress(uint8_t[4]) { return false; }

static bool StartRx(DevIntrf_t *, uint32_t) { return true; }
static void StopRx(DevIntrf_t *) {}
static int RxData(DevIntrf_t *, uint8_t *pBuff, int Length)
{
	assert(Length == 1);
	if (s_RxOffset == s_TestRx.size())
	{
		return 0;
	}
	*pBuff = s_TestRx[s_RxOffset++];
	return 1;
}

static void Feed(const std::string &Text)
{
	for (unsigned char c : Text)
	{
		ConsoleByte(c);
	}
}

static void EmptyInput()
{
	unsigned i;

	assert(s_InputLength == 0 && !s_InputInvalid);
	for (i = 0; i < sizeof(s_Input); i++)
	{
		assert(s_Input[i] == 0);
	}
}

static void EmptyCredentials()
{
	unsigned i;

	EmptyInput();
	for (i = 0; i < sizeof(s_Network.Ssid); i++)
	{
		assert(s_Network.Ssid[i] == 0);
	}
	for (i = 0; i < sizeof(s_Network.Password); i++)
	{
		assert(s_Network.Password[i] == 0);
	}
}

int main()
{
	DevIntrf_t *uart = (DevIntrf_t *)s_Uart;
	unsigned connects;

	uart->StartRx = StartRx;
	uart->RxData = RxData;
	uart->StopRx = StopRx;
	// Configured builds retain their automatic connect behavior.
	assert(StationExampleMain() == 0);
	if (WIFI_DEMO_SSID[0])
	{
		assert(s_Connects == 1 && !strcmp(s_Captured.Ssid, WIFI_DEMO_SSID));
		assert(!strcmp(s_Captured.Password, WIFI_DEMO_PASSWORD));
		Feed("dc\r\n");
	}
	assert(s_InputState == STATION_INPUT_SSID);
	// CRLF, editing and a pasted pair through the actual Report/DeviceIntrf path.
	s_TestRx = "E2-04X\b\r\nlocal-secretX\177\r\n";
	Report(0, nullptr);
	assert(s_RxOffset == s_TestRx.size());
	assert(s_InputState == STATION_INPUT_COMMAND && s_WaitConnect);
	assert(!strcmp(s_Captured.Ssid, "E2-04"));
	assert(!strcmp(s_Captured.Password, "local-secret"));
	assert(s_TestLog.find("local-secret") == std::string::npos);
	EmptyInput();
	Feed("drc");
	assert(s_InputState == STATION_INPUT_COMMAND && s_WaitConnect);
	assert(!strcmp(s_Captured.Password, "local-secret"));
	// Refuse credential changes during a scan or while connected.
	Feed("dsc");
	assert(s_WaitScan && s_InputState == STATION_INPUT_COMMAND);
	Feed("d");
	assert(!s_WaitScan);
	s_TestStatus.bConnected = true;
	Feed("c");
	assert(s_InputState == STATION_INPUT_COMMAND);
	Feed("dc\n");
	EmptyCredentials();
	// Overlong/control-containing SSIDs never submit truncated credentials.
	connects = s_Connects;
	Feed(std::string(33, 'a') + "\n");
	assert(s_InputState == STATION_INPUT_SSID);
	Feed("bad\tssid\n");
	assert(s_InputState == STATION_INPUT_SSID);
	Feed(std::string(32, 's') + "\n");
	assert(s_InputState == STATION_INPUT_PASSWORD);
	assert(strlen(s_Network.Ssid) == 32);
	// Password failures are not echoed and remain in the password prompt.
	Feed("short\n");
	Feed(std::string(65, 'a') + "\n");
	Feed(std::string(64, 'g') + "\n");
	Feed("secret\tvalue\n");
	Feed(std::string("secret") + char(0x80) + "value\n");
	assert(s_InputState == STATION_INPUT_PASSWORD && s_Connects == connects);
	assert(s_TestLog.find("short") == std::string::npos);
	assert(s_TestLog.find("secretvalue") == std::string::npos);
	EmptyInput();
	Feed(std::string(63, 'p') + "\r\n");
	assert(s_Connects == connects + 1 && strlen(s_Captured.Password) == 63);
	Feed("dc\r\nAP\r\n");
	Feed(std::string(64, 'A') + "\n");
	assert(strlen(s_Captured.Password) == 64 && s_Connects == connects + 2);
	// Cancel both stages and erase the completed SSID as well as partial input.
	Feed("dcAP\npartial");
	Feed(std::string(1, char(27)));
	assert(s_InputState == STATION_INPUT_COMMAND);
	EmptyCredentials();
	Feed("cpartial");
	Feed(std::string(1, char(3)));
	EmptyCredentials();
	// Report must yield after a bounded batch even with continuous input.
	s_TestRx.assign(200, '\n');
	s_RxOffset = 0;
	Report(0, nullptr);
	assert(s_RxOffset == 128);
	Report(0, nullptr);
	assert(s_RxOffset == 200);
	Feed("cAP\nlocal-secret\n");
	s_IpStarted = true;
	Feed("q");
	assert(s_CloseOrder == "IW" && !s_IpStarted && !s_WaitConnect);
	EmptyCredentials();
	assert(s_TestAlarm && s_TestTimerPeriod == 100000000U && !s_TestTimerCallback);
	// Closing IP must leave console service alive; queue refusal retries.
	s_TestQueueWorks = false;
	Tick(100);
	assert(!s_TestQueued && !s_ReportQueued);
	s_TestQueueWorks = true;
	Tick(100);
	assert(s_TestQueued && s_TestIpTicks == 10);
	Tick(100);
	Dispatch();
	puts("station console: input bounds, CRLF, paste, no password echo, cancellation, reconnect, close PASS");
	puts("station startup: one C6 alarm, shared IP/console events, close/retry tick PASS");
	return 0;
}
