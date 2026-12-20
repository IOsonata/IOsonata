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
static WifiScanResult_t s_TestScanResults[32];
static uint16_t s_TestScanCount;
static bool s_TestScanWorks = true;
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
bool WifiScanResults(WifiDev_t *, WifiScanResult_t *pRecords, uint16_t *pCount)
{
	if (!s_TestScanWorks)
	{
		*pCount = 0;
		return false;
	}
	if (*pCount > s_TestScanCount)
	{
		*pCount = s_TestScanCount;
	}
	memcpy(pRecords, s_TestScanResults, *pCount * sizeof(*pRecords));
	s_TestScanCount = 0;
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

static void ScanChoices()
{
	WifiEvtData_t data = {};
	unsigned connects = s_Connects;
	unsigned i;
	size_t logStart;
	const char *special = "Hoan\xe2\x80\x99s iPhone";
	const char *passwords[] = {"01234567", "12345678", "00000000", "98765432"};
	const char *endings[] = {"\r\n", "\n\r", "\r\r\n", "\n\n"};

	for (i = 0; i < 32; i++)
	{
		snprintf(s_TestScanResults[i].Ssid, WIFI_SSID_SIZE, "scan-%u", i + 1);
	}
	s_TestScanResults[1].Ssid[0] = 0;
	strcpy(s_TestScanResults[9].Ssid, special);
	memset(s_TestScanResults[31].Ssid, 'z', 32);
	s_TestScanResults[31].Ssid[32] = 0;
	s_TestScanCount = 32;
	data.Count = 32;
	Feed("sc");
	assert(s_WaitScan && s_InputState == STATION_INPUT_COMMAND);
	StationEvent((WifiDev_t *)s_Wifi, WIFI_EVT_SCAN_DONE, &data, nullptr);
	Report(0, nullptr);
	assert(s_ScanCount == 32 && s_TestScanCount == 0);
	assert(s_TestLog.find(std::string("AP 10: ") + special) != std::string::npos);
	Feed("c\r\n");
	assert(s_InputState == STATION_INPUT_SCAN);
	// Invalid, oversized and hidden entries cannot submit a different SSID.
	Feed("99\n1a\n-1\n123\n2\n");
	assert(s_InputState == STATION_INPUT_SCAN && s_Connects == connects);
	Feed("12\b0\r\n");
	assert(s_InputState == STATION_INPUT_PASSWORD);
	assert(!strcmp(s_Network.Ssid, special));
	Feed("local-secret\r\n");
	assert(!strcmp(s_Captured.Ssid, special));
	assert(!s_Captured.bBssid && s_Captured.Channel == 0);
	EmptyInput();
	// Eight digits are a valid WPA2 passphrase, including leading zeros.
	for (i = 0; i < 4; i++)
	{
		logStart = s_TestLog.size();
		Feed(std::string("dc") + endings[i] + "10" + endings[i]);
		assert(s_InputState == STATION_INPUT_PASSWORD);
		assert(s_TestLog.substr(logStart).find("rejected") == std::string::npos);
		assert(s_TestLog.substr(logStart).find("Use 8-63") == std::string::npos);
		s_TestRx = std::string(passwords[i]) + endings[i];
		s_RxOffset = 0;
		Report(0, nullptr);
		assert(s_InputState == STATION_INPUT_COMMAND && s_WaitConnect);
		assert(!strcmp(s_Captured.Password, passwords[i]));
		assert(!strcmp(s_Captured.Ssid, special));
		assert(s_TestLog.find(passwords[i]) == std::string::npos);
		EmptyInput();
	}
	// Failure diagnostics distinguish length from extra bytes without secrets.
	Feed("dc\n10\n");
	connects = s_Connects;
	Feed("0123456\n");
	assert(s_TestLog.find("Password rejected: retained=7 printable characters, control/non-ASCII-input=0, over-64-characters=0") != std::string::npos);
	Feed("01234567\t\n");
	assert(s_TestLog.find("Password rejected: retained=8 printable characters, control/non-ASCII-input=1, over-64-characters=0") != std::string::npos);
	Feed(std::string("01234567") + char(0x80) + "\n");
	Feed(std::string(65, '1') + "\n");
	assert(s_TestLog.find("Password rejected: retained=64 printable characters, control/non-ASCII-input=0, over-64-characters=1") != std::string::npos);
	assert(s_InputState == STATION_INPUT_PASSWORD && s_Connects == connects);
	EmptyInput();
	// A clean retry has no stale failure flags and preserves leading zeros.
	Feed("01234567\n");
	assert(s_Connects == connects + 1 && !strcmp(s_Captured.Password, "01234567"));
	assert(s_TestLog.find("01234567") == std::string::npos);
	Feed("dc\n32\nlocal-secret\n");
	assert(strlen(s_Captured.Ssid) == 32 && s_Captured.Ssid[0] == 'z');
	// Manual entry still accepts numeric names and literal '#' punctuation.
	Feed("dc\r\n0\r\n0\r\nlocal-secret\r\n");
	assert(!strcmp(s_Captured.Ssid, "0"));
	Feed("dc\n0\n#10\nlocal-secret\n");
	assert(!strcmp(s_Captured.Ssid, "#10"));
	Feed("dc\n");
	Feed(std::string(1, char(27)));
	assert(s_InputState == STATION_INPUT_COMMAND);
	EmptyCredentials();
	// A later scan replaces the numbered list; no stale index is selectable.
	s_TestScanCount = 1;
	strcpy(s_TestScanResults[0].Ssid, "refreshed");
	data.Count = 1;
	Feed("s");
	assert(s_ScanCount == 0);
	StationEvent((WifiDev_t *)s_Wifi, WIFI_EVT_SCAN_DONE, &data, nullptr);
	Report(0, nullptr);
	Feed("c\n10\n");
	assert(s_InputState == STATION_INPUT_SCAN);
	Feed("1\nlocal-secret\n");
	assert(!strcmp(s_Captured.Ssid, "refreshed"));
	// Failed result retrieval falls back to manual entry, without old names.
	Feed("ds");
	s_TestScanWorks = false;
	StationEvent((WifiDev_t *)s_Wifi, WIFI_EVT_SCAN_DONE, &data, nullptr);
	Report(0, nullptr);
	Feed("c\n");
	assert(s_ScanCount == 0 && s_InputState == STATION_INPUT_SSID);
	Feed("manual\n01234567\n");
	assert(s_InputState == STATION_INPUT_COMMAND && s_WaitConnect);
	assert(!strcmp(s_Captured.Password, "01234567"));
	assert(!strcmp(s_Captured.Ssid, "manual"));
	assert(s_TestLog.find("01234567") == std::string::npos);
	Feed("dc\n");
	Feed(std::string(1, char(3)));
	EmptyCredentials();
	s_TestScanWorks = true;
	assert(s_TestLog.find("local-secret") == std::string::npos);
}

int main()
{
	DevIntrf_t *uart = (DevIntrf_t *)s_Uart;
	unsigned connects;
	const char *characters[] = {"\xc3\xa9", "\xe2\x80\x99", "\xf0\x9f\x93\xb1"};
	const char *special = " Hoan\xe2\x80\x99s Wi-Fi & #2!% ";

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
	// Preserve spaces, punctuation and UTF-8 exactly through the UART app path.
	Feed("dc\r\n");
	s_TestRx = std::string(special) + "\r\nlocal-secret\r\n";
	s_RxOffset = 0;
	Report(0, nullptr);
	assert(!strcmp(s_Captured.Ssid, special));
	assert(!strcmp(s_Captured.Password, "local-secret"));
	// Backspace removes one complete UTF-8 character, not its final byte.
	for (const char *character : characters)
	{
		Feed(std::string("dc\r\nA") + character + "\bB\nlocal-secret\n");
		assert(!strcmp(s_Captured.Ssid, "AB"));
		Feed(std::string("dc\n") + character + "\177AP\nlocal-secret\n");
		assert(!strcmp(s_Captured.Ssid, "AP"));
	}
	// The 32-byte SSID limit counts UTF-8 bytes, not displayed characters.
	Feed("dc\n" + std::string(30, 'a') + "\xe2\x80\x99\n");
	assert(s_InputState == STATION_INPUT_SSID);
	Feed(std::string(29, 'a') + "\xe2\x80\x99\nlocal-secret\n");
	assert(strlen(s_Captured.Ssid) == 32);
	assert(std::string(s_Captured.Ssid) == std::string(29, 'a') + "\xe2\x80\x99");
	// Cancel both stages and erase the completed SSID as well as partial input.
	Feed("dcAP\npartial");
	Feed(std::string(1, char(27)));
	assert(s_InputState == STATION_INPUT_COMMAND);
	EmptyCredentials();
	Feed("cpartial");
	Feed(std::string(1, char(3)));
	EmptyCredentials();
	ScanChoices();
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
	puts("station console: eight-digit passwords, line endings, refusal diagnostics, UTF-8 editing, exact SSID bytes, numbered scan selection, input bounds, paste, no password echo, cancellation, reconnect, close PASS");
	puts("station startup: one C6 alarm, shared IP/console events, close/retry tick PASS");
	return 0;
}
