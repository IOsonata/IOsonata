/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Actual generic LTE subsystem (src/lte/lte.cpp) with a scripted modem port.
 * No modem, radio or cellular network is used: URCs and faults are fed the way
 * the port reports them, and the queued LTE work is run by the test.
 */
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <deque>
#include <string>
#include <vector>
#include "app_evt_handler.h"
#include "lte/lte.h"
#include "syslog.h"

static std::vector<std::string> s_Trace;
static std::deque<LteEvtQueHandler_t> s_Work;
static bool s_QueRefused;
static unsigned s_Inits;
static bool s_InitWorks = true;
static bool s_InitFromFault;
static LteCfg_t s_Cfg;
static LteCfg_t s_InitCfg;
static TimerDev_t s_Timer;
static TimerTrigEvtHandler_t s_TrigHandler;
static uint64_t s_TrigPeriod;
static int s_TrigNo = -1;
static const char *s_AtResponse;
static int s_AtResult = -1;
static unsigned s_AtCalls;
static std::vector<std::string> s_Log;

#ifndef LTE_TEST_NO_LOG
SysLog_t *SysLogGet(void)
{
	static SysLog_t log = {};

	return &log;
}

int SysLogPrintf(SysLog_t * const pLog, const char *pFormat, ...)
{
	char line[256];
	va_list args;
	int len;

	assert(pLog == SysLogGet());
	va_start(args, pFormat);
	len = vsnprintf(line, sizeof(line), pFormat, args);
	va_end(args);
	assert(len >= 0 && len < (int)sizeof(line));
	s_Log.push_back(line);

	return len;
}
#endif

static void Event(LTE_EVT Evt, const LteStatus_t * const pStatus)
{
	char line[48];

	snprintf(line, sizeof(line), "evt %d reg %d", (int)Evt, (int)pStatus->RegStat);
	s_Trace.push_back(line);
	if (Evt == LTE_EVT_MODEM_FAULT && s_InitFromFault)
	{
		// An application that starts the modem itself
		assert(LteInit(&s_Cfg));
	}
}

// The modem port: checks and keeps the configuration first, as lte_nrf91.cpp
bool LteInit(const LteCfg_t * const pCfg)
{
	s_Inits++;
	s_InitCfg = *pCfg;
	s_Trace.push_back("init");

	return LteCoreInit(pCfg) && s_InitWorks;
}

static uint64_t TimerTrigger(TimerDev_t * const pTimer, int TrigNo, uint64_t nsPeriod,
	TIMER_TRIG_TYPE Type, TimerTrigEvtHandler_t Handler, void * const pContext)
{
	(void)pContext;
	assert(pTimer == &s_Timer && Type == TIMER_TRIG_TYPE_SINGLE && Handler != nullptr);
	s_TrigNo = TrigNo;
	s_TrigPeriod = nsPeriod;
	s_TrigHandler = Handler;

	return nsPeriod;
}

#ifndef LTE_TEST_NO_SOCKETS
// The socket port of the modem, linked when the application uses sockets
void SockIntrfNetDown(bool bModemStopped)
{
	s_Trace.push_back(bModemStopped ? "sockets stopped" : "sockets ended");
}
#endif

bool LteEvtQue(uint32_t EvtId, void *pCtx, LteEvtQueHandler_t Handler)
{
	(void)EvtId;
	(void)pCtx;
	if (s_QueRefused)
	{
		return false;
	}
	s_Work.push_back(Handler);
	return true;
}

bool AppEvtHandlerQue(uint32_t EvtId, void *pCtx, AppEvtHandler_t Handler)
{
	(void)EvtId;
	(void)pCtx;
	(void)Handler;
	assert(false);
	return false;
}

int LteAtCmd(const char *pCmd, char *pResp, int RespLen)
{
	size_t len;

	if (strcmp(pCmd, "AT+CESQ") != 0)
	{
		return -1;
	}
	s_AtCalls++;
	assert(pResp != nullptr && RespLen > 0);
	if (s_AtResponse != nullptr)
	{
		len = strlen(s_AtResponse) + 1;
		if (len > (size_t)RespLen)
		{
			len = (size_t)RespLen;
			assert(s_AtResult < 0);
		}
		memcpy(pResp, s_AtResponse, len);
	}

	return s_AtResult;
}

// Run the queued LTE work, as the event queue or the LTE thread does
static void Work()
{
	assert(!s_Work.empty());
	LteEvtQueHandler_t work = s_Work.front();

	s_Work.pop_front();
	work(0, nullptr);
}

// End of the timer wait, from the timer interrupt
static void Fire()
{
	TimerTrigEvtHandler_t handler = s_TrigHandler;

	assert(handler != nullptr);
	s_TrigHandler = nullptr;
	handler(&s_Timer, s_TrigNo, nullptr);
}

static void Urc(const char *pUrc)
{
	LteUrcPut(pUrc);
	Work();
}

static void Start(bool bTimer = false)
{
	s_Cfg = {};
	s_Cfg.Rat = LTE_RAT_LTEM;
	s_Cfg.pApn = "iot.test";
	s_Cfg.EvtHandler = Event;
	s_Cfg.TimerTrigNo = 3;
	s_Timer = {};
	s_Timer.EnableTrigger = TimerTrigger;
	s_Cfg.pTimer = bTimer ? &s_Timer : nullptr;
	assert(LteCoreInit(&s_Cfg));
	s_Trace.clear();
	s_Work.clear();
	s_QueRefused = false;
	s_InitWorks = true;
	s_InitFromFault = false;
	s_Inits = 0;
	s_TrigHandler = nullptr;
	s_TrigNo = -1;
	s_AtResponse = nullptr;
	s_AtResult = -1;
	s_AtCalls = 0;
	s_Log.clear();
}

static void Expect(const std::vector<std::string> &Trace)
{
	if (s_Trace != Trace)
	{
		for (const std::string &line : s_Trace)
		{
			fprintf(stderr, "trace: %s\n", line.c_str());
		}
		assert(false);
	}
	s_Trace.clear();
}

// The open sockets end before the application hears of the loss, at a loss of
// registration and at a modem fault
static void TestNetDown()
{
#ifdef LTE_TEST_NO_SOCKETS
	const char *ended = nullptr;
	const char *stopped = nullptr;
#else
	const char *ended = "sockets ended";
	const char *stopped = "sockets stopped";
#endif
	auto expect = [](const char *pSockets, const char *pEvt) {
		std::vector<std::string> trace;

		if (pSockets != nullptr)
		{
			trace.push_back(pSockets);
		}
		trace.push_back(pEvt);
		Expect(trace);
	};

	Start();
	Urc("+CEREG: 2");
	Expect({"evt 2 reg 2"});
	Urc("+CEREG: 1,\"0A0B\",\"01020304\",7");
	Expect({"evt 0 reg 1"});
	assert(LteRegistered());
	Urc("+CEREG: 5,\"0A0B\",\"01020305\",7");
	Expect({"evt 3 reg 5"});
	Urc("+CEREG: 2");
	expect(ended, "evt 1 reg 2");
	assert(!LteRegistered());
	Urc("+CEREG: 4");
	Expect({"evt 2 reg 4"});

	Urc("+CEREG: 1,\"0A0B\",\"01020304\",7");
	Expect({"evt 0 reg 1"});
	LteFaultPut();
	Work();
	expect(stopped, "evt 8 reg 0");
	assert(!LteRegistered());
}

static void Fault()
{
	LteFaultPut();
	Work();
#ifndef LTE_TEST_NO_SOCKETS
	assert(s_Trace.size() >= 2 && s_Trace[0] == "sockets stopped");
	s_Trace.erase(s_Trace.begin());
#endif
}

// Waits before the restart: ms of the trigger of pTimer kept for the modem
static void ExpectWait(uint32_t Ms)
{
	assert(s_TrigHandler != nullptr && s_TrigNo == 3);
	assert(s_TrigPeriod == (uint64_t)Ms * 1000000ULL);
	assert(s_Work.empty() && s_Trace.empty());
}

static void ExpectRestart()
{
	Work();
	Expect({"init"});
	assert(s_InitCfg.EvtHandler == Event && s_InitCfg.pApn == s_Cfg.pApn);
	assert(s_InitCfg.pTimer == s_Cfg.pTimer && s_InitCfg.TimerTrigNo == 3);
}

// After a fault the modem starts again with the configuration of LteInit,
// after a wait that grows while starts fail, back to the first at
// registration
static void TestRestart()
{
	Start(true);
	Urc("+CEREG: 1");
	Expect({"evt 0 reg 1"});
	Fault();
	Expect({"evt 8 reg 0"});
	ExpectWait(2000);
	Fire();
	s_InitWorks = false;
	ExpectRestart();
	const uint32_t waits[] = {4000, 8000, 16000, 32000, 60000, 60000};

	for (uint32_t wait : waits)
	{
		ExpectWait(wait);
		Fire();
		ExpectRestart();
	}
	s_InitWorks = true;
	ExpectWait(60000);
	Fire();
	ExpectRestart();
	assert(s_TrigHandler == nullptr && s_Work.empty());

	// A fault again before registration waits longer
	Start(true);
	Fault();
	Expect({"evt 8 reg 0"});
	ExpectWait(2000);
	Fire();
	ExpectRestart();
	Fault();
	Expect({"evt 8 reg 0"});
	ExpectWait(4000);
	Fire();
	ExpectRestart();
	Urc("+CEREG: 5");
	Expect({"evt 0 reg 5"});
	Fault();
	Expect({"evt 8 reg 0"});
	ExpectWait(2000);

	// A refused queue is retried by LteCheckStatus
	s_Inits = 0;
	s_QueRefused = true;
	Fire();
	assert(s_Work.empty());
	LteCheckStatus();
	assert(s_Work.empty());
	s_QueRefused = false;
	LteCheckStatus();
	ExpectRestart();
	LteCheckStatus();
	assert(s_Work.empty() && s_Inits == 1);
}

// The application keeps the restart in its hands when it starts the modem
// itself, from the fault event or during the wait
static void TestAppRestart()
{
	Start(true);
	s_InitFromFault = true;
	Fault();
	Expect({"evt 8 reg 0", "init"});
	assert(s_TrigHandler == nullptr && s_Work.empty() && s_Inits == 1);

	Start(true);
	Fault();
	Expect({"evt 8 reg 0"});
	ExpectWait(2000);
	assert(LteInit(&s_Cfg));
	Expect({"init"});
	Fire();
	LteCheckStatus();
	assert(s_Work.empty() && s_Inits == 1);

	// Queued, then the application started it first
	Start(true);
	Fault();
	Expect({"evt 8 reg 0"});
	Fire();
	assert(LteInit(&s_Cfg));
	Expect({"init"});
	Work();
	assert(s_Trace.empty() && s_Inits == 1);
}

// Without a timer the restart is queued at once
static void TestRestartNoTimer()
{
	Start(false);
	Fault();
	Expect({"evt 8 reg 0"});
	assert(s_TrigHandler == nullptr);
	ExpectRestart();
	assert(s_Work.empty());
}

static void ExpectSignalLog(const char *pText)
{
#ifndef LTE_TEST_NO_LOG
	if (pText != nullptr)
	{
		assert(s_Log.size() == 1);
		assert(s_Log[0].find(pText) != std::string::npos);
	}
	else
	{
		assert(s_Log.empty());
	}
#else
	(void)pText;
	assert(s_Log.empty());
#endif
	s_Log.clear();
}

// A measurement can become unavailable after RRC release, then return on a
// later query. The core uses the modem response, not a cached signal or RRC
// state. Each call sends exactly one command and failures leave outputs alone.
static void TestSignal()
{
	const struct {
		int Result;
		const char *pResponse;
		const char *pLog;
	} failures[] = {
		{ 1, "ERROR\r\n", "AT+CESQ failed (1), response: ERROR" },
		{ -11, nullptr, "AT+CESQ failed (-11), response:" },
		{ 0, "OK\r\n", "missing +CESQ response: OK" },
		{ 0, "+CESQ: 99,99,255,255,31\r\nOK\r\n", "incomplete +CESQ response (5 fields)" },
		{ -7, "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx",
			"AT+CESQ failed (-7), response: x" },
	};
	int rsrp;
	int rsrq;
	unsigned calls;
	size_t i;

	Start();
	Urc("+CEREG: 5,\"0A0B\",\"01020304\",7");
	Urc("+CSCON: 1");
	s_AtResult = 0;
	s_AtResponse = "\r\n+CESQ: 99,99,255,255,31,19\r\nOK\r\n";
	assert(LteGetSignal(&rsrp, nullptr));
	assert(rsrp == -121 && s_AtCalls == 1);
	ExpectSignalLog(nullptr);

	Urc("+CSCON: 0");
	s_AtResponse = "+CESQ: 99,99,255,255,255,255\r\nOK\r\n";
	rsrp = -777;
	rsrq = -888;
	assert(!LteGetSignal(&rsrp, &rsrq));
	assert(rsrp == -777 && rsrq == -888 && s_AtCalls == 2);
	ExpectSignalLog("measurement unavailable (CESQ rsrp=255 rsrq=255, RRC idle)");

	// RRC idle alone does not make an available measurement invalid.
	s_AtResponse = "+CESQ: 99,99,255,255,31,37\r\nOK\r\n";
	assert(LteGetSignal(&rsrp, &rsrq));
	assert(rsrp == -103 && rsrq == -4 && s_AtCalls == 3);
	ExpectSignalLog(nullptr);

	// RSRQ is optional. Its unknown value must not hide a usable RSRP.
	s_AtResponse = "+CESQ: 99,99,255,255,255,19\r\nOK\r\n";
	assert(LteGetSignal(&rsrp, nullptr));
	assert(rsrp == -121 && s_AtCalls == 4);
	ExpectSignalLog(nullptr);
	assert(!LteGetSignal(&rsrp, &rsrq));
	assert(rsrp == -121 && rsrq == -4 && s_AtCalls == 5);
	ExpectSignalLog("measurement unavailable (CESQ rsrp=19 rsrq=255, RRC idle)");

	for (i = 0; i < sizeof(failures) / sizeof(failures[0]); i++)
	{
		s_AtResult = failures[i].Result;
		s_AtResponse = failures[i].pResponse;
		calls = s_AtCalls;
		rsrp = -777;
		rsrq = -888;
		assert(!LteGetSignal(&rsrp, &rsrq));
		assert(rsrp == -777 && rsrq == -888 && s_AtCalls == calls + 1);
		ExpectSignalLog(failures[i].pLog);
	}
	calls = s_AtCalls;
	assert(!LteGetSignal(nullptr, nullptr));
	assert(s_AtCalls == calls);
	ExpectSignalLog(nullptr);

	// An earlier command error does not prevent the next measurement.
	s_AtResult = 0;
	s_AtResponse = "+CESQ: 99,99,255,255,31,19\r\nOK\r\n";
	assert(LteGetSignal(&rsrp, nullptr));
	assert(rsrp == -121 && s_AtCalls == calls + 1);
	ExpectSignalLog(nullptr);
	puts("LTE signal: available/unavailable/recovery, command errors and diagnostics PASS");
}

int main()
{
	TestNetDown();
	TestRestart();
	TestAppRestart();
	TestRestartNoTimer();
	TestSignal();
#ifdef LTE_TEST_NO_SOCKETS
	puts("LTE core without sockets: network loss, fault events and modem restart PASS");
#else
	puts("LTE core: sockets end at network loss and fault before the events, modem restart PASS");
#endif
	return 0;
}
