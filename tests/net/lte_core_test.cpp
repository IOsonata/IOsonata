/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Actual generic LTE subsystem (src/lte/lte.cpp) with a scripted modem port.
 * No modem, radio or cellular network is used: URCs and faults are fed the way
 * the port reports them, and the queued LTE work is run by the test.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include <vector>
#include "app_evt_handler.h"
#include "lte/lte.h"

static std::vector<std::string> s_Trace;
static LteEvtQueHandler_t s_Work;

static void Event(LTE_EVT Evt, const LteStatus_t * const pStatus)
{
	char line[48];

	snprintf(line, sizeof(line), "evt %d reg %d", (int)Evt, (int)pStatus->RegStat);
	s_Trace.push_back(line);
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
	assert(s_Work == nullptr || s_Work == Handler);
	s_Work = Handler;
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
	(void)pCmd;
	(void)pResp;
	(void)RespLen;
	return -1;
}

// Run the queued LTE work, as the event queue or the LTE thread does
static void Work()
{
	LteEvtQueHandler_t work = s_Work;

	assert(work != nullptr);
	s_Work = nullptr;
	work(0, nullptr);
}

static void Urc(const char *pUrc)
{
	LteUrcPut(pUrc);
	Work();
}

static void Start()
{
	LteCfg_t cfg = {};

	cfg.Rat = LTE_RAT_LTEM;
	cfg.EvtHandler = Event;
	assert(LteCoreInit(&cfg));
	s_Trace.clear();
	s_Work = nullptr;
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

int main()
{
	TestNetDown();
#ifdef LTE_TEST_NO_SOCKETS
	puts("LTE core without sockets: network loss and fault events PASS");
#else
	puts("LTE core: sockets end at network loss and fault, before the events PASS");
#endif
	return 0;
}
