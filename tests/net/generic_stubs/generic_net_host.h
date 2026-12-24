/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Host substitutes of the library for the tests of mqtt_generic.cpp and
 * coap_generic.cpp: time, timers, event queue, console, log, socket readiness
 * and the network board.h picks (LTE, Ethernet or Wi-Fi). Included once,
 * after the example source. The test defines SockIntrfInit, SockIntrfClose
 * and TestRng(). No hardware, radio or network is used.
 */
#ifndef __GENERIC_NET_HOST_H__
#define __GENERIC_NET_HOST_H__

#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <map>
#include <string>
#include <utility>

struct TestTrigger
{
	TimerTrigEvtHandler_t Handler;
	uint64_t Period;
	TIMER_TRIG_TYPE Type;
	bool Active;
};

static uint32_t s_TestNow;
static bool s_TestInterrupt;
static bool s_TestReady;
static std::string s_TestLog;
// Network operations in their order, for the sequence checks
static std::string s_TestTrace;
static std::string s_TestConsoleInput;
static int s_TestTriggers = 2;
static bool s_TestTimerWorks = true;
static bool s_TestTriggerWorks = true;
static bool s_TestQueueWorks = true;
static unsigned s_TestQueues;
static unsigned s_TestTimerInits;
static AppEvtHandler_t s_TestQueued;
static std::map<std::pair<TimerDev_t *, int>, TestTrigger> s_TestTrig;
static std::map<TimerDev_t *, TimerCfg_t> s_TestTimerCfg;
static bool s_TestNetWorks = true;
static unsigned s_TestNetInits;
static uint32_t s_TestNetDuration;
#ifdef LTE_DEMO_RAT
static LteEvtHandler_t s_TestLteEvent;
static LteCfg_t s_TestLteCfg;
static bool s_TestRadio;
static bool s_TestDisconnectWorks = true;
static bool s_TestConnectWorks = true;
static unsigned s_TestDisconnects;
static unsigned s_TestConnects;
static bool s_TestCaStored;
static bool s_TestCaWriteWorks = true;
static bool s_TestCaCheckWorks = true;
static unsigned s_TestCaQueries;
static unsigned s_TestCaWrites;
#else
static bool s_TestIpWorks = true;
static unsigned s_TestIpInits;
static IpCfg_t s_TestIpCfg;
static NetIntrfDev_t *s_TestIpIntrf;
static TimerDev_t *s_TestIpTimer;
#endif

static void TestTrace(const char *pStep)
{
	s_TestTrace += pStep;
	s_TestTrace += ';';
}

static uint64_t TestTicks(TimerDev_t *)
{
	return s_TestNow;
}

static uint64_t TestEnableTrigger(TimerDev_t *pTimer, int TrigNo, uint64_t Period,
	TIMER_TRIG_TYPE Type, TimerTrigEvtHandler_t Handler, void *)
{
	assert(!s_TestInterrupt);
	if (!s_TestTriggerWorks || TrigNo < 0 || TrigNo >= s_TestTriggers)
	{
		return 0;
	}
	s_TestTrig[{pTimer, TrigNo}] = {Handler, Period, Type, true};
	return Period;
}

static int TestMaxTrigger(TimerDev_t *)
{
	return s_TestTriggers;
}

static int TestFindTrigger(TimerDev_t *pTimer)
{
	for (int i = 0; i < s_TestTriggers; i++)
	{
		auto trig = s_TestTrig.find({pTimer, i});

		if (trig == s_TestTrig.end() || !trig->second.Active)
		{
			return i;
		}
	}
	return -1;
}

static void TestDisableTrigger(TimerDev_t *pTimer, int TrigNo)
{
	s_TestTrig[{pTimer, TrigNo}].Active = false;
}

// The trigger of the 20 ms pump, nullptr when none runs
static TestTrigger *TestPumpTrigger(TimerDev_t **ppTimer = nullptr, int *pTrigNo = nullptr)
{
	TestTrigger *found = nullptr;

	for (auto &trig : s_TestTrig)
	{
		if (trig.second.Active && trig.second.Period == 20000000U)
		{
			assert(!found);
			found = &trig.second;
			if (ppTimer)
			{
				*ppTimer = trig.first.first;
			}
			if (pTrigNo)
			{
				*pTrigNo = trig.first.second;
			}
		}
	}
	return found;
}

// A pump tick, from the timer interrupt: it only queues the pump
static void TestTick()
{
	TimerDev_t *timer;
	int trigno;
	TestTrigger *trig = TestPumpTrigger(&timer, &trigno);

	assert(trig && trig->Handler && trig->Type == TIMER_TRIG_TYPE_CONTINUOUS);
	s_TestInterrupt = true;
	trig->Handler(timer, trigno, nullptr);
	s_TestInterrupt = false;
}

// The main loop runs the queued work
static void TestDispatch()
{
	AppEvtHandler_t handler = s_TestQueued;

	assert(handler);
	s_TestQueued = nullptr;
	handler(0, nullptr);
}

static void TestPumpAt(uint32_t Now)
{
	s_TestNow = Now;
	TestTick();
	TestDispatch();
}

static void TestHostReset()
{
	s_TestInterrupt = false;
	s_TestReady = false;
	s_TestLog.clear();
	s_TestTrace.clear();
	s_TestConsoleInput.clear();
	s_TestTriggers = 2;
	s_TestTimerWorks = s_TestTriggerWorks = s_TestQueueWorks = s_TestNetWorks = true;
	s_TestQueues = s_TestTimerInits = s_TestNetInits = 0;
	s_TestNetDuration = 0;
	s_TestQueued = nullptr;
	s_TestTrig.clear();
	s_TestTimerCfg.clear();
#ifdef LTE_DEMO_RAT
	s_TestLteEvent = nullptr;
	s_TestRadio = false;
	s_TestDisconnectWorks = s_TestConnectWorks = s_TestCaWriteWorks = s_TestCaCheckWorks = true;
	s_TestDisconnects = s_TestConnects = s_TestCaQueries = s_TestCaWrites = 0;
	s_TestCaStored = false;
#else
	s_TestIpWorks = true;
	s_TestIpInits = 0;
	s_TestIpIntrf = nullptr;
	s_TestIpTimer = nullptr;
#endif
}

extern "C"
{
bool AppEvtHandlerInit(uint8_t *pMem, size_t Len)
{
	assert(pMem && Len >= APPEVT_HANDLER_QUE_MEMSIZE(16));
	return true;
}

bool AppEvtHandlerQue(uint32_t, void *, AppEvtHandler_t Handler)
{
	s_TestQueues++;
	if (!s_TestQueueWorks)
	{
		return false;
	}
	assert(!s_TestQueued);
	s_TestQueued = Handler;
	return true;
}

void AppRun(void)
{
}

bool TimerInit(TimerDev_t *pTimer, const TimerCfg_t *pCfg)
{
	assert(!s_TestInterrupt && pCfg->IntPrio == IRQ_PRIO_LOW && !pCfg->EvtHandler);
	s_TestTimerInits++;
	s_TestTimerCfg[pTimer] = *pCfg;
	pTimer->Freq = 1000;
	pTimer->GetTickCount = TestTicks;
	pTimer->EnableTrigger = TestEnableTrigger;
	pTimer->GetMaxTrigger = TestMaxTrigger;
	pTimer->FindAvailTrigger = TestFindTrigger;
	pTimer->DisableTrigger = TestDisableTrigger;
	return s_TestTimerWorks;
}

static bool TestConsoleStart(DevIntrf_t *, uint32_t)
{
	return true;
}

static void TestConsoleStop(DevIntrf_t *)
{
}

static int TestConsoleRead(DevIntrf_t *, uint8_t *pData, int Len)
{
	assert(!s_TestInterrupt && pData && Len == 1);
	if (s_TestConsoleInput.empty())
	{
		return 0;
	}
	*pData = (uint8_t)s_TestConsoleInput.front();
	s_TestConsoleInput.erase(0, 1);
	return 1;
}

bool UARTInit(UARTDev_t *pDev, const UARTCfg_t *pCfg)
{
	assert(pCfg->DevNo == UART_DEVNO && pCfg->Rate == 1000000 && pCfg->IntPrio == IRQ_PRIO_LOW);
	assert(pCfg->DataBits == 8 && pCfg->StopBits == 1 && pCfg->bIntMode && !pCfg->bDMAMode);
	assert(pCfg->TxMemSize == CFIFO_MEMSIZE(1024) && pCfg->pTxMem && pCfg->NbIOPins >= 2);
	pDev->DevIntrf.StartRx = TestConsoleStart;
	pDev->DevIntrf.StopRx = TestConsoleStop;
	pDev->DevIntrf.RxData = TestConsoleRead;
	pDev->DevIntrf.EnCnt = 1;
	pDev->DevIntrf.MaxRetry = 99;
	atomic_flag_clear(&pDev->DevIntrf.bBusy);
	return true;
}

void UARTSetCtrlLineState(UARTDev_t *, uint32_t)
{
}

int CFifoAvail(hCFifo_t)
{
	return 0;
}

SysLog_t *SysLogGet(void)
{
	return nullptr;
}

bool SysLogInit(SysLog_t *, const SysLogCfg_t *, DevIntrf_t *, uint32_t, TimerDev_t *, uint32_t)
{
	return true;
}

int SysLogPrintf(SysLog_t *, const char *pFormat, ...)
{
	char line[256];
	va_list args;
	int length;

	assert(!s_TestInterrupt);
	va_start(args, pFormat);
	length = vsnprintf(line, sizeof(line), pFormat, args);
	va_end(args);
	assert(length >= 0 && (size_t)length < sizeof(line));
	s_TestLog += line;
	return length;
}

bool SockIntrfReady(void)
{
	assert(!s_TestInterrupt);
	return s_TestReady;
}

#ifdef LTE_DEMO_RAT
bool LteInit(const LteCfg_t *pCfg)
{
	assert(!s_TestInterrupt && pCfg->pTimer && pCfg->TimerTrigNo == 0 && pCfg->EvtHandler);
	assert(pCfg->Rat == LTE_DEMO_RAT && pCfg->RatPref == LTE_DEMO_RAT_PREF);
	assert(pCfg->IntPrio == IRQ_PRIO_LOW && !pCfg->bPsm && !pCfg->bRai && !pCfg->EdrxCycle);
	// LteCfg_t is packed: the timer pointer is copied before it is used as a key
	TimerDev_t *timer = pCfg->pTimer;

	assert(s_TestTimerCfg.count(timer) && s_TestTimerCfg[timer].DevNo == LTE_TIMER_DEVNO);
	assert(s_TestTimerCfg[timer].Freq == 0);
	TestTrace("lte");
	s_TestLteCfg = *pCfg;
	s_TestLteEvent = pCfg->EvtHandler;
	s_TestNetInits++;
	s_TestNow += s_TestNetDuration;
	s_TestRadio = s_TestNetWorks;
	return s_TestNetWorks;
}

bool LteGetInfo(LTE_INFO Info, char *pBuf, int BufLen)
{
	assert(Info == LTE_INFO_FWVER && pBuf && BufLen > 8);
	strcpy(pBuf, "test-fw");
	return true;
}

bool LteDisconnect(void)
{
	assert(!s_TestInterrupt && s_TestRadio);
	TestTrace("off");
	s_TestDisconnects++;
	s_TestNow += 150U;
	if (!s_TestDisconnectWorks)
	{
		return false;
	}
	s_TestRadio = false;
	return true;
}

bool LteConnect(void)
{
	assert(!s_TestInterrupt && !s_TestRadio);
	TestTrace("on");
	s_TestConnects++;
	s_TestNow += 250U;
	s_TestRadio = s_TestConnectWorks;
	return s_TestConnectWorks;
}

bool SockIntrfCredExists(int Tag, SOCKINTRF_CRED Type)
{
	assert(!s_TestInterrupt && !s_TestRadio && Type == SOCKINTRF_CRED_CA_CERT);
	(void)Tag;
	TestTrace("query");
	s_TestCaQueries++;
	return s_TestCaStored && s_TestCaCheckWorks;
}

bool SockIntrfCredWrite(int Tag, SOCKINTRF_CRED Type, const char *pData)
{
	assert(!s_TestInterrupt && !s_TestRadio && Type == SOCKINTRF_CRED_CA_CERT);
	assert(pData && pData[0]);
	(void)Tag;
	TestTrace("write");
	s_TestCaWrites++;
	if (s_TestCaWriteWorks)
	{
		s_TestCaStored = true;
	}
	return s_TestCaWriteWorks;
}

bool SockIntrfCredDelete(int, SOCKINTRF_CRED)
{
	assert(false && "The example must not delete credentials");
	return false;
}
#else
static void TestNetOff(DevIntrf_t *)
{
	assert(!s_TestInterrupt);
	TestTrace("net off");
}

// The interface of the board brings its link up by itself
static bool TestNetInit(NetIntrfDev_t *pDev)
{
	assert(!s_TestInterrupt);
	TestTrace("net");
	s_TestNetInits++;
	s_TestNow += s_TestNetDuration;
	pDev->DevIntrf.PowerOff = TestNetOff;
	return s_TestNetWorks;
}

#ifdef WIFI_DEVNO
bool WifiInit(WifiDev_t *pDev, const WifiCfg_t *pCfg)
{
	// The station joins the access point of wifi_config.h itself
	assert(pCfg->DevNo == WIFI_DEVNO && strcmp(pCfg->Country, WIFI_DEMO_COUNTRY) == 0);
	assert(strcmp(pCfg->Network.Ssid, WIFI_DEMO_SSID) == 0);
	assert(strcmp(pCfg->Network.Password, WIFI_DEMO_PASSWORD) == 0);
	assert(pCfg->Network.Security == WIFI_SECURITY_WPA2_PSK && !pCfg->Network.bBssid);
	return TestNetInit(pDev);
}

bool WifiClose(WifiDev_t *)
{
	return true;
}
#else
bool EthernetInit(EthernetDev_t *pDev, const EthernetCfg_t *pCfg)
{
	static const IOPinCfg_t pins[] = ETHERNET_PINS;
	static const uint8_t mac[] = ETHERNET_MAC_ADDR;

	assert(pCfg->DevNo == 0 && pCfg->NbIOPins == sizeof(pins) / sizeof(pins[0]));
	assert(memcmp(pCfg->MacAddr, mac, sizeof(mac)) == 0 && pCfg->PhyAddr == ETHERNET_PHY_ADDR);
	assert(pCfg->IntPrio == IRQ_PRIO_LOW && pCfg->bIntEn);
	return TestNetInit(pDev);
}

void EthernetClose(EthernetDev_t *)
{
}
#endif

bool IpInit(const IpCfg_t *pCfg, NetIntrfDev_t *pIntrf, TimerDev_t *pTimer, int TrigNo)
{
	assert(!s_TestInterrupt && pCfg && pIntrf && pTimer && TrigNo == 0);
	assert(s_TestTimerCfg.count(pTimer) && s_TestTimerCfg[pTimer].DevNo == IP_TIMER_DEVNO);
	assert(s_TestTimerCfg[pTimer].Freq == 100000);
	TestTrace("ip");
	s_TestIpInits++;
	s_TestIpCfg = *pCfg;
	s_TestIpIntrf = pIntrf;
	s_TestIpTimer = pTimer;
	return s_TestIpWorks;
}

bool IpAddress(uint8_t Addr[4])
{
	static const uint8_t addr[] = {192, 0, 2, 20};

	memcpy(Addr, addr, sizeof(addr));
	return s_TestReady;
}
#endif
}

#endif // __GENERIC_NET_HOST_H__
