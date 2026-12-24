/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Network start, pump, readiness, modem TLS provisioning, LTE radio-off test
 * and native TLS console time of the actual generic examples, with host
 * substitutes of the library (generic_net_host.h). The socket peer answers as
 * an MQTT broker. Built per network (generic_stubs/board.h) and per example;
 * one scenario per run. No hardware, radio or network is used.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <deque>
#include <string>
#include <vector>
#define main ExampleMain
#ifdef GENERIC_TEST_COAP
#include "../../exemples/net/coap_generic.cpp"
#else
#include "../../exemples/net/mqtt_generic.cpp"
#endif
#undef main
#include "generic_net_host.h"

class TestRngEngine : public RngEngine
{
public:
	uint8_t Draw = 0;

	bool Enable() override
	{
		return true;
	}
	void Disable() override
	{
	}
	void Reset() override
	{
	}
	CRYPTO_STATUS Random(uint8_t *pData, size_t Len) override
	{
		memset(pData, ++Draw, Len);
		return CRYPTO_STATUS_OK;
	}
};

static TestRngEngine s_TestRng;
static std::deque<uint8_t> s_PeerIn;
static std::vector<uint8_t> s_PeerOut;
static SockIntrfCfg_t s_TestSockCfg;
static unsigned s_TestOpens;
static unsigned s_TestCloses;
static unsigned s_TestWrites;
static bool s_TestOpenWorks = true;
static bool s_TestOpen;

RngEngine *TestRng()
{
	return &s_TestRng;
}

static bool PeerStart(DevIntrf_t *, uint32_t)
{
	return s_TestOpen;
}

static void PeerStop(DevIntrf_t *)
{
}

static int PeerRead(DevIntrf_t *, uint8_t *pData, int Len)
{
	int n = 0;

	assert(!s_TestInterrupt);
	while (n < Len && !s_PeerIn.empty())
	{
		pData[n++] = s_PeerIn.front();
		s_PeerIn.pop_front();
	}
	return n;
}

#ifndef GENERIC_TEST_COAP
static uint16_t s_PeerId = 0x7000;

static void PeerSend(const std::vector<uint8_t> &Bytes)
{
	s_PeerIn.insert(s_PeerIn.end(), Bytes.begin(), Bytes.end());
}

// The peer answers as an MQTT broker: CONNACK, SUBACK granting QoS 1,
// PUBACK and the echo of each publication, PINGRESP
static void Broker()
{
	while (s_PeerOut.size() >= 2)
	{
		size_t len = 0;
		size_t factor = 1;
		size_t i = 1;

		while (i < s_PeerOut.size() && i < 5)
		{
			len += (s_PeerOut[i] & 127U) * factor;
			factor *= 128U;
			if (!(s_PeerOut[i++] & 128U))
			{
				break;
			}
		}
		if (s_PeerOut.size() < i + len)
		{
			return;
		}
		std::vector<uint8_t> body(s_PeerOut.begin() + i, s_PeerOut.begin() + i + len);
		uint8_t type = s_PeerOut[0];

		s_PeerOut.erase(s_PeerOut.begin(), s_PeerOut.begin() + i + len);
		if (type == 0x10)
		{
			PeerSend({0x20, 2, 0, 0});
		}
		else if (type == 0x82)
		{
			PeerSend({0x90, 3, body[0], body[1], 1});
		}
		else if (type == 0x32)
		{
			size_t topic = 2U + (size_t)(body[0] << 8 | body[1]);
			std::vector<uint8_t> echo = {0x32, (uint8_t)body.size()};

			assert(body.size() < 128U);
			PeerSend({0x40, 2, body[topic], body[topic + 1U]});
			body[topic] = (uint8_t)(s_PeerId >> 8);
			body[topic + 1U] = (uint8_t)s_PeerId++;
			echo.insert(echo.end(), body.begin(), body.end());
			PeerSend(echo);
		}
		else if (type == 0xc0)
		{
			PeerSend({0xd0, 0});
		}
	}
}
#endif

static int PeerWrite(DevIntrf_t *, const uint8_t *pData, int Len)
{
	assert(!s_TestInterrupt && s_TestOpen);
	s_TestWrites++;
	s_PeerOut.insert(s_PeerOut.end(), pData, pData + Len);
#ifndef GENERIC_TEST_COAP
	Broker();
#else
	s_PeerOut.clear();
#endif
	return Len;
}

static void PeerAttach(DevIntrf_t *pDev)
{
	pDev->pDevData = &s_PeerIn;
	pDev->StartRx = pDev->StartTx = PeerStart;
	pDev->StopRx = pDev->StopTx = PeerStop;
	pDev->RxData = PeerRead;
	pDev->TxData = PeerWrite;
	pDev->EnCnt = 1;
	pDev->MaxRetry = 99;
	atomic_flag_clear(&pDev->bBusy);
}

extern "C"
{
bool SockIntrfInit(SockIntrfDev_t *pDev, const SockIntrfCfg_t *pCfg)
{
	assert(!s_TestInterrupt && pDev == (SockIntrfDev_t *)s_Socket && s_TestReady && !s_TestOpen);
	s_TestSockCfg = *pCfg;
	s_TestOpens++;
	s_TestNow += 900U;
	PeerAttach(&pDev->DevIntrf);
	s_PeerIn.clear();
	s_PeerOut.clear();
	pDev->Hdl = 5;
	s_TestOpen = pDev->bConnected = s_TestOpenWorks;
	return s_TestOpenWorks;
}

void SockIntrfClose(SockIntrfDev_t *pDev)
{
	assert(!s_TestInterrupt);
	if (pDev->Hdl >= 0)
	{
		s_TestCloses++;
		s_TestNow += 500U;
	}
	pDev->Hdl = -1;
	s_TestOpen = pDev->bConnected = false;
}
}

#ifdef MQTT_DEMO_TLS_SERVER_NAME
static const uint8_t s_TestCaDer[] = {0x30, 0x00};
const X509Cert_t g_NetDemoTlsTrustAnchors[] = {{s_TestCaDer, sizeof(s_TestCaDer)}};
#ifdef GENERIC_TEST_NO_CA
const uint32_t g_NetDemoTlsTrustAnchorCount = 0;
#else
const uint32_t g_NetDemoTlsTrustAnchorCount = 1;
#endif
static bool s_TestTlsInitWorks = true;
static bool s_TestTlsReady;
static bool s_TestTlsFailure;
static uint64_t s_TestTlsTime;
static unsigned s_TestTlsInits;
static unsigned s_TestTlsProcesses;

// A scripted TLS layer passing the bytes through. Peer verification and the
// crypto are tested by run_tls_cert.py.
extern "C"
{
bool TlsInit(TlsDev_t *pDev, const TlsCfg_t *pCfg, DevIntrf_t *pTransport, uint32_t Now)
{
	assert(!s_TestInterrupt && pDev && pCfg && pTransport && Now == s_TestNow);
	assert(!pCfg->pPsk && !pCfg->PskLen && !pCfg->pIdentity && !pCfg->IdentityLen);
	assert(pCfg->pHash && pCfg->pMac && pCfg->pAead && pCfg->pRng && pCfg->pKeyAgree);
	assert(pCfg->pCert && pCfg->pCert->pSign && pCfg->pCert->TrustAnchorCount == 1U);
	assert(pCfg->pCert->pTrustAnchors == g_NetDemoTlsTrustAnchors);
	assert(pCfg->pCert->pHandshakeBuffer && pCfg->pCert->HandshakeBufferSize == 8192U);
	assert(pCfg->pCert->pTranscriptBuffer && pCfg->pCert->TranscriptBufferSize == 12288U);
	assert(strcmp(pCfg->pServerName, "server.example") == 0 && pCfg->Timeout == 30000U);
	assert(pTransport == (DevIntrf_t *)s_Socket && pTransport->MaxRetry == 0 && s_TestOpen);
	s_TestTlsInits++;
	s_TestTlsTime = pCfg->pCert->UnixTime;
	PeerAttach(&pDev->DevIntrf);
	pDev->DevIntrf.MaxRetry = 0;
	pDev->pTransport = pTransport;
	pDev->State = s_TestTlsInitWorks ? TLS_SERVER_HELLO : TLS_FAILED;
	pDev->Error = s_TestTlsInitWorks ? TLS_ERROR_NONE : TLS_ERROR_CONFIG;
	pDev->CertificateError = X509_STATUS_OK;
	return s_TestTlsInitWorks;
}

TLS_STATE TlsProcess(TlsDev_t *pDev, uint32_t Now, bool bTransportOpen)
{
	assert(!s_TestInterrupt && pDev && Now == s_TestNow);
	s_TestTlsProcesses++;
	if (!bTransportOpen || s_TestTlsFailure)
	{
		pDev->State = TLS_FAILED;
		pDev->Error = bTransportOpen ? TLS_ERROR_CERTIFICATE : TLS_ERROR_TRANSPORT;
		pDev->CertificateError = bTransportOpen ? X509_STATUS_TIME : X509_STATUS_OK;
	}
	else if (s_TestTlsReady)
	{
		pDev->State = TLS_READY;
	}
	return pDev->State;
}

void TlsReset(TlsDev_t *pDev)
{
	pDev->State = TLS_IDLE;
	pDev->Error = TLS_ERROR_NONE;
	pDev->CertificateError = X509_STATUS_OK;
	pDev->pTransport = nullptr;
}

bool TlsClose(TlsDev_t *)
{
	return false;
}
}
#endif

static bool Logged(const char *pText)
{
	return s_TestLog.find(pText) != std::string::npos;
}

#ifndef GENERIC_TEST_COAP
// Pump passes from Now, time moving on with what the passes take
static void Pumps(uint32_t Now, unsigned Count)
{
	s_TestNow = Now;
	while (Count--)
	{
		TestPumpAt(s_TestNow);
	}
}
#endif

// LteDisconnect and LteConnect calls of the CA provisioning at the start
#ifdef MQTT_DEMO_TLS_SEC_TAG
#define TEST_PROVISION_RADIO	1U
#else
#define TEST_PROVISION_RADIO	0U
#endif

static void Start()
{
	TestHostReset();
#ifdef GENERIC_TEST_WIFI
	// The ESP32 timers have one trigger
	s_TestTriggers = 1;
#endif
	s_TestNow = 0xfffff000U;
	s_TestNetDuration = 700U;
}

static void ExpectStarted(const char *pTrace)
{
	TimerDev_t *timer = nullptr;
	int trigno = -1;

	assert(s_TestTrace == pTrace);
	assert(Logged("Waiting for the network") && TestPumpTrigger(&timer, &trigno));
#if defined(MQTT_DEMO_PUMP_TIMER_DEVNO) || defined(COAP_DEMO_PUMP_TIMER_DEVNO)
	assert(timer != &s_Timer && trigno == 0);
#else
	assert(timer == &s_Timer && trigno == 1);
#endif
#ifdef LTE_DEMO_RAT
	assert(Logged("Modem firmware test-fw") && Logged("Attaching"));
#else
	assert(s_TestIpInits == 1 && s_TestIpCfg.bDhcp && s_TestIpTimer == &s_Timer);
	assert(s_TestIpIntrf == (NetIntrfDev_t *)s_Net);
	assert(Logged((std::string(s_NetName) + " started, waiting for IPv4").c_str()));
#endif
}

static void ExpectStopped(const char *pTrace, const char *pReason)
{
	assert(s_TestTrace == pTrace && !TestPumpTrigger() && Logged(pReason));
#ifdef GENERIC_TEST_COAP
	assert(Logged("CoAP not started"));
#else
	assert(Logged("MQTT not started"));
#endif
}

#ifdef LTE_DEMO_RAT
static const char s_StartTrace[] =
#ifdef MQTT_DEMO_TLS_SEC_TAG
	"lte;off;query;on;";
#else
	"lte;";
#endif
#else
static const char s_StartTrace[] = "net;ip;";
#endif

// The connection opens once the network is ready
static void ExpectOpen()
{
	assert(s_TestOpens >= 1 && ((DevIntrf_t *)s_Socket)->MaxRetry == 0);
	assert(s_TestSockCfg.LocalPort == 0 && !s_TestSockCfg.EvtCB);
#ifdef LTE_DEMO_RAT
	assert(s_TestSockCfg.Timeout == 100U);
#else
	assert(s_TestSockCfg.Timeout == 10000U);
#endif
#if defined(GENERIC_TEST_COAP)
	assert(s_TestSockCfg.Proto == SOCKINTRF_PROTO_UDP && s_TestSockCfg.SecTag == -1);
#elif defined(MQTT_DEMO_TLS_SEC_TAG)
	assert(s_TestSockCfg.Proto == SOCKINTRF_PROTO_TLS && s_TestSockCfg.SecTag == MQTT_DEMO_TLS_SEC_TAG);
	assert(s_TestSockCfg.bPeerVerify);
#else
	assert(s_TestSockCfg.Proto == SOCKINTRF_PROTO_TCP && s_TestSockCfg.SecTag == -1);
	assert(!s_TestSockCfg.bPeerVerify);
#endif
}

// Start, pump, readiness, network loss and return
static void ScenarioStart()
{
	unsigned queues;
	uint32_t now;

	Start();
#ifdef MQTT_DEMO_TLS_SEC_TAG
	s_TestCaStored = true;
#endif
	assert(ExampleMain() == 0);
	ExpectStarted(s_StartTrace);

	// A tick only queues the pump; ticks are coalesced while it is queued
	queues = s_TestQueues;
	TestTick();
	assert(s_TestQueues == queues + 1 && s_TestQueued == Pump);
	TestTick();
	assert(s_TestQueues == queues + 1);
	TestDispatch();
	assert(s_TestOpens == 0 && !s_pIntrf);
	// A full queue is retried at the next tick
	s_TestQueueWorks = false;
	TestTick();
	assert(s_TestQueues == queues + 2 && !s_TestQueued);
	s_TestQueueWorks = true;
	TestTick();
	assert(s_TestQueued == Pump);
	TestDispatch();

	s_TestReady = true;
	now = s_TestNow;
	TestPumpAt(now);
#ifdef LTE_DEMO_RAT
	assert(Logged("Network ready"));
#else
	assert(Logged((std::string(s_NetName) + " IPv4 192.0.2.20").c_str()));
#endif
	assert(s_TestOpens == 1 && s_pIntrf == &s_Socket);
	ExpectOpen();
#ifndef GENERIC_TEST_COAP
	Pumps(s_TestNow, 16);
	assert(Logged("MQTT subscribed") && Logged("MQTT QoS 1 echo checked 1"));
#endif

	s_TestReady = false;
	TestPumpAt(s_TestNow);
	assert(Logged("Network down") && s_TestCloses == 1 && !s_pIntrf);
#ifdef LTE_DEMO_RAT
	LteStatus_t status = {};

	status.RegStat = LTE_REG_SEARCHING;
	s_TestLteEvent(LTE_EVT_UNREGISTERED, &status);
	assert(Logged("Unregistered, state 2"));
	status.RegStat = LTE_REG_NONE;
	s_TestLteEvent(LTE_EVT_MODEM_FAULT, &status);
	// The LTE subsystem restarts the modem, the example does not
	assert(Logged("Modem fault, restarting") && s_TestNetInits == 1);
	status.RegStat = LTE_REG_ROAMING;
	s_TestLteEvent(LTE_EVT_REGISTERED, &status);
	assert(Logged("Registered roaming, LTE-M"));
#endif
	s_TestReady = true;
	now = s_TestNow;
#ifdef GENERIC_TEST_COAP
	TestPumpAt(now + COAP_DEMO_RECOVERY_MS - 1U);
	assert(s_TestOpens == 1);
	TestPumpAt(now + COAP_DEMO_RECOVERY_MS);
#else
	TestPumpAt(now + MQTT_DEMO_RESTART_MS - 1U);
	assert(s_TestOpens == 1);
	TestPumpAt(now + MQTT_DEMO_RESTART_MS);
	Pumps(s_TestNow, 16);
	assert(Logged("MQTT QoS 1 echo checked 2, failures=1"));
#endif
	assert(s_TestOpens == 2 && s_pIntrf == &s_Socket);
	puts("Generic setup: network start, pump queue and coalescing, readiness, loss and return PASS");
}

// A network that does not start stops the example before the pump
static void ScenarioNetFailure()
{
	Start();
	s_TestNetWorks = false;
	assert(ExampleMain() == 0);
#ifdef LTE_DEMO_RAT
	ExpectStopped("lte;", "LTE initialization failed");
#else
	ExpectStopped("net;", "Network interface initialization failed");
	Start();
	s_TestIpWorks = false;
	assert(ExampleMain() == 0);
	ExpectStopped("net;ip;", "IP initialization failed");
#endif
	puts("Generic setup: failed network start stops before the pump PASS");
}

#ifdef MQTT_DEMO_TLS_SEC_TAG
// The modem takes the CA with the radio off, before the attach
static void ScenarioModemTls(const std::string &Name)
{
	const char *ca = MQTT_DEMO_TLS_CA_CERT;
	bool hasCa = ca && ca[0];
	const char *trace;
	const char *reason;
	bool works = false;

	Start();
	if (Name == "stored")
	{
		s_TestCaStored = true;
		works = true;
		trace = MQTT_DEMO_TLS_REPLACE_CA ? (hasCa ? "lte;off;query;write;query;on;" : "lte;off;query;") :
			"lte;off;query;on;";
		works = !MQTT_DEMO_TLS_REPLACE_CA || hasCa;
		reason = MQTT_DEMO_TLS_REPLACE_CA ? (hasCa ? "TLS CA stored under tag 42420" : "CA required for tag 42420") :
			"TLS using stored CA under tag 42420";
	}
	else if (Name == "missing")
	{
		trace = hasCa ? "lte;off;query;write;query;on;" : "lte;off;query;";
		works = hasCa;
		reason = hasCa ? "TLS CA stored under tag 42420" : "CA required for tag 42420";
	}
	else if (Name == "init-failure")
	{
		s_TestNetWorks = false;
		trace = "lte;";
		reason = "LTE initialization failed";
	}
	else if (Name == "disconnect-failure")
	{
		s_TestDisconnectWorks = false;
		trace = "lte;off;";
		reason = "LTE radio-off failed";
	}
	else if (Name == "write-failure")
	{
		s_TestCaWriteWorks = false;
		trace = "lte;off;query;write;";
		reason = "CA write/check failed for tag 42420";
	}
	else if (Name == "check-failure")
	{
		s_TestCaCheckWorks = false;
		trace = "lte;off;query;write;query;";
		reason = "CA write/check failed for tag 42420";
	}
	else
	{
		assert(Name == "reconnect-failure");
		s_TestConnectWorks = false;
		trace = "lte;off;query;write;query;on;";
		reason = "LTE reattach failed";
	}
	assert(ExampleMain() == 0);
	if (!works)
	{
		ExpectStopped(trace, reason);
		puts(("Modem TLS setup " + Name + ": stopped before the pump PASS").c_str());
		return;
	}
	ExpectStarted(trace);
	assert(Logged(reason) && s_TestRadio);
	s_TestReady = true;
	Pumps(s_TestNow, 16);
	ExpectOpen();
	assert(Logged("TLS 1.2, CA/hostname verified") && Logged("MQTT QoS 1 echo checked 1"));
	puts(("Modem TLS setup " + Name + ": CA provisioning before the attach PASS").c_str());
}
#endif

#if MQTT_DEMO_LTE_RECOVERY_TEST
// The radio goes off once after 120 s of connected session and on 60 s later;
// the session comes back
static void ScenarioRecovery(const std::string &Name)
{
	LteStatus_t status = {};
	uint32_t connected;
	uint32_t off;
	uint32_t on;
	uint32_t checked;
	unsigned opens;

	Start();
	s_TestCaStored = true;
	assert(ExampleMain() == 0);
	ExpectStarted(s_StartTrace);
	s_TestTrace.clear();
	s_TestReady = true;
	Pumps(s_TestNow, 16);
	assert(Logged("MQTT QoS 1 echo checked 1") && Logged("radio off in 120 s of connected session"));
	connected = s_TestNow;
	TestPumpAt(connected + 119000U);
	assert(s_TestDisconnects == (TEST_PROVISION_RADIO) && s_pIntrf);
	if (Name == "disconnect-failure")
	{
		s_TestDisconnectWorks = false;
	}
	TestPumpAt(connected + 120000U);
	if (Name == "disconnect-failure")
	{
		assert(Logged("radio-off failed; test aborted") && s_pIntrf && Connected());
		TestPumpAt(connected + 400000U);
		assert(s_TestDisconnects == TEST_PROVISION_RADIO + 1U);
		puts("LTE recovery test disconnect-failure: aborted, session kept PASS");
		return;
	}
	// The wait counts from the end of the radio-off command
	off = s_LteRecoveryTime;
	// The hold ends the session, the cached registration does not open it again
	assert(Logged("radio off for 60 s") && !s_TestRadio && !s_pIntrf && s_TestCloses == 1);
	opens = s_TestOpens;
	if (Name != "no-off-event")
	{
		status.RegStat = LTE_REG_NONE;
		s_TestLteEvent(LTE_EVT_UNREGISTERED, &status);
	}
	status.RegStat = LTE_REG_HOME;
	s_TestLteEvent(LTE_EVT_REGISTERED, &status);
	TestPumpAt(off + 30000U);
	assert(s_TestOpens == opens && !Logged("registration restored"));
	if (Name == "fault-off")
	{
		s_TestLteEvent(LTE_EVT_MODEM_FAULT, &status);
		assert(Logged("aborted by modem fault"));
		TestPumpAt(off + 60000U);
		Pumps(s_TestNow, 16);
		assert(s_TestConnects == TEST_PROVISION_RADIO && s_TestOpens == opens + 1U);
		puts("LTE recovery test fault-off: aborted, session follows readiness PASS");
		return;
	}
	if (Name == "connect-failure")
	{
		s_TestConnectWorks = false;
	}
	TestPumpAt(off + 59999U);
	assert(s_TestConnects == TEST_PROVISION_RADIO);
	TestPumpAt(off + 60000U);
	assert(s_TestConnects == TEST_PROVISION_RADIO + 1U);
	assert(Logged("offline notification missing; loss unverified") == (Name == "no-off-event"));
	on = s_LteRecoveryTime;
	if (Name == "connect-failure")
	{
		assert(Logged("radio-on failed; retry in 30 s") && !s_TestRadio);
		s_TestConnectWorks = true;
		TestPumpAt(on + MQTT_DEMO_RESTART_MS - 1U);
		assert(s_TestConnects == TEST_PROVISION_RADIO + 1U);
		TestPumpAt(on + MQTT_DEMO_RESTART_MS);
		assert(s_TestConnects == TEST_PROVISION_RADIO + 2U);
		on = s_LteRecoveryTime;
	}
	assert(Logged("radio on; waiting for registration") && s_TestRadio);
	TestPumpAt(on + 1000U);
	assert(s_TestOpens == opens);
	if (Name == "fault-registration")
	{
		s_TestLteEvent(LTE_EVT_MODEM_FAULT, &status);
		assert(Logged("aborted by modem fault"));
	}
	else if (Name == "no-registration")
	{
		TestPumpAt(on + 179999U);
		assert(s_TestOpens == opens);
		TestPumpAt(on + 180000U);
		assert(Logged("registration unverified"));
	}
	else
	{
		s_TestLteEvent(LTE_EVT_REGISTERED, &status);
		assert(Logged("registration restored"));
	}
	// The retry wait of MQTT is over: the session opens at the next pass
	checked = s_Checked;
	Pumps(s_TestNow, 16);
	assert(s_TestOpens == opens + 1U && s_Checked > checked && s_Failures == 1);
	// The test runs once
	TestPumpAt(s_TestNow + 400000U);
	assert(s_TestDisconnects == TEST_PROVISION_RADIO + 1U);
	puts(("LTE recovery test " + Name + ": radio off and on, session back PASS").c_str());
}
#endif

#ifdef MQTT_DEMO_TLS_SERVER_NAME
static void ConsoleCommand(const std::string &Line)
{
	size_t before;

	assert(s_TestConsoleInput.empty());
	s_TestConsoleInput = Line;
	do
	{
		before = s_TestConsoleInput.size();
		TestPumpAt(s_TestNow);
		assert(before - s_TestConsoleInput.size() <= 32U);
	}
	while (!s_TestConsoleInput.empty());
}

// TLS 1.3 of IOsonata: the console gives UTC, MQTT waits for the handshake
static void ScenarioNative()
{
	uint32_t clockSet;
	uint64_t expected;
	unsigned calls;

	Start();
	assert(ExampleMain() == 0);
#ifdef GENERIC_TEST_NO_CA
	assert(s_TestNetInits == 0 && !TestPumpTrigger() && Logged("configuration missing"));
	puts("Native TLS setup: missing CA stops before the network start PASS");
	return;
#endif
	ExpectStarted(s_StartTrace);
	assert(Logged("Native TLS waiting for UTC: time <Unix seconds>"));
	assert(strcmp(SecurityName(), "TLS 1.3, CA/hostname/time verified") == 0);
	s_TestReady = true;
	TestPumpAt(s_TestNow);
	assert(!NetworkReady() && !s_TestOpens);
	for (const char *line : {"time 0\n", "time -1\n", "time 253402300800\n",
		"time 18446744073709551616\n", "time 1700000000x\n", "time \n",
		"clock 1700000000\n", "time 000000000000000000000000000000000000000000000000000000000001\n"})
	{
		ConsoleCommand(line);
		assert(!s_UtcValid && !NetworkReady() && !s_TestOpens);
	}
	// The time is taken with the network down, so that no connection moves it
	s_TestReady = false;
	ConsoleCommand("time 1700000000\r\n");
	clockSet = s_UtcTick;
	assert(s_UtcValid && s_UtcSeconds == 1700000000U && Logged("TLS UTC set from console"));
	// UTC across the wrap of the millisecond time
	TestPumpAt(clockSet + 6000U);
	assert(s_TestNow < clockSet);
	expected = 1700000000U + (uint32_t)(s_TestNow - clockSet) / 1000U;
	assert(s_UtcSeconds == expected && s_UtcRemainder == (uint32_t)(s_TestNow - clockSet) % 1000U);
	// The connection opens with TLS starting, the time given to TLS is UTC now
	s_TestReady = true;
	TestPumpAt(s_TestNow);
	assert(s_TestOpens == 1 && s_pIntrf == &s_Tls && s_TlsOpening && s_TestTlsInits == 1U);
	assert(s_TestTlsTime == 1700000000U + (uint32_t)(s_TestNow - clockSet) / 1000U);
	assert(!s_Started && !Logged("MQTT peer "));
	ConsoleCommand("time 1800000000\n");
	assert(Logged("active connection") && s_UtcSeconds < 1800000000U);
	calls = s_TestTlsProcesses;
	s_TestTlsReady = true;
	Pumps(s_TestNow, 16);
	assert(s_TestTlsProcesses > calls && !s_TlsOpening && Connected() && s_Started);
	assert(Logged("TLS 1.3, CA/hostname/time verified") && Logged("MQTT QoS 1 echo checked 1"));

	// A network loss ends TLS and the socket; the time stays valid
	s_TestReady = false;
	TestPumpAt(s_TestNow);
	assert(!Connected() && !s_TlsOpening && !s_TestOpen && !s_pIntrf && s_UtcValid);
	s_TestReady = true;
	s_TestTlsReady = false;
	TestPumpAt(s_TestNow + MQTT_DEMO_RESTART_MS);
	assert(s_TestOpens == 2 && s_TestTlsInits == 2U && s_TlsOpening);
	s_TestTlsFailure = true;
	TestPumpAt(s_TestNow);
	assert(!s_TlsOpening && !s_pIntrf && !s_TestOpen && Logged("certificate_error=-5"));
	s_TestTlsFailure = false;
	s_TestTlsInitWorks = false;
	TestPumpAt(s_TestNow + MQTT_DEMO_RESTART_MS);
	assert(s_TestOpens == 3 && !s_pIntrf && !s_TestOpen && Logged("Native TLS initialization failed"));
	ConsoleCommand("time 1800000000\n");
	assert(s_UtcSeconds == 1800000000U);
	puts("Native TLS setup: UTC from the console and its wrap, handshake before MQTT, reconnect PASS");
}
#endif

int main(int argc, char **argv)
{
	std::string name = argc > 1 ? argv[1] : "start";

	if (name == "start")
	{
		ScenarioStart();
	}
	else if (name == "net-failure")
	{
		ScenarioNetFailure();
	}
#ifdef MQTT_DEMO_TLS_SEC_TAG
	else if (name.rfind("tls-", 0) == 0)
	{
		ScenarioModemTls(name.substr(4));
	}
#endif
#if MQTT_DEMO_LTE_RECOVERY_TEST
	else if (name.rfind("recovery-", 0) == 0)
	{
		ScenarioRecovery(name.substr(9));
	}
#endif
#ifdef MQTT_DEMO_TLS_SERVER_NAME
	else if (name == "native")
	{
		ScenarioNative();
	}
#endif
	else
	{
		fprintf(stderr, "unknown scenario %s\n", name.c_str());
		return 1;
	}
	return 0;
}
