/**-------------------------------------------------------------------------
@example	coap_client.cpp

@brief	CoAP client on Ethernet, Wi-Fi or LTE.

The public profile (COAP_DEMO_PUBLIC_TEST 1) sends a read-only confirmable
GET of COAP_DEMO_RESOURCE to a public server. The helper profile runs eight
steps against Python/coap_demo_server.py: GET, POST, NON POST, PUT, GET,
DELETE, GET of the deleted value and a separate response. Each response is
checked, one request every COAP_DEMO_INTERVAL ms.

board.h picks the network, the rest of the example is the same for all:

	WIFI_DEVNO		Wi-Fi station, access point in wifi_config.h
	ETHERNET_PINS	Ethernet
	LTE_DEMO_RAT	LTE modem, with LTE_DEMO_RAT_PREF and LTE_DEMO_APN

On Ethernet and Wi-Fi the interface brings its link up and keeps it, IP gets
the address (IP_TIMER_DEVNO). On LTE the subsystem attaches and restarts the
modem after a fault (LTE_TIMER_DEVNO). The UDP endpoint opens once
SockIntrfReady is true; the network ends it at a loss.

Optional PMIC setup is in main(), before the modem or network starts.
board.h selects PMIC_DEV, PMIC_I2C_DEVNO, PMIC_I2C_PINS and PMIC_CFG.
PMIC_INPUT_CURRENT_MA optionally calls the selected driver's
SetInputCurrentLimit(). Boards without PMIC_DEV omit the setup.

@author	Hoang Nguyen Hoan
@date	Dec. 24, 2026

@license

MIT License

Copyright (c) 2026, I-SYST inc., all rights reserved

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

----------------------------------------------------------------------------*/
#include <stdint.h>
#include <string.h>

#include "app_evt_handler.h"
#include "coredev/interrupt.h"
#include "coredev/timer.h"
#include "coredev/uart.h"
#include "net/coap.h"
#include "net/sock_intrf.h"
#include "syslog.h"
#include "board.h"

#ifndef UART_BAUDRATE
#define UART_BAUDRATE	1000000
#endif

#ifdef PMIC_DEV
#include "coredev/i2c.h"
#endif

// The board picks the network. The rest of the example is the same for all.
#if defined(WIFI_DEVNO)
#include "net/ip.h"
#include "net/wifi.h"
#include "wifi_config.h"
#elif defined(ETHERNET_PINS)
#include "net/ip.h"
#include "net/ethernet.h"
#elif defined(LTE_DEMO_RAT)
#include "lte/lte.h"
#else
#error "Select the network in board.h: WIFI_DEVNO, ETHERNET_PINS or LTE_DEMO_RAT"
#endif
#ifdef COAP_DEMO_RNG_HEADER
#include COAP_DEMO_RNG_HEADER
#else
#include "crypto/crypto.h"
#endif

#ifndef COAP_DEMO_DHCP
#define COAP_DEMO_DHCP			true
#endif
#ifndef COAP_DEMO_IP_ADDR
// Used when COAP_DEMO_DHCP is false
#define COAP_DEMO_IP_ADDR		{192, 168, 1, 50}
#define COAP_DEMO_NETMASK		{255, 255, 255, 0}
#define COAP_DEMO_GATEWAY		{192, 168, 1, 1}
#define COAP_DEMO_DNS			{192, 168, 1, 1}
#endif

// Timer triggers
#define COAP_DEMO_TRIG_NETWORK	0
#ifdef COAP_DEMO_PUMP_TIMER_DEVNO
// A board whose timers have one trigger gives the pump a timer of its own
#define COAP_DEMO_TRIG_PUMP		0
#else
#define COAP_DEMO_TRIG_PUMP		1
#endif
#define COAP_DEMO_PUMP_MS		20
#define COAP_DEMO_PUBLIC_PAYLOAD_MAX	1024U
#define COAP_DEMO_RECOVERY_MS	3000U

static_assert(COAP_DEMO_INTERVAL >= 1000U && COAP_DEMO_INTERVAL <= 2147483647U,
	"COAP_DEMO_INTERVAL must be 1000..INT32_MAX milliseconds");
static_assert(COAP_DEMO_PUBLIC_TEST == 0 || COAP_DEMO_PUBLIC_TEST == 1,
	"COAP_DEMO_PUBLIC_TEST must be 0 or 1");
static_assert(COAP_DEMO_PORT >= 1 && COAP_DEMO_PORT <= 65535,
	"COAP_DEMO_PORT must be 1..65535");

typedef enum
{
	DEMO_EMPTY,
	DEMO_HELLO,
	DEMO_BINARY,
	DEMO_SLOW,
	DEMO_PUBLIC
} DEMO_RESPONSE;

typedef struct
{
	COAP_TYPE Type;
	uint8_t Method;
	const char *pPath;
	uint8_t Code;
	DEMO_RESPONSE Response;
	bool bPayload;
} CoapDemoStep_t;

#ifdef LTE_DEMO_RAT
static void LteEvent(LTE_EVT Evt, const LteStatus_t * const pStatus);
#endif

alignas(4) uint8_t g_AppEvtHandlerQueMem[APPEVT_HANDLER_QUE_MEMSIZE(16)];

static const IOPinCfg_t s_UartPins[] = UART_PINS;
alignas(4) static uint8_t s_UartTxMem[CFIFO_MEMSIZE(1024)];
static const UARTCfg_t s_UartCfg = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_UartPins,
	.NbIOPins = sizeof(s_UartPins) / sizeof(s_UartPins[0]),
	.Rate = UART_BAUDRATE,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = true,
	.IntPrio = IRQ_PRIO_LOW,
	.EvtCB = nullptr,
	.bFifoBlocking = true,
	.TxMemSize = sizeof(s_UartTxMem),
	.pTxMem = s_UartTxMem,
	.bDMAMode = false,
};

#ifdef PMIC_DEV
// Optional power management, selected and configured by this example's board.h.
static const IOPinCfg_t s_PmicI2cPins[] = PMIC_I2C_PINS;
static const I2CCfg_t s_PmicI2cCfg = {
	.DevNo = PMIC_I2C_DEVNO,
	.Type = I2CTYPE_STANDARD,
	.Mode = I2CMODE_MASTER,
	.pIOPinMap = s_PmicI2cPins,
	.NbIOPins = sizeof(s_PmicI2cPins) / sizeof(s_PmicI2cPins[0]),
	.Rate = 100000,
	.MaxRetry = 5,
	.AddrType = I2CADDR_TYPE_NORMAL,
	.NbSlaveAddr = 0,
	.SlaveAddr = {0,},
	.bDmaEn = true,
	.bIntEn = false,
	.IntPrio = IRQ_PRIO_LOW,
	.EvtCB = nullptr,
};
static const PwrMgntCfg_t s_PmicCfg = PMIC_CFG;
static I2C s_PmicI2c;
static PMIC_DEV s_Pmic;
#endif

alignas(4) static uint8_t s_LogMem[SYSLOG_MEMSIZE(16, 192)];
static const SysLogCfg_t s_LogCfg = {
	.pMem = s_LogMem,
	.MemSize = sizeof(s_LogMem),
	.RecordLen = 192,
	.bBlocking = false,
};
#ifdef COAP_DEMO_PUMP_TIMER_DEVNO
static const TimerCfg_t s_PumpTimerCfg = {
	.DevNo = COAP_DEMO_PUMP_TIMER_DEVNO,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 100000,
	.IntPrio = IRQ_PRIO_LOW,
};
#endif

#if defined(WIFI_DEVNO)
static const char s_NetName[] = "Wi-Fi";
// The station joins the access point of wifi_config.h and joins it again
// after a loss
static const WifiCfg_t s_NetCfg = {
	.DevNo = WIFI_DEVNO,
	.Country = WIFI_DEMO_COUNTRY,
	.Network = {
		.Ssid = WIFI_DEMO_SSID,
		.Password = WIFI_DEMO_PASSWORD,
		.Security = WIFI_SECURITY_WPA2_PSK,
	},
};
static Wifi s_Net;
#elif defined(ETHERNET_PINS)
static const char s_NetName[] = "Ethernet";
static const IOPinCfg_t s_EthernetPins[] = ETHERNET_PINS;
static const EthernetCfg_t s_NetCfg = {
	.DevNo = 0,
	.pIOPinMap = s_EthernetPins,
	.NbIOPins = sizeof(s_EthernetPins) / sizeof(s_EthernetPins[0]),
	.MacAddr = ETHERNET_MAC_ADDR,
	.PhyAddr = ETHERNET_PHY_ADDR,
	.IntPrio = IRQ_PRIO_LOW,
	.bIntEn = true,
	.EvtCB = nullptr,
};
static Ethernet s_Net;
#else
static const char s_NetName[] = "LTE";
#endif
#ifdef LTE_DEMO_RAT
static const TimerCfg_t s_TimerCfg = {
	.DevNo = LTE_TIMER_DEVNO,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 0,
	.IntPrio = IRQ_PRIO_LOW,
};
static TimerDev_t s_Timer;
static const LteCfg_t s_LteCfg = {
	.Rat = LTE_DEMO_RAT,
	.RatPref = LTE_DEMO_RAT_PREF,
	.bGnss = false,
	.pBand = nullptr,
	.NbBand = 0,
	.pApn = LTE_DEMO_APN,
	.PdnType = LTE_PDN_IPV4V6,
	.bPsm = false,
	.PsmTau = 0,
	.PsmActive = 0,
	.EdrxCycle = 0,
	.bRai = false,
	.IntPrio = IRQ_PRIO_LOW,
	.pTimer = &s_Timer,
	.TimerTrigNo = COAP_DEMO_TRIG_NETWORK,
	.UrcMemSize = 0,
	.EvtHandler = LteEvent,
	.UrcHandler = nullptr,
};
// The modem gives the name lookup its own wait
static const uint32_t s_SockTimeout = 100;
#else
static const TimerCfg_t s_TimerCfg = {
	.DevNo = IP_TIMER_DEVNO,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 100000,
	.IntPrio = IRQ_PRIO_LOW,
};
static TimerDev_t s_Timer;
static const IpCfg_t s_IpCfg = {
	.Addr = COAP_DEMO_IP_ADDR,
	.Netmask = COAP_DEMO_NETMASK,
	.Gateway = COAP_DEMO_GATEWAY,
	.Dns = COAP_DEMO_DNS,
	.bDhcp = COAP_DEMO_DHCP,
};
// lwIP uses this wait for the name lookup
static const uint32_t s_SockTimeout = 10000;
#endif

static const CoapDemoStep_t s_Steps[] = {
#if COAP_DEMO_PUBLIC_TEST
	{COAP_CON, COAP_GET, COAP_DEMO_RESOURCE, COAP_CONTENT, DEMO_PUBLIC, false},
#else
	{COAP_CON, COAP_GET, "hello", COAP_CONTENT, DEMO_HELLO, false},
	{COAP_CON, COAP_POST, "echo", COAP_CONTENT, DEMO_BINARY, true},
	{COAP_NON, COAP_POST, "echo", COAP_CONTENT, DEMO_BINARY, true},
	{COAP_CON, COAP_PUT, "value", COAP_CHANGED, DEMO_EMPTY, true},
	{COAP_CON, COAP_GET, "value", COAP_CONTENT, DEMO_BINARY, false},
	{COAP_CON, COAP_DELETE, "value", COAP_DELETED, DEMO_EMPTY, false},
	{COAP_CON, COAP_GET, "value", COAP_NOT_FOUND, DEMO_EMPTY, false},
	{COAP_CON, COAP_GET, "slow", COAP_CONTENT, DEMO_SLOW, false},
#endif
};
static const uint8_t s_Hello[] = "IOsonata CoAP\n";
static const uint8_t s_Slow[] = "separate response\n";
static const uint8_t s_BinaryFormat[] = {42};
static const size_t s_Lengths[] = {1, 16, 257, 900};
static const char *s_Host = COAP_DEMO_HOST;
static UART s_Uart;
#ifdef COAP_DEMO_PUMP_TIMER_DEVNO
static TimerDev_t s_PumpTimer;
#endif
#ifdef COAP_DEMO_RNG
static RngEngine *s_pRng;
#else
// The crypto engine of the MCU when the board names no random generator
static Crypto s_Crypto;
static RngEngine *s_pRng = &s_Crypto;
#endif
static SockIntrf s_Socket;
static Coap s_Coap;
static DeviceIntrf *s_pIntrf;
static uint8_t s_Payload[900];
static size_t s_PayloadLen;
static size_t s_Step;
static uint32_t s_Cycle;
static uint32_t s_Checked;
static uint32_t s_Failures;
static uint32_t s_Retry;
static uint32_t s_ProbeStarted;
static uint32_t s_ProbeDelay;
static uint32_t s_LastRequest;
static bool s_Started;
static bool s_Waiting;
static bool s_RecoveryWaiting;
static bool s_WasReady;
static volatile bool s_PumpQueued;

static uint32_t NowMs()
{
	return TimerGetMilisecond(&s_Timer);
}

// ---------------------------------------------------------------------------
// UDP endpoint
// ---------------------------------------------------------------------------

// The endpoint is open
static bool Connected()
{
	return s_pIntrf && s_Socket.Connected();
}

static void Close()
{
	if (s_pIntrf)
	{
		s_Socket.Close();
		s_pIntrf = nullptr;
	}
}

// Open the UDP endpoint to the server. Can wait for the name lookup.
static DeviceIntrf *Open()
{
	SockIntrfCfg_t cfg = {
		.Proto = SOCKINTRF_PROTO_UDP,
		.pHost = s_Host,
		.Port = COAP_DEMO_PORT,
		.LocalPort = 0,
		.SecTag = -1,
		.bPeerVerify = false,
		.Timeout = s_SockTimeout,
		.EvtCB = nullptr,
	};

	if (!s_Socket.Init(cfg) || !s_Socket.Connected())
	{
		s_Socket.Close();
		return nullptr;
	}
	// The pump retries the transfers itself and keeps the datagrams whole
	((DevIntrf_t *)s_Socket)->MaxRetry = 0;
	return &s_Socket;
}

#ifdef LTE_DEMO_RAT
// Called from the LTE work, never from the interrupt
static void LteEvent(LTE_EVT Evt, const LteStatus_t * const pStatus)
{
	switch (Evt)
	{
		case LTE_EVT_REGISTERED:
			SysLogPrintf(SysLogGet(), "Registered %s, %s\r\n",
				pStatus->RegStat == LTE_REG_ROAMING ? "roaming" : "home",
				pStatus->Rat == LTE_RAT_NBIOT ? "NB-IoT" : "LTE-M");
			break;
		case LTE_EVT_UNREGISTERED:
			SysLogPrintf(SysLogGet(), "Unregistered, state %u\r\n", (unsigned)pStatus->RegStat);
			break;
		case LTE_EVT_REG_STATE:
			SysLogPrintf(SysLogGet(), "Registration state %u\r\n", (unsigned)pStatus->RegStat);
			break;
		case LTE_EVT_RRC_CONNECTED:
			SysLogPrintf(SysLogGet(), "RRC connected\r\n");
			break;
		case LTE_EVT_RRC_IDLE:
			SysLogPrintf(SysLogGet(), "RRC idle\r\n");
			break;
		case LTE_EVT_MODEM_FAULT:
			// The LTE subsystem starts the modem again
			SysLogPrintf(SysLogGet(), "Modem fault, restarting\r\n");
			break;
		default:
			break;
	}
}
#endif

// Start the network board.h picks. Ethernet and the Wi-Fi station bring their
// link up and keep it, as IP polls them; LTE attaches and restarts the modem
// after a fault.
static bool NetworkStart()
{
#ifdef LTE_DEMO_RAT
	char info[48];

	if (!LteInit(&s_LteCfg))
	{
		SysLogPrintf(SysLogGet(), "LTE initialization failed\r\n");
		return false;
	}
	if (LteGetInfo(LTE_INFO_FWVER, info, sizeof(info)))
	{
		SysLogPrintf(SysLogGet(), "Modem firmware %s\r\n", info);
	}
	SysLogPrintf(SysLogGet(), "Attaching; PSM, eDRX and RAI disabled for this test\r\n");
#else
	if (!s_Net.Init(s_NetCfg))
	{
		SysLogPrintf(SysLogGet(), "Network interface initialization failed\r\n");
		return false;
	}
	if (!IpInit(&s_IpCfg, (NetIntrfDev_t *)s_Net, &s_Timer, COAP_DEMO_TRIG_NETWORK))
	{
		SysLogPrintf(SysLogGet(), "IP initialization failed\r\n");
		return false;
	}
	SysLogPrintf(SysLogGet(), "%s started, waiting for IPv4\r\n", s_NetName);
#endif
	return true;
}

// ---------------------------------------------------------------------------
// CoAP exchanges
// ---------------------------------------------------------------------------

static void PreserveProbe(uint32_t Now)
{
	uint32_t delay = s_Coap.RetryAfter(Now);
	uint32_t elapsed = Now - s_ProbeStarted;

	// A loss again after Reset must not erase a wait already kept
	if (elapsed < s_ProbeDelay && s_ProbeDelay - elapsed > delay)
	{
		delay = s_ProbeDelay - elapsed;
	}
	s_ProbeDelay = delay;
	s_ProbeStarted = Now;
}

static void CoapDown(uint32_t Now, const char *pReason, bool bClose)
{
	bool keep = !bClose && s_Started && SockIntrfReady() && Connected() &&
		s_Coap.Error() != COAP_ERROR_TRANSPORT;
	uint32_t wait;

	s_Failures++;
	SysLogPrintf(SysLogGet(), "CoAP FAIL: %s, error=%u checked=%lu failures=%lu\r\n",
		pReason, (unsigned)s_Coap.Error(), (unsigned long)s_Checked,
		(unsigned long)s_Failures);
	PreserveProbe(Now);
	if (keep)
	{
		// Keep the peer IDs, the duplicate acknowledgements and the rate state
		s_Coap.Release();
	}
	else
	{
		// The next endpoint is a new socket
		s_Coap.Reset();
		Close();
		s_Started = false;
	}
	s_Waiting = false;
	s_Step = 0;
	// A socket close can wait. The retry starts when it is done, while the
	// probing wait kept keeps aging from the time taken above.
	Now = NowMs();
	s_Retry = Now;
	s_RecoveryWaiting = true;
	wait = Now - s_ProbeStarted;
	wait = wait < s_ProbeDelay ? s_ProbeDelay - wait : 0;
	if (wait < COAP_DEMO_RECOVERY_MS)
	{
		wait = COAP_DEMO_RECOVERY_MS;
	}
	SysLogPrintf(SysLogGet(), "CoAP retry wait %lu ms\r\n", (unsigned long)wait);
}

static bool CheckResponse(const CoapMessage_t *pResponse)
{
	const CoapDemoStep_t *step = &s_Steps[s_Step];
	const uint8_t *expected = nullptr;
	size_t len = 0;

	if (step->Response == DEMO_PUBLIC)
	{
		// Public content can change: only a bounded GET is checked
		return pResponse->Code == COAP_CONTENT &&
			pResponse->PayloadLen <= COAP_DEMO_PUBLIC_PAYLOAD_MAX;
	}
	if (step->Response == DEMO_HELLO)
	{
		expected = s_Hello;
		len = sizeof(s_Hello) - 1U;
	}
	else if (step->Response == DEMO_BINARY)
	{
		expected = s_Payload;
		len = s_PayloadLen;
	}
	else if (step->Response == DEMO_SLOW)
	{
		expected = s_Slow;
		len = sizeof(s_Slow) - 1U;
		if (pResponse->Type != COAP_CON)
		{
			return false;
		}
	}
	return pResponse->Code == step->Code && pResponse->PayloadLen == len &&
		(len == 0 || memcmp(pResponse->pPayload, expected, len) == 0);
}

static void StartRequest(uint32_t Now)
{
	const CoapDemoStep_t *step = &s_Steps[s_Step];
	CoapOption_t options[3] = {};
	CoapRequest_t request = {};
	uint32_t pattern;
	size_t i;

	if (s_Step == 1)
	{
		s_PayloadLen = s_Lengths[s_Cycle % (sizeof(s_Lengths) / sizeof(s_Lengths[0]))];
		pattern = s_Cycle + 1U;
		for (i = 0; i < s_PayloadLen; i++)
		{
			pattern = pattern * 1664525U + 1013904223U;
			s_Payload[i] = (uint8_t)(pattern >> 24);
		}
	}
	if (step->Response == DEMO_PUBLIC)
	{
		options[0].Number = COAP_OPTION_URI_HOST;
		options[0].pValue = (const uint8_t *)s_Host;
		options[0].Len = s_Host ? strlen(s_Host) : 0;
		request.OptionCount = 1;
	}
	options[request.OptionCount].Number = COAP_OPTION_URI_PATH;
	options[request.OptionCount].pValue = (const uint8_t *)step->pPath;
	options[request.OptionCount].Len = strlen(step->pPath);
	request.OptionCount++;
	request.Type = step->Type;
	request.Code = step->Method;
	request.pOptions = options;
	if (step->bPayload)
	{
		options[request.OptionCount].Number = COAP_OPTION_CONTENT_FORMAT;
		options[request.OptionCount].pValue = s_BinaryFormat;
		options[request.OptionCount].Len = sizeof(s_BinaryFormat);
		request.OptionCount++;
		request.pPayload = s_Payload;
		request.PayloadLen = s_PayloadLen;
	}
	if (!s_Coap.Request(request, Now))
	{
		if (s_Coap.Error() == COAP_ERROR_RATE)
		{
			PreserveProbe(Now);
			return;
		}
		CoapDown(Now, "request rejected", false);
		return;
	}
	s_Waiting = true;
	s_LastRequest = Now;
}

static void CoapTest(uint32_t Now)
{
	const CoapCfg_t cfg = {s_pRng, 95000U, COAP_DEMO_PROBING_RATE};
	const CoapMessage_t *response;
	COAP_STATE state;

	if (s_ProbeDelay && (uint32_t)(Now - s_ProbeStarted) >= s_ProbeDelay)
	{
		s_ProbeDelay = 0;
	}
	if (s_RecoveryWaiting && (uint32_t)(Now - s_Retry) >= COAP_DEMO_RECOVERY_MS)
	{
		s_RecoveryWaiting = false;
	}
	if (!s_Started)
	{
		if (s_RecoveryWaiting || s_ProbeDelay)
		{
			return;
		}
		s_pIntrf = Open();
		Now = NowMs();
		if (!s_pIntrf)
		{
			CoapDown(Now, "UDP open", true);
			return;
		}
		if (!s_Coap.Init(cfg, s_pIntrf, Now))
		{
			CoapDown(Now, "initialization", true);
			return;
		}
		s_Started = true;
		SysLogPrintf(SysLogGet(), "CoAP UDP peer %s:%u, plaintext, interval %lu ms\r\n",
			s_Host, (unsigned)COAP_DEMO_PORT, (unsigned long)COAP_DEMO_INTERVAL);
	}
	state = s_Coap.Process(Now, Connected());
	Now = NowMs();
	if (state == COAP_FAILED)
	{
		CoapDown(Now, "exchange", false);
		return;
	}
	response = s_Coap.Response();
	if (response)
	{
		if (!s_Waiting || !CheckResponse(response))
		{
			SysLogPrintf(SysLogGet(), "CoAP response rejected: code=%u.%02u bytes=%u\r\n",
				(unsigned)(response->Code >> 5), (unsigned)(response->Code & 31U),
				(unsigned)response->PayloadLen);
			CoapDown(Now, "response code, type or payload mismatch", false);
			return;
		}
		s_Checked++;
		if (s_Cycle == 0 || s_Checked % 10U == 0)
		{
			if (COAP_DEMO_PUBLIC_TEST)
			{
				SysLogPrintf(SysLogGet(), "CoAP public GET checked %lu code=2.05 bytes=%u failures=%lu\r\n",
					(unsigned long)s_Checked, (unsigned)response->PayloadLen,
					(unsigned long)s_Failures);
			}
			else
			{
				SysLogPrintf(SysLogGet(), "CoAP checked %lu step=%u code=%u.%02u bytes=%u failures=%lu\r\n",
					(unsigned long)s_Checked, (unsigned)(s_Step + 1U),
					(unsigned)(response->Code >> 5), (unsigned)(response->Code & 31U),
					(unsigned)response->PayloadLen, (unsigned long)s_Failures);
			}
		}
		s_Waiting = false;
		s_Step++;
		if (s_Step == sizeof(s_Steps) / sizeof(s_Steps[0]))
		{
			s_Step = 0;
			s_Cycle++;
			if (s_Cycle == 1)
			{
				SysLogPrintf(SysLogGet(), COAP_DEMO_PUBLIC_TEST ?
					"CoAP public GET smoke test verified\r\n" :
					"CoAP methods, CON/NON and separate response verified\r\n");
			}
		}
		// A reply can be accepted just before its ACK shows a transport error.
		// It is counted once, then the failed endpoint is replaced.
		if (s_Coap.Error() == COAP_ERROR_TRANSPORT || !Connected())
		{
			CoapDown(Now, "transport closed after response", true);
			return;
		}
		s_Coap.Release();
	}
	if (!Connected())
	{
		CoapDown(Now, "transport closed", true);
		return;
	}
	if (!s_Waiting && !s_Coap.Busy() && !s_RecoveryWaiting && !s_ProbeDelay &&
		s_Coap.RetryAfter(Now) == 0 &&
		(uint32_t)(Now - s_LastRequest) >= COAP_DEMO_INTERVAL)
	{
		StartRequest(Now);
	}
}

// One pass of the pump
static void Process()
{
	uint32_t now = NowMs();
	bool ready = SockIntrfReady();

	if (ready != s_WasReady)
	{
		s_WasReady = ready;
#ifdef LTE_DEMO_RAT
		SysLogPrintf(SysLogGet(), "Network %s\r\n", ready ? "ready" : "down");
#else
		uint8_t addr[4];

		if (ready && IpAddress(addr))
		{
			SysLogPrintf(SysLogGet(), "%s IPv4 %u.%u.%u.%u\r\n", s_NetName,
				addr[0], addr[1], addr[2], addr[3]);
		}
		else
		{
			SysLogPrintf(SysLogGet(), "Network down\r\n");
		}
#endif
	}
	if (!ready)
	{
		if (s_Started)
		{
			CoapDown(now, "network down", true);
		}
		return;
	}
	CoapTest(now);
}

static void Pump(uint32_t Evt, void *pCtx)
{
	(void)Evt;
	(void)pCtx;
	s_PumpQueued = false;
	Process();
}

static void PumpTimer(TimerDev_t *pTimer, int TrigNo, void *pCtx)
{
	(void)pTimer;
	(void)TrigNo;
	(void)pCtx;
	// Coalesce ticks. A full queue is retried on the next one.
	if (!s_PumpQueued)
	{
		s_PumpQueued = AppEvtHandlerQue(0, nullptr, Pump);
	}
}

static bool PublicResourceValid(const char *pResource)
{
	return pResource && pResource[0] && strlen(pResource) <= 255U &&
		strpbrk(pResource, "/?#") == nullptr && strcmp(pResource, ".") != 0 &&
		strcmp(pResource, "..") != 0;
}

int main()
{
	AppEvtHandlerInit(g_AppEvtHandlerQueMem, sizeof(g_AppEvtHandlerQueMem));
	s_Uart.Init(s_UartCfg);
	SysLogInit(SysLogGet(), &s_LogCfg, (DevIntrf_t *)s_Uart, 0, nullptr, 0);
	SysLogPrintf(SysLogGet(), "CoAP over %s UDP\r\n", s_NetName);

#ifdef PMIC_DEV
	// Complete power setup before any modem or network initialization.
	if (!s_PmicI2c.Init(s_PmicI2cCfg))
	{
		SysLogPrintf(SysLogGet(), "PMIC I2C initialization failed; application stopped\r\n");
		return 1;
	}
	// Init probes the configured device before applying the board settings.
	if (!s_Pmic.Init(s_PmicCfg, &s_PmicI2c))
	{
		SysLogPrintf(SysLogGet(), "PMIC initialization failed; application stopped\r\n");
		return 1;
	}
#if defined(PMIC_INPUT_CURRENT_MA) && PMIC_INPUT_CURRENT_MA > 0
	if (!s_Pmic.SetInputCurrentLimit(PMIC_INPUT_CURRENT_MA))
	{
		SysLogPrintf(SysLogGet(), "PMIC input-current setup failed; application stopped\r\n");
		return 1;
	}
	SysLogPrintf(SysLogGet(), "PMIC ready; input-current limit %u mA\r\n",
		(unsigned)PMIC_INPUT_CURRENT_MA);
#else
	SysLogPrintf(SysLogGet(), "PMIC ready\r\n");
#endif
#endif

	SysLogPrintf(SysLogGet(), COAP_DEMO_PUBLIC_TEST ?
		"Profile: public read-only GET\r\n" : "Profile: eight-step helper validation\r\n");
#ifdef COAP_DEMO_RNG
	s_pRng = COAP_DEMO_RNG();
#endif
	if (!s_Host || !s_Host[0])
	{
		SysLogPrintf(SysLogGet(), "Set COAP_DEMO_HOST to your reachable CoAP server in board.h\r\n");
	}
	else if (COAP_DEMO_PUBLIC_TEST && !PublicResourceValid(COAP_DEMO_RESOURCE))
	{
		SysLogPrintf(SysLogGet(), "COAP_DEMO_RESOURCE must be one 1..255-byte path segment\r\n");
	}
	else if (!TimerInit(&s_Timer, &s_TimerCfg))
	{
		SysLogPrintf(SysLogGet(), "Timer initialization failed\r\n");
	}
	else if (!s_pRng || !s_pRng->Enable())
	{
		SysLogPrintf(SysLogGet(), "RNG initialization failed\r\n");
	}
	else if (!NetworkStart())
	{
		SysLogPrintf(SysLogGet(), "CoAP not started\r\n");
	}
#ifdef COAP_DEMO_PUMP_TIMER_DEVNO
	else if (!TimerInit(&s_PumpTimer, &s_PumpTimerCfg) ||
			 msTimerEnableTrigger(&s_PumpTimer, COAP_DEMO_TRIG_PUMP, COAP_DEMO_PUMP_MS,
								  TIMER_TRIG_TYPE_CONTINUOUS, PumpTimer, nullptr) == 0)
#else
	else if (msTimerEnableTrigger(&s_Timer, COAP_DEMO_TRIG_PUMP, COAP_DEMO_PUMP_MS,
								  TIMER_TRIG_TYPE_CONTINUOUS, PumpTimer, nullptr) == 0)
#endif
	{
		SysLogPrintf(SysLogGet(), "Timer trigger failed\r\n");
	}
	else
	{
		SysLogPrintf(SysLogGet(), "Waiting for the network\r\n");
	}
	AppRun();
	return 0;
}
