/**-------------------------------------------------------------------------
@example	mqtt_client.cpp

@brief	MQTT QoS 1 echo on Ethernet, Wi-Fi or LTE.

The client subscribes to a topic of its own with QoS 1, publishes a numbered
message to it every MQTT_DEMO_INTERVAL ms and checks the PUBACK and the echo
of each one. It connects again after a loss, with a new session.

board.h picks the network, the rest of the example is the same for all:

	WIFI_DEVNO		Wi-Fi station, access point in wifi_config.h
	ETHERNET_PINS	Ethernet
	LTE_DEMO_RAT	LTE modem, with LTE_DEMO_RAT_PREF and LTE_DEMO_APN

On Ethernet and Wi-Fi the interface brings its link up and keeps it, IP gets
the address (IP_TIMER_DEVNO). On LTE the subsystem attaches and restarts the
modem after a fault (LTE_TIMER_DEVNO). The broker connection opens once
SockIntrfReady is true; the network ends it at a loss.

TLS, picked by board.h as well:

	MQTT_DEMO_TLS_SEC_TAG		TLS of the modem. The CA MQTT_DEMO_TLS_CA_CERT is
								stored under the tag when it is not there, or
								always with MQTT_DEMO_TLS_REPLACE_CA 1.
	MQTT_DEMO_TLS_SERVER_NAME	TLS 1.3 of IOsonata over TCP. The CA comes from
								net_demo_tls_trust (Python/mqtt_cert_demo.py),
								UTC from the console: time <Unix seconds>

MQTT_DEMO_LTE_RECOVERY_TEST 1 turns the radio off for 60 s once, after 120 s
of connected session, and checks that the session comes back.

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
#include "net/mqtt.h"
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
#ifdef MQTT_DEMO_RNG_HEADER
#include MQTT_DEMO_RNG_HEADER
#else
#include "crypto/crypto.h"
#endif
#ifdef MQTT_DEMO_TLS_SERVER_NAME
#include "crypto/crypto_softaes.h"
#include "crypto/crypto_softsha256.h"
#include "crypto/crypto_uecc.h"
#include "net/tls.h"
#include "net_demo_tls_trust.h"
#endif

#if defined(MQTT_DEMO_TLS_SEC_TAG) && defined(MQTT_DEMO_TLS_SERVER_NAME)
#error "Select the TLS of the modem or the TLS of IOsonata, not both"
#endif
#if defined(MQTT_DEMO_TLS_SEC_TAG) && !defined(LTE_DEMO_RAT)
#error "MQTT_DEMO_TLS_SEC_TAG needs the LTE modem"
#endif
#ifndef MQTT_DEMO_TLS_REPLACE_CA
#define MQTT_DEMO_TLS_REPLACE_CA	0
#endif
#ifndef MQTT_DEMO_LTE_RECOVERY_TEST
#define MQTT_DEMO_LTE_RECOVERY_TEST	0
#endif
#if MQTT_DEMO_LTE_RECOVERY_TEST && !defined(LTE_DEMO_RAT)
#error "MQTT_DEMO_LTE_RECOVERY_TEST needs the LTE modem"
#endif
#ifndef MQTT_DEMO_DHCP
#define MQTT_DEMO_DHCP			true
#endif
#ifndef MQTT_DEMO_IP_ADDR
// Used when MQTT_DEMO_DHCP is false
#define MQTT_DEMO_IP_ADDR		{192, 168, 1, 50}
#define MQTT_DEMO_NETMASK		{255, 255, 255, 0}
#define MQTT_DEMO_GATEWAY		{192, 168, 1, 1}
#define MQTT_DEMO_DNS			{192, 168, 1, 1}
#endif

// Timer triggers
#define MQTT_DEMO_TRIG_NETWORK	0
#ifdef MQTT_DEMO_PUMP_TIMER_DEVNO
// A board whose timers have one trigger gives the pump a timer of its own
#define MQTT_DEMO_TRIG_PUMP		0
#else
#define MQTT_DEMO_TRIG_PUMP		1
#endif
#define MQTT_DEMO_PUMP_MS		20
#define MQTT_DEMO_RESTART_MS	30000U
#define MQTT_DEMO_TIMEOUT_MS	30000U

static_assert(MQTT_DEMO_INTERVAL >= 1000U && MQTT_DEMO_INTERVAL <= 2147483647U,
	"MQTT_DEMO_INTERVAL must be 1000..INT32_MAX milliseconds");
static_assert(MQTT_DEMO_PORT > 0 && MQTT_DEMO_PORT <= 65535U,
	"MQTT_DEMO_PORT must be 1..65535");
#ifdef MQTT_DEMO_TLS_SEC_TAG
static_assert(MQTT_DEMO_TLS_SEC_TAG >= 0 && MQTT_DEMO_TLS_SEC_TAG <= 2147483647,
	"MQTT_DEMO_TLS_SEC_TAG must be a nonnegative int");
#endif

#if MQTT_DEMO_LTE_RECOVERY_TEST
enum LTE_RECOVERY_PHASE {
	LTE_RECOVERY_WAIT_SESSION,
	LTE_RECOVERY_WAIT_OFF,
	LTE_RECOVERY_RADIO_OFF,
	LTE_RECOVERY_RETRY_ON,
	LTE_RECOVERY_WAIT_REGISTRATION,
	LTE_RECOVERY_DONE,
};
#endif

#ifdef LTE_DEMO_RAT
static void LteEvent(LTE_EVT Evt, const LteStatus_t * const pStatus);
#endif

alignas(4) uint8_t g_AppEvtHandlerQueMem[APPEVT_HANDLER_QUE_MEMSIZE(16)];

static const IOPinCfg_t s_UartPins[] = UART_PINS;
alignas(4) static uint8_t s_UartTxMem[CFIFO_MEMSIZE(1024)];
#ifdef MQTT_DEMO_TLS_SERVER_NAME
// The console gives the UTC time the certificate check needs
alignas(4) static uint8_t s_UartRxMem[CFIFO_MEMSIZE(128)];
#endif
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
#ifdef MQTT_DEMO_TLS_SERVER_NAME
	.RxMemSize = sizeof(s_UartRxMem),
	.pRxMem = s_UartRxMem,
#endif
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
#ifdef MQTT_DEMO_PUMP_TIMER_DEVNO
static const TimerCfg_t s_PumpTimerCfg = {
	.DevNo = MQTT_DEMO_PUMP_TIMER_DEVNO,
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
	.TimerTrigNo = MQTT_DEMO_TRIG_NETWORK,
	.UrcMemSize = 0,
	.EvtHandler = LteEvent,
	.UrcHandler = nullptr,
};
// The modem gives the name lookup and the connection their own wait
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
	.Addr = MQTT_DEMO_IP_ADDR,
	.Netmask = MQTT_DEMO_NETMASK,
	.Gateway = MQTT_DEMO_GATEWAY,
	.Dns = MQTT_DEMO_DNS,
	.bDhcp = MQTT_DEMO_DHCP,
};
// lwIP uses this wait for the name lookup and the connection as well as for
// the stream transmit
static const uint32_t s_SockTimeout = 10000;
#endif

static const char s_Hex[] = "0123456789abcdef";
static UART s_Uart;
#ifdef MQTT_DEMO_PUMP_TIMER_DEVNO
static TimerDev_t s_PumpTimer;
#endif
#ifdef MQTT_DEMO_RNG
static RngEngine *s_pRng;
#else
// The crypto engine of the MCU when the board names no random generator
static Crypto s_Crypto;
static RngEngine *s_pRng = &s_Crypto;
#endif
static SockIntrf s_Socket;
static Mqtt s_Mqtt;
static DeviceIntrf *s_pIntrf;
static char s_ClientId[23];
static char s_Topic[36];
static uint8_t s_Payload[] = "IOsonata MQTT 00000000";
static uint32_t s_Sequence;
static uint32_t s_Checked;
static uint32_t s_Failures;
static uint32_t s_ExtraQos0;
static uint32_t s_SentAt;
static uint32_t s_Retry;
static bool s_Started;
static bool s_SubscribeSent;
static bool s_Subscribed;
static bool s_Waiting;
static bool s_EchoReceived;
static bool s_SessionChecked;
static bool s_RecoveryWaiting;
static bool s_WasReady;
static volatile bool s_PumpQueued;

#ifdef MQTT_DEMO_TLS_SERVER_NAME
static CryptoSoftSha256 s_TlsHash;
static CryptoSoftAes s_TlsAes;
static CryptoUecc s_TlsEcc;
static Tls s_Tls;
static uint8_t s_TlsHandshake[8192];
static uint8_t s_TlsTranscript[12288];
static uint64_t s_UtcSeconds;
static uint32_t s_UtcTick;
static uint32_t s_UtcRemainder;
static char s_TimeLine[32];
static size_t s_TimeLength;
static bool s_TimeDiscard;
static bool s_UtcValid;
static bool s_TlsOpening;
static bool s_TlsFailed;
#endif

#if MQTT_DEMO_LTE_RECOVERY_TEST
static LTE_RECOVERY_PHASE s_LteRecoveryPhase;
static uint32_t s_LteRecoveryTime;
static bool s_LteRecoverySawDown;
#endif

static uint32_t NowMs()
{
	return TimerGetMilisecond(&s_Timer);
}

// ---------------------------------------------------------------------------
// Connection to the broker
// ---------------------------------------------------------------------------

#if MQTT_DEMO_LTE_RECOVERY_TEST
// The radio is off on purpose: the registration the modem still reports, or
// reports early, does not count until the radio is on again
static bool LteRecoveryHold()
{
	return s_LteRecoveryPhase == LTE_RECOVERY_RADIO_OFF ||
		s_LteRecoveryPhase == LTE_RECOVERY_RETRY_ON ||
		s_LteRecoveryPhase == LTE_RECOVERY_WAIT_REGISTRATION;
}
#endif

// The network can take the connection
static bool NetworkReady()
{
#ifdef MQTT_DEMO_TLS_SERVER_NAME
	if (!s_UtcValid)
	{
		return false;
	}
#endif
#if MQTT_DEMO_LTE_RECOVERY_TEST
	if (LteRecoveryHold())
	{
		return false;
	}
#endif
	return SockIntrfReady();
}

static const char *SecurityName()
{
#if defined(MQTT_DEMO_TLS_SEC_TAG)
	return "TLS 1.2, CA/hostname verified";
#elif defined(MQTT_DEMO_TLS_SERVER_NAME)
	return "TLS 1.3, CA/hostname/time verified";
#else
	return "plaintext";
#endif
}

// The socket under the session is open
static bool TransportConnected()
{
	return s_pIntrf && s_Socket.Connected();
}

// The session can carry MQTT: socket open, and TLS ready when it is used
static bool Connected()
{
#ifdef MQTT_DEMO_TLS_SERVER_NAME
	return s_pIntrf && s_Tls.Connected();
#else
	return TransportConnected();
#endif
}

static void Close()
{
	if (!s_pIntrf)
	{
		return;
	}
#ifdef MQTT_DEMO_TLS_SERVER_NAME
	s_Tls.Reset();
	s_TlsOpening = false;
#endif
	s_Socket.Close();
	s_pIntrf = nullptr;
#if MQTT_DEMO_LTE_RECOVERY_TEST
	if (s_LteRecoveryPhase == LTE_RECOVERY_WAIT_OFF)
	{
		s_LteRecoveryPhase = LTE_RECOVERY_WAIT_SESSION;
	}
#endif
}

#ifdef MQTT_DEMO_TLS_SERVER_NAME
static void UpdateUtc(uint32_t Now)
{
	uint64_t elapsed = (uint32_t)(Now - s_UtcTick);

	s_UtcTick = Now;
	if (s_UtcValid)
	{
		elapsed += s_UtcRemainder;
		s_UtcSeconds += elapsed / 1000U;
		s_UtcRemainder = elapsed % 1000U;
	}
}

static void SetConsoleTime()
{
	uint64_t seconds = 0;
	size_t i;

	if (s_TimeDiscard || s_TimeLength <= 5U || memcmp(s_TimeLine, "time ", 5) != 0)
	{
		SysLogPrintf(SysLogGet(), "UTC command rejected; use time <Unix seconds>\r\n");
		return;
	}
	for (i = 5; i < s_TimeLength; i++)
	{
		if (s_TimeLine[i] < '0' || s_TimeLine[i] > '9' ||
			seconds > (253402300799ULL - (uint8_t)(s_TimeLine[i] - '0')) / 10U)
		{
			SysLogPrintf(SysLogGet(), "UTC command rejected; invalid seconds\r\n");
			return;
		}
		seconds = seconds * 10U + (uint8_t)(s_TimeLine[i] - '0');
	}
	if (!seconds || s_pIntrf)
	{
		SysLogPrintf(SysLogGet(), "UTC command rejected; zero time or active connection\r\n");
		return;
	}
	// The console and the commissioning PC are the time source of this
	// example. A reset needs the time again; no build date or SNTP fallback.
	s_UtcSeconds = seconds;
	s_UtcTick = NowMs();
	s_UtcRemainder = 0;
	s_UtcValid = true;
	SysLogPrintf(SysLogGet(), "TLS UTC set from console\r\n");
}

// At most 32 console bytes per pass, without waiting
static void ProcessConsoleTime(uint32_t Now)
{
	uint8_t value;
	unsigned count;

	UpdateUtc(Now);
	for (count = 0; count < 32U && s_Uart.Rx(&value, 1) == 1; count++)
	{
		if (value == '\r' || value == '\n')
		{
			if (s_TimeLength || s_TimeDiscard)
			{
				SetConsoleTime();
			}
			s_TimeLength = 0;
			s_TimeDiscard = false;
		}
		else if (value < ' ' || value > '~' || s_TimeLength == sizeof(s_TimeLine))
		{
			s_TimeDiscard = true;
		}
		else if (!s_TimeDiscard)
		{
			s_TimeLine[s_TimeLength++] = (char)value;
		}
	}
}

static bool PrepareTls()
{
	const char *name = MQTT_DEMO_TLS_SERVER_NAME;

	if (!g_NetDemoTlsTrustAnchorCount || !name || !name[0])
	{
		SysLogPrintf(SysLogGet(), "Native TLS configuration missing: generate CA header and set server name\r\n");
		return false;
	}
	s_TlsEcc.SetRng(s_pRng);
	if (!s_TlsHash.Enable() || !s_TlsAes.Enable() || !s_TlsEcc.Enable())
	{
		SysLogPrintf(SysLogGet(), "Native TLS crypto initialization failed\r\n");
		return false;
	}
	// Keep console reads short. SysLog shares this UART and the Nordic
	// DMA transmitter needs at least one attempt to queue the output.
	((DevIntrf_t *)s_Uart)->MaxRetry = 1;
	s_UtcTick = NowMs();
	SysLogPrintf(SysLogGet(), "Native TLS waiting for UTC: time <Unix seconds>\r\n");
	return true;
}

static bool OpenTls(DevIntrf_t *pTransport)
{
	TlsCertCfg_t cert = {
		.pSign = &s_TlsEcc,
		.pTrustAnchors = g_NetDemoTlsTrustAnchors,
		.TrustAnchorCount = g_NetDemoTlsTrustAnchorCount,
		.UnixTime = 0,
		.pHandshakeBuffer = s_TlsHandshake,
		.HandshakeBufferSize = sizeof(s_TlsHandshake),
		.pTranscriptBuffer = s_TlsTranscript,
		.TranscriptBufferSize = sizeof(s_TlsTranscript),
	};
	TlsCfg_t cfg = {
		.pHash = &s_TlsHash,
		.pMac = &s_TlsHash,
		.pAead = &s_TlsAes,
		.pRng = s_pRng,
		.pPsk = nullptr,
		.PskLen = 0,
		.pIdentity = nullptr,
		.IdentityLen = 0,
		.pServerName = MQTT_DEMO_TLS_SERVER_NAME,
		.Timeout = 30000U,
		.pKeyAgree = &s_TlsEcc,
		.pCert = &cert,
	};
	uint32_t now = NowMs();

	UpdateUtc(now);
	cert.UnixTime = s_UtcSeconds;
	s_TlsFailed = false;
	s_TlsOpening = s_Tls.Init(cfg, pTransport, now);
	if (!s_TlsOpening)
	{
		SysLogPrintf(SysLogGet(), "Native TLS initialization failed, error=%u certificate_error=%d\r\n",
			(unsigned)s_Tls.Error(), (int)s_Tls.CertificateError());
	}
	return s_TlsOpening;
}

// The handshake and the TLS records run from the pump
static void ProcessTls(uint32_t Now)
{
	TLS_STATE state;

	ProcessConsoleTime(Now);
	if (!s_pIntrf)
	{
		return;
	}
	state = s_Tls.Process(Now, TransportConnected());
	if (state == TLS_READY)
	{
		s_TlsOpening = false;
	}
	else if (state == TLS_FAILED || state == TLS_CLOSED)
	{
		s_TlsOpening = false;
		if (!s_TlsFailed)
		{
			s_TlsFailed = true;
			SysLogPrintf(SysLogGet(), "Native TLS ended, error=%u certificate_error=%d\r\n",
				(unsigned)s_Tls.Error(), (int)s_Tls.CertificateError());
		}
	}
}
#endif

// Open the session to the broker, TCP or TLS. Can wait for the name lookup,
// the connection and the TLS start.
static DeviceIntrf *Open()
{
	SockIntrfCfg_t cfg = {
#ifdef MQTT_DEMO_TLS_SEC_TAG
		.Proto = SOCKINTRF_PROTO_TLS,
#else
		.Proto = SOCKINTRF_PROTO_TCP,
#endif
		.pHost = MQTT_DEMO_HOST,
		.Port = MQTT_DEMO_PORT,
		.LocalPort = 0,
#ifdef MQTT_DEMO_TLS_SEC_TAG
		.SecTag = MQTT_DEMO_TLS_SEC_TAG,
		.bPeerVerify = true,
#else
		.SecTag = -1,
		.bPeerVerify = false,
#endif
		.Timeout = s_SockTimeout,
		.EvtCB = nullptr,
	};

	if (!s_Socket.Init(cfg) || !s_Socket.Connected())
	{
		s_Socket.Close();
		return nullptr;
	}
	// The pump retries the transfers itself
	((DevIntrf_t *)s_Socket)->MaxRetry = 0;
#ifdef MQTT_DEMO_TLS_SERVER_NAME
	if (!OpenTls(s_Socket))
	{
		s_Socket.Close();
		return nullptr;
	}
	return &s_Tls;
#else
	return &s_Socket;
#endif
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
#if MQTT_DEMO_LTE_RECOVERY_TEST
			if (s_LteRecoveryPhase == LTE_RECOVERY_WAIT_REGISTRATION)
			{
				// Only a registration after the radio is on again ends the hold
				s_LteRecoveryPhase = LTE_RECOVERY_DONE;
				SysLogPrintf(SysLogGet(), "LTE recovery test: registration restored; waiting for MQTT\r\n");
			}
#endif
			break;
		case LTE_EVT_UNREGISTERED:
#if MQTT_DEMO_LTE_RECOVERY_TEST
			if (LteRecoveryHold())
			{
				s_LteRecoverySawDown = true;
			}
#endif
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
#if MQTT_DEMO_LTE_RECOVERY_TEST
			if (LteRecoveryHold())
			{
				s_LteRecoveryPhase = LTE_RECOVERY_DONE;
				SysLogPrintf(SysLogGet(), "LTE recovery test: aborted by modem fault\r\n");
			}
#endif
			// The LTE subsystem starts the modem again
			SysLogPrintf(SysLogGet(), "Modem fault, restarting\r\n");
			break;
		default:
			break;
	}
}
#endif

#if MQTT_DEMO_LTE_RECOVERY_TEST
static void LteRecoveryProcess(uint32_t Now)
{
	switch (s_LteRecoveryPhase)
	{
		case LTE_RECOVERY_WAIT_SESSION:
		case LTE_RECOVERY_WAIT_OFF:
			if (!Connected())
			{
				s_LteRecoveryPhase = LTE_RECOVERY_WAIT_SESSION;
				return;
			}
			if (s_LteRecoveryPhase == LTE_RECOVERY_WAIT_SESSION)
			{
				s_LteRecoveryPhase = LTE_RECOVERY_WAIT_OFF;
				s_LteRecoveryTime = Now;
				SysLogPrintf(SysLogGet(), "LTE recovery test: radio off in 120 s of connected session\r\n");
				return;
			}
			if ((uint32_t)(Now - s_LteRecoveryTime) < 120000U)
			{
				return;
			}
			// Run once. The LTE subsystem ends the session when the radio is off.
			s_LteRecoveryPhase = LTE_RECOVERY_DONE;
			s_LteRecoverySawDown = false;
			if (!LteDisconnect())
			{
				SysLogPrintf(SysLogGet(), "LTE recovery test: radio-off failed; test aborted\r\n");
				return;
			}
			s_LteRecoveryTime = NowMs();
			s_LteRecoveryPhase = LTE_RECOVERY_RADIO_OFF;
			SysLogPrintf(SysLogGet(), "LTE recovery test: radio off for 60 s\r\n");
			return;
		case LTE_RECOVERY_RADIO_OFF:
			if ((uint32_t)(Now - s_LteRecoveryTime) < 60000U)
			{
				return;
			}
			if (!s_LteRecoverySawDown)
			{
				SysLogPrintf(SysLogGet(), "LTE recovery test: offline notification missing; loss unverified\r\n");
			}
			break;
		case LTE_RECOVERY_RETRY_ON:
			if ((uint32_t)(Now - s_LteRecoveryTime) < MQTT_DEMO_RESTART_MS)
			{
				return;
			}
			break;
		case LTE_RECOVERY_WAIT_REGISTRATION:
			if ((uint32_t)(Now - s_LteRecoveryTime) >= 180000U)
			{
				// Without the registration event the hold ends anyway, the
				// session follows SockIntrfReady from there on
				s_LteRecoveryPhase = LTE_RECOVERY_DONE;
				SysLogPrintf(SysLogGet(), "LTE recovery test: registration unverified\r\n");
			}
			return;
		default:
			return;
	}
	// The radio is on again when the modem takes the command, registered
	// when the network says so
	bool on = LteConnect();

	s_LteRecoveryTime = NowMs();
	if (on)
	{
		s_LteRecoveryPhase = LTE_RECOVERY_WAIT_REGISTRATION;
		SysLogPrintf(SysLogGet(), "LTE recovery test: radio on; waiting for registration\r\n");
	}
	else
	{
		s_LteRecoveryPhase = LTE_RECOVERY_RETRY_ON;
		SysLogPrintf(SysLogGet(), "LTE recovery test: radio-on failed; retry in 30 s\r\n");
	}
}
#endif

#ifdef MQTT_DEMO_TLS_SEC_TAG
// The modem takes credentials with the radio off. LteInit started the attach.
static bool PrepareModemTls()
{
	const char *ca = MQTT_DEMO_TLS_CA_CERT;
	bool present;

	if (!LteDisconnect())
	{
		SysLogPrintf(SysLogGet(), "TLS credential setup: LTE radio-off failed\r\n");
		return false;
	}
	present = SockIntrfCredExists(MQTT_DEMO_TLS_SEC_TAG, SOCKINTRF_CRED_CA_CERT);
	if (!present || MQTT_DEMO_TLS_REPLACE_CA)
	{
		if (!ca || !ca[0])
		{
			SysLogPrintf(SysLogGet(), "TLS credential setup: CA required for tag %d\r\n",
				(int)MQTT_DEMO_TLS_SEC_TAG);
			return false;
		}
		if (!SockIntrfCredWrite(MQTT_DEMO_TLS_SEC_TAG, SOCKINTRF_CRED_CA_CERT, ca) ||
			!SockIntrfCredExists(MQTT_DEMO_TLS_SEC_TAG, SOCKINTRF_CRED_CA_CERT))
		{
			SysLogPrintf(SysLogGet(), "TLS credential setup: CA write/check failed for tag %d\r\n",
				(int)MQTT_DEMO_TLS_SEC_TAG);
			return false;
		}
		SysLogPrintf(SysLogGet(), "TLS CA stored under tag %d\r\n", (int)MQTT_DEMO_TLS_SEC_TAG);
	}
	else
	{
		SysLogPrintf(SysLogGet(), "TLS using stored CA under tag %d\r\n", (int)MQTT_DEMO_TLS_SEC_TAG);
	}
	if (!LteConnect())
	{
		SysLogPrintf(SysLogGet(), "TLS credential setup: LTE reattach failed\r\n");
		return false;
	}
	return true;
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
#ifdef MQTT_DEMO_TLS_SEC_TAG
	if (!PrepareModemTls())
	{
		return false;
	}
#endif
	SysLogPrintf(SysLogGet(), "Attaching; PSM, eDRX and RAI disabled for this test\r\n");
#else
	if (!s_Net.Init(s_NetCfg))
	{
		SysLogPrintf(SysLogGet(), "Network interface initialization failed\r\n");
		return false;
	}
	if (!IpInit(&s_IpCfg, (NetIntrfDev_t *)s_Net, &s_Timer, MQTT_DEMO_TRIG_NETWORK))
	{
		SysLogPrintf(SysLogGet(), "IP initialization failed\r\n");
		return false;
	}
	SysLogPrintf(SysLogGet(), "%s started, waiting for IPv4\r\n", s_NetName);
#endif
	return true;
}

// ---------------------------------------------------------------------------
// MQTT echo
// ---------------------------------------------------------------------------

static bool CreateIdentity()
{
	uint8_t random[8];
	size_t i;

	if (!s_pRng || s_pRng->Random(random, sizeof(random)) != CRYPTO_STATUS_OK)
	{
		return false;
	}
	// The identity of this boot is kept across connections
	memcpy(s_ClientId, "iosnet", 6);
	for (i = 0; i < sizeof(random); i++)
	{
		s_ClientId[6 + i * 2] = s_Hex[random[i] >> 4];
		s_ClientId[7 + i * 2] = s_Hex[random[i] & 15U];
	}
	s_ClientId[22] = 0;
	memcpy(s_Topic, "iosonata/demo/", 14);
	memcpy(s_Topic + 14, s_ClientId + 6, 16);
	memcpy(s_Topic + 30, "/echo", 6);
	return true;
}

static void MqttDown(const char *pReason)
{
	s_Failures++;
	SysLogPrintf(SysLogGet(), "MQTT FAIL: %s, mqtt_error=%u mqtt_result=%u checked=%lu failures=%lu\r\n",
		pReason, (unsigned)s_Mqtt.Error(), (unsigned)s_Mqtt.Result(),
		(unsigned long)s_Checked, (unsigned long)s_Failures);
	s_Mqtt.Reset();
	Close();
	s_Started = false;
	s_SubscribeSent = false;
	s_Subscribed = false;
	s_Waiting = false;
	s_EchoReceived = false;
	s_SessionChecked = false;
	// Closing the connection can wait: the retry wait starts after it
	s_Retry = NowMs();
	s_RecoveryWaiting = true;
	SysLogPrintf(SysLogGet(), "MQTT reconnect in 30 s when the network is ready\r\n");
}

static bool MatchesPayload(const MqttMessage_t *pMessage)
{
	return pMessage->PayloadLen == sizeof(s_Payload) - 1U &&
		memcmp(pMessage->pPayload, s_Payload, sizeof(s_Payload) - 1U) == 0;
}

static bool RejectMessage(const MqttMessage_t *pMessage, const char *pReason)
{
	char sample[65];
	size_t count = pMessage->PayloadLen;
	size_t i;

	if (count > (sizeof(sample) - 1U) / 2U)
	{
		count = (sizeof(sample) - 1U) / 2U;
	}
	for (i = 0; i < count; i++)
	{
		sample[i * 2] = s_Hex[pMessage->pPayload[i] >> 4];
		sample[i * 2 + 1] = s_Hex[pMessage->pPayload[i] & 15U];
	}
	sample[count * 2] = 0;
	// The message is wiped by Release: its sample is taken now, in hex so that
	// binary data does not reach the terminal
	SysLogPrintf(SysLogGet(), "MQTT echo match=%u done=%u\r\n",
		(unsigned)MatchesPayload(pMessage), (unsigned)(!s_Waiting && s_EchoReceived));
	SysLogPrintf(SysLogGet(), "MQTT echo rejected: %s qos=%u dup=%u len=%lu expected_seq=%08lx\r\n",
		pReason, (unsigned)pMessage->Qos, (unsigned)pMessage->bDuplicate,
		(unsigned long)pMessage->PayloadLen, (unsigned long)s_Sequence);
	SysLogPrintf(SysLogGet(), "MQTT echo payload hex (%u/%lu bytes): %s\r\n",
		(unsigned)count, (unsigned long)pMessage->PayloadLen, sample);
	return false;
}

static bool CheckMessage(const MqttMessage_t *pMessage)
{
	const size_t prefix = sizeof(s_Payload) - 1U - 8U;
	uint32_t sequence = 0;
	uint8_t value;
	size_t i;

	// Retained data and messages on other topics do not check a live echo
	if (pMessage->bRetain || pMessage->TopicLen != sizeof(s_Topic) - 1U ||
		memcmp(pMessage->pTopic, s_Topic, sizeof(s_Topic) - 1U) != 0)
	{
		return true;
	}
	// An exact extra copy cannot undo a QoS 1 exchange already checked. It is
	// counted apart and never completes an outstanding echo.
	if (pMessage->Qos == 0 && !s_Waiting && s_EchoReceived && MatchesPayload(pMessage))
	{
		s_ExtraQos0++;
		if (s_ExtraQos0 == 1U || s_ExtraQos0 % 10U == 0)
		{
			SysLogPrintf(SysLogGet(), "MQTT extra QoS 0 copy ignored %lu, checked=%lu\r\n",
				(unsigned long)s_ExtraQos0, (unsigned long)s_Checked);
		}
		return true;
	}
	if (pMessage->Qos != 1)
	{
		return RejectMessage(pMessage, "QoS");
	}
	if (pMessage->PayloadLen != sizeof(s_Payload) - 1U)
	{
		return RejectMessage(pMessage, "length");
	}
	if (memcmp(pMessage->pPayload, s_Payload, prefix) != 0)
	{
		return RejectMessage(pMessage, "prefix");
	}
	for (i = prefix; i < sizeof(s_Payload) - 1U; i++)
	{
		value = pMessage->pPayload[i];
		if (value >= '0' && value <= '9')
		{
			value -= '0';
		}
		else if (value >= 'a' && value <= 'f')
		{
			value = (uint8_t)(value - 'a' + 10U);
		}
		else
		{
			return RejectMessage(pMessage, "sequence encoding");
		}
		sequence = (sequence << 4) | value;
	}
	if (sequence == s_Sequence)
	{
		if (s_Waiting)
		{
			s_EchoReceived = true;
		}
		return true;
	}
	// QoS 1 can deliver a message again: old echoes are acknowledged, not counted
	if ((uint32_t)(s_Sequence - sequence) < 0x80000000U)
	{
		return true;
	}
	SysLogPrintf(SysLogGet(), "MQTT echo sequence received=%08lx\r\n", (unsigned long)sequence);
	return RejectMessage(pMessage, "sequence ahead");
}

static void Publish(uint32_t Now)
{
	uint32_t sequence = s_Sequence + 1U;
	uint32_t value = sequence;
	size_t i;

	for (i = 0; i < 8; i++)
	{
		s_Payload[sizeof(s_Payload) - 2U - i] = (uint8_t)s_Hex[value & 15U];
		value >>= 4;
	}
	if (!s_Mqtt.Publish(s_Topic, s_Payload, sizeof(s_Payload) - 1U, 1, false, Now))
	{
		MqttDown("publish rejected");
		return;
	}
	s_Sequence = sequence;
	s_SentAt = Now;
	s_Waiting = true;
	s_EchoReceived = false;
}

static void MqttTest(uint32_t Now)
{
	const MqttCfg_t cfg = {s_ClientId, nullptr, nullptr, 0, 60, MQTT_DEMO_TIMEOUT_MS};
	const MqttMessage_t *message;
	MQTT_STATE state;
	bool valid;

	if (s_RecoveryWaiting && (uint32_t)(Now - s_Retry) >= MQTT_DEMO_RESTART_MS)
	{
		s_RecoveryWaiting = false;
	}
	if (!s_Started)
	{
		if (s_RecoveryWaiting)
		{
			return;
		}
		// Drawn once the network is up: the radio RNG of a Wi-Fi board gives
		// random bytes only while the PHY runs
		if (!s_ClientId[0] && !CreateIdentity())
		{
			MqttDown("random identity");
			return;
		}
		if (!s_pIntrf)
		{
			SysLogPrintf(SysLogGet(), "MQTT connecting: %s:%u\r\n",
				MQTT_DEMO_HOST, (unsigned)MQTT_DEMO_PORT);
			s_pIntrf = Open();
			Now = NowMs();
			if (!s_pIntrf)
			{
				MqttDown("transport initialization");
				return;
			}
		}
#ifdef MQTT_DEMO_TLS_SERVER_NAME
		if (s_TlsOpening)
		{
			return;
		}
#endif
		if (!Connected())
		{
			MqttDown("transport setup failed");
			return;
		}
		if (!s_Mqtt.Init(cfg, s_pIntrf, Now))
		{
			MqttDown("initialization");
			return;
		}
		s_Started = true;
		s_SentAt = Now - MQTT_DEMO_INTERVAL;
		SysLogPrintf(SysLogGet(), "MQTT peer %s:%u, %s, client %s\r\n",
			MQTT_DEMO_HOST, (unsigned)MQTT_DEMO_PORT, SecurityName(), s_ClientId);
	}
	state = s_Mqtt.Process(Now, Connected());
	Now = NowMs();
	if (state == MQTT_FAILED || state == MQTT_CLOSED)
	{
		MqttDown("session ended");
		return;
	}
	if (!s_Mqtt.Connected())
	{
		return;
	}
	message = s_Mqtt.Message();
	if (message)
	{
		valid = CheckMessage(message);
		s_Mqtt.Release();
		if (!valid)
		{
			MqttDown("echo payload or QoS mismatch");
			return;
		}
	}
	if (!s_SubscribeSent && !s_Mqtt.Busy())
	{
		if (!s_Mqtt.Subscribe(s_Topic, 1, Now))
		{
			MqttDown("subscribe rejected");
			return;
		}
		s_SubscribeSent = true;
	}
	else if (!s_Subscribed && !s_Mqtt.Busy())
	{
		if (s_Mqtt.Result() != 1)
		{
			MqttDown("broker did not grant QoS 1 subscription");
			return;
		}
		s_Subscribed = true;
		SysLogPrintf(SysLogGet(), "MQTT subscribed: %s QoS=1\r\n", s_Topic);
	}
	// The PUBACK of the broker and the echo can come in either order
	if (s_Waiting && s_EchoReceived && !s_Mqtt.Busy())
	{
		s_Waiting = false;
		s_Checked++;
		if (!s_SessionChecked || s_Checked % 10U == 0)
		{
			SysLogPrintf(SysLogGet(), "MQTT QoS 1 echo checked %lu, failures=%lu\r\n",
				(unsigned long)s_Checked, (unsigned long)s_Failures);
		}
		s_SessionChecked = true;
	}
	if (s_Waiting && (uint32_t)(Now - s_SentAt) >= MQTT_DEMO_TIMEOUT_MS)
	{
		MqttDown("30 second PUBACK or echo timeout");
		return;
	}
	if (s_Subscribed && !s_Waiting && !s_Mqtt.Busy() &&
		(uint32_t)(Now - s_SentAt) >= MQTT_DEMO_INTERVAL)
	{
		Publish(Now);
	}
}

// One pass of the pump
static void Process()
{
	bool ready;

#ifdef MQTT_DEMO_TLS_SERVER_NAME
	ProcessTls(NowMs());
#endif
#if MQTT_DEMO_LTE_RECOVERY_TEST
	LteRecoveryProcess(NowMs());
#endif
	ready = NetworkReady();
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
		if (s_Started || s_pIntrf)
		{
			MqttDown("network down");
		}
		return;
	}
	MqttTest(NowMs());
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

int main()
{
	const char *host = MQTT_DEMO_HOST;

	AppEvtHandlerInit(g_AppEvtHandlerQueMem, sizeof(g_AppEvtHandlerQueMem));
	s_Uart.Init(s_UartCfg);
	SysLogInit(SysLogGet(), &s_LogCfg, (DevIntrf_t *)s_Uart, 0, nullptr, 0);
	SysLogPrintf(SysLogGet(), "MQTT QoS 1 echo through %s\r\n", s_NetName);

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

#ifdef MQTT_DEMO_RNG
	s_pRng = MQTT_DEMO_RNG();
#endif
	if (!host || !host[0])
	{
		SysLogPrintf(SysLogGet(), "Set MQTT_DEMO_HOST in board.h\r\n");
	}
	else if (!TimerInit(&s_Timer, &s_TimerCfg))
	{
		SysLogPrintf(SysLogGet(), "Timer initialization failed\r\n");
	}
	else if (!s_pRng || !s_pRng->Enable())
	{
		SysLogPrintf(SysLogGet(), "RNG initialization failed\r\n");
	}
#ifdef MQTT_DEMO_TLS_SERVER_NAME
	else if (!PrepareTls())
	{
		SysLogPrintf(SysLogGet(), "MQTT not started\r\n");
	}
#endif
	else if (!NetworkStart())
	{
		SysLogPrintf(SysLogGet(), "MQTT not started\r\n");
	}
#ifdef MQTT_DEMO_PUMP_TIMER_DEVNO
	else if (!TimerInit(&s_PumpTimer, &s_PumpTimerCfg) ||
			 msTimerEnableTrigger(&s_PumpTimer, MQTT_DEMO_TRIG_PUMP, MQTT_DEMO_PUMP_MS,
								  TIMER_TRIG_TYPE_CONTINUOUS, PumpTimer, nullptr) == 0)
#else
	else if (msTimerEnableTrigger(&s_Timer, MQTT_DEMO_TRIG_PUMP, MQTT_DEMO_PUMP_MS,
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
