/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * AssetTracker: GNSS position reports through LTE and MQTT/TLS.
 *
 * board.h selects the receiver, modem, broker and optional PMIC. All startup
 * and application state are here. LTE owns modem startup and fault recovery.
 * Interrupts queue work; GNSS, MQTT and socket operations run through AppRun.
 * One report is kept in RAM until PUBACK or expiry. QoS 1 can deliver duplicates;
 * seq identifies retries within this boot. No persistent offline history.
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "app_evt_handler.h"
#include "coredev/interrupt.h"
#include "coredev/timer.h"
#include "coredev/uart.h"
#include "gnss/gnss.h"
#include "lte/lte.h"
#include "net/mqtt.h"
#include "net/sock_intrf.h"
#include "syslog.h"
#include "board.h"
#ifdef PMIC_DEV
#include "coredev/i2c.h"
#endif

#define TRACKER_MODEM_TRIG	0
#define TRACKER_WORK_TRIG	1
#define TRACKER_RETRY_MIN_MS	5000U
#define TRACKER_RETRY_MAX_MS	60000U
#define TRACKER_PAYLOAD_SIZE	512

static_assert(TRACKER_REPORT_MS > 0 && TRACKER_REPORT_MS < 0x80000000U, "report period");
static_assert(TRACKER_FIX_MAX_AGE_MS > 0 && TRACKER_FIX_MAX_AGE_MS < 0x80000000U, "fix age");
static_assert(TRACKER_REPORT_MAX_AGE_MS > 0 && TRACKER_REPORT_MAX_AGE_MS < 0x80000000U, "report age");

static void TrackerWork(uint32_t Evt, void *pCtx);
static void TrackerQueue();
static void TrackerLteEvent(LTE_EVT Evt, const LteStatus_t * const pStatus);
static void TrackerGnssEvent(Gnss * const pGnss, GNSS_EVT Evt, const GnssStatus_t * const pStatus);
static int TrackerGnssIntrfEvent(DevIntrf_t * const pDev, DEVINTRF_EVT Evt, uint8_t *pData, int Len);
static int TrackerSocketEvent(DevIntrf_t * const pDev, DEVINTRF_EVT Evt, uint8_t *pData, int Len);

alignas(4) uint8_t g_AppEvtHandlerQueMem[APPEVT_HANDLER_QUE_MEMSIZE(8)];
static const IOPinCfg_t s_UartPins[] = UART_PINS;
static const UARTCfg_t s_UartCfg = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_UartPins,
	.NbIOPins = sizeof(s_UartPins) / sizeof(IOPinCfg_t),
	.Rate = UART_BAUDRATE,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = true,
	.IntPrio = 6,
	.EvtCB = nullptr,
	.bFifoBlocking = true,
	.RxMemSize = 0,
	.pRxMem = nullptr,
	.TxMemSize = 0,
	.pTxMem = nullptr,
	.bDMAMode = true,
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

static const TimerCfg_t s_TimerCfg = {
	.DevNo = TRACKER_TIMER_DEVNO,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 0,
	.IntPrio = IRQ_PRIO_LOW,
	.EvtHandler = nullptr,
	.bTickInt = false,
};
static Timer s_Timer;
static const LteCfg_t s_LteCfg = {
	.Rat = TRACKER_LTE_RAT,
	.RatPref = TRACKER_LTE_RAT_PREF,
	.bGnss = true,
	.pBand = nullptr,
	.NbBand = 0,
	.pApn = TRACKER_APN,
	.PdnType = LTE_PDN_IPV4V6,
	.bPsm = false,
	.PsmTau = 0,
	.PsmActive = 0,
	.EdrxCycle = 0,
	.bRai = false,
	.IntPrio = IRQ_PRIO_LOW,
	.pTimer = s_Timer,
	.TimerTrigNo = TRACKER_MODEM_TRIG,
	.UrcMemSize = 0,
	.EvtHandler = TrackerLteEvent,
	.UrcHandler = nullptr,
};
#ifdef GNSS_CMD_LIST
static const char * const s_GnssCmd[] = GNSS_CMD_LIST;
#endif
static const GnssCfg_t s_GnssCfg = {
	.DevAddr = 0,
	.SysMask = 0,
	.FixInterval = TRACKER_FIX_INTERVAL,
	.FixTimeout = TRACKER_FIX_TIMEOUT,
	.Dyn = GNSS_DYN_GENERAL,
#ifdef GNSS_CMD_LIST
	.ppCmd = s_GnssCmd,
	.NbCmd = sizeof(s_GnssCmd) / sizeof(s_GnssCmd[0]),
#else
	.ppCmd = nullptr,
	.NbCmd = 0,
#endif
	.EvtHandler = TrackerGnssEvent,
};
static const GNSS_INTRF_CFG_T s_GnssIntrfCfg = GNSS_INTRF_CFG(s_Timer, TRACKER_MODEM_TRIG, TrackerGnssIntrfEvent);
static const SockIntrfCfg_t s_SocketCfg = {
	.Proto = SOCKINTRF_PROTO_TLS,
	.pHost = TRACKER_HOST,
	.Port = TRACKER_PORT,
	.LocalPort = 0,
	.SecTag = TRACKER_TLS_SEC_TAG,
	.bPeerVerify = true,
	.Timeout = 100,
	.EvtCB = TrackerSocketEvent,
};
static UART s_Uart;
alignas(4) static uint8_t s_LogMem[SYSLOG_MEMSIZE(8, 160)];
static const SysLogCfg_t s_LogCfg = {
	.pMem = s_LogMem,
	.MemSize = sizeof(s_LogMem),
	.RecordLen = 160,
	.bBlocking = true,
};
static GNSS_INTRF s_GnssIntrf;
static GNSS_RECEIVER s_Gnss;
static SockIntrf s_Socket;
static MqttDev_t s_Mqtt = {};
static GnssFix_t s_Fix;
static uint32_t s_FixCount;
static uint32_t s_Sequence;
static uint32_t s_ReportAt;
static uint32_t s_RetryAt;
static uint32_t s_RetryMs = TRACKER_RETRY_MIN_MS;
static uint32_t s_GnssRetryAt;
static char s_Payload[TRACKER_PAYLOAD_SIZE];
static int s_PayloadLen;
static bool s_HaveFix;
static bool s_GnssStarted;
static bool s_ModemReady;
static bool s_GnssBlocked;
static bool s_ReportPending;
static bool s_WaitPuback;
static bool s_Started;
static volatile bool s_WorkPending;
static volatile bool s_WorkQueued;

// All deadlines are shorter than half the range of the millisecond counter.
static bool TrackerDue(uint32_t Now, uint32_t Deadline)
{
	return (int32_t)(Now - Deadline) >= 0;
}

// Coalesce IRQ/timer requests and retain work when the shared queue is full.
static void TrackerQueue()
{
	uint32_t state = DisableInterrupt();

	s_WorkPending = true;
	if (!s_WorkQueued)
	{
		s_WorkQueued = AppEvtHandlerQue(0, nullptr, TrackerWork);
	}
	EnableInterrupt(state);
}

bool AppCheckStatus()
{
	LteCheckStatus();
	GnssCheckStatus();
	if (s_WorkPending)
	{
		TrackerQueue();
	}
	return !s_WorkPending;
}

static void TrackerTimer(TimerDev_t *pTimer, int TrigNo, void *pCtx)
{
	(void)pTimer;
	(void)TrigNo;
	(void)pCtx;
	TrackerQueue();
}

static int TrackerSocketEvent(DevIntrf_t * const pDev, DEVINTRF_EVT Evt, uint8_t *pData, int Len)
{
	(void)pDev;
	(void)Evt;
	(void)pData;
	(void)Len;
	TrackerQueue();
	return 0;
}

static int TrackerGnssIntrfEvent(DevIntrf_t * const pDev, DEVINTRF_EVT Evt, uint8_t *pData, int Len)
{
	(void)pDev;
	return s_Gnss.IntrfEvtHandler(Evt, pData, Len);
}

static void TrackerGnssEvent(Gnss * const pGnss, GNSS_EVT Evt, const GnssStatus_t * const pStatus)
{
	(void)pGnss;
	if (!s_GnssStarted || !s_ModemReady)
	{
		return;
	}
	// The driver retains the last valid fix even if a later no-fix update was
	// coalesced with it. Its timestamp is acquisition time, not callback time.
	if (pStatus->NbFix != s_FixCount)
	{
		s_FixCount = pStatus->NbFix;
		s_Fix = pStatus->Fix;
		s_HaveFix = isfinite(s_Fix.Lat) && isfinite(s_Fix.Lon) &&
			s_Fix.Lat >= -90.0 && s_Fix.Lat <= 90.0 &&
			s_Fix.Lon >= -180.0 && s_Fix.Lon <= 180.0;
	}
	if (pStatus->bBlocked != s_GnssBlocked)
	{
		s_GnssBlocked = pStatus->bBlocked;
		SysLogPrintf(SysLogGet(), "GNSS %s\r\n", s_GnssBlocked ? "held off by LTE" : "radio available");
	}
	if (Evt == GNSS_EVT_FAULT)
	{
		s_GnssStarted = false;
		s_HaveFix = false;
		s_GnssRetryAt = s_Timer.mSecond() + TRACKER_RETRY_MIN_MS;
	}
}

static void TrackerClose()
{
	MqttReset(&s_Mqtt);
	s_Socket.Close();
	s_WaitPuback = false;
}

static void TrackerRetry(const char *pReason)
{
	TrackerClose();
	s_RetryAt = s_Timer.mSecond() + s_RetryMs;
	SysLogPrintf(SysLogGet(), "MQTT %s; retry in %lu s\r\n", pReason, (unsigned long)(s_RetryMs / 1000U));
	if (s_RetryMs < TRACKER_RETRY_MAX_MS)
	{
		s_RetryMs *= 2U;
		if (s_RetryMs > TRACKER_RETRY_MAX_MS)
		{
			s_RetryMs = TRACKER_RETRY_MAX_MS;
		}
	}
}

static void TrackerLteEvent(LTE_EVT Evt, const LteStatus_t * const pStatus)
{
	(void)pStatus;
	if (Evt == LTE_EVT_MODEM_FAULT)
	{
		// LTE will restart its modem. IPC Init must not start it first and take
		// ownership of its fault handler. Rebind GNSS only after LTE is active.
		s_ModemReady = false;
		s_GnssStarted = false;
		s_HaveFix = false;
		s_GnssBlocked = false;
		s_GnssRetryAt = s_Timer.mSecond() + TRACKER_RETRY_MIN_MS;
		SysLogPrintf(SysLogGet(), "Modem fault; waiting for LTE recovery\r\n");
	}
	if (Evt == LTE_EVT_MODEM_FAULT || Evt == LTE_EVT_UNREGISTERED)
	{
		TrackerRetry("network down");
	}
	else if (Evt == LTE_EVT_REGISTERED)
	{
		SysLogPrintf(SysLogGet(), "LTE registered\r\n");
	}
	TrackerQueue();
}

// Do not wait for network registration: GNSS is useful outside coverage too.
static void TrackerStartGnss(uint32_t Now)
{
	char response[48];
	const char *value;
	int mode = -1;

	if (s_GnssStarted || !TrackerDue(Now, s_GnssRetryAt))
	{
		return;
	}
	s_GnssRetryAt = Now + TRACKER_RETRY_MIN_MS;
	if (!s_ModemReady)
	{
		if (LteAtCmd("AT+CFUN?", response, sizeof(response)) != 0)
		{
			return;
		}
		value = strstr(response, "+CFUN:");
		if (!value || sscanf(value, "+CFUN: %d", &mode) != 1 || mode != 1)
		{
			return;
		}
		s_ModemReady = true;
	}
	if (!s_GnssIntrf.Init(s_GnssIntrfCfg) || !s_Gnss.Init(s_GnssCfg, &s_GnssIntrf, &s_Timer))
	{
		SysLogPrintf(SysLogGet(), "GNSS start failed; retrying\r\n");
		return;
	}
	s_GnssStarted = true;
	s_FixCount = 0;
	s_HaveFix = false;
	s_GnssBlocked = false;
	SysLogPrintf(SysLogGet(), "GNSS searching; needs a view of the sky\r\n");
}

// Call only for finite, bounded values. Avoid printf's optional float support.
static void TrackerNumber(char *pBuf, size_t Size, double Value, unsigned Scale, int Decimals)
{
	bool negative = Value < 0;
	uint32_t magnitude = (uint32_t)((negative ? -Value : Value) * Scale + 0.5);

	snprintf(pBuf, Size, "%s%lu.%0*lu", negative && magnitude ? "-" : "",
		(unsigned long)(magnitude / Scale), Decimals, (unsigned long)(magnitude % Scale));
}

static bool TrackerReport()
{
	char lat[24] = "null";
	char lon[24] = "null";
	char acc[24] = "null";
	char ageText[24] = "null";
	char utc[32] = "null";
	char signal[16] = "null";
	uint64_t time;
	uint64_t age = 0;
	uint32_t now;
	int rsrp;
	bool valid;
	const GnssTime_t *date = &s_Fix.Time;

	if (LteGetSignal(&rsrp, nullptr))
	{
		snprintf(signal, sizeof(signal), "%d", rsrp);
	}
	now = s_Timer.mSecond();
	time = s_Timer.nSecond() / 1000ULL;
	if (s_HaveFix && time >= s_Fix.Timestamp)
	{
		age = (time - s_Fix.Timestamp) / 1000ULL;
		snprintf(ageText, sizeof(ageText), "%llu", (unsigned long long)age);
	}
	valid = s_HaveFix && time >= s_Fix.Timestamp && age <= TRACKER_FIX_MAX_AGE_MS;
	if (valid)
	{
		TrackerNumber(lat, sizeof(lat), s_Fix.Lat, 10000000U, 7);
		TrackerNumber(lon, sizeof(lon), s_Fix.Lon, 10000000U, 7);
		if (isfinite(s_Fix.PosAccH) && s_Fix.PosAccH >= 0 && s_Fix.PosAccH < 1000000)
		{
			TrackerNumber(acc, sizeof(acc), s_Fix.PosAccH, 10U, 1);
		}
		if (date->Year >= 2000 && date->Year <= 9999 && date->Month >= 1 && date->Month <= 12 &&
			date->Day >= 1 && date->Day <= 31 && date->Hour <= 23 && date->Min <= 59 && date->Sec <= 60)
		{
			snprintf(utc, sizeof(utc), "\"%04u-%02u-%02uT%02u:%02u:%02uZ\"",
				(unsigned)date->Year, (unsigned)date->Month, (unsigned)date->Day,
				(unsigned)date->Hour, (unsigned)date->Min, (unsigned)date->Sec);
		}
	}
	s_Sequence++;
	s_PayloadLen = snprintf(s_Payload, sizeof(s_Payload),
		"{\"seq\":%lu,\"uptime_ms\":%lu,\"fix_valid\":%s,\"fix_age_ms\":%s,"
		"\"utc\":%s,\"latitude\":%s,\"longitude\":%s,\"accuracy_m\":%s,"
		"\"rsrp_dbm\":%s,\"gnss\":\"%s\"}",
		(unsigned long)s_Sequence, (unsigned long)now, valid ? "true" : "false", ageText,
		utc, lat, lon, acc, signal, !s_GnssStarted ? "unavailable" : s_GnssBlocked ? "blocked" : "running");
	s_ReportAt = now;
	s_ReportPending = s_PayloadLen > 0 && s_PayloadLen < (int)sizeof(s_Payload);
	return s_ReportPending;
}

static bool TrackerOpen()
{
	const char *password = TRACKER_PASSWORD;
	MqttCfg_t cfg = {
		.pClientId = TRACKER_CLIENT_ID,
		.pUsername = TRACKER_USERNAME,
		.pPassword = (const uint8_t *)password,
		.PasswordLen = password ? strlen(password) : 0,
		.KeepAlive = TRACKER_MQTT_KEEPALIVE,
		.Timeout = TRACKER_MQTT_TIMEOUT_MS,
	};

	if (!s_Socket.Init(s_SocketCfg))
	{
		return false;
	}
	((DevIntrf_t *)s_Socket)->MaxRetry = 0;
	return MqttInit(&s_Mqtt, &cfg, (DevIntrf_t *)s_Socket, s_Timer.mSecond());
}

// MQTT consumes a fragment per Process call. Drain available fragments with
// a bounded foreground budget, continuing through the queue if still busy.
static void TrackerMqtt()
{
	unsigned count;
	size_t tx;
	size_t rx;
	MQTT_STATE state;
	uint8_t pending;
	bool progress = false;

	for (count = 0; count < 8; count++)
	{
		tx = s_Mqtt.TxOffset;
		rx = s_Mqtt.RxCount;
		state = s_Mqtt.State;
		pending = s_Mqtt.PendingType;
		MqttProcess(&s_Mqtt, s_Timer.mSecond(), s_Socket.Connected());
		progress = tx != s_Mqtt.TxOffset || rx != s_Mqtt.RxCount || state != s_Mqtt.State ||
			pending != s_Mqtt.PendingType || s_Mqtt.bMessage;
		if (s_Mqtt.bMessage)
		{
			MqttRelease(&s_Mqtt);
		}
		if (s_Mqtt.State == MQTT_FAILED || s_Mqtt.State == MQTT_CLOSED || !progress)
		{
			break;
		}
	}
	if (count == 8 && progress)
	{
		TrackerQueue();
	}
}

static void TrackerProcess()
{
	uint32_t now = s_Timer.mSecond();

	if (!s_Started)
	{
		return;
	}
	TrackerStartGnss(now);
	if (!LteRegistered())
	{
		return;
	}
	if (s_Mqtt.State == MQTT_IDLE)
	{
		if (!TrackerDue(now, s_RetryAt))
		{
			return;
		}
		if (!TrackerOpen())
		{
			TrackerRetry("TLS/connect failed");
			return;
		}
	}
	TrackerMqtt();
	now = s_Timer.mSecond();
	if (s_Mqtt.State == MQTT_FAILED || s_Mqtt.State == MQTT_CLOSED)
	{
		SysLogPrintf(SysLogGet(), "MQTT error %u\r\n", (unsigned)s_Mqtt.Error);
		TrackerRetry("session ended");
		return;
	}
	if (s_WaitPuback && !MqttBusy(&s_Mqtt))
	{
		s_ReportPending = false;
		s_WaitPuback = false;
		s_RetryMs = TRACKER_RETRY_MIN_MS;
		SysLogPrintf(SysLogGet(), "Report %lu acknowledged\r\n", (unsigned long)s_Sequence);
	}
	if (s_ReportPending && (uint32_t)(now - s_ReportAt) >= TRACKER_REPORT_MAX_AGE_MS)
	{
		SysLogPrintf(SysLogGet(), "Report %lu expired\r\n", (unsigned long)s_Sequence);
		s_ReportPending = false;
		s_ReportAt = now - TRACKER_REPORT_MS;
		if (s_WaitPuback)
		{
			TrackerRetry("report expired");
			return;
		}
	}
	if (MqttBusy(&s_Mqtt))
	{
		return;
	}
	if (!s_ReportPending && (uint32_t)(now - s_ReportAt) >= TRACKER_REPORT_MS && !TrackerReport())
	{
		TrackerRetry("report too long");
		return;
	}
	if (s_ReportPending && !s_WaitPuback)
	{
		if (!MqttPublish(&s_Mqtt, TRACKER_TOPIC, (const uint8_t *)s_Payload, (size_t)s_PayloadLen, 1, false, s_Timer.mSecond()))
		{
			TrackerRetry("publish refused");
			return;
		}
		s_WaitPuback = true;
		TrackerQueue();
	}
}

static void TrackerWork(uint32_t Evt, void *pCtx)
{
	uint32_t state = DisableInterrupt();

	(void)Evt;
	(void)pCtx;
	s_WorkQueued = false;
	s_WorkPending = false;
	EnableInterrupt(state);
	TrackerProcess();
}

static bool TrackerCredentials()
{
	const char *ca = TRACKER_TLS_CA_CERT;
	bool present;

	// The modem accepts credential changes with the radio off. GNSS has not
	// started yet. This check is done once per application boot, not reconnect.
	if (!LteDisconnect())
	{
		return false;
	}
	present = SockIntrfCredExists(TRACKER_TLS_SEC_TAG, SOCKINTRF_CRED_CA_CERT);
	if (!present || TRACKER_TLS_REPLACE_CA)
	{
		if (!ca || !ca[0] || !SockIntrfCredWrite(TRACKER_TLS_SEC_TAG, SOCKINTRF_CRED_CA_CERT, ca) ||
			!SockIntrfCredExists(TRACKER_TLS_SEC_TAG, SOCKINTRF_CRED_CA_CERT))
		{
			return false;
		}
	}
	return LteConnect();
}

int main()
{
	const char *host = TRACKER_HOST;
	const char *client = TRACKER_CLIENT_ID;
	const char *topic = TRACKER_TOPIC;

	AppEvtHandlerInit(g_AppEvtHandlerQueMem, sizeof(g_AppEvtHandlerQueMem));
	s_Uart.Init(s_UartCfg);
	SysLogInit(SysLogGet(), &s_LogCfg, (DevIntrf_t *)s_Uart, 0, nullptr, 0);
	SysLogPrintf(SysLogGet(), "AssetTracker\r\n");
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

	if (!host || !host[0] || !client || !client[0] || !topic || !topic[0] ||
		strchr(topic, '+') || strchr(topic, '#') || strlen(topic) > 192)
	{
		SysLogPrintf(SysLogGet(), "Set broker, client ID and publish topic in board.h\r\n");
		return 1;
	}
	if (!s_Timer.Init(s_TimerCfg) || !LteInit(&s_LteCfg))
	{
		SysLogPrintf(SysLogGet(), "Timer or LTE initialization failed\r\n");
		return 1;
	}
	if (!TrackerCredentials())
	{
		SysLogPrintf(SysLogGet(), "TLS credential setup failed; check board.h and modem tag\r\n");
		LteDisconnect();
		return 1;
	}
	if (!msTimerEnableTrigger(s_Timer, TRACKER_WORK_TRIG, 1000, TIMER_TRIG_TYPE_CONTINUOUS, TrackerTimer, nullptr))
	{
		SysLogPrintf(SysLogGet(), "Application timer failed\r\n");
		LteDisconnect();
		return 1;
	}
	s_ModemReady = true;
	s_Started = true;
	s_RetryAt = s_Timer.mSecond();
	s_GnssRetryAt = s_RetryAt;
	s_ReportAt = s_RetryAt - TRACKER_REPORT_MS;
	TrackerStartGnss(s_RetryAt);
	TrackerQueue();
	SysLogPrintf(SysLogGet(), "Waiting for LTE; MQTT/TLS QoS 1 reports every %lu s\r\n",
		(unsigned long)(TRACKER_REPORT_MS / 1000U));
	AppRun();
	return 0;
}
