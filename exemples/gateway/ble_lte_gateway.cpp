/**-------------------------------------------------------------------------
@example	ble_lte_gateway.cpp

@brief	Forward BLE advertisements and GATT notifications over LTE UDP.

The nRF91 runs the IOsonata Bluetooth host over an HCI UART. The companion
nRF52840 runs IOsonata HciController. A scan callback copies the latest
matching advertisement or characteristic value. The application queue sends those reports
at the configured interval through Lte and SockIntrf. All configuration and
optional PMIC initialization are here and in this example's board.h.

@author	Hoang Nguyen Hoan
@date	Dec. 28, 2026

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
#include <stdio.h>
#include <string.h>

#include "istddef.h"
#include "app_evt_handler.h"
#include "bluetooth/bt_app.h"
#include "bluetooth/bt_adv.h"
#include "bluetooth/bt_adv_mandata.h"
#include "bluetooth/bt_hci_uart.h"
#include "coredev/uart.h"
#include "coredev/timer.h"
#include "lte/lte.h"
#include "net/sock_intrf.h"
#include "syslog.h"
#include "board.h"

#ifdef PMIC_DEV
#include "coredev/i2c.h"
#endif

#define GATEWAY_DATA_MAX		64
#define GATEWAY_MESSAGE_MAX	512
#define GATEWAY_MODEM_TRIG	0
#define GATEWAY_REPORT_TRIG	1
#define GATEWAY_BLE_TRIG		2
#define GATEWAY_WORK_SEND	1U
#define GATEWAY_WORK_RX		2U
#define GATEWAY_WORK_CLOSED	4U
#define GATEWAY_WORK_BLE		8U
#define GATEWAY_WORK_REPORT	16U

static_assert(GATEWAY_MAX_REPORTS > 0 && GATEWAY_MAX_REPORTS <= 32,
	"Choose between 1 and 32 report records");
static_assert(GATEWAY_REPORT_MS > 0 && GATEWAY_STALE_MS > GATEWAY_REPORT_MS &&
	GATEWAY_STALE_MS < 0x80000000U, "The stale interval must exceed the report interval");
static_assert(GATEWAY_COMPANY_ID >= -1 && GATEWAY_COMPANY_ID <= 0xffff,
	"Use a 16-bit company ID, or -1 for any company");

// A record holds the latest advertisement or one characteristic value.
// Address type, source and company/characteristic UUID are part of its key.
typedef struct {
	bool Used;
	bool Dirty;
	uint8_t AddrType;
	uint8_t Addr[6];
	int8_t Rssi;
	bool Notification;
	uint16_t Id;
	uint8_t Len;
	uint8_t Data[GATEWAY_DATA_MAX];
	uint32_t SeenMs;
	uint32_t Reports;
} GatewayReport_t;

static const uint16_t s_GattUuids[] = GATEWAY_GATT_CHARACTERISTICS;
#define GATEWAY_GATT_CHAR_COUNT (sizeof(s_GattUuids) / sizeof(s_GattUuids[0]))
static_assert(GATEWAY_GATT_MAX_PEERS > 0 && GATEWAY_GATT_MAX_PEERS <= 4,
	"Choose between 1 and 4 GATT peers");
static_assert(GATEWAY_GATT_CHAR_COUNT > 0 && GATEWAY_GATT_CHAR_COUNT <= 8,
	"Choose between 1 and 8 notification characteristics");

typedef enum {
	GATEWAY_GATT_FREE,
	GATEWAY_GATT_PENDING,
	GATEWAY_GATT_CONNECTING,
	GATEWAY_GATT_DISCOVER,
	GATEWAY_GATT_DISCOVERING,
	GATEWAY_GATT_SUBSCRIBE,
	GATEWAY_GATT_SUBSCRIBING,
	GATEWAY_GATT_READY,
	GATEWAY_GATT_DISCONNECT,
	GATEWAY_GATT_DISCONNECTING,
	GATEWAY_GATT_BACKOFF,
} GatewayGattState_t;

// Application subscriptions. The IOsonata stack owns the peer/link records.
typedef struct {
	GatewayGattState_t State;
	BtGapPeerAddr_t Addr;
	uint16_t ConnHdl;
	uint16_t Value[GATEWAY_GATT_CHAR_COUNT];
	uint16_t Cccd[GATEWAY_GATT_CHAR_COUNT];
	unsigned Subscribe;
	uint32_t SeenMs;
	uint32_t StateMs;
} GatewayGatt_t;

static void GatewayWork(uint32_t Evt, void *pCtx);
static void GatewayGattWork(void);
static void GatewayGattCandidate(uint8_t AddrType, const uint8_t *pAddr);
static void GatewayScanStart(void);
static int GatewaySocketEvent(DevIntrf_t * const pDev, DEVINTRF_EVT Evt,
	uint8_t *pData, int Len);
static void GatewayLteEvent(LTE_EVT Evt, const LteStatus_t * const pStatus);

alignas(4) uint8_t g_AppEvtHandlerQueMem[APPEVT_HANDLER_QUE_MEMSIZE(16)];
alignas(4) static uint8_t s_ConsoleRxMem[CFIFO_MEMSIZE(64)];
alignas(4) static uint8_t s_ConsoleTxMem[CFIFO_MEMSIZE(2048)];
alignas(4) static uint8_t s_HciRxMem[CFIFO_MEMSIZE(8192)];
alignas(4) static uint8_t s_HciTxMem[CFIFO_MEMSIZE(1024)];
alignas(4) static uint8_t s_LogMem[SYSLOG_MEMSIZE(16, GATEWAY_MESSAGE_MAX + 32)];

static const IOPinCfg_t s_ConsolePins[] = {
	{UART_RX_PORT, UART_RX_PIN, UART_RX_PINOP, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL},
	{UART_TX_PORT, UART_TX_PIN, UART_TX_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
};
static const UARTCfg_t s_ConsoleCfg = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_ConsolePins,
	.NbIOPins = sizeof(s_ConsolePins) / sizeof(s_ConsolePins[0]),
	.Rate = UART_BAUDRATE,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = true,
	.IntPrio = 6,
	.EvtCB = nullptr,
	.bFifoBlocking = true,
	.RxMemSize = sizeof(s_ConsoleRxMem),
	.pRxMem = s_ConsoleRxMem,
	.TxMemSize = sizeof(s_ConsoleTxMem),
	.pTxMem = s_ConsoleTxMem,
	.bDMAMode = true,
};

// The existing IOsonata HCI transport opens this UART during BtAppInit.
static const IOPinCfg_t s_HciPins[] = HCI_UART_PINS;
const UARTCfg_t g_BtHciUartCfg = {
	.DevNo = HCI_UART_DEVNO,
	.pIOPinMap = s_HciPins,
	.NbIOPins = sizeof(s_HciPins) / sizeof(s_HciPins[0]),
	.Rate = HCI_UART_RATE,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = HCI_UART_FLOWCTRL,
	.bIntMode = true,
	.IntPrio = 6,
	.EvtCB = nullptr,
	.bFifoBlocking = true,
	.RxMemSize = sizeof(s_HciRxMem),
	.pRxMem = s_HciRxMem,
	.TxMemSize = sizeof(s_HciTxMem),
	.pTxMem = s_HciTxMem,
	.bDMAMode = true,
};

static const SysLogCfg_t s_LogCfg = {
	.pMem = s_LogMem,
	.MemSize = sizeof(s_LogMem),
	.RecordLen = GATEWAY_MESSAGE_MAX + 32,
	.bBlocking = true,
};
static const TimerCfg_t s_TimerCfg = {
	.DevNo = LTE_TIMER_DEVNO,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 0,
	.IntPrio = 6,
	.EvtHandler = nullptr,
	.bTickInt = false,
};
static TimerDev_t s_Timer;
static UART s_Console;
static SockIntrf s_Socket;

#ifdef PMIC_DEV
// Optional PMIC setup belongs to this example, selected by board.h.
static const IOPinCfg_t s_PmicPins[] = PMIC_I2C_PINS;
static const I2CCfg_t s_PmicI2cCfg = {
	.DevNo = PMIC_I2C_DEVNO,
	.Type = I2CTYPE_STANDARD,
	.Mode = I2CMODE_MASTER,
	.pIOPinMap = s_PmicPins,
	.NbIOPins = sizeof(s_PmicPins) / sizeof(s_PmicPins[0]),
	.Rate = 100000,
	.MaxRetry = 5,
	.AddrType = I2CADDR_TYPE_NORMAL,
	.NbSlaveAddr = 0,
	.SlaveAddr = {0,},
	.bDmaEn = true,
	.bIntEn = false,
	.IntPrio = 6,
	.EvtCB = nullptr,
};
static const PwrMgntCfg_t s_PmicCfg = PMIC_CFG;
static I2C s_PmicI2c;
static PMIC_DEV s_Pmic;
#endif

static BtDevSrvcCache_t s_GattCaches[GATEWAY_GATT_MAX_PEERS];
const BtDevSrvcCacheCfg_t g_BtDevSrvcCacheCfg = {
	s_GattCaches, GATEWAY_GATT_MAX_PEERS
};
static GatewayGatt_t s_Gatt[GATEWAY_GATT_MAX_PEERS];
static GatewayGatt_t *s_pInitiating;
static BtGapConnParams_t s_ConnParams = {
	.IntervalMin = 30.0f,
	.IntervalMax = 75.0f,
	.Latency = 0,
	.Timeout = 4000,
};
static const BtAppCfg_t s_BleCfg = {
	.Role = BTAPP_ROLE_CENTRAL,
	.PeriphDevMax = GATEWAY_GATT_MAX_PEERS,
	.CentralDevMax = 0,
	.pDevName = "BleLteGateway",
	.ConnLedPort = -1,
	.ConnLedPin = -1,
};
static BtGapScanCfg_t s_ScanCfg = {
	.Type = BTSCAN_TYPE_ACTIVE,
	.Param = {
		.Phy = BT_GAP_PHY_1MBITS,
		.Interval = GATEWAY_SCAN_INTERVAL_MS,
		.Duration = GATEWAY_SCAN_WINDOW_MS,
		.Timeout = GATEWAY_GATT_CONNECT_TIMEOUT_SEC,
	},
};
static const LteCfg_t s_LteCfg = {
	.Rat = GATEWAY_RAT,
	.RatPref = GATEWAY_RAT_PREF,
	.bGnss = false,
	.pBand = nullptr,
	.NbBand = 0,
	.pApn = GATEWAY_APN,
	.PdnType = LTE_PDN_IPV4V6,
	.bPsm = true,
	.PsmTau = 3600,
	.PsmActive = 10,
	.EdrxCycle = 0,
	.bRai = false,
	.IntPrio = 6,
	.pTimer = &s_Timer,
	.TimerTrigNo = GATEWAY_MODEM_TRIG,
	.UrcMemSize = 0,
	.EvtHandler = GatewayLteEvent,
	.UrcHandler = nullptr,
};
static const SockIntrfCfg_t s_SocketCfg = {
	.Proto = SOCKINTRF_PROTO_UDP,
	.pHost = GATEWAY_UDP_HOST,
	.Port = GATEWAY_UDP_PORT,
	.LocalPort = 0,
	.SecTag = -1,
	.bPeerVerify = false,
	.Timeout = 1000,
	.EvtCB = GatewaySocketEvent,
};

static GatewayReport_t s_Reports[GATEWAY_MAX_REPORTS];
static uint32_t s_WorkPending;
static bool s_WorkQueued;
static bool s_Scanning;
static bool s_ModemFault;
static uint32_t s_Sequence;
static uint32_t s_TableFull;
static uint32_t s_Oversized;
static uint32_t s_SendMask;
static bool s_ReadSignal;
static char s_Signal[16];

// Supply the existing BLE timeout clock. The stack owns initiation and GATT
// transaction timeouts; the BLE maintenance trigger already wakes every second.
uint32_t BtGattMsTick(void)
{
	return TimerGetMilisecond(&s_Timer);
}

// Called by timer/socket interrupts and application code. A queue refusal
// leaves the pending bits intact; AppCheckStatus retries the submission.
static void GatewayWake(uint32_t Work)
{
	__atomic_fetch_or(&s_WorkPending, Work, __ATOMIC_RELAXED);
	if (!__atomic_exchange_n(&s_WorkQueued, true, __ATOMIC_ACQ_REL))
	{
		if (!AppEvtHandlerQue(0, nullptr, GatewayWork))
		{
			__atomic_store_n(&s_WorkQueued, false, __ATOMIC_RELEASE);
		}
	}
}

static void GatewayScanStart(void)
{
	if (!s_Scanning && !s_ModemFault && s_pInitiating == nullptr && s_SendMask == 0)
	{
		s_Scanning = BtGapScanStart(nullptr, 0);
		if (!s_Scanning)
		{
			SysLogPrintf(SysLogGet(), "BLE scan start failed; retry on the BLE timer\r\n");
		}
	}
}

static void GatewayScanStop(void)
{
	if (s_Scanning)
	{
		BtGapScanStop();
		s_Scanning = false;
	}
}

// All BLE callbacks on this HCI host run from the application queue. Only
// copy readings or change subscription state here; commands run in GatewayWork.
static void GatewayStore(bool Notification, uint16_t Id, uint8_t AddrType,
	const uint8_t *pAddr, int8_t Rssi, const uint8_t *pData, size_t Len)
{
	uint32_t now = TimerGetMilisecond(&s_Timer);
	int available = -1;
	int slot = -1;
	int i;
	GatewayReport_t *dev;

	if (Len > GATEWAY_DATA_MAX)
	{
		s_Oversized++;
		return;
	}
	for (i = 0; i < GATEWAY_MAX_REPORTS; i++)
	{
		dev = &s_Reports[i];
		if (dev->Used && (uint32_t)(now - dev->SeenMs) >= GATEWAY_STALE_MS)
		{
			dev->Used = false;
		}
		if (dev->Used && dev->Notification == Notification && dev->Id == Id &&
			dev->AddrType == AddrType && memcmp(dev->Addr, pAddr, 6) == 0)
		{
			slot = i;
			break;
		}
		if (!dev->Used && available < 0)
		{
			available = i;
		}
	}
	if (slot < 0)
	{
		slot = available;
		if (slot < 0)
		{
			s_TableFull++;
			return;
		}
		s_Reports[slot] = {};
	}
	dev = &s_Reports[slot];
	dev->Used = true;
	dev->Dirty = true;
	dev->Notification = Notification;
	dev->Id = Id;
	dev->AddrType = AddrType;
	memcpy(dev->Addr, pAddr, sizeof(dev->Addr));
	dev->Rssi = Rssi;
	dev->Len = (uint8_t)Len;
	if (Len > 0)
	{
		memcpy(dev->Data, pData, Len);
	}
	dev->SeenMs = now;
	dev->Reports++;
}

static bool GatewayHasService(const uint8_t *pData, size_t Len)
{
	size_t pos = 0;
	size_t size;
	size_t i;
	uint16_t uuid;

	while (pos < Len)
	{
		size = pData[pos];
		if (size == 0 || size >= Len - pos)
		{
			break;
		}
		// Incomplete/complete 16-bit service UUID list (AD types 0x02/0x03).
		if ((pData[pos + 1] == 0x02 || pData[pos + 1] == 0x03) && (size & 1))
		{
			for (i = pos + 2; i < pos + size; i += 2)
			{
				uuid = (uint16_t)pData[i] | ((uint16_t)pData[i + 1] << 8);
				if (uuid == GATEWAY_GATT_SERVICE)
				{
					return true;
				}
			}
		}
		pos += size + 1;
	}
	return false;
}

bool BtAppScanReport(int8_t Rssi, uint8_t AddrType, uint8_t Addr[6],
	size_t AdvLen, uint8_t *pAdvData)
{
	uint8_t manufacturer[255];
	char name[256];
	size_t len;
	uint16_t company;
	bool candidate;

	if (Addr == nullptr || pAdvData == nullptr || AdvLen == 0)
	{
		return true;
	}
	candidate = GatewayHasService(pAdvData, AdvLen);
	if (BtAdvDataGetDevName(pAdvData, AdvLen, name, sizeof(name)) > 0 &&
		strcmp(name, GATEWAY_GATT_NAME) == 0)
	{
		candidate = true;
	}
	len = BtAdvDataGetManData(pAdvData, AdvLen, manufacturer, sizeof(manufacturer));
	if (len >= 3)
	{
		company = (uint16_t)manufacturer[0] | ((uint16_t)manufacturer[1] << 8);
		if (GATEWAY_COMPANY_ID < 0 || company == GATEWAY_COMPANY_ID)
		{
			GatewayStore(false, company, AddrType, Addr, Rssi, manufacturer + 2, len - 2);
		}
	}
	if (candidate)
	{
		GatewayGattCandidate(AddrType, Addr);
	}
	return true;
}

static GatewayGatt_t *GatewayGattFind(uint16_t ConnHdl)
{
	unsigned i;

	for (i = 0; i < GATEWAY_GATT_MAX_PEERS; i++)
	{
		if (s_Gatt[i].State != GATEWAY_GATT_FREE &&
			s_Gatt[i].ConnHdl != BT_CONN_HDL_INVALID && s_Gatt[i].ConnHdl == ConnHdl)
		{
			return &s_Gatt[i];
		}
	}
	return nullptr;
}

static void GatewayGattCandidate(uint8_t AddrType, const uint8_t *pAddr)
{
	uint32_t now = TimerGetMilisecond(&s_Timer);
	GatewayGatt_t *tag = nullptr;
	GatewayGatt_t *available = nullptr;
	unsigned i;

	for (i = 0; i < GATEWAY_GATT_MAX_PEERS; i++)
	{
		if (s_Gatt[i].State != GATEWAY_GATT_FREE && s_Gatt[i].Addr.Type == AddrType &&
			memcmp(s_Gatt[i].Addr.Addr, pAddr, 6) == 0)
		{
			tag = &s_Gatt[i];
			break;
		}
		if (available == nullptr && (s_Gatt[i].State == GATEWAY_GATT_FREE ||
			(s_Gatt[i].State == GATEWAY_GATT_BACKOFF &&
			(uint32_t)(now - s_Gatt[i].SeenMs) >= GATEWAY_STALE_MS)))
		{
			available = &s_Gatt[i];
		}
	}
	if (tag == nullptr)
	{
		tag = available;
		if (tag == nullptr)
		{
			return;
		}
		*tag = {};
		tag->ConnHdl = BT_CONN_HDL_INVALID;
		tag->Addr.Type = AddrType;
		memcpy(tag->Addr.Addr, pAddr, 6);
	}
	tag->SeenMs = now;
	if (tag->State == GATEWAY_GATT_FREE ||
		(tag->State == GATEWAY_GATT_BACKOFF &&
		(uint32_t)(now - tag->StateMs) >= GATEWAY_GATT_RETRY_MS))
	{
		tag->State = GATEWAY_GATT_PENDING;
		GatewayWake(GATEWAY_WORK_BLE);
	}
}

void BtAppEvtConnected(uint16_t ConnHdl)
{
	GatewayGatt_t *tag = s_pInitiating;

	s_pInitiating = nullptr;
	if (tag == nullptr)
	{
		// This central only accepts the connection it requested.
		BtAppDisconnectConn(ConnHdl);
		return;
	}
	tag->ConnHdl = ConnHdl;
	tag->State = GATEWAY_GATT_DISCOVER;
	tag->StateMs = TimerGetMilisecond(&s_Timer);
	SysLogPrintf(SysLogGet(), "GATT connected %02x:%02x:%02x:%02x:%02x:%02x\r\n",
		tag->Addr.Addr[5], tag->Addr.Addr[4], tag->Addr.Addr[3],
		tag->Addr.Addr[2], tag->Addr.Addr[1], tag->Addr.Addr[0]);
	GatewayWake(GATEWAY_WORK_BLE);
}

void BtAppEvtConnectFailed(void)
{
	if (s_pInitiating != nullptr)
	{
		s_pInitiating->State = GATEWAY_GATT_BACKOFF;
		s_pInitiating->StateMs = TimerGetMilisecond(&s_Timer);
		s_pInitiating = nullptr;
	}
	SysLogPrintf(SysLogGet(), "GATT connection failed; retry after a later advertisement\r\n");
	GatewayWake(GATEWAY_WORK_BLE);
}

void BtAppEvtDisconnected(uint16_t ConnHdl)
{
	GatewayGatt_t *tag = GatewayGattFind(ConnHdl);

	if (tag != nullptr)
	{
		tag->ConnHdl = BT_CONN_HDL_INVALID;
		tag->State = GATEWAY_GATT_BACKOFF;
		tag->StateMs = TimerGetMilisecond(&s_Timer);
		tag->Subscribe = 0;
		SysLogPrintf(SysLogGet(), "GATT disconnected; retry after a later advertisement\r\n");
	}
	GatewayWake(GATEWAY_WORK_BLE);
}

void BtDeviceDiscovered(BtDevice_t *pDev)
{
	GatewayGatt_t *tag;
	BtGattDBChar_t *characteristic;
	int service;
	int index;
	unsigned i;

	if (pDev == nullptr)
	{
		return;
	}
	tag = GatewayGattFind(pDev->Conn.Hdl);
	if (tag == nullptr || tag->State != GATEWAY_GATT_DISCOVERING)
	{
		return;
	}
	service = BtDeviceFindService(pDev, GATEWAY_GATT_SERVICE);
	if (service < 0)
	{
		SysLogPrintf(SysLogGet(), "GATT service %04x not found\r\n", GATEWAY_GATT_SERVICE);
		tag->State = GATEWAY_GATT_DISCONNECT;
	}
	else
	{
		for (i = 0; i < GATEWAY_GATT_CHAR_COUNT; i++)
		{
			index = BtDeviceFindCharacteristic(pDev, service, s_GattUuids[i]);
			if (index < 0)
			{
				break;
			}
			characteristic = &pDev->pServices[service].characteristics[index];
			if (!characteristic->characteristic.char_props.notify ||
				characteristic->cccd_handle == BT_ATT_HANDLE_INVALID ||
				characteristic->characteristic.handle_value == BT_ATT_HANDLE_INVALID)
			{
				break;
			}
			tag->Value[i] = characteristic->characteristic.handle_value;
			tag->Cccd[i] = characteristic->cccd_handle;
		}
		if (i == GATEWAY_GATT_CHAR_COUNT)
		{
			tag->Subscribe = 0;
			tag->State = GATEWAY_GATT_SUBSCRIBE;
		}
		else
		{
			SysLogPrintf(SysLogGet(), "GATT characteristic %04x or notification CCCD unavailable\r\n",
				(unsigned)s_GattUuids[i]);
			tag->State = GATEWAY_GATT_DISCONNECT;
		}
	}
	GatewayWake(GATEWAY_WORK_BLE);
}

void BtAppEvtWriteCompleted(uint16_t ConnHdl, bool Success)
{
	GatewayGatt_t *tag = GatewayGattFind(ConnHdl);

	if (tag == nullptr || tag->State != GATEWAY_GATT_SUBSCRIBING)
	{
		return;
	}
	if (!Success)
	{
		SysLogPrintf(SysLogGet(), "GATT subscription rejected\r\n");
		tag->State = GATEWAY_GATT_DISCONNECT;
	}
	else
	{
		tag->Subscribe++;
		if (tag->Subscribe == GATEWAY_GATT_CHAR_COUNT)
		{
			tag->State = GATEWAY_GATT_READY;
			SysLogPrintf(SysLogGet(), "GATT notifications enabled\r\n");
		}
		else
		{
			tag->State = GATEWAY_GATT_SUBSCRIBE;
		}
	}
	GatewayWake(GATEWAY_WORK_BLE);
}

void BtGattClientNotified(uint16_t ConnHdl, uint16_t ValHdl, uint8_t *pData, uint16_t Len)
{
	GatewayGatt_t *tag = GatewayGattFind(ConnHdl);
	unsigned i;

	if (tag == nullptr || (pData == nullptr && Len > 0) ||
		(tag->State != GATEWAY_GATT_SUBSCRIBE && tag->State != GATEWAY_GATT_SUBSCRIBING &&
		tag->State != GATEWAY_GATT_READY))
	{
		return;
	}
	for (i = 0; i < GATEWAY_GATT_CHAR_COUNT; i++)
	{
		if (ValHdl == tag->Value[i] && (i < tag->Subscribe ||
			(i == tag->Subscribe && tag->State == GATEWAY_GATT_SUBSCRIBING)))
		{
			// RSSI from an old advertisement is not the RSSI of this notification.
			GatewayStore(true, s_GattUuids[i], tag->Addr.Type, tag->Addr.Addr, 127, pData, Len);
			break;
		}
	}
}

static void GatewayGattWork(void)
{
	uint32_t now = TimerGetMilisecond(&s_Timer);
	GatewayGatt_t *tag;
	BtDevice_t *peer;
	unsigned i;

	for (i = 0; i < GATEWAY_GATT_MAX_PEERS; i++)
	{
		tag = &s_Gatt[i];
		if (tag->State >= GATEWAY_GATT_DISCOVER && tag->State <= GATEWAY_GATT_SUBSCRIBING &&
			(uint32_t)(now - tag->StateMs) >= GATEWAY_GATT_SETUP_MS)
		{
			SysLogPrintf(SysLogGet(), "GATT discovery/subscription timed out\r\n");
			tag->State = GATEWAY_GATT_DISCONNECT;
		}
		switch (tag->State)
		{
			case GATEWAY_GATT_DISCOVER:
				peer = BtPeerFindByHdl(tag->ConnHdl);
				tag->State = GATEWAY_GATT_DISCOVERING;
				if (peer == nullptr || !BtAppDiscoverDevice(peer))
				{
					tag->State = GATEWAY_GATT_DISCONNECT;
					SysLogPrintf(SysLogGet(), "GATT discovery start failed\r\n");
					GatewayWake(GATEWAY_WORK_BLE);
				}
				break;
			case GATEWAY_GATT_SUBSCRIBE:
				tag->State = GATEWAY_GATT_SUBSCRIBING;
				if (!BtAppEnableNotify(tag->ConnHdl, tag->Cccd[tag->Subscribe]))
				{
					tag->State = GATEWAY_GATT_DISCONNECT;
					SysLogPrintf(SysLogGet(), "GATT subscription start failed\r\n");
					GatewayWake(GATEWAY_WORK_BLE);
				}
				break;
			case GATEWAY_GATT_DISCONNECT:
				tag->State = GATEWAY_GATT_DISCONNECTING;
				BtAppDisconnectConn(tag->ConnHdl);
				break;
			case GATEWAY_GATT_PENDING:
				if ((uint32_t)(now - tag->SeenMs) >= GATEWAY_STALE_MS)
				{
					tag->State = GATEWAY_GATT_FREE;
					break;
				}
				if (s_pInitiating != nullptr || s_SendMask != 0 || s_ModemFault)
				{
					break;
				}
				s_pInitiating = tag;
				tag->State = GATEWAY_GATT_CONNECTING;
				tag->StateMs = now;
				GatewayScanStop();
				SysLogPrintf(SysLogGet(), "GATT connecting %02x:%02x:%02x:%02x:%02x:%02x\r\n",
					tag->Addr.Addr[5], tag->Addr.Addr[4], tag->Addr.Addr[3],
					tag->Addr.Addr[2], tag->Addr.Addr[1], tag->Addr.Addr[0]);
				if (!BtGapConnect(&tag->Addr, &s_ConnParams))
				{
					BtAppEvtConnectFailed();
				}
				break;
			default:
				break;
		}
	}
}

static int GatewayFormat(const GatewayReport_t *pDev, const char *pSignal,
	uint32_t Now, char *pMessage, size_t Size)
{
	static const char hex[] = "0123456789abcdef";
	char data[GATEWAY_DATA_MAX * 2 + 1];
	char rssi[16];
	int len;
	int extra;
	unsigned i;
	uint32_t pressure;
	int16_t temperature;
	uint16_t humidity;

	for (i = 0; i < pDev->Len; i++)
	{
		data[2 * i] = hex[pDev->Data[i] >> 4];
		data[2 * i + 1] = hex[pDev->Data[i] & 15];
	}
	data[2 * pDev->Len] = 0;
	if (pDev->Rssi == 127)
	{
		strcpy(rssi, "unavailable");
	}
	else
	{
		snprintf(rssi, sizeof(rssi), "%d", (int)pDev->Rssi);
	}
	len = snprintf(pMessage, Size,
		"ble source=%s seq=%lu addr_type=%u addr=%02x:%02x:%02x:%02x:%02x:%02x "
		"rssi=%s age_ms=%lu reports=%lu rsrp=%s %s=%04x data=%s",
		pDev->Notification ? "gatt" : "adv", (unsigned long)s_Sequence, (unsigned)pDev->AddrType,
		pDev->Addr[5], pDev->Addr[4], pDev->Addr[3], pDev->Addr[2], pDev->Addr[1], pDev->Addr[0],
		rssi, (unsigned long)(Now - pDev->SeenMs), (unsigned long)pDev->Reports,
		pSignal, pDev->Notification ? "characteristic" : "company", (unsigned)pDev->Id, data);
	if (len < 0 || (size_t)len >= Size)
	{
		return 0;
	}
	// The raw bytes are always present. Decode the documented BlueIO TPH
	// format as well; other manufacturer formats pass through unchanged.
	if (!pDev->Notification && pDev->Id == ISYST_BLUETOOTH_ID && pDev->Len >= 9 &&
		pDev->Data[0] == BT_ADV_MANDATA_TYPE_TPH)
	{
		pressure = (uint32_t)pDev->Data[1] | ((uint32_t)pDev->Data[2] << 8) |
			((uint32_t)pDev->Data[3] << 16) | ((uint32_t)pDev->Data[4] << 24);
		temperature = (int16_t)((uint16_t)pDev->Data[5] | ((uint16_t)pDev->Data[6] << 8));
		humidity = (uint16_t)pDev->Data[7] | ((uint16_t)pDev->Data[8] << 8);
		extra = snprintf(pMessage + len, Size - (size_t)len,
			" pressure_pa=%lu temperature_centi_c=%d humidity_centi_pct=%u",
			(unsigned long)pressure, (int)temperature, (unsigned)humidity);
		if (extra < 0 || (size_t)extra >= Size - (size_t)len)
		{
			return 0;
		}
		len += extra;
	}
	return len;
}

static void GatewayBeginReport(void)
{
	uint32_t now = TimerGetMilisecond(&s_Timer);
	int i;
	GatewayReport_t *dev;

	s_SendMask = 0;
	for (i = 0; i < GATEWAY_MAX_REPORTS; i++)
	{
		dev = &s_Reports[i];
		if (dev->Used && (uint32_t)(now - dev->SeenMs) >= GATEWAY_STALE_MS)
		{
			dev->Used = false;
		}
		if (dev->Used && dev->Dirty)
		{
			s_SendMask |= 1UL << i;
		}
	}
	SysLogPrintf(SysLogGet(), "Gateway: LTE %s, pending %s, table_full=%lu oversized=%lu\r\n",
		LteRegistered() ? "registered" : "searching", s_SendMask ? "yes" : "no",
		(unsigned long)s_TableFull, (unsigned long)s_Oversized);
	if (!LteRegistered())
	{
		s_SendMask = 0;
	}
	s_ReadSignal = true;
	strcpy(s_Signal, "unavailable");
}

static void GatewaySend(void)
{
	char message[GATEWAY_MESSAGE_MAX];
	uint32_t now;
	int rsrp;
	int len;
	int i;
	GatewayReport_t *dev;

	if (s_ModemFault || !LteRegistered() || s_SendMask == 0)
	{
		s_SendMask = 0;
		return;
	}
	// Reduce HCI traffic during blocking DNS/modem calls. Notifications from
	// established links still arrive in the HCI FIFO. Send one datagram per
	// dispatch so the application queue can service them between packets.
	GatewayScanStop();
	if (!s_Socket.Connected() && !s_Socket.Init(s_SocketCfg))
	{
		SysLogPrintf(SysLogGet(), "UDP open failed; retain reports for next interval\r\n");
		s_SendMask = 0;
		return;
	}
	if (s_ReadSignal)
	{
		s_ReadSignal = false;
		if (LteGetSignal(&rsrp, nullptr))
		{
			snprintf(s_Signal, sizeof(s_Signal), "%d", rsrp);
		}
	}
	for (i = 0; i < GATEWAY_MAX_REPORTS; i++)
	{
		if (!(s_SendMask & (1UL << i)))
		{
			continue;
		}
		s_SendMask &= ~(1UL << i);
		dev = &s_Reports[i];
		now = TimerGetMilisecond(&s_Timer);
		if (!dev->Used || !dev->Dirty)
		{
			continue;
		}
		if ((uint32_t)(now - dev->SeenMs) >= GATEWAY_STALE_MS)
		{
			dev->Used = false;
			continue;
		}
		len = GatewayFormat(dev, s_Signal, now, message, sizeof(message));
		if (len <= 0)
		{
			SysLogPrintf(SysLogGet(), "Report does not fit; retained\r\n");
			continue;
		}
		if (s_Socket.Tx(0, (const uint8_t *)message, len) != len)
		{
			SysLogPrintf(SysLogGet(), "UDP send failed; retain reports for next interval\r\n");
			s_Socket.Close();
			s_SendMask = 0;
			return;
		}
		dev->Dirty = false;
		s_Sequence++;
		SysLogPrintf(SysLogGet(), "Sent %d: %s\r\n", len, message);
		break;
	}
	if (s_SendMask != 0)
	{
		GatewayWake(GATEWAY_WORK_SEND);
	}
}

static void GatewayReceive(void)
{
	uint8_t data[GATEWAY_MESSAGE_MAX + 1];
	int len;
	int i;

	// Bound each dispatch so queued BLE and LTE events keep running.
	for (i = 0; i < 4; i++)
	{
		len = s_Socket.Rx(0, data, sizeof(data) - 1);
		if (len <= 0)
		{
			return;
		}
		data[len] = 0;
		SysLogPrintf(SysLogGet(), "Received %d: %s\r\n", len, (char *)data);
	}
	GatewayWake(GATEWAY_WORK_RX);
}

static void GatewayWork(uint32_t Evt, void *pCtx)
{
	uint32_t work = __atomic_exchange_n(&s_WorkPending, 0U, __ATOMIC_ACQ_REL);

	(void)Evt;
	(void)pCtx;
	__atomic_store_n(&s_WorkQueued, false, __ATOMIC_RELEASE);
	if (work & GATEWAY_WORK_RX)
	{
		GatewayReceive();
	}
	if ((work & GATEWAY_WORK_CLOSED) && !s_Socket.Connected())
	{
		s_Socket.Close();
	}
	if (work & GATEWAY_WORK_REPORT)
	{
		GatewayBeginReport();
	}
	if (work & (GATEWAY_WORK_REPORT | GATEWAY_WORK_SEND))
	{
		GatewaySend();
	}
	if (work & GATEWAY_WORK_BLE)
	{
		GatewayGattWork();
	}
	GatewayScanStart();
}

static void GatewayReportTimer(TimerDev_t * const pTimer, int TrigNo, void * const pCtx)
{
	(void)pTimer;
	(void)TrigNo;
	(void)pCtx;
	GatewayWake(GATEWAY_WORK_REPORT);
}

static void GatewayBleTimer(TimerDev_t * const pTimer, int TrigNo, void * const pCtx)
{
	(void)pTimer;
	(void)TrigNo;
	(void)pCtx;
	GatewayWake(GATEWAY_WORK_BLE);
}

static int GatewaySocketEvent(DevIntrf_t * const pDev, DEVINTRF_EVT Evt,
	uint8_t *pData, int Len)
{
	(void)pDev;
	(void)pData;
	(void)Len;
	if (Evt == DEVINTRF_EVT_RX_DATA)
	{
		GatewayWake(GATEWAY_WORK_RX);
	}
	else if (Evt == DEVINTRF_EVT_STATECHG)
	{
		GatewayWake(GATEWAY_WORK_CLOSED);
	}
	return 0;
}

static void GatewayLteEvent(LTE_EVT Evt, const LteStatus_t * const pStatus)
{
	switch (Evt)
	{
		case LTE_EVT_REGISTERED:
			s_ModemFault = false;
			SysLogPrintf(SysLogGet(), "LTE registered %s\r\n",
				pStatus->RegStat == LTE_REG_ROAMING ? "roaming" : "home");
			GatewayWake(GATEWAY_WORK_REPORT | GATEWAY_WORK_BLE);
			break;
		case LTE_EVT_UNREGISTERED:
			SysLogPrintf(SysLogGet(), "LTE registration lost; retaining latest reports\r\n");
			s_Socket.Close();
			break;
		case LTE_EVT_REG_STATE:
			SysLogPrintf(SysLogGet(), "LTE registration state %d\r\n", (int)pStatus->RegStat);
			break;
		case LTE_EVT_MODEM_FAULT:
			s_ModemFault = true;
			s_SendMask = 0;
			GatewayScanStop();
			s_Socket.Close();
			SysLogPrintf(SysLogGet(), "Modem fault; LTE subsystem will restart it\r\n");
			break;
		default:
			break;
	}
}

bool AppCheckStatus(void)
{
	BtAppCheckStatus();
	LteCheckStatus();
	if (__atomic_load_n(&s_WorkPending, __ATOMIC_ACQUIRE) != 0)
	{
		GatewayWake(0);
	}
	return __atomic_load_n(&s_WorkPending, __ATOMIC_ACQUIRE) == 0 &&
		!__atomic_load_n(&s_WorkQueued, __ATOMIC_ACQUIRE) && !AppEvtHandlerPending();
}

int main()
{
	if (!AppEvtHandlerInit(g_AppEvtHandlerQueMem, sizeof(g_AppEvtHandlerQueMem)) ||
		!s_Console.Init(s_ConsoleCfg))
	{
		return 1;
	}
	if (!SysLogInitNoTimer(SysLogGet(), &s_LogCfg, (DevIntrf_t *)s_Console, 0, 0))
	{
		return 1;
	}
	SysLogPrintf(SysLogGet(), "BleLteGateway: BLE advertisements and GATT notifications to LTE UDP\r\n");

#ifdef PMIC_DEV
	if (!s_PmicI2c.Init(s_PmicI2cCfg))
	{
		SysLogPrintf(SysLogGet(), "PMIC I2C initialization failed; stopped\r\n");
		return 1;
	}
	if (!s_Pmic.Init(s_PmicCfg, &s_PmicI2c))
	{
		SysLogPrintf(SysLogGet(), "PMIC initialization failed; stopped\r\n");
		return 1;
	}
#if defined(PMIC_INPUT_CURRENT_MA) && PMIC_INPUT_CURRENT_MA > 0
	if (!s_Pmic.SetInputCurrentLimit(PMIC_INPUT_CURRENT_MA))
	{
		SysLogPrintf(SysLogGet(), "PMIC input-current setup failed; stopped\r\n");
		return 1;
	}
	SysLogPrintf(SysLogGet(), "PMIC ready; input-current limit %u mA\r\n",
		(unsigned)PMIC_INPUT_CURRENT_MA);
#else
	SysLogPrintf(SysLogGet(), "PMIC ready\r\n");
#endif
#endif

	if (!TimerInit(&s_Timer, &s_TimerCfg))
	{
		SysLogPrintf(SysLogGet(), "Timer initialization failed; stopped\r\n");
		return 1;
	}
	if (!BtAppInit(&s_BleCfg) || !BtAppConnInit() || !BtAppScanInit(&s_ScanCfg))
	{
		SysLogPrintf(SysLogGet(), "BLE initialization failed; check HciController firmware and UART pins\r\n");
		return 1;
	}
	if (!LteInit(&s_LteCfg))
	{
		SysLogPrintf(SysLogGet(), "LTE initialization failed; stopped\r\n");
		return 1;
	}
	if (msTimerEnableTrigger(&s_Timer, GATEWAY_REPORT_TRIG, GATEWAY_REPORT_MS,
		TIMER_TRIG_TYPE_CONTINUOUS, GatewayReportTimer, nullptr) == 0 ||
		msTimerEnableTrigger(&s_Timer, GATEWAY_BLE_TRIG, 1000,
		TIMER_TRIG_TYPE_CONTINUOUS, GatewayBleTimer, nullptr) == 0)
	{
		SysLogPrintf(SysLogGet(), "Report timer failed; stopped\r\n");
		LteDisconnect();
		return 1;
	}
	GatewayScanStart();
	SysLogPrintf(SysLogGet(), "UDP %s:%u, report interval %lu ms, report slots %u\r\n",
		GATEWAY_UDP_HOST, (unsigned)GATEWAY_UDP_PORT,
		(unsigned long)GATEWAY_REPORT_MS, (unsigned)GATEWAY_MAX_REPORTS);
	AppRun();
	return 0;
}
