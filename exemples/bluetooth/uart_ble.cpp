/**-------------------------------------------------------------------------
@example	ble_security_demo.cpp

@brief	BLE security association-model demo over UART/BLE

This application demo shows UART Rx/Tx over BLE custom service using EHAL library.
For evaluating power consumption of the UART, the button 1 is used to enable/disable it.
Security and pairing demonstrations are in ble_security_demo.cpp.

@author	Hoang Nguyen Hoan
@date	Feb. 4, 2017

@license

Copyright (c) 2017, I-SYST inc., all rights reserved

Permission to use, copy, modify, and distribute this software for any purpose
with or without fee is hereby granted, provided that the above copyright
notice and this permission notice appear in all copies, and none of the
names : I-SYST or its contributors may be used to endorse or
promote products derived from this software without specific prior written
permission.

For info or contributing contact : hnhoan at i-syst dot com

THIS SOFTWARE IS PROVIDED BY THE REGENTS AND CONTRIBUTORS ``AS IS'' AND ANY
EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE REGENTS OR CONTRIBUTORS BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

----------------------------------------------------------------------------*/

#include <string.h>

#include "istddef.h"
#include "bluetooth/bt_app.h"
#include "bluetooth/bt_gatt.h"
#include "bluetooth/blueio_blesrvc.h"
#include "coredev/uart.h"
#include "coredev/system_core_clock.h"
#include "coredev/iopincfg.h"
#include "iopinctrl.h"
#include "app_evt_handler.h"
#include "coredev/interrupt.h"

#include "board.h"

// Enable only for the connected clock test in exemples/misc/hfxo_test_ble.md.
// Its log shares the UART with the data stream.
#ifndef UART_BLE_CLOCK_TEST
#define UART_BLE_CLOCK_TEST		0
#endif

#if UART_BLE_CLOCK_TEST
#include "syslog.h"
#endif

#ifdef CORE_PINS
static const IOPinCoreCfg_t s_CorePins[] = CORE_PINS;
#endif

#ifndef UART_DEVNO
#define UART_DEVNO					0
#endif

#ifndef BUT1_INT
#define BUT1_INT					0
#endif

#define DEVICE_NAME					"UARTDemo"

#define PACKET_SIZE					20

#define MANUFACTURER_NAME			"I-SYST inc."
#define MODEL_NAME					"Generic"

#define MANUFACTURER_ID				ISYST_BLUETOOTH_ID
#define ORG_UNIQUE_ID				ISYST_BLUETOOTH_ID

#define APP_ADV_INTERVAL			64	// in msec

#define APP_ADV_TIMEOUT				0	// in msec

#define MIN_CONN_INTERVAL			10	// in msec
#define MAX_CONN_INTERVAL			40	// in msec

#define BLE_UART_UUID_BASE			BLUEIO_UUID_BASE

#define BLE_UART_UUID_SERVICE		BLUEIO_UUID_UART_SERVICE		//!< BlueIO default service
#define BLE_UART_UUID_TX_CHAR		BLUEIO_UUID_UART_TX_CHAR		//!< Data characteristic
#define BLE_UART_UUID_RX_CHAR		BLUEIO_UUID_UART_RX_CHAR		//!< Command control characteristic

void UartTxSrvcCallback(BtGattChar_t *pChar, uint8_t *pData, int Offset, int Len);
static void UartNotifyEnabled(BtGattChar_t *pChar, bool Enable, uint16_t ConnHdl);
static void UartNotifyComplete(BtGattChar_t *pChar, int CharIdx);

#ifdef MCU_OSC
McuOsc_t g_McuOsc = MCU_OSC;
#endif

static const BtUuidArr_t s_AdvUuid = {
	.BaseIdx = 1,
	.Type = BT_UUID_TYPE_16,
	.Count = 1,
	.Uuid16 = {BLE_UART_UUID_SERVICE,}
};

static const char s_RxCharDescString[] = {
	"UART Rx characteristic",
};

static const char s_TxCharDescString[] = {
	"UART Tx characteristic",
};

uint8_t g_ManData[8];

/// Characteristic definitions
BtGattChar_t g_UartChars[] = {
	// Read + Notify (server-pushed value, peer can also subscribe)
	BT_CHAR(BLE_UART_UUID_RX_CHAR, PACKET_SIZE,
			BT_GATT_CHAR_PROP_READ | BT_GATT_CHAR_PROP_NOTIFY,
			s_RxCharDescString,
			.SetNotifCB = UartNotifyEnabled,
			.TxCompleteCB = UartNotifyComplete),
	// Write Without Response (command sink, callback consumes)
	BT_CHAR(BLE_UART_UUID_TX_CHAR, PACKET_SIZE,
			BT_GATT_CHAR_PROP_WRITE_WORESP,
			s_TxCharDescString,
			.WrCB = UartTxSrvcCallback),
};

uint8_t g_LWrBuffer[512];

/// Service definition
BtGattSrvc_t g_UartBleSrvc = BT_SRVC_CUSTOM(BLE_UART_UUID_BASE,
											BLE_UART_UUID_SERVICE,
											g_UartChars);

const BtAppDevInfo_t s_UartBleDevDesc = {
	MODEL_NAME,       		// Model name
	MANUFACTURER_NAME,		// Manufacturer name
	"123",					// Serial number string
	"0.0",					// Firmware version string
	"0.0",					// Hardware version string
};

uint8_t g_AdvLong[] = "1234567890abcdefghijklmnopqrstuvwxyz`!@#$%^&*()_+\0";

const BtAppCfg_t s_BleAppCfg = {
	.Role = BTAPP_ROLE_PERIPHERAL,
	.PeriphDevMax = 0, 				// Max peripheral devices we connect to as central
	.CentralDevMax = 2, 				// Max central devices we serve as peripheral; keep advertising after the first
	.pDevName = DEVICE_NAME,			// Device name
	.VendorId = ISYST_BLUETOOTH_ID,		// PnP Bluetooth/USB vendor id
	.ProductId = 1,						// PnP Product ID
	.ProductVer = 0,					// Pnp prod version
	.Appearance = 0,
	.pDevInfo = &s_UartBleDevDesc,
	.pAdvManData = g_ManData,			// Manufacture specific data to advertise
	.AdvManDataLen = sizeof(g_ManData),	// Length of manufacture specific data
	.pSrManData = NULL,
	.SrManDataLen = 0,
	.SecType = BTGAP_SECTYPE_NONE,
	.SecExchg = BTAPP_SECEXCHG_NONE,
	.bCompleteUuidList = false,
	.pAdvUuid = &s_AdvUuid,      			// Service uuids to advertise
	.AdvInterval = APP_ADV_INTERVAL,	// Advertising interval in msec
	.AdvTimeout = APP_ADV_TIMEOUT,		// Advertising timeout in sec
	.AdvSlowInterval = 0,				// Slow advertising interval, if > 0, fallback to
										// slow interval on adv timeout and advertise until connected
	.ConnIntervalMin = MIN_CONN_INTERVAL,
	.ConnIntervalMax = MAX_CONN_INTERVAL,
	.ConnLedPort = CONNECT_LED_PORT,// Led port nuber
	.ConnLedPin = CONNECT_LED_PIN,// Led pin number
	.ConnLedActLevel = CONNECT_LED_LOGIC,
	.TxPower = 0,						// Tx power
	// .SDEvtHandler removed for compatibility with older BtAppCfg_t definitions
	.pLongWrPoolMem = g_LWrBuffer,		// Long-write reassembly pool (split across peer slots)
	.LongWrPoolMemSize = sizeof(g_LWrBuffer),
};

// Board IO tables and UART state, grouped ahead of the first function.
static const IOPinCfg_t s_LedPins[] = LED_PINS;

static int s_NbLedPins = sizeof(s_LedPins) / sizeof(IOPinCfg_t);

static const IOPinCfg_t s_ButPins[] = BUTTON_PINS;

static int s_NbButPins = sizeof(s_ButPins) / sizeof(IOPinCfg_t);

int g_DelayCnt = 0;
volatile bool g_bUartState = false;
int UartEvthandler(DevIntrf_t *pDev, DEVINTRF_EVT EvtId, uint8_t *pBuffer, int BufferLen);

#define UARTFIFOSIZE				CFIFO_MEMSIZE(256)

static uint8_t s_UartRxFifo[UARTFIFOSIZE];
static uint8_t s_UartTxFifo[UARTFIFOSIZE];

/// UART pins definitions
static IOPinCfg_t s_UartPins[] = UART_PINS;

/// UART configuration
const UARTCfg_t g_UartCfg = {
	.DevNo = UART_DEVNO,				// Device number zero based
	.pIOPinMap = s_UartPins,				// UART assigned pins
	.NbIOPins = sizeof(s_UartPins) / sizeof(IOPinCfg_t),	// Total number of UART pins used
	.Rate = 1000000,						// Baudrate
	.DataBits = 8,						// Data bits
	.Parity = UART_PARITY_NONE,			// Parity
	.StopBits = 1,						// Stop bit
	.FlowControl = UART_FLWCTRL_NONE,	// Flow control
	.bIntMode = true,					// Interrupt mode
	.IntPrio = IRQ_PRIO_LOW,			// Interrupt priority
	.EvtCB = UartEvthandler,		// UART event handler
	.bFifoBlocking = true,				// Blocking FIFO
	.RxMemSize = UARTFIFOSIZE,
	.pRxMem = s_UartRxFifo,
	.TxMemSize = UARTFIFOSIZE,
	.pTxMem = s_UartTxFifo,
};

/// UART object instance
UART g_Uart;

// Pending stays set through queue refusal until the callback runs.
static volatile bool s_bUartRxPending = false;

void UartRxChedHandler(uint32_t Evt, void *pCtx);

static uint8_t s_UartRxBuff[PACKET_SIZE];
static int s_UartRxBuffLen = 0;

#if UART_BLE_CLOCK_TEST
// SysLog store. With the UART attached at init, each record goes out as it
// is logged. 16 records of 128 bytes, non blocking, so a burst the UART
// cannot keep up with drops the oldest lines rather than the newest.
alignas(4) static uint8_t s_SysLogMem[SYSLOG_MEMSIZE(16, 128)];

static const SysLogCfg_t s_SysLogCfg = {
	.pMem = s_SysLogMem,
	.MemSize = sizeof(s_SysLogMem),
	.RecordLen = 128,
	.bBlocking = false
};

static volatile bool s_bSysLogFlushPending = false;
static void SysLogFlushEvt(uint32_t Evt, void *pCtx);

static uint32_t s_ClockCheckCount;
static uint32_t s_ClockCheckFailures;
static uint32_t s_ClockGATTWrites;
static volatile bool s_bClockCheckPending;
static bool s_bClockCheckQueued;
#endif

static void UartRxQue(void)
{
	uint32_t state = DisableInterrupt();

	if (s_bUartRxPending == false)
	{
		s_bUartRxPending = true;
		(void)AppEvtHandlerQue(0, nullptr, UartRxChedHandler);
	}
	EnableInterrupt(state);
}

#if UART_BLE_CLOCK_TEST
static void SysLogFlushQue(void)
{
	uint32_t state = DisableInterrupt();

	if (s_bSysLogFlushPending == false)
	{
		s_bSysLogFlushPending = true;
		(void)AppEvtHandlerQue(0, nullptr, SysLogFlushEvt);
	}
	EnableInterrupt(state);
}

// Exercise the shared oscillator while BLE writes are being processed.
// Queue the requests so a GATT callback does not wait for crystal startup.
static void ClockCheckEvt(uint32_t Evt, void *pCtx)
{
	bool first;
	bool second;

	(void)Evt;
	(void)pCtx;
	s_bClockCheckQueued = false;
	s_bClockCheckPending = false;
	first = SystemHighFreqClockEnable();
	second = first && SystemHighFreqClockEnable();
	if (second)
	{
		SystemHighFreqClockDisable();
	}
	if (first)
	{
		SystemHighFreqClockDisable();
	}
	s_ClockCheckCount++;
	if (!first || !second)
	{
		s_ClockCheckFailures++;
	}
	if (s_ClockCheckCount == 1U || s_ClockCheckCount % 8U == 0U ||
		!first || !second)
	{
		SysLogPrintf(SysLogGet(), "BLE clock requests: %u checks, %u failures\r\n",
			(unsigned)s_ClockCheckCount, (unsigned)s_ClockCheckFailures);
	}
}
#endif

void UartTxSrvcCallback(BtGattChar_t *pChar, uint8_t *pData, int Offset, int Len)
{
	(void)pChar;
	(void)Offset;
	g_Uart.Tx(pData, Len);
#if UART_BLE_CLOCK_TEST
	s_ClockGATTWrites++;
	if (s_ClockGATTWrites == 1U)
	{
		SysLogPrintf(SysLogGet(), "BLE GATT write received\r\n");
	}
	if (!s_bClockCheckPending)
	{
		s_bClockCheckPending = true;
		s_bClockCheckQueued = AppEvtHandlerQue(0U, nullptr, ClockCheckEvt);
	}
#endif
}

void BtAppPeriphEvtHandler(uint32_t Evt, void * const pCtx)
{
	//BtGattEvtHandler(Evt, pCtx);
}

void BtAppInitUserServices()
{
	bool res;
	res = BtGattSrvcAdd(&g_UartBleSrvc);
}

void ButEvent(int IntNo, void *pCtx)
{
	if (IntNo == BUT1_INT)
	{
		if (g_bUartState == false)
		{
			g_Uart.Enable();
			g_bUartState = true;
		}
		else
		{
			g_Uart.Disable();
			g_bUartState = false;
		}
	}
}

void HardwareInit()
{
	g_bUartState = g_Uart.Init(g_UartCfg);

#if UART_BLE_CLOCK_TEST
	// Route SysLog to the same UART so the SMP/ATT stack traces (SMP_TRACE,
	// DEBUG_PRINTF) appear here alongside the application output. Without this
	// the stack pairs/runs silently and no trace is seen.
	SysLogInit(SysLogGet(), &s_SysLogCfg, (DevIntrf_t *)g_Uart, 0,
			   nullptr, 0);
#endif

	IOPinCfg(s_LedPins, s_NbLedPins);

	for (int i = 0; i < s_NbLedPins; i++)
	{
		IOPinSet(s_LedPins[i].PortNo, s_LedPins[i].PinNo);
	}

	IOPinCfg(s_ButPins, s_NbButPins);

	IOPinEnableInterrupt(BUT1_INT, IRQ_PRIO_LOW, s_ButPins[0].PortNo,
						 s_ButPins[0].PinNo, IOPINSENSE_LOW_TRANSITION, ButEvent, NULL);
}

void BtAppInitUserData()
{
}

// A link can be up before the peer enables notifications.
static void UartNotifyEnabled(BtGattChar_t *pChar, bool Enable, uint16_t ConnHdl)
{
	(void)pChar;
	(void)ConnHdl;
	if (Enable)
	{
		UartRxQue();
	}
}

static void UartNotifyComplete(BtGattChar_t *pChar, int CharIdx)
{
	(void)pChar;
	(void)CharIdx;
#if defined(BLE_NOTIFY_LED_PORT) && defined(BLE_NOTIFY_LED_PIN)
	IOPinToggle(BLE_NOTIFY_LED_PORT, BLE_NOTIFY_LED_PIN);
#endif
	UartRxQue();
}

void UartRxChedHandler(uint32_t Evt, void *pCtx)
{
	(void)Evt;
	(void)pCtx;
	s_bUartRxPending = false;
	if (s_UartRxBuffLen <= 0)
	{
		s_UartRxBuffLen = g_Uart.Rx(s_UartRxBuff, sizeof(s_UartRxBuff));
#if defined(UART_RX_LED_PORT) && defined(UART_RX_LED_PIN)
		if (s_UartRxBuffLen > 0)
		{
			IOPinToggle(UART_RX_LED_PORT, UART_RX_LED_PIN);
		}
#endif
	}
	if (s_UartRxBuffLen > 0 &&
		BtAppNotify(&g_UartChars[0], s_UartRxBuff, (uint16_t)s_UartRxBuffLen))
	{
		s_UartRxBuffLen = 0;
		// Coalesced UART events can leave more than one packet in the FIFO.
		UartRxQue();
	}
}

#if UART_BLE_CLOCK_TEST
static void SysLogFlushEvt(uint32_t Evt, void *pCtx)
{
	(void)Evt;
	(void)pCtx;
	s_bSysLogFlushPending = false;
	(void)SysLogFlush(SysLogGet());
}
#endif

int UartEvthandler(DevIntrf_t *pDev, DEVINTRF_EVT EvtId, uint8_t *pBuffer, int BufferLen)
{
	(void)pDev;
	(void)pBuffer;
	(void)BufferLen;

	switch (EvtId)
	{
		case DEVINTRF_EVT_RX_TIMEOUT:
		case DEVINTRF_EVT_RX_DATA:
			UartRxQue();
			break;
		case DEVINTRF_EVT_TX_READY:
#if UART_BLE_CLOCK_TEST
			if (CFifoPeek(SysLogGet()->hFifo) != nullptr)
			{
				SysLogFlushQue();
			}
#endif
			break;
		case DEVINTRF_EVT_STATECHG:
			break;
	}

	return 0;
}

//
// Print a greeting message on standard output and exit.
//
// On embedded platforms this might require semi-hosting or similar.
//
// For example, for toolchains derived from GNU Tools for Embedded,
// to enable semi-hosting, the following was added to the linker:
//
// --specs=rdimon.specs -Wl,--start-group -lgcc -lc -lm -lrdimon -Wl,--end-group
//
// Adjust it for other toolchains.
//

int main()
{

#ifdef CORE_PINS
	if (!IOPinCoreCfg(s_CorePins, sizeof(s_CorePins) / sizeof(s_CorePins[0])))
	{
		return 1;
	}
#endif

	HardwareInit();

	g_Uart.printf("UART over BLE\r\n");

	//g_Uart.Disable();

	if (!BtAppInit(&s_BleAppCfg))
	{
		g_Uart.printf("BtAppInit failed\r\n");
		while (true)
		{
			__NOP();
		}
	}

	AppRun();

	// AppRun is not expected to return. Keep embedded startup from falling
	// through newlib exit if it ever does.
	g_Uart.printf("AppRun returned\r\n");
	while (true)
	{
		__NOP();
	}
}

bool AppCheckStatus(void)
{
	uint32_t state;
	bool idle;

	BtAppCheckStatus();

	// Retry work if the queue was full, before the application sleeps.
	state = DisableInterrupt();

	if (AppEvtHandlerPending() == false)
	{
		if (s_bUartRxPending)
		{
			(void)AppEvtHandlerQue(0, nullptr, UartRxChedHandler);
		}
#if UART_BLE_CLOCK_TEST
		if (s_bSysLogFlushPending)
		{
			(void)AppEvtHandlerQue(0, nullptr, SysLogFlushEvt);
		}
		if (s_bClockCheckPending && !s_bClockCheckQueued)
		{
			s_bClockCheckQueued = AppEvtHandlerQue(0U, nullptr, ClockCheckEvt);
		}
#endif
	}
	idle = s_bUartRxPending == false &&
#if UART_BLE_CLOCK_TEST
		s_bSysLogFlushPending == false &&
		!s_bClockCheckPending &&
#endif
		AppEvtHandlerPending() == false;
	EnableInterrupt(state);
	return idle;
}
