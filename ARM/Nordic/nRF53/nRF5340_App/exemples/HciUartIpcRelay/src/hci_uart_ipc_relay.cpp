/**-------------------------------------------------------------------------
@example	hci_uart_ipc_relay.cpp

@brief	Thingy:91 X UART H:4 to network-core IPC relay with USB console.

The nRF9151 owns the BLE host. This application forwards packets unchanged
using BtHciH4 and the packet rings of IpcIntrf. HciController owns and formats
those rings on the network core. UART0 remains a transparent USB CDC console.
All forwarding runs from the application event queue, with fixed buffers.

@author	Hoang Nguyen Hoan
@date	January 2, 2027

@license	MIT, Copyright (c) 2027, I-SYST inc.
----------------------------------------------------------------------------*/
#include <string.h>

#include "app_evt_handler.h"
#include "bluetooth/bt_hci_h4.h"
#include "bluetooth/bt_hci_ipc.h"
#include "coredev/interrupt.h"
#include "coredev/system_core_clock.h"
#include "coredev/uart.h"
#include "usb/usb.h"
#include "usb/usbd_cdc.h"
#include "iopinctrl.h"
#include "board.h"

McuOsc_t g_McuOsc = MCUOSC;

static_assert(BT_HCI_H4_PKT_MAXLEN <= BT_HCI_IPC_PKT_MAXLEN,
	"UART H4 packets must fit the controller IPC slots");

extern uint8_t __start_ipc0[];
extern uint8_t __stop_ipc0[];

static void RelaySchedule(void);
static void RelayProcess(uint32_t Event, void *pContext);
static int RelayIntrfEvent(DevIntrf_t * const pIntrf, DEVINTRF_EVT Event,
	uint8_t *pData, int Length);
static void RelayPacket(BtHciH4Dev_t * const pDev, uint8_t Type,
	uint8_t *pPacket, uint16_t Length);
static int RelayTxRoom(BtHciH4Dev_t * const pDev);
static void RelayUsbEvent(int DevNo, UsbEvt_t Event);

alignas(4) static uint8_t s_HciRxMem[CFIFO_MEMSIZE(4096)];
alignas(4) static uint8_t s_HciTxMem[CFIFO_MEMSIZE(2048)];
alignas(4) static uint8_t s_ConsoleRxMem[CFIFO_MEMSIZE(4096)];
alignas(4) static uint8_t s_ConsoleTxMem[CFIFO_MEMSIZE(1024)];
alignas(4) static uint8_t s_PacketMem[BT_HCI_H4_PKTMEM_SIZE(8)];
alignas(4) static uint8_t s_CdcRxMem[USB_INTRF_RXMEM_SIZE(8,
	USB_CTRLR_PKT_LEN_MAX(USB_DEVNO, BULK))];
alignas(4) static uint8_t s_CdcTxMem[CFIFO_MEMSIZE(1024)];
alignas(4) uint8_t g_AppEvtHandlerQueMem[APPEVT_HANDLER_QUE_MEMSIZE(16)];

static const IOPinCfg_t s_HciPins[] = HCI_UART_PINS;
static const IOPinCfg_t s_ConsolePins[] = CONSOLE_UART_PINS;

static const UARTCfg_t s_HciCfg = {
	.DevNo = HCI_UART_DEVNO,
	.pIOPinMap = s_HciPins,
	.NbIOPins = sizeof(s_HciPins) / sizeof(s_HciPins[0]),
	.Rate = HCI_UART_RATE,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = true,
	.IntPrio = IRQ_PRIO_LOW,
	.EvtCB = RelayIntrfEvent,
	.bFifoBlocking = true,
	.RxMemSize = sizeof(s_HciRxMem),
	.pRxMem = s_HciRxMem,
	.TxMemSize = sizeof(s_HciTxMem),
	.pTxMem = s_HciTxMem,
	.bDMAMode = true,
};

static const UARTCfg_t s_ConsoleCfg = {
	.DevNo = CONSOLE_UART_DEVNO,
	.pIOPinMap = s_ConsolePins,
	.NbIOPins = sizeof(s_ConsolePins) / sizeof(s_ConsolePins[0]),
	.Rate = CONSOLE_UART_RATE,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = true,
	.IntPrio = IRQ_PRIO_LOW,
	.EvtCB = RelayIntrfEvent,
	.bFifoBlocking = true,
	.RxMemSize = sizeof(s_ConsoleRxMem),
	.pRxMem = s_ConsoleRxMem,
	.TxMemSize = sizeof(s_ConsoleTxMem),
	.pTxMem = s_ConsoleTxMem,
	.bDMAMode = true,
};

static const UsbdCdcCfg_t s_CdcCfg = {
	.DevNo = USB_DEVNO,
	.bBlocking = true,
	.RxFifoMemSize = sizeof(s_CdcRxMem),
	.pRxFifoMem = s_CdcRxMem,
	.TxFifoMemSize = sizeof(s_CdcTxMem),
	.pTxFifoMem = s_CdcTxMem,
	.EvtCB = RelayIntrfEvent,
};

static const UsbCfg_t s_UsbCfg = {
	.DevNo = USB_DEVNO,
	.Mode = USB_MODE_DEVICE,
	.Vid = 0x1209,
	.Pid = 0x0001,
	.DevVer = 0x0100,
	.pManufacturer = "I-SYST",
	.pProduct = "IOsonata Thingy91X Relay",
	.pSerial = nullptr,
	.pFuncName = "nRF9151 console",
	.IntPrio = 6,
	.pIOPinMap = nullptr,
	.NbIOPins = 0,
	.DeviceClass = USB_DEVCLASS_MISC,
	.DeviceSubClass = 2U,
	.DeviceProtocol = 1U,
	.bSelfPowered = false,
	.bRemoteWakeup = false,
	.bLowPowerSuspend = false,
	.MaxPower = 100,
	.EvtHandler = RelayUsbEvent,
};

static UARTDev_t s_HciUart;
static UARTDev_t s_ConsoleUart;
static IpcIntrfDev_t s_Ipc;
static BtHciH4Dev_t s_H4;
static UsbdCdc s_Cdc;

// Length is the number of unsent bytes; Offset advances only after acceptance.
typedef struct {
	uint8_t Data[1 + BT_HCI_IPC_PKT_MAXLEN];
	int Length;
	int Offset;
} RelayPacket_t;

typedef struct {
	uint8_t Data[USB_CTRLR_PKT_LEN_MAX(USB_DEVNO, BULK)];
	int Length;
	int Offset;
} ConsoleBuffer_t;

static RelayPacket_t s_ToController;
static RelayPacket_t s_ToHost;
static ConsoleBuffer_t s_ToConsole;
static ConsoleBuffer_t s_ToUsb;
static bool s_Started;
static bool s_Queued;
static bool s_Dirty;
static bool s_IpcUp;
static uint32_t s_ConsoleRate = CONSOLE_UART_RATE;
static uint32_t s_IpcBadPacketCount;

static void RelaySchedule(void)
{
	bool expected = false;

	__atomic_store_n(&s_Dirty, true, __ATOMIC_RELEASE);
	if (!__atomic_load_n(&s_Started, __ATOMIC_ACQUIRE) ||
		!__atomic_compare_exchange_n(&s_Queued, &expected, true, false,
			__ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
	{
		return;
	}
	if (!AppEvtHandlerQue(0, nullptr, RelayProcess))
	{
		// AppCheckStatus retries once the application queue has room.
		__atomic_store_n(&s_Queued, false, __ATOMIC_RELEASE);
	}
}

static int RelayIntrfEvent(DevIntrf_t * const, DEVINTRF_EVT,
	uint8_t *, int)
{
	RelaySchedule();
	return 0;
}

static void RelayUsbEvent(int DevNo, UsbEvt_t Event)
{
	if (Event == USB_EVT_DETACHED)
	{
		// Release the USB connection through its normal lifecycle. CDC then
		// closes DTR and the console waits in its UART FIFO until reopened.
		UsbDisable(DevNo);
	}
	// UsbProcess retries enable on the next attach, including power-ready.
	RelaySchedule();
}

static int RelayTxRoom(BtHciH4Dev_t * const)
{
	return CFifoAvail(s_HciUart.hTxFifo);
}

static void RelayPacket(BtHciH4Dev_t * const, uint8_t Type,
	uint8_t *pPacket, uint16_t Length)
{
	// Process is called for one packet only when this holding buffer is free.
	s_ToController.Data[0] = Type;
	memcpy(s_ToController.Data + 1, pPacket, Length);
	s_ToController.Length = Length + 1;
}

static bool RelayToController(void)
{
	int sent;

	if (s_ToController.Length == 0)
	{
		BtHciH4Process(&s_H4, 1);
	}
	if (s_ToController.Length == 0 || !s_IpcUp)
	{
		return false;
	}
	// Use IpcIntrf's packet write directly. A full ring arms its TX_READY
	// notification. There is no waiting here and the packet stays buffered.
	sent = DeviceIntrfTx(&s_Ipc.DevIntrf, 0, s_ToController.Data,
		s_ToController.Length);
	if (sent != s_ToController.Length)
	{
		return false;
	}
	s_ToController.Length = 0;
	return true;
}

static bool RelayToHost(void)
{
	int sent;
	uint32_t dropped;

	if (s_ToHost.Length == 0 && s_IpcUp)
	{
		dropped = s_Ipc.RxDropCnt;
		s_ToHost.Length = DeviceIntrfRx(&s_Ipc.DevIntrf, 0,
			s_ToHost.Data, sizeof(s_ToHost.Data));
		s_ToHost.Offset = 0;
		if (s_ToHost.Length == 0 && s_Ipc.RxDropCnt != dropped)
		{
			// A corrupt slot length was consumed by IpcIntrf. Continue with
			// the next slot without waiting for another controller interrupt.
			return true;
		}
		if (s_ToHost.Length > 0 && !BtHciH4PktCheck(s_ToHost.Data[0],
			s_ToHost.Data + 1, s_ToHost.Length - 1, BT_HCI_IPC_PKT_MAXLEN))
		{
			s_IpcBadPacketCount++;
			s_ToHost.Length = 0;
			return true;
		}
	}
	if (s_ToHost.Length <= 0)
	{
		return false;
	}
	// The IPC slot already includes the H:4 type byte. Preserve it and any
	// unwritten tail, including when the UART accepts only part of a packet.
	sent = UARTTx(&s_HciUart, s_ToHost.Data + s_ToHost.Offset,
		s_ToHost.Length);
	if (sent <= 0)
	{
		return false;
	}
	s_ToHost.Offset += sent;
	s_ToHost.Length -= sent;
	return true;
}

static void ConsoleLineCoding(void)
{
	const UsbCdcLineCoding_t *pCoding = s_Cdc.LineCoding();

	if (pCoding != nullptr && pCoding->dwDTERate != 0U &&
		pCoding->dwDTERate != s_ConsoleRate)
	{
		s_ConsoleRate = pCoding->dwDTERate;
		UARTSetRate(&s_ConsoleUart, s_ConsoleRate);
	}
}

static bool ConsoleToUart(void)
{
	int sent;

	if (s_ToConsole.Length == 0)
	{
		s_ToConsole.Length = s_Cdc.Rx(0, s_ToConsole.Data,
			sizeof(s_ToConsole.Data));
		s_ToConsole.Offset = 0;
	}
	if (s_ToConsole.Length <= 0)
	{
		return false;
	}
	sent = UARTTx(&s_ConsoleUart, s_ToConsole.Data + s_ToConsole.Offset,
		s_ToConsole.Length);
	if (sent <= 0)
	{
		return false;
	}
	s_ToConsole.Offset += sent;
	s_ToConsole.Length -= sent;
	return true;
}

static bool ConsoleToUsb(void)
{
	int sent;

	if (!s_Cdc.IsPortOpen())
	{
		// Keep the boot banner in the UART FIFO until the terminal opens.
		return false;
	}
	if (s_ToUsb.Length == 0)
	{
		s_ToUsb.Length = UARTRx(&s_ConsoleUart, s_ToUsb.Data,
			sizeof(s_ToUsb.Data));
		s_ToUsb.Offset = 0;
	}
	if (s_ToUsb.Length <= 0)
	{
		return false;
	}
	sent = s_Cdc.Tx(0, s_ToUsb.Data + s_ToUsb.Offset, s_ToUsb.Length);
	if (sent <= 0)
	{
		return false;
	}
	s_ToUsb.Offset += sent;
	s_ToUsb.Length -= sent;
	return true;
}

static void RelayProcess(uint32_t, void *)
{
	bool progress = false;
	int i;

	__atomic_store_n(&s_Queued, false, __ATOMIC_RELEASE);
	__atomic_store_n(&s_Dirty, false, __ATOMIC_RELEASE);
	ConsoleLineCoding();
	for (i = 0; i < 4; i++)
	{
		progress = RelayToController();
		progress |= RelayToHost();
		progress |= ConsoleToUart();
		progress |= ConsoleToUsb();
		if (!progress)
		{
			break;
		}
	}
	if (progress)
	{
		// Yield to USB and other queued work after four passes.
		RelaySchedule();
	}
}

bool AppCheckStatus(void)
{
	bool up;

	UsbCheckStatus();
	if (__atomic_load_n(&s_Started, __ATOMIC_ACQUIRE))
	{
		ConsoleLineCoding();
		up = IpcIntrfIsUp(&s_Ipc) &&
			s_Ipc.TxBlk == BT_HCI_IPC_BLKSIZE &&
			s_Ipc.RxBlk == BT_HCI_IPC_BLKSIZE;
		if (up != s_IpcUp)
		{
			s_IpcUp = up;
			RelaySchedule();
		}
		if (__atomic_load_n(&s_Dirty, __ATOMIC_ACQUIRE))
		{
			RelaySchedule();
		}
	}
	// A controller's initial format signal can contain no RX data. AppRun
	// checks status after that interrupt too, so startup needs no timer.
	return !AppEvtHandlerPending();
}

int main(void)
{
	BtHciH4Cfg_t h4 = {};
	IpcIntrfCfg_t ipc = {};

	if ((uintptr_t)__start_ipc0 != HCI_IPC_MEM_ADDR ||
		(uintptr_t)__stop_ipc0 - (uintptr_t)__start_ipc0 != HCI_IPC_MEM_SIZE)
	{
		return 1;
	}
	if (!AppEvtHandlerInit(g_AppEvtHandlerQueMem, sizeof(g_AppEvtHandlerQueMem)) ||
		!UARTInit(&s_ConsoleUart, &s_ConsoleCfg) ||
		!UARTInit(&s_HciUart, &s_HciCfg))
	{
		return 2;
	}
	s_ConsoleUart.DevIntrf.MaxRetry = 1;
	s_HciUart.DevIntrf.MaxRetry = 1;
	h4.pPhyIntrf = &s_HciUart.DevIntrf;
	h4.pPktMem = s_PacketMem;
	h4.PktMemSize = sizeof(s_PacketMem);
	h4.RxHandler = RelayPacket;
	h4.TxRoom = RelayTxRoom;
	// No CmdRspHandler: all packets remain in their original order.
	if (!BtHciH4Init(&s_H4, &h4) || !UsbInit(&s_UsbCfg) || !s_Cdc.Init(s_CdcCfg))
	{
		return 3;
	}
	// No cable is a normal battery-powered start. USB owns attach retries.
	UsbEnable(USB_DEVNO);

	IOPinClear(RF_ENABLE_PORT, RF_ENABLE_PIN);
	IOPinConfig(RF_ENABLE_PORT, RF_ENABLE_PIN, 0, IOPINDIR_OUTPUT,
		IOPINRES_NONE, IOPINTYPE_NORMAL);
	if (!SystemLowFreqClockEnable())
	{
		return 4;
	}
	ipc.pMemBlk = __start_ipc0;
	ipc.MemSize = HCI_IPC_MEM_SIZE;
	ipc.bOwner = false;
	ipc.TxChan = HCI_IPC_TX_CHAN;
	ipc.RxChan = HCI_IPC_RX_CHAN;
	ipc.IntPrio = HCI_IPC_IRQ_PRIORITY;
	ipc.EvtCB = RelayIntrfEvent;
	// The existing MCU IPC port grants shared RAM access and starts the
	// network core. Its controller remains the sole owner of the rings.
	if (!IpcIntrfInit(&s_Ipc, &ipc))
	{
		return 5;
	}
	s_Ipc.DevIntrf.MaxRetry = 1;
	__atomic_store_n(&s_Started, true, __ATOMIC_RELEASE);
	AppCheckStatus();
	RelaySchedule();
	AppRun();
	return 0;
}
