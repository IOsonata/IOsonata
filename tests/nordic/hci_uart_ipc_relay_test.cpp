/**-------------------------------------------------------------------------
@file	hci_uart_ipc_relay_test.cpp
@brief	Relay application with production H4, IPC, USB CDC and event queue.
@author	Hoang Nguyen Hoan
@date	January 2, 2027
@license	MIT, Copyright (c) 2027, I-SYST inc.
----------------------------------------------------------------------------*/
#include <cassert>
#include <cstdio>
#include <vector>
#include <algorithm>

#define main RelayFirmwareMain
#include "../../ARM/Nordic/nRF53/nRF5340_App/exemples/HciUartIpcRelay/src/hci_uart_ipc_relay.cpp"
#undef main
#include "../bluetooth/host/ipc_sync_port.h"

static bool g_Vbus = true;
static unsigned g_BulkEp;
static bool g_UsbActive;
static std::vector<uint8_t> g_UsbWire;
static std::vector<uint8_t> g_UsbPending;
static UsbCtrlrEpHandler_t g_Handlers[16];
static void *g_Contexts[16];
static uint8_t *g_OutBuffer;
static uint32_t g_Rates[2];
static IpcIntrfDev_t g_Controller;
alignas(8) static uint8_t g_Shared[HCI_IPC_MEM_SIZE];

bool UsbCtrlrInit(int, const UsbCtrlrCfg_t *) { return true; }
bool UsbCtrlrStart(int) { return g_Vbus; }
void UsbCtrlrStop(int) {}
void UsbCtrlrProcess(int) {}
bool UsbCtrlrVbusDetected(int) { return g_Vbus; }
bool UsbCtrlrHighSpeed(int) { return false; }
void UsbCtrlrIntEnable(int) {}
void UsbCtrlrIntDisable(int) {}
void UsbCtrlrConnect(int) {}
void UsbCtrlrDisconnect(int) {}
void UsbCtrlrRemoteWakeup(int) {}
void UsbCtrlrSofEnable(int, bool) {}
void UsbCtrlrSetAddress(int, uint8_t) {}
bool UsbCtrlrEpOpen(int, const UsbEndPointDesc_t *) { return true; }
void UsbCtrlrEpClose(int, uint8_t, bool) {}
void UsbCtrlrEpCloseAll(int) { g_UsbActive = false; }
void UsbCtrlrEpBind(int, uint8_t Ep, bool In, bool,
	UsbCtrlrEpHandler_t Handler, void *pContext)
{
	g_Handlers[Ep + (In ? 8 : 0)] = Handler;
	g_Contexts[Ep + (In ? 8 : 0)] = pContext;
	if (!In)
	{
		g_BulkEp = Ep;
	}
}
bool UsbCtrlrEpReceive(int, uint8_t Ep, uint8_t *pBuffer, uint16_t)
{
	assert(Ep == g_BulkEp);
	g_OutBuffer = pBuffer;
	return true;
}
void UsbCtrlrEpProcessEvent(int, uint8_t, bool, UsbCtrlrEvtType_t, uint16_t) {}
bool UsbCtrlrEpSend(int, uint8_t Ep, uint8_t *pBuffer, uint16_t Length)
{
	if (Ep == g_BulkEp)
	{
		assert(!g_UsbActive);
		g_UsbPending.assign(pBuffer, pBuffer + Length);
		g_UsbActive = true;
	}
	return true;
}
bool UsbCtrlrIsoSend(int, uint8_t, uint8_t *, uint16_t) { return false; }
int UsbCtrlrEp0Send(int, uint8_t *, int Length) { return Length; }
bool UsbCtrlrEp0Status(int, uint8_t) { return true; }
void UsbCtrlrEpStall(int, uint8_t, bool) { assert(false); }
void UsbCtrlrEpClearStall(int, uint8_t, bool) {}
size_t UsbCtrlrGetSerial(int, char *, size_t) { return 0; }

static bool UartStart(DevIntrf_t *, uint32_t) { return true; }
static void UartStop(DevIntrf_t *) {}
static int UartRead(DevIntrf_t *pDev, uint8_t *pBytes, int Length)
{
	UARTDev_t *uart = static_cast<UARTDev_t *>(pDev->pDevData);
	int n = 0;
	uint8_t *p;
	while (n < Length && (p = CFifoGet(uart->hRxFifo)) != nullptr)
	{
		pBytes[n++] = *p;
	}
	return n;
}
static int UartWrite(DevIntrf_t *pDev, const uint8_t *pBytes, int Length)
{
	UARTDev_t *uart = static_cast<UARTDev_t *>(pDev->pDevData);
	int n = 0;
	uint8_t *p;
	while (n < Length && (p = CFifoPut(uart->hTxFifo)) != nullptr)
	{
		*p = pBytes[n++];
	}
	return n;
}
static uint32_t UartRate(DevIntrf_t *pDev, uint32_t Rate)
{
	g_Rates[pDev == &s_HciUart.DevIntrf ? 1 : 0] = Rate;
	return Rate;
}
bool UARTInit(UARTDev_t *pUart, const UARTCfg_t *pCfg)
{
	DevIntrf_t *dev = &pUart->DevIntrf;
	pUart->hRxFifo = CFifoInit(pCfg->pRxMem, pCfg->RxMemSize, 1, true);
	pUart->hTxFifo = CFifoInit(pCfg->pTxMem, pCfg->TxMemSize, 1, true);
	dev->pDevData = pUart;
	dev->EvtCB = pCfg->EvtCB;
	dev->StartRx = UartStart;
	dev->StopRx = UartStop;
	dev->RxData = UartRead;
	dev->StartTx = UartStart;
	dev->StopTx = UartStop;
	dev->TxData = UartWrite;
	dev->SetRate = UartRate;
	dev->MaxRetry = 1;
	UartRate(dev, pCfg->Rate);
	return pUart->hRxFifo != nullptr && pUart->hTxFifo != nullptr;
}

static void Run(void)
{
	for (int i = 0; i < 1000; i++)
	{
		AppEvtHandlerExec();
		if (AppCheckStatus())
		{
			return;
		}
	}
	assert(false && "relay must sleep when blocked");
}

static void Inject(UARTDev_t *pUart, const std::vector<uint8_t> &Bytes)
{
	for (uint8_t b : Bytes)
	{
		uint8_t *p = CFifoPut(pUart->hRxFifo);
		assert(p != nullptr);
		*p = b;
	}
	pUart->DevIntrf.EvtCB(&pUart->DevIntrf, DEVINTRF_EVT_RX_DATA, nullptr,
		Bytes.size());
}

static std::vector<uint8_t> DrainUart(UARTDev_t *pUart)
{
	std::vector<uint8_t> bytes;
	uint8_t *p;
	while ((p = CFifoGet(pUart->hTxFifo)) != nullptr)
	{
		bytes.push_back(*p);
	}
	pUart->DevIntrf.EvtCB(&pUart->DevIntrf, DEVINTRF_EVT_TX_READY, nullptr, 0);
	return bytes;
}

static std::vector<uint8_t> ReceiveController(void)
{
	uint8_t buffer[1 + BT_HCI_IPC_PKT_MAXLEN];
	int length = DeviceIntrfRx(&g_Controller.DevIntrf, 0, buffer, sizeof(buffer));
	assert(length > 0);
	return {buffer, buffer + length};
}

static void SendController(const std::vector<uint8_t> &Packet)
{
	assert(DeviceIntrfTx(&g_Controller.DevIntrf, 0, Packet.data(), Packet.size()) ==
		(int)Packet.size());
}

static void Control(uint8_t Type, uint8_t Request, uint16_t Value)
{
	UsbCtrlrEvt_t event = {};
	event.Type = USB_CTRLR_EVT_SETUP;
	event.Setup.bmRequestType = Type;
	event.Setup.bRequest = Request;
	event.Setup.wValue = Value;
	UsbDevProcessEvent(0, &event);
	event = {};
	event.Type = USB_CTRLR_EVT_XFER_CMPL;
	event.Xfer.EpAddr = 0x80;
	event.Xfer.Result = USB_CTRLR_XFER_SUCCESS;
	UsbDevProcessEvent(0, &event);
}

static void Enumerate(void)
{
	UsbCtrlrEvt_t event = {};
	event.Type = USB_CTRLR_EVT_RESET;
	UsbDevProcessEvent(0, &event);
	Control(0, USB_REQ_SET_ADDRESS, 1);
	Control(0, USB_REQ_SET_CONFIGURATION, 1);
	Control(0x21, USB_CDC_REQ_SET_CTRL_LINE_STATE, USB_CDC_CTRL_LINE_STATE_DTR);
	assert(s_Cdc.IsPortOpen());
	Run();
}

static void CompleteUsb(void)
{
	assert(g_UsbActive);
	g_UsbWire.insert(g_UsbWire.end(), g_UsbPending.begin(), g_UsbPending.end());
	uint16_t len = g_UsbPending.size();
	g_UsbActive = false;
	g_Handlers[g_BulkEp + 8](USB_CTRLR_EVT_XFER_CMPL, len,
		g_Contexts[g_BulkEp + 8]);
	Run();
}

static void IdleEvent(uint32_t, void *) {}

int main(void)
{
	BtHciH4Cfg_t h4 = {};
	IpcIntrfCfg_t ipc = {};
	const std::vector<uint8_t> command = {1, 3, 12, 0};
	const std::vector<uint8_t> acl = {2, 1, 0x20, 3, 0, 1, 2, 3};
	const std::vector<uint8_t> complete = {4, 14, 4, 1, 3, 12, 0};
	std::vector<uint8_t> expected;
	std::vector<uint8_t> actual;
	uint8_t *lineBuffer;
	uint16_t lineLength;
	UsbSetupData_t lineSetup = {};
	UsbCdcLineCoding_t coding = {230400, 0, 0, 8};

	assert(AppEvtHandlerInit(g_AppEvtHandlerQueMem, sizeof(g_AppEvtHandlerQueMem)));
	assert(UARTInit(&s_HciUart, &s_HciCfg));
	assert(UARTInit(&s_ConsoleUart, &s_ConsoleCfg));
	h4.pPhyIntrf = &s_HciUart.DevIntrf;
	h4.pPktMem = s_PacketMem;
	h4.PktMemSize = sizeof(s_PacketMem);
	h4.RxHandler = RelayPacket;
	h4.TxRoom = RelayTxRoom;
	assert(BtHciH4Init(&s_H4, &h4));
	assert(UsbInit(&s_UsbCfg));
	assert(s_Cdc.Init(s_CdcCfg));
	assert(UsbEnable(0));
	ipc.pMemBlk = g_Shared;
	ipc.MemSize = sizeof(g_Shared);
	ipc.TxChan = 1;
	ipc.RxChan = 0;
	ipc.EvtCB = RelayIntrfEvent;
	assert(IpcIntrfInit(&s_Ipc, &ipc));
	s_Ipc.DevIntrf.MaxRetry = 1;
	s_Started = true;
	Inject(&s_ConsoleUart, {'B', 'o', 'o', 't', '\r', '\n'});
	Inject(&s_HciUart, {1, 3});
	Run();
	assert(s_ToController.Length == 0);
	Inject(&s_HciUart, {12, 0});
	Run();
	assert(s_ToController.Length == 4 && !s_IpcUp);
	assert(CFifoUsed(s_ConsoleUart.hRxFifo) == 6);

	// Delayed owner formats the real IPC rings. The empty startup signal
	// has no RX_DATA callback; AppCheckStatus must discover the link.
	ipc.bOwner = true;
	ipc.TxChan = 0;
	ipc.RxChan = 1;
	ipc.TxNbBlk = ipc.RxNbBlk = 2;
	ipc.TxBlkSize = ipc.RxBlkSize = BT_HCI_IPC_BLKSIZE;
	ipc.EvtCB = nullptr;
	assert(IpcIntrfInit(&g_Controller, &ipc));
	g_Controller.DevIntrf.MaxRetry = 1;
	Run();
	assert(ReceiveController() == command);

	// More packets than the IPC ring and H4 queue. Releasing an IPC slot
	// must wake the sender; no timer or unrelated UART traffic is supplied.
	for (int i = 0; i < 30; i++)
	{
		Inject(&s_HciUart, i % 2 ? acl : command);
	}
	Run();
	assert(s_ToController.Length > 0 && s_Ipc.pHdr->Wait[s_Ipc.Me] == 1);
	for (int i = 0; i < 30; i++)
	{
		assert(ReceiveController() == (i % 2 ? acl : command));
		Run();
	}
	assert(s_H4.DropCnt == 0 && s_ToController.Length == 0);

	// IPC -> UART ordering includes command responses and asynchronous ACL.
	SendController(acl);
	SendController(complete);
	Run();
	expected = acl;
	expected.insert(expected.end(), complete.begin(), complete.end());
	assert(DrainUart(&s_HciUart) == expected);
	Run();
	// A malformed controller packet cannot stop a valid packet behind it.
	SendController({4, 14, 6, 1});
	SendController(complete);
	Run();
	assert(DrainUart(&s_HciUart) == complete);
	assert(s_IpcBadPacketCount == 1);
	Run();
	// A corrupt IPC slot length is discarded by IpcIntrf itself.
	SendController(acl);
	SendController(complete);
	CFifoPeek(g_Controller.hTxFifo)[0] = 0xFF;
	CFifoPeek(g_Controller.hTxFifo)[1] = 0xFF;
	Run();
	assert(DrainUart(&s_HciUart) == complete && s_Ipc.RxDropCnt == 1);
	Run();
	while (CFifoAvail(s_HciUart.hTxFifo) > 3)
	{
		*CFifoPut(s_HciUart.hTxFifo) = 0xAA;
	}
	SendController(complete);
	SendController(acl);
	Run();
	assert(s_ToHost.Offset == 3 && s_ToHost.Length == 4);
	actual = DrainUart(&s_HciUart);
	assert(std::equal(complete.begin(), complete.begin() + 3, actual.end() - 3));
	Run();
	expected.assign(complete.begin() + 3, complete.end());
	expected.insert(expected.end(), acl.begin(), acl.end());
	assert(DrainUart(&s_HciUart) == expected);
	Run();

	Enumerate();
	while (g_UsbActive)
	{
		CompleteUsb();
	}
	assert(g_UsbWire == std::vector<uint8_t>({'B', 'o', 'o', 't', '\r', '\n'}));
	g_UsbWire.clear();
	// Stall USB IN until its FIFO fills; HCI keeps forwarding throughout.
	expected.assign(3000, 0x5A);
	Inject(&s_ConsoleUart, expected);
	Run();
	assert(CFifoUsed(s_ConsoleUart.hRxFifo) > 0);
	Inject(&s_HciUart, command);
	SendController(complete);
	Run();
	assert(ReceiveController() == command);
	assert(DrainUart(&s_HciUart) == complete);
	while (g_UsbActive)
	{
		CompleteUsb();
	}
	assert(g_UsbWire == expected);

	// Console OUT survives a full UART FIFO and resumes from TX_READY.
	while (CFifoPut(s_ConsoleUart.hTxFifo) != nullptr) {}
	g_OutBuffer = nullptr;
	g_Handlers[g_BulkEp](USB_CTRLR_EVT_DRDY, 0, g_Contexts[g_BulkEp]);
	assert(g_OutBuffer != nullptr);
	memcpy(g_OutBuffer, "AT\r\n", 4);
	g_Handlers[g_BulkEp](USB_CTRLR_EVT_XFER_CMPL, 4, g_Contexts[g_BulkEp]);
	Run();
	assert(s_ToConsole.Length == 4);
	DrainUart(&s_ConsoleUart);
	Run();
	assert(DrainUart(&s_ConsoleUart) == std::vector<uint8_t>({'A', 'T', '\r', '\n'}));
	Run();

	// Real CDC control processing changes only the console baud rate.
	lineSetup.bmRequestType = 0x21;
	lineSetup.bRequest = USB_CDC_REQ_SET_LINE_CODING;
	lineSetup.wLength = sizeof(coding);
	assert(s_Cdc.Control(&lineSetup, USB_CTRL_SETUP, &lineBuffer, &lineLength));
	memcpy(lineBuffer, &coding, sizeof(coding));
	assert(s_Cdc.Control(&lineSetup, USB_CTRL_DATA, &lineBuffer, &lineLength));
	assert(s_Cdc.Control(&lineSetup, USB_CTRL_COMPLETE, &lineBuffer, &lineLength));
	Run();
	assert(g_Rates[0] == 230400 && g_Rates[1] == 1000000);

	// Queue refusal retains work and retries when the queue drains.
	while (AppEvtHandlerQue(0, nullptr, IdleEvent)) {}
	Inject(&s_HciUart, command);
	assert(s_Dirty && !s_Queued);
	Run();
	assert(ReceiveController() == command);

	// USB removal does not stop HCI. New console bytes wait for reopening.
	g_Vbus = false;
	UsbProcessQue(0);
	Run();
	assert(!s_Cdc.IsPortOpen());
	Inject(&s_ConsoleUart, {'R'});
	Inject(&s_HciUart, command);
	Run();
	assert(ReceiveController() == command);
	assert(CFifoUsed(s_ConsoleUart.hRxFifo) == 1);
	g_UsbWire.clear();
	g_Vbus = true;
	UsbProcessQue(0);
	Run();
	Enumerate();
	while (g_UsbActive)
	{
		CompleteUsb();
	}
	assert(g_UsbWire == std::vector<uint8_t>({'R'}));
	assert(s_H4.DropCnt == 0 && s_IpcBadPacketCount == 1);
	puts("PASS: relay framing, IPC/UART/USB congestion, startup, ordering, console, queue retry and reattach");
}
