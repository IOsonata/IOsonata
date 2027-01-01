/**-------------------------------------------------------------------------
@file	hci_uart_ipc_relay_test.cpp
@brief	IPC selection using unchanged HciController UART and USB modules.
@author	Hoang Nguyen Hoan
@date	January 2, 2027
@license	MIT, Copyright (c) 2027, I-SYST inc.
----------------------------------------------------------------------------*/
#include <cassert>
#include <cstdio>
#include <vector>
#include <algorithm>
#include <cstring>

#define main RelayFirmwareMain
#include "../../ARM/Nordic/nRF53/nRF5340_App/exemples/HciUartIpcRelay/src/hci_uart_ipc_relay.cpp"
#undef main
#include "hci_host_uart.cpp"
#include "hci_host_usb.cpp"
#include "../bluetooth/host/ipc_sync_port.h"

static bool g_Vbus = true;
static unsigned g_BulkEp;
static bool g_UsbActive;
static std::vector<uint8_t> g_UsbWire;
static std::vector<uint8_t> g_UsbPending;
static UsbCtrlrEpHandler_t g_Handlers[16];
static void *g_Contexts[16];
static uint8_t *g_OutBuffers[8];
static UARTDev_t *g_Uarts[2];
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
	g_OutBuffers[Ep] = pBuffer;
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

void UARTSetCtrlLineState(UARTDev_t * const, uint32_t) {}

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
	g_Rates[pDev == &g_Uarts[1]->DevIntrf ? 1 : 0] = Rate;
	return Rate;
}
bool UARTInit(UARTDev_t *pUart, const UARTCfg_t *pCfg)
{
	DevIntrf_t *dev = &pUart->DevIntrf;
	g_Uarts[pCfg->DevNo] = pUart;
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
	dev->Disable = UartStop;
	dev->Enable = UartStop;
	UartRate(dev, pCfg->Rate);
	return pUart->hRxFifo != nullptr && pUart->hTxFifo != nullptr;
}

// Semaphores model worker wake coalescing; Run supplies interrupt and timed
// service passes. HciController's existing runtime remains unchanged.
TaktOSErr_t TaktOSSemInit(TaktOSSem_t *p, uint32_t Count, uint32_t Max)
{
	p->Count = Count;
	p->Max = Max;
	return TAKTOS_OK;
}
TaktOSErr_t TaktOSSemGive(TaktOSSem_t *p, bool)
{
	if (p->Count == p->Max)
	{
		return TAKTOS_ERR_FULL;
	}
	p->Count++;
	return TAKTOS_OK;
}
TaktOSErr_t TaktOSSemTake(TaktOSSem_t *p, bool, uint32_t)
{
	if (p->Count == 0)
	{
		return TAKTOS_ERR_FULL;
	}
	p->Count--;
	return TAKTOS_OK;
}
uint32_t TaktOSEnterCritical(void) { return 0; }
void TaktOSExitCritical(uint32_t) {}

static void Run(void)
{
	for (int i = 0; i < 100; i++)
	{
		HciAppHostProcess();
	}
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

static void Control(uint8_t Type, uint8_t Request, uint16_t Value, uint16_t Interface = 0)
{
	UsbCtrlrEvt_t event = {};
	event.Type = USB_CTRLR_EVT_SETUP;
	event.Setup.bmRequestType = Type;
	event.Setup.bRequest = Request;
	event.Setup.wValue = Value;
	event.Setup.wIndex = Interface;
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
	Control(0x21, USB_CDC_REQ_SET_CTRL_LINE_STATE, USB_CDC_CTRL_LINE_STATE_DTR, 2);
	assert(s_BridgeCdc.IsPortOpen());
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

int main(void)
{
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
	BtHciIpcIntrfDev_t *peer = s_Controller;

	HciTraceInit();
	assert(RelayInit(g_Shared, sizeof(g_Shared)));
	assert(s_App.Controller.pCtlrIntrf == s_Controller.Data());
	assert(s_App.Runtime.PollIntervalMs == 5U);
	assert(HciAppHostStart());
	Inject(g_Uarts[0], {'B', 'o', 'o', 't', '\r', '\n'});
	Inject(g_Uarts[1], {1, 3});
	Run();
	assert(!s_App.Controller.HostPacketPending);
	Inject(g_Uarts[1], {12, 0});
	Run();
	assert(s_App.Controller.HostPacketPending && !s_Controller.Up());
	assert(CFifoUsed(g_Uarts[0]->hRxFifo) == 6);

	// The network core owns and formats the existing IPC rings.
	ipc.pMemBlk = g_Shared;
	ipc.MemSize = sizeof(g_Shared);
	ipc.bOwner = true;
	ipc.TxChan = 0;
	ipc.RxChan = 1;
	ipc.TxNbBlk = ipc.RxNbBlk = 2;
	ipc.TxBlkSize = ipc.RxBlkSize = BT_HCI_IPC_BLKSIZE;
	assert(IpcIntrfInit(&g_Controller, &ipc));
	g_Controller.DevIntrf.MaxRetry = 1;
	Run();
	assert(ReceiveController() == command);

	// UART burst longer than the IPC rings, including full-ring retry.
	for (int i = 0; i < 30; i++)
	{
		Inject(g_Uarts[1], i % 2 ? acl : command);
	}
	Run();
	assert(s_App.Controller.HostPacketPending);
	for (int i = 0; i < 30; i++)
	{
		assert(ReceiveController() == (i % 2 ? acl : command));
		Run();
	}
	assert(!s_App.Controller.HostPacketPending);

	SendController(acl);
	SendController(complete);
	Run();
	expected = acl;
	expected.insert(expected.end(), complete.begin(), complete.end());
	assert(DrainUart(g_Uarts[1]) == expected);
	SendController({4, 14, 6, 1});
	SendController(complete);
	Run();
	assert(DrainUart(g_Uarts[1]) == complete);
	assert(peer->SyncErrCnt == 1);

	// UART accepts only a packet prefix; the existing H:4 transport retains it.
	while (CFifoAvail(g_Uarts[1]->hTxFifo) > 3)
	{
		*CFifoPut(g_Uarts[1]->hTxFifo) = 0xAA;
	}
	SendController(complete);
	SendController(acl);
	Run();
	actual = DrainUart(g_Uarts[1]);
	assert(std::equal(complete.begin(), complete.begin() + 3, actual.end() - 3));
	Run();
	expected.assign(complete.begin() + 3, complete.end());
	expected.insert(expected.end(), acl.begin(), acl.end());
	assert(DrainUart(g_Uarts[1]) == expected);

	Enumerate();
	assert(!s_LogCdc.IsPortOpen());
	while (g_UsbActive)
	{
		CompleteUsb();
	}
	assert(g_UsbWire == std::vector<uint8_t>({'B', 'o', 'o', 't', '\r', '\n'}));
	g_UsbWire.clear();

	// Leave a USB transfer pending while HCI continues in both directions.
	expected.assign(3000, 0x5A);
	Inject(g_Uarts[0], expected);
	Run();
	assert(g_UsbActive);
	Inject(g_Uarts[1], command);
	SendController(complete);
	Run();
	assert(ReceiveController() == command);
	assert(DrainUart(g_Uarts[1]) == complete);
	while (g_UsbActive)
	{
		CompleteUsb();
	}
	assert(g_UsbWire == expected);

	// The existing USB module retries CDC OUT after console UART congestion.
	while (CFifoPut(g_Uarts[0]->hTxFifo) != nullptr) {}
	g_OutBuffers[g_BulkEp] = nullptr;
	g_Handlers[g_BulkEp](USB_CTRLR_EVT_DRDY, 0, g_Contexts[g_BulkEp]);
	assert(g_OutBuffers[g_BulkEp] != nullptr);
	memcpy(g_OutBuffers[g_BulkEp], "AT\r\n", 4);
	g_Handlers[g_BulkEp](USB_CTRLR_EVT_XFER_CMPL, 4, g_Contexts[g_BulkEp]);
	Run();
	assert(s_Bridge.InputLen == 4 && s_Bridge.InputOffset == 0);
	DrainUart(g_Uarts[0]);
	Run();
	assert(DrainUart(g_Uarts[0]) == std::vector<uint8_t>({'A', 'T', '\r', '\n'}));

	lineSetup.bmRequestType = 0x21;
	lineSetup.bRequest = USB_CDC_REQ_SET_LINE_CODING;
	lineSetup.wIndex = 2;
	lineSetup.wLength = sizeof(coding);
	assert(s_BridgeCdc.Control(&lineSetup, USB_CTRL_SETUP, &lineBuffer, &lineLength));
	memcpy(lineBuffer, &coding, sizeof(coding));
	assert(s_BridgeCdc.Control(&lineSetup, USB_CTRL_DATA, &lineBuffer, &lineLength));
	assert(s_BridgeCdc.Control(&lineSetup, USB_CTRL_COMPLETE, &lineBuffer, &lineLength));
	Run();
	assert(g_Rates[0] == 230400 && g_Rates[1] == 1000000);

	// Closing the console does not close the HCI UART session.
	Control(0x21, USB_CDC_REQ_SET_CTRL_LINE_STATE, 0, 2);
	Run();
	assert(!s_BridgeCdc.IsPortOpen());
	Inject(g_Uarts[0], {'R'});
	Inject(g_Uarts[1], command);
	Run();
	assert(ReceiveController() == command);
	assert(CFifoUsed(g_Uarts[0]->hRxFifo) == 1);
	g_UsbWire.clear();
	Control(0x21, USB_CDC_REQ_SET_CTRL_LINE_STATE, USB_CDC_CTRL_LINE_STATE_DTR, 2);
	Run();
	while (g_UsbActive)
	{
		CompleteUsb();
	}
	assert(g_UsbWire == std::vector<uint8_t>({'R'}));
	puts("PASS: existing HciController UART/IPC routing, backpressure and unchanged USB console");
}
