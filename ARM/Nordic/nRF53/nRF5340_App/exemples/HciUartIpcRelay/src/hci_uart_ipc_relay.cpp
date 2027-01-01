/**-------------------------------------------------------------------------
@example	hci_uart_ipc_relay.cpp

@brief	Thingy:91 X HciController with its controller interface on IPC.

HciController supplies UART H:4 framing, packet forwarding, the USB console
and the worker. This file only selects the application-core board wiring and
BtHciIpcIntrf in place of the local SoftDevice Controller interface.

@author	Hoang Nguyen Hoan
@date	January 2, 2027

@license	MIT, Copyright (c) 2027, I-SYST inc.
----------------------------------------------------------------------------*/
#include "TaktOS.h"
#include "TaktOSThread.h"
#include "bluetooth/bt_hci_ipc.h"
#include "coredev/system_core_clock.h"
#include "hci_app.h"
#include "hci_trace.h"
#include "iopinctrl.h"
#include "board.h"

McuOsc_t g_McuOsc = MCUOSC;

extern uint8_t __start_ipc0[];
extern uint8_t __stop_ipc0[];

static HciApp_t s_App;
static BtHciIpcIntrf s_Controller;
alignas(8) static uint8_t s_ThreadMem[TAKTOS_THREAD_MEM_SIZE(4096)];

void HciAppWake(void)
{
	HciTaktOsWake(&s_App.Runtime, HCI_TAKTOS_EVENT_HOST);
}

static int RelayIpcEvent(DevIntrf_t * const, DEVINTRF_EVT,
	uint8_t *, int Length)
{
	HciAppWake();
	return Length;
}

// The IPC MCU port already starts the network core. Its firmware owns SDC
// and MPSL; the application-core worker has no local controller to start.
bool HciTargetStart(void)
{
	return true;
}

void HciTargetProcessMpsl(void)
{
}

void HciTargetFault(int Error)
{
	s_App.LastError = Error;
}

void HciTargetUartTrace(uint8_t)
{
}

bool HciAppHostStart(void)
{
	if (s_App.UsbRunning)
	{
		HciHostUsbStartLogPort(&s_App);
	}
	HciControllerPortOpen(&s_App.Controller);
	s_App.HostOpen = true;
	return true;
}

void HciAppHostProcess(void)
{
	HciHostUsbProcess(&s_App);
	HciControllerProcess(&s_App.Controller);
	if (s_App.Controller.ProcessAgain)
	{
		HciAppWake();
	}
}

static bool RelayInit(uint8_t *pShared, uint32_t SharedSize)
{
	BtHciIpcIntrfCfg_t ipc = {};

	s_App.HostType = HCI_APP_HOST_UART;
	s_App.Mode = HCI_APP_MODE_UART_H4;
	// Preserve HciController's USB worker timeout for buffered bridge retries.
	if (!HciTaktOsInit(&s_App.Runtime, 5U) || !HciHostUartInit(&s_App))
	{
		return false;
	}
	if (!HciHostUsbSetup(&s_App))
	{
		HciTraceError("relay: USB console setup failed\r\n");
	}
	ipc.pMemBlk = pShared;
	ipc.MemSize = SharedSize;
	ipc.bOwner = false;
	ipc.TxChan = HCI_IPC_TX_CHAN;
	ipc.RxChan = HCI_IPC_RX_CHAN;
	ipc.IntPrio = HCI_IPC_IRQ_PRIORITY;
	ipc.EvtCB = RelayIpcEvent;
	if (!s_Controller.Init(ipc))
	{
		return false;
	}
	// Existing HciController UART-to-packet routing; only DeviceIntrf changes.
	return HciControllerInit(&s_App.Controller, s_App.pHostIntrf,
		s_App.HostPacket, sizeof(s_App.HostPacket),
		s_App.ControllerPacket, sizeof(s_App.ControllerPacket), s_Controller.Data());
}

int main(void)
{
	TaktOSCfg_t kernel = {};

	if ((uintptr_t)__start_ipc0 != HCI_IPC_MEM_ADDR ||
		(uintptr_t)__stop_ipc0 - (uintptr_t)__start_ipc0 != HCI_IPC_MEM_SIZE)
	{
		return 1;
	}
	IOPinClear(RF_ENABLE_PORT, RF_ENABLE_PIN);
	IOPinConfig(RF_ENABLE_PORT, RF_ENABLE_PIN, 0, IOPINDIR_OUTPUT,
		IOPINRES_NONE, IOPINTYPE_NORMAL);
	if (!SystemLowFreqClockEnable())
	{
		return 2;
	}
	kernel.KernClockHz = SystemCoreClockGet();
	kernel.TickHz = 1000U;
	kernel.TickPriority = TAKTOS_TICK_PRIORITY_DEFAULT;
	if (TaktOSInit(&kernel) != TAKTOS_OK)
	{
		return 3;
	}
	HciTraceInit();
	if (!RelayInit(__start_ipc0, HCI_IPC_MEM_SIZE))
	{
		HciTraceError("relay: interface initialization failed\r\n");
		return 4;
	}
	HciTaktOsThreadArm(&s_App.Runtime);
	if (TaktOSThreadCreate(s_ThreadMem, sizeof(s_ThreadMem), HciTaktOsThread,
		&s_App.Runtime, TAKTOS_PRIORITY_HIGHEST) == nullptr)
	{
		HciTaktOsThreadDisarm(&s_App.Runtime);
		return 5;
	}
	TaktOSStart();
	return 0;
}
