/* SPDX-License-Identifier: MIT */
/* ESP32 radio test using the IOsonata BLE application interface. */
#include "board.h"
#include "app_evt_handler.h"
#include "bluetooth/bt_app.h"
#include "bluetooth/bt_hci_ctlr.h"
#include "coredev/uart.h"
#include "esp32_bt_phy.h"

#if defined(ESP32C3)
extern const char *btdm_controller_get_compile_version(void);
#define ControllerVersion btdm_controller_get_compile_version
#elif defined(ESP32C6)
extern char *ble_controller_get_compile_version(void);
#define ControllerVersion ble_controller_get_compile_version
#endif

static UARTDev_t s_Uart;
#if defined(ESP32C6)
static uint8_t s_TxMem[CFIFO_MEMSIZE(512)] __attribute__((aligned(4)));
#endif
static const IOPinCfg_t s_Pins[] = UART_PINS;
static const UARTCfg_t s_UartCfg = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_Pins,
	.NbIOPins = sizeof(s_Pins) / sizeof(s_Pins[0]),
	.Rate = 1000000,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
#if defined(ESP32C6)
	.bIntMode = true,
	.TxMemSize = sizeof(s_TxMem),
	.pTxMem = s_TxMem,
#endif
};

static const BtAppCfg_t s_BtCfg = {
#if defined(ESP32C6)
	.Role = BTAPP_ROLE_PERIPHERAL,
	.CentralDevMax = 1,
#else
	.Role = BTAPP_ROLE_BROADCASTER,
#endif
	.pDevName = "IOsonata",
	.AdvInterval = 100,
#if defined(ESP32C6)
	.ConnIntervalMin = 15,
	.ConnIntervalMax = 30,
#endif
	.ConnLedPort = -1,
	.ConnLedPin = -1,
};

#if defined(ESP32C6)
void BtAppInitUserServices(void)
{
	/* Use the standard GAP and GATT services. */
	if (!BtAppConnInit())
	{
		UARTprintf(&s_Uart, "BtAppConnInit failed\r\n");
	}
}

void BtAppEvtConnected(uint16_t ConnHdl)
{
	UARTprintf(&s_Uart, "Connected handle %u\r\n", (unsigned)ConnHdl);
}

void BtAppEvtDisconnected(uint16_t ConnHdl)
{
	UARTprintf(&s_Uart, "Disconnected handle %u\r\n", (unsigned)ConnHdl);
}
#endif

int main(void)
{
#if defined(ESP32C3)
	int status;
#endif

	if (!UARTInit(&s_Uart, &s_UartCfg))
	{
		return 1;
	}

	UARTprintf(&s_Uart, "BleRadioTest\r\nController %s\r\n", ControllerVersion());
	UARTprintf(&s_Uart, "PHY %s\r\n", Esp32BtPhyVersion());
#if defined(ESP32C3)
	UARTprintf(&s_Uart, "Starting RF calibration\r\n");
	status = Esp32BtPhyInit();
	if (status != 0)
	{
		UARTprintf(&s_Uart, "RF calibration failed (%d)\r\n", status);
		return 1;
	}
	UARTprintf(&s_Uart, "RF calibration and Bluetooth baseband initialization returned\r\n");
#endif
	if (!BtAppInit(&s_BtCfg))
	{
		UARTprintf(&s_Uart, "BtAppInit failed (%d, %d)\r\n",
			(int)BtHciCtlrErrorGet(), (int)BtHciCtlrErrorValueGet());
		return 1;
	}
	UARTprintf(&s_Uart, "BtAppInit returned success\r\n");
	AppRun();
	return 0;
}
