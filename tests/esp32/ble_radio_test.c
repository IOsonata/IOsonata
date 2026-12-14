/* SPDX-License-Identifier: MIT */
/* Cold-boot RF calibration and Bluetooth baseband test. */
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
};

static const BtAppCfg_t s_BtCfg = {
	.Role = BTAPP_ROLE_BROADCASTER,
	.pDevName = "IOsonata",
	.AdvInterval = 100,
	.ConnLedPort = -1,
	.ConnLedPin = -1,
};

int main(void)
{
	int status;

	if (!UARTInit(&s_Uart, &s_UartCfg))
	{
		return 1;
	}

	UARTprintf(&s_Uart, "BleRadioTest\r\nController %s\r\n", ControllerVersion());
	UARTprintf(&s_Uart, "PHY %s\r\nStarting RF calibration\r\n", Esp32BtPhyVersion());
	status = Esp32BtPhyInit();
	if (status != 0)
	{
		UARTprintf(&s_Uart, "RF calibration failed (%d)\r\n", status);
		return 1;
	}
	UARTprintf(&s_Uart, "RF calibration and Bluetooth baseband initialization returned\r\n");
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
