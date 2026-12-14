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
#include "bluetooth/bt_hci_h4.h"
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
	.Role = BTAPP_ROLE_BROADCASTER,
	.pDevName = "IOsonata",
	.AdvInterval = 100,
	.ConnLedPort = -1,
	.ConnLedPin = -1,
};

#if defined(ESP32C6)
/* Only the C6 radio test links these probes. Keep UART output out of the
 * controller library and out of the MAC and RTC interrupt handlers. */
extern int __real_r_ble_controller_init(void *pCfg);
extern int __real_r_ble_controller_enable(int Mode);
extern int __real_r_ble_hci_trans_hs_cmd_tx(uint8_t *pCmd);
extern uint32_t __real_r_ble_ll_utils_calc_access_addr(void);
extern int __real_Esp32BtHciReceive(uint8_t Type, const uint8_t *pData, uint16_t Len);

static volatile int s_AdvStatus;
static bool s_Enabling;

int __wrap_Esp32BtHciReceive(uint8_t Type, const uint8_t *pData, uint16_t Len)
{
	if (Type == BT_HCI_H4_PKT_EVT && Len >= 6 && pData[0] == BT_HCI_EVT_COMMAND_COMPLETE &&
		(pData[3] | (pData[4] << 8)) == BT_HCI_CMD_CTLR_SET_EXT_ADV_ENABLE)
	{
		s_AdvStatus = pData[5];
	}
	return __real_Esp32BtHciReceive(Type, pData, Len);
}

uint32_t __wrap_r_ble_ll_utils_calc_access_addr(void)
{
	uint32_t addr;

	if (s_Enabling)
	{
		UARTprintf(&s_Uart, "access address ");
	}
	addr = __real_r_ble_ll_utils_calc_access_addr();
	if (s_Enabling)
	{
		UARTprintf(&s_Uart, "ready ");
	}
	return addr;
}

int __wrap_r_ble_controller_init(void *pCfg)
{
	int res;

	UARTprintf(&s_Uart, "Controller init\r\n");
	res = __real_r_ble_controller_init(pCfg);
	UARTprintf(&s_Uart, "Controller init returned %d\r\n", res);
	return res;
}

int __wrap_r_ble_controller_enable(int Mode)
{
	int res;

	UARTprintf(&s_Uart, "Controller enable\r\n");
	res = __real_r_ble_controller_enable(Mode);
	UARTprintf(&s_Uart, "Controller enable returned %d\r\n", res);
	return res;
}

int __wrap_r_ble_hci_trans_hs_cmd_tx(uint8_t *pCmd)
{
	unsigned opcode = pCmd[0] | ((unsigned)pCmd[1] << 8);
	int res;

	UARTprintf(&s_Uart, "HCI %04x ", opcode);
	if (opcode == BT_HCI_CMD_CTLR_SET_EXT_ADV_ENABLE && pCmd[2] >= 1)
	{
		s_AdvStatus = -1;
		s_Enabling = pCmd[3] != 0;
		UARTprintf(&s_Uart, "enable %u ", (unsigned)pCmd[3]);
	}
	res = __real_r_ble_hci_trans_hs_cmd_tx(pCmd);
	s_Enabling = false;
	if (opcode == BT_HCI_CMD_CTLR_SET_EXT_ADV_ENABLE)
	{
		UARTprintf(&s_Uart, "tx %d status %d\r\n", res, s_AdvStatus);
	}
	else
	{
		UARTprintf(&s_Uart, "tx %d\r\n", res);
	}
	return res;
}
#endif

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
