/* SPDX-License-Identifier: MIT */
/* Cold-boot RF calibration and Bluetooth baseband test. */
#include <string.h>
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
#include "esp32xx.h"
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
extern uint32_t r_ble_lll_timer_current_tick_get(void);
extern int __real_r_ble_lll_adv_start(void *pAdv);
extern uint32_t __real_r_ble_lll_rfmgmt_enable_now(void);
extern int __real_r_ble_lll_sched_insert_forcibly(void *pEntry, uint32_t Flags);
extern void __real_r_ll_assert(uint32_t Line, const char *pFile, uint32_t A, uint32_t B);
extern int __real_Esp32BtHciReceive(uint8_t Type, const uint8_t *pData, uint16_t Len);

static volatile int s_AdvStatus;
static bool s_Enabling;
static bool s_FirstEvent;
static bool s_FirstInsert;
static volatile uint32_t s_AssertLine;
static volatile uint32_t s_AssertType;
static volatile uint32_t s_AssertFlags;
static volatile uint32_t s_AssertTick;
static volatile uint32_t s_InsertTick;
static volatile uint32_t s_StartTick;
static volatile bool s_UartReady;

/* The C6 vectors call this weak handler only for an unhandled trap.
 * Give the board the same terminal behavior after one fault report. */
void DEF_IRQHandler(void)
{
	uint32_t cause;
	uint32_t pc;
	uint32_t value;

	__asm__ volatile("csrr %0, mcause" : "=r"(cause));
	__asm__ volatile("csrr %0, mepc" : "=r"(pc));
	__asm__ volatile("csrr %0, mtval" : "=r"(value));
	if (s_UartReady)
	{
		s_UartReady = false;
		UARTprintf(&s_Uart, "\r\nTrap %x pc %08x val %x assert %u A %x B %x\r\n",
			(unsigned)cause, (unsigned)pc, (unsigned)value,
			(unsigned)s_AssertLine, (unsigned)s_AssertType, (unsigned)s_AssertFlags);
		if (s_AssertLine == 1683 || s_AssertLine == 1695)
		{
			UARTprintf(&s_Uart, "Start %d assert %d ticks from insert\r\n",
				(int32_t)(s_StartTick - s_InsertTick), (int32_t)(s_AssertTick - s_InsertTick));
		}
	}
	for (;;)
	{
		__asm__ volatile("nop");
	}
}

void __wrap_r_ll_assert(uint32_t Line, const char *pFile, uint32_t A, uint32_t B)
{
	s_AssertLine = Line;
	s_AssertType = A;
	s_AssertFlags = B;
	if (Line == 1683 || Line == 1695)
	{
		s_AssertTick = r_ble_lll_timer_current_tick_get();
	}
	__real_r_ll_assert(Line, pFile, A, B);
}

int __wrap_r_ble_lll_adv_start(void *pAdv)
{
	int res;

	if (s_Enabling)
	{
		UARTprintf(&s_Uart, "adv start ");
	}
	res = __real_r_ble_lll_adv_start(pAdv);
	if (s_Enabling)
	{
		UARTprintf(&s_Uart, "adv returned %d ", res);
	}
	return res;
}

/* Use short, one-time markers before the radio deadlines. Repeated
 * scheduling attempts must not continuously fill the UART FIFO. */
uint32_t __wrap_r_ble_lll_rfmgmt_enable_now(void)
{
	static uint8_t marker[] = "first event ";

	if (s_FirstEvent)
	{
		s_FirstEvent = false;
		UARTTx(&s_Uart, marker, sizeof(marker) - 1);
	}
	return __real_r_ble_lll_rfmgmt_enable_now();
}

int __wrap_r_ble_lll_sched_insert_forcibly(void *pEntry, uint32_t Flags)
{
	bool first = s_FirstInsert;
	uint32_t start = 0;
	int res;

	if (first)
	{
		s_FirstInsert = false;
		/* Controller 898f73c keeps the start tick at byte 44.
		 * Do not send UART data between scheduling and submission. */
		if (pEntry)
		{
			memcpy(&start, (const uint8_t *)pEntry + 44, sizeof(start));
		}
		s_StartTick = start;
		s_InsertTick = r_ble_lll_timer_current_tick_get();
	}
	res = __real_r_ble_lll_sched_insert_forcibly(pEntry, Flags);
	if (first)
	{
		UARTprintf(&s_Uart, "result %d ", res);
	}
	return res;
}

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
	uint32_t start = 0;

	if (s_Enabling)
	{
		UARTprintf(&s_Uart, "access address ");
		start = r_ble_lll_timer_current_tick_get();
	}
	addr = __real_r_ble_ll_utils_calc_access_addr();
	if (s_Enabling)
	{
		UARTprintf(&s_Uart, "ready ticks %u\r\n",
			(unsigned)(r_ble_lll_timer_current_tick_get() - start));
	}
	return addr;
}

int __wrap_r_ble_controller_init(void *pCfg)
{
	int res;

	UARTprintf(&s_Uart, "Controller init modem timer %u Hz\r\n",
		(unsigned)SystemPeriphClockGet(ESP32_PCLK_MODEM_TIMER));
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
		s_FirstEvent = s_Enabling;
		s_FirstInsert = s_Enabling;
		UARTprintf(&s_Uart, "enable %u ", (unsigned)pCmd[3]);
	}
	res = __real_r_ble_hci_trans_hs_cmd_tx(pCmd);
	s_Enabling = false;
	s_FirstEvent = false;
	s_FirstInsert = false;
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

#if defined(ESP32C6)
extern int __real_Esp32BtPhyInit(void);

/* Observe the cold start requested by BtAppInit through the H4 transport. */
int __wrap_Esp32BtPhyInit(void)
{
	int status = __real_Esp32BtPhyInit();

	if (status)
	{
		UARTprintf(&s_Uart, "RF calibration failed (%d)\r\n", status);
	}
	else
	{
		UARTprintf(&s_Uart, "RF calibration and Bluetooth baseband initialization returned\r\n");
	}
	return status;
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

#if defined(ESP32C6)
	s_UartReady = true;
#endif
	UARTprintf(&s_Uart, "BleRadioTest\r\nController %s\r\n", ControllerVersion());
	UARTprintf(&s_Uart, "PHY %s\r\nStarting RF calibration\r\n", Esp32BtPhyVersion());
#if defined(ESP32C3)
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
