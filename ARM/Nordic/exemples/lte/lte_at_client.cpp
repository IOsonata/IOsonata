/**-------------------------------------------------------------------------
@example	lte_at_client.cpp

@brief	UART terminal for nRF91 modem AT commands and notifications.

Uses the same modem startup as LteModemInfo. Optional PMIC setup is in main(),
selected by board.h and completed before nRF91ModemInit. No network attach is
started automatically. Commands run from the application event queue; modem
notifications are copied from the interrupt and printed in the application.

Enter one command at a time and wait for its response. CR, LF and CRLF end a
command outside quotes. Quoted newlines are preserved as LF for certificate
commands. Backspace/DEL edit the current command; Ctrl-C clears pending input.
Enable local echo in the terminal. This is a command terminal, not a data-mode
or modem-trace transport.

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

#include "nrf.h"
#include "nrf_modem_at.h"
#include "app_evt_handler.h"
#include "coredev/iopincfg.h"
#include "coredev/uart.h"
#include "modem_nrf91.h"
#include "board.h"

#ifdef PMIC_DEV
#include "coredev/i2c.h"
#endif

#ifndef UART_BAUDRATE
#define UART_BAUDRATE		1000000
#endif

#define LTE_AT_COMMAND_SIZE	4096
#define LTE_AT_RESPONSE_SIZE	4096
#define LTE_AT_NOTIFICATION_SIZE	512
#define LTE_AT_NOTIFICATION_COUNT	8
#define LTE_AT_TIMER_TRIG	0

alignas(4) uint8_t g_AppEvtHandlerQueMem[APPEVT_HANDLER_QUE_MEMSIZE(4)];
alignas(4) static uint8_t s_RxMem[CFIFO_MEMSIZE(LTE_AT_COMMAND_SIZE)];
alignas(4) static uint8_t s_TxMem[CFIFO_MEMSIZE(512)];
alignas(4) static uint8_t s_NotificationMem[CFIFO_TOTAL_MEMSIZE(
	LTE_AT_NOTIFICATION_COUNT, LTE_AT_NOTIFICATION_SIZE)];

static const IOPinCfg_t s_UartPins[] = {
	{UART_RX_PORT, UART_RX_PIN, UART_RX_PINOP, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL},
	{UART_TX_PORT, UART_TX_PIN, UART_TX_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
};

static const UARTCfg_t s_UartCfg = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_UartPins,
	.NbIOPins = sizeof(s_UartPins) / sizeof(IOPinCfg_t),
	.Rate = UART_BAUDRATE,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = true,
	.IntPrio = 6,
	.EvtCB = nullptr,
	.bFifoBlocking = true,
	.RxMemSize = sizeof(s_RxMem),
	.pRxMem = s_RxMem,
	.TxMemSize = sizeof(s_TxMem),
	.pTxMem = s_TxMem,
	.bDMAMode = true,
};

#ifdef PMIC_DEV
// Optional power management, selected and configured by this example's board.h.
static const IOPinCfg_t s_PmicI2cPins[] = PMIC_I2C_PINS;
static const I2CCfg_t s_PmicI2cCfg = {
	.DevNo = PMIC_I2C_DEVNO,
	.Type = I2CTYPE_STANDARD,
	.Mode = I2CMODE_MASTER,
	.pIOPinMap = s_PmicI2cPins,
	.NbIOPins = sizeof(s_PmicI2cPins) / sizeof(s_PmicI2cPins[0]),
	.Rate = 100000,
	.MaxRetry = 5,
	.AddrType = I2CADDR_TYPE_NORMAL,
	.NbSlaveAddr = 0,
	.SlaveAddr = {0,},
	.bDmaEn = true,
	.bIntEn = false,
	.IntPrio = IRQ_PRIO_LOW,
	.EvtCB = nullptr,
};
static const PwrMgntCfg_t s_PmicCfg = PMIC_CFG;
static I2C s_PmicI2c;
static PMIC_DEV s_Pmic;
#endif

// Low frequency timer for the timeouts of the modem waits
static const TimerCfg_t s_TimerCfg = {
	.DevNo = LTE_TIMER_DEVNO,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 0,
	.IntPrio = 6,
	.EvtHandler = nullptr,
	.bTickInt = false,
};

static TimerDev_t s_TimerDev;

static const nRF91ModemCfg_t s_ModemCfg = {
	.Fw = NRF91_MODEM_FW_CELLULAR,
	.IntPrio = 6,
	.pTimer = &s_TimerDev,
	.TimerTrigNo = LTE_AT_TIMER_TRIG,
	.ShmTxSize = 0,
	.ShmRxSize = 0,
	.HeapSize = 0,
	.pShmTrace = nullptr,
	.ShmTraceSize = 0,
	.pLog = nullptr,
	.FaultHandler = nullptr,
	.DfuHandler = nullptr,
};

#ifdef MODEM_INIT_CMDS
static const char * const s_ModemInitCmds[] = MODEM_INIT_CMDS;
#endif

static UART s_Uart;

static hCFifo_t s_Notifications;
static char s_Command[LTE_AT_COMMAND_SIZE];
static char s_Response[LTE_AT_RESPONSE_SIZE];
static size_t s_CommandLen;
static bool s_InQuotes;
static bool s_LastCr;
static bool s_Discard;
static bool s_WorkQueued;
static bool s_FaultShown;
static uint32_t s_NotificationDrops;
static uint32_t s_ReportedDrops;
static uint32_t s_RxErrors;

static void LteAtWork(uint32_t Evt, void *pCtx);

// Only called from the application. Preserve a suffix not yet accepted by UART.
static void LteAtWrite(const char *pText)
{
	int left = (int)strlen(pText);
	int count;
	int space;
	UARTDev_t *uart = s_Uart;

	while (left > 0)
	{
		space = CFifoAvail(uart->hTxFifo);
		if (space > left)
		{
			space = left;
		}
		count = space > 0 ? s_Uart.Tx(0, (const uint8_t *)pText, space) : 0;
		if (count > 0)
		{
			pText += count;
			left -= count;
		}
		else
		{
			__WFE();
		}
	}
}

// The modem library calls this from its interrupt. One producer, one consumer.
static void LteAtNotification(const char *pText)
{
	size_t len = strnlen(pText, LTE_AT_NOTIFICATION_SIZE);
	char *dst;

	if (len == LTE_AT_NOTIFICATION_SIZE)
	{
		__atomic_add_fetch(&s_NotificationDrops, 1U, __ATOMIC_RELAXED);
		return;
	}
	dst = (char *)CFifoResv(s_Notifications);
	if (dst == nullptr)
	{
		__atomic_add_fetch(&s_NotificationDrops, 1U, __ATOMIC_RELAXED);
		return;
	}
	memcpy(dst, pText, len + 1);
	CFifoPut(s_Notifications);
}

static void LteAtSend(void)
{
	int result;
	size_t i;
	char error[96];

	for (i = 0; i < s_CommandLen && s_Command[i] <= ' '; i++)
	{
	}
	if (i == s_CommandLen)
	{
		return;
	}
	if (nRF91ModemFault(nullptr))
	{
		LteAtWrite("\r\nModem fault; reset the board before sending commands\r\n");
		return;
	}
	s_Command[s_CommandLen] = 0;
	s_Response[0] = 0;
	// The command is data: commands such as AT%XMONITOR must not be formats.
	result = nrf_modem_at_cmd(s_Response, sizeof(s_Response), "%s", s_Command);
	s_Response[sizeof(s_Response) - 1] = 0;
	LteAtWrite("\r\n");
	if (result < 0)
	{
		snprintf(error, sizeof(error), "AT command failed %d; not retried\r\n", result);
		LteAtWrite(error);
	}
	else
	{
		// Includes OK, ERROR, +CME ERROR or +CMS ERROR exactly as returned.
		LteAtWrite(s_Response);
	}
}

static void LteAtInput(uint8_t Ch)
{
	bool newline = Ch == '\r' || Ch == '\n';

	if (Ch == '\n' && s_LastCr)
	{
		s_LastCr = false;
		return;
	}
	s_LastCr = Ch == '\r';
	if (Ch == 3)
	{
		s_CommandLen = 0;
		s_InQuotes = false;
		s_Discard = false;
		LteAtWrite("\r\nInput cleared\r\n");
		return;
	}
	if (newline && !s_InQuotes)
	{
		if (!s_Discard)
		{
			LteAtSend();
		}
		s_CommandLen = 0;
		s_Discard = false;
		return;
	}
	if (Ch == '"')
	{
		s_InQuotes = !s_InQuotes;
	}
	if (s_Discard)
	{
		return;
	}
	if (Ch == 8 || Ch == 127)
	{
		if (s_CommandLen > 0 && s_Command[--s_CommandLen] == '"')
		{
			s_InQuotes = !s_InQuotes;
		}
		return;
	}
	if ((!newline && Ch < 32 && Ch != '\t') || Ch > 126)
	{
		s_Discard = true;
		LteAtWrite("\r\nInvalid input; command discarded\r\n");
		return;
	}
	if (s_CommandLen == sizeof(s_Command) - 1)
	{
		s_Discard = true;
		LteAtWrite("\r\nCommand too long; command discarded\r\n");
		return;
	}
	s_Command[s_CommandLen++] = newline ? '\n' : (char)Ch;
}

static void LteAtWork(uint32_t Evt, void *pCtx)
{
	char *notification;
	char message[96];
	uint8_t data[64];
	uint32_t drops;
	uint32_t errors;
	int len;
	int i;
	UARTDev_t *uart = s_Uart;
	struct nrf_modem_fault_info fault;

	(void)Evt;
	(void)pCtx;
	s_WorkQueued = false;
	if (!s_FaultShown && nRF91ModemFault(&fault))
	{
		s_FaultShown = true;
		snprintf(message, sizeof(message), "\r\nModem fault 0x%x at 0x%x; reset required\r\n",
			(unsigned)fault.reason, (unsigned)fault.program_counter);
		LteAtWrite(message);
	}
	for (i = 0; i < LTE_AT_NOTIFICATION_COUNT; i++)
	{
		notification = (char *)CFifoPeek(s_Notifications);
		if (notification == nullptr)
		{
			break;
		}
		LteAtWrite("\r\n");
		LteAtWrite(notification);
		CFifoGet(s_Notifications);
	}
	drops = __atomic_load_n(&s_NotificationDrops, __ATOMIC_RELAXED);
	if (drops != s_ReportedDrops)
	{
		snprintf(message, sizeof(message), "\r\nNotifications dropped: %u (full queue or oversized)\r\n",
			(unsigned)(drops - s_ReportedDrops));
		s_ReportedDrops = drops;
		LteAtWrite(message);
	}
	len = s_Uart.Rx(data, sizeof(data));
	errors = uart->RxDropCnt + uart->RxOvrErrCnt + uart->FramErrCnt + uart->ParErrCnt;
	if (errors != s_RxErrors)
	{
		s_RxErrors = errors;
		s_CommandLen = 0;
		s_InQuotes = false;
		s_Discard = true;
		LteAtWrite("\r\nUART receive error; discard through next line ending\r\n");
	}
	for (i = 0; i < len; i++)
	{
		LteAtInput(data[i]);
	}
}

// Application-owned status check. AppRun and AppWait keep their normal behavior.
// UART IRQs wake AppRun; refused queue submissions are retried on the next check.
bool AppCheckStatus(void)
{
	UARTDev_t *uart = s_Uart;
	bool pending = CFifoUsed(uart->hRxFifo) > 0 || CFifoUsed(s_Notifications) > 0 ||
		__atomic_load_n(&s_NotificationDrops, __ATOMIC_RELAXED) != s_ReportedDrops ||
		(!s_FaultShown && nRF91ModemFault(nullptr));

	if (pending && !s_WorkQueued)
	{
		s_WorkQueued = AppEvtHandlerQue(0, nullptr, LteAtWork);
	}
	return !pending && !s_WorkQueued;
}

int main()
{
	int result;
#ifdef MODEM_INIT_CMDS
	size_t i;
#endif
	char message[96];

	if (!AppEvtHandlerInit(g_AppEvtHandlerQueMem, sizeof(g_AppEvtHandlerQueMem)))
	{
		return 1;
	}
	s_Notifications = CFifoInit(s_NotificationMem, sizeof(s_NotificationMem),
		LTE_AT_NOTIFICATION_SIZE, true);
	if (s_Notifications == nullptr || !s_Uart.Init(s_UartCfg))
	{
		return 1;
	}
	LteAtWrite("LteAtClient\r\n");

#ifdef PMIC_DEV
	// Complete power setup before any modem or network initialization.
	if (!s_PmicI2c.Init(s_PmicI2cCfg))
	{
		LteAtWrite("PMIC I2C initialization failed; application stopped\r\n");
		return 1;
	}
	// Init probes the configured device before applying the board settings.
	if (!s_Pmic.Init(s_PmicCfg, &s_PmicI2c))
	{
		LteAtWrite("PMIC initialization failed; application stopped\r\n");
		return 1;
	}
#if defined(PMIC_INPUT_CURRENT_MA) && PMIC_INPUT_CURRENT_MA > 0
	if (!s_Pmic.SetInputCurrentLimit(PMIC_INPUT_CURRENT_MA))
	{
		LteAtWrite("PMIC input-current setup failed; application stopped\r\n");
		return 1;
	}
	snprintf(message, sizeof(message), "PMIC ready; input-current limit %u mA\r\n",
		(unsigned)PMIC_INPUT_CURRENT_MA);
	LteAtWrite(message);
#else
	LteAtWrite("PMIC ready\r\n");
#endif
#endif

	if (!TimerInit(&s_TimerDev, &s_TimerCfg))
	{
		LteAtWrite("Timer initialization failed; application stopped\r\n");
		return 1;
	}
	result = nRF91ModemInit(&s_ModemCfg);
	if (result != 0)
	{
		snprintf(message, sizeof(message), "Modem initialization failed %d, DFU result 0x%x\r\n",
			result, (unsigned)nRF91ModemDfuResult());
		LteAtWrite(message);
		return 1;
	}
#ifdef MODEM_INIT_CMDS
	// Apply the board antenna settings before accepting any RF command.
	for (i = 0; i < sizeof(s_ModemInitCmds) / sizeof(s_ModemInitCmds[0]); i++)
	{
		result = nrf_modem_at_cmd(s_Response, sizeof(s_Response), "%s", s_ModemInitCmds[i]);
		if (result != 0)
		{
			snprintf(message, sizeof(message), "Modem board setup failed at command %u (%d); application stopped\r\n",
				(unsigned)(i + 1), result);
			LteAtWrite(message);
			return 1;
		}
	}
	LteAtWrite("Modem board setup complete\r\n");
#endif
	result = nrf_modem_at_notif_handler_set(LteAtNotification);
	if (result != 0)
	{
		LteAtWrite("Notification handler setup failed; application stopped\r\n");
		return 1;
	}
	LteAtWrite("Ready. Enable terminal local echo; use CR, LF or CRLF.\r\n");
	LteAtWrite("Send one command at a time; wait for its response. No automatic attach.\r\n");
	AppRun();
	return 0;
}
