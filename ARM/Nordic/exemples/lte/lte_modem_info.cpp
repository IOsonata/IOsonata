/**-------------------------------------------------------------------------
@example	lte_modem_info.cpp

@brief	nRF91 modem bring up: start the modem and print what it reports.

Starts the Modem library with the IOsonata glue (modem_nrf91.h) and prints
the modem firmware version, the IMEI, the hardware version and the
functional mode with SysLog on the console UART. It does not attach to a
network.

A plain secure image: link it with gcc_nrf9160_xxaa.ld or gcc_nrf9120_xxaa.ld, the
library and the Modem library, cellular variant:

	sdk-nrfxlib/nrf_modem/lib/cellular/<nrf9160 or nrf9120>/hard-float/libmodem.a

The board.h of the project gives the console UART pins and the timer of the
modem waits.

Optional PMIC setup is in main(), before the modem or network starts.
board.h selects PMIC_DEV, PMIC_I2C_DEVNO, PMIC_I2C_PINS and PMIC_CFG.
PMIC_INPUT_CURRENT_MA optionally calls the selected driver's
SetInputCurrentLimit(). Boards without PMIC_DEV omit the setup.

@author	Hoang Nguyen Hoan
@date	Oct. 6, 2026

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

#include "nrf.h"
#include "nrf_modem.h"
#include "nrf_modem_at.h"
#include "coredev/iopincfg.h"
#include "coredev/uart.h"
#include "syslog.h"
#include "coredev/timer.h"
#include "coredev/system_core_clock.h"
#include "modem_nrf91.h"

#include "board.h"

#ifdef PMIC_DEV
#include "coredev/i2c.h"
#endif

// Console rate, board.h can give another one
#ifndef UART_BAUDRATE
#define UART_BAUDRATE		1000000
#endif

// Longest AT response printed
#define LTE_MODEM_INFO_RESP_SIZE		256

// Trigger of the timer the modem waits use
#define LTE_MODEM_INFO_TIMER_TRIG		0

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
	.RxMemSize = 0,
	.pRxMem = nullptr,
	.TxMemSize = 0,
	.pTxMem = nullptr,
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
	.TimerTrigNo = LTE_MODEM_INFO_TIMER_TRIG,
	.ShmTxSize = 0,
	.ShmRxSize = 0,
	.HeapSize = 0,
	.pShmTrace = nullptr,
	.ShmTraceSize = 0,
	.pLog = nullptr,
	.FaultHandler = nullptr,
	.DfuHandler = nullptr,
};

static UART s_Uart;

// SysLog on the console UART, a record goes out as soon as it is logged.
// 16 records of 256 bytes. A record the UART does not take in full stays in
// the store and the rest goes out at the next log call. bBlocking keeps the
// oldest records when the store is full.
alignas(4) static uint8_t s_SysLogMem[SYSLOG_MEMSIZE(16, 256)];

static const SysLogCfg_t s_SysLogCfg = {
	.pMem = s_SysLogMem,
	.MemSize = sizeof(s_SysLogMem),
	.RecordLen = 256,
	.bBlocking = true,
};

static char s_Resp[LTE_MODEM_INFO_RESP_SIZE];

static void LteModemInfoAt(const char *pCmd)
{
	int res = nrf_modem_at_cmd(s_Resp, sizeof(s_Resp), "%s", pCmd);

	if (res == 0)
	{
		SysLogPrintf(SysLogGet(), "%s\r\n", pCmd);
		SysLogPrintf(SysLogGet(), "%s", s_Resp);
	}
	else
	{
		SysLogPrintf(SysLogGet(), "%s failed %d\r\n", pCmd, res);
	}
}

#if defined(NRF9120_XXAA) && defined(LTE_MODEM_POWER_OFF_TEST)
static void LteModemPowerOffTest(void)
{
	int res;

	if ((NRF_POWER_NS->POWERSTATUS & POWER_POWERSTATUS_LTEMODEM_Msk) == 0U)
	{
		SysLogPrintf(SysLogGet(), "Modem power domain off, System OFF test skipped\r\n");
		return;
	}

	SystemPowerOff();
	res = nrf_modem_at_cmd(s_Resp, sizeof(s_Resp), "AT");
	SysLogPrintf(SysLogGet(), "System OFF refused with modem powered, modem AT response: %s\r\n",
		res == 0 ? "PASS" : "FAIL");
}
#endif

int main()
{
	s_Uart.Init(s_UartCfg);
	SysLogInit(SysLogGet(), &s_SysLogCfg, (DevIntrf_t *)s_Uart, 0, nullptr, 0);

	SysLogPrintf(SysLogGet(), "LteModemInfo\r\n");

#ifdef PMIC_DEV
	// Complete power setup before any modem or network initialization.
	if (!s_PmicI2c.Init(s_PmicI2cCfg))
	{
		SysLogPrintf(SysLogGet(), "PMIC I2C initialization failed; application stopped\r\n");
		return 1;
	}
	// Init probes the configured device before applying the board settings.
	if (!s_Pmic.Init(s_PmicCfg, &s_PmicI2c))
	{
		SysLogPrintf(SysLogGet(), "PMIC initialization failed; application stopped\r\n");
		return 1;
	}
#if defined(PMIC_INPUT_CURRENT_MA) && PMIC_INPUT_CURRENT_MA > 0
	if (!s_Pmic.SetInputCurrentLimit(PMIC_INPUT_CURRENT_MA))
	{
		SysLogPrintf(SysLogGet(), "PMIC input-current setup failed; application stopped\r\n");
		return 1;
	}
	SysLogPrintf(SysLogGet(), "PMIC ready; input-current limit %u mA\r\n",
		(unsigned)PMIC_INPUT_CURRENT_MA);
#else
	SysLogPrintf(SysLogGet(), "PMIC ready\r\n");
#endif
#endif

	if (!TimerInit(&s_TimerDev, &s_TimerCfg))
	{
		SysLogPrintf(SysLogGet(), "Timer init failed\r\n");
	}

	int res = nRF91ModemInit(&s_ModemCfg);

	if (res != 0)
	{
		SysLogPrintf(SysLogGet(), "Modem init failed %d, firmware update result 0x%x\r\n",
								  res, (unsigned)nRF91ModemDfuResult());
	}
	else
	{
		SysLogPrintf(SysLogGet(), "Modem library %s\r\n", nrf_modem_build_version());

		LteModemInfoAt("AT+CGMR");			// Modem firmware version
		LteModemInfoAt("AT+CGSN");			// IMEI
		LteModemInfoAt("AT%HWVERSION");		// Hardware version
		LteModemInfoAt("AT+CFUN?");			// Functional mode
#if defined(NRF9120_XXAA) && defined(LTE_MODEM_POWER_OFF_TEST)
		LteModemPowerOffTest();
#endif
	}

	bool faultshown = false;

	while (1)
	{
		__WFE();

		struct nrf_modem_fault_info fault;

		if (!faultshown && nRF91ModemFault(&fault))
		{
			SysLogPrintf(SysLogGet(), "Modem fault 0x%x at 0x%x\r\n",
									  (unsigned)fault.reason, (unsigned)fault.program_counter);
			faultshown = true;
		}
	}

	return 0;
}
