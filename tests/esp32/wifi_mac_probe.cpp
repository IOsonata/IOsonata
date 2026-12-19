/**-------------------------------------------------------------------------
@file	wifi_mac_probe.cpp

@brief	ESP32-C6 independent PHY startup and MAC-ready hardware probe.

@author	Hoang Nguyen Hoan
@date	Dec. 20, 2026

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

#include "app_evt_handler.h"
#include "coredev/system_core_clock.h"
#include "coredev/uart.h"
#include "idelay.h"
#include "phy_esp32.h"
#include "system_modem_esp32c6.h"
#include "syslog.h"
#include "board.h"

// Addresses checked against the pinned C6 libpp.a hardware functions.
// This probe implements only the ready request at the start of hal_init.
// It does not call hal_init, program packet queues or enable MAC interrupts.
#define MAC_READY_REG		0x600A4DDCU
#define MAC_READY_REQUEST	(1U << 1)
#define MAC_READY_STATUS		(1U << 0)
#define MAC_READY_POLLS		10000U
#define MAC_READY_POLL_US	10U

typedef struct {
	const char *pName;
	uintptr_t Address;
} ProbeRegister_t;

static const ProbeRegister_t s_ClockRegisters[] = {
	{"MODEM_CLK_CONF", 0x600A9804U},
	{"MODEM_CLK_CONF1", 0x600A9814U},
	{"MODEM_CLK_MAP", 0x600A980CU},
	{"MODEM_LP_CLOCK", 0x600AF018U},
};
static const ProbeRegister_t s_MacRegisters[] = {
	{"MAC_READY", MAC_READY_REG},
	{"MAC_CONTROL", 0x600A4C00U},
	{"MAC_INTERRUPT_ENABLE", 0x600A4C40U},
	{"MAC_INTERRUPT_EVENT", 0x600A4C48U},
	{"RX_CONTROL", 0x600A4080U},
	{"RX_BASE", 0x600A4084U},
	{"RX_NEXT", 0x600A4088U},
	{"RX_LAST", 0x600A408CU},
};

static const IOPinCfg_t s_UartPins[] = UART_PINS;
static const UARTCfg_t s_UartCfg = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_UartPins,
	.NbIOPins = sizeof(s_UartPins) / sizeof(s_UartPins[0]),
	.Rate = 1000000,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	// Foreground diagnostics must remain usable if a radio call returns
	// with an unexpected CPU interrupt state. This selects existing UART
	// polling support; it does not change global interrupt state.
	.bIntMode = false,
};
alignas(4) static uint8_t s_LogMem[SYSLOG_MEMSIZE(8, 160)];
static const SysLogCfg_t s_LogCfg = {
	.pMem = s_LogMem,
	.MemSize = sizeof(s_LogMem),
	.RecordLen = 160,
	.bBlocking = true,
};
static UARTDev_t s_Uart;

static uint32_t ProbeInterruptState(void);
static void ProbeRegisters(const char *pStage, const ProbeRegister_t *pRegs,
	unsigned Count);
static bool ProbeMacReady(void);
static bool ProbeRadio(void);

static uint32_t ProbeInterruptState(void)
{
	uint32_t state;

	__asm__ volatile ("csrr %0, mstatus" : "=r" (state));
	return state & (1U << 3);
}

static void ProbeRegisters(const char *pStage, const ProbeRegister_t *pRegs,
	unsigned Count)
{
	unsigned i;
	uint32_t value;

	for (i = 0; i < Count; i++)
	{
		value = *(volatile const uint32_t *)pRegs[i].Address;
		SysLogPrintf(SysLogGet(), "%s %s [%08lx]=%08lx\r\n", pStage,
			pRegs[i].pName, (unsigned long)pRegs[i].Address, (unsigned long)value);
	}
}

static bool ProbeMacReady(void)
{
	volatile uint32_t *ready;
	uint32_t before;
	uint32_t value;
	unsigned polls;

	ready = (volatile uint32_t *)MAC_READY_REG;
	before = *ready;
	SysLogPrintf(SysLogGet(), "BEGIN MAC ready request; before=%08lx\r\n",
		(unsigned long)before);
	*ready = before | MAC_READY_REQUEST;
	for (polls = 0; polls < MAC_READY_POLLS; polls++)
	{
		value = *ready;
		if (value & MAC_READY_STATUS)
		{
			SysLogPrintf(SysLogGet(), "PASS MAC ready; polls=%u value=%08lx\r\n",
				polls + 1U, (unsigned long)value);
			return true;
		}
		usDelay(MAC_READY_POLL_US);
	}
	SysLogPrintf(SysLogGet(), "FAIL MAC ready timeout; value=%08lx\r\n",
		(unsigned long)*ready);
	return false;
}

static bool ProbeRadio(void)
{
	uint8_t mac[6];
	uint32_t cpuBefore;
	uint32_t cpuAfter;
	uint32_t irqBefore;
	uint32_t irqAfter;
	int status;
	bool ready;

	cpuBefore = SystemCoreClockGet();
	irqBefore = ProbeInterruptState();
	SysLogPrintf(SysLogGet(), "C6 revision=%lu CPU=%lu Hz MIE=%lu\r\n",
		(unsigned long)Esp32C6Revision(), (unsigned long)cpuBefore,
		(unsigned long)(irqBefore != 0));
	Esp32PhyMac(mac);
	SysLogPrintf(SysLogGet(), "Factory MAC=%02x:%02x:%02x:%02x:%02x:%02x\r\n",
		(unsigned)mac[0], (unsigned)mac[1], (unsigned)mac[2],
		(unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
	ProbeRegisters("BEFORE", s_ClockRegisters,
		sizeof(s_ClockRegisters) / sizeof(s_ClockRegisters[0]));
	if (!SystemHighFreqClockEnable())
	{
		SysLogPrintf(SysLogGet(), "FAIL high-frequency clock request\r\n");
		return false;
	}
	if (rtc_clk_xtal_freq_get() != 40)
	{
		SysLogPrintf(SysLogGet(), "FAIL C6 PHY requires configured 40 MHz crystal\r\n");
		SystemHighFreqClockDisable();
		return false;
	}
	Esp32C6WifiClockEnable();
	Esp32C6WifiReset();
	ProbeRegisters("RESET", s_MacRegisters,
		sizeof(s_MacRegisters) / sizeof(s_MacRegisters[0]));
	Esp32C6WifiPhyClockEnable();
	Esp32PhyEnable();
	SysLogPrintf(SysLogGet(), "BEGIN PHY full calibration; vendor MAC absent\r\n");
	// Allow the last console bytes to leave before entering vendor code.
	// A stall inside that code leaves the BEGIN line as the last checkpoint.
	msDelay(5);
	status = Esp32PhyCalibrate();
	Esp32C6WifiPhyCalibrationEnd();
	SysLogPrintf(SysLogGet(), "%s PHY calibration; status=%d\r\n",
		status == 0 ? "PASS" : "FAIL", status);
	ready = false;
	if (status == 0)
	{
		ProbeRegisters("CALIBRATED", s_MacRegisters,
			sizeof(s_MacRegisters) / sizeof(s_MacRegisters[0]));
		ready = ProbeMacReady();
		ProbeRegisters("PROBED", s_MacRegisters,
			sizeof(s_MacRegisters) / sizeof(s_MacRegisters[0]));
	}
	SysLogPrintf(SysLogGet(), "BEGIN radio release\r\n");
	// No packet DMA was started. Reset the MAC before releasing its clocks.
	Esp32C6WifiReset();
	Esp32PhyDisable();
	Esp32C6WifiPhyClockDisable();
	Esp32C6WifiClockDisable();
	SystemHighFreqClockDisable();
	cpuAfter = SystemCoreClockGet();
	irqAfter = ProbeInterruptState();
	ProbeRegisters("RELEASED", s_ClockRegisters,
		sizeof(s_ClockRegisters) / sizeof(s_ClockRegisters[0]));
	SysLogPrintf(SysLogGet(), "%s CPU clock retained; before=%lu after=%lu\r\n",
		cpuAfter == cpuBefore ? "PASS" : "FAIL",
		(unsigned long)cpuBefore, (unsigned long)cpuAfter);
	SysLogPrintf(SysLogGet(), "%s CPU interrupt enable retained; before=%lu after=%lu\r\n",
		irqAfter == irqBefore ? "PASS" : "FAIL",
		(unsigned long)(irqBefore != 0), (unsigned long)(irqAfter != 0));
	return status == 0 && ready && cpuAfter == cpuBefore && irqAfter == irqBefore;
}

int main(void)
{
	bool result;

	if (!UARTInit(&s_Uart, &s_UartCfg))
	{
		return 1;
	}
	if (!SysLogInitNoTimer(SysLogGet(), &s_LogCfg, &s_Uart.DevIntrf, 0, 0))
	{
		UARTprintf(&s_Uart, "WifiMacProbe: log initialization failed\r\n");
		return 1;
	}
	SysLogPrintf(SysLogGet(), "WifiMacProbe C6; PHY and MAC-ready test\r\n");
	result = ProbeRadio();
	SysLogPrintf(SysLogGet(), "STARTUP PROBE %s\r\n", result ? "PASS" : "FAIL");
	SysLogPrintf(SysLogGet(), "RX/TX NOT TESTED: packet-engine initialization pending\r\n");
	SysLogPrintf(SysLogGet(), "Capture this complete log, then power-cycle to repeat.\r\n");
	AppRun();
	return 0;
}
