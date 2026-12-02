// LPCXpresso54628 bench test of RTC alarm wake from SystemPowerOff().
#include <stdio.h>

#include "LPC546xx.h"
#include "coredev/iopincfg.h"
#include "iopinctrl.h"
#include "coredev/system_core_clock.h"
#include "coredev/uart.h"
#include "idelay.h"
#include "rtc_lpc546xx.h"
#include "board.h"

#define RTC_TEST_MATCH_REG 5
#define RTC_TEST_MARKER_REG 6
#define RTC_TEST_MARKER 0x52504431UL

static const IOPinCfg_t s_Pins[] = {
	{UART_RX_PORT, UART_RX_PIN, UART_RX_PINOP, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL},
	{UART_TX_PORT, UART_TX_PIN, UART_TX_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}
};

static const UARTCfg_t s_Console = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_Pins,
	.NbIOPins = 2,
	.Rate = UART_BAUDRATE,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = false,
	.bFifoBlocking = true
};

static const RtcCfg_t s_RtcCfg = {
	.DevNo = 0,
	.ClkSrc = RTC_CLKSRC_LFXTAL,
	.EvtHandler = nullptr
};

static UARTDev_t s_Uart;
static RtcLpc546xx s_Rtc;

static void Print(const char *pText)
{
	uint8_t byte;

	while (*pText)
	{
		byte = *pText++;
		while (UARTTx(&s_Uart, &byte, 1) != 1)
		{
		}
		usDelay(12);
	}
}

int main()
{
	struct tm now;
	RtcAlarm_t alarm = {0, -1, -1, -1, -1};
	uint32_t reset = SystemResetReason();
	uint32_t marker = SystemRetRegRead(RTC_TEST_MARKER_REG);
	uint32_t expected;
	uint32_t ctrl;
	uint32_t match;
	uint32_t count;
	uint32_t secondsLeft;
	char line[128];
	bool valid;

	// RTC Init clears the previous alarm. Capture it before Init.
	SYSCON->AHBCLKCTRLSET[0] = SYSCON_AHBCLKCTRL_RTC_MASK;
	(void)SYSCON->AHBCLKCTRL[0];
	ctrl = RTC->CTRL;
	match = RTC->MATCH;
	count = RTC->COUNT;
	expected = SystemRetRegRead(RTC_TEST_MATCH_REG);

	if (!UARTInit(&s_Uart, &s_Console))
	{
		return 1;
	}
	Print("LPC54628 RTC System OFF test\r\n");
	if (marker == RTC_TEST_MARKER)
	{
		valid = (ctrl & RTC_CTRL_ALARM1HZ_MASK) && match == expected &&
			count - expected <= 2U && !(reset & (SYSTEM_RESET_PIN | SYSTEM_RESET_WDT | SYSTEM_RESET_SOFT));
		snprintf(line, sizeof(line), "Reset %08lx RTC CTRL %08lx expected %lu MATCH %lu COUNT %lu\r\n",
			(unsigned long)reset, (unsigned long)ctrl, (unsigned long)expected,
			(unsigned long)match, (unsigned long)count);
		Print(line);
		(void)SystemRetRegWrite(RTC_TEST_MARKER_REG, 0);
		Print(valid ? "System OFF RTC wake: PASS\r\n" : "System OFF RTC wake: FAIL\r\n");
	}
	if (!s_Rtc.Init(s_RtcCfg, nullptr))
	{
		Print("RTC initialization failed\r\n");
		return 1;
	}
	IOPinConfig(WAKE_BUT_PORT, WAKE_BUT_PIN, WAKE_BUT_PINOP, IOPINDIR_INPUT,
		IOPINRES_PULLUP, IOPINTYPE_NORMAL);
	Print("Press and release SW4 to start the RTC wake test\r\n");
	while (IOPinRead(WAKE_BUT_PORT, WAKE_BUT_PIN))
	{
		msDelay(10);
	}
	while (!IOPinRead(WAKE_BUT_PORT, WAKE_BUT_PIN))
	{
		msDelay(10);
	}
	if (!s_Rtc.GetTime(now, nullptr))
	{
		Print("Cannot read RTC time\r\n");
		return 1;
	}
	alarm.Sec = (now.tm_sec + 5) % 60;
	if (!s_Rtc.SetAlarm(0, alarm))
	{
		Print("Cannot arm RTC alarm\r\n");
		return 1;
	}
	match = RTC->MATCH;
	secondsLeft = match - RTC->COUNT;
	if (secondsLeft < 3 || secondsLeft > 5 ||
		(RTC->CTRL & (RTC_CTRL_ALARMDPD_EN_MASK | RTC_CTRL_ALARM1HZ_MASK)) != RTC_CTRL_ALARMDPD_EN_MASK ||
		!SystemRetRegWrite(RTC_TEST_MATCH_REG, match) ||
		!SystemRetRegWrite(RTC_TEST_MARKER_REG, RTC_TEST_MARKER))
	{
		Print("RTC alarm setup failed\r\n");
		return 1;
	}
	Print("Entering System OFF, waiting for RTC alarm\r\n");
	msDelay(2);
	SystemPowerOff();
	(void)SystemRetRegWrite(RTC_TEST_MARKER_REG, 0);
	Print("SystemPowerOff returned: FAIL\r\n");
	return 1;
}
