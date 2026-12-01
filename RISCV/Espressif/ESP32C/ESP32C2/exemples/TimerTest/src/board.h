/**-------------------------------------------------------------------------
@file board.h
@brief ESP32C2 TimerTest UART configuration.
@license MIT License
Copyright (c) 2026 I-SYST inc. All rights reserved.
----------------------------------------------------------------------------*/
#ifndef __BOARD_H__
#define __BOARD_H__

#include "coredev/iopincfg.h"
#include "coredev/timer.h"
#include "esp32c2.h"
#include "esp32xx_uart.h"

#define UART_DEVNO 0
#define UART_BAUDRATE 1000000
#define UART_RX_PORT 0
#define UART_TX_PORT 0
#define UART_RX_PIN 5
#define UART_TX_PIN 4
#define UART_RX_PINOP ESP32_PINOP_U0RXD
#define UART_TX_PINOP ESP32_PINOP_U0TXD

// On this 40 MHz XTAL board SYSTIMER runs at 16 MHz. Use unit 0 as the
// reference so the only Timer Group timer stays available for sDelay.
static inline uint64_t TimerTestSysTickCount(TimerDev_t * const pTimer)
{
	volatile uint32_t * const regs = (volatile uint32_t *)ESP32_SYSTIMER_BASE;
	uint32_t high;
	uint32_t low;

	(void)pTimer;
	regs[0x04U / 4U] = 1UL << 30;
	while ((regs[0x04U / 4U] & (1UL << 29)) == 0U)
	{
	}
	high = regs[0x40U / 4U];
	low = regs[0x44U / 4U];
	return ((uint64_t)high << 32) | low;
}

static inline bool TimerTestBoardRefInit(TimerDev_t * const pTimer)
{
	pTimer->GetTickCount = TimerTestSysTickCount;
	pTimer->Freq = 16000000U;
	return true;
}

#define TIMER_TEST_REF_INIT TimerTestBoardRefInit

#endif // __BOARD_H__
