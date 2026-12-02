// SPDX-License-Identifier: MIT
#include <stdio.h>
#include "coredev/uart.h"
#include "coredev/interrupt.h"
#include "stddev.h"
#include "board.h"
#include "coredev/i2c.h"
#include "idelay.h"

#ifndef UART_BAUDRATE
#define UART_BAUDRATE 1000000
#endif

#ifdef UART_RETARGET
static const IOPinCfg_t s_UartPins[] = {
	{UART_RX_PORT, UART_RX_PIN, UART_RX_PINOP, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
	{UART_TX_PORT, UART_TX_PIN, UART_TX_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
};

alignas(4) static uint8_t s_UartTxMem[CFIFO_MEMSIZE(256)];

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
	.IntPrio = IRQ_PRIO_NORMAL,
	.EvtCB = NULL,
	.bFifoBlocking = true,
	.RxMemSize = 0,
	.pRxMem = NULL,
	.TxMemSize = sizeof(s_UartTxMem),
	.pTxMem = s_UartTxMem,
	.bDMAMode = false,
};
static UART s_Uart;
#endif

static const IOPinCfg_t s_I2cPins[] = I2C_PINS;

static const I2CCfg_t s_I2cCfg = {
	.DevNo = I2C_DEVNO,
	.Type = I2CTYPE_STANDARD,
	.Mode = I2CMODE_MASTER,
	.pIOPinMap = s_I2cPins,
	.NbIOPins = sizeof(s_I2cPins) / sizeof(IOPinCfg_t),
	.Rate = 100000,
	.MaxRetry = 1,
	.AddrType = I2CADDR_TYPE_NORMAL,
	.NbSlaveAddr = 0,
	.SlaveAddr = {0,},
	.bDmaEn = false,
	.bIntEn = false,
	.IntPrio = IRQ_PRIO_LOW,
	.EvtCB = NULL,
};

static I2C s_I2c;
static ACCEL_DRIVER s_Accel;
static const AccelSensorCfg_t s_AccelCfg = {
	.DevAddr = ACCEL_ADDR,
	.OpMode = SENSOR_OPMODE_CONTINUOUS,
	.Freq = 50000,
	.Scale = 2,
};

int main()
{
	AccelSensorData_t data;

#ifdef UART_RETARGET
	if (s_Uart.Init(s_UartCfg) == false)
	{
		while (1);
	}

	UARTRetargetEnable(s_Uart, STDOUT_FILENO);
	setvbuf(stdout, NULL, _IONBF, 0);
#endif

	if (!s_I2c.Init(s_I2cCfg) || !s_Accel.Init(s_AccelCfg, &s_I2c, NULL))
	{
		puts("Accelerometer initialization failed");
		return 1;
	}
	printf("Accelerometer ID 0x%02lx, +/- %u g, %lu mHz\r\n",
		(unsigned long)s_Accel.DeviceID(), s_Accel.Scale(), (unsigned long)s_Accel.SamplingFrequency());
	while (1)
	{
		msDelay(200);
		if (s_Accel.UpdateData() && s_Accel.Read(data))
		{
			printf("X %ld  Y %ld  Z %ld mg\r\n", (long)(data.X * 1000),
				(long)(data.Y * 1000), (long)(data.Z * 1000));
		}
		else
		{
			puts("No new XYZ sample");
		}
	}
}
