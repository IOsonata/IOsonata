/**-------------------------------------------------------------------------
@example	dist_sensor_demo.cpp

@brief	Distance sensor on an I2C bus

Reads the distance sensor that board.h selects and prints the distance, the
return signal and the ambient light rates, 5 times per second. board.h selects
the sensor by its name:

	VL53L0X		ST VL53L0X time of flight, at 0x29

and gives the I2C bus with I2C_DEVNO and I2C_PINS. When the shutdown pin of
the sensor is on the MCU, DIST_XSHUT_PORT, DIST_XSHUT_PIN and DIST_XSHUT_PINOP
give it and the demo takes the sensor out of shutdown. With UART_RETARGET and
the UART pins, the Release build prints on the UART at 1000000 baud 8N1,
the Debug build uses semihosting.

@author	Hoang Nguyen Hoan
@date	Oct. 21, 2026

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
#include <stdio.h>

#include "coredev/uart.h"
#include "coredev/interrupt.h"
#include "coredev/i2c.h"
#include "iopinctrl.h"
#include "idelay.h"
#include "stddev.h"
#include "sensors/dist_vl53l0x.h"
#include "board.h"
#ifdef DIST_DISPLAY_53L0A1_ADDR
#include "display/display_x_nucleo_53l0a1.h"
#endif

// Console rate, board.h can give another one
#ifndef UART_BAUDRATE
#define UART_BAUDRATE		1000000
#endif

#ifdef MCUOSC
McuOsc_t g_McuOsc = MCUOSC;
#endif

// Status poll period, a fraction of the 200 ms sample period
#define DIST_DEMO_POLL_MS		20

// Boot time of the sensor after its shutdown pin is released
#define DIST_DEMO_BOOT_MS		2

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
	.MaxRetry = 5,
	.AddrType = I2CADDR_TYPE_NORMAL,
	.NbSlaveAddr = 0,
	.SlaveAddr = {0,},
	.bDmaEn = false,
	.bIntEn = false,
	.IntPrio = IRQ_PRIO_LOW,
	.EvtCB = NULL,
};

static I2C s_I2c;

#ifdef DIST_DISPLAY_53L0A1_ADDR
static DisplayXnucleo53l0a1 s_Display;
static const DisplayCfg_t s_DisplayCfg = {
	.DevAddr = DIST_DISPLAY_53L0A1_ADDR,
};
#endif

// Device default timing budget
static const DistSensorCfg_t s_DistCfg = {
	.DevAddr = 0,
	.OpMode = SENSOR_OPMODE_CONTINUOUS,
	.Freq = 5000,
	.TimingBudget = 0,
	.IntPrio = 0,
	.Inter = 0,
	.IntPol = DEVINTR_POL_LOW,
	.DataRdyCB = NULL,
};

#if defined(VL53L0X)
static DistVl53l0x s_Dist;
static const char s_DistName[] = "VL53L0X";
#else
#error "board.h selects no distance sensor"
#endif

#ifdef DIST_I2C_CLEAR_ON_BOOT
static bool WaitForScl(const IOPinCfg_t &Scl)
{
	int i;

	for (i = 0; i < 100; i++)
	{
		if (IOPinRead(Scl.PortNo, Scl.PinNo))
		{
			return true;
		}
		usDelay(5);
	}
	return false;
}

// A shield can be partway through a read when the board resets its only master.
static bool ClearShieldBus()
{
	const IOPinCfg_t &scl = s_I2cPins[I2C_SCL_IOPIN_IDX];
	const IOPinCfg_t &sda = s_I2cPins[I2C_SDA_IOPIN_IDX];
	int i;

	IOPinConfig(scl.PortNo, scl.PinNo, IOPINOP_GPIO, IOPINDIR_INPUT, scl.Res, IOPINTYPE_OPENDRAIN);
	IOPinConfig(sda.PortNo, sda.PinNo, IOPINOP_GPIO, IOPINDIR_INPUT, sda.Res, IOPINTYPE_OPENDRAIN);
	usDelay(10);
	if (!WaitForScl(scl))
	{
		return false;
	}
	if (IOPinRead(sda.PortNo, sda.PinNo))
	{
		return true;
	}

	IOPinSet(scl.PortNo, scl.PinNo);
	IOPinSet(sda.PortNo, sda.PinNo);
	IOPinConfig(scl.PortNo, scl.PinNo, IOPINOP_GPIO, IOPINDIR_OUTPUT, scl.Res, IOPINTYPE_OPENDRAIN);
	IOPinConfig(sda.PortNo, sda.PinNo, IOPINOP_GPIO, IOPINDIR_OUTPUT, sda.Res, IOPINTYPE_OPENDRAIN);
	for (i = 0; i < 9 && !IOPinRead(sda.PortNo, sda.PinNo); i++)
	{
		IOPinClear(scl.PortNo, scl.PinNo);
		usDelay(5);
		IOPinSet(scl.PortNo, scl.PinNo);
		if (!WaitForScl(scl))
		{
			return false;
		}
		usDelay(5);
	}
	if (!IOPinRead(sda.PortNo, sda.PinNo))
	{
		return false;
	}

	// Generate STOP: SDA rises while SCL is high.
	IOPinClear(scl.PortNo, scl.PinNo);
	usDelay(5);
	IOPinClear(sda.PortNo, sda.PinNo);
	usDelay(5);
	IOPinSet(scl.PortNo, scl.PinNo);
	if (!WaitForScl(scl))
	{
		IOPinSet(sda.PortNo, sda.PinNo);
		return false;
	}
	usDelay(5);
	IOPinSet(sda.PortNo, sda.PinNo);
	usDelay(5);
	return IOPinRead(scl.PortNo, scl.PinNo) && IOPinRead(sda.PortNo, sda.PinNo);
}
#endif

// Keep interrupts running so the UART can finish the last message.
static void WaitForReset()
{
	fflush(stdout);
	while (1)
	{
		__WFI();
	}
}

int main()
{
#ifdef DIST_DISPLAY_53L0A1_ADDR
	bool displayOk;
	bool previousDisplayOk = true;
#endif
#if defined(VL53L0X)
	uint8_t reg = VL53L0X_IDENTIFICATION_MODEL_ID_REG;
	uint8_t id = 0;
#endif

#ifdef UART_RETARGET
	if (s_Uart.Init(s_UartCfg) == false)
	{
		while (1);
	}

#ifdef NDEBUG
	UARTRetargetEnable(s_Uart, STDOUT_FILENO);
#endif
#endif

	printf("\r\nDistance sensor, I2C %d\r\n", I2C_DEVNO);

#ifdef DIST_XSHUT_PORT
	// Out of shutdown
	IOPinConfig(DIST_XSHUT_PORT, DIST_XSHUT_PIN, DIST_XSHUT_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL);
	IOPinSet(DIST_XSHUT_PORT, DIST_XSHUT_PIN);
#endif
	msDelay(DIST_DEMO_BOOT_MS);

#ifdef DIST_I2C_CLEAR_ON_BOOT
	if (!ClearShieldBus())
	{
		printf("I2C bus held low\r\n");
		WaitForReset();
	}
#endif
	if (s_I2c.Init(s_I2cCfg) == false)
	{
		printf("I2C init failed\r\n");

		WaitForReset();
	}

	if (s_Dist.Init(s_DistCfg, &s_I2c) == false)
	{
		printf("%s initialization failed\r\n", s_DistName);
#if defined(VL53L0X)
		if (s_I2c.Read(VL53L0X_I2C_DEV_ADDR, &reg, 1, &id, 1) == 1)
		{
			printf("Model ID at 0x%02X = 0x%02X (expected 0x%02X)\r\n",
				   VL53L0X_I2C_DEV_ADDR, (unsigned)id, VL53L0X_IDENTIFICATION_MODEL_ID);
		}
		else
		{
			printf("Cannot read model ID at 0x%02X\r\n", VL53L0X_I2C_DEV_ADDR);
		}
#endif

		WaitForReset();
	}

	printf("%s at 0x%02lX: found, %lu us per measurement\r\n", s_DistName, (unsigned long)s_Dist.DeviceAddress(),
		   (unsigned long)s_Dist.TimingBudget());

#ifdef DIST_DISPLAY_53L0A1_ADDR
	if (s_Display.Init(s_DisplayCfg, &s_I2c))
	{
		displayOk = s_Display.Fill('8');
		msDelay(600);
		displayOk = s_Display.ShowNumber(1234) && displayOk;
		msDelay(600);
		displayOk = s_Display.Fill('-') && displayOk;
		if (!displayOk)
		{
			printf("Display write failed\r\n");
		}
	}
	else
	{
		printf("Display initialization failed\r\n");
	}
#endif
	if (s_Dist.Enable() == false)
	{
		printf("%s: could not start ranging\r\n", s_DistName);
		WaitForReset();
	}

	while (1)
	{
		if (s_Dist.UpdateData())
		{
			DistSensorData_t d;

			s_Dist.Read(d);
#ifdef DIST_DISPLAY_53L0A1_ADDR
			if (s_Display.Valid())
			{
				if (d.Status == DISTSENSOR_STATUS_VALID && d.Distance <= 9999)
				{
					displayOk = s_Display.ShowNumber(d.Distance);
				}
				else
				{
					displayOk = s_Display.Fill('-');
				}
				if (!displayOk && previousDisplayOk)
				{
					printf("Display write failed\r\n");
				}
				previousDisplayOk = displayOk;
			}
#endif

			if (d.Status == DISTSENSOR_STATUS_VALID)
			{
				printf("Distance %lu mm, ", (unsigned long)d.Distance);
			}
			else
			{
				printf("No distance, status %u, ", (unsigned)d.Status);
			}
			printf("signal %lu kcps, ambient %lu kcps\r\n", (unsigned long)d.SignalRate, (unsigned long)d.AmbientRate);
		}
		msDelay(DIST_DEMO_POLL_MS);
	}

	return 0;
}
