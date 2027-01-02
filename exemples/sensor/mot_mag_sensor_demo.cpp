/**-------------------------------------------------------------------------
@example	mot_mag_sensor_demo.cpp

@brief	Accelerometer, gyroscope and magnetometer on two buses

Reads a LSM6DSV family accelerometer and gyroscope on SPI and a MMC5983MA
magnetometer on I2C, the two sensors of the I-SYST SM-LSM6DSV32X-MMC5983MA
module as shipped. Prints the three in the axes of the accelerometer.

board.h gives the pins and the model of the LSM6DSV family.

@author	Hoang Nguyen Hoan
@date	Jan. 2, 2027

@license

MIT License

Copyright (c) 2027, I-SYST inc., all rights reserved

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
#include <math.h>

#include "coredev/uart.h"
#include "coredev/interrupt.h"
#include "coredev/i2c.h"
#include "coredev/spi.h"
#include "idelay.h"
#include "stddev.h"
#include "sensors/ag_lsm6dsv.h"
#include "sensors/mag_mmc5983ma.h"
#include "board.h"

// Console rate, board.h can give another one
#ifndef UART_BAUDRATE
#define UART_BAUDRATE		1000000
#endif

#ifdef MCUOSC
McuOsc_t g_McuOsc = MCUOSC;
#endif

// Status poll period, below the sample period of the fastest sensor
#define POLL_MS				2

// One line printed for this number of magnetometer samples
#define PRINT_DIV			10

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

static const IOPinCfg_t s_SpiPins[] = SPI_PINS;

// SPI mode 3
static const SPICfg_t s_SpiCfg = {
	.DevNo = SPI_DEVNO,
	.Phy = SPIPHY_NORMAL,
	.Mode = SPIMODE_MASTER,
	.pIOPinMap = s_SpiPins,
	.NbIOPins = sizeof(s_SpiPins) / sizeof(IOPinCfg_t),
	.Rate = 1000000,
	.DataSize = 8,
	.MaxRetry = 5,
	.BitOrder = SPIDATABIT_MSB,
	.DataPhase = SPIDATAPHASE_SECOND_CLK,
	.ClkPol = SPICLKPOL_LOW,
	.ChipSel = SPICSEL_AUTO,
	.bDmaEn = false,
	.bIntEn = false,
	.IntPrio = IRQ_PRIO_LOW,
	.EvtCB = NULL,
};

static SPI s_Spi;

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

static const AccelSensorCfg_t s_AccelCfg = {
	.DevAddr = IMU_CS_IDX,
	.OpMode = SENSOR_OPMODE_CONTINUOUS,
	.Freq = 120000,
	.Scale = IMU_ACCEL_SCALE,
	.FltrFreq = 0,
	.Inter = 0,
	.IntPol = DEVINTR_POL_HIGH,
	.IntHandler = NULL,
	.bFifoEn = false,
};

static const GyroSensorCfg_t s_GyroCfg = {
	.DevAddr = IMU_CS_IDX,
	.OpMode = SENSOR_OPMODE_CONTINUOUS,
	.Freq = 120000,
	.Sensitivity = 500,
	.FltrFreq = 0,
	.Inter = 0,
	.IntPol = DEVINTR_POL_HIGH,
	.bFifoEn = false,
};

static const MagSensorCfg_t s_MagCfg = {
	.DevAddr = MMC5983MA_I2C_DEV_ADDR,
	.OpMode = SENSOR_OPMODE_CONTINUOUS,
	.Freq = 50000,
	.Precision = MAGSENSOR_PRECISION_HIGH,
	.Inter = 0,
	.IntPol = DEVINTR_POL_HIGH,
	.bFifoEn = false,
};

// Magnetometer axes to accelerometer axes on the module: X = -Y, Y = X, Z = -Z.
// Row is the magnetometer axis, column the result.
static const float s_MagAxis[3][3] = {
	{ 0, 1, 0 },
	{ -1, 0, 0 },
	{ 0, 0, -1 },
};
static const float s_MagOffset[3] = { 0, 0, 0 };

static AgLsm6dsv s_Imu(IMU_MODEL);
static MagMmc5983ma s_Mag;

// Prints a value with 2 decimals, without floating point printf
static void PrintCenti(const char *pName, float Val)
{
	int32_t c = (int32_t)(Val * 100.0f + (Val < 0 ? -0.5f : 0.5f));
	const char *sign = c < 0 ? "-" : "";
	uint32_t v = c < 0 ? 0U - (uint32_t)c : (uint32_t)c;

	printf("%s%s%lu.%02lu", pName, sign, (unsigned long)(v / 100), (unsigned long)(v % 100));
}

static void PrintAxes(const char *pName, const float (&Val)[3], const char *pUnit)
{
	printf("%s", pName);
	PrintCenti(" ", Val[0]);
	PrintCenti(" ", Val[1]);
	PrintCenti(" ", Val[2]);
	printf(" %s", pUnit);
}

int main()
{
	int cnt = 0;

#ifdef UART_RETARGET
	if (s_Uart.Init(s_UartCfg) == false)
	{
		while (1);
	}

#ifdef NDEBUG
	UARTRetargetEnable(s_Uart, STDOUT_FILENO);
#endif
#endif

	printf("\r\nLSM6DSV family and MMC5983MA\r\n");

	if (s_Spi.Init(s_SpiCfg) == false || s_I2c.Init(s_I2cCfg) == false)
	{
		printf("SPI or I2C init failed\r\n");

		return 1;
	}

	if (s_Imu.Init(s_AccelCfg, &s_Spi) == false || s_Imu.Init(s_GyroCfg, &s_Spi) == false)
	{
		printf("LSM6DSV family: not found\r\n");

		return 1;
	}

	// The auxiliary pins are open on the module as shipped
	s_Imu.AuxPullUp(true);

	if (s_Mag.Init(s_MagCfg, &s_I2c) == false)
	{
		printf("MMC5983MA: not found\r\n");

		return 1;
	}

	s_Mag.SetCalibration(s_MagAxis, s_MagOffset);

	printf("WHO_AM_I 0x%02X, %u g, %u dps\r\n", (unsigned)((AccelSensor&)s_Imu).DeviceID(),
		   (unsigned)((AccelSensor&)s_Imu).Scale(), (unsigned)((GyroSensor&)s_Imu).Sensitivity());

	s_Imu.Enable();
	s_Mag.Enable();

	while (1)
	{
		s_Imu.UpdateData();

		if (s_Mag.UpdateData() && ++cnt >= PRINT_DIV)
		{
			AccelSensorData_t a;
			GyroSensorData_t g;
			MagSensorData_t m;

			cnt = 0;
			s_Imu.Read(a);
			s_Imu.Read(g);
			s_Mag.Read(m);

			const float acc[3] = { a.X, a.Y, a.Z };
			const float gyro[3] = { g.X, g.Y, g.Z };
			const float mag[3] = { m.X, m.Y, m.Z };

			PrintAxes("A", acc, "g, ");
			PrintAxes("G", gyro, "dps, ");
			PrintAxes("M", mag, "uT, ");
			PrintCenti("magnitude ", sqrtf(m.X * m.X + m.Y * m.Y + m.Z * m.Z));
			PrintCenti(" uT, temperature ", a.Temp);
			printf(" C\r\n");
		}

		msDelay(POLL_MS);
	}

	return 0;
}
