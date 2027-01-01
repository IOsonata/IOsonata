/**-------------------------------------------------------------------------
@example main.cpp

@brief Thingy:91 X and WildThing51 nPM1300 PMIC test.

The default test is board-safe: it attaches without changing charger or
regulator state, configures only the NTC ADC selector, then reports PMIC,
battery-voltage, current, temperature, SOC, BUCK, load-switch and board GPIO status.
Fuel gauging uses the LP803448 model for the original Thingy:91 X battery.
WildThing51 reports PMIC and regulator status without configuring a battery.
Programming tests are compile-time guarded and disabled by default.

@license
MIT License

Copyright (c) 2026 I-SYST inc.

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
-------------------------------------------------------------------------*/
#include <limits.h>

#include "coredev/i2c.h"
#include "coredev/uart.h"
#include "idelay.h"

#include "board.h"

#if NPM1300_TEST_BATTERY_MODEL
#include "pwrmgnt/pm_npm1300_fuel.h"
#include "coredev/timer.h"
#include "lp803448_model.h"
#include "thingy91x_board.h"
#else
#include "pwrmgnt/pm_npm1300.h"
#if NPM1300_TEST_PROGRAM_CHARGER || NPM1300_TEST_PROGRAM_RAILS
#error "WildThing51 charger and rail programming requires board-specific settings"
#endif
#endif

#define UART_FIFO_SIZE	CFIFO_MEMSIZE(256)

static uint8_t s_UartTxBuffer[UART_FIFO_SIZE];

static const IOPinCfg_t s_UartPins[] = {
	{UART_RX_PORT, UART_RX_PIN, UART_RX_PINOP,
	 IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
	{UART_TX_PORT, UART_TX_PIN, UART_TX_PINOP,
	 IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
};

static const UARTCfg_t s_UartCfg = {
	UART_DEVNO,
	s_UartPins,
	sizeof(s_UartPins) / sizeof(s_UartPins[0]),
	115200,
	8,
	UART_PARITY_NONE,
	1,
	UART_FLWCTRL_NONE,
	true,
	1,
	NULL,
	true,
	0,
	NULL,
	UART_FIFO_SIZE,
	s_UartTxBuffer,
};

static const IOPinCfg_t s_I2cPins[] = {
	{I2C_SDA_PORT, I2C_SDA_PIN, I2C_SDA_PINOP,
	 IOPINDIR_BI, IOPINRES_PULLUP, IOPINTYPE_OPENDRAIN},
	{I2C_SCL_PORT, I2C_SCL_PIN, I2C_SCL_PINOP,
	 IOPINDIR_OUTPUT, IOPINRES_PULLUP, IOPINTYPE_OPENDRAIN},
};

static const I2CCfg_t s_I2cCfg = {
	.DevNo = I2C_DEVNO,
	.Type = I2CTYPE_STANDARD,
	.Mode = I2CMODE_MASTER,
	.pIOPinMap = s_I2cPins,
	.NbIOPins = sizeof(s_I2cPins) / sizeof(s_I2cPins[0]),
	.Rate = 100000,
	.MaxRetry = 5,
	.AddrType = I2CADDR_TYPE_NORMAL,
	.NbSlaveAddr = 0,
	.SlaveAddr = {0,},
	.bDmaEn = true,
	.bIntEn = false,
	.IntPrio = 7,
	.EvtCB = NULL,
};

#if NPM1300_TEST_BATTERY_MODEL
static const BatProfile_t s_BatteryProfile = {
	.OpVolt = 3700,
	.ChrgVolt = 4200,
	.Capacity = 1350,
	.ThermBetaConst = 3435,
	.ThermResistor = 10,
};

static const TimerCfg_t s_TimerCfg = {0, TIMER_CLKSRC_DEFAULT, 32768, 7, NULL, false};
#endif

UART g_Uart;
I2C g_I2c;
#if NPM1300_TEST_BATTERY_MODEL
PmnPM1300FuelGauge g_Pmic;
Timer g_SampleTimer;
#else
PmnPM1300 g_Pmic;
#endif

static void PrintStatus()
{
	uint8_t charger;
	uint8_t chargerErrors;
	uint8_t vbus;
	uint8_t ntc;
	uint8_t resetCause;
	uint8_t voltageCode;
	uint8_t buckStatus;
	uint8_t ldswStatus;
#if NPM1300_TEST_BATTERY_MODEL
	int32_t batteryMv;
	int32_t temperature;
	bool npm6001Ready;
	int32_t currentUa;
	uint16_t level;
#endif

	if (!g_Pmic.ReadStatus(charger, chargerErrors, vbus, ntc, resetCause))
	{
		g_Uart.printf("nPM1300 status read failed\r\n");
		return;
	}

#if NPM1300_TEST_BATTERY_MODEL
	batteryMv = g_Pmic.Voltage();
	temperature = g_Pmic.Temperature();
	currentUa = g_Pmic.Current();
	level = g_Pmic.Level();
#endif

	g_Uart.printf("charger=0x%02x errors=0x%02x vbus=0x%02x ntc=0x%02x reset=0x%02x\r\n",
		(unsigned)charger, (unsigned)chargerErrors, (unsigned)vbus,
		(unsigned)ntc, (unsigned)resetCause);
#if NPM1300_TEST_BATTERY_MODEL
	g_Uart.printf("VBAT=%ld mV temp=%ld dC battery_state=%u level=%u charging=%u\r\n",
		(long)batteryMv, (long)temperature, (unsigned)g_Pmic.BatteryState(),
		(unsigned)g_Pmic.Level(), g_Pmic.Charging() ? 1U : 0U);

	if (currentUa != INT32_MIN)
		g_Uart.printf("IBAT=%ld uA (positive=discharge)\r\n", (long)currentUa);
	else
		g_Uart.printf("IBAT unavailable\r\n");
	if (level != UINT16_MAX)
		g_Uart.printf("SOC=%u.%u%%\r\n", level / 10U, level % 10U);
	else
		g_Uart.printf("SOC unavailable\r\n");
#endif

	if (g_Pmic.ReadBuckStatus(0, voltageCode, buckStatus))
		g_Uart.printf("BUCK1 code=%u status=0x%02x\r\n",
			(unsigned)voltageCode, (unsigned)buckStatus);
	if (g_Pmic.ReadBuckStatus(1, voltageCode, buckStatus))
		g_Uart.printf("BUCK2 code=%u status=0x%02x\r\n",
			(unsigned)voltageCode, (unsigned)buckStatus);
	if (g_Pmic.ReadLoadSwitchStatus(ldswStatus))
		g_Uart.printf("LDSW status=0x%02x\r\n", (unsigned)ldswStatus);
#if NPM1300_TEST_BATTERY_MODEL
	if (Thingy91XNpm6001Ready(g_Pmic, npm6001Ready))
		g_Uart.printf("GPIO4 nPM6001_READY=%u\r\n", npm6001Ready ? 1U : 0U);
#endif
}

int main()
{
#if NPM1300_TEST_BATTERY_MODEL
	bool fuelStarted;
	FuelGaugeCfg_t fuelCfg = {
		NPM1300_I2C_7BITS_ADDR,
		s_BatteryProfile,
		NULL
	};
#endif

	if (!g_Uart.Init(s_UartCfg))
		return 1;

	g_Uart.printf(NPM1300_TEST_BOARD_NAME " nPM1300 test\r\n");

	if (!g_I2c.Init(s_I2cCfg))
	{
		g_Uart.printf("I2C initialization failed\r\n");
		return 1;
	}

#if NPM1300_TEST_BATTERY_MODEL
	if (!g_Pmic.Init(fuelCfg, &g_I2c, &g_Pmic))
#else
	if (!g_Pmic.Init(&g_I2c))
#endif
	{
		g_Uart.printf("nPM1300 initialization failed\r\n");
		return 1;
	}

#if NPM1300_TEST_PROGRAM_CHARGER
	if (!g_Pmic.SetInputCurrentLimit(500) ||
		g_Pmic.SetCharge(PWRMGNT_CHARGE_TYPE_NORMAL, 4200, 675) != 674)
	{
		g_Uart.printf("charger programming failed\r\n");
		return 1;
	}
#endif

#if NPM1300_TEST_PROGRAM_RAILS
	if (g_Pmic.SetVout(THINGY91X_BUCK2_INDEX, 3300, 0) != 3300 ||
		!Thingy91XSensorPower(g_Pmic, true))
	{
		g_Uart.printf("rail programming failed\r\n");
		return 1;
	}
#endif

#if NPM1300_TEST_BATTERY_MODEL
	if (!g_SampleTimer.Init(s_TimerCfg) || !g_SampleTimer.Enable())
	{
		g_Uart.printf("Sample timer initialization failed\r\n");
		return 1;
	}

	fuelStarted = g_Pmic.StartFuelGauge(battery_model, g_SampleTimer.mSecond());
#endif
	PrintStatus();

	while (1)
	{
		msDelay(1000);
#if NPM1300_TEST_BATTERY_MODEL
		if (!fuelStarted)
			fuelStarted = g_Pmic.StartFuelGauge(battery_model, g_SampleTimer.mSecond());
		else
			g_Pmic.UpdateFuelGauge(g_SampleTimer.mSecond());
#endif
		PrintStatus();
	}

	return 0;
}
