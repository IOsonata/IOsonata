// Copyright (c) 2026, I-SYST inc.
// SPDX-License-Identifier: MIT
#pragma once

#include <stdio.h>
#include "board.h"
#include "coredev/i2c.h"
#include "display/touch_ft5406.h"
#include "display/touch_gt911.h"

#ifndef TOUCH_I2C_DEVNO
#define TOUCH_I2C_DEVNO		0
#endif
#ifndef TOUCH_I2C_RATE
#define TOUCH_I2C_RATE		100000
#endif
#ifndef TOUCH_RST_PIN
#define TOUCH_RST_PIN		{-1, -1, IOPINOP_GPIO, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}
#endif
#ifndef TOUCH_INT_PIN
#define TOUCH_INT_PIN		{-1, -1, IOPINOP_GPIO, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}
#endif
#ifndef TOUCH_GT911_FLAGS
#define TOUCH_GT911_FLAGS	0
#endif
#ifndef TOUCH_FT5406_FLAGS
#define TOUCH_FT5406_FLAGS	0
#endif

static const IOPinCfg_t s_TouchI2cPins[] = TOUCH_I2C_PINS;

static const I2CCfg_t s_TouchI2cCfg = {
	.DevNo = TOUCH_I2C_DEVNO,
	.Type = I2CTYPE_STANDARD,
	.Mode = I2CMODE_MASTER,
	.pIOPinMap = s_TouchI2cPins,
	.NbIOPins = sizeof(s_TouchI2cPins) / sizeof(IOPinCfg_t),
	.Rate = TOUCH_I2C_RATE,
	.MaxRetry = 0,
	.AddrType = I2CADDR_TYPE_NORMAL,
	.NbSlaveAddr = 0,
	.SlaveAddr = { 0 },
	.bDmaEn = false,
	.bIntEn = false,
	.IntPrio = 6,
	.EvtCB = NULL,
};

static const TouchCfg_t s_Gt911Cfg = {
	.DevAddr = 0,
	.Width = DISPLAY_WIDTH,
	.Height = DISPLAY_HEIGHT,
	.Flags = TOUCH_GT911_FLAGS,
	.RstPin = TOUCH_RST_PIN,
	.IntPin = TOUCH_INT_PIN,
};

static const TouchCfg_t s_Ft5406Cfg = {
	.DevAddr = 0,
	.Width = DISPLAY_WIDTH,
	.Height = DISPLAY_HEIGHT,
	.Flags = TOUCH_FT5406_FLAGS,
	.RstPin = TOUCH_RST_PIN,
	.IntPin = TOUCH_INT_PIN,
};

static I2C s_TouchI2c;
static TouchGt911 s_Gt911;
static TouchFt5406 s_Ft5406;

// The controller of the panel: a GT911, else an FT5406
static Touch *TouchInit(bool PrintStatus)
{
	if (s_TouchI2c.Init(s_TouchI2cCfg) == false)
	{
		if (PrintStatus)
		{
			printf("Touch I2C init failed\r\n");
		}

		return NULL;
	}
	if (s_Gt911.Init(s_Gt911Cfg, &s_TouchI2c))
	{
		if (PrintStatus)
		{
			printf("Touch: GT911\r\n");
		}

		return &s_Gt911;
	}
	if (s_Ft5406.Init(s_Ft5406Cfg, &s_TouchI2c))
	{
		if (PrintStatus)
		{
			printf("Touch: FT5406, chip id 0x%02X\r\n", (unsigned)s_Ft5406.DeviceID());
		}

		return &s_Ft5406;
	}
	if (PrintStatus)
	{
		printf("Touch: no GT911, no FT5406\r\n");
	}

	return NULL;
}
