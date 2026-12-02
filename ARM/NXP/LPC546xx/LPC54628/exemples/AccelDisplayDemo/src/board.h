// SPDX-License-Identifier: MIT
#ifndef LPC54628_ACCEL_DISPLAY_BOARD_H
#define LPC54628_ACCEL_DISPLAY_BOARD_H

// The accelerometer shares Flexcomm 2 with the on-board touch controller.
#include "../../LcdDemo/src/board.h"
#include "sensors/accel_mma8652fc.h"

#define I2C_DEVNO TOUCH_I2C_DEVNO
#define I2C_PINS TOUCH_I2C_PINS
#define ACCEL_DRIVER AccelMma8652fc
#define ACCEL_ADDR 0x1d

#endif
