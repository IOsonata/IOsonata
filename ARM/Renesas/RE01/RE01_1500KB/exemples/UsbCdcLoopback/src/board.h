// SPDX-License-Identifier: MIT
// EK-RE01 1500KB native device connector USB_2. D+ and D- are dedicated.
#ifndef USB_CDC_LOOPBACK_BOARD_H
#define USB_CDC_LOOPBACK_BOARD_H

#include "coredev/interrupt.h"

#define MCUOSC {{OSC_TYPE_XTAL, 32000000, 0, 0}, {OSC_TYPE_RC, 32768, 0, 0}, true, 0, 48000000}
#define USB_PINS {{2, 4, IOPINOP_FUNC18, IOPINDIR_INPUT, IOPINRES_NONE, IOPINTYPE_NORMAL}}
#define USB_SELF_POWERED true
#define USB_REMOTE_WAKEUP false
#define USB_INT_PRIO IRQ_PRIO_NORMAL
#endif
