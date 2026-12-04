// SPDX-License-Identifier: MIT
#ifndef DEMO_SDRAM_DISPLAY_H
#define DEMO_SDRAM_DISPLAY_H

#include <stddef.h>
#include "display/display.h"

bool DemoSdramDisplayInit(Display &Panel, void **ppPool = nullptr, size_t PoolSize = 0);

#endif
