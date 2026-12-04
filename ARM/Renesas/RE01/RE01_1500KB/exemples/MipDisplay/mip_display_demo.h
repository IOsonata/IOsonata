// SPDX-License-Identifier: MIT
#ifndef MIP_DISPLAY_DEMO_H
#define MIP_DISPLAY_DEMO_H
#include "display/display_tn0181.h"

bool DemoDisplayInit(LcdTN0181 &Panel);
void DemoDisplayWait(unsigned Milliseconds);
#endif
