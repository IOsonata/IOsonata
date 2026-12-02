/**-------------------------------------------------------------------------
@file	scm.h

@brief	Clock manager calls used by the CubeWBA radio platform.

@license

MIT License

Copyright (c) 2026, I-SYST inc., all rights reserved

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is furnished
to do so, subject to the following conditions:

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
#ifndef IOSONATA_WBA_SCM_H
#define IOSONATA_WBA_SCM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Values used by the CubeWBA radio clock callbacks.
enum {
	SCM_RADIO_NOT_ACTIVE = 0,
	SCM_RADIO_ACTIVE = 1,
};

enum {
	HSE_16MHZ = 1,
	HSE_32MHZ = 2,
};

#define SCM_USER_LL_HW_RCO_CLBR		2U

void SCM_HSE_WaitUntilReady(void);
void scm_notifyradiostate(uint32_t State);
void scm_setsystemclock(uint32_t User, uint32_t Clock);

#ifdef __cplusplus
}
#endif

#endif
