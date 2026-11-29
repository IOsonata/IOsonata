// Pico and Pico 2 expose GPIO 0..29 on SIO bank 0.
#ifndef RP2_IOPINCTRL_H
#define RP2_IOPINCTRL_H
#include "rp2.h"
#include "hardware/regs/sio.h"
#include "coredev/iopincfg.h"

static inline bool RpPinValid(int port, int pin) { return port == 0 && (unsigned)pin < 30U; }
#ifdef __cplusplus
extern "C" {
#endif
void IOPinSetDir(int port, int pin, IOPINDIR dir);
void IOPinSet(int port, int pin);
void IOPinClear(int port, int pin);
void IOPinToggle(int port, int pin);
void IOPinWritePort(int port, uint32_t data);
#ifdef __cplusplus
}
#endif
static inline int IOPinRead(int port, int pin)
{
	return RpPinValid(port, pin) && (RP_REG(SIO_BASE, SIO_GPIO_IN_OFFSET) & (1UL << pin));
}
static inline uint32_t IOPinReadPort(int port)
{
	return port == 0 ? RP_REG(SIO_BASE, SIO_GPIO_IN_OFFSET) : 0U;
}
#endif
