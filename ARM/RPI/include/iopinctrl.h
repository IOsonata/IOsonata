// IO bank 0 uses a second 32-bit SIO register for GP32..47 on RP235xB.
#ifndef RP2_IOPINCTRL_H
#define RP2_IOPINCTRL_H
#include "rp2.h"
#include "hardware/regs/sio.h"
#include "coredev/iopincfg.h"

static inline uint32_t RpPortMask(int port)
{
#if NUM_BANK0_GPIOS > 32
	if (port == 1) return SIO_GPIO_HI_IN_GPIO_BITS;
	return port == 0 ? UINT32_MAX : 0U;
#else
	return port == 0 ? (1UL << NUM_BANK0_GPIOS) - 1U : 0U;
#endif
}

static inline bool RpPinValid(int port, int pin)
{
	return (unsigned)pin < 32U && (RpPortMask(port) & (1UL << pin));
}

static inline unsigned RpPinNumber(int port, int pin)
{
	return 32U * port + pin;
}

// The RP2350 low and high SIO registers are interleaved.
static inline unsigned RpSioOffset(int port, unsigned offset)
{
#if NUM_BANK0_GPIOS > 32
	return offset + port * (SIO_GPIO_HI_OUT_OFFSET - SIO_GPIO_OUT_OFFSET);
#else
	(void)port;
	return offset;
#endif
}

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
	return RpPinValid(port, pin) && (RP_REG(SIO_BASE, RpSioOffset(port, SIO_GPIO_IN_OFFSET)) & (1UL << pin));
}
static inline uint32_t IOPinReadPort(int port)
{
	uint32_t mask = RpPortMask(port);

	return mask ? RP_REG(SIO_BASE, RpSioOffset(port, SIO_GPIO_IN_OFFSET)) & mask : 0U;
}
#endif
