// IO bank 0 function and pad selection.
#include "iopinctrl.h"
#include "hardware/regs/io_bank0.h"
#include "coredev/interrupt.h"
#include "hardware/regs/pads_bank0.h"

static uint32_t s_OpenDrain[(NUM_BANK0_GPIOS + 31U) / 32U];
static uint32_t s_OpenDrainOutput[(NUM_BANK0_GPIOS + 31U) / 32U];

void IOPinSetDir(int port, int pin, IOPINDIR dir)
{
	uint32_t mask, state;
	bool drive = dir == IOPINDIR_OUTPUT;

	if (!RpPinValid(port, pin)) return;
	mask = 1UL << pin;
	state = DisableInterrupt();
	s_OpenDrainOutput[port] &= ~mask;
	if (drive && (s_OpenDrain[port] & mask))
	{
		s_OpenDrainOutput[port] |= mask;
		drive = !(RP_REG(SIO_BASE, RpSioOffset(port, SIO_GPIO_OUT_OFFSET)) & mask);
	}
	RP_REG(SIO_BASE, RpSioOffset(port, drive ? SIO_GPIO_OE_SET_OFFSET : SIO_GPIO_OE_CLR_OFFSET)) = mask;
	EnableInterrupt(state);
}

static void RpPinWrite(int port, int pin, unsigned op, unsigned oe)
{
	uint32_t mask, state;

	if (!RpPinValid(port, pin)) return;
	mask = 1UL << pin;
	state = DisableInterrupt();
	RP_REG(SIO_BASE, RpSioOffset(port, op)) = mask;
	if (s_OpenDrainOutput[port] & mask) RP_REG(SIO_BASE, RpSioOffset(port, oe)) = mask;
	EnableInterrupt(state);
}

void IOPinSet(int port, int pin)
{
	RpPinWrite(port, pin, SIO_GPIO_OUT_SET_OFFSET, SIO_GPIO_OE_CLR_OFFSET);
}

void IOPinClear(int port, int pin)
{
	RpPinWrite(port, pin, SIO_GPIO_OUT_CLR_OFFSET, SIO_GPIO_OE_SET_OFFSET);
}

void IOPinToggle(int port, int pin)
{
	RpPinWrite(port, pin, SIO_GPIO_OUT_XOR_OFFSET, SIO_GPIO_OE_XOR_OFFSET);
}

void IOPinWritePort(int port, uint32_t data)
{
	uint32_t state;
	uint32_t mask = RpPortMask(port);

	if (!mask) return;
	state = DisableInterrupt();
#if NUM_BANK0_GPIOS > 32
	if (port == 1)
	{
		// The high register also controls USB and QSPI. Toggle only changed GPIO bits.
		RP_REG(SIO_BASE, SIO_GPIO_HI_OUT_XOR_OFFSET) =
			(RP_REG(SIO_BASE, SIO_GPIO_HI_OUT_OFFSET) ^ data) & mask;
	}
	else
#endif
	{
		RP_REG(SIO_BASE, SIO_GPIO_OUT_OFFSET) = data & mask;
	}
	RP_REG(SIO_BASE, RpSioOffset(port, SIO_GPIO_OE_CLR_OFFSET)) = s_OpenDrainOutput[port] & data;
	RP_REG(SIO_BASE, RpSioOffset(port, SIO_GPIO_OE_SET_OFFSET)) = s_OpenDrainOutput[port] & ~data;
	EnableInterrupt(state);
}

void IOPinConfig(int port, int pin, int op, IOPINDIR dir, IOPINRES res, IOPINTYPE type)
{
	uint32_t pad, offset, ctrl, state, gpio;

	if (!RpPinValid(port, pin) || op < 0 || op > IOPINOP_FUNC31)
	{
		return;
	}
	gpio = RpPinNumber(port, pin);
	offset = PADS_BANK0_GPIO0_OFFSET + 4U * gpio;
	pad = RP_REG(PADS_BANK0_BASE, offset);
	pad &= ~(PADS_BANK0_GPIO0_PUE_BITS | PADS_BANK0_GPIO0_PDE_BITS | PADS_BANK0_GPIO0_OD_BITS);
	pad |= PADS_BANK0_GPIO0_IE_BITS;
	if (res == IOPINRES_PULLUP) pad |= PADS_BANK0_GPIO0_PUE_BITS;
	if (res == IOPINRES_PULLDOWN) pad |= PADS_BANK0_GPIO0_PDE_BITS;
	state = DisableInterrupt();
	IOPinSetDir(port, pin, IOPINDIR_INPUT);
	ctrl = op == IOPINOP_GPIO ? 5U : (uint32_t)op - 1U;
	s_OpenDrain[port] &= ~(1UL << pin);
	if (op == IOPINOP_GPIO && type == IOPINTYPE_OPENDRAIN)
	{
		// SIO OUT stores the logical level. OE alone drives or releases the pad.
		s_OpenDrain[port] |= 1UL << pin;
		ctrl |= IO_BANK0_GPIO0_CTRL_OUTOVER_VALUE_LOW << IO_BANK0_GPIO0_CTRL_OUTOVER_LSB;
	}
	RP_REG(IO_BANK0_BASE, IO_BANK0_GPIO0_CTRL_OFFSET + 8U * gpio) = ctrl;
	IOPinSetDir(port, pin, dir);
#ifdef PADS_BANK0_GPIO0_ISO_BITS
	pad &= ~PADS_BANK0_GPIO0_ISO_BITS;
#endif
	RP_REG(PADS_BANK0_BASE, offset) = pad;
	EnableInterrupt(state);
}

void IOPinDisable(int port, int pin)
{
	unsigned gpio;

	if (RpPinValid(port, pin))
	{
		gpio = RpPinNumber(port, pin);
		IOPinSetDir(port, pin, IOPINDIR_INPUT);
		RP_REG(IO_BANK0_BASE, IO_BANK0_GPIO0_CTRL_OFFSET + 8U * gpio) = 31U;
		RP_REG(PADS_BANK0_BASE, PADS_BANK0_GPIO0_OFFSET + 4U * gpio) = PADS_BANK0_GPIO0_OD_BITS;
	}
}

#include "hardware/regs/intctrl.h"

typedef struct {
	IOPinEvtHandler_t Handler;
	void *Ctx;
	unsigned Pin;
} RpPinIrq_t;

static RpPinIrq_t s_PinIrq[4];

static uint32_t RpEdge(IOPINSENSE sense)
{
	switch (sense)
	{
		case IOPINSENSE_LOW_TRANSITION: return 4U;
		case IOPINSENSE_HIGH_TRANSITION: return 8U;
		case IOPINSENSE_TOGGLE: return 12U;
		default: return 0;
	}
}

bool IOPinEnableInterrupt(int index, int prio, uint32_t port, uint32_t pin, IOPINSENSE sense,
	IOPinEvtHandler_t cb, void *ctx)
{
	unsigned shift, offset;
	uint32_t edge = RpEdge(sense);
	uint32_t state;
	if ((unsigned)index >= 4U || !RpPinValid(port, pin) || !cb || !edge) return false;
	pin = RpPinNumber(port, pin);
	shift = (pin % 8U) * 4U;
	offset = (pin / 8U) * 4U;
	state = DisableInterrupt();
	for (unsigned i = 0; i < 4; i++)
	{
		if (s_PinIrq[i].Handler && (i == (unsigned)index || s_PinIrq[i].Pin == pin))
		{
			EnableInterrupt(state);
			return false;
		}
	}
	s_PinIrq[index] = (RpPinIrq_t){cb, ctx, pin};
	RP_REG(IO_BANK0_BASE, IO_BANK0_INTR0_OFFSET + offset) = edge << shift;
	RP_SET(IO_BANK0_BASE, IO_BANK0_PROC0_INTE0_OFFSET + offset) = edge << shift;
	RpEnableIrq(IO_IRQ_BANK0, prio);
	EnableInterrupt(state);
	return true;
}
int IOPinAllocateInterrupt(int prio, int port, int pin, IOPINSENSE sense, IOPinEvtHandler_t cb, void *ctx)
{
	for (int i = 0; i < 4; i++)
	{
		if (IOPinEnableInterrupt(i, prio, port, pin, sense, cb, ctx)) return i;
	}
	return -1;
}
void IOPinDisableInterrupt(int index)
{
	uint32_t state = DisableInterrupt();
	if ((unsigned)index < 4 && s_PinIrq[index].Handler)
	{
		unsigned pin = s_PinIrq[index].Pin;
		RP_CLR(IO_BANK0_BASE, IO_BANK0_PROC0_INTE0_OFFSET + 4U * (pin / 8)) = 15U << (4U * (pin % 8));
		s_PinIrq[index].Handler = NULL;
	}
	EnableInterrupt(state);
}
void RpPinIrq(void)
{
	for (int i = 0; i < 4; i++)
	{
		unsigned pin = s_PinIrq[i].Pin;
		unsigned offset = 4U * (pin / 8U);
		uint32_t mask = (12U << (4U * (pin % 8U))) & RP_REG(IO_BANK0_BASE, IO_BANK0_PROC0_INTS0_OFFSET + offset);
		if (s_PinIrq[i].Handler && mask)
		{
			RP_REG(IO_BANK0_BASE, IO_BANK0_INTR0_OFFSET + offset) = mask;
			s_PinIrq[i].Handler(i, s_PinIrq[i].Ctx);
		}
	}
}
