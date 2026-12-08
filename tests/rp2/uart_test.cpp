// Host regression for the RP2 UART and its shared timer compares.
#include <cassert>
#include <cstdint>
#include <map>
#include "hardware/regs/addressmap.h"
#include "hardware/regs/resets.h"
#include "hardware/regs/timer.h"
#include "hardware/regs/uart.h"
#include "coredev/uart.h"

struct Register {
	uintptr_t Base;
	unsigned Offset;
	unsigned Alias;
	operator uint32_t() const;
	void operator=(uint32_t value) const;
};

static std::map<uintptr_t, uint32_t> s_Reg;
static unsigned s_Irq;
static unsigned s_FlagReads;
static unsigned s_CompareDelay;
static unsigned s_Empty[2];
static unsigned s_Ready[2];
static unsigned s_Triggers;
static int s_LfUsers;
static int s_HfUsers;

#define IOSONATA_RP2_H
#define RP_REG(base, off) (Register{base, off, 0})
#define RP_SET(base, off) (Register{base, off, REG_ALIAS_SET_BITS})
#define RP_CLR(base, off) (Register{base, off, REG_ALIAS_CLR_BITS})
static unsigned RpCurrentIrq() { return s_Irq; }
static void RpEnableIrq(unsigned, unsigned) {}
static void RpReleaseReset(uint32_t) {}

#ifdef RP2350
// Select the Hazard3 timer layout, four 1 MHz and four 4 MHz alarms.
#define __riscv 1
#endif
#include "../../ARM/RPI/src/timer_rp2.cpp"
#include "../../ARM/RPI/src/uart_rp2.cpp"

struct Route {
	int Pin;
	unsigned Dev;
	IOPINDIR Dir;
	int Op;
};
static const Route s_Routes[] = {
#include "routes.inc"
};

Register::operator uint32_t() const
{
	if ((Base == UART0_BASE || Base == UART1_BASE) && Offset == UART_UARTFR_OFFSET)
	{
		++s_FlagReads;
		assert(s_FlagReads < 100);
	}
	if (Base == RpTimerBase(0) && Offset == TIMER_INTS_OFFSET)
	{
		return (s_Reg[Base + TIMER_INTR_OFFSET] & s_Reg[Base + TIMER_INTE_OFFSET]) |
			s_Reg[Base + TIMER_INTF_OFFSET];
	}
	return s_Reg[Base + Offset];
}

void Register::operator=(uint32_t value) const
{
	uint32_t &reg = s_Reg[Base + Offset];

	if (Alias == REG_ALIAS_SET_BITS)
	{
		reg |= value;
	}
	else if (Alias == REG_ALIAS_CLR_BITS || (Base == RpTimerBase(0) && Offset == TIMER_INTR_OFFSET))
	{
		reg &= ~value;
	}
	else
	{
		reg = value;
		if (Base == RpTimerBase(0) && Offset == TIMER_ALARM2_OFFSET)
		{
			s_Reg[Base + TIMER_TIMERAWL_OFFSET] += s_CompareDelay;
			s_CompareDelay = 0;
		}
	}
}

bool SystemLowFreqClockEnable()
{
	++s_LfUsers;
	return true;
}
void SystemLowFreqClockDisable() { --s_LfUsers; }
bool SystemHighFreqClockEnable()
{
	++s_HfUsers;
	return true;
}
void SystemHighFreqClockDisable() { --s_HfUsers; }
uint32_t SystemPeriphClockGet(int) { return 48000000; }
void IOPinConfig(int, int, int, IOPINDIR, IOPINRES, IOPINTYPE) {}
void IOPinDisable(int, int) {}
#ifndef __riscv
bool SysTickTimerInit(TimerDev_t *, const TimerCfg_t *) { return false; }
bool SysTickTimerEnabled() { return false; }
bool SysTickTimerResume(TimerDev_t *) { return false; }
bool SysTickTimerPowerOff(TimerDev_t *) { return false; }
#endif

static int UartEvent(DevIntrf_t *i, DEVINTRF_EVT evt, uint8_t *, int)
{
	unsigned dev = Port(i) - s_Port;

	if (evt == DEVINTRF_EVT_TX_FIFO_EMPTY)
	{
		assert(!(s_Reg[s_Port[dev].Base + UART_UARTFR_OFFSET] & UART_UARTFR_BUSY_BITS));
		++s_Empty[dev];
	}
	if (evt == DEVINTRF_EVT_TX_READY)
	{
		++s_Ready[dev];
	}
	return 0;
}

static void TimerEvent(TimerDev_t *, int, void *)
{
	++s_Triggers;
}

static void CompleteDma(unsigned dev)
{
	s_Reg[s_Port[dev].Base + UART_UARTFR_OFFSET] = UART_UARTFR_BUSY_BITS;
	s_Reg[DMA_BASE + (dev ? DMA_INTS1_OFFSET : DMA_INTS0_OFFSET)] = 1U << (2 * dev);
	s_Irq = DMA_IRQ_0 + dev;
	s_FlagReads = 0;
	RpUartDmaIrq();
	assert(s_FlagReads == 1);
}

static void FireCompare(unsigned dev, uint32_t now)
{
	uintptr_t base = RpTimerBase(dev);

	assert(s_Reg[base + TIMER_ALARM0_OFFSET + 4 * dev] == now);
	assert(s_Reg[base + TIMER_INTE_OFFSET] & (1U << dev));
	s_Reg[base + TIMER_TIMERAWL_OFFSET] = now;
	s_Reg[base + TIMER_INTR_OFFSET] |= 1U << dev;
	s_Irq = dev;
	RpTimerIrq();
}

static void CheckCompletion()
{
	UARTDev_t uart[2] = {};
	UARTCfg_t cfg = {};
	IOPinCfg_t pins[2][2] = {};
	TimerDev_t timers[RP_TIMER_COUNT] = {};
	TimerCfg_t tc = {};
	uintptr_t base = RpTimerBase(0);
	uint32_t start = UINT32_MAX - 5;
	uint8_t byte = 0xa5;

	for (int dev = 0; dev < RP_TIMER_COUNT; ++dev)
	{
		tc.DevNo = dev;
		assert(TimerInit(&timers[dev], &tc));
	}
	s_Reg[base + TIMER_TIMERAWL_OFFSET] = start;
	assert(RpTrigger(&timers[2], 0, 15000, TIMER_TRIG_TYPE_CONTINUOUS, TimerEvent, nullptr) == 15000);
	cfg.NbIOPins = 2;
	cfg.Rate = 1000000;
	cfg.DataBits = 8;
	cfg.StopBits = 1;
	cfg.bDMAMode = true;
	cfg.bIntMode = true;
	cfg.EvtCB = UartEvent;
	for (unsigned dev = 0; dev < 2; ++dev)
	{
		pins[dev][0].PinOp = IOPINOP_FUNC11;
		pins[dev][0].PinDir = IOPINDIR_OUTPUT;
		pins[dev][0].PinNo = 4 * dev + 2;
		pins[dev][1].PinOp = IOPINOP_FUNC11;
		pins[dev][1].PinDir = IOPINDIR_INPUT;
		pins[dev][1].PinNo = 4 * dev + 3;
		cfg.DevNo = dev;
		cfg.pIOPinMap = pins[dev];
#ifdef RP2040
		assert(!UARTInit(&uart[dev], &cfg));
		pins[dev][0].PinNo -= 2;
		pins[dev][1].PinNo -= 2;
		pins[dev][0].PinOp = IOPINOP_FUNC2;
		pins[dev][1].PinOp = IOPINOP_FUNC2;
#endif
		assert(UARTInit(&uart[dev], &cfg));
		assert(Tx(&uart[dev].DevIntrf, &byte, 1) == 1);
		CompleteDma(dev);
		assert(s_Ready[dev] == 1 && s_Empty[dev] == 0);
	}
	FireCompare(2, start + 10);
	FireCompare(3, start + 10);
	assert(!s_Empty[0] && !s_Empty[1] && !s_Triggers);
	FireCompare(2, start + 15);
	assert(s_Triggers == 1 && !s_Empty[0]);
	s_Reg[UART0_BASE + UART_UARTFR_OFFSET] = 0;
	FireCompare(2, start + 20);
	assert(s_Empty[0] == 1 && !s_Empty[1]);
	// A new DMA burst supersedes UART1's old idle check.
	assert(Tx(&uart[1].DevIntrf, &byte, 1) == 1);
	FireCompare(3, start + 20);
	assert(!s_Empty[1]);
	CompleteDma(1);
	s_Reg[UART1_BASE + UART_UARTFR_OFFSET] = 0;
	FireCompare(3, start + 30);
	FireCompare(2, start + 30);
	assert(s_Empty[0] == 1 && s_Empty[1] == 1 && s_Triggers == 2);
	// Force a short UART compare to expire as it is programmed. Its INTF
	// must not deliver the application's periodic callback early.
	assert(Tx(&uart[0].DevIntrf, &byte, 1) == 1);
	s_CompareDelay = 10;
	CompleteDma(0);
	assert(s_Reg[base + TIMER_INTF_OFFSET] & (1U << 2));
	s_Irq = 2;
	RpTimerIrq();
	assert(s_Triggers == 2 && s_Empty[0] == 1);
	// Disable and replace the application trigger while the UART is busy.
	timers[2].Disable(&timers[2]);
	assert(RpTrigger(&timers[2], 0, 10000, TIMER_TRIG_TYPE_SINGLE, TimerEvent, nullptr) == 10000);
	assert(timers[2].Enable(&timers[2]));
	s_Reg[UART0_BASE + UART_UARTFR_OFFSET] = 0;
	FireCompare(2, start + 50);
	assert(s_Triggers == 3 && s_Empty[0] == 2);
	// A disabled timer with a forced single shot is used by the KVB IRQ probe.
	timers[2].Disable(&timers[2]);
	assert(RpTrigger(&timers[2], 0, 10000, TIMER_TRIG_TYPE_SINGLE, TimerEvent, nullptr) == 10000);
	s_Reg[base + TIMER_INTF_OFFSET] |= 1U << 2;
	assert(Tx(&uart[0].DevIntrf, &byte, 1) == 1);
	CompleteDma(0);
	s_Irq = 2;
	RpTimerIrq();
	assert(s_Triggers == 4 && s_Empty[0] == 2);
	assert(timers[2].PowerOff(&timers[2]));
	tc.DevNo = 2;
	assert(TimerInit(&timers[2], &tc));
	// PowerOff drains the UART and delivers the last event. The old compare
	// must not notify again after the port is released.
	s_Reg[UART0_BASE + UART_UARTFR_OFFSET] = 0;
	uart[0].DevIntrf.PowerOff(&uart[0].DevIntrf);
	assert(s_Empty[0] == 3);
	assert(!(s_Reg[base + TIMER_INTE_OFFSET] & (1U << 2)));
	s_Irq = 2;
	RpTimerIrq();
	assert(s_Empty[0] == 3 && s_Triggers == 4);
	// A 1 ms application interrupt falls inside one 9600-baud 8-N-1 frame.
	assert(SetRate(&uart[1].DevIntrf, 9600) == 9600);
	assert(RpTrigger(&timers[3], 0, 1000000, TIMER_TRIG_TYPE_CONTINUOUS, TimerEvent, nullptr) == 1000000);
	assert(Tx(&uart[1].DevIntrf, &byte, 1) == 1);
	CompleteDma(1);
	FireCompare(3, start + 1050);
	assert(s_Triggers == 5 && s_Empty[1] == 1);
	s_Reg[UART1_BASE + UART_UARTFR_OFFSET] = 0;
	FireCompare(3, start + 1092);
	assert(s_Triggers == 5 && s_Empty[1] == 2);
	uart[1].DevIntrf.PowerOff(&uart[1].DevIntrf);
	for (auto &timer : timers)
	{
		assert(timer.PowerOff(&timer));
	}
	assert(s_LfUsers == 0 && s_HfUsers == 0);
}

static void CheckRoutes()
{
	IOPinCfg_t pins[2] = {};
	bool valid;

	for (const Route &tx : s_Routes)
	{
		for (const Route &rx : s_Routes)
		{
			pins[0] = {0, tx.Pin, tx.Op, tx.Dir};
			pins[1] = {0, rx.Pin, rx.Op, rx.Dir};
			valid = tx.Dev == rx.Dev && tx.Dir != rx.Dir;
			assert(ValidUartPins(pins, tx.Dev) == valid);
			if (valid)
			{
				pins[0].PinOp = tx.Op == IOPINOP_FUNC2 ? IOPINOP_FUNC11 : IOPINOP_FUNC2;
				assert(!ValidUartPins(pins, tx.Dev));
				pins[0].PinOp = tx.Op;
				pins[0].PortNo = 1;
				assert(!ValidUartPins(pins, tx.Dev));
			}
		}
	}
}

int main()
{
	CheckRoutes();
	CheckCompletion();
}
