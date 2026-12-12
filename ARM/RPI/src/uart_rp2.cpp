// RP2 PL011 UART. Polling, interrupt and DMA transfers, core 0.
#include "rp2.h"
#include "hardware/regs/intctrl.h"
#include "hardware/regs/dma.h"
#include "hardware/regs/dreq.h"
#include "hardware/regs/uart.h"
#include "coredev/interrupt.h"
#include "coredev/uart.h"
#include "coredev/system_core_clock.h"
#include "iopinctrl.h"

struct RpUart {
	uintptr_t Base;
	UARTDev_t *Owner;
	const IOPinCfg_t *Pins;
	uint32_t RequestedRate;
	bool Enabled;
	int TxInFlight;
	bool TxPending;
	alignas(4) uint8_t Rx[CFIFO_MEMSIZE(32)];
	alignas(4) uint8_t Tx[CFIFO_MEMSIZE(32)];
};
static RpUart s_Port[2] = {{UART0_BASE}, {UART1_BASE}};

static RpUart *Port(DevIntrf_t *i) { return (RpUart *)i->pDevData; }
static bool Owns(DevIntrf_t *i)
{
	RpUart *p = Port(i);
	return p && p->Owner && &p->Owner->DevIntrf == i;
}
static void *Handle(DevIntrf_t *i) { return Owns(i) ? Port(i)->Owner : nullptr; }
static bool Start(DevIntrf_t *i, uint32_t) { return Owns(i) && i->EnCnt > 0; }
static void Stop(DevIntrf_t *) {}
static uint32_t Rate(DevIntrf_t *i) { return Owns(i) ? Port(i)->Owner->Rate : 0U; }

// UART0 owns DMA channels 0/1 (TX/RX), UART1 owns 2/3.
static uintptr_t Channel(unsigned ch)
{
	return DMA_BASE + ch * DMA_CH1_READ_ADDR_OFFSET;
}

static void Transfer(unsigned ch, uintptr_t src, uintptr_t dst, unsigned count,
                     unsigned request, uint32_t flags)
{
	uintptr_t base = Channel(ch);

	RP_REG(base, DMA_CH0_READ_ADDR_OFFSET) = src;
	RP_REG(base, DMA_CH0_WRITE_ADDR_OFFSET) = dst;
	RP_REG(base, DMA_CH0_TRANS_COUNT_OFFSET) = count;
	__atomic_thread_fence(__ATOMIC_RELEASE);
	RP_REG(base, DMA_CH0_CTRL_TRIG_OFFSET) = DMA_CH0_CTRL_TRIG_EN_BITS | flags |
		(ch << DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB) | (request << DMA_CH0_CTRL_TRIG_TREQ_SEL_LSB);
}

static void WaitTransfer(unsigned ch)
{
	while (RP_REG(Channel(ch), DMA_CH0_CTRL_TRIG_OFFSET) & DMA_CH0_CTRL_TRIG_BUSY_BITS) {}
	__atomic_thread_fence(__ATOMIC_ACQUIRE);
}

static void StartDmaTx(RpUart *p)
{
	unsigned dev = p - s_Port;
	int n = CFifoUsed(p->Owner->hTxFifo);
	uint8_t *src;

	if (p->TxInFlight || !n) return;
	src = CFifoPeekMultiple(p->Owner->hTxFifo, &n);
	p->TxInFlight = n;
	Transfer(2 * dev, (uintptr_t)src, p->Base + UART_UARTDR_OFFSET, n,
	         dev ? DREQ_UART1_TX : DREQ_UART0_TX, DMA_CH0_CTRL_TRIG_INCR_READ_BITS);
}

static void FinishDmaTx(RpUart *p)
{
	unsigned ch = 2 * (p - s_Port);

	// The channel completion IRQ or DrainTx has already observed completion.
	__atomic_thread_fence(__ATOMIC_ACQUIRE);
	RP_REG(DMA_BASE, DMA_INTR_OFFSET) = 1U << ch;
	CFifoRelease(p->Owner->hTxFifo, p->TxInFlight);
	p->TxInFlight = 0;
}

static void CheckTxEmpty(void *ctx)
{
	RpUart *p = (RpUart *)ctx;
	uint32_t state = DisableInterrupt();
	UARTDev_t *u = p->Owner;
	unsigned dev = p - s_Port;
	uint32_t us;
	bool notify = false;

	if (u && p->TxPending && !CFifoUsed(u->hTxFifo))
	{
		if (RP_REG(p->Base, UART_UARTFR_OFFSET) & UART_UARTFR_BUSY_BITS)
		{
			us = (10000000U + u->Rate - 1U) / u->Rate;
			RpAlarmAfterUs(dev, u->DevIntrf.IntPrio, us, CheckTxEmpty, p);
			EnableInterrupt(state);
			return;
		}
		p->TxPending = false;
		notify = true;
	}
	RpAlarmCancel(dev);
	EnableInterrupt(state);
	if (notify && u->DevIntrf.EvtCB)
	{
		u->DevIntrf.EvtCB(&u->DevIntrf, DEVINTRF_EVT_TX_FIFO_EMPTY, nullptr, 0);
	}
}

extern "C" void RpUartDmaIrq(void)
{
	unsigned dev = RpCurrentIrq() - DMA_IRQ_0;
	RpUart *p = &s_Port[dev];
	uint32_t status = RP_REG(DMA_BASE, dev ? DMA_INTS1_OFFSET : DMA_INTS0_OFFSET);

	if (!(status & (1U << (2 * dev))) || !p->TxInFlight) return;
	FinishDmaTx(p);
	StartDmaTx(p);
	if (p->Owner->DevIntrf.EvtCB)
		p->Owner->DevIntrf.EvtCB(&p->Owner->DevIntrf, DEVINTRF_EVT_TX_READY, nullptr,
		                         CFifoAvail(p->Owner->hTxFifo));
	CheckTxEmpty(p);
}

static void TxFill(RpUart *p);

static void DrainTx(RpUart *p)
{
	uint32_t state;

	while (CFifoUsed(p->Owner->hTxFifo))
	{
		state = DisableInterrupt();
		if (p->Owner->DevIntrf.bDma)
		{
			StartDmaTx(p);
			if (p->TxInFlight && !(RP_REG(Channel(2 * (p - s_Port)), DMA_CH0_CTRL_TRIG_OFFSET)
			                       & DMA_CH0_CTRL_TRIG_BUSY_BITS))
				FinishDmaTx(p);
		}
		else TxFill(p);
		EnableInterrupt(state);
	}
	while (RP_REG(p->Base, UART_UARTFR_OFFSET) & UART_UARTFR_BUSY_BITS) {}
	CheckTxEmpty(p);
}

static uint32_t SetRate(DevIntrf_t *i, uint32_t rate)
{
	RpUart *p = Port(i);
	uint32_t clk = SystemPeriphClockGet(0);
	uint64_t div;
	uint32_t control;
	if (!Owns(i) || !rate || !clk) return Rate(i);
	div = (4ULL * clk + rate / 2U) / rate;
	if (div < 64U) div = 64U;
	if (div > 0x3fffffU) div = 0x3fffffU;
	DrainTx(p);
	control = RP_REG(p->Base, UART_UARTCR_OFFSET);
	RP_REG(p->Base, UART_UARTCR_OFFSET) = 0;
	RP_REG(p->Base, UART_UARTIBRD_OFFSET) = div >> 6;
	RP_REG(p->Base, UART_UARTFBRD_OFFSET) = div & 63U;
	// The LCR write latches both divisors.
	RP_REG(p->Base, UART_UARTLCR_H_OFFSET) = RP_REG(p->Base, UART_UARTLCR_H_OFFSET);
	RP_REG(p->Base, UART_UARTCR_OFFSET) = control;
	p->RequestedRate = rate;
	p->Owner->Rate = (4ULL * clk + div / 2U) / div;
	return p->Owner->Rate;
}

static void TxFill(RpUart *p)
{
	int byte;
	while (!(RP_REG(p->Base, UART_UARTFR_OFFSET) & UART_UARTFR_TXFF_BITS))
	{
		byte = CFifoGetByte(p->Owner->hTxFifo);
		if (byte < 0) break;
		RP_REG(p->Base, UART_UARTDR_OFFSET) = byte;
	}
}

static int Tx(DevIntrf_t *i, const uint8_t *buf, int len)
{
	RpUart *p = Port(i);
	uint32_t state;
	int n = 0;
	int room;

	if (!buf || len <= 0 || !p->Enabled) return 0;
	if (!i->bIntEn && i->bDma)
	{
		uint32_t flags = RP_REG(p->Base, UART_UARTFR_OFFSET);
		unsigned dev = p - s_Port;

		if (flags & UART_UARTFR_TXFF_BITS) return 0;
		n = flags & UART_UARTFR_TXFE_BITS ? 32 : 1;
		if (n > len) n = len;
		Transfer(2 * dev, (uintptr_t)buf, p->Base + UART_UARTDR_OFFSET, n,
		         dev ? DREQ_UART1_TX : DREQ_UART0_TX,
		         DMA_CH0_CTRL_TRIG_INCR_READ_BITS | DMA_CH0_CTRL_TRIG_IRQ_QUIET_BITS);
		WaitTransfer(2 * dev);
		return n;
	}
	if (!i->bIntEn)
	{
		while (n < len && !(RP_REG(p->Base, UART_UARTFR_OFFSET) & UART_UARTFR_TXFF_BITS))
			RP_REG(p->Base, UART_UARTDR_OFFSET) = buf[n++];
		return n;
	}
	state = DisableInterrupt();
	// DMA reads directly from the FIFO. Never overwrite an accepted byte.
	room = CFifoAvail(p->Owner->hTxFifo);
	if (len > room) len = room;
	while (n < len && CFifoPutByte(p->Owner->hTxFifo, buf[n])) n++;
	if (n && i->EvtCB) p->TxPending = true;
	if (i->bDma) StartDmaTx(p);
	else TxFill(p);
	if (!i->bDma && n) RP_SET(p->Base, UART_UARTIMSC_OFFSET) = UART_UARTIMSC_TXIM_BITS;
	EnableInterrupt(state);
	if (!i->bDma && p->TxPending) CheckTxEmpty(p);
	return n;
}

// Transfer bytes already present. RX timeout also delivers a short final burst.
static int ReadDma(RpUart *p, uint8_t *dst, int len, bool halfFull)
{
	unsigned ch = 2 * (p - s_Port) + 1;
	uint32_t flags = RP_REG(p->Base, UART_UARTFR_OFFSET);
	int n = 1;

	if (flags & UART_UARTFR_RXFE_BITS) return 0;
	if (flags & UART_UARTFR_RXFF_BITS) n = 32;
	else if (halfFull) n = 16;
	if (n > len) n = len;
	Transfer(ch, p->Base + UART_UARTDR_OFFSET, (uintptr_t)dst, n,
	         DMA_CH0_CTRL_TRIG_TREQ_SEL_VALUE_PERMANENT,
	         DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS | DMA_CH0_CTRL_TRIG_IRQ_QUIET_BITS);
	WaitTransfer(ch);
	return n;
}

static int Rx(DevIntrf_t *i, uint8_t *buf, int len)
{
	RpUart *p = Port(i);
	int byte, n = 0;

	if (!buf || len <= 0 || !p->Enabled) return 0;
	if (i->bDma && !i->bIntEn) return ReadDma(p, buf, len, false);
	while (n < len)
	{
		if (i->bIntEn)
		{
			byte = CFifoGetByte(p->Owner->hRxFifo);
			if (byte < 0) break;
		}
		else
		{
			if (RP_REG(p->Base, UART_UARTFR_OFFSET) & UART_UARTFR_RXFE_BITS) break;
			byte = RP_REG(p->Base, UART_UARTDR_OFFSET);
		}
		buf[n++] = (uint8_t)byte;
	}
	return n;
}

extern "C" void RpUartIrq(void)
{
	RpUart *p = &s_Port[RpCurrentIrq() - UART0_IRQ];
	UARTDev_t *u = p->Owner;
	uint32_t mis = RP_REG(p->Base, UART_UARTMIS_OFFSET);
	int n = 0;
	if (!u) return;
	RP_REG(p->Base, UART_UARTICR_OFFSET) = mis;
	if (u->DevIntrf.bDma)
	{
		bool halfFull = (mis & UART_UARTMIS_RXMIS_BITS) != 0;
		uint8_t discard;
		int count;
		uint8_t *dst;

		while (!(RP_REG(p->Base, UART_UARTFR_OFFSET) & UART_UARTFR_RXFE_BITS))
		{
			count = CFifoAvail(u->hRxFifo);
			if (count > 32) count = 32;
			// Nonblocking RX keeps the newest byte when the FIFO fills.
			if (!count && !CFifoIsBlocking(u->hRxFifo)) count = 1;
			dst = count ? CFifoResvMultiple(u->hRxFifo, &count) : nullptr;
			if (dst)
			{
				count = ReadDma(p, dst, count, halfFull);
				CFifoPutMultiple(u->hRxFifo, &count);
				n += count;
			}
			else
			{
				ReadDma(p, &discard, 1, false);
				u->RxDropCnt++;
			}
			halfFull = false;
		}
	}
	else
	{
		while (!(RP_REG(p->Base, UART_UARTFR_OFFSET) & UART_UARTFR_RXFE_BITS))
		{
			uint32_t data = RP_REG(p->Base, UART_UARTDR_OFFSET);
			if (!CFifoPutByte(u->hRxFifo, (uint8_t)data)) u->RxDropCnt++;
			else n++;
		}
	}
	if (n && u->DevIntrf.EvtCB)
		u->DevIntrf.EvtCB(&u->DevIntrf, DEVINTRF_EVT_RX_DATA, nullptr, n);
	if (mis & UART_UARTMIS_TXMIS_BITS)
	{
		TxFill(p);
		if (!CFifoUsed(u->hTxFifo))
		{
			RP_CLR(p->Base, UART_UARTIMSC_OFFSET) = UART_UARTIMSC_TXIM_BITS;
			if (u->DevIntrf.EvtCB)
				u->DevIntrf.EvtCB(&u->DevIntrf, DEVINTRF_EVT_TX_READY, nullptr, CFifoAvail(u->hTxFifo));
			CheckTxEmpty(p);
		}
	}
}

static void Enable(DevIntrf_t *i)
{
	RpUart *p = Port(i);
	if (!Owns(i) || p->Enabled || !SystemHighFreqClockEnable())
	{
		return;
	}
	if (i->bIntEn && !RpAlarmClockEnable())
	{
		SystemHighFreqClockDisable();
		return;
	}
	if (i->bDma)
	{
		unsigned dev = p - s_Port;

		RpReleaseReset(RESETS_RESET_DMA_BITS);
		RP_REG(DMA_BASE, DMA_INTR_OFFSET) = 1U << (2 * dev);
		if (i->bIntEn)
			RP_SET(DMA_BASE, dev ? DMA_INTE1_OFFSET : DMA_INTE0_OFFSET) = 1U << (2 * dev);
		RP_REG(p->Base, UART_UARTDMACR_OFFSET) = UART_UARTDMACR_TXDMAE_BITS;
	}
	p->Enabled = true;
	SetRate(i, p->RequestedRate);
	RP_REG(p->Base, UART_UARTCR_OFFSET) = UART_UARTCR_UARTEN_BITS | UART_UARTCR_TXE_BITS | UART_UARTCR_RXE_BITS;
	RP_REG(p->Base, UART_UARTIMSC_OFFSET) = i->bIntEn ? UART_UARTIMSC_RXIM_BITS | UART_UARTIMSC_RTIM_BITS : 0U;
}
static void Disable(DevIntrf_t *i)
{
	RpUart *p = Port(i);
	if (!Owns(i) || !p->Enabled) return;
	RP_REG(p->Base, UART_UARTIMSC_OFFSET) = 0;
	if (i->bDma)
	{
		unsigned dev = p - s_Port;

		RP_CLR(DMA_BASE, dev ? DMA_INTE1_OFFSET : DMA_INTE0_OFFSET) = 1U << (2 * dev);
	}
	DrainTx(p);
	RP_REG(p->Base, UART_UARTDMACR_OFFSET) = 0;
	RP_REG(p->Base, UART_UARTCR_OFFSET) = 0;
	p->Enabled = false;
	if (i->bIntEn)
	{
		SystemLowFreqClockDisable();
	}
	SystemHighFreqClockDisable();
}
static void Off(DevIntrf_t *i)
{
	RpUart *p = Port(i);
	if (!Owns(i)) return;
	Disable(i);
	IOPinDis(p->Pins, 2);
	RP_SET(RESETS_BASE, RESETS_RESET_OFFSET) = p == s_Port ? RESETS_RESET_UART0_BITS : RESETS_RESET_UART1_BITS;
	p->Owner = nullptr;
	i->pDevData = nullptr;
	i->EnCnt = 0;
}
UARTDev_t const *UARTGetInstance(int dev) { return (unsigned)dev < 2 ? s_Port[dev].Owner : nullptr; }
void UARTSetCtrlLineState(UARTDev_t *, uint32_t) {}

static bool ValidUartPins(const IOPinCfg_t *pins, unsigned dev)
{
	unsigned seen = 0;
	unsigned pin;
	unsigned port;
	int function;

	for (unsigned i = 0; i < 2; i++)
	{
		if (!RpPinValid(pins[i].PortNo, pins[i].PinNo)) return false;
		pin = RpPinNumber(pins[i].PortNo, pins[i].PinNo);
		port = ((pin >> 2) ^ (pin >> 3)) & 1U;
		function = IOPINOP_FUNC2;
		if (pin & 2U)
		{
#ifdef RP2350
			// The CTS/RTS pads also carry TX/RX on function 11.
			function = IOPINOP_FUNC11;
#else
			return false;
#endif
		}
		if (pins[i].PinOp != function || port != dev)
		{
			return false;
		}
		if ((pin & 1U) && pins[i].PinDir == IOPINDIR_INPUT)
		{
			seen |= 1U;
		}
		if (!(pin & 1U) && pins[i].PinDir == IOPINDIR_OUTPUT)
		{
			seen |= 2U;
		}
	}
	return seen == 3U;
}

bool UARTInit(UARTDev_t *u, const UARTCfg_t *cfg)
{
	RpUart *p;
	DevIntrf_t *i;
	uint32_t format;
	if (!u || !cfg || (unsigned)cfg->DevNo >= 2 || !cfg->pIOPinMap || cfg->NbIOPins < 2 ||
		cfg->Parity < UART_PARITY_NONE || cfg->Parity > UART_PARITY_SPACE ||
		cfg->Rate <= 0 || cfg->DataBits < 5 || cfg->DataBits > 8 ||
		(cfg->StopBits != 1 && cfg->StopBits != 2) || cfg->Mode != UART_MODE_UART ||
		cfg->Duplex != UART_DUPLEX_FULL || cfg->bIrDAMode ||
		cfg->FlowControl != UART_FLWCTRL_NONE) return false;
	if (!ValidUartPins((const IOPinCfg_t *)cfg->pIOPinMap, cfg->DevNo)) return false;
	p = &s_Port[cfg->DevNo];
	if (p->Owner && p->Owner != u) return false;
	for (unsigned n = 0; n < 2; n++)
	{
		if (s_Port[n].Owner == u)
		{
			if (u->DevIntrf.EnCnt > 0) return false;
			Off(&u->DevIntrf);
		}
	}
	u->hRxFifo = CFifoInit(cfg->pRxMem ? cfg->pRxMem : p->Rx,
		cfg->pRxMem ? cfg->RxMemSize : sizeof(p->Rx), 1, cfg->bFifoBlocking);
	u->hTxFifo = CFifoInit(cfg->pTxMem ? cfg->pTxMem : p->Tx,
		cfg->pTxMem ? cfg->TxMemSize : sizeof(p->Tx), 1, cfg->bFifoBlocking);
	if (!u->hRxFifo || !u->hTxFifo)
	{
		return false;
	}
	i = &u->DevIntrf;
	p->Owner = u;
	p->Pins = (const IOPinCfg_t *)cfg->pIOPinMap;
	i->pDevData = p;
	i->EvtCB = cfg->EvtCB;
	i->Type = DEVINTRF_TYPE_UART;
	i->EnCnt = 1;
	i->bIntEn = cfg->bIntMode;
	i->IntPrio = cfg->IntPrio;
	i->bDma = cfg->bDMAMode;
	i->bTxReady = true;
	i->bNoStop = false;
	atomic_flag_clear(&i->bBusy);
	i->MaxRetry = UART_RETRY_MAX;
	i->Enable = Enable;
	i->Disable = Disable;
	i->PowerOff = Off;
	i->GetHandle = Handle;
	i->StartTx = Start;
	i->StopTx = Stop;
	i->StartRx = Start;
	i->StopRx = Stop;
	i->RxData = Rx;
	i->TxData = Tx;
	i->SetRate = SetRate;
	i->GetRate = Rate;
	u->DataBits = cfg->DataBits;
	u->Parity = cfg->Parity;
	u->StopBits = cfg->StopBits;
	RpReleaseReset(p == s_Port ? RESETS_RESET_UART0_BITS : RESETS_RESET_UART1_BITS);
	RP_REG(p->Base, UART_UARTCR_OFFSET) = 0;
	format = ((cfg->DataBits - 5U) << UART_UARTLCR_H_WLEN_LSB) | UART_UARTLCR_H_FEN_BITS;
	if (cfg->StopBits == 2) format |= UART_UARTLCR_H_STP2_BITS;
	if (cfg->Parity != UART_PARITY_NONE) format |= UART_UARTLCR_H_PEN_BITS;
	if (cfg->Parity == UART_PARITY_EVEN || cfg->Parity == UART_PARITY_SPACE) format |= UART_UARTLCR_H_EPS_BITS;
	if (cfg->Parity == UART_PARITY_MARK || cfg->Parity == UART_PARITY_SPACE) format |= UART_UARTLCR_H_SPS_BITS;
	RP_REG(p->Base, UART_UARTLCR_H_OFFSET) = format;
	// ReadDma can take 16 bytes immediately at the half-full RX interrupt.
	RP_REG(p->Base, UART_UARTIFLS_OFFSET) = UART_UARTIFLS_RESET;
	p->RequestedRate = cfg->Rate;
	IOPinCfg(p->Pins, 2);
	Enable(i);
	if (!p->Enabled)
	{
		Off(i);
		return false;
	}
	if (cfg->bIntMode && cfg->bDMAMode) RpEnableIrq(DMA_IRQ_0 + cfg->DevNo, cfg->IntPrio);
	if (cfg->bIntMode) RpEnableIrq(UART0_IRQ + cfg->DevNo, cfg->IntPrio);
	return true;
}
