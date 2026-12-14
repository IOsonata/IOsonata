"""Exercise the Nordic UARTE receive interrupt with the IOsonata FIFO."""
import os
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
src = (root / 'ARM/Nordic/src/uart_nrfx.cpp').read_text()
end = src[src.index('static bool nRFUARTRxDmaEnd('):src.index('static void nRFUARTPollRx(')]
irq = src[src.index('static void UartIrqHandler('):]
irq = irq[:irq.index('if (reg->EVENTS_TXDRDY)')] + '}\n'
model = r"""
#include <cassert>
#include <cstring>
#include "cfifo.h"
#define UARTE_PRESENT 1
#define UARTE_CONFIG_FRAMETIMEOUT_Msk 1
#define NRFX_UART_RXDMA_SIZE 8
#define NRFX_UARTE_EVENTS_ENDRX(r) ((r)->end)
#define NRFX_UARTE_RXD_AMOUNT(r) ((r)->amount)
#define NRFX_UARTE_TASKS_STARTRX(r) ((r)->start)
#define NRFX_UARTE_TASKS_STOPRX(r) ((r)->stop)
enum { DEVINTRF_EVT_RX_DATA, DEVINTRF_EVT_RX_TIMEOUT };
struct NRF_UARTE_Type {
	unsigned EVENTS_RXDRDY, EVENTS_RXTO, EVENTS_FRAMETIMEOUT, TASKS_FLUSHRX;
	unsigned end, amount, start, stop;
};
struct DevIntrf_t {
	void *pDevData;
	int (*EvtCB)(DevIntrf_t *, int, uint8_t *, int);
	bool bDma;
};
struct Uart {
	DevIntrf_t DevIntrf;
	hCFifo_t hRxFifo;
	unsigned RxDropCnt;
	bool bRxReady;
};
struct nRFUartDev_t {
	NRF_UARTE_Type *pDmaReg;
	Uart *pUartDev;
	unsigned RxDmaCnt;
	uint8_t RxDmaMem[8];
};
static unsigned calls;
static int Ready(DevIntrf_t *port, int evt, uint8_t *, int len)
{
	nRFUartDev_t *dev = (nRFUartDev_t *)port->pDevData;
	if (evt == DEVINTRF_EVT_RX_DATA)
	{
		assert(len > 0 && len == CFifoUsed(dev->pUartDev->hRxFifo));
		assert(dev->pDmaReg->start || dev->pUartDev->bRxReady);
		calls++;
	}
	return 0;
}
"""
run = r"""
int main()
{
	alignas(8) uint8_t mem[CFIFO_MEMSIZE(32)];
	Uart uart = {};
	NRF_UARTE_Type reg = {};
	nRFUartDev_t dev = {&reg, &uart};
	uart.hRxFifo = CFifoInit(mem, sizeof(mem), 1, true);
	uart.DevIntrf = {&dev, Ready, true};

	// A partial frame can time out before DMA publishes the final byte.
	reg.EVENTS_RXDRDY = 1;
	UartIrqHandler(0, &uart.DevIntrf);
	assert(!calls);
	reg.EVENTS_FRAMETIMEOUT = 1;
	UartIrqHandler(0, &uart.DevIntrf);
	assert(reg.stop);
	reg.EVENTS_RXTO = 1;
	UartIrqHandler(0, &uart.DevIntrf);
	assert(reg.TASKS_FLUSHRX && !calls);
	dev.RxDmaMem[0] = 'A';
	reg.amount = 1;
	reg.end = 1;
	UartIrqHandler(0, &uart.DevIntrf);
	assert(calls == 1 && *CFifoGet(uart.hRxFifo) == 'A');

	// A full DMA block can complete with RXDRDY in the same interrupt.
	memcpy(dev.RxDmaMem, "12345678", 8);
	reg.EVENTS_RXDRDY = 1;
	reg.amount = 8;
	reg.end = 1;
	UartIrqHandler(0, &uart.DevIntrf);
	assert(calls == 2 && CFifoUsed(uart.hRxFifo) == 8);
	reg.amount = 0;
	reg.end = 1;
	UartIrqHandler(0, &uart.DevIntrf);
	assert(calls == 2);
}
"""
with tempfile.TemporaryDirectory() as temp:
    cpp = Path(temp) / 'rx.cpp'
    cpp.write_text(model + end + irq + run)
    binary = cpp.with_suffix('')
    subprocess.run([os.environ.get('CXX', 'g++'), '-std=gnu++17', '-O2',
                    '-I' + str(root / 'include'), str(cpp), str(root / 'src/cfifo.c'),
                    '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
    print('PASS Nordic UARTE partial, full and empty DMA completions')
