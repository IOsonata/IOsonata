"""Run nRF91/nRF52840 short UART receives through production DMA completion code."""
import os
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
source = (root / 'ARM/Nordic/src/uart_nrfx.cpp').read_text()
sizes = source[source.index('// Default fifo size'):source.index('#pragma pack(push, 4)')]
complete = source[source.index('static bool nRFUARTRxDmaEnd('):source.index('static void nRFUARTPollRx(')]
irq = source[source.index('static void UartIrqHandler('):]
irq = irq[:irq.index('if (reg->EVENTS_TXDRDY)')] + '}\n'
prefix = r'''
#include <cassert>
#include <cstring>
#include "cfifo.h"
#define UARTE_PRESENT 1
#define NRFX_UART_HWFIFO_SIZE 4
#define NRFX_UARTE_EVENTS_ENDRX(r) ((r)->end)
#define NRFX_UARTE_RXD_AMOUNT(r) ((r)->amount)
#define NRFX_UARTE_TASKS_STARTRX(r) ((r)->start)
#define NRFX_UARTE_TASKS_STOPRX(r) ((r)->stop)
enum { DEVINTRF_EVT_RX_DATA, DEVINTRF_EVT_RX_TIMEOUT };
struct NRF_UARTE_Type {
 unsigned EVENTS_RXDRDY, EVENTS_RXTO, TASKS_FLUSHRX;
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
 uint8_t RxDmaMem[NRFX_UART_HWFIFO_SIZE];
};
'''
run = r'''
int main()
{
 alignas(8) uint8_t memory[CFIFO_MEMSIZE(32)];
 Uart uart = {};
 NRF_UARTE_Type reg = {};
 nRFUartDev_t dev = {&reg, &uart};
 uart.hRxFifo = CFifoInit(memory, sizeof(memory), 1, true);
 uart.DevIntrf = {&dev, nullptr, true};
 const char *commands[] = {"A", "AT", "AT\r", "AT\n", "AT\r\n", "AT+CESQ\r\n", "AT%XMONITOR\r",
                          "\r\nOK\r\n", "\r\nERROR\r\n", "\r\n+CEREG: 2\r\n"};
 for (const char *command : commands)
 {
  unsigned amount = 0;
  for (unsigned i = 0; command[i]; ++i)
  {
   dev.RxDmaMem[amount++] = command[i];
   reg.EVENTS_RXDRDY = 1;
   // EasyDMA completes only at MAXCNT, as programmed by UARTInit.
   if (amount == NRFX_UART_RXDMA_SIZE)
   {
    reg.amount = amount;
    reg.end = 1;
    amount = 0;
   }
   UartIrqHandler(0, &uart.DevIntrf);
  }
  assert(CFifoUsed(uart.hRxFifo) == (int)strlen(command));
  for (unsigned i = 0; command[i]; ++i)
  {
   assert(CFifoGetByte(uart.hRxFifo) == command[i]);
  }
 }
 // RXDRDY can precede the RAM write; only ENDRX may publish the byte.
 dev.RxDmaMem[0] = '?';
 reg.EVENTS_RXDRDY = 1;
 reg.amount = 0;
 UartIrqHandler(0, &uart.DevIntrf);
 assert(CFifoUsed(uart.hRxFifo) == 0);
 dev.RxDmaMem[0] = 'Z';
 reg.amount = 1;
 reg.end = 1;
 UartIrqHandler(0, &uart.DevIntrf);
 assert(CFifoGetByte(uart.hRxFifo) == 'Z');
 assert(!uart.RxDropCnt);
}
'''
with tempfile.TemporaryDirectory() as temp:
 cpp = Path(temp) / 'rx.cpp'
 cpp.write_text(prefix + sizes + complete + irq + run)
 for target in ('NRF91_SERIES', 'NRF52840_XXAA'):
  for opt in ('-O0', '-O2'):
   binary = Path(temp) / (target + opt[2:])
   subprocess.run([os.environ.get('CXX', 'g++'), '-std=gnu++17', opt, '-D' + target,
                   '-fsanitize=address,undefined', '-fno-omit-frame-pointer', '-no-pie',
                   '-I' + str(root / 'include'), str(cpp), str(root / 'src/cfifo.c'),
                   '-o', str(binary)], check=True)
   subprocess.run([str(binary)], check=True, env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})
  print('PASS ' + target + ' short command/reply RX and RXDRDY/ENDRX ordering (O0/O2, ASan/UBSan)')
