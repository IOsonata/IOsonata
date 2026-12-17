/**-------------------------------------------------------------------------
@file esp32_uart_init_test.cpp
@brief Host MMIO checks of the production UART initializer and clock helpers.
@license MIT License
Copyright (c) 2026 I-SYST inc. All rights reserved.
----------------------------------------------------------------------------*/
#include <cassert>
#include <cstdint>
#include <cstring>
#include <map>
#include <vector>
#include <utility>
#include "esp32xx.h"
#ifdef ESP32_UART_REAL_IRQ
#include <sys/mman.h>
#endif

#define __INTERRUPT_H__
#include "coredev/uart.h"
#include "coredev/system_core_clock.h"
#include "interrupt_esp32.h"
static uintptr_t s_Masked;
static void (*s_OnIrqEnable)();
static void (*s_OnUnmask)();
static bool s_IrqFail;
static unsigned s_Priority;
static std::map<uintptr_t, uint32_t> s_Regs;
static std::vector<std::pair<uintptr_t, uint32_t>> s_Writes;
McuOsc_t g_McuOsc;
// These symbols replace the counters defined by the C vector module.
extern "C" {
volatile uint32_t g_Esp32C3Uart0IrqCount;
volatile uint32_t g_Esp32C3Uart1IrqCount;
}
static uint32_t s_Source;
static unsigned s_PinCalls;
static unsigned s_PinDisableCalls;
static UARTDev_t s_Replacement;
static UARTDev_t *s_Opening;
static UARTCfg_t s_CallbackConfig;
static int s_Action;
static unsigned s_AfterCallback;
static DEVINTRF_EVT s_ActionEvent;
static bool s_AddReceived;
#ifdef ESP32_UART_REAL_IRQ
static unsigned s_Events;
#if defined(ESP32C3) || defined(ESP32C6)
static Esp32IrqHandler s_HostHandlers[32];
#endif
#endif

static uintptr_t DisableInterrupt()
{
	uintptr_t state = s_Masked;

	s_Masked = 1;
	return state;
}
static void EnableInterrupt(uintptr_t State)
{
	void (*callback)();

	s_Masked = State;
	if (!State && s_OnUnmask)
	{
		callback = s_OnUnmask;
		s_OnUnmask = nullptr;
		callback();
	}
}

struct Register {
	uintptr_t Address;
	operator uint32_t() const
	{
		uint32_t value = s_Regs[Address];
		// Synchronized UART configuration commits clear in hardware.
		if (Address == ESP32_UART0_BASE + 0x98U || Address == ESP32_UART1_BASE + 0x98U
#if defined(ESP32C61)
			|| Address == ESP32_UART2_BASE + 0x98U
#endif
		)
		{
			value = 0;
		}
		return value;
	}
	void operator=(uint32_t Value)
	{
		s_Regs[Address] = Value;
		s_Writes.emplace_back(Address, Value);
	}
	void operator|=(uint64_t Value) { *this = uint32_t(*this) | Value; }
	void operator&=(uint64_t Value) { *this = uint32_t(*this) & Value; }
};
#undef ESP32_REG32
#define ESP32_REG32(addr) Register{uintptr_t(addr)}
#include "../../RISCV/Espressif/src/uart_esp32.cpp"
#include "../../RISCV/Espressif/src/system_esp32_uart_clock.c"

void IOPinConfig(int Port, int Pin, int Op, IOPINDIR Dir, IOPINRES Res, IOPINTYPE Type)
{
	(void)Port;
	(void)Pin;
	(void)Op;
	(void)Dir;
	(void)Res;
	(void)Type;
	s_PinCalls++;
}
void IOPinDisable(int Port, int Pin)
{
	(void)Port;
	(void)Pin;
	s_PinDisableCalls++;
}
#ifndef ESP32_UART_REAL_IRQ
void Esp32DisableSourceIrq(uint32_t Source, uint32_t Cpu)
{
	assert(Source == s_Source);
	assert(Cpu > 0);
}
bool Esp32EnableSourceIrq(uint32_t Source, uint32_t Cpu, uint32_t Priority,
	Esp32IrqHandler Handler)
{
	assert(Cpu > 0 && Priority > 0 && Handler != nullptr);
	s_Source = Source;
	s_Priority = Priority;
	if (s_IrqFail)
	{
		return false;
	}
	s_Masked = 0;
	if (s_OnIrqEnable)
	{
		s_OnIrqEnable();
	}
	return true;
}
#else
#include "../../RISCV/Espressif/src/interrupt_esp32.c"
#if defined(ESP32C2) || defined(ESP32C5) || defined(ESP32C61)
#include "../../RISCV/Espressif/src/Vectors_esp32.c"
#else
void Esp32C3SetCpuIrqHandler(uint32_t Cpu, Esp32IrqHandler Handler)
{
	s_HostHandlers[Cpu] = Handler;
}
void Esp32C3ClearCpuIrqHandler(uint32_t Cpu) { s_HostHandlers[Cpu] = nullptr; }
void Esp32C3SetSourceIrqHandler(uint32_t Source, Esp32IrqHandler Handler)
{
	(void)Source;
	(void)Handler;
}
void Esp32C3ClearSourceIrqHandler(uint32_t Source) { (void)Source; }
void Esp32C3IntMtxDispatch(void) {}
#endif
static int Event(DevIntrf_t *pDev, DEVINTRF_EVT Evt, uint8_t *pBuffer, int Size)
{
	(void)pDev;
	(void)pBuffer;
	(void)Size;
	assert(Evt == DEVINTRF_EVT_TX_READY);
	s_Events++;
	return 0;
}
#endif

static void CheckSource(uint32_t Source, unsigned Instance)
{
#ifdef ESP32_UART_REAL_IRQ
	unsigned cpu;

	cpu = Instance == 0 ? 2 : 3;
#if defined(ESP32C3) || defined(ESP32C6)
	cpu = Instance == 0 ? 2 : 5;
	assert((ESP32_CPU_INT_ENABLE_REG & (1U << 3)) == 0); // Scheduler input stays free.
#elif defined(ESP32C61)
	if (Instance == 2)
	{
		cpu = 8;
	}
#endif
	assert(s_Regs[ESP32_INTMTX_BASE + Source * 4] == cpu + ESP32_INTMTX_CPU_OFFSET);
#else
	(void)Instance;
	assert(s_Source == Source);
#endif
}

#include "../../src/device_intrf.cpp"

static void CheckPower(UARTDev_t *pDev, const UARTCfg_t *pCfg)
{
	ESP32_UARTDEV *dev = (ESP32_UARTDEV *)pDev->DevIntrf.pDevData;
	uint32_t base = dev->Base;
	uint8_t data = 0x5AU;
	uint32_t interrupts = ESP32_UART_INT_ENA_REG(base);
	uint32_t divider = ESP32_UART_CLKDIV_REG(base);
	std::map<uintptr_t, uint32_t> saved;
	unsigned writes;
	unsigned pins;
	unsigned i;

	// Extra owners postpone shutdown until the last release.
	UARTEnable(pDev);
	UARTDisable(pDev);
	assert(dev->bEnabled);
	assert(CFifoPutByte(pDev->hRxFifo, data));
	assert(CFifoPutByte(pDev->hTxFifo, data));
	for (i = 0; i < 3; i++)
	{
		UARTDisable(pDev);
		assert(!dev->bEnabled);
		assert(ESP32_UART_INT_ENA_REG(base) == 0U);
#if defined(ESP32C2) || defined(ESP32C3)
		assert((SYSTEM_PERIP_CLK_EN0_REG & (1UL << (dev->DevNo == 0 ? 2U : 5U))) == 0U);
		assert((ESP32_UART_CLK_CONF_REG(base) & ESP32_UART_CLK_CONF_SCLK_EN_Msk) == 0U);
#else
		assert((ESP32_PCR_UART_CONF_REG(dev->DevNo) & ESP32_PCR_UART_CONF_CLK_EN_Msk) == 0U);
		assert((ESP32_PCR_UART_SCLK_CONF_REG(dev->DevNo) & ESP32_PCR_UART_SCLK_EN_Msk) == 0U);
#endif
		saved = s_Regs;
		writes = s_Writes.size();
		UARTDisable(pDev);
		assert(Esp32UartTxData(&pDev->DevIntrf, &data, 1) == 0);
		assert(Esp32UartRxData(&pDev->DevIntrf, &data, 1) == 0);
		assert(UARTSetRate(pDev, 9600) == 0);
		Esp32UartIRQHandler(dev);
		assert(s_Regs == saved && s_Writes.size() == writes);
		UARTEnable(pDev);
		assert(dev->bEnabled);
		assert(ESP32_UART_INT_ENA_REG(base) == interrupts);
		assert(ESP32_UART_CLKDIV_REG(base) == divider);
#if defined(ESP32C2) || defined(ESP32C3)
		assert(SYSTEM_PERIP_CLK_EN0_REG & (1UL << (dev->DevNo == 0 ? 2U : 5U)));
		assert(ESP32_UART_CLK_CONF_REG(base) & ESP32_UART_CLK_CONF_SCLK_EN_Msk);
#else
		assert(ESP32_PCR_UART_CONF_REG(dev->DevNo) & ESP32_PCR_UART_CONF_CLK_EN_Msk);
		assert(ESP32_PCR_UART_SCLK_CONF_REG(dev->DevNo) & ESP32_PCR_UART_SCLK_EN_Msk);
#endif
		assert(CFifoUsed(pDev->hRxFifo) == 1);
		assert(CFifoUsed(pDev->hTxFifo) == 1);
	}
	// PowerOff also works after Disable and cannot be undone by Enable.
	UARTDisable(pDev);
	pins = s_PinDisableCalls;
	UARTPowerOff(pDev);
	assert(s_PinDisableCalls == pins + pCfg->NbIOPins);
	assert(UARTGetInstance(pCfg->DevNo) == nullptr);
	assert(CFifoUsed(pDev->hRxFifo) == 0 && CFifoUsed(pDev->hTxFifo) == 0);
	writes = s_Writes.size();
	UARTPowerOff(pDev);
	UARTEnable(pDev);
	assert(!dev->bEnabled && s_Writes.size() == writes);
	assert(UARTGetRate(pDev) == 0);
	assert(UARTInit(pDev, pCfg));
	assert(dev->bEnabled && UARTGetInstance(pCfg->DevNo) == pDev);
}

static void ChangeOwner(UARTDev_t *pDev)
{
	int action = s_Action;

	s_Action = 0;
	s_OnIrqEnable = nullptr;
	if (action == 1)
	{
		UARTDisable(pDev);
	}
	else if (action == 2)
	{
		UARTPowerOff(pDev);
	}
	else if (action == 3)
	{
		UARTDisable(pDev);
		UARTEnable(pDev);
	}
	else
	{
		if (action != 6)
		{
			UARTPowerOff(pDev);
		}
		assert(UARTInit(action == 5 ? &s_Replacement : pDev, &s_CallbackConfig));
	}
	if (s_AddReceived)
	{
		assert(CFifoPutByte((action == 5 ? &s_Replacement : pDev)->hRxFifo, 0xa5));
	}
	s_AfterCallback = s_Writes.size();
}
static int LifecycleEvent(DevIntrf_t *pIntrf, DEVINTRF_EVT Event, uint8_t *pBuffer, int Length)
{
	(void)pBuffer;
	(void)Length;
	assert(s_Action && Event == s_ActionEvent);
	ChangeOwner((UARTDev_t *)pIntrf->GetHandle(pIntrf));
	return 0;
}
static void InterruptOpening()
{
	ChangeOwner(s_Opening);
}
static void CheckLifecycle(UARTCfg_t Cfg)
{
	UARTDev_t dev = {};
	UARTDev_t other = {};
	UARTDev_t stale = {};
	uint8_t memory[CFIFO_MEMSIZE(2)] __attribute__((aligned(4)));
	uint8_t data = 0x5a;
	uint8_t buffer[256] = {};
	unsigned writes;
	int action;
	int event;

	Cfg.DevNo = 0;
	Cfg.bIntMode = true;
	Cfg.IntPrio = 4;
	Cfg.EvtCB = nullptr;
	assert(UARTInit(&dev, &Cfg));
	writes = s_Writes.size();
	assert(!UARTInit(&other, &Cfg));
	Cfg.DevNo = 1;
	assert(!UARTInit(&dev, &Cfg));
	Cfg.DevNo = 0;
	UARTEnable(&dev);
	assert(!UARTInit(&dev, &Cfg));
	UARTDisable(&dev);
	assert(s_Writes.size() == writes);
	assert(UARTGetDevHandle(&dev.DevIntrf) == &dev);
	assert(dev.DevIntrf.TxSrData == nullptr);
#ifndef ESP32_UART_REAL_IRQ
	assert(s_Priority == 4);
#endif
	// Reject invalid caller memory before changing the existing UART.
	Cfg.pRxMem = memory;
	Cfg.RxMemSize = sizeof(CFifo_t);
	assert(!UARTInit(&dev, &Cfg));
	Cfg.pRxMem = memory + 1;
	Cfg.RxMemSize = CFIFO_MEMSIZE(1);
	assert(!UARTInit(&dev, &Cfg));
	assert(s_Writes.size() == writes);
	Cfg.pRxMem = nullptr;
	Cfg.RxMemSize = 0;
	std::memcpy(&stale, &dev, sizeof(stale));
	UARTPowerOff(&dev);
	assert(UARTInit(&other, &Cfg));
	writes = s_Writes.size();
	UARTPowerOff(&dev);
	UARTEnable(&dev);
	UARTDisable(&stale);
	UARTPowerOff(&stale);
	assert(UARTGetRate(&stale) == 0);
	assert(UARTSetRate(&stale, 9600) == 0);
	assert(UARTGetDevHandle(&stale.DevIntrf) == nullptr);
	assert(stale.DevIntrf.RxData(&stale.DevIntrf, &data, 1) == 0);
	assert(stale.DevIntrf.TxData(&stale.DevIntrf, &data, 1) == 0);
	assert(!stale.DevIntrf.StartRx(&stale.DevIntrf, 0));
	assert(!stale.DevIntrf.StartTx(&stale.DevIntrf, 0));
	assert(s_Writes.size() == writes && UARTGetInstance(0) == &other);
	UARTPowerOff(&other);
	// Reopening from an interrupt between foreground FIFO chunks must not
	// let the old operation consume or append bytes in the replacement FIFO.
	s_CallbackConfig = Cfg;
	for (action = 4; action <= 5; action++)
	{
		assert(UARTInit(&dev, &Cfg));
		assert(CFifoPutByte(dev.hRxFifo, 0x12));
		s_Opening = &dev;
		s_Action = action;
		s_AddReceived = true;
		s_OnUnmask = InterruptOpening;
		dev.DevIntrf.RxData(&dev.DevIntrf, buffer, sizeof(buffer));
		assert(s_Action == 0);
		assert(CFifoUsed((action == 5 ? &s_Replacement : &dev)->hRxFifo) == 1);
		s_AddReceived = false;
		UARTPowerOff(action == 5 ? &s_Replacement : &dev);
		assert(UARTInit(&dev, &Cfg));
		s_Action = action;
		s_OnUnmask = InterruptOpening;
		dev.DevIntrf.TxData(&dev.DevIntrf, buffer, sizeof(buffer));
		assert(s_Action == 0 && s_Writes.size() == s_AfterCallback);
		assert(CFifoUsed((action == 5 ? &s_Replacement : &dev)->hTxFifo) == 0);
		UARTPowerOff(action == 5 ? &s_Replacement : &dev);
	}
	Cfg.EvtCB = LifecycleEvent;
	s_CallbackConfig = Cfg;
	for (event = 0; event < 2; event++)
	{
		for (action = 1; action <= 6; action++)
		{
			assert(UARTInit(&dev, &Cfg));
			s_Action = action;
			s_ActionEvent = event == 0 ? DEVINTRF_EVT_RX_DATA : DEVINTRF_EVT_TX_READY;
			s_Regs[ESP32_UART0_BASE + 0x08] = ESP32_UART_INT_TXFIFO_EMPTY |
				(event == 0 ? ESP32_UART_INT_RXFIFO_TOUT : 0);
			Esp32UartIRQHandler(&s_Esp32UartDev[0]);
			assert(s_Action == 0 && s_Writes.size() == s_AfterCallback);
			UARTPowerOff(action == 5 ? &s_Replacement : &dev);
		}
	}
#ifndef ESP32_UART_REAL_IRQ
	for (action = 1; action <= 6; action++)
	{
		s_Action = action;
		s_Opening = &dev;
		s_OnIrqEnable = InterruptOpening;
		assert(!UARTInit(&dev, &Cfg));
		assert(s_Action == 0);
		if (action >= 3)
		{
			assert(s_Writes.size() == s_AfterCallback);
			assert(UARTGetInstance(0) == (action == 5 ? &s_Replacement : &dev));
		}
		UARTPowerOff(action == 5 ? &s_Replacement : &dev);
	}
	s_IrqFail = true;
	assert(!UARTInit(&dev, &Cfg));
	assert(UARTGetInstance(0) == nullptr && dev.DevIntrf.pDevData == nullptr);
	assert(s_Regs[ESP32_UART0_BASE + 0x0c] == 0);
	s_IrqFail = false;
	assert(UARTInit(&dev, &Cfg));
	UARTPowerOff(&dev);
#endif
	assert(!s_Masked);
}

int main()
{
	UARTDev_t dev = {};
	UARTCfg_t cfg = {};
	IOPinCfg_t pins[4] = {};
	uint32_t base;
	uint32_t clock;
	unsigned before;
	int instance;

#if defined(ESP32_UART_REAL_IRQ) && (defined(ESP32C5) || defined(ESP32C61))
	void *mapped;

	mapped = mmap(reinterpret_cast<void *>(ESP32_CLIC_BASE), 8192,
		PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
	assert(mapped == reinterpret_cast<void *>(ESP32_CLIC_BASE));
#endif
#ifdef ESP32_UART_REAL_IRQ
	cfg.EvtCB = Event;
#endif
	g_McuOsc.CoreOsc.Freq = 40000000;
	cfg.pIOPinMap = pins;
	cfg.NbIOPins = 2;
	cfg.Rate = 1000000;
	cfg.DataBits = 8;
	cfg.StopBits = 1;
	cfg.Parity = UART_PARITY_NONE;
	cfg.bFifoBlocking = true;
	cfg.bIntMode = true;
	for (instance = 0; instance < ESP32_HP_UART_COUNT; instance++)
	{
		s_Regs.clear();
		s_Writes.clear();
		cfg.DevNo = instance;
		assert(UARTInit(&dev, &cfg));
		base = s_Esp32UartDev[instance].Base;
		assert(s_Regs[base + 0x14] == 40);
		assert(dev.Rate == 1000000);
		assert(s_Regs[base + 0x20] == 0x1C); // 8N1, no inversion/flow.
		assert(s_Regs[base + 0x48] == 0);
#if defined(ESP32C2) || defined(ESP32C3)
		assert(s_Regs[base + 0x24] == (3U | (16U << 9) | (1U << 21)));
		assert((s_Regs[base + 0x60] >> 16 & 1023U) == 10U);
		assert((s_Regs[base + 0x78] >> 20 & 3U) == 3U);
		assert((s_Regs[base + 0x78] & (7U << 23)) == (3U << 24));
		assert(s_Regs[base + 0x80] == 0); // No artificial ID commit.
#else
		assert(s_Regs[base + 0x24] == (3U | (16U << 8)));
		assert(s_Regs[base + 0x64] == 41U);
		assert(s_Regs[base + 0x88] == (3U << 24));
		assert(s_Regs[base + 0x98] == 1);
		clock = s_Regs[ESP32_PCR_BASE + instance * 12 + 4];
#if defined(ESP32C6)
		assert(clock == ((3U << 20) | (1U << 22)));
#else
		assert(clock == (1U << 22));
#endif
#endif
#if defined(ESP32C2)
		CheckSource(17U + instance, instance);
#elif defined(ESP32C3)
		CheckSource(21U + instance, instance);
#elif defined(ESP32C5)
		CheckSource(47U + instance, instance);
#elif defined(ESP32C6)
		CheckSource(43U + instance, instance);
#else
		CheckSource(40U + instance, instance);
#endif
#ifdef ESP32_UART_REAL_IRQ
		s_Regs[base + 0x08] = 2; // TX FIFO empty interrupt.
#if defined(ESP32C2) || defined(ESP32C5) || defined(ESP32C61)
		assert(Esp32DispatchCpuIrq(0x80000000U | ESP32_INTMTX_SOURCE_MAP_REG(
			instance == 0 ? ESP32_UART_INTR_SOURCE_UART0 :
			(instance == 1 ? ESP32_UART_INTR_SOURCE_UART1 : ESP32_UART_INTR_SOURCE_UART1 + 1))));
#else
		s_HostHandlers[instance == 0 ? UART0_CPU_INT_LEVEL : UART1_CPU_INT_LEVEL]();
#endif
		assert(s_Events == unsigned(instance + 1));
#endif
		assert(Esp32UartSetRate(&dev.DevIntrf, 9600) == 9600);
		assert(Esp32UartSetRate(&dev.DevIntrf, 115200) == 115191);
		assert(Esp32UartSetRate(&dev.DevIntrf, 0) == 0);
		assert(dev.Rate == 115191);
		assert(Esp32UartSetRate(&dev.DevIntrf, 32800000) == 32000000);
		assert(Esp32UartSetRate(&dev.DevIntrf, UINT32_MAX) == 40000000);
		assert(Esp32UartSetRate(&dev.DevIntrf, 1) >= 2);
		CheckPower(&dev, &cfg);
		UARTPowerOff(&dev);
	}
	// C2 boards may use a 26 MHz crystal. Use the configured oscillator.
	g_McuOsc.CoreOsc.Freq = 26000000;
	cfg.DevNo = 0;
	assert(UARTInit(&dev, &cfg));
	assert(s_Regs[ESP32_UART0_BASE + 0x14] == Esp32XtalClockGet() / 1000000U);
	cfg.NbIOPins = 4;
	cfg.FlowControl = UART_FLWCTRL_HW;
	assert(UARTInit(&dev, &cfg));
#if defined(ESP32C2) || defined(ESP32C3)
	assert(s_Regs[ESP32_UART0_BASE + 0x20] == (0x1CU | (1U << 15)));
	assert(s_Regs[ESP32_UART0_BASE + 0x24] & (1U << 20));
#else
	assert(s_Regs[ESP32_UART0_BASE + 0x20] == (0x1CU | (1U << 13)));
	assert(s_Regs[ESP32_UART0_BASE + 0x2C] == (96U | (1U << 8)));
#endif
	before = s_Writes.size();
	cfg.NbIOPins = 2;
	assert(!UARTInit(&dev, &cfg));
	cfg.FlowControl = UART_FLWCTRL_NONE;
	cfg.Rate = 0;
	assert(!UARTInit(&dev, &cfg));
	cfg.Rate = 1000000;
	cfg.bDMAMode = true;
	assert(!UARTInit(&dev, &cfg));
	assert(s_Writes.size() == before);
	assert(s_PinCalls == ESP32_HP_UART_COUNT * 4 + 6);
	cfg.bDMAMode = false;
	cfg.bIntMode = false;
	assert(UARTInit(&dev, &cfg));
	CheckPower(&dev, &cfg);
	UARTPowerOff(&dev);
	assert(!s_Esp32UartDev[0].bEnabled);
	CheckLifecycle(cfg);
	return 0;
}
