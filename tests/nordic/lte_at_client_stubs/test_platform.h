// Host substitutes for peripherals; the example and application queue are unchanged.
#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdarg>
#include <string>
#include <vector>
#include "cfifo.h"

extern std::vector<std::string> calls;
extern std::string console;
extern std::string failAt;
extern bool modemFault;
extern bool inNotification;
extern unsigned waits;
extern unsigned txLimit;

inline void __WFE() { ++waits; }
inline uint32_t DisableInterrupt() { return 0; }
inline void EnableInterrupt(uint32_t) {}
constexpr int IRQ_PRIO_LOW = 6;
constexpr int IOPINDIR_INPUT = 0, IOPINDIR_OUTPUT = 1, IOPINDIR_BI = 2;
constexpr int IOPINRES_NONE = 0, IOPINRES_PULLUP = 1;
constexpr int IOPINTYPE_NORMAL = 0, IOPINTYPE_OPENDRAIN = 1;
struct IOPinCfg_t { int PortNo, PinNo, PinOp, Dir, Res, Type; };
constexpr int UART_PARITY_NONE = -1, UART_FLWCTRL_NONE = 0;
struct UARTCfg_t {
	int DevNo;
	const void *pIOPinMap;
	int NbIOPins, Rate, DataBits, Parity, StopBits, FlowControl;
	bool bIntMode;
	int IntPrio;
	void *EvtCB;
	bool bFifoBlocking;
	int RxMemSize;
	uint8_t *pRxMem;
	int TxMemSize;
	uint8_t *pTxMem;
	bool bDMAMode;
};
struct UARTDev_t {
	hCFifo_t hRxFifo, hTxFifo;
	uint32_t RxDropCnt, RxOvrErrCnt, FramErrCnt, ParErrCnt;
};
class UART {
	UARTDev_t dev = {};
public:
	bool Init(const UARTCfg_t &cfg);
	operator UARTDev_t *() { return &dev; }
	int Rx(uint8_t *data, int size);
	int Tx(uint32_t, const uint8_t *data, int size);
};
constexpr int I2CTYPE_STANDARD = 0, I2CMODE_MASTER = 0, I2CADDR_TYPE_NORMAL = 0;
struct I2CCfg_t {
	int DevNo, Type, Mode;
	const IOPinCfg_t *pIOPinMap;
	int NbIOPins, Rate, MaxRetry, AddrType, NbSlaveAddr;
	int SlaveAddr[4];
	bool bDmaEn, bIntEn;
	int IntPrio;
	void *EvtCB;
};
class I2C { public: bool Init(const I2CCfg_t &); };
constexpr int NPM1300_I2C_7BITS_ADDR = 0x6b;
struct PwrMgntCfg_t {
	int DevAddr;
	const void *pVout;
	int NbVout, VEndChrg, ChrgCurr, ChrgTimeout;
	const void *pBatProf;
	bool bIntEn;
	int IntPrio, OffSwPin, OffSwHold;
	const void *pLed;
	int NbLed;
	void *pEvtHandler;
};
class PmnPM1300 {
public:
	bool Init(const PwrMgntCfg_t &, I2C *);
	bool SetInputCurrentLimit(unsigned);
};
constexpr int TIMER_CLKSRC_DEFAULT = 0;
struct TimerCfg_t { int DevNo, ClkSrc, Freq, IntPrio; void *EvtHandler; bool bTickInt; };
struct TimerDev_t {};
bool TimerInit(TimerDev_t *, const TimerCfg_t *);
constexpr int NRF91_MODEM_FW_CELLULAR = 0;
struct nrf_modem_fault_info { uint32_t reason, program_counter; };
struct nRF91ModemCfg_t {
	int Fw, IntPrio;
	TimerDev_t *pTimer;
	int TimerTrigNo;
	uint32_t ShmTxSize, ShmRxSize, HeapSize;
	uint8_t *pShmTrace;
	uint32_t ShmTraceSize;
	void *pLog, *FaultHandler, *DfuHandler;
};
int nRF91ModemInit(const nRF91ModemCfg_t *);
uint32_t nRF91ModemDfuResult();
bool nRF91ModemFault(nrf_modem_fault_info *);
int nrf_modem_at_cmd(void *, size_t, const char *, ...);
int nrf_modem_at_notif_handler_set(void (*)(const char *));
