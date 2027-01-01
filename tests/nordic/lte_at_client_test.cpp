// Exercise the production AT terminal with host UART/modem/PMIC substitutes.
#include <algorithm>
#include <cassert>
#include <cstring>
#include "test_platform.h"
#include "app_evt_handler.h"

std::vector<std::string> calls;
std::string console;
std::string failAt;
bool modemFault;
bool inNotification;
unsigned waits;
unsigned txLimit = 13;
static std::vector<std::string> commands;
static std::string response = "OK\r\n";
static int atResult;
static size_t failInitCommand;
static int initResult;
static void (*notify)(const char *);
static bool notifyDuringCommand;
static bool enteredAppRun;

#define main LteAtClientMain
#include "../../ARM/Nordic/exemples/lte/lte_at_client.cpp"
#undef main

static bool Step(const char *name)
{
	calls.push_back(name);
	return failAt != name;
}

bool UART::Init(const UARTCfg_t &cfg)
{
	dev = {};
	dev.hRxFifo = CFifoInit(cfg.pRxMem, cfg.RxMemSize, 1, true);
	dev.hTxFifo = CFifoInit(cfg.pTxMem, cfg.TxMemSize, 1, true);
	return Step("uart");
}

int UART::Rx(uint8_t *data, int size)
{
	int i;
	int ch;
	for (i = 0; i < size; i++)
	{
		ch = CFifoGetByte(dev.hRxFifo);
		if (ch < 0)
		{
			break;
		}
		data[i] = (uint8_t)ch;
	}
	return i;
}

int UART::Tx(uint32_t, const uint8_t *data, int size)
{
	int count = std::min(size, (int)txLimit);
	assert(!inNotification);
	console.append((const char *)data, count);
	return count;
}

bool I2C::Init(const I2CCfg_t &) { return Step("i2c"); }
bool PmnPM1300::Init(const PwrMgntCfg_t &cfg, I2C *)
{
	assert(cfg.ChrgCurr == 0 && cfg.NbVout == 0 && cfg.pBatProf == nullptr);
	return Step("pmic");
}
bool PmnPM1300::SetInputCurrentLimit(unsigned current)
{
	assert(current == 500);
	return Step("limit");
}
bool TimerInit(TimerDev_t *, const TimerCfg_t *) { return Step("timer"); }
int nRF91ModemInit(const nRF91ModemCfg_t *) { return Step("modem") ? 0 : -1; }
uint32_t nRF91ModemDfuResult() { return 0; }
bool nRF91ModemFault(nrf_modem_fault_info *info)
{
	if (info)
	{
		*info = {0x12, 0x34};
	}
	return modemFault;
}
int nrf_modem_at_notif_handler_set(void (*handler)(const char *))
{
	notify = handler;
	return Step("notify") ? 0 : -1;
}
int nrf_modem_at_cmd(void *buffer, size_t size, const char *format, ...)
{
	va_list args;
	int result = atResult;
	assert(!inNotification);
	assert(std::strcmp(format, "%s") == 0);
	va_start(args, format);
	commands.emplace_back(va_arg(args, const char *));
	va_end(args);
	if (failInitCommand && commands.size() == failInitCommand)
	{
		result = initResult;
	}
	if (notifyDuringCommand)
	{
		inNotification = true;
		notify("+CEREG: 5\r\n");
		inNotification = false;
	}
	if (result < 0)
	{
		// A failing library call need not provide terminated response data.
		std::memset(buffer, 'X', size);
	}
	else
	{
		assert(response.size() < size);
		std::memcpy(buffer, response.c_str(), response.size() + 1);
	}
	return result;
}
void AppRun() { enteredAppRun = true; }

static void Drain()
{
	unsigned count = 0;
	while (!AppCheckStatus() || AppEvtHandlerPending())
	{
		AppEvtHandlerExec();
		assert(++count < 2000);
	}
}

static void Input(const std::string &data)
{
	UARTDev_t *uart = s_Uart;
	for (unsigned char ch : data)
	{
		assert(CFifoPutByte(uart->hRxFifo, ch));
		Drain();
	}
}

int main()
{
	std::vector<std::string> expected = {"uart"};
	std::vector<std::string> failures = {"uart", "timer", "modem", "notify"};
	size_t before;
	std::string temporary;
	UARTDev_t *uart;
#ifdef PMIC_DEV
	expected.insert(expected.end(), {"i2c", "pmic"});
	failures.insert(failures.end(), {"i2c", "pmic"});
#if PMIC_INPUT_CURRENT_MA > 0
	expected.push_back("limit");
	failures.push_back("limit");
#endif
#endif
	expected.insert(expected.end(), {"timer", "modem", "notify"});
	for (const auto &failure : failures)
	{
		calls.clear();
		failAt = failure;
		enteredAppRun = false;
		assert(LteAtClientMain() == 1);
		assert(!enteredAppRun && calls.back() == failure);
	}
	failAt.clear();
	calls.clear();
	assert(LteAtClientMain() == 0 && enteredAppRun);
	assert(calls == expected);
#ifdef MODEM_INIT_CMDS
	assert(commands.size() >= 7);
	assert(std::equal(std::begin(s_ModemInitCmds), std::end(s_ModemInitCmds), commands.end() - 7));
	assert(commands.back() == "AT+CFUN=0");
	// Both transport failures and modem ERROR responses stop before AppRun.
	for (int failure : {-1, 1})
	{
		for (size_t command = 1; command <= 7; command++)
		{
			commands.clear();
			console.clear();
			enteredAppRun = false;
			failInitCommand = command;
			initResult = failure;
			assert(LteAtClientMain() == 1 && !enteredAppRun);
			assert(commands.size() == command);
			assert(console.find("Modem board setup failed") != std::string::npos);
			assert(console.find("Modem board setup complete") == std::string::npos);
		}
		failInitCommand = 0;
	}
	atResult = 0;
	commands.clear();
	assert(LteAtClientMain() == 0 && enteredAppRun);
	assert(commands.size() == 7);
#else
	assert(commands.empty());
#endif
	commands.clear();
	console.clear();
	Input("AT\rAT+CGMR\nAT%XMONITOR\r\n\r\n \t\r");
	assert((commands == std::vector<std::string>{"AT", "AT+CGMR", "AT%XMONITOR"}));
	Input("ATX\b\rATY\x7f\n");
	assert(commands.back() == "AT" && commands[3] == "AT");
	Input("AT\"\b\r");
	assert(commands.back() == "AT");
	Input("AT%CMNG=0,42,0,\"LINE1\r\nLINE2\n\"\r\n");
	assert(commands.back() == "AT%CMNG=0,42,0,\"LINE1\nLINE2\n\"");
	Input("AT\"unfinished\x03" "AT\r");
	assert(commands.back() == "AT");
	before = commands.size();
	Input(std::string(LTE_AT_COMMAND_SIZE, 'A') + "\r");
	assert(commands.size() == before);
	Input(std::string(LTE_AT_COMMAND_SIZE - 1, 'A') + "\r");
	assert(commands.size() == before + 1 && commands.back().size() == LTE_AT_COMMAND_SIZE - 1);
	before = commands.size();
	Input(std::string("AT\0X\r", 5));
	assert(commands.size() == before);
	Input("AT\r");
	assert(commands.back() == "AT");
	response = "+CME ERROR: 10\r\n";
	atResult = 0x2000a;
	console.clear();
	Input("AT+CFUN=1\r");
	assert(console.find(response) != std::string::npos);
	response = "OK\r\n";
	atResult = -7;
	console.clear();
	before = commands.size();
	Input("AT\r");
	assert(commands.size() == before + 1 && console.find("failed -7") != std::string::npos);
	assert(console.find("XXXX") == std::string::npos);
	atResult = 0;
	notifyDuringCommand = true;
	console.clear();
	Input("AT+CEREG=5\r");
	assert(console.find("+CEREG: 5") != std::string::npos);
	notifyDuringCommand = false;
	console.clear();
	temporary = "+CESQ: 99,99,255,255,255,255\r\n";
	inNotification = true;
	notify(temporary.c_str());
	temporary.assign(temporary.size(), 'X');
	inNotification = false;
	assert(console.empty());
	Drain();
	assert(console.find("+CESQ:") != std::string::npos);
	console.clear();
	for (unsigned i = 0; i < LTE_AT_NOTIFICATION_COUNT + 2; ++i)
	{
		notify("+CEREG: 2\r\n");
	}
	notify(std::string(LTE_AT_NOTIFICATION_SIZE, 'x').c_str());
	Drain();
	assert(console.find("Notifications dropped: 3") != std::string::npos);
	// A full application queue must not strand received input.
	for (unsigned i = 0; i < 4; ++i)
	{
		assert(AppEvtHandlerQue(0, nullptr, [](uint32_t, void *) {}));
	}
	uart = s_Uart;
	assert(CFifoPutByte(uart->hRxFifo, 'A'));
	assert(!AppCheckStatus() && !s_WorkQueued);
	Drain();
	Input("T\r");
	assert(commands.back() == "AT");
	// A reported UART receive error invalidates the pending command.
	Input("AT+CFUN=");
	++uart->RxOvrErrCnt;
	before = commands.size();
	Input("1\rAT\r");
	assert(commands.size() == before + 1 && commands.back() == "AT");
	modemFault = true;
	console.clear();
	Drain();
	assert(console.find("Modem fault 0x12 at 0x34") != std::string::npos);
	before = commands.size();
	Input("AT\r");
	assert(commands.size() == before);
	return 0;
}
