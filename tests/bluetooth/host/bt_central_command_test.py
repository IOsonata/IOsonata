#!/usr/bin/env python3
"""Exercise split console commands through the production central RX handler."""
import os
from pathlib import Path
import subprocess
import tempfile
from extract_bt_app_init import extract_function

ROOT = Path(__file__).resolve().parents[3]
source = (ROOT / 'exemples/bluetooth/uart_ble_central.cpp').read_text()
code = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <cstdarg>
#include <cstdio>
#include "cfifo.h"
#ifndef BLE_SC_METHOD
#define BLE_SC_METHOD 0
#endif
#define BLE_SC_NONE 0
#define CENTRAL_PRBS_CHECK 1
#define PACKET_SIZE 128
#define BT_ATT_HANDLE_INVALID 0xffff
static uint32_t s_WriteBytes;
static uint32_t s_WriteRetries;
static uint16_t s_RxCccd = BT_ATT_HANDLE_INVALID;
enum { CCCD_IDLE, CCCD_SENT, CCCD_ACK, CCCD_ERROR, CCCD_REFUSED };
static volatile unsigned s_CccdState = CCCD_IDLE;

enum DEVINTRF_EVT
{
	DEVINTRF_EVT_RX_TIMEOUT,
	DEVINTRF_EVT_RX_DATA,
	DEVINTRF_EVT_TX_READY,
	DEVINTRF_EVT_STATECHG
};

struct DevIntrf_t {} intrf;
static unsigned flushes;
static int SysLogDevIntrfEvent(DevIntrf_t *dev, DEVINTRF_EVT evt, uint8_t *, int)
{
	assert(dev == &intrf && evt == DEVINTRF_EVT_TX_READY);
	++flushes;
	return 0;
}

struct BtDevice_t
{
	struct
	{
		uint16_t MaxMtu;
	} Conn;
} peer;

struct
{
	struct
	{
		uint16_t Hdl;
	} Conn;
} g_ConnectedDev;

static bool s_bUartRxPending;
static int g_UartRxExtBuffLen;
static uint8_t g_UartRxExtBuff[256];
static hCFifo_t g_UartRx2BleFifo;
static unsigned g_DropCnt;
static unsigned rxQueued;
static unsigned txQueued;
static unsigned bleReports;
static unsigned streamReports;
static unsigned s_BleToUartReceived;
static unsigned s_BleToUartAccepted;
static unsigned s_BleToUartDropped;
static unsigned s_BleNotifications;
static unsigned s_BleFirstRxMs;
static unsigned s_BlePrbsBreaks;
static uint16_t s_BleNotifyMinLen;
static uint16_t s_BleNotifyMaxLen;

struct
{
	const char *input = "";

	int Rx(uint8_t *data, int capacity)
	{
		int count = strlen(input);

		assert(count <= capacity);
		memcpy(data, input, count);
		input = "";
		return count;
	}


	void Tx(uint8_t *, int) {}
} g_Uart;

static unsigned oobReports;
static int BtSmpOobLocalDataGen(void *, uint8_t *r, uint8_t *c)
{
	for (unsigned i = 0; i < 16; i++)
	{
		r[i] = i;
		c[i] = i + 16;
	}
	return 0;
}

static void *SysLogGet() { return nullptr; }
static void SysLogPrintf(void *, const char *format, ...)
{
	va_list args;
	char buffer[160];
	int length;

	va_start(args, format);
	length = vsnprintf(buffer, sizeof(buffer), format, args);
	va_end(args);
	assert(length >= 0 && length < int(sizeof(buffer)));

	if (strstr(buffer, "oob peer "))
	{
		assert(strstr(buffer, "oob peer 000102030405060708090A0B0C0D0E0F"
			"101112131415161718191A1B1C1D1E1F\r\n"));
		++oobReports;
	}
	if (strstr(format, "BLE:"))
	{
		assert(strstr(buffer, "prbs_breaks=4294967295\r\n"));
		++bleReports;
	}
	if (strstr(format, "Stream:"))
	{
		assert(strstr(buffer, "uart_refused=4294967295\r\n"));
		++streamReports;
	}
}

static unsigned DisableInterrupt()
{
	return 0;
}

static void EnableInterrupt(unsigned)
{
}

static bool BtGapReadPhy(uint16_t, uint8_t *tx, uint8_t *rx)
{
	*tx = 2;
	*rx = 2;
	return true;
}

static unsigned BtGattMsTick()
{
	return 0;
}

static BtDevice_t *BtPeerFindByHdl(uint16_t)
{
	return &peer;
}

static bool UartBleSecTryCommand(const uint8_t *, int)
{
	return false;
}

static bool UartBleOobTryCommand(const uint8_t *, int)
{
	return false;
}

static void BleTxQue()
{
	++txQueued;
}

static void UartRxQue()
{
	++rxQueued;
}

#if BLE_SC_METHOD != BLE_SC_NONE
static unsigned attempts;
static unsigned deletions;
static uint8_t saved[6] = {1, 2, 3, 4, 5, 6};
#define BT_CONN_HDL_INVALID 0xffff
#define BT_SMP_PASSKEY_INVALID 0xffffffff
static bool s_StreamActive;
static uint16_t g_BleTxCharHdl;
static uint16_t g_BleRxCharHdl;
static void BtAppScan() {}
static void BtSmpNumericComparisonReply(uint16_t, bool) { assert(false); }
static void BtSmpPasskeyReply(uint16_t, uint32_t) { assert(false); }

static int BtSmpBondSlotCount()
{
	return 8;
}

static bool BtSmpBondPeerGet(int slot, uint8_t *type, uint8_t *addr)
{
	assert(slot >= 0 && slot < 8);
	if (slot != 2 || deletions)
	{
		return false;
	}
	*type = 1;
	memcpy(addr, saved, sizeof(saved));
	return true;
}

static bool BtSmpBondDeleteSlot(int slot, uint8_t type, const uint8_t *addr)
{
	++attempts;
	assert(slot == 2 && type == 1);
	if (memcmp(addr, saved, sizeof(saved)))
	{
		return false;
	}
	++deletions;
	return true;
}
'''
start = source.index('enum { PAIR_INPUT_NONE')
code += source[start:source.index('#endif', start)]
code += extract_function(source, r'^static bool PairInputPoll\(') + '\n'
code += extract_function(source, r'^void BtAppEvtDisconnected\(') + '\n'
code += extract_function(source, r'^static bool BondPrintPeer\(') + '\n'
code += extract_function(source, r'^static int BondDeleteInput\(') + '\n#endif\n'
for signature in [r'^static void UartBleOobPrintLocal\(',
                  r'^void BtAppEvtWriteCompleted\(', r'^static void UartBlePrintStats\(',
                  r'^void UartRxSchedHandler\([^;]+\)(?=\n\{)',
                  r'^int nRFUartEvthandler\([^;]+\)(?=\n\{)']:
    code += extract_function(source, signature) + '\n'
code += r'''
static void Receive(const char *input)
{
	g_Uart.input = input;
	UartRxSchedHandler(0, nullptr);
}

int main()
{
	alignas(8) uint8_t mem[CFIFO_MEMSIZE(512)];
	const char *command = "stats\n";
	const char *p;
	char prefix[6];
	unsigned split;

	UartBleOobPrintLocal();
	assert(oobReports == 1);
	nRFUartEvthandler(&intrf, DEVINTRF_EVT_TX_READY, nullptr, 0);
	assert(flushes == 1 && !rxQueued);
	s_CccdState = CCCD_SENT;
	BtAppEvtWriteCompleted(1, true);
	assert(s_CccdState == CCCD_SENT);
	BtAppEvtWriteCompleted(0, false);
	assert(s_CccdState == CCCD_ERROR);
	s_CccdState = CCCD_SENT;
	BtAppEvtWriteCompleted(0, true);
	assert(s_CccdState == CCCD_ACK);
	s_WriteBytes = UINT32_MAX;
	s_WriteRetries = UINT32_MAX;
	s_BleNotifications = UINT32_MAX;
	s_BleToUartReceived = UINT32_MAX;
	s_BleToUartAccepted = UINT32_MAX;
	s_BleToUartDropped = UINT32_MAX;
	s_BlePrbsBreaks = UINT32_MAX;
	s_BleNotifyMinLen = UINT16_MAX;
	s_BleNotifyMaxLen = UINT16_MAX;
	s_BleFirstRxMs = 1;
	peer.Conn.MaxMtu = UINT16_MAX;

	g_UartRx2BleFifo = CFifoInit(mem, sizeof(mem), 1, true);
	// Every split of the command, with an empty read between fragments.
	for (split = 1; split <= 5; ++split)
	{
		memset(prefix, 0, sizeof(prefix));
		memcpy(prefix, command, split);
		g_Uart.input = prefix;
		UartRxSchedHandler(0, nullptr);
		UartRxSchedHandler(0, nullptr);
		assert(g_UartRxExtBuffLen == int(split));
		assert(CFifoUsed(g_UartRx2BleFifo) == 0 && txQueued == 0);
		assert(rxQueued == split - 1); // Partial command must not spin in main.
		nRFUartEvthandler(&intrf, DEVINTRF_EVT_RX_DATA, nullptr, 0);
		assert(rxQueued == split); // Further RX must wake the partial command.
		g_Uart.input = command + split;
		UartRxSchedHandler(0, nullptr);
		assert(g_UartRxExtBuffLen == 0);
		assert(bleReports == split && streamReports == split);
	}
	// A prefix that turns out to be ordinary payload is still forwarded.
	g_Uart.input = "st";
	UartRxSchedHandler(0, nullptr);
	g_Uart.input = "uff\n";
	UartRxSchedHandler(0, nullptr);
	assert(CFifoUsed(g_UartRx2BleFifo) == 6 && txQueued == 1);
	for (p = "stuff\n"; *p; ++p)
	{
		assert(*CFifoGet(g_UartRx2BleFifo) == *p);
	}
#if BLE_SC_METHOD != BLE_SC_NONE
	Receive("\035s2\r\n\033");
	Receive("\035s1\r");
	Receive("\035s9999999999999999999999\r");
	Receive("\035s2\033");
	Receive("\0352");
	Receive("\035s2\r");
	s_PairConnHdl = 4;
	s_PairInput = PAIR_INPUT_NUMERIC;
	Receive("");
	BtAppEvtDisconnected(4);
	assert(s_PairInput == PAIR_INPUT_NONE);
	s_PairConnHdl = 4;
	s_PairInput = PAIR_INPUT_PASSKEY;
	s_PairDigits = 2;
	s_PairPasskey = 42;
	BtAppEvtDisconnected(4);
	assert(s_PairInput == PAIR_INPUT_NONE && !s_PairDigits && !s_PairPasskey);
	assert(s_BondInput == BOND_IDLE && attempts == 0);
	Receive("\035s2\r");
	saved[0]++;
	Receive("d");
	assert(attempts == 1 && deletions == 0);
	Receive("\035");
	Receive("s");
	Receive("2");
	Receive("\r");
	Receive("\n");
	assert(attempts == 1 && s_BondInput == BOND_CONFIRM);
	Receive("d");
	assert(attempts == 2 && deletions == 1);
	Receive("\035");
	assert(s_BondInput == BOND_IDLE && CFifoUsed(g_UartRx2BleFifo) == 0);
	Receive("data\n");
	assert(CFifoUsed(g_UartRx2BleFifo) == 5);
#else
	Receive("\035s2\rd\n");
	assert(CFifoUsed(g_UartRx2BleFifo) == 6);
#endif
}
'''
with tempfile.TemporaryDirectory(prefix='central-command-') as temp:
    cpp = Path(temp) / 'test.cpp'
    cpp.write_text(code)
    binary = Path(temp) / 'test'
    for method in [0, 2]:
        subprocess.run([os.environ.get('CXX', 'g++'), '-std=gnu++17', '-O2', f'-DBLE_SC_METHOD={method}',
                        '-Wall', '-Wextra', '-fsanitize=undefined',
                        '-fno-sanitize-recover=all', '-I' + str(ROOT / 'include'),
                        str(cpp), str(ROOT / 'src/cfifo.c'), '-o', str(binary)], check=True)
        subprocess.run([str(binary)], check=True)
print('PASS central split stats command, RX wakeup, payload and selective bond deletion')
