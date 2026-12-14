#!/usr/bin/env python3
"""Check the BLE security demo UART console with split input and two peers."""
import os
from pathlib import Path
import subprocess
import tempfile
from extract_bt_app_init import extract_function

root = Path(__file__).resolve().parents[3]
source = (root / 'exemples/bluetooth/ble_security_demo.cpp').read_text()
code = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#define BLE_SECURITY_UART_CONFIRM
#define BT_DEV_CONN_MAX 2
#define PACKET_SIZE 20
#define BT_GAP_SEC_LEVEL_NONE 0
#define BT_GAP_SEC_FLAG_BONDED 1
#define SysLogPrintf(ctx, ...) printf(__VA_ARGS__)
struct BtConnSec_t { unsigned Level, Flags; };
static unsigned links, sent, queued;
static bool s_BleReady, s_SkipLf, s_bUartRxPending, s_PairAwaiting, notify;
static unsigned s_PairDecision;
static int s_RestoredBonds = -1, s_UartRxBuffLen, g_UartChars[1];
static uint8_t s_UartRxBuff[PACKET_SIZE];
static const char *input;
static bool BtConnected() { return links != 0; }
static bool isBtGattCharNotifyEnabled(int *) { return notify; }
static int BtSmpBondCount() { return 2; }
static int BtSmpBondSlotCount() { return 8; }
static unsigned BtPeerGetConnectedHandles(uint16_t *h, unsigned n) {
	assert(n >= links);
	for (unsigned i = 0; i < links; ++i) h[i] = i;
	return links;
}
static bool BtGapConnSecGet(uint16_t h, BtConnSec_t *sec) {
	*sec = h ? BtConnSec_t{0,0} : BtConnSec_t{3,1};
	return true;
}
static void UartRxQue() { ++queued; }
static bool BtAppNotify(int *, uint8_t *data, int len) {
	assert(len == 6 && !memcmp(data, "status", 6));
	++sent;
	return true;
}
static struct {
	int Rx(uint8_t *dst, size_t size) {
		size_t n = strlen(input);
		assert(n <= size);
		memcpy(dst, input, n);
		return n;
	}
} g_Uart;
'''
code += extract_function(source, r'^static void SecurityStats\(') + '\n'
code += extract_function(source, r'^void UartRxChedHandler\(uint32_t Evt, void \*pCtx\)$')
code += r'''
static void Feed(const char *s) {
	input = s;
	UartRxChedHandler(0, nullptr);
}
int main() {
	Feed("stats\r\n");
	s_BleReady = true;
	s_RestoredBonds = 1;
	Feed("s"); Feed(""); Feed("tats\n");
	links = 2;
	Feed("ignored");
	notify = true;
	Feed("stat"); Feed("s\r"); Feed("\n");
	Feed("sta"); Feed("tus");
	assert(sent == 1 && queued == 1);
	s_PairAwaiting = true;
	Feed("stats\r");
	assert(!s_PairDecision);
	Feed("n");
	assert(s_PairDecision == 2 && sent == 1);
}
'''
with tempfile.TemporaryDirectory() as work:
    binary = Path(work) / 'console'
    subprocess.run([os.getenv('CXX', 'g++'), '-std=c++17', '-x', 'c++', '-',
                    '-o', str(binary)], input=code, text=True, check=True)
    output = subprocess.check_output([binary], text=True)
    assert 'init=failed links=0' in output and 'mount not confirmed' in output
    assert 'init=ok links=0' in output and 'init=ok links=2' in output
    assert output.count('restored=1 current=2 slots=8') == 2
    assert 'Link 0: encrypted=1 bonded=1' in output
    assert 'Link 1: encrypted=0 bonded=0' in output
    print('PASS BLE security UART stats, pairing and payload')
