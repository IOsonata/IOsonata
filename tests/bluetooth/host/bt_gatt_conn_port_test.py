#!/usr/bin/env python3
"""Exercise unmodified Nordic write dispatch and long-write assembly on a host.

Vendor event records are test inputs. The dispatch and assembly functions are
extracted from each production port; this does not replace SDK or radio tests.
"""
from pathlib import Path
import os
import subprocess
import tempfile
from extract_bt_app_init import extract_function

ROOT = Path(__file__).resolve().parents[3]
PORTS = (
    ('nRF52', 'ARM/Nordic/nRF52/src/bt_gatt_nrf52.cpp'),
    ('nRF54 BM', 'ARM/Nordic/nRF54/src/bt_gatt_bm.cpp'),
)
HEAD = r'''
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "bluetooth/bt_gatt.h"
#include "bluetooth/bt_peer.h"
#define CHECK(x) do { if (!(x)) { std::printf("FAIL %d: %s\n", __LINE__, #x); std::abort(); } } while (0)
#define DEBUG_PRINTF(...) ((void)0)
#define NRF_SD_BLE_API_VERSION 7
#define BLE_GAP_EVT_DISCONNECTED 1
#define BLE_GATTS_EVT_WRITE 2
#define BLE_GATTS_EVT_RW_AUTHORIZE_REQUEST 3
#define BLE_GATTS_EVT_HVN_TX_COMPLETE 4
#define BLE_GATTS_OP_EXEC_WRITE_REQ_NOW 5
struct ble_gatts_evt_write_t {
	uint16_t handle;
	uint8_t op;
	uint16_t offset;
	uint16_t len;
	uint8_t data[64];
};
struct ble_evt_t {
	struct { uint16_t evt_id; } header;
	struct {
		struct { uint16_t conn_handle; } gap_evt;
		struct {
			uint16_t conn_handle;
			struct { ble_gatts_evt_write_t write; } params;
		} gatts_evt;
	} evt;
};
static BtDevice_t s_Peers[2];
static uint8_t s_Queues[2][64];
static BtGattChar_t s_Char;
static BtGattSrvc_t s_Service;
static unsigned s_Writes;
static unsigned s_LegacyWrites;
static uint16_t s_ConnHdl;
static int s_Offset;
static int s_Len;
static uint8_t s_Data[64];
static uint16_t s_CccdConn;
static uint16_t s_ClearConn;
BtDevice_t *BtPeerFindByHdl(uint16_t ConnHdl)
{
	for (int i = 0; i < 2; i++)
	{
		if (s_Peers[i].Conn.Hdl == ConnHdl)
		{
			return &s_Peers[i];
		}
	}
	return nullptr;
}
bool BtGattCccdSet(uint16_t ConnHdl, uint16_t Hdl, uint16_t Value)
{
	CHECK(Hdl == s_Char.CccdHdl && Value == 1);
	s_CccdConn = ConnHdl;
	return true;
}
void BtGattCccdClear(uint16_t ConnHdl) { s_ClearConn = ConnHdl; }
static void WriteConn(uint16_t ConnHdl, BtChar_t *pChar, uint8_t *pData,
		int Offset, int Len)
{
	CHECK(pChar == &s_Char && Len <= (int)sizeof(s_Data));
	s_Writes++;
	s_ConnHdl = ConnHdl;
	s_Offset = Offset;
	s_Len = Len;
	memcpy(s_Data, pData, Len);
}
static void WriteLegacy(BtChar_t *pChar, uint8_t *pData, int Offset, int Len)
{
	s_LegacyWrites++;
	WriteConn(BT_CONN_HDL_INVALID, pChar, pData, Offset, Len);
}
'''
TEST = r'''
static void Queue(int PeerIdx, uint8_t First)
{
	GATLWRHDR first = {s_Char.ValHdl, 3, 2};
	GATLWRHDR second = {s_Char.ValHdl, 5, 2};
	uint8_t *pQueue = s_Queues[PeerIdx];

	memset(pQueue, 0, sizeof(s_Queues[PeerIdx]));
	memcpy(pQueue, &first, sizeof(first));
	pQueue[sizeof(first)] = First;
	pQueue[sizeof(first) + 1] = First + 1;
	memcpy(pQueue + sizeof(first) + 2, &second, sizeof(second));
	pQueue[2 * sizeof(first) + 2] = First + 2;
	pQueue[2 * sizeof(first) + 3] = First + 3;
}

int main()
{
	ble_evt_t event = {};
	int mode;
	int peer;
	unsigned before;
	uint16_t expected;

	s_Service.NbChar = 1;
	s_Service.pCharArray = &s_Char;
	s_Char.ValHdl = 0x10;
	s_Char.CccdHdl = 0x11;
	for (peer = 0; peer < 2; peer++)
	{
		s_Peers[peer].Conn.Hdl = peer == 0 ? 0x21 : 0x42;
		s_Peers[peer].Conn.pLongWrBuff = s_Queues[peer];
		s_Peers[peer].Conn.LongWrBuffSize = sizeof(s_Queues[peer]);
	}
	for (mode = 0; mode < 4; mode++)
	{
		s_Writes = 0;
		s_LegacyWrites = 0;
		s_Char.WrConnCB = mode < 2 ? WriteConn : nullptr;
		s_Char.WrCB = mode == 1 || mode == 2 ? WriteLegacy : nullptr;
		event.header.evt_id = BLE_GATTS_EVT_WRITE;
		event.evt.gatts_evt.params.write = {};
		event.evt.gatts_evt.params.write.handle = s_Char.ValHdl;
		event.evt.gatts_evt.params.write.offset = 2;
		event.evt.gatts_evt.params.write.len = 1;
		for (peer = 0; peer < 2; peer++)
		{
			event.evt.gatts_evt.conn_handle = s_Peers[peer].Conn.Hdl;
			event.evt.gatts_evt.params.write.data[0] = 10 + peer;
			BtGattSrvcEvtHandler(&s_Service, 0, &event);
			if (mode != 3)
			{
				expected = mode == 2 ? BT_CONN_HDL_INVALID : s_Peers[peer].Conn.Hdl;
				CHECK(s_ConnHdl == expected && s_Offset == 2 && s_Len == 1);
				CHECK(s_Data[0] == 10 + peer);
			}
		}
		CHECK(s_Writes == (mode == 3 ? 0U : 2U));
		CHECK(s_LegacyWrites == (mode == 2 ? 2U : 0U));
		Queue(0, 20);
		Queue(1, 30);
		event.evt.gatts_evt.params.write.op = BLE_GATTS_OP_EXEC_WRITE_REQ_NOW;
		for (peer = 1; peer >= 0; peer--)
		{
			event.evt.gatts_evt.conn_handle = s_Peers[peer].Conn.Hdl;
			BtGattSrvcEvtHandler(&s_Service, 0, &event);
			if (mode != 3)
			{
				expected = mode == 2 ? BT_CONN_HDL_INVALID : s_Peers[peer].Conn.Hdl;
				CHECK(s_ConnHdl == expected && s_Offset == 3 && s_Len == 4);
				CHECK(s_Data[0] == 20 + peer * 10 && s_Data[3] == 23 + peer * 10);
			}
		}
		CHECK(s_Writes == (mode == 3 ? 0U : 4U));
		CHECK(s_LegacyWrites == (mode == 2 ? 4U : 0U));
		before = s_Writes;
		event.evt.gatts_evt.conn_handle = 0x99;
		BtGattSrvcEvtHandler(&s_Service, 0, &event);
		CHECK(s_Writes == before);
	}
	event.evt.gatts_evt.params.write = {};
	event.evt.gatts_evt.params.write.handle = s_Char.CccdHdl;
	event.evt.gatts_evt.params.write.len = 2;
	event.evt.gatts_evt.params.write.data[0] = 1;
	event.evt.gatts_evt.conn_handle = 0x42;
	BtGattSrvcEvtHandler(&s_Service, 0, &event);
	CHECK(s_CccdConn == 0x42);
	event.header.evt_id = BLE_GAP_EVT_DISCONNECTED;
	event.evt.gap_evt.conn_handle = 0x21;
	BtGattSrvcEvtHandler(&s_Service, 0, &event);
	CHECK(s_ClearConn == 0x21);
}
'''

for name, relative in PORTS:
    source = (ROOT / relative).read_text()
    first = source.index('#pragma pack(push, 1)')
    last = source.index('static bool BtGatt', first)
    code = HEAD + source[first:last]
    if name == 'nRF52':
        code += extract_function(source, r'^static void LongWrReverse\(') + '\n'
    code += extract_function(source, r'^static bool GatherLongWrBuff\(') + '\n'
    code += extract_function(source, r'^void BtGattSrvcEvtHandler\(') + '\n'
    code += TEST
    with tempfile.TemporaryDirectory(prefix='gatt-conn-port-') as temporary:
        path = Path(temporary)
        cpp = path / 'test.cpp'
        executable = path / 'test'
        cpp.write_text(code)
        for mode, flags in (('Debug', ['-O0', '-DDEBUG']), ('Release', ['-Os', '-DNDEBUG'])):
            subprocess.run([os.environ.get('CXX', 'g++'), '-std=gnu++17', *flags,
                '-fsanitize=undefined', '-fno-sanitize-recover=all',
                '-I' + str(ROOT / 'include'), str(cpp), '-o', str(executable)], check=True)
            subprocess.run([str(executable)], check=True)
            print(name + ' ' + mode + ': connection write callbacks PASS')
