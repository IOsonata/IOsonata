#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Run pinned C6 wifi_event_post through production notification/app queues.

Uses run_wifi_events' RV32 radio model: actual archive posting and foreground
queue code, intercepted peripheral handlers. This does not start an RF radio.
"""
import argparse
from pathlib import Path
import struct
import tempfile
import xml.etree.ElementTree as ET

from unicorn.riscv_const import UC_RISCV_REG_A0, UC_RISCV_REG_MSTATUS
from run_wifi_events import ROOT, QueueMachine, build

SIZES = {0: 0, 1: 8, 2: 0, 3: 0, 4: 48, 5: 41, 6: 8,
         18: 4, 21: 0, 43: 16, 46: 4}
SUPPORT = r'''
extern "C" {
extern const char * const WIFI_EVENT;
int wifi_event_post(int32_t, void *, size_t);
uint32_t test_notify_isr;
uint32_t test_notify_count;
uint32_t test_notify_mode;
uint32_t test_notify_nested;
uint32_t test_notify_shutdown_result;
uint8_t test_notify_payload[64];
struct NotifyRecord {
	int32_t Event;
	uint32_t Size;
	uintptr_t Context;
	uint8_t Data[48];
};
NotifyRecord test_notifications[32];

bool NotifyIsr(void) { return test_notify_isr != 0; }

void NotifyHandler(int32_t Event, const void *pData, size_t Size, void *pContext)
{
	NotifyRecord *record = &test_notifications[test_notify_count++];
	record->Event = Event;
	record->Size = Size;
	record->Context = (uintptr_t)pContext;
	for (unsigned i = 0; i < Size; i++) {
		record->Data[i] = ((const uint8_t *)pData)[i];
	}
	if (test_notify_mode == 1) {
		test_notify_mode = 0;
		test_notify_nested = Esp32WifiNotifyProcess();
		test_notify_shutdown_result = Esp32WifiNotifyShutdown();
		wifi_event_post(ESP32_WIFI_EVT_SCAN_DONE, test_notify_payload, 8);
	}
}

int test_notify_init(uintptr_t Context)
{
	test_ops._is_from_isr = NotifyIsr;
	return Esp32WifiNotifyInit(&test_ops, NotifyHandler, (void *)Context);
}
int test_notify_status(void) { return Esp32WifiNotifyStatus(); }
int test_notify_process(void) { return Esp32WifiNotifyProcess(); }
int test_notify_shutdown(void) { return Esp32WifiNotifyShutdown(); }
int test_notify_post(int32_t Event, size_t Size)
{
	return wifi_event_post(Event, Size ? test_notify_payload : nullptr, Size);
}
int test_notify_raw(uint32_t Kind, int32_t Event, size_t Size, uint32_t Wait)
{
	return test_ops._event_post(Kind == 1 ? "foreign" : WIFI_EVENT, Event,
		Kind == 2 ? nullptr : test_notify_payload, Size, Wait);
}
void test_notify_in_radio(void *pCompletion)
{
	wifi_event_post(ESP32_WIFI_EVT_CONNECTED, test_notify_payload, 48);
	test_ops._semphr_give(pCompletion);
}
}
'''
ROOTS = ('test_notify_init', 'test_notify_status', 'test_notify_process',
         'test_notify_shutdown', 'test_notify_post', 'test_notify_raw',
         'test_notify_in_radio')


class NotifyMachine(QueueMachine):
    def __init__(self, elf):
        super().__init__(elf)
        assert self.call('test_notify_status') == 0xffffffff
        before = bytes(self.cpu.mem_read(self.symbols['test_ops'], 512))
        assert self.call('test_notify_init', 0x12345678) == 1
        after = bytes(self.cpu.mem_read(self.symbols['test_ops'], 512))
        changed = set(range(28, 32)) | set(range(180, 184))
        assert all(a == b for i, (a, b) in enumerate(zip(before, after)) if i not in changed)
        assert self.call('test_notify_init', 99) == 0
        assert self.call('test_notify_status') == 0
        self.snapshots = 0

    def hook(self, uc, address, size, data):
        if self.hooks.get(address) == 'wifi_log':
            # wifi_event_post reports a refused notification through wifi_log.
            # Observe that path too; no formatting or peripheral work is run.
            self.logs.append(uc.reg_read(UC_RISCV_REG_A0))
            self.reply()
        else:
            super().hook(uc, address, size, data)

    def payload(self, data):
        self.cpu.mem_write(self.symbols['test_notify_payload'], data)

    def records(self):
        count = self.get('test_notify_count')
        rows = []
        for index in range(count):
            raw = bytes(self.cpu.mem_read(self.symbols['test_notifications'] + index * 60, 60))
            event, size, context = struct.unpack('<III', raw[:12])
            rows.append((event, size, context, raw[12:12 + size]))
        return rows

    def post(self, event, data=b''):
        self.payload(data or b'\x00')
        return self.call('test_notify_post', event, len(data))


def check(elf):
    cases = 0
    # The archive loads WIFI_EVENT and forwards its arguments through offset
    # 180 in the real OS table. Overwrite the caller buffer before delivery.
    for interrupts in (0, 8):
        m = NotifyMachine(elf)
        m.cpu.reg_write(UC_RISCV_REG_MSTATUS, interrupts)
        expected = []
        for event, size in SIZES.items():
            data = bytes((i + event) & 255 for i in range(size))
            assert m.post(event, data) == 0
            m.payload(b'\xee' * 64)
            assert m.get('test_notify_count') == len(expected)
            m.drain()
            expected.append((event, size, 0x12345678, data))
            assert m.records() == expected
            assert m.cpu.reg_read(UC_RISCV_REG_MSTATUS) == interrupts
        assert m.snapshots == 0
        cases += len(SIZES)

    # Existing AppCheckStatus -> WifiCheckStatus retries without losing data.
    m = NotifyMachine(elf)
    assert m.call('test_fill_app') == 4
    assert m.post(4, b'c' * 48) == 0
    assert m.post(5, b'd' * 41) == 0
    assert m.get('test_notify_count') == m.get('test_unrelated_count') == 0
    m.drain()
    assert [row[0] for row in m.records()] == [4, 5]
    assert m.get('test_unrelated_count') == 4
    cases += 1

    # A command wait processes radio work but must not call station observers
    # from inside the vendor command. Only the later app dispatch delivers it.
    m = NotifyMachine(elf)
    completion = m.call('test_caller_completion')
    m.put('g_config_func', m.symbols['test_notify_in_radio'])
    m.payload(b'n' * 48)
    assert m.call('pp_post', 6, completion) == 0
    assert m.call('test_completion_take', completion, 0xffffffff) == 1
    assert m.get('test_notify_count') == 0
    m.drain()
    assert m.records() == [(4, 48, 0x12345678, b'n' * 48)]
    cases += 1

    # Fixed storage exhaustion reports failure immediately for every wait.
    # Accepted records retain FIFO order; no handler runs to make room.
    for wait in (0, 5, 0xffffffff):
        m = NotifyMachine(elf)
        for index in range(8):
            assert m.post(1, bytes([index]) * 8) == 0
        assert m.call('test_notify_raw', 0, 1, 8, wait) == 0x101
        assert m.call('test_notify_status') == 0xfffffffd
        assert m.get('test_notify_count') == 0 and m.snapshots == 0
        m.drain()
        assert [row[3] for row in m.records()] == [bytes([i]) * 8 for i in range(8)]
        assert m.post(2) == 0
        m.drain()
        assert m.call('test_notify_status') == 0xfffffffd
        cases += 1

    for kind, event, size, isr, error in ((1, 2, 0, 0, 0x102),
            (2, 4, 48, 0, 0x102), (0, 4, 47, 0, 0x102),
            (0, 4, 49, 0, 0x102), (0, 2, 1, 0, 0x102),
            (0, 2, 0, 1, 0x102), (0, 17, 32, 0, 0x106),
            (0, 12, 0, 0, 0x106), (0, 0xffffffff, 0, 0, 0x106)):
        m = NotifyMachine(elf)
        m.put('test_notify_isr', isr)
        assert m.call('test_notify_raw', kind, event, size, 0xffffffff) == error
        m.put('test_notify_isr', 0)
        m.drain()
        assert not m.records() and m.snapshots == 0
        assert m.call('test_notify_status') == (0xfffffffc if error == 0x106 else 0xfffffffe)
        cases += 1

    # A callback may post more work; this processing call remains bounded and
    # refuses recursive processing/shutdown. The local payload stays owned.
    m = NotifyMachine(elf)
    m.put('test_notify_mode', 1)
    assert m.post(4, b'a' * 48) == 0
    m.payload(b'b' * 8)
    assert m.call('test_notify_process') == 1
    assert m.get('test_notify_count') == 1
    assert m.get('test_notify_nested') == m.get('test_notify_shutdown_result') == 0
    m.drain()
    assert m.records() == [(4, 48, 0x12345678, b'a' * 48), (1, 8, 0x12345678, b'b' * 8)]
    cases += 1

    # Stop clears retained data/context. An already queued callback must drain
    # before rebind; it cannot deliver old data to the next station session.
    m = NotifyMachine(elf)
    assert m.post(4, b'x' * 48) == 0
    assert m.call('test_notify_shutdown') == 1
    assert m.call('test_notify_post', 2, 0) == 0x103
    assert m.call('test_notify_init', 0xaabbccdd) == 0
    m.drain()
    assert not m.records()
    assert m.call('test_notify_init', 0xaabbccdd) == 1
    assert m.post(2) == 0
    m.drain()
    assert m.records() == [(2, 0, 0xaabbccdd, b'')]
    assert m.call('test_notify_status') == 0
    cases += 1
    return cases


def check_override(elf):
    m = NotifyMachine(elf)
    m.put('test_worker_refuse', 1)
    assert m.post(1, b'q' * 8) == 0
    assert m.call('test_worker_pending') == m.call('test_app_pending') == 0
    m.put('test_worker_refuse', 0)
    m.call('test_public_status')
    assert m.call('test_worker_pending') == 1
    m.drain()
    assert not m.records()
    assert m.call('test_worker_exec') == 1
    assert m.records() == [(1, 8, 0x12345678, b'q' * 8)]
    return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--package', type=Path, default=ROOT.parent / 'external/esp32-wifi')
    args = parser.parse_args()
    project = ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/ioc/.project'
    names = [link.findtext('name') for link in ET.parse(project).findall('linkedResources/link')]
    assert names.count('src/net/wifi_notify_esp32c6.cpp') == 1
    with tempfile.TemporaryDirectory(prefix='wifi-notifications-') as directory:
        for opt in ('-O0', '-Os'):
            elf = build(Path(directory), args.prefix, args.package, opt,
                        extra_support=SUPPORT, extra_roots=ROOTS, with_notifications=True)
            count = check(elf)
            elf = build(Path(directory), args.prefix, args.package, opt, queue_override=True,
                        extra_support=SUPPORT, extra_roots=ROOTS, with_notifications=True)
            count += check_override(elf)
            print(f'C6 station notifications {opt}: {count} archive/queue/lifetime checks PASS')


if __name__ == '__main__':
    main()
