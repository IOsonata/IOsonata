#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Compare C6 foreground Wi-Fi dispatch with the pinned vendor ppTask on RV32.

Requires GNU RISC-V GCC, Python unicorn and pyelftools, and install_esp32_wifi.py.
Also execute the vendor create/post/delete path with the fixed queue and the
application event queue. Hardware handlers are observed, not emulated.
Check a C application's queue override against the same C6 implementation.
"""
import argparse
from collections import Counter, deque
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import tempfile

from elftools.elf.elffile import ELFFile
from unicorn import (Uc, UC_ARCH_RISCV, UC_MODE_RISCV32, UC_HOOK_CODE,
                     UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE)
from unicorn.riscv_const import UC_RISCV_REG_A0, UC_RISCV_REG_PC, UC_RISCV_REG_RA, UC_RISCV_REG_SP

ROOT = Path(__file__).resolve().parents[2]
SYSTIMER = 0x6000a000
HANDLERS = {
    'ppProcessTxQ': 1, 'ppProcTxDone': 1, 'ppRxPkt': 0, 'ppResortTxAMPDU': 1,
    'ppProcessRxPktHdr': 1, 'pp_timer_do_process': 1, 'lmacProcessTxTimeout': 0,
    'lmacProcessTxComplete': 0, 'lmacProcessCollisions_task': 0,
    'wdevProcessRxSucDataAll': 0, 'pm_on_beacon_rx': 4, 'pm_on_tbtt': 1,
    'pm_on_tsf_timer': 1, 'pm_on_mac_modem_beacon_miss': 1,
    'wdevProcessModemStateRxBeacon': 1, 'wifi_process_bsscolor_collision': 0,
    'bss_color_clear_collision_detection': 0, 'wifi_gpio_debug': 2,
    'pp_default_event_handler': 2, 'test_tx': 0, 'test_config': 1, 'test_timer': 1,
}
SUPPORT = r'''
#include "wifi_osi_esp32c6.h"
#include "app_evt_handler.h"
extern "C" {
void ppTask(void *);
int pp_post(uint32_t, uint32_t);
int pp_create_task(void);
int pp_delete_task(void);
int64_t test_time(void);
uint32_t config_get_wifi_task_stack_size(void);
void test_tx(void);
void test_config(void *);
void test_timer(void *);
int32_t test_give(void *);
int32_t test_receive(void *, void *, uint32_t);
int32_t test_send(void *, void *, uint32_t);
int32_t test_send_isr(void *, void *, void *);
uint32_t test_waiting(void *);
uint32_t test_lock(void *);
void test_unlock(void *, uint32_t);
void test_free_queue(void *);
void test_delete(void *p);
int32_t test_ms_ticks(uint32_t n);
void wifi_log(int, int, int, const char *, ...);
Esp32WifiOsi_t test_ops = {
    ._version = 8,
    ._wifi_int_disable = test_lock,
    ._wifi_int_restore = test_unlock,
    ._semphr_give = test_give,
    ._queue_send = test_send,
    ._queue_send_from_isr = test_send_isr,
    ._queue_recv = test_receive,
    ._queue_msg_waiting = test_waiting,
    ._task_delete = test_delete,
    ._task_ms_to_tick = test_ms_ticks,
    ._esp_timer_get_time = test_time,
    ._wifi_delete_queue = test_free_queue,
    ._magic = (int32_t)0xdeadbeaf,
};
Esp32WifiOsi_t *g_osi_funcs_p = &test_ops;
void *xphyQueue = (void *)0x1111;
void *s_wifi_queue = (void *)0x2222;
void *pp_task_hdl;
void *s_pp_task_create_sem = (void *)0x3333;
void *s_pp_task_del_sem = (void *)0x4444;
void *g_intr_lock_mux = (void *)0x5555;
void (*g_net80211_tx_func)(void) = test_tx;
void (*g_config_func)(void *) = test_config;
void (*g_timer_func)(void *) = test_timer;
uint32_t g_wifi_menuconfig[14];
uint32_t test_unrelated_count;
uint32_t test_in_wifi;
uint32_t test_completed;
uint32_t test_message[2];
int32_t test_wake;

int64_t test_time(void) { return 0; }
uint32_t config_get_wifi_task_stack_size(void) { return 3584; }
int32_t test_give(void *) { return 0; }
int32_t test_receive(void *, void *, uint32_t) { return 0; }
int32_t test_send(void *, void *, uint32_t) { return 0; }
int32_t test_send_isr(void *, void *, void *) { return 0; }
uint32_t test_waiting(void *) { return 0; }
uint32_t test_lock(void *) { return 0; }
void test_unlock(void *, uint32_t) {}
void test_free_queue(void *) {}
void test_delete(void *p) { Esp32WifiTaskDelete(p); }
int32_t test_ms_ticks(uint32_t n) { return n; }
void wifi_log(int, int, int, const char *, ...) {}
int test_create(void *entry, void *handle) {
    return Esp32WifiTaskCreate(entry, "wifi", 3584, nullptr, 23, handle, 0);
}
int test_process(void) { return Esp32WifiProcess(); }
int test_bridge_init(void) {
	test_ops._esp_timer_get_time = nullptr;
	return AppEvtHandlerInit(nullptr, 0) && Esp32WifiEventInit(&test_ops);
}
int64_t test_clock(void) { return test_ops._esp_timer_get_time(); }
void test_delay(uint32_t ticks) { test_ops._task_delay(ticks); }
void test_unrelated(uint32_t, void *) { test_unrelated_count++; }
void test_complete(void *completion) {
	test_in_wifi = test_ops._task_get_current_task() == pp_task_hdl;
	test_completed++;
	test_ops._semphr_give(completion);
}
int test_fill_app(void) {
	int i;
	for (i = 0; i < APPEVT_HANDLER_QUE_DEFAULT_SIZE; i++) {
		if (!AppEvtHandlerQue(0, nullptr, test_unrelated)) {
			break;
		}
	}
	return i;
}
int test_app_exec(void) { return AppEvtHandlerExec(); }
int test_app_pending(void) { return AppEvtHandlerPending(); }
void *test_completion_create(uint32_t max, uint32_t initial) {
	return test_ops._semphr_create(max, initial);
}
int test_completion_take(void *p, uint32_t wait) { return test_ops._semphr_take(p, wait); }
int test_completion_give(void *p) { return test_ops._semphr_give(p); }
void test_completion_delete(void *p) { test_ops._semphr_delete(p); }
void *test_caller_completion(void) { return test_ops._wifi_thread_semphr_get(); }
void *test_current(void) { return test_ops._task_get_current_task(); }
uint32_t test_count(void) { return test_ops._queue_msg_waiting(xphyQueue); }
int test_queue_irq(uint32_t id, uint32_t arg) {
	test_message[0] = id;
	test_message[1] = arg;
	test_wake = 99;
	return test_ops._queue_send_from_isr(xphyQueue, test_message, &test_wake);
}
int test_queue_receive(void) { return test_ops._queue_recv(xphyQueue, test_message, 0); }

}
'''

PUBLIC_QUEUE = r'''
// The application side includes only the portable Wi-Fi declarations.
#include "net/wifi.h"

typedef struct {
	uint32_t Id;
	void *pContext;
	WifiEvtQueHandler_t Handler;
} TestWork_t;

static TestWork_t s_Work;
static bool s_Pending;
uint32_t test_worker_refuse;
uint32_t test_public_runs;
uint32_t test_public_event;
void *test_public_context;
uint32_t test_public_value = 0xa1b2c3d4;

static void PublicHandler(uint32_t Event, void *pContext)
{
	test_public_runs++;
	test_public_event = Event;
	test_public_context = pContext;
}

int test_public_post(void)
{
	return WifiEvtQue(0x12345678, &test_public_value, PublicHandler);
}

void test_public_status(void)
{
	WifiCheckStatus();
}

#if defined(TEST_WIFI_QUEUE_OVERRIDE)
// Single-thread fixture for an application's queue. This tests deferred
// execution and retry, not RTOS scheduling or interrupt synchronization.
bool WifiEvtQue(uint32_t Event, void *pContext, WifiEvtQueHandler_t Handler)
{
	if (s_Pending || test_worker_refuse || !Handler)
	{
		return false;
	}
	s_Work.Id = Event;
	s_Work.pContext = pContext;
	s_Work.Handler = Handler;
	s_Pending = true;
	return true;
}
#endif

int test_worker_pending(void)
{
	return s_Pending;
}

int test_worker_exec(void)
{
	TestWork_t work;

	if (!s_Pending)
	{
		return 0;
	}
	work = s_Work;
	s_Pending = false;
	work.Handler(work.Id, work.pContext);
	return 1;
}
'''


def build(out, prefix, package, opt, queue_override=False, extra_support='', extra_roots=(),
          with_timers=False, with_notifications=False):
    archive = package / 'esp32c6/libpp.a'
    manifest = json.loads((ROOT / 'Installer/esp32_wifi_files.json').read_text())
    expected = manifest['esp32-wifi-lib']['files']['esp32c6/libpp.a']['sha256']
    if hashlib.sha256(archive.read_bytes()).hexdigest() != expected:
        raise SystemExit('Unexpected libpp.a. Run Installer/install_esp32_wifi.py.')
    obj = out / 'pp.o'
    obj.write_bytes(subprocess.check_output([prefix + 'ar', 'p', archive, 'pp.o']))
    nm = subprocess.check_output([prefix + 'nm', '--defined-only', obj], text=True)
    defined = {line.split()[-1] for line in nm.splitlines() if line.strip()}
    # Keep the actual ppTask and pp_post instructions. Peripheral handlers
    # already present in pp.o are intercepted at entry, before touching MMIO.
    # Imported handlers get a distinct return instruction for the same hook.
    stub = out / 'handlers.S'
    names = sorted(set(HANDLERS) - defined)
    stub.write_text('\n'.join(
        f'.section .text.{name},"ax"\n.global {name}\n{name}:\n ret'
        for name in names) + '\n')
    source = out / 'support.cpp'
    source.write_text(SUPPORT + extra_support)
    flags = ['-march=rv32imc_zicsr', '-mabi=ilp32', '-msmall-data-limit=0',
             '-ffunction-sections', '-fdata-sections', '-DESP32C6', opt,
             '-I' + str(ROOT / 'RISCV/include'),
             '-I' + str(ROOT / 'RISCV/Espressif/include'),
             '-I' + str(ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/include'),
             '-I' + str(ROOT / 'include')]
    objects = [obj]
    sources = [source, ROOT / 'RISCV/Espressif/src/wifi_evt_esp32c6.cpp',
               ROOT / 'RISCV/Espressif/src/interrupt_esp32.c',
               ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/src/Vectors_esp32c6.c',
               ROOT / 'src/app_evt_handler.cpp', ROOT / 'src/app_run.cpp',
               ROOT / 'src/net/wifi_evt.cpp', stub]
    if with_timers:
        sources.extend([ROOT / 'RISCV/Espressif/src/wifi_timer_esp32c6.cpp',
                        ROOT / 'RISCV/Espressif/src/timer_esp32.cpp'])
    if with_notifications:
        notifications = package / 'esp32c6/libnet80211.a'
        expected = manifest['esp32-wifi-lib']['files']['esp32c6/libnet80211.a']['sha256']
        if hashlib.sha256(notifications.read_bytes()).hexdigest() != expected:
            raise SystemExit('Unexpected libnet80211.a. Run Installer/install_esp32_wifi.py.')
        api = out / 'ieee80211_api.o'
        api.write_bytes(subprocess.check_output([prefix + 'ar', 'p', notifications,
                                                'ieee80211_api.o']))
        objects.append(api)
        sources.append(ROOT / 'RISCV/Espressif/src/wifi_notify_esp32c6.cpp')
    for path in sources:
        target = out / (path.stem + '.o')
        language = ['gcc', '-std=gnu17'] if path.suffix == '.c' else [
            'g++', '-std=gnu++23', '-fno-exceptions', '-fno-rtti']
        subprocess.run([prefix + language[0], *language[1:], *flags,
                        '-c', path, '-o', target], check=True)
        objects.append(target)
    fifo = out / 'cfifo.o'
    subprocess.run([prefix + 'gcc', '-std=gnu17', *flags, '-c', ROOT / 'src/cfifo.c',
                    '-o', fifo], check=True)
    objects.append(fifo)
    public = out / 'public_queue.c'
    public.write_text(PUBLIC_QUEUE)
    target = out / 'public_queue.o'
    override = ['-DTEST_WIFI_QUEUE_OVERRIDE'] if queue_override else []
    subprocess.run([prefix + 'gcc', '-std=gnu17', '-Wall', '-Wextra', '-Werror',
                    *flags, *override, '-c', public, '-o', target], check=True)
    objects.append(target)
    runtime = [subprocess.check_output([prefix + 'gcc', *flags,
               '-print-file-name=' + name], text=True).strip()
               for name in ('libc.a', 'libgcc.a')]
    elf = out / 'events.elf'
    # The processor calls real archive handlers on an MCU. For this comparison
    # each handler is intercepted. Unreachable references inside those handlers
    # need no synthetic hardware implementations; fail if execution reaches zero.
    subprocess.run([prefix + 'ld', '--gc-sections', '--no-relax',
                    '--unresolved-symbols=ignore-all', '-Ttext=0x10000', '-Tdata=0x80000',
                    '-e', 'test_create', '-u', 'ppTask', '-u', 'pp_post', '-u', 'pp_create_task',
                    '-u', 'pp_delete_task', *[v for n in ('test_process', 'test_bridge_init',
                    'test_fill_app', 'test_app_exec', 'test_app_pending', 'test_complete',
                    'test_completion_create', 'test_completion_take', 'test_completion_give',
                    'test_completion_delete', 'test_caller_completion', 'test_current',
                    'test_count', 'test_queue_irq', 'test_queue_receive', 'test_clock', 'test_delay',
                    'test_public_post', 'test_public_status', 'test_worker_exec',
                    'test_worker_pending', *extra_roots) for v in ('-u', n)],
                    *objects, '--start-group', *runtime, '--end-group',
                    '-o', elf], check=True)
    return elf


class Machine:
    def __init__(self, path, events=(), reference=False, null_callbacks=False):
        self.cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
        self.cpu.mem_map(0x1000, 0x110000)
        self.cpu.mem_map(0x200000, 0x10000)
        self.cpu.mem_write(0x10f000, bytes([0x13, 0, 0, 0]))
        with path.open('rb') as stream:
            elf = ELFFile(stream)
            for segment in elf.iter_segments():
                if segment['p_type'] == 'PT_LOAD':
                    self.cpu.mem_write(segment['p_vaddr'], segment.data())
            self.symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab')
                            .iter_symbols() if s.name and s['st_shndx'] != 'SHN_UNDEF'}
        self.queue = deque(events)
        self.reference = reference
        self.trace = []
        self.done = None
        self.inject = None
        self.handled = 0
        for name in HANDLERS:
            assert self.symbols.get(name), name
        observed = {*HANDLERS, 'wifi_log', 'test_lock', 'test_unlock', 'test_give',
                    'test_receive', 'test_send', 'test_send_isr', 'test_waiting',
                    'test_free_queue', 'test_delete'}
        self.hooks = {self.symbols[name]: name for name in observed}
        self.cpu.hook_add(UC_HOOK_CODE, self.hook)
        if null_callbacks:
            self.put('g_config_func', 0)
            self.put('g_timer_func', 0)
        counts = Counter(event for event, arg in events if event < 36 and event != 13)
        self.cpu.mem_write(self.symbols['pp_sig_cnt'], bytes(counts[i] for i in range(36)))
        if not reference:
            assert self.call('test_create', self.symbols['ppTask'], self.symbols['pp_task_hdl']) == 1
        self.trace.clear()

    def put(self, symbol, value):
        self.cpu.mem_write(self.symbols[symbol], struct.pack('<I', value))

    def get(self, symbol):
        return struct.unpack('<I', self.cpu.mem_read(self.symbols[symbol], 4))[0]

    def counter(self):
        return bytes(self.cpu.mem_read(self.symbols['pp_sig_cnt'], 36))

    def reply(self, value=0):
        self.cpu.reg_write(UC_RISCV_REG_A0, value)
        self.cpu.reg_write(UC_RISCV_REG_PC, self.cpu.reg_read(UC_RISCV_REG_RA))

    def hook(self, uc, address, size, data):
        if address == 0x10000 + 0xff000:
            self.done = 'return'
            uc.emu_stop()
            return
        name = self.hooks.get(address)
        if not name:
            return
        args = [uc.reg_read(UC_RISCV_REG_A0 + i) for i in range(5)]
        if name == 'test_receive':
            assert args[0] == 0x1111
            assert args[2] == (0xffffffff if self.reference else 0)
            if not self.queue:
                if self.reference:
                    self.done = 'empty'
                    uc.emu_stop()
                else:
                    self.reply(0)
                return
            uc.mem_write(args[1], struct.pack('<II', *self.queue.popleft()))
            self.reply(1)
        elif name in ('test_send', 'test_send_isr'):
            assert args[0] == 0x1111
            self.queue.append(struct.unpack('<II', uc.mem_read(args[1], 8)))
            if name == 'test_send_isr':
                uc.mem_write(args[2], bytes(4))
            self.reply(1)
        elif name == 'test_waiting':
            assert args[0] == 0x1111
            self.reply(len(self.queue))
        elif name == 'test_lock':
            assert args[0] == 0x5555
            self.trace.append((name,))
            self.reply(0xA5)
        elif name == 'test_unlock':
            assert args[:2] == [0x5555, 0xA5]
            self.trace.append((name,))
            self.reply()
        elif name == 'test_give':
            assert args[0] in (0x3333, 0x4444)
            if args[0] == 0x4444:
                self.trace.append((name, args[0]))
            self.reply(1)
        elif name == 'test_free_queue':
            assert args[0] == 0x2222
            self.trace.append((name, args[0]))
            self.reply()
        elif name == 'test_delete':
            assert args[0] == 0
            self.trace.append((name, args[0]))
            # Let this callback invoke the production task-delete callback.
        elif name == 'wifi_log':
            assert args[:3] == [6, 2048, 1]
            message = bytes(uc.mem_read(args[3], 16)).split(b'\0')[0]
            assert message == b'wifi assert: %d'
            self.trace.append((name, args[4]))
            self.done = 'assert'
            uc.emu_stop()
        else:
            self.trace.append((name, *args[:HANDLERS[name]]))
            if name == 'pp_default_event_handler':
                # The archive's default handler logs an assertion and never
                # returns. Stop here rather than invent a returning handler.
                self.done = 'assert'
                uc.emu_stop()
                return
            self.handled += 1
            if self.inject and self.handled == 1:
                self.queue.append(self.inject)
                event = self.inject[0]
                if event < 36 and event != 13:
                    location = self.symbols['pp_sig_cnt'] + event
                    value = bytes(uc.mem_read(location, 1))[0]
                    uc.mem_write(location, bytes([(value + 1) & 255]))
            self.reply()

    def call(self, name, *args):
        self.done = None
        self.cpu.reg_write(UC_RISCV_REG_SP, 0x20fff0)
        self.cpu.reg_write(UC_RISCV_REG_RA, 0x10000 + 0xff000)
        for index, arg in enumerate(args):
            self.cpu.reg_write(UC_RISCV_REG_A0 + index, arg)
        self.cpu.emu_start(self.symbols[name], 0, count=1000000)
        assert self.done is not None, (name, hex(self.cpu.reg_read(UC_RISCV_REG_PC)))
        return self.cpu.reg_read(UC_RISCV_REG_A0)


def compare(elf, events, null_callbacks=False, inject=None):
    reference = Machine(elf, events, reference=True, null_callbacks=null_callbacks)
    actual = Machine(elf, events, null_callbacks=null_callbacks)
    reference.inject = actual.inject = inject
    reference.call('ppTask')
    more = actual.call('test_process')
    if inject:
        assert more == 1 and list(actual.queue) == [inject]
        more = actual.call('test_process')
    assert reference.trace == actual.trace, (events, reference.trace, actual.trace)
    assert reference.counter() == actual.counter(), events
    assert reference.queue == actual.queue, events
    if actual.done != 'assert':
        assert more == 0, events
    if any(event == 15 for event, arg in events):
        assert actual.get('pp_task_hdl') == actual.get('s_wifi_queue') == 0
        trace = list(actual.trace)
        assert actual.call('test_process') == 0 and actual.trace == trace


def check(elf):
    cases = [[(event, 0x12345678)] for event in range(36)]
    cases += [[], [(36, 1)], [(0xffffffff, 2)], [(6, 1), (7, 2)],
              [(6, 1), (15, 0), (8, 2), (13, 3)],
              [(18, 0x1234), (18, 0xffffffff)], [(0, 0)] * 200]
    for events in cases:
        compare(elf, events)
    compare(elf, [(6, 1), (7, 2)], null_callbacks=True)
    compare(elf, [(5, 0)], inject=(8, 0xabcdef))
    # Use the actual archive producer: a repeated TX event coalesces until
    # dispatch releases its counter, then another post must be accepted.
    machine = Machine(elf)
    for unused in range(2):
        assert machine.call('pp_post', 1, 0) == 0
        assert machine.call('pp_post', 1, 0) == 0
        assert list(machine.queue) == [(1, 0)]
        assert machine.counter()[1] == 1
        assert machine.call('test_process') == 0
        assert machine.counter()[1] == 0 and not machine.queue
    # The task callback must not silently accept another vendor task.
    machine = Machine(elf, reference=True)
    assert machine.call('test_create', machine.symbols['ppTask'], 0) == 0
    assert machine.call('test_create', machine.symbols['test_tx'], machine.symbols['pp_task_hdl']) == 0
    assert machine.get('pp_task_hdl') == 0
    assert machine.call('test_create', machine.symbols['ppTask'], machine.symbols['pp_task_hdl']) == 1
    assert machine.call('test_create', machine.symbols['ppTask'], machine.symbols['pp_task_hdl']) == 0
    return len(cases) + 4


class QueueMachine(Machine):
    """Run the production queue/completion callbacks, CFIFO and app dispatch.

    The existing SYSTIMER counter is modeled. Vendor locks and radio handlers
    are intercepted; clock reads, queues and completion waits execute on RV32.
    """
    def __init__(self, elf):
        self.now = 0
        self.clock_step = 250
        self.snapshots = 0
        self.recapture = None
        self.logs = []
        super().__init__(elf, reference=True)
        self.cpu.mem_map(SYSTIMER, 0x1000)
        self.cpu.hook_add(UC_HOOK_MEM_READ, self.clock_read, begin=SYSTIMER, end=SYSTIMER + 0xfff)
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.clock_write, begin=SYSTIMER, end=SYSTIMER + 0xfff)
        for name in ('xphyQueue', 's_wifi_queue', 'pp_task_hdl',
                     's_pp_task_create_sem', 's_pp_task_del_sem'):
            self.put(name, 0)
        assert self.call('test_bridge_init') == 1
        assert self.call('pp_create_task') == 0
        assert self.get('pp_task_hdl') and self.get('s_wifi_queue') and self.get('xphyQueue')
        assert self.get('s_pp_task_create_sem') == 0
        assert self.call('test_count') == self.call('test_app_pending') == 0
        self.trace.clear()

    def hook(self, uc, address, size, data):
        name = self.hooks.get(address)
        if name == 'wifi_log':
            args = [uc.reg_read(UC_RISCV_REG_A0 + i) for i in range(4)]
            message = bytes(uc.mem_read(args[3], 120)).split(b'\0')[0]
            assert b'assert' not in message and b'fail' not in message, message
            self.logs.append(message)
            self.reply()
        else:
            super().hook(uc, address, size, data)

    def capture(self):
        ticks = self.now * 16
        self.cpu.mem_write(SYSTIMER + 0x40, struct.pack('<II', ticks >> 32, ticks & 0xffffffff))

    def clock_write(self, uc, access, address, size, value, data):
        # Snapshot only: no counter reset, alarm, clock or interrupt setup.
        assert address == SYSTIMER + 4 and size == 4 and value == 1 << 30
        self.now += self.clock_step
        self.snapshots += 1
        self.capture()

    def clock_read(self, uc, access, address, size, value, data):
        if address == SYSTIMER + 4:
            uc.mem_write(address, struct.pack('<I', 1 << 29))
        elif address == SYSTIMER + 0x44 and self.recapture is not None:
            # Another reader captured the counter between the two word reads.
            self.now, self.recapture = self.recapture, None
            self.capture()

    def clock(self):
        low = self.call('test_clock')
        return low | self.cpu.reg_read(UC_RISCV_REG_A0 + 1) << 32

    def drain(self):
        for unused in range(10):
            if self.call('test_app_exec') == 0:
                return
        raise AssertionError('Application work did not drain')

    def handlers(self):
        return [event for event in self.trace if event[0] in HANDLERS]


def check_queue(elf):
    machine = QueueMachine(elf)
    # pp_post must defer hardware work to the application queue. Coalescing
    # remains in the actual vendor producer, not the queue implementation.
    assert machine.call('pp_post', 1, 0) == 0
    assert machine.call('pp_post', 1, 0) == 0
    assert machine.call('test_count') == 1 and not machine.handlers()
    machine.drain()
    assert machine.handlers() == [('ppProcessTxQ', 1)]
    assert machine.call('test_count') == 0 and not any(machine.counter())

    # A refused app event must be retried by the existing AppCheckStatus path.
    machine = QueueMachine(elf)
    assert machine.call('test_fill_app') == 4
    assert machine.call('pp_post', 25, 0) == 0
    assert machine.call('test_count') == 1 and not machine.handlers()
    machine.drain()
    assert machine.get('test_unrelated_count') == 4
    assert machine.handlers() == [('wdevProcessRxSucDataAll',)]
    assert not any(machine.counter())

    # A blocking command services Wi-Fi only, even with unrelated app events
    # waiting. ioctl's task identity must distinguish dispatch from the caller.
    machine = QueueMachine(elf)
    completion = machine.call('test_caller_completion')
    assert completion and completion == machine.call('test_caller_completion')
    assert machine.call('test_current') != machine.get('pp_task_hdl')
    machine.put('g_config_func', machine.symbols['test_complete'])
    assert machine.call('test_fill_app') == 4
    assert machine.call('pp_post', 6, completion) == 0
    assert machine.call('test_completion_take', completion, 0xffffffff) == 1
    assert machine.get('test_completed') == machine.get('test_in_wifi') == 1
    assert machine.get('test_unrelated_count') == 0
    assert machine.call('test_current') != machine.get('pp_task_hdl')
    machine.drain()
    assert machine.get('test_unrelated_count') == 4
    assert machine.get('test_completed') == 1

    # Ordinary stop/start cycles exercise the archive's completion handshakes
    # and fixed storage reuse, including an app callback queued before stop.
    machine = QueueMachine(elf)
    queue = machine.get('xphyQueue')
    for cycle in range(5):
        assert machine.call('pp_post', 7, cycle) == 0
        machine.call('pp_delete_task')
        assert machine.handlers()[-1] == ('test_timer', cycle)
        assert machine.get('pp_task_hdl') == machine.get('s_wifi_queue') == 0
        assert machine.get('s_pp_task_del_sem') == 0
        assert machine.call('test_count') == 0 and not any(machine.counter())
        machine.drain()
        assert machine.call('pp_create_task') == 0
        assert machine.get('xphyQueue') == queue

    # Exercise all 200 slots and wraparound through the actual IRQ callback.
    # Read these raw queue messages directly: they did not pass through pp_post
    # and therefore must not be dispatched against its pending counters.
    machine = QueueMachine(elf)
    for cycle in range(2):
        for index in range(200):
            assert machine.call('test_queue_irq', index, index + cycle * 200) == 1
            assert machine.get('test_wake') == 0
        assert machine.call('test_count') == 200
        assert machine.call('test_queue_irq', 999, 999) == 0
        for index in range(200):
            assert machine.call('test_queue_receive') == 1
            value = struct.unpack('<II', machine.cpu.mem_read(machine.symbols['test_message'], 8))
            assert value == (index, index + cycle * 200)
        assert machine.call('test_queue_receive') == 0
    machine.drain()
    assert not machine.handlers()

    # The archive waits up to ten ticks for foreground queue publication.
    # A full queue can progress without dispatching unrelated app callbacks.
    machine = QueueMachine(elf)
    assert machine.call('test_fill_app') == 4
    for index in range(200):
        assert machine.call('pp_post', 7, index) == 0
    assert machine.call('test_count') == 200
    assert machine.call('pp_post', 6, 201) == 0
    assert machine.handlers() == [('test_timer', index) for index in range(200)]
    assert machine.get('test_unrelated_count') == 0
    machine.drain()
    assert machine.handlers()[-1] == ('test_config', 201)
    assert machine.get('test_unrelated_count') == 4 and not any(machine.counter())

    # Fixed binary completions: zero wait, finite timeout, consume-once and
    # storage reuse. No RTOS counting semaphore behavior is supplied.
    machine = QueueMachine(elf)
    assert machine.call('test_completion_create', 2, 0) == 0
    assert machine.call('test_completion_create', 1, 2) == 0
    handles = [machine.call('test_completion_create', 1, 0) for unused in range(4)]
    assert all(handles) and len(set(handles)) == 4
    assert machine.call('test_completion_create', 1, 0) == 0
    for handle in handles:
        assert machine.call('test_completion_take', handle, 0) == 0
        start = machine.now
        assert machine.call('test_completion_take', handle, 3) == 0
        assert machine.now - start >= 3000
        assert machine.call('test_completion_give', handle) == 1
        assert machine.call('test_completion_give', handle) == 0
        assert machine.call('test_completion_take', handle, 0) == 1
        assert machine.call('test_completion_take', handle, 0) == 0
        machine.call('test_completion_delete', handle)
    handle = machine.call('test_completion_create', 1, 1)
    assert handle in handles and machine.call('test_completion_take', handle, 0) == 1
    return 7


def check_clock(elf):
    machine = QueueMachine(elf)
    # The timeout-only image contains neither the scheduled adapter nor a
    # Timer driver. Timer Group registers are deliberately not mapped.
    assert not any('TimerInit' in name or 'TimerEnableTrigger' in name
                   or 'Esp32WifiTimerProcess' in name for name in machine.symbols)
    machine.clock_step = 0
    for now in (0, (1 << 28) - 1, 1 << 28, (1 << 32) + 123, (1 << 40) + 456):
        machine.now = now
        assert machine.clock() == now
    machine.now = (1 << 28) - 1
    machine.recapture = (1 << 28) + 1
    assert machine.clock() == (1 << 28) + 1

    completion = machine.call('test_completion_create', 1, 0)
    before = machine.snapshots
    assert machine.call('test_completion_take', completion, 0) == 0
    assert machine.snapshots == before
    machine.clock_step = 250
    for start in ((1 << 28) - 1000, (1 << 32) - 1000):
        machine.now = start
        assert machine.call('test_completion_take', completion, 3) == 0
        assert 3000 <= machine.now - start <= 3500
    start = machine.now
    machine.call('test_delay', 2)
    assert 2000 <= machine.now - start <= 2500
    return 4


def check_public(elf, queue_override=False):
    machine = QueueMachine(elf)
    assert machine.call('test_public_post') == 1
    assert machine.get('test_public_runs') == 0
    if queue_override:
        assert machine.call('test_app_pending') == 0
        assert machine.call('test_worker_pending') == 1
        assert machine.call('test_worker_exec') == 1
    else:
        assert machine.call('test_app_pending') == 1
        machine.drain()
    assert machine.get('test_public_runs') == 1
    assert machine.get('test_public_event') == 0x12345678
    assert machine.get('test_public_context') == machine.symbols['test_public_value']
    machine.call('test_public_status')
    return 1


def check_override(elf):
    # A C application can redirect the actual C6 radio callback. Draining the
    # default application queue must not consume work on that selected queue.
    machine = QueueMachine(elf)
    assert machine.call('pp_post', 25, 0) == 0
    assert machine.call('test_worker_pending') == 1
    assert machine.call('test_app_pending') == 0
    machine.drain()
    assert not machine.handlers() and machine.call('test_count') == 1
    assert machine.call('test_worker_exec') == 1
    assert machine.handlers() == [('wdevProcessRxSucDataAll',)]
    assert machine.call('test_count') == 0 and not any(machine.counter())

    # The selected queue may refuse work. Its owner retries through the public
    # status function, with the original radio message still retained.
    machine = QueueMachine(elf)
    machine.put('test_worker_refuse', 1)
    assert machine.call('pp_post', 7, 123) == 0
    assert machine.call('test_worker_pending') == 0
    assert machine.call('test_count') == 1
    machine.put('test_worker_refuse', 0)
    machine.call('test_public_status')
    assert machine.call('test_worker_pending') == 1 and not machine.handlers()
    assert machine.call('test_worker_exec') == 1
    assert machine.handlers() == [('test_timer', 123)]
    assert not any(machine.counter())

    # Pending application events do not block a separate Wi-Fi work queue or
    # run unexpectedly when its owner dispatches a radio callback.
    machine = QueueMachine(elf)
    assert machine.call('test_fill_app') == 4
    assert machine.call('pp_post', 6, 321) == 0
    assert machine.call('test_worker_exec') == 1
    assert machine.handlers() == [('test_config', 321)]
    assert machine.get('test_unrelated_count') == 0
    machine.drain()
    assert machine.get('test_unrelated_count') == 4
    return 3


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--package', type=Path, default=ROOT.parent / 'external/esp32-wifi')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='wifi-events-') as directory:
        for opt in ('-O0', '-Os'):
            elf = build(Path(directory), args.prefix, args.package, opt)
            count = check(elf)
            print(f'ESP32-C6 Wi-Fi events {opt}: {count} archive comparisons/checks PASS')
            count = check_queue(elf)
            print(f'ESP32-C6 Wi-Fi queue {opt}: {count} integration checks PASS')
            count = check_clock(elf)
            print(f'ESP32-C6 Wi-Fi elapsed time {opt}: {count} checks without Timer driver PASS')
            count = check_public(elf)
            print(f'Wi-Fi public C interface {opt}: {count} default queue check PASS')
            elf = build(Path(directory), args.prefix, args.package, opt, queue_override=True)
            count = check_public(elf, queue_override=True) + check_override(elf)
            print(f'Wi-Fi public C interface {opt}: {count} application queue override checks PASS')


if __name__ == '__main__':
    main()
