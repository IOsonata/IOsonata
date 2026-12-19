#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check C6 station ownership with pinned vendor configuration readers on RV32.

Real code: station owner, frame driver, memory pools, control locks, station
notifications, CFifo, crypto adapter, OS registration and vendor configuration readers.
Crypto uses the generic software binding here; run_wifi_crypto.py checks C6 registers.
Radio commands and hardware adapter acquisition/release are observed fixtures.
This does not run the vendor radio initialization, PHY calibration or association.
"""
import argparse
import hashlib
import hmac
import json
from pathlib import Path
import struct
import subprocess
import tempfile
import wifi_wpa_build as wpa

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_RISCV, UC_MODE_RISCV32
from unicorn.riscv_const import (UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_A2,
                                UC_RISCV_REG_MSTATUS, UC_RISCV_REG_PC,
                                UC_RISCV_REG_RA, UC_RISCV_REG_SP)

ROOT = Path(__file__).resolve().parents[2]
STOP = 0x10f000
SUPPORT = r'''
#include <string.h>
#include "net/wifi.h"
#include "syslog.h"
#include "wifi_station_esp32c6.h"
#include "wifi_wpa_esp32c6.h"
// An assertion is a failed emulator run. Do not pull the hosted C++ diagnostic
// runtime (and its exception emergency pool) into this bare-metal fixture.
namespace std {
__attribute__((noreturn)) void __glibcxx_assert_fail(const char *, int, const char *, const char *) noexcept
{
	__builtin_trap();
}
}
extern "C" {
// Normally supplied by crtbegin; this harness links without startup files.
void *__dso_handle;
Esp32WifiOsi_t *g_osi_funcs_p;
uint8_t wpa_crypto_funcs[44];
int wifi_osi_funcs_register(Esp32WifiOsi_t *);
int wifi_menuconfig_init(void *);
int wpa_crypto_funcs_init(void *);
extern const char * const WIFI_EVENT;
void wifi_log(int, int, int, const char *, ...) {}
int net80211_printf(const char *, ...) { return 0; }
int puts(const char *) { return 0; }
unsigned test_steps[256];
unsigned test_count;
unsigned test_fail;
unsigned test_cleanup_fail;
unsigned test_adapter_fail;
unsigned test_logs;
unsigned test_isr;
unsigned test_live;
unsigned test_nested;
unsigned test_notify_count;
unsigned test_state_events;
unsigned test_rx_released;
unsigned test_heap;
unsigned test_crypto_calls;
unsigned test_reenter_result;
unsigned test_unsupported;
unsigned test_null_crypto;
unsigned test_fail_cal;
unsigned test_command_error;
unsigned test_command_calls;
uint8_t test_digest[64];
uint8_t test_config[152];
NetIntrfDev_t test_dev;
NetIntrfDev_t test_other;
Esp32WifiOsi_t *test_ops;
Esp32WifiCrypto_t test_crypto;
TimerCfg_t test_timer;
Esp32WifiStationCfg_t test_cfg;
Esp32WifiNetworkCfg_t test_network;
alignas(8) uint8_t test_pool_memory[32 * 256];
Esp32WifiMemPool_t test_pool = {test_pool_memory, 256, 32};
void *test_alloc;
void (*test_run)(uint32_t, void *);
uint32_t test_run_event;
void *test_run_context;
int (*test_rx)(void *, uint16_t, void *);
int (*test_tx_handler)(void *, uint16_t);
void test_step(unsigned Code) { test_steps[test_count++] = Code; }
void *_sbrk(int) { test_heap++; return (void *)-1; }
bool test_from_isr(void) { return test_isr; }
uint32_t test_cal(void) { return test_fail_cal ? 0 : 30000; }
uint32_t test_lock(void *) { return 8; }
void test_unlock(void *, uint32_t) {}
int test_crypto_a(const uint8_t *, int, int, const uint8_t *[], const int *, uint8_t *) { test_crypto_calls++; return -1; }
int test_crypto_b(const char *, const char *, unsigned, int, uint8_t *, unsigned) { test_crypto_calls++; return -1; }
int test_crypto_c(const uint8_t *, const uint8_t *, uint8_t *, int) { test_crypto_calls++; return -1; }
int test_crypto_d(const uint8_t *, const uint8_t *, size_t, uint8_t *) { test_crypto_calls++; return -1; }
uint8_t *test_crypto_e(const uint8_t *, const uint8_t *, const uint8_t *, size_t, size_t *, bool) { test_crypto_calls++; return nullptr; }
uint8_t *test_crypto_f(const uint8_t *, uint8_t *, size_t, size_t, uint8_t *, int, size_t *) { test_crypto_calls++; return nullptr; }
int test_crypto_g(const uint8_t *, size_t, const uint8_t *, size_t, const uint8_t *, size_t, uint8_t *) { test_crypto_calls++; return -1; }
int test_crypto_h(size_t, const uint8_t *[], const size_t *, uint8_t *) { test_crypto_calls++; return -1; }
int test_real_crypto(unsigned Which)
{
	Esp32WifiCrypto_t *funcs = (Esp32WifiCrypto_t *)wpa_crypto_funcs;
	uint8_t key[16] = {};
	const uint8_t *data[2] = {(const uint8_t *)"a", (const uint8_t *)"bc"};
	size_t lengths[2] = {1, 2};
	int signedLengths[2] = {1, 2};
	uint8_t frame[45] = {};
	uint8_t pn[6] = {1, 2, 3, 4, 5, 6};
	uint8_t *encrypted;
	uint8_t *plain;
	size_t len;
	size_t plainLen;
	int result;

	switch (Which) {
	case 0: return funcs->Sha256(2, data, lengths, test_digest);
	case 1: return funcs->HmacSha256((const uint8_t *)"Jefe", 4, 2, data, signedLengths, test_digest);
	case 2: return funcs->Pbkdf2Sha1("password", "salt", 4, 2, test_digest, 32);
	case 3:
		memset(test_digest, 0, 16);
		return funcs->AesEncrypt(key, key, test_digest, 16);
	case 4: return funcs->AesDecrypt(key, key, test_digest, 16);
	case 5: return funcs->Omac(key, nullptr, 0, test_digest);
	case 6: return funcs->Gmac(key, 16, key, 12, nullptr, 0, test_digest);
	case 7:
		frame[0] = 0xd0;
		memset(frame + 24, 0xdd, 8);
		memcpy(frame + 32, "Hello, Wi-Fi!", 13);
		encrypted = funcs->CcmpEncrypt(key, frame, 37, 24, pn, 2, &len);
		if (!encrypted) { return -1; }
		memcpy(test_digest, encrypted, len);
		plain = funcs->CcmpDecrypt(key, encrypted, encrypted + 24, len - 24, &plainLen, false);
		result = plain && plainLen == 13 && !memcmp(plain, frame + 32, 13) ? 0 : -1;
		if (plain) { test_ops->_free(plain); }
		test_ops->_free(encrypted);
		return result;
	}
	return -1;
}
void test_notify(int32_t, const void *, size_t, void *pContext)
{
	if (pContext != (void *)0x1234) { test_live |= 0x80000000U; }
	test_notify_count++;
	if (test_nested == 1) { test_reenter_result = Esp32WifiStationShutdown(&test_dev); }
	if (test_nested == 2) { test_reenter_result = Esp32WifiStationScan(&test_dev); }
}
int test_event(DevIntrf_t *, DEVINTRF_EVT Event, uint8_t *, int)
{
	if (Event == DEVINTRF_EVT_STATECHG) { test_state_events++; }
	return 0;
}
void test_prepare(void)
{
	test_crypto = {44, 1, test_crypto_a, test_crypto_b, test_crypto_c, test_crypto_c,
		test_crypto_d, test_crypto_e, test_crypto_f, test_crypto_g, test_crypto_h};
	test_cfg = {&test_pool, 1, &test_timer, &test_crypto, {'C', 'A', 0}, test_event, test_notify, (void *)0x1234};
	if (test_null_crypto) { test_cfg.pCrypto = nullptr; }
}
int test_init(void) { return Esp32WifiStationInit(&test_dev, &test_cfg); }
int test_stop(void) { return Esp32WifiStationShutdown(&test_dev); }
int test_other_stop(void) { return Esp32WifiStationShutdown(&test_other); }
int test_command(unsigned Which, unsigned Other)
{
	NetIntrfDev_t *dev = Other ? &test_other : &test_dev;
	uint16_t count = 0;

	switch (Which)
	{
		case 0: return Esp32WifiStationConnect(dev, &test_network);
		case 1: return Esp32WifiStationDisconnect(dev);
		case 2: return Esp32WifiStationScan(dev);
		case 3: return Esp32WifiStationScanResults(dev, nullptr, &count);
	}
	return -1;
}
void test_poweroff(void) { test_dev.DevIntrf.PowerOff(&test_dev.DevIntrf); }
int test_link(void) { return test_dev.LinkUp ? test_dev.LinkUp(&test_dev) : 0; }
int test_status(unsigned Which)
{
	Esp32WifiStationStatus_t status = Esp32WifiStationStatus();
	switch (Which) {
	case 0: return status.Stage;
	case 1: return status.Error;
	case 2: return status.CleanupError;
	case 3: return status.bReady;
	case 4: return status.bOwned;
	}
	return -999;
}
void test_drain(void)
{
	void (*run)(uint32_t, void *) = test_run;
	test_run = nullptr;
	if (run) { run(test_run_event, test_run_context); }
}
int test_post(unsigned Event)
{
	uint8_t data[48] = {};
	return test_ops->_event_post(WIFI_EVENT, Event, Event == 2 || Event == 3 ? nullptr : data,
		Event == 4 ? 48 : Event == 5 ? 41 : Event == 1 ? 8 : 0, 0);
}
void test_leave_allocation(void) { test_alloc = test_ops->_malloc(24); }
void test_release_allocation(void) { test_ops->_free(test_alloc); test_alloc = nullptr; }
int esp_wifi_init_internal(void *pCfg)
{
	int result;

	test_step(11);
	test_ops = *(Esp32WifiOsi_t **)pCfg;
	memcpy(test_config, pCfg, sizeof(test_config));
	result = wifi_osi_funcs_register(test_ops);
	if (!result) { result = wifi_menuconfig_init(pCfg); }
	if (!result) { result = wpa_crypto_funcs_init((uint8_t *)pCfg + 4); }
	if (result) { return result; }
	if (test_unsupported) { test_ops->_event_group_create(); }
	if (test_fail == 11) { return 0x104; }
	test_live |= 8;
	return 0;
}
int esp_wifi_set_storage(int Value) { test_step(12); return Value != 1 ? 0x102 : test_fail == 12 ? 0x104 : 0; }
int esp_wifi_set_mode(int Value) { test_step(13); return Value != 1 ? 0x102 : test_fail == 13 ? 0x104 : 0; }
int esp_wifi_set_country_code(const char *pCode, bool Auto) { test_step(14); return strcmp(pCode, "CA") || !Auto ? 0x102 : test_fail == 14 ? 0x104 : 0; }
int esp_wifi_set_ps(int Value) { test_step(15); return Value != 0 ? 0x102 : test_fail == 15 ? 0x104 : 0; }
int esp_wifi_start(void)
{
	test_step(16);
	if (test_fail == 16) { return 0x104; }
	test_live |= 16;
	test_post(2);
	return 0;
}
int esp_wifi_stop(void)
{
	test_step(20);
	if (test_cleanup_fail == 20) { return 0x105; }
	if (!(test_live & 16)) { return 0x3002; }
	test_live &= ~16U;
	return 0;
}
int esp_wifi_deinit_internal(void)
{
	test_step(22);
	if (test_cleanup_fail == 22) { return 0x105; }
	if (!(test_live & 8)) { return 0x3001; }
	test_live &= ~8U;
	return 0;
}
int esp_wifi_get_mac(int, uint8_t *pMac)
{
	test_step(17);
	if (test_fail == 17) { return 0x104; }
	memcpy(pMac, "\x02\x03\x04\x05\x06\x07", 6);
	return 0;
}
int esp_wifi_internal_reg_rxcb(int, int (*Cb)(void *, uint16_t, void *))
{
	if (!Cb) {
		test_step(21);
		if (test_cleanup_fail == 21) { return 0x105; }
	}
	test_rx = Cb;
	return 0;
}
void esp_wifi_internal_free_rx_buffer(void *) { test_rx_released++; }
int esp_wifi_internal_tx(int, void *pData, uint16_t Size) { return test_tx_handler ? test_tx_handler(pData, Size) : 0; }
SysLog_t *SysLogGet(void) { return nullptr; }
int SysLogPrintf(SysLog_t *, const char *, ...) { test_logs++; return 0; }
bool SystemLowFreqClockEnable(void) { test_step(5); if (test_fail == 5) { return false; } test_live |= 1; return true; }
void SystemLowFreqClockDisable(void) { test_step(26); test_live &= ~1U; }
bool WifiEvtQue(uint32_t Event, void *pContext, WifiEvtQueHandler_t Handler)
{
	if (test_run) { return false; }
	test_run = Handler;
	test_run_event = Event;
	test_run_context = pContext;
	return true;
}
}
bool Esp32WifiInterruptInit(Esp32WifiOsi_t *p)
{
	test_step(3);
	if (test_fail == 3) { return false; }
	p->_is_from_isr = test_from_isr;
	p->_wifi_int_disable = test_lock;
	p->_wifi_int_restore = test_unlock;
	test_live |= 2;
	return true;
}
void Esp32WifiInterruptShutdown(void) { test_step(25); test_live &= ~2U; }
int32_t Esp32WifiInterruptStatus(void) { return test_live & 2 ? 0 : -1; }
bool Esp32WifiSystemInit(Esp32WifiOsi_t *p) { test_step(4); p->_slowclk_cal_get = test_cal; return test_fail != 4; }
bool Esp32WifiLogInit(Esp32WifiOsi_t *) { return true; }
bool Esp32WifiEventInit(Esp32WifiOsi_t *) { test_step(6); return test_fail != 6; }
// Radio handlers are not executed by the station ownership fixture.
__attribute__((weak)) bool Esp32WifiProcess(void) { return false; }
int32_t Esp32WifiTaskCreate(void *, const char *, uint32_t, void *, uint32_t, void *, uint32_t) { return 0; }
bool Esp32WifiTimerInit(Esp32WifiOsi_t *, const TimerCfg_t *) { test_step(8); if (test_fail == 8) { return false; } test_live |= 4; return true; }
bool Esp32WifiTimerShutdown(void) { test_step(24); if (test_cleanup_fail == 24) { return false; } test_live &= ~4U; return true; }
int32_t Esp32WifiTimerStatus(void) { return test_adapter_fail ? -4 : test_live & 4 ? 0 : -1; }
bool Esp32WifiRadioInit(Esp32WifiOsi_t *) { test_step(9); return test_fail != 9; }
void Esp32WifiRadioShutdown(void) { test_step(23); }
int32_t Esp32WifiRadioStatus(void) { return 0; }
// WPA handshake/crypto/ownership are executed separately by run_wifi_wpa.py.
// Here this boundary records station startup/shutdown order and refusal paths.
int Esp32WifiWpaInit(const Esp32WifiOsi_t *p, const Esp32WifiCrypto_t *c)
{
 test_step(27);
 if (p != test_ops || !c || c->Size != 44 || test_fail == 27) { return 0x104; }
 test_live |= 128;
 return 0;
}
int Esp32WifiWpaShutdown(void)
{
 test_step(28);
 if (test_cleanup_fail == 28) { return 0x105; }
 test_live &= ~128U;
 return 0;
}
int Esp32WifiWpaStatus(void) { return 0; }
int Esp32WifiRequestConnect(const Esp32WifiNetworkCfg_t *) { test_command_calls++; return test_command_error; }
int Esp32WifiRequestDisconnect(void) { test_command_calls++; return test_command_error; }
int Esp32WifiRequestScan(void) { test_command_calls++; return test_command_error; }
int Esp32WifiRequestScanResults(Esp32WifiAccessPoint_t *, uint16_t *) { test_command_calls++; return test_command_error; }
'''
ROOTS = ('test_prepare', 'test_init', 'test_stop', 'test_other_stop', 'test_poweroff',
         'test_link', 'test_status', 'test_drain', 'test_post', 'test_leave_allocation',
         'test_release_allocation', 'test_heap', 'test_real_crypto', 'test_command')


def build(out, prefix, package, opt, extra_sources=(), extra_flags=(), extra_roots=()):
    archive = package / 'esp32c6/libnet80211.a'
    manifest = json.loads((ROOT / 'Installer/esp32_wifi_files.json').read_text())
    assert hashlib.sha256(archive.read_bytes()).hexdigest() == manifest['esp32-wifi-lib']['files']['esp32c6/libnet80211.a']['sha256']
    objects = []
    for name in ('ieee80211_api.o', 'ieee80211_ioctl.o'):
        obj = out / name
        obj.write_bytes(subprocess.check_output([prefix + 'ar', 'p', archive, name]))
        # Keep the actual OS/config readers global. Radio API sections are
        # discarded; the owner calls the observed fixtures above instead.
        syms = subprocess.check_output([prefix + 'nm', '--defined-only', '-g', obj], text=True)
        local = [line.split()[-1] for line in syms.splitlines() if line.split()[-1].startswith('esp_wifi_')]
        subprocess.run([prefix + 'objcopy', *['--localize-symbol=' + x for x in local], obj], check=True)
        objects.append(obj)
    source = out / 'support.cpp'
    source.write_text(SUPPORT)
    flags = ['-march=rv32imc_zicsr', '-mabi=ilp32', '-msmall-data-limit=0', opt,
             '-ffunction-sections', '-fdata-sections', '-DESP32C6',
             '-DuECC_ENABLE_VLI_API=1', *extra_flags, '-I' + str(ROOT / 'micro-ecc'),
             '-I' + str(ROOT / 'RISCV/include'), '-I' + str(ROOT / 'include'),
             '-I' + str(ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/include')]
    paths = [source, *[ROOT / 'RISCV/Espressif/src' / (x + '.cpp') for x in
             ('wifi_station_esp32c6', 'wifi_esp32c6', 'wifi_mem_esp32c6',
              'wifi_ctrl_esp32c6', 'wifi_notify_esp32c6', 'wifi_crypto_esp32c6')],
             *[ROOT / p for p in ('src/device.cpp', 'src/device_intrf.cpp',
                 'src/CppRuntimeOverload.cpp', 'src/crypto/crypto.cpp', 'src/crypto/crypto_default.cpp',
                 'src/crypto/crypto_aes_modes.cpp', 'src/crypto/crypto_aes_soft.cpp',
                 'src/crypto/crypto_softsha256.cpp', 'src/crypto/crypto_softsha1.cpp',
                 'src/isha1.c', 'src/crypto/crypto_softrng.cpp', 'src/crypto/crypto_uecc.cpp',
                 'src/crypto/crypto_p256.cpp', 'micro-ecc/uECC.c')],
             ROOT / 'src/cfifo.c', ROOT / 'RISCV/src/iatomic.c', *extra_sources]
    for path in paths:
        obj = out / (path.stem + '.o')
        cpp = path.suffix == '.cpp'
        extra = ['-std=gnu++23', '-fno-rtti', '-fno-exceptions'] if cpp else []
        if path.name in ('wifi_device_esp32c6.cpp', 'wifi_request_esp32c6.cpp'):
            extra += wpa.flags(package, path)
        strict = ['-Wall', '-Wextra', '-Werror'] if path.name in ('wifi_station_esp32c6.cpp', 'wifi_crypto_esp32c6.cpp') else []
        subprocess.run([prefix + ('g++' if cpp else 'gcc'), *flags, *extra, *strict,
                        '-c', path, '-o', obj], check=True)
        if path.name == 'wifi_request_esp32c6.cpp':
            # Keep the real security-value translation used by the public API.
            # Radio requests still use the observed station fixtures above.
            symbols = subprocess.check_output([prefix + 'nm', '--defined-only', '-g', obj], text=True)
            local = [line.split()[-1] for line in symbols.splitlines() if 'Esp32WifiRequest' in line]
            subprocess.run([prefix + 'objcopy', *['--localize-symbol=' + name for name in local], obj], check=True)
        objects.append(obj)
    elf = out / 'station.elf'
    result = subprocess.run([prefix + 'g++', *flags, '-nostartfiles', '-nostdlib',
        '-Wl,--gc-sections,--no-relax,-Ttext=0x10000,-Tdata=0x40810000,-e,test_prepare',
        *['-Wl,-u,' + n for n in (*ROOTS, *extra_roots)], *objects, '-Wl,--start-group',
        '-lc_nano', '-lgcc', '-lnosys', '-Wl,--end-group', '-o', elf],
        capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(result.stderr)
    dis = subprocess.check_output([prefix + 'objdump', '-d', out / 'wifi_station_esp32c6.o'], text=True)
    assert '\tcsr' not in dis  # New owner adds no interrupt masking.
    return elf


class Machine:
    def __init__(self, path):
        self.cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
        self.cpu.mem_map(0x1000, 0x110000)
        self.cpu.mem_map(0x40800000, 0x80000)
        with path.open('rb') as stream:
            elf = ELFFile(stream)
            for seg in elf.iter_segments():
                if seg['p_type'] == 'PT_LOAD':
                    self.cpu.mem_write(seg['p_vaddr'], seg.data())
            self.symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab')
                            .iter_symbols() if s.name and s['st_shndx'] != 'SHN_UNDEF'}
            array = elf.get_section_by_name('.init_array')
            constructors = array.data() if array else b''
        # ResetEntry runs static constructors before entering the application.
        for offset in range(0, len(constructors), 4):
            self.symbols['test_constructor'] = struct.unpack_from('<I', constructors, offset)[0]
            self.call('test_constructor')
        self.call('test_prepare')

    def read(self, name, size):
        return bytes(self.cpu.mem_read(self.symbols[name], size))

    def get(self, name):
        return struct.unpack('<I', self.read(name, 4))[0]

    def put(self, name, value):
        self.cpu.mem_write(self.symbols[name], struct.pack('<I', value))

    def call(self, name, *args):
        before = self.cpu.reg_read(UC_RISCV_REG_MSTATUS)
        self.cpu.reg_write(UC_RISCV_REG_SP, 0x108000)
        self.cpu.reg_write(UC_RISCV_REG_RA, STOP)
        for reg, value in zip((UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_A2), args):
            self.cpu.reg_write(reg, value)
        self.cpu.emu_start(self.symbols[name], STOP, count=1000000)
        assert self.cpu.reg_read(UC_RISCV_REG_PC) == STOP, name
        assert self.cpu.reg_read(UC_RISCV_REG_MSTATUS) == before
        assert self.get('test_heap') == 0
        assert self.get('test_crypto_calls') == 0  # No pretend authentication.
        return self.cpu.reg_read(UC_RISCV_REG_A0)

    def status(self):
        return tuple(self.call('test_status', x) for x in range(5))

    def steps(self):
        count = self.get('test_count')
        return list(struct.unpack('<' + 'I' * count, self.read('test_steps', count * 4)))


def check(elf):
    cases = 0
    m = Machine(elf)
    assert m.call('test_command', 0, 0) == 0xffffffff
    assert m.call('test_init') == 1
    m.call('test_drain')
    assert m.call('test_command', 1, 0) == 0 and m.get('test_command_calls') == 0
    assert m.call('test_command', 0, 1) == 0xffffffff
    m.put('test_isr', 1)
    assert m.call('test_command', 0, 0) == 0xffffffff
    m.put('test_isr', 0)
    m.put('test_command_error', 0x103)
    assert m.call('test_command', 0, 0) == 0x103
    m.put('test_command_error', 0)
    assert m.call('test_command', 2, 0) == 0
    assert m.call('test_command', 0, 0) == m.call('test_command', 3, 0) == 0xffffffff
    assert m.call('test_post', 1) == 0
    m.put('test_nested', 2)
    m.call('test_drain')
    assert m.get('test_reenter_result') == 0xffffffff
    assert m.call('test_command', 3, 0) == 0
    assert m.call('test_command', 0, 0) == 0
    assert m.call('test_command', 0, 0) == m.call('test_command', 2, 0) == 0xffffffff
    assert m.call('test_post', 4) == 0
    m.call('test_drain')
    assert m.call('test_link') == 1
    assert m.call('test_command', 1, 0) == 0
    assert m.call('test_command', 0, 0) == 0xffffffff
    assert m.call('test_post', 5) == 0
    m.call('test_drain')
    assert m.call('test_link') == 0
    assert m.call('test_command', 0, 0) == 0
    assert m.call('test_stop') == 1
    cases += 9
    for interrupts in (0, 8):
        m = Machine(elf)
        m.cpu.reg_write(UC_RISCV_REG_MSTATUS, interrupts)
        assert m.call('test_init') == 1
        assert m.status() == (18, 0, 0, 1, 1)
        assert m.steps() == [3, 4, 5, 6, 8, 9, 11, 27, 12, 13, 14, 15, 16, 17]
        config = m.read('test_config', 152)
        assert struct.unpack_from('<II', config, 4) == (44, 1)
        assert struct.unpack_from('<18i', config, 48) == (4, 8, 0, 4, 0, 0, 5, 0, 0, 0, 0, 0, 0, 0, 6, 0, 752, 8)
        assert config[120:132] == b'\0' * 12
        assert struct.unpack_from('<4I', config, 132) == (0, 1, 0, 0x1f2f3f4f)
        assert m.read('wpa_crypto_funcs', 44) == config[4:48]
        assert m.call('test_link') == 0
        assert m.call('test_init') == m.call('test_other_stop') == 0
        assert m.get('test_notify_count') == 0
        m.call('test_drain')
        assert m.get('test_notify_count') == 1
        m.put('test_nested', 1)
        assert m.call('test_post', 4) == 0
        m.call('test_drain')
        assert m.call('test_link') == 1 and m.get('test_reenter_result') == 0
        assert m.call('test_post', 5) == 0
        m.call('test_drain')
        assert m.call('test_link') == 0 and m.get('test_state_events') == 2
        m.call('test_poweroff')
        assert m.status()[3:] == (0, 0) and m.get('test_live') == 0
        assert m.steps()[-8:] == [20, 21, 28, 22, 24, 23, 25, 26]
        assert m.call('test_stop') == 0
        # Same stable OS table; the vendor registration function keeps it.
        for _ in range(10):
            m.put('test_count', 0)
            assert m.call('test_init') == 1
            m.call('test_drain')
            assert m.call('test_stop') == 1
        cases += 8

    for failure in (3, 4, 5, 6, 8, 9, 11, 27, 12, 13, 14, 15, 16, 17):
        m = Machine(elf)
        m.put('test_fail', failure)
        assert m.call('test_init') == 0, failure
        status = m.status()
        assert status[0] == (20 if failure == 27 else failure) and status[1] != 0 and status[2:] == (0, 0, 0), (failure, status)
        assert m.get('test_live') == 0
        assert m.get('test_logs') == 1
        assert failure in m.steps()
        m.put('test_fail', 0)
        m.call('test_drain')
        assert m.call('test_init') == 1
        m.call('test_drain')
        assert m.call('test_stop') == 1
        cases += 1

    for failure in (20, 21, 28, 22, 24):
        m = Machine(elf)
        assert m.call('test_init') == 1
        m.put('test_cleanup_fail', failure)
        assert m.call('test_stop') == 0
        status = m.status()
        assert status[1] == 0 and status[2] != 0 and status[3:] == (0, 1)
        assert m.call('test_init') == 0
        assert m.steps()[-1] == failure
        m.put('test_cleanup_fail', 0)
        assert m.call('test_stop') == 1
        assert m.get('test_live') == 0
        # Old queued STA_START must be consumed without calling the old owner.
        m.call('test_drain')
        assert m.get('test_notify_count') == 0
        cases += 1

    # The old notification remains reserved in the foreground queue. An early
    # restart must unwind without adopting it or calling the previous handler.
    m = Machine(elf)
    assert m.call('test_init') == 1
    assert m.call('test_stop') == 1
    assert m.call('test_init') == 0
    assert m.status() == (10, 0xffffffff, 0, 0, 0)
    assert m.get('test_live') == 0
    m.call('test_drain')
    assert m.get('test_notify_count') == 0
    assert m.call('test_init') == 1
    m.call('test_drain')
    assert m.call('test_stop') == 1
    cases += 1

    m = Machine(elf)
    m.put('test_fail', 16)
    m.put('test_cleanup_fail', 22)
    assert m.call('test_init') == 0
    assert m.status() == (16, 0x104, 0x105, 0, 1)
    m.put('test_cleanup_fail', 0)
    assert m.call('test_stop') == 1
    assert m.status()[1:3] == (0x104, 0)
    cases += 1

    m = Machine(elf)
    m.put('test_fail_cal', 1)
    assert m.call('test_init') == 0 and m.status()[0:2] == (5, 0xfffffffe)
    assert m.get('test_live') == 0 and 11 not in m.steps()
    cases += 1
    m = Machine(elf)
    m.put('test_null_crypto', 1)
    m.call('test_prepare')
    assert m.call('test_init') == 1 and m.status() == (18, 0, 0, 1, 1)
    assert m.read('wpa_crypto_funcs', 44) == m.read('test_config', 152)[4:48]
    from cryptography.hazmat.primitives.cmac import CMAC
    from cryptography.hazmat.primitives.ciphers import algorithms
    from cryptography.hazmat.primitives.ciphers.aead import AESCCM, AESGCM
    cmac = CMAC(algorithms.AES(bytes(16)))
    cmac.update(b'')
    expected = [hashlib.sha256(b'abc').digest(), hmac.digest(b'Jefe', b'abc', 'sha256'),
                hashlib.pbkdf2_hmac('sha1', b'password', b'salt', 2, 32),
                bytes.fromhex('66e94bd4ef8a2c3b884cfa59ca342b2e'), bytes(16), cmac.finalize(),
                AESGCM(bytes(16)).encrypt(bytes(12), b'', b'')]
    aad = b'\xd0\x40' + bytes(20)
    encrypted = AESCCM(bytes(16), tag_length=8).encrypt(b'\x10' + bytes(6) + bytes(range(1, 7)), b'Hello, Wi-Fi!', aad)
    expected.append(b'\xd0\x40' + bytes(22) + bytes.fromhex('060500a004030201') + encrypted)
    for which, value in enumerate(expected):
        assert m.call('test_real_crypto', which) == 0, which
        assert m.read('test_digest', len(value)) == value, which
    # Crypto stays live until vendor deinitialization succeeds.
    m.put('test_cleanup_fail', 22)
    assert m.call('test_stop') == 0
    assert m.call('test_real_crypto', 0) == 0
    m.put('test_cleanup_fail', 0)
    assert m.call('test_stop') == 1
    assert m.call('test_real_crypto', 0) == 0xffffffff
    assert m.read('test_digest', 32) == bytes(32)
    m.call('test_drain')
    assert m.call('test_init') == 1
    assert m.call('test_real_crypto', 0) == 0
    m.call('test_drain')
    assert m.call('test_stop') == 1
    cases += 11
    m = Machine(elf)
    m.put('test_unsupported', 1)
    assert m.call('test_init') == 0 and m.status()[0:2] == (11, (-600) & 0xffffffff)
    assert m.get('test_live') == 0 and 12 not in m.steps()
    cases += 1
    m = Machine(elf)
    m.put('test_adapter_fail', 1)
    assert m.call('test_init') == 0 and m.status()[0:2] == (11, (-304) & 0xffffffff)
    assert m.get('test_live') == 0
    cases += 1
    m = Machine(elf)
    assert m.call('test_init') == 1
    m.call('test_leave_allocation')
    assert m.call('test_stop') == 0 and m.status()[2:] == ((-7) & 0xffffffff, 0, 1)
    m.call('test_release_allocation')
    assert m.call('test_stop') == 1 and m.status()[3:] == (0, 0)
    cases += 1
    return cases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--package', type=Path, default=ROOT.parent / 'external/esp32-wifi')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='wifi-station-') as directory:
        for opt in ('-O0', '-Os'):
            elf = build(Path(directory), args.prefix, args.package, opt)
            cases = check(elf)
            print(f'ESP32-C6 station owner {opt}: {cases} startup/cleanup/configuration cases PASS')


if __name__ == '__main__':
    main()
