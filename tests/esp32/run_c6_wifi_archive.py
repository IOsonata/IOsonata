#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check the ESP32-C6 station archive boundary with an RV32 relocatable link."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import wifi_wpa_build as wpa

ROOT = Path(__file__).resolve().parents[2]
CONTROL = ('esp_wifi_init_internal', 'esp_wifi_set_mode', 'esp_wifi_start',
           'esp_wifi_scan_start', 'esp_wifi_set_config', 'esp_wifi_connect_internal',
           'esp_wifi_disconnect_internal', 'esp_wifi_stop', 'esp_wifi_deinit_internal')
FRAME = ('esp_wifi_get_mac', 'esp_wifi_internal_reg_rxcb',
         'esp_wifi_internal_free_rx_buffer', 'esp_wifi_internal_tx')


def symbols(nm, obj):
    lines = subprocess.check_output([nm, '-g', obj], text=True).splitlines()
    return {line.split()[-1]: line.split()[-2] for line in lines if line.strip()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--package', type=Path, default=ROOT.parent / 'external/esp32-wifi')
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--zig', action='store_true', help='use Python ziglang and ELF nm for the link check')
    args = parser.parse_args()
    manifest = json.loads((ROOT / 'Installer/esp32_wifi_files.json').read_text())
    libraries = []
    scripts = []
    for group in manifest.values():
        for item in group['files'].values():
            path = (args.package / item['path']).resolve()
            if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != item['sha256']:
                sys.exit(f'Missing or changed {path}. Run Installer/install_esp32_wifi.py first.')
            if path.suffix == '.a':
                libraries.append(path)
            elif path.suffix == '.ld':
                scripts.extend(['-T', path])

    cc = [args.prefix + 'gcc']
    cxx = [args.prefix + 'g++']
    ld = [args.prefix + 'ld']
    nm = args.prefix + 'nm'
    flags = ['-march=rv32imc_zicsr', '-mabi=ilp32']
    if args.zig:
        zig = [sys.executable, '-m', 'ziglang']
        cc, cxx, ld = [zig + [tool] for tool in ('cc', 'c++', 'ld.lld')]
        nm = 'nm'
        flags = ['-target', 'riscv32-linux-musl', '-mcpu=generic_rv32+m+c+zicsr',
                 '-fno-pic', '-fno-pie', '-D_LIBCPP_HAS_NO_THREADS']
    flags.extend(['-DESP32C6', '-Iinclude', '-IRISCV/include', '-IRISCV/Espressif/include',
                  '-IRISCV/Espressif/ESP32C/ESP32C6/lib/include',
                  '-Imicro-ecc', '-DuECC_ENABLE_VLI_API=1',
                  '-ffunction-sections', '-fdata-sections', '-Os'])
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp)
        objects = []
        for src in ('RISCV/Espressif/src/wifi_esp32c6.cpp', 'src/cfifo.c',
                    'RISCV/Espressif/src/system_esp32_pcr.c', 'RISCV/Espressif/src/phy_esp32.cpp',
                    'RISCV/Espressif/src/wifi_evt_esp32c6.cpp',
                    'src/app_evt_handler.cpp', 'src/app_run.cpp', 'src/net/wifi_evt.cpp',
                    'RISCV/Espressif/src/wifi_mem_esp32c6.cpp',
                    'RISCV/Espressif/src/wifi_irq_esp32c6.cpp',
                    'RISCV/Espressif/src/interrupt_esp32.c',
                    'RISCV/Espressif/ESP32C/ESP32C6/lib/src/Vectors_esp32c6.c',
                    'RISCV/Espressif/src/wifi_timer_esp32c6.cpp',
                    'RISCV/Espressif/src/timer_esp32.cpp',
                    'RISCV/Espressif/src/wifi_sys_esp32c6.cpp',
                    'RISCV/Espressif/src/wifi_phy_esp32c6.cpp',
                    'RISCV/Espressif/src/system_clock_esp32.c',
                    'RISCV/Espressif/src/wifi_notify_esp32c6.cpp',
                    'RISCV/Espressif/src/wifi_ctrl_esp32c6.cpp',
                    'RISCV/Espressif/src/wifi_reg_esp32c6.cpp',
                    'RISCV/Espressif/src/wifi_log_esp32c6.cpp',
                    'src/syslog.cpp', 'src/device_intrf.cpp', 'RISCV/src/iatomic.c',
                    'RISCV/Espressif/src/wifi_station_esp32c6.cpp',
                    'RISCV/Espressif/src/system_lfclock_esp32.c',
                    'RISCV/Espressif/src/wifi_crypto_esp32c6.cpp',
                    'RISCV/Espressif/src/crypto_esp32.cpp',
                    'RISCV/Espressif/src/crypto_rng_esp32c6.cpp',
                    'src/device.cpp', 'src/crypto/crypto.cpp',
                    'src/crypto/crypto_aes_modes.cpp', 'src/crypto/crypto_aes_soft.cpp',
                    'src/crypto/crypto_softsha256.cpp', 'src/crypto/crypto_softsha1.cpp',
                    'src/isha1.c', 'src/crypto/crypto_softrng.cpp',
                    'src/crypto/crypto_uecc.cpp', 'src/crypto/crypto_p256.cpp',
                    'micro-ecc/uECC.c', 'src/CppRuntimeOverload.cpp'):
            obj = out / (Path(src).stem + '.o')
            compiler = cxx + ['-std=gnu++23', '-fno-exceptions', '-fno-rtti'] if src.endswith('.cpp') else cc
            subprocess.run([*compiler, *flags, '-c', src, '-o', obj], cwd=ROOT, check=True)
            objects.append(obj)
        for index, source in enumerate(wpa.sources(args.package.resolve())):
            obj = out / f'wpa-{index}.o'
            compiler = cc + ['-std=c17'] if source.suffix == '.c' else cxx + ['-std=gnu++23', '-fno-exceptions', '-fno-rtti']
            subprocess.run([*compiler, *wpa.flags(args.package.resolve(), source), *flags, '-c', source, '-o', obj], cwd=ROOT, check=True)
            objects.append(obj)
        if 'rtc_clk_xtal_freq_get' in symbols(nm, objects[2]):
            sys.exit('The PHY callback must not be provided by the core clock driver')
        if symbols(nm, objects[3]).get('rtc_clk_xtal_freq_get') != 'T':
            sys.exit('Missing shared PHY callback')
        frame = symbols(nm, objects[0])
        if any(frame.get(name) != 'U' for name in FRAME):
            sys.exit('Frame driver no longer imports the expected station functions')
        events = symbols(nm, objects[4])
        memory = symbols(nm, objects[8])
        interrupts = symbols(nm, objects[9])
        timers = symbols(nm, objects[12])
        system = symbols(nm, objects[14])
        radio = symbols(nm, objects[15])
        notify = symbols(nm, objects[17])
        control = symbols(nm, objects[18])
        logging = symbols(nm, objects[20])
        station = symbols(nm, objects[24])
        crypto = symbols(nm, objects[26])
        wpa_tables = [symbols(nm, obj) for obj in objects[-len(wpa.ADAPTERS):]]
        roots = [name for table in (frame, events, memory, interrupts, timers, system, radio, notify, control, logging, station, crypto, *wpa_tables)
                 for name, kind in table.items() if kind == 'T']
        if not roots:
            sys.exit('Missing frame driver entry points')
        keep = [arg for name in (*roots, *CONTROL) for arg in ('-u', name)]
        result = out / 'station.o'
        subprocess.run([*ld, '-r', '--gc-sections', *keep, *objects, '--start-group',
                        *libraries, '--end-group', *scripts, '-o', result], check=True)
        linked = symbols(nm, result)
        for name in (*roots, *CONTROL, *FRAME, 'rtc_clk_xtal_freq_get',
                     'Esp32C3SetCpuIrqHandler', 'Esp32C3ClearCpuIrqHandler',
                     'Esp32C3ClearSourceIrqHandler'):
            if linked.get(name) != 'T':
                sys.exit(f'Missing code for {name}')
        # This relocatable link intentionally leaves the C/C++ startup runtime to the
        # application link, including destructor registration and the DSO marker.
        runtime = {'memcpy', 'memcmp', 'memset', 'strlen', 'strnlen', 'atexit', '__cxa_atexit',
                   '__dso_handle', '__udivdi3', '__umoddi3', '__divdi3', '__moddi3'}
        for table in (events, memory, interrupts, timers, system, radio, notify, control, logging, station, crypto, *wpa_tables):
            for name, kind in table.items():
                if kind == 'U' and name not in runtime and linked.get(name, 'U') == 'U':
                    sys.exit(f'Missing Wi-Fi callback function or state: {name}')
        for name in ('regdomain_table', 'regulatory_data'):
            if linked.get(name) != 'R':
                sys.exit(f'Missing read-only regulatory table: {name}')
        for name in ('s_wifi_queue', 'g_osi_funcs_p', 'pp_task_hdl'):
            if linked.get(name) != 'A':
                sys.exit(f'Missing ROM data address for {name}')
        print('ESP32-C6 station archive and ROM symbol checks PASS (partial link only)')
        print('Remaining imports:', ' '.join(sorted(k for k, v in linked.items() if v == 'U')))


if __name__ == '__main__':
    main()
