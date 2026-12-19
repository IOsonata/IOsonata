#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""GNU compile/link check of WifiStationDemo using managed project sources/options.

Builds the production sources needed by this example, with pinned radio archives
and external lwIP; no radio/hardware fixtures. Does not invoke Eclipse or build
unrelated optional IOsonata components.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / 'RISCV/Espressif/ESP32C/ESP32C6'
CORE = {'ResetEntry.c', 'iatomic.c', 'timer.cpp', 'timer_esp32.cpp',
        'interrupt_esp32.c', 'Vectors_esp32c6.c', 'CppRuntimeOverload.cpp',
        'uart.cpp', 'uart_esp32.cpp', 'system_esp32_uart_clock.c', 'iopincfg_esp32.c',
        'device.cpp', 'device_intrf.cpp', 'cfifo.c', 'uart_retarget.c', 'stddev.c',
        'system_clock_esp32.c', 'system_lfclock_esp32.c', 'system_esp32c6.c',
        'system_esp32_pcr.c', 'system_power_esp32.c', 'system_sleep_esp32c6.c',
        'app_evt_handler.cpp', 'app_run.cpp', 'app_wait.cpp', 'syslog.cpp',
        'phy_esp32.cpp', 'isha1.c', 'uECC.c', 'ip_lwip.cpp'}


def run(args):
    result = subprocess.run([str(x) for x in args], capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(' '.join(str(x) for x in args) + '\n' + result.stdout + result.stderr)
    return result.stdout


def links(project):
    result = {}
    for item in ET.parse(project / '.project').findall('.//link'):
        name = item.findtext('name')
        match = re.fullmatch(r'PARENT-(\d+)-PROJECT_LOC/(.+)', item.findtext('locationURI', ''))
        if match:
            result[name] = (project.parents[int(match[1]) - 1] / match[2]).resolve()
    return result


def options(project, config, name, cpp):
    candidates = [x for x in config.findall('folderInfo')
                  if not x.get('resourcePath') or name.startswith(x.get('resourcePath') + '/')]
    folder = max(candidates, key=lambda x: len(x.get('resourcePath')))
    tool = next(x for x in folder.findall('./toolChain/tool')
                if ('.cpp.compiler' if cpp else '.c.compiler') in x.get('superClass', ''))
    flags = []
    for option in tool.findall('option'):
        key = option.get('superClass', '')
        if key.endswith('.include.paths'):
            flags += ['-I' + str((project / config.get('name') / x.get('value').strip('"')).resolve())
                      for x in option.findall('listOptionValue')]
        elif key.endswith('.defs'):
            flags += ['-D' + x.get('value') for x in option.findall('listOptionValue')]
    return flags


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    manifest = json.loads((ROOT / 'Installer/esp32_wifi_files.json').read_text())
    for group in manifest.values():
        for item in group['files'].values():
            p = ROOT.parent / 'external/esp32-wifi' / item['path']
            assert hashlib.sha256(p.read_bytes()).hexdigest() == item['sha256'], p
    library = BASE / 'lib/ioc'
    example = BASE / 'exemples/WifiStationDemo/ioc'
    selected = {name: src for name, src in links(library).items()
                if src.suffix in ('.cpp', '.c', '.S') and
                (src.name in CORE or src.name.startswith(('wifi_', 'crypto_')) or
                 '/src/crypto/' in str(src) or '/external/lwip/' in str(src) or
                 '/external/esp32-wifi/' in str(src))}
    assert CORE <= {p.name for p in selected.values()}, CORE - {p.name for p in selected.values()}
    app_sources = {name: src for name, src in links(example).items() if src.suffix in ('.cpp', '.c')}
    assert len(app_sources) == 1
    lib_configs = {c.get('name'): c for c in ET.parse(library / '.cproject').findall('.//configuration')}
    for config in ET.parse(example / '.cproject').findall('.//configuration'):
        mode = config.get('name')
        out = args.output.resolve() / mode
        out.mkdir(parents=True, exist_ok=True)
        flags = ['-march=rv32imc_zicsr', '-mabi=ilp32', '-O0' if mode == 'Debug' else '-Os',
                 '-ffunction-sections', '-fdata-sections', '-fsigned-char']
        objects = []
        for index, (name, source) in enumerate(selected.items()):
            cpp = source.suffix == '.cpp'
            obj = out / f'{index}-{source.name}.o'
            run([args.prefix + ('g++' if cpp else 'gcc'), *flags,
                 *(['-std=gnu++20', '-fno-rtti', '-fno-exceptions'] if cpp else ['-std=c17']),
                 *options(library, lib_configs[mode], name, cpp), '-c', source, '-o', obj])
            objects.append(obj)
        archive = out / 'libIOsonata_ESP32C6.a'
        run([args.prefix + 'ar', 'rcs', archive, *objects])
        name, source = next(iter(app_sources.items()))
        linker = next(x for x in config.findall('.//tool')
                      if x.get('superClass', '').endswith('.cpp.linker'))
        scripts, paths, libs, other = [], [], [], []
        for option in linker.findall('option'):
            key = option.get('superClass', '')
            values = [x.get('value').strip('"') for x in option.findall('listOptionValue')]
            if key.endswith('.scriptfile'):
                scripts = [a for v in values for a in ('-T', (example / mode / v).resolve())]
            elif key.endswith('.paths'):
                paths = ['-L' + str((example / mode / v).resolve()) for v in values if '/lib/ioc/' not in v]
            elif key.endswith('.libs'):
                libs = ['-l' + v for v in values]
            elif key.endswith('.other'):
                other = option.get('value', '').split()
        assert linker.get('commandLinePattern', '').endswith('-Wl,--end-group')
        for configured in (False, True):
            test_config = out / 'configured'
            test_config.mkdir(exist_ok=True)
            text = (example.parent / 'src/wifi_config.h').read_text()
            text = text.replace('#define WIFI_DEMO_SSID ""', '#define WIFI_DEMO_SSID "IOsonata-test-only"')
            text = text.replace('#define WIFI_DEMO_PASSWORD ""', '#define WIFI_DEMO_PASSWORD "not-a-real-password"')
            (test_config / 'wifi_config.h').write_text(text)
            obj = out / ('configured.o' if configured else 'wifi_station_demo.o')
            run([args.prefix + 'g++', *flags, '-std=gnu++20', '-fno-rtti', '-fno-exceptions',
                 *(['-I' + str(test_config)] if configured else []),
                 *options(example, config, name, True), '-c', source, '-o', obj])
            elf = out / ('WifiStationDemoConfigured.elf' if configured else 'WifiStationDemo.elf')
            run([args.prefix + 'g++', *flags, obj, '-L' + str(out), *paths,
                 '-L' + str(ROOT / 'RISCV/ldscript'), *scripts, *other,
                 '-Wl,--gc-sections,-Map=' + str(elf.with_suffix('.map')),
                 '--specs=nano.specs', '--specs=nosys.specs', *libs, '-Wl,--end-group', '-o', elf])
            symbols = run([args.prefix + 'nm', '-C', elf])
            assert re.search(r'^42000008 T ResetEntry$', symbols, re.M), 'Direct Boot entry'
            required = ['WifiInit', 'IpInit', 'UARTInit', 'TimerInit']
            if configured:
                required.append('WifiConnect')
            for symbol in required:
                assert re.search(r' T ' + symbol + r'$', symbols, re.M), symbol
            run([args.prefix + 'objcopy', '-O', 'binary', elf, elf.with_suffix('.bin')])
            assert elf.with_suffix('.bin').read_bytes()[:8] == bytes.fromhex('1d04dbae1d04dbae')
            print(mode, 'configured' if configured else 'scan-only', len(objects),
                  'production source files; complete example link PASS', flush=True)
            print(run([args.prefix + 'size', elf]).strip(), flush=True)



if __name__ == '__main__':
    main()
