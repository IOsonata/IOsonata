#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Check the complete C6 station software block without running GitHub Actions.

Runs the native association/WPA/IP integration, existing component checks,
MQTT/CoAP client protocol and recovery checks, then the real firmware compile/link check.
Saves each command's output and a JSON result list. Requires external/esp32-ble (install_esp32_ble.py) and lwIP beside IOsonata,
GCC/G++, a RISC-V GCC, pyelftools, Unicorn and cryptography.
These checks do not invoke Eclipse or establish board/radio timing results.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
RV32 = ('native', 'system', 'logging', 'phy')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--jobs', type=int, default=2)
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('--jobs must be positive')
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    environment = dict(os.environ)
    # LeakSanitizer cannot run in a ptraced executor. Keep ASan and UBSan on.
    options = [item for item in environment.get('ASAN_OPTIONS', '').split(':')
               if item and not item.startswith('detect_leaks=')]
    environment['ASAN_OPTIONS'] = ':'.join([*options, 'detect_leaks=0'])
    commands = [(name, [sys.executable, str(ROOT / f'tests/esp32/run_wifi_{name}.py'),
                        '--prefix', args.prefix]) for name in RV32]
    commands.append(('packet_format', [sys.executable, str(ROOT / 'tests/esp32/test_wifi_mac_packet_format.py'), '--sanitize']))
    commands += [(name, [sys.executable, str(ROOT / path)]) for name, path in (
        ('frames', 'tests/esp32/run_wifi.py'),
        ('device', 'tests/esp32/run_wifi_device.py'),
        ('rng_radio', 'tests/esp32/run_rng_radio.py'),
        ('ip_packets', 'tests/net/run.py'),
        ('application_setup', 'tests/esp32/run_wifi_demo.py'))]
    commands.append(('protocol_examples', [sys.executable, str(ROOT / 'tests/net/run_net_clients.py'),
                                           '--target', 'esp32c6']))
    commands.append(('firmware', [sys.executable, str(ROOT / 'tests/esp32/build_wifi_station.py'),
                                  '--prefix', args.prefix, '--output', str(out / 'firmware'),
                                  '--examples', 'WifiStationDemo', 'MqttDemo', 'MqttTlsDemo',
                                  'CoapDemo', 'WifiHttpServer']))
    commands.append(('native_tls_example', [sys.executable, str(ROOT / 'tests/net/run_native_tls_demo.py')]))

    def run(item):
        name, command = item
        log = out / (name + '.log')
        print('RUN', name, flush=True)
        with log.open('w') as stream:
            result = subprocess.run(command, cwd=ROOT, env=environment, text=True,
                                    stdout=stream, stderr=subprocess.STDOUT)
        print('PASS' if result.returncode == 0 else 'FAIL', name, flush=True)
        return {'check': name, 'command': command, 'exit_code': result.returncode, 'log': str(log)}

    results = []
    with ThreadPoolExecutor(max_workers=args.jobs) as executor:
        futures = [executor.submit(run, item) for item in commands]
        for future in as_completed(futures):
            results.append(future.result())
    results.sort(key=lambda item: item['check'])
    (out / 'results.json').write_text(json.dumps(results, indent=2) + '\n')
    failures = [item for item in results if item['exit_code']]
    for item in failures:
        print('\n' + item['check'] + ': ' + item['log'])
        print('\n'.join(Path(item['log']).read_text().splitlines()[-20:]))
    print(f'{len(results) - len(failures)}/{len(results)} checks passed; logs: {out}', flush=True)
    return bool(failures)


if __name__ == '__main__':
    sys.exit(main())
