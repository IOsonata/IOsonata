"""Run the gateway with real IOsonata types/queues and host peripheral substitutes."""
import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[2]
tests = root / 'tests/nordic'
project = root / 'ARM/Nordic/nRF91/nRF91x1/exemples/BleLteGateway'
for filename in ('.project', '.cproject'):
    ET.parse(project / 'ioc' / filename)
settings = ET.parse(project / 'ioc/.cproject')
for configuration in settings.findall('.//cconfiguration'):
    name = configuration.find('storageModule').get('name')
    paths = [x.get('value') for option in configuration.findall('.//option')
             if option.get('valueType') == 'libPaths' for x in option.findall('listOptionValue')]
    assert any('/lib/ioc/' + name in p for p in paths), (name, paths)
    assert not any('/lib/ioc/' + ('Release' if name == 'Debug' else 'Debug') in p for p in paths)

includes = ['-I' + str(project / 'src'), '-I' + str(root / 'include'),
            '-I' + str(root / 'ARM/Nordic/nRF91/include')]
flags = [os.environ.get('CXX', 'g++'), '-std=gnu++23', '-Wall', '-Wextra', '-Werror',
         '-Wno-unused-parameter', '-Wno-missing-field-initializers', '-Wno-class-memaccess']
with tempfile.TemporaryDirectory() as temp:
    for selection, defines in (
        ('wildthing51', []), ('no-pmic', ['-DPMIC_ENABLE=0']),
        ('keep-limit', ['-DPMIC_INPUT_CURRENT_MA=0']),
        ('thingy91x', ['-DBOARD=THINGY91X']),
        ('thingy-no-pmic', ['-DBOARD=THINGY91X', '-DPMIC_ENABLE=0']),
        ('thingy-keep-limit', ['-DBOARD=THINGY91X', '-DPMIC_INPUT_CURRENT_MA=0']),
    ):
        # Syntax-check the entire example with the actual nPM1300 header as well.
        subprocess.run([*flags, '-fsyntax-only', *includes, *defines,
                        str(root / 'exemples/gateway/ble_lte_gateway.cpp')], check=True)
        for opt in ('-O0', '-O2'):
            binary = Path(temp) / (selection + opt[2:])
            subprocess.run([
                *flags, opt, '-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections',
                '-fsanitize=address,undefined', '-fno-omit-frame-pointer', '-no-pie',
                '-I' + str(tests / 'ble_lte_gateway_stubs'), *includes, *defines,
                str(tests / 'ble_lte_gateway_test.cpp'),
                *[str(root / path) for path in (
                    'src/cfifo.c', 'src/app_evt_handler.cpp', 'src/device_intrf.cpp',
                    'src/bluetooth/bt_adv.cpp', 'src/bluetooth/bt_app.cpp',
                    'src/bluetooth/bt_peer.cpp')], '-o', str(binary)
            ], check=True)
            subprocess.run([str(binary)], check=True,
                           env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})
        print('PASS BleLteGateway', selection, '(O0/O2, ASan/UBSan)')
print('PASS managed Debug/Release library paths and project XML')

