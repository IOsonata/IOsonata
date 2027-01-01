"""Host checks for the self-contained nRF91 AT example; no hardware emulation."""
import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[2]
tests = root / 'tests/nordic'
project = root / 'ARM/Nordic/nRF91/nRF91x1/exemples/LteAtClient'
for filename in ('.project', '.cproject'):
    ET.parse(project / 'ioc' / filename)
settings = ET.parse(project / 'ioc/.cproject')
for configuration in settings.findall('.//cconfiguration'):
    name = configuration.find('storageModule').get('name')
    paths = [x.get('value') for option in configuration.findall('.//option')
             if option.get('valueType') == 'libPaths' for x in option.findall('listOptionValue')]
    assert any('/lib/ioc/' + name in p for p in paths), (name, paths)
    assert not any('/lib/ioc/' + ('Release' if name == 'Debug' else 'Debug') in p for p in paths)

with tempfile.TemporaryDirectory() as temp:
    for selection, defines in (
        ('wildthing51', ['-DBOARD=WILDTHING51']),
        ('no-pmic', ['-DBOARD=WILDTHING51', '-DPMIC_ENABLE=0']),
        ('keep-limit', ['-DBOARD=WILDTHING51', '-DPMIC_INPUT_CURRENT_MA=0']),
        ('dk', []),
        ('thingy-legacy', ['-DTHINGY91X']),
        ('thingy91x', ['-DBOARD=THINGY91X']),
        ('thingy-no-pmic', ['-DBOARD=THINGY91X', '-DPMIC_ENABLE=0']),
        ('thingy-keep-limit', ['-DBOARD=THINGY91X', '-DPMIC_INPUT_CURRENT_MA=0']),
    ):
        for opt in ('-O0', '-O2'):
            binary = Path(temp) / (selection + opt[2:])
            subprocess.run([
                os.environ.get('CXX', 'g++'), '-std=gnu++17', opt,
                '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
                '-fsanitize=address,undefined', '-fno-omit-frame-pointer', '-no-pie',
                '-I' + str(tests / 'lte_at_client_stubs'),
                '-I' + str(project / 'src'), '-I' + str(root / 'include'),
                '-I' + str(root / 'ARM/Nordic/nRF91/include'), *defines,
                str(tests / 'lte_at_client_test.cpp'), str(root / 'src/cfifo.c'),
                str(root / 'src/app_evt_handler.cpp'), '-o', str(binary)
            ], check=True)
            subprocess.run([str(binary)], check=True,
                           env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})
        print('PASS LteAtClient', selection, '(O0/O2, ASan/UBSan)')
    print('PASS managed Debug/Release library paths and project XML')
