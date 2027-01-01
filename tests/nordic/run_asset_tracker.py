"""Exercise AssetTracker with real MQTT/LTE/GNSS code and host peripherals."""
import os
from pathlib import Path
import re
import subprocess
import tempfile
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[2]
tests = root / 'tests/nordic'
project = root / 'ARM/Nordic/nRF91/nRF91x1/exemples/AssetTracker'
nrfxlib = Path(os.environ.get('NRFXLIB_ROOT', root.parent / 'external/sdk-nrfxlib'))
assert (nrfxlib / 'nrf_modem/include/nrf_modem_gnss.h').is_file(), 'Set NRFXLIB_ROOT to sdk-nrfxlib'

links = ET.parse(project / 'ioc/.project')
for link in links.findall('.//linkedResources/link'):
    uri = link.findtext('locationURI')
    match = re.fullmatch(r'PARENT-(\d+)-PROJECT_LOC/(.*)', uri)
    if match:
        path = (project / 'ioc').parents[int(match[1]) - 1] / match[2]
        assert path.is_file(), path
settings = ET.parse(project / 'ioc/.cproject')
for configuration in settings.findall('.//cconfiguration'):
    name = configuration.find('storageModule').get('name')
    paths = [x.get('value') for option in configuration.findall('.//option')
             if option.get('valueType') == 'libPaths' for x in option.findall('listOptionValue')]
    assert any('/lib/ioc/' + name in p for p in paths), (name, paths)
    assert not any('/lib/ioc/' + ('Release' if name == 'Debug' else 'Debug') in p for p in paths)
    assert any('/nrf_modem/lib/cellular/nrf9120/hard-float' in p for p in paths)

includes = ['-I' + str(project / 'src'), '-I' + str(root / 'include'),
            '-I' + str(root / 'ARM/Nordic/nRF91/include'),
            '-I' + str(root / 'ARM/Nordic/include'), '-I' + str(nrfxlib / 'nrf_modem/include')]
flags = [os.environ.get('CXX', 'g++'), '-std=gnu++23', '-Wall', '-Wextra', '-Werror',
         '-Wno-unused-parameter', '-Wno-missing-field-initializers', '-Wno-class-memaccess',
         '-fno-exceptions', '-fno-rtti', '-DIRQ_PRIO_LOW=5']
sources = [str(tests / 'asset_tracker_test.cpp')] + [str(root / path) for path in (
    'src/cfifo.c', 'src/app_evt_handler.cpp', 'src/device.cpp', 'src/device_intrf.cpp', 'src/coredev/timer.cpp',
    'src/net/mqtt.cpp', 'src/lte/lte.cpp', 'src/gnss/gnss.cpp',
    'ARM/Nordic/nRF91/src/gnss_nrf91.cpp')]
scenarios = ['reports', 'fragments', 'stale', 'wrap', 'retry', 'expiry', 'timeout',
             'refused', 'tls-failure', 'fault', 'queue-full', 'gnss-retry', 'ipc-retry',
             'timer', 'lte', 'lte-off', 'trigger']
host = '-DTRACKER_HOST="tracker.example.invalid"'
ca = '-DTRACKER_TLS_CA_CERT="host-test-CA"'
with tempfile.TemporaryDirectory() as temp:
    for name, defines, cases in (
        ('default', [host], scenarios + ['i2c', 'pmic', 'limit', 'missing-ca']),
        ('no-pmic', [host, '-DPMIC_ENABLE=0'], scenarios),
        ('keep-limit', [host, '-DPMIC_INPUT_CURRENT_MA=0'], ['reports', 'pmic']),
        ('provision', [host, ca], ['provision', 'ca-write']),
        ('replace-ca', [host, ca, '-DTRACKER_TLS_REPLACE_CA=1'], ['replace']),
        ('unconfigured', [], ['unconfigured']),
        ('thingy91x', [host, '-DBOARD=THINGY91X'], scenarios + ['i2c', 'pmic', 'limit', 'missing-ca']),
        ('thingy-no-pmic', [host, '-DBOARD=THINGY91X', '-DPMIC_ENABLE=0'], ['reports', 'fault']),
        ('thingy-keep-limit', [host, '-DBOARD=THINGY91X', '-DPMIC_INPUT_CURRENT_MA=0'], ['reports']),
    ):
        # Real PMIC header, including variants omitted by the runtime substitute.
        subprocess.run([*flags, '-fsyntax-only', *includes, *defines,
                        str(root / 'exemples/asset_tracker/asset_tracker.cpp')], check=True)
        for opt in ('-O0', '-O2'):
            binary = Path(temp) / (name + opt[2:])
            subprocess.run([
                *flags, opt, '-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections',
                '-fsanitize=address,undefined', '-fno-omit-frame-pointer', '-no-pie',
                '-I' + str(tests / 'asset_tracker_stubs'), *includes, *defines,
                *sources, '-o', str(binary)
            ], check=True)
            for scenario in cases:
                subprocess.run([str(binary), scenario], check=True,
                               env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0',
                                    'UBSAN_OPTIONS': 'halt_on_error=1'})
        print('PASS AssetTracker', name, f'({len(cases)} cases, O0/O2, ASan/UBSan)', flush=True)
print('PASS managed source links, project XML and Debug/Release library selection')
