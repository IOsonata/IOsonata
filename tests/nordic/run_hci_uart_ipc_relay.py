#!/usr/bin/env python3
"""Run the real relay and generic transports with host UART/USB controllers."""
from pathlib import Path
import os
import subprocess
import sys
import tempfile
import re
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
SOURCES = [
    'tests/nordic/hci_uart_ipc_relay_test.cpp',
    'src/bluetooth/bt_hci_h4.cpp', 'src/ipc/ipc_intrf.cpp',
    'src/usb/usb.cpp', 'src/usb/usb_intrf.cpp', 'src/usb/usbd_epalloc.cpp',
    'src/usb/usbd_cdc.cpp', 'src/usb/usbd_cdc_desc.cpp',
    'src/app_evt_handler.cpp', 'src/device_intrf.cpp', 'src/cfifo.c',
]

project = ROOT / 'ARM/Nordic/nRF53/nRF5340_App/exemples/HciUartIpcRelay/ioc'
for link in ET.parse(project / '.project').findall('linkedResources/link'):
    uri = link.findtext('locationURI')
    if uri == 'virtual:/virtual':
        continue
    match = re.fullmatch(r'PARENT-(\d+)-PROJECT_LOC/(.+)', uri)
    assert match, uri
    assert (project.parents[int(match[1]) - 1] / match[2]).is_file(), uri
for config in ET.parse(project / '.cproject').findall('.//configuration'):
    name = config.get('name')
    if name not in ['Debug', 'Release']:
        continue
    for option in config.findall('.//option'):
        if option.get('valueType') == 'libPaths':
            paths = [value.get('value') for value in option.findall('listOptionValue')]
            assert paths == [f'"../../../../lib/ioc/{name}"'], paths
library = ET.parse(ROOT / 'ARM/Nordic/nRF53/nRF5340_App/lib/ioc/.project')
links = [link.findtext('locationURI') for link in library.findall('linkedResources/link')]
for source in ['usb_ctrlr_nrf52.cpp', 'usb_ctrlr_nrf52_iso.cpp',
               'usb_ctrlr_nrf53_vbus.cpp', 'usb.cpp', 'usbd_cdc.cpp',
               'usbd_cdc_desc.cpp', 'usb_intrf.cpp', 'usbd_epalloc.cpp']:
    assert sum(uri.endswith('/' + source) for uri in links) == 1, source
assert not any(uri.endswith('/usb_ctrlr_nrf52_vbus.cpp') for uri in links)
print('PASS: managed relay source links, matching Debug/Release libraries and USB source ownership')

with tempfile.TemporaryDirectory() as directory:
    for opt in ['-O0', '-O2']:
        target = Path(directory) / 'relay_test'
        command = [os.environ.get('CXX', 'g++'), '-std=gnu++23', opt, '-g',
                   '-Wall', '-Wextra', '-Wno-missing-field-initializers',
                   '-ffunction-sections', '-fdata-sections',
                   '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                   '-DIRQ_PRIO_LOW=5']
        for inc in ['include', 'tests/usb/hostport', 'tests/usb/demo_hostport',
                    'tests/dfu/hostport']:
            command += ['-I', str(ROOT / inc)]
        command += [str(ROOT / source) for source in SOURCES]
        command += ['-Wl,-dead_strip' if sys.platform == 'darwin' else
                    '-Wl,--gc-sections', '-o', str(target)]
        subprocess.run(command, check=True)
        subprocess.run([str(target)], check=True)
        print(f'{opt}: PASS', flush=True)
