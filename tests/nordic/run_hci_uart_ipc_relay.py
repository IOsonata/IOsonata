#!/usr/bin/env python3
"""Check the relay with unchanged sources from a sibling HciController checkout."""
from pathlib import Path
import os
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
HCI = Path(os.environ.get('HCI_CONTROLLER_ROOT', ROOT.parent / 'HciController')).resolve()
PROJECT = ROOT / 'ARM/Nordic/nRF53/nRF5340_App/exemples/HciUartIpcRelay/ioc'
HCI_SOURCES = [
    'hci_controller.cpp', 'hci_h4.cpp', 'hci_intrf_transport.cpp',
    'hci_host_uart.cpp', 'hci_host_usb.cpp', 'hci_taktos.cpp',
    'hci_trace.cpp', 'usb_descriptors.c',
]
SOURCES = [
    'tests/nordic/hci_uart_ipc_relay_test.cpp',
    'src/bluetooth/bt_hci_h4.cpp', 'src/bluetooth/bt_hci_ipc.cpp',
    'src/bluetooth/bt_hci_usb.cpp', 'src/ipc/ipc_intrf.cpp',
    'src/usb/usb.cpp', 'src/usb/usb_intrf.cpp', 'src/usb/usbd_epalloc.cpp',
    'src/usb/usbd_cdc.cpp', 'src/usb/usbd_cdc_desc.cpp', 'src/usb/usb_iso.cpp',
    'src/syslog.cpp', 'src/device_intrf.cpp', 'src/cfifo.c',
]

assert (HCI / 'src/hci_host_usb.cpp').is_file(), 'Set HCI_CONTROLLER_ROOT to HciController'
links = ET.parse(PROJECT / '.project').findall('linkedResources/link')
for link in links:
    uri = link.findtext('locationURI')
    if uri == 'virtual:/virtual':
        continue
    match = re.fullmatch(r'PARENT-(\d+)-PROJECT_LOC/(.+)', uri)
    assert match, uri
    if match[2].startswith('HciController/'):
        assert int(match[1]) == 8
        target = HCI / match[2].removeprefix('HciController/')
    else:
        target = PROJECT.parents[int(match[1]) - 1] / match[2]
    assert target.is_file(), uri
for source in HCI_SOURCES:
    expected = f'PARENT-8-PROJECT_LOC/HciController/src/{source}'
    assert sum(link.findtext('locationURI') == expected for link in links) == 1
for config in ET.parse(PROJECT / '.cproject').findall('.//configuration'):
    name = config.get('name')
    if name not in ['Debug', 'Release']:
        continue
    for option in config.findall('.//option'):
        if option.get('valueType') == 'libPaths':
            paths = [v.get('value').strip('"') for v in option.findall('listOptionValue')]
            assert paths == [f'../../../../lib/ioc/{name}',
                             '../' * 9 + f'TaktOS/ARM/cm33/ioc/{name}_FPU'], paths
print('PASS: existing HciController source links and matching Debug/Release libraries', flush=True)

with tempfile.TemporaryDirectory() as directory:
    host = Path(directory)
    # Only declarations for the discarded firmware main. The transport test
    # uses HciController's existing semaphore stubs and real runtime source.
    (host / 'TaktOS.h').write_text('''#include "TaktOSSem.h"
struct TaktOSCfg_t { unsigned KernClockHz; unsigned TickHz; unsigned TickPriority; };
#define TAKTOS_TICK_PRIORITY_DEFAULT 15
TaktOSErr_t TaktOSInit(const TaktOSCfg_t *);
void TaktOSStart(void);
''')
    (host / 'TaktOSThread.h').write_text('''#include <stddef.h>
#define TAKTOS_THREAD_MEM_SIZE(n) ((n) + 256)
#define TAKTOS_PRIORITY_HIGHEST 1
void *TaktOSThreadCreate(void *, size_t, void (*)(void *), void *, unsigned);
''')
    for opt in ['-O0', '-O2']:
        target = host / 'relay_test'
        command = [os.environ.get('CXX', 'g++'), '-std=gnu++23', opt, '-g',
                   '-Wall', '-Wextra', '-Wno-missing-field-initializers',
                   '-ffunction-sections', '-fdata-sections',
                   '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                   # CFifo records have target word alignment; host pointers are 64 bit.
                   '-fno-sanitize=alignment',
                   '-DIRQ_PRIO_LOW=5']
        includes = [host, PROJECT.parent / 'src', HCI / 'include', HCI / 'src',
                    ROOT / 'include', ROOT / 'tests/usb/hostport',
                    ROOT / 'tests/usb/demo_hostport', ROOT / 'tests/dfu/hostport',
                    HCI / 'tests/stubs/sdc', HCI / 'tests/stubs']
        for inc in includes:
            command += ['-I', str(inc)]
        command += [str(ROOT / source) for source in SOURCES]
        # The test includes UART and USB modules to inspect their own FIFOs;
        # these are the same external files that the managed project links.
        command += [str(HCI / 'src' / source) for source in HCI_SOURCES
                    if source not in ['hci_host_uart.cpp', 'hci_host_usb.cpp']]
        command += ['-Wl,-dead_strip' if sys.platform == 'darwin' else
                    '-Wl,--gc-sections', '-o', str(target)]
        subprocess.run(command, check=True)
        subprocess.run([str(target)], check=True)
        print(f'{opt}: PASS', flush=True)
