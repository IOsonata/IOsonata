#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Host checks for the MQTT and CoAP client examples.

Compile the actual applications with each selected board header and run their
real shared protocol clients over substitute sockets with two independent
peers. Also run the network start, pump and readiness of both examples on
LTE, Ethernet and Wi-Fi with library substitutes (client_host.h).
Requires g++; no SDK, radio, network connection or Python packages are needed.
These checks do not replace target compile/link or board testing.
"""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
ENV = dict(os.environ, ASAN_OPTIONS='detect_leaks=0:abort_on_error=1',
	UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1')
TARGETS = {
	'nrf7120': 'ARM/Nordic/nRF71/nRF7120x',
	'nrf9160': 'ARM/Nordic/nRF91/nRF9160',
	'nrf91x1': 'ARM/Nordic/nRF91/nRF91x1',
	'stm32h753': 'ARM/ST/STM32H7xx/STM32H753',
	'lpc54628': 'ARM/NXP/LPC546xx/LPC54628',
	'esp32c6': 'RISCV/Espressif/ESP32C/ESP32C6',
	'esp32c61': 'RISCV/Espressif/ESP32C/ESP32C61',
	'esp32c5': 'RISCV/Espressif/ESP32C/ESP32C5',
	'esp32c3': 'RISCV/Espressif/ESP32C/ESP32C3',
}
# The host has no MCU interrupt priorities: the examples take IRQ_PRIO_LOW
BASE_FLAGS = [
	'-std=gnu++17', '-Wall', '-Wextra', '-Werror',
	'-Wno-missing-field-initializers', '-fno-exceptions', '-fno-rtti',
	'-DIRQ_PRIO_LOW=5',
]
# Networks of the setup test board (tests/net/client_stubs/board.h)
NETWORKS = (('Ethernet', ()), ('Wi-Fi', ('-DCLIENT_TEST_WIFI=1',)), ('LTE', ('-DCLIENT_TEST_LTE=1',)))
SETUP_FLAGS = ['-I' + str(ROOT / 'tests/net/client_stubs'), '-I' + str(ROOT / 'include'),
	'-I' + str(ROOT / 'exemples/net')]
TEST_FLAGS = [
	'-g', '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
	'-fno-pie', '-no-pie', '-ffunction-sections', '-fdata-sections',
]


def run(command, **kwargs):
	subprocess.run(command, check=True, **kwargs)


def check_project(project, protocol, extra=()):
	"""Fail before compilation if a project links other example sources."""
	ioc = project / 'ioc'
	tree = ET.parse(ioc / '.project')
	expected = {
		'src/' + protocol + '_client.cpp': ROOT / 'exemples/net' / (protocol + '_client.cpp'),
	}
	for name in extra:
		expected['src/' + name] = ROOT / 'exemples/net' / name
	links = {}
	for link in tree.findall('./linkedResources/link'):
		name = link.findtext('name')
		uri = link.findtext('locationURI', '')
		if uri.startswith('PARENT-'):
			prefix, rest = uri.split('/', 1)
			count = int(prefix.removeprefix('PARENT-').removesuffix('-PROJECT_LOC'))
			links[name] = ioc.parents[count - 1].joinpath(rest).resolve()
	for name, path in expected.items():
		if links.get(name) != path or not path.is_file():
			raise RuntimeError(str(ioc) + ': wrong or missing link ' + name)
	sources = {name for name in links if name.startswith('src/') and name.endswith('.cpp')}
	if sources != {name for name in expected if name.endswith('.cpp')}:
		raise RuntimeError(str(ioc) + ': unexpected sources ' + str(sorted(sources)))
	ET.parse(ioc / '.cproject')


def build_and_run(tmp, name, flags, sources, opt):
	binary = tmp / name
	run(['g++', *BASE_FLAGS, *flags, opt, *TEST_FLAGS,
		*[str(ROOT / source) for source in sources],
		'-Wl,--gc-sections', '-o', str(binary)])
	run([str(binary)], env=ENV, timeout=30)


def board_flags(tmp, board_dir, target):
	flags = ['-I' + str(board_dir), '-I' + str(tmp), '-I' + str(ROOT / 'include'),
		'-I' + str(ROOT / 'tests/net/client_stubs'), '-I' + str(ROOT / 'exemples/net')]
	if target == 'stm32h753':
		flags += ['-DSTM32H753xx=1', '-I' + str(ROOT / 'ARM/ST/include')]
	elif target == 'lpc54628':
		flags += ['-DLPC54628_SERIES=1']
	elif target == 'nrf7120':
		flags += ['-DNRF71_SERIES=1', '-DNRF_APPLICATION=1', '-I' + str(ROOT / 'ARM/Nordic/include')]
	elif target.startswith('esp32'):
		# Radio RNG header of the Wi-Fi boards
		flags += ['-D' + target.upper(), '-I' + str(ROOT / 'RISCV/Espressif/include')]
	else:
		flags += ['-DNRF91_SERIES=1', '-I' + str(ROOT / 'ARM/Nordic/include')]
		flags += ['-isystem', str(ROOT / 'ARM/Nordic/nRF91/include')]
	return flags


def profile_board(tmp, board, name, overrides):
	"""board.h of a test: the real one with some settings replaced, and the
	random generator of the test. wifi_config.h is the one of the project."""
	directory = tmp / name
	directory.mkdir()
	lines = ['#include "' + board.as_posix() + '"']
	for prefix in ('MQTT', 'COAP'):
		overrides = {prefix + '_DEMO_RNG_HEADER': '"test_rng.h"', prefix + '_DEMO_RNG()': 'TestRng()',
			**overrides}
	for macro, value in overrides.items():
		lines += ['#undef ' + macro.removesuffix('()'), '#define ' + macro + ' ' + value]
	(directory / 'board.h').write_text('\n'.join(lines) + '\n', encoding='ascii')
	wifi = board.parent / 'wifi_config.h'
	if wifi.is_file():
		(directory / 'wifi_config.h').write_text(wifi.read_text(encoding='ascii'), encoding='ascii')
	return directory


def test_application(tmp, target, protocol):
	project = ROOT / TARGETS[target] / 'exemples' / ('MqttDemo' if protocol == 'mqtt' else 'CoapDemo')
	board = project / 'src/board.h'
	check_project(project, protocol)
	flags = board_flags(tmp, board.parent, target)
	run(['g++', *BASE_FLAGS, *flags, '-fsyntax-only',
		str(ROOT / 'exemples/net' / (protocol + '_client.cpp'))])
	print(target + ' ' + protocol + ': project links and actual board host syntax PASS', flush=True)
	profiles = [('default', {})]
	if protocol == 'coap':
		profiles += [('helper', {'COAP_DEMO_PUBLIC_TEST': '0'})]
	sources = [
		'tests/net/' + protocol + '_client_test.cpp', 'src/net/' + protocol + '.cpp',
		'src/device_intrf.cpp', 'src/device.cpp',
	]
	for profile, overrides in profiles:
		name = target + '-' + protocol + '-' + profile
		directory = profile_board(tmp, board, name, overrides)
		flags = board_flags(tmp, directory, target)
		for opt in ('-O0', '-O2'):
			build_and_run(tmp, name + opt, flags, sources, opt)
			print(name + ' ' + opt + ': ASan/UBSan PASS', flush=True)
	# The empty-host startup guard is independent of the target pin map.
	# Run it once per protocol, against the first requested target.
	return board, sources


def setup_test(tmp, name, flags, opt, scenarios, objects=()):
	"""Build client_setup_test.cpp once and run each scenario in its own run."""
	binary = tmp / name
	sources = ('tests/net/client_setup_test.cpp', 'src/net/mqtt.cpp', 'src/net/coap.cpp',
		'src/device_intrf.cpp', 'src/device.cpp')
	run(['g++', *BASE_FLAGS, *flags, opt, *TEST_FLAGS,
		*[str(ROOT / source) for source in sources], *objects,
		'-Wl,--gc-sections', '-o', str(binary)])
	for scenario in scenarios:
		run([str(binary), scenario], env=ENV, timeout=30)


def main():
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('--protocol', choices=('mqtt', 'coap', 'all'), default='all')
	parser.add_argument('--target', choices=(*TARGETS, 'all'), default='all')
	args = parser.parse_args()
	targets = tuple(TARGETS) if args.target == 'all' else (args.target,)
	protocols = ('mqtt', 'coap') if args.protocol == 'all' else (args.protocol,)
	with tempfile.TemporaryDirectory(prefix='iosonata-net-clients-') as directory:
		tmp = Path(directory)
		(tmp / 'nrf.h').write_text('/* Host: no Nordic registers are used. */\n', encoding='ascii')
		for target in targets:
			for protocol in protocols:
				board, sources = test_application(tmp, target, protocol)
				if target == targets[0]:
					name = protocol + '-empty-host'
					overrides = {protocol.upper() + '_DEMO_HOST': '""'}
					profile = profile_board(tmp, board, name, overrides)
					flags = board_flags(tmp, profile, target)
					for opt in ('-O0', '-O2'):
						build_and_run(tmp, name + opt, flags, sources, opt)
			# The checks above take the real project settings; the setup tests
			# below take each network independently of the MCU.
		for protocol in protocols:
			for label, extra in NETWORKS:
				flags = [*SETUP_FLAGS, *extra]
				if protocol == 'coap':
					flags.append('-DCLIENT_TEST_COAP=1')
				name = protocol + '-setup-' + label
				for opt in ('-O0', '-O2'):
					setup_test(tmp, name + opt, flags, opt, ('start', 'net-failure'))
				print(protocol + ' ' + label + ' setup: ASan/UBSan PASS', flush=True)
	print('MQTT and CoAP client examples: selected host checks PASS; MCU hardware not exercised.', flush=True)


if __name__ == '__main__':
	main()
