#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Host checks for the nRF91 generic MQTT modem-TLS example profiles.

Build the real example with simulated modem and credential operations and
the real MQTT client over a substitute socket. These checks verify the
configuration, the CA provisioning order, failure handling, the optional LTE
radio-off test and fresh MQTT sessions. They do not perform TLS cryptography,
validate a remote certificate, use modem firmware or establish ARM
compile/link or hardware interoperability.
"""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

from run_generic_demo import (
	BASE_FLAGS, ENV, NETWORKS, ROOT, SETUP_FLAGS, TARGETS, TEST_FLAGS, board_flags,
	build_and_run, check_project, profile_board, run, setup_test,
)


def unsupported_networks():
	"""The modem TLS and the radio-off test are refused on another network."""
	for define, message in (('-DMQTT_DEMO_TLS_SEC_TAG=42420', 'MQTT_DEMO_TLS_SEC_TAG needs the LTE modem'),
		('-DMQTT_DEMO_LTE_RECOVERY_TEST=1', 'MQTT_DEMO_LTE_RECOVERY_TEST needs the LTE modem')):
		for label, extra in NETWORKS[:2]:
			result = subprocess.run(['g++', *BASE_FLAGS, *SETUP_FLAGS, *extra, define,
				'-fsyntax-only', str(ROOT / 'exemples/net/mqtt_generic.cpp')],
				capture_output=True, text=True)
			if result.returncode == 0 or message not in result.stderr:
				raise RuntimeError(label + ': missing compile guard: ' + message + '\n' + result.stderr)
	print('Modem TLS and radio-off test on Ethernet and Wi-Fi: compile rejection PASS', flush=True)


def application(tmp, target):
	project = ROOT / TARGETS[target] / 'exemples/MqttTlsDemo'
	check_project(project, 'mqtt', ('net_demo_tls_ca.cpp', 'net_demo_tls_ca.h'))
	flags = board_flags(tmp, project / 'src', target)
	for source in ('mqtt_generic.cpp', 'net_demo_tls_ca.cpp'):
		run(['g++', *BASE_FLAGS, *flags, '-fsyntax-only', str(ROOT / 'exemples/net' / source)])
	if target == 'nrf91x1':
		directory = profile_board(tmp, project / 'src/board.h', target + '-recovery-config',
			{'MQTT_DEMO_LTE_RECOVERY_TEST': '1'})
		run(['g++', *BASE_FLAGS, *board_flags(tmp, directory, target), '-fsyntax-only',
			str(ROOT / 'exemples/net/mqtt_generic.cpp')])
	print(target + ': secure project links and actual board host syntax PASS', flush=True)
	directory = profile_board(tmp, project / 'src/board.h', target + '-mqtt-tls', {})
	flags = board_flags(tmp, directory, target)
	sources = ['tests/net/mqtt_generic_test.cpp', 'exemples/net/net_demo_tls_ca.cpp',
		'src/net/mqtt.cpp', 'src/device_intrf.cpp', 'src/device.cpp']
	for opt in ('-O0', '-O2'):
		build_and_run(tmp, target + '-mqtt-tls' + opt, flags, sources, opt)
		print(target + ' MQTT application ' + opt + ': ASan/UBSan PASS', flush=True)


def setup(tmp):
	flags = [*SETUP_FLAGS, '-DGENERIC_TEST_LTE=1', '-DGENERIC_TEST_MODEM_TLS=1']
	variants = (
		('provision', (), ('start', 'tls-missing', 'tls-stored', 'tls-init-failure',
			'tls-disconnect-failure', 'tls-write-failure', 'tls-check-failure',
			'tls-reconnect-failure')),
		('existing-only', ('-DGENERIC_TEST_NO_CA=1',), ('tls-missing', 'tls-stored')),
		('replace', ('-DGENERIC_TEST_REPLACE_CA=1',), ('tls-missing', 'tls-stored', 'tls-write-failure')),
	)
	for name, extra, scenarios in variants:
		for opt in ('-O0', '-O2'):
			setup_test(tmp, 'setup-tls-' + name + opt, [*flags, *extra], opt, scenarios)
		print(name + ' TLS setup: all scenarios ASan/UBSan PASS', flush=True)


def recovery_setup(tmp):
	flags = [*SETUP_FLAGS, '-DGENERIC_TEST_LTE=1', '-DMQTT_DEMO_LTE_RECOVERY_TEST=1']
	scenarios = tuple('recovery-' + name for name in ('normal', 'disconnect-failure',
		'connect-failure', 'no-off-event', 'no-registration', 'fault-off', 'fault-registration'))
	for name, extra in (('plain', ()), ('tls', ('-DGENERIC_TEST_MODEM_TLS=1',))):
		for opt in ('-O0', '-O2'):
			setup_test(tmp, 'setup-recovery-' + name + opt, [*flags, *extra], opt, scenarios)
		print(name + ' LTE recovery setup: all scenarios ASan/UBSan PASS', flush=True)


def main():
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('--target', choices=('nrf9160', 'nrf91x1', 'all'), default='all')
	args = parser.parse_args()
	targets = ('nrf9160', 'nrf91x1') if args.target == 'all' else (args.target,)
	unsupported_networks()
	with tempfile.TemporaryDirectory(prefix='iosonata-mqtt-modem-tls-') as directory:
		tmp = Path(directory)
		(tmp / 'nrf.h').write_text('/* Host: no Nordic registers are used. */\n', encoding='ascii')
		for target in targets:
			application(tmp, target)
		setup(tmp)
		recovery_setup(tmp)
	run([sys.executable, str(ROOT / 'tests/net/run_nrf91_socket.py')])
	run([sys.executable, str(ROOT / 'tests/net/run_lte_core.py')])
	print('MQTT modem-TLS examples: host checks PASS; ARM, modem TLS and hardware not exercised.',
		flush=True)


if __name__ == '__main__':
	main()
