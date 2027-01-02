#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Host checks for the MqttTlsDemo projects of native TLS: provisioning, setup and
MQTT startup ordering.

Uses the real shared example sources with hardware and TLS-state substitutes.
Cryptographic interoperability/error tests are in run_tls_cert.py. No ARM
or RISC-V compile/link, board, radio or external network access is performed here.
"""
import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import run_net_clients as clients


ROOT = clients.ROOT
UECC = Path(os.environ.get('UECC_ROOT', ROOT / 'micro-ecc'))
# The MqttTlsDemo projects that use the TLS of IOsonata. The nRF91 ones use the
# TLS of the modem and are checked by run_mqtt_tls_demo.py.
NATIVE = ('stm32h753', 'nrf7120', 'esp32c6', 'esp32c61', 'esp32c5', 'esp32c3')


def project(target):
	return ROOT / clients.TARGETS[target] / 'exemples/MqttTlsDemo'


def run(command, **kwargs):
	subprocess.run(command, check=True, **kwargs)


def source_links():
	# The libraries that link the native TLS; the others leave it out
	for family in (clients.TARGETS[target] for target in ('nrf9160', 'nrf91x1', *NATIVE)):
		ioc = ROOT / family / 'lib/ioc'
		links = ET.parse(ioc / '.project').findall('./linkedResources/link')
		for name in ('include/net/tls.h', 'src/net/tls.cpp', 'include/crypto/x509.h', 'src/crypto/x509.cpp'):
			found = [link for link in links if link.findtext('name') == name]
			assert len(found) == 1
			assert found[0].findtext('locationURI') == 'PARENT-6-PROJECT_LOC/' + name
			assert (ioc.parents[5] / name).resolve() == ROOT / name
	for target in NATIVE:
		clients.check_project(project(target), 'mqtt', ('net_demo_tls_trust.cpp', 'net_demo_tls_trust.h'))
		links = ET.parse(project(target) / 'ioc/.project').findall('./linkedResources/link')
		for name in ('net_demo_tls_trust.cpp', 'net_demo_tls_trust.h'):
			found = [link for link in links if link.findtext('name') == 'src/' + name]
			assert len(found) == 1
			assert found[0].findtext('locationURI') == 'PARENT-7-PROJECT_LOC/exemples/net/' + name
		assert (project(target) / '.gitignore').read_text() == '/src/net_demo_tls_trust_generated.h\n'
	print('Native TLS projects of ' + ', '.join(NATIVE) + ' and their library source links PASS', flush=True)


def provision(tmp):
	output = tmp / 'credentials'
	header = tmp / 'net_demo_tls_trust_generated.h'
	run(['python3', str(ROOT / 'Python/mqtt_cert_demo.py'), 'prepare',
		'--output', str(output), '--header', str(header)])
	assert 'PRIVATE KEY' not in header.read_text()
	assert 'g_NetDemoTlsTrustAnchorCount = 1' in header.read_text()
	assert (output / 'ca.key').stat().st_mode & 0o077 == 0
	assert (output / 'server.key').stat().st_mode & 0o077 == 0
	assert 'tls_version tlsv1.3' in (output / 'mosquitto.conf').read_text()
	assert 'ciphers_tls1.3 TLS_AES_128_GCM_SHA256' in (output / 'mosquitto.conf').read_text()
	run(['openssl', 'verify', '-CAfile', str(output / 'ca.pem'), '-purpose', 'sslserver',
		'-verify_hostname', 'iosonata.test', str(output / 'server.pem')])
	bad = subprocess.run(['openssl', 'verify', '-CAfile', str(output / 'ca.pem'),
		'-verify_hostname', 'wrong.test', str(output / 'server.pem')],
		stdout=subprocess.PIPE, stderr=subprocess.PIPE)
	assert bad.returncode != 0
	for args in (['--hostname', '127.0.0.1'], ['--hostname', 'bad/name.test'],
		['--hostname', 'trailing.test.'], ['--port', '0'], ['--days', '0']):
		failed = subprocess.run(['python3', str(ROOT / 'Python/mqtt_cert_demo.py'), 'prepare',
			'--output', str(tmp / 'bad'), '--header', str(tmp / 'bad.h'), *args],
			stdout=subprocess.PIPE, stderr=subprocess.PIPE)
		assert failed.returncode != 0 and not (tmp / 'bad').exists()
	before = header.read_bytes()
	failed = subprocess.run(['python3', str(ROOT / 'Python/mqtt_cert_demo.py'), 'prepare',
		'--output', str(tmp / 'second'), '--header', str(header)],
		stdout=subprocess.PIPE, stderr=subprocess.PIPE)
	assert failed.returncode != 0 and header.read_bytes() == before
	assert not (tmp / 'second').exists()
	print('P-256 provisioning, hostname verification, private file permissions and input checks PASS', flush=True)


def console_helper():
	spec = importlib.util.spec_from_file_location('mqtt_cert_demo', ROOT / 'Python/mqtt_cert_demo.py')
	helper = importlib.util.module_from_spec(spec)
	spec.loader.exec_module(helper)
	clock = [0.0]
	instances = []
	previous = sys.modules.get('serial')

	class Serial:
		def __init__(self, **kwargs):
			assert kwargs == dict(port=None, baudrate=1000000, timeout=0.5, write_timeout=2)
			self.writes = []
			self.closed = False
			instances.append(self)

		def open(self):
			assert not self.dtr and not self.rts and self.port == 'test-port'

		def write(self, value):
			self.writes.append(value)

		def flush(self):
			pass

		def read(self, count):
			assert count == 256
			try:
				clock[0], chunk = next(steps)
			except StopIteration as error:
				raise KeyboardInterrupt from error
			return chunk

		def close(self):
			self.closed = True

	helper.time = SimpleNamespace(time=lambda: 1700000000 + clock[0], monotonic=lambda: clock[0])
	sys.modules['serial'] = SimpleNamespace(Serial=Serial)
	try:
		for initial in (
			b'Native TLS waiting for UTC: time <Unix seconds>\r\nTLS UTC set from console\r\n',
			b'UTC command rejected; zero time or active connection\r\n'):
			clock[0] = 0.0
			steps = iter([(1.0, initial), (10.0, b''), (20.0, b'ordinary MQTT log\r\n'),
				(21.0, b'Native TLS waiting for UTC: time <Unix seconds>\r\n'),
				(22.0, b''), (23.1, b''), (24.0, b'TLS UTC set from console\r\n')])
			try:
				helper.console(SimpleNamespace(port='test-port', baud=1000000))
			except KeyboardInterrupt:
				pass
			assert instances[-1].closed
			assert instances[-1].writes == [b'time 1700000000\n', b'time 1700000021\n', b'time 1700000023\n']
		assert len(instances) == 2
	finally:
		if previous is None:
			del sys.modules['serial']
		else:
			sys.modules['serial'] = previous
	print('Console helper UTC, active-session refusal, boot retry and serial close checks PASS', flush=True)


def crypto_objects(tmp, opt):
	"""The software crypto engines of the TLS example, built for the host."""
	objects = []
	for source in ('src/crypto/crypto_aes_modes.cpp', 'src/crypto/crypto_aes_soft.cpp',
		'src/crypto/crypto_softsha256.cpp', 'src/crypto/crypto_p256.cpp', 'src/crypto/crypto_uecc.cpp'):
		obj = tmp / (Path(source).stem + opt + '.o')
		run(['g++', *clients.BASE_FLAGS, *clients.TEST_FLAGS, opt,
			'-DuECC_ENABLE_VLI_API=1', '-I' + str(ROOT / 'include'), '-I' + str(UECC),
			'-c', str(ROOT / source), '-o', str(obj)])
		objects.append(str(obj))
	ecc = tmp / ('uecc' + opt + '.o')
	run(['gcc', opt, '-g', '-fsanitize=address,undefined', '-fno-pie', '-ffunction-sections',
		'-fdata-sections', '-DuECC_ENABLE_VLI_API=1', '-I' + str(UECC), '-c', str(UECC / 'uECC.c'),
		'-o', str(ecc)])
	objects.append(str(ecc))
	return objects


def main():
	source_links()
	console_helper()
	with tempfile.TemporaryDirectory(prefix='iosonata-native-demo-') as directory:
		tmp = Path(directory)
		(tmp / 'nrf.h').write_text('/* Host: no Nordic registers are used. */\n', encoding='ascii')
		for target in NATIVE:
			flags = clients.board_flags(tmp, project(target) / 'src', target)
			for source in ('exemples/net/mqtt_client.cpp', 'exemples/net/net_demo_tls_trust.cpp'):
				run(['g++', *clients.BASE_FLAGS, *flags, '-fsyntax-only', str(ROOT / source)])
		provision(tmp)
		for target in NATIVE:
			flags = clients.board_flags(tmp, project(target) / 'src', target)
			for source in ('exemples/net/mqtt_client.cpp', 'exemples/net/net_demo_tls_trust.cpp'):
				run(['g++', *clients.BASE_FLAGS, *flags, '-fsyntax-only', str(ROOT / source)])
		print('MqttTlsDemo actual board host syntax, with and without trust header PASS', flush=True)
		for target in ('nrf9160', 'nrf91x1'):
			board = ROOT / clients.TARGETS[target] / 'exemples/MqttDemo/src'
			flags = clients.board_flags(tmp, board, target)
			run(['g++', *clients.BASE_FLAGS, *flags, '-DMQTT_DEMO_TLS_SERVER_NAME="server.example"',
				'-fsyntax-only', str(ROOT / 'exemples/net/mqtt_client.cpp')])
		flags = clients.board_flags(tmp, project('stm32h753') / 'src', 'stm32h753')
		bad = subprocess.run(['g++', *clients.BASE_FLAGS, *flags, '-DMQTT_DEMO_TLS_SEC_TAG=1',
			'-fsyntax-only', str(ROOT / 'exemples/net/mqtt_client.cpp')],
			stdout=subprocess.PIPE, stderr=subprocess.PIPE)
		assert bad.returncode != 0 and b'Select the TLS of the modem or the TLS of IOsonata' in bad.stderr
		print('Native TLS with the LTE boards, and both TLS selected rejection PASS', flush=True)
		for opt in ('-O0', '-O2'):
			objects = crypto_objects(tmp, opt)
			for label, extra in clients.NETWORKS:
				for missing in (False, True):
					flags = [*clients.SETUP_FLAGS, *extra, '-DCLIENT_TEST_NATIVE_TLS=1']
					if missing:
						flags.append('-DCLIENT_TEST_NO_CA=1')
					name = 'setup-native-' + label + ('-missing' if missing else '') + opt
					clients.setup_test(tmp, name, flags, opt, ('native',), objects)
			for target in NATIVE:
				name = 'mqtt-tls-' + target + opt
				directory = clients.profile_board(tmp, project(target) / 'src/board.h', name, {})
				flags = clients.board_flags(tmp, directory, target)
				binary = tmp / (name + '-test')
				run(['g++', *clients.BASE_FLAGS, *flags, opt, *clients.TEST_FLAGS,
					*[str(ROOT / source) for source in ('tests/net/mqtt_client_test.cpp', 'src/net/mqtt.cpp',
					'src/device_intrf.cpp', 'src/device.cpp')], *objects,
					'-Wl,--gc-sections', '-o', str(binary)])
				run([str(binary)], env=clients.ENV, timeout=30)
				print(opt + ': ' + target + ' MqttTlsDemo board, MQTT over TLS ASan/UBSan PASS', flush=True)
			print(opt + ': native setup on Ethernet, Wi-Fi and LTE ASan/UBSan PASS', flush=True)
	print('Native TLS example host checks PASS; ARM, RISC-V and hardware not exercised.', flush=True)


if __name__ == '__main__':
	main()
