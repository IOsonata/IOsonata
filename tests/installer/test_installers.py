#!/usr/bin/env python3
"""Offline installer regressions. No downloads or system changes are performed."""
import os
from pathlib import Path
import re
import shutil
import stat
import subprocess
import tempfile
import unittest

INSTALLER = Path(__file__).resolve().parents[2] / 'Installer'


class InstallerTests(unittest.TestCase):
	def shells(self):
		for platform, shell in [('linux', 'bash'), ('macos', 'zsh')]:
			if shutil.which(shell):
				yield platform, shell

	def run_helper(self, platform, shell, helper, mode='normal', tag='', fail='', cube_state='', dirty=False):
		with tempfile.TemporaryDirectory() as directory:
			root = Path(directory)
			target = root / 'STM32CubeWBA'
			target.mkdir()
			if cube_state == 'hal-only':
				header = target / 'Drivers/STM32WBAxx_HAL_Driver/Inc/stm32wbaxx_hal.h'
				header.parent.mkdir(parents=True)
				header.touch()
			if cube_state == 'complete' or mode == 'force':
				for folder in ['Projects/Common/WPAN/Interfaces', 'Utilities/lpm/tiny_lpm']:
					(target / folder).mkdir(parents=True)
				platform_file = target / 'Projects/NUCLEO-WBA65RI/Applications/BLE/BLE_p2pServer/STM32_WPAN/Target/linklayer_plat.c'
				platform_file.parent.mkdir(parents=True)
				platform_file.touch()
				for extra_file in [
					'Projects/NUCLEO-WBA65RI/Applications/BLE/BLE_DataThroughput_Client/Core/Src/app_entry.c',
					'Drivers/STM32WBAxx_HAL_Driver/Inc/stm32wbaxx_hal.h',
					'Drivers/CMSIS/Device/ST/STM32WBAxx/Include/stm32wbaxx.h',
					'Middlewares/ST/STM32_WPAN/link_layer/ll_sys/src/ll_sys_cs.c',
				]:
					candidate = target / extra_file
					candidate.parent.mkdir(parents=True, exist_ok=True)
					candidate.touch()
			(target / '.git').mkdir()
			shutil.copytree(target, root / 'template')
			sentinel = target / 'user-work.txt'
			sentinel.write_text('keep me')
			git = root / 'git'
			git.write_text('''#!/bin/bash
printf '%s\\n' "$*" >> "$CALLS"
case "$1" in
 describe) printf '%s\\n' "$TAG" ;;
 -C)
   if [[ "$3" == "rev-parse" ]]; then
     if [[ "${!#}" == HEAD ]]; then echo head
     elif [[ "$TAG" == v1.11.0 ]]; then echo head
     else exit 1; fi
   elif [[ "$3" == config ]]; then echo true
   elif [[ "$3" == "status" ]]; then
     [[ "$DIRTY" != "true" ]] || echo " M local-change.cpp"
   fi ;;
 pull) exit 42 ;;
 clone) cp -R "$EXT/template" "${@: -1}" ;;
esac
[[ "$1" != "$FAIL" ]]
''')
			git.chmod(0o755)
			source = (INSTALLER / f'clone_iosonata_sdk_{platform}.sh').read_text()
			functions = '\n'.join(re.findall(r'^clone_\w+\(\) \{.*?^\}', source, re.M | re.S))
			args = {'clone_or_update_repo': 'url "$EXT/STM32CubeWBA"',
				'clone_pinned_repo': 'url "$EXT/STM32CubeWBA" v1.11.0',
				'clone_cube_wba': ''}[helper]
			env = dict(os.environ, PATH=str(root) + os.pathsep + os.environ['PATH'],
				EXT=str(root), MODE=mode, TAG=tag, FAIL=fail, DIRTY='true' if dirty else 'false', CALLS=str(root / 'calls'))
			result = subprocess.run([shell, '-c', 'set -e\n' + functions + '\n' + helper + ' ' + args],
				env=env, text=True, capture_output=True)
			calls = (root / 'calls').read_text() if (root / 'calls').exists() else ''
			return result, sentinel.exists(), calls

	def test_failed_update_preserves_checkout(self):
		for platform, shell in self.shells():
			with self.subTest(platform=platform):
				result, preserved, calls = self.run_helper(platform, shell, 'clone_or_update_repo')
				if platform == 'macos':
					self.assertEqual(result.returncode, 0, result.stderr)
				else:
					self.assertNotEqual(result.returncode, 0)
				self.assertTrue(preserved)
				self.assertNotIn('clone ', calls)

	def test_dirty_macos_checkout_is_preserved_without_pull(self):
		if not shutil.which('zsh'):
			self.skipTest('zsh is not installed')
		result, preserved, calls = self.run_helper('macos', 'zsh', 'clone_or_update_repo', dirty=True)
		self.assertEqual(result.returncode, 0, result.stderr)
		self.assertTrue(preserved)
		self.assertNotIn('pull ', calls)
		self.assertNotIn('clone ', calls)

	def test_pinned_mismatch_and_incomplete_cube_preserve_checkout(self):
		for platform, shell in self.shells():
			for helper in ['clone_pinned_repo', 'clone_cube_wba']:
				for tag in ['', 'other', 'v1.11.0']:
					if helper == 'clone_pinned_repo' and tag == 'v1.11.0':
						continue
					with self.subTest(platform=platform, helper=helper, tag=tag):
						result, preserved, calls = self.run_helper(platform, shell, helper, tag=tag)
						self.assertNotEqual(result.returncode, 0)
						self.assertTrue(preserved)
						self.assertNotIn('clone ', calls)

	def test_cube_requires_platform_files_without_hal_or_cmsis(self):
		for platform, shell in self.shells():
			for state in ['hal-only', 'complete']:
				with self.subTest(platform=platform, state=state):
					result, preserved, calls = self.run_helper(platform, shell, 'clone_cube_wba', tag='v1.11.0', cube_state=state)
					self.assertEqual(result.returncode == 0, state == 'complete')
					self.assertTrue(preserved)
					self.assertNotIn('clone ', calls)

	def test_cube_clone_includes_reference_drivers_and_middleware(self):
		for platform, shell in self.shells():
			result, preserved, calls = self.run_helper(platform, shell, 'clone_cube_wba', mode='force')
			self.assertEqual(result.returncode, 0, result.stderr)
			action = 'add' if platform == 'macos' else 'set'
			self.assertIn(f'sparse-checkout {action} --skip-checks Projects/Common/WPAN', calls)
			self.assertIn('BLE_DataThroughput_Client', calls)
			self.assertIn('Drivers/CMSIS', calls)
			self.assertIn('submodule update --init --depth=1 --', calls)
			self.assertIn('Middlewares/ST/STM32_WPAN', calls)


	def test_unix_cloner_files_remain_executable(self):
		if os.name == 'nt':
			self.skipTest('Windows checkout does not preserve Unix file modes')
		for name in ('linux', 'macos'):
			with self.subTest(platform=name):
				path = INSTALLER / ('clone_iosonata_sdk_' + name + '.sh')
				self.assertTrue(path.stat().st_mode & stat.S_IXUSR)

	def test_matching_pin_is_kept(self):
		for platform, shell in self.shells():
			result, preserved, calls = self.run_helper(platform, shell, 'clone_pinned_repo', tag='v1.11.0')
			self.assertEqual(result.returncode, 0, result.stderr)
			self.assertTrue(preserved)
			self.assertNotIn('clone ', calls)

	def test_force_replaces_checkout_and_propagates_clone_failure(self):
		for platform, shell in self.shells():
			for helper in ['clone_pinned_repo', 'clone_cube_wba']:
				result, preserved, calls = self.run_helper(platform, shell, helper, mode='force', fail='clone')
				self.assertNotEqual(result.returncode, 0)
				self.assertFalse(preserved)
				self.assertIn('clone ', calls)


	def test_build_failures_keep_separate_logs(self):
		for platform in ['linux', 'macos']:
			with tempfile.TemporaryDirectory() as directory:
				root = Path(directory)
				for name in ['.project', '.cproject']:
					(root / name).touch()
				ide = root / 'ide'
				ide.write_text('#!/bin/bash\necho compiler-failure\nexit 23\n')
				ide.chmod(0o755)
				source = (INSTALLER / f'build_iosonata_lib_{platform}.sh').read_text()
				function = re.search(r'^build_project\(\) \{.*?^\}', source, re.M | re.S).group()
				command = function + '\nfor name in first second; do if build_project "$PROJECT" "$name"; then exit 99; fi; done'
				result = subprocess.run(['bash', '-c', command], text=True, capture_output=True,
					env=dict(os.environ, IDE_BIN=str(ide), IDE_NAME='mock', PROJECT=str(root)))
				self.assertEqual(result.returncode, 0, result.stderr)
				logs = re.findall(r'Log: (\S+)', result.stdout)
				try:
					self.assertEqual(len(set(logs)), 2)
					for log in logs:
						self.assertIn('compiler-failure', Path(log).read_text())
				finally:
					for log in logs:
						Path(log).unlink(missing_ok=True)

	def test_rv32_architecture_discovery(self):
		expected = {
			'ARM/cm0/ioc', 'ARM/cm33/ioc', 'RISCV/legacy/ioc',
			'RISCV/rv32/clint/ioc', 'RISCV/rv32/clic/ioc', 'RISCV/rv32/intmtx/ioc',
		}
		excluded = {
			'ARM/cm55/ioc', 'RISCV/esp32c3/ioc', 'KVB/Targets/ESP32C3/ioc',
			'RISCV/rv32/test/deeper/ioc', 'Benchmark/RISCV/rv32/clint/ioc',
		}
		with tempfile.TemporaryDirectory(prefix='TaktOS checkout ') as directory:
			root = Path(directory)
			for rel in expected | excluded:
				project = root / rel
				project.mkdir(parents=True)
				(project / '.project').touch()
			for platform in ('linux', 'macos'):
				with self.subTest(platform=platform):
					source = (INSTALLER / f'build_iosonata_lib_{platform}.sh').read_text()
					discovery = re.search(r'^taktos_families=\(\).*?^fi$', source, re.M | re.S).group()
					command = discovery + '\n{ printf "LIB=%s\\n" "${taktos_families[@]}"; }'
					result = subprocess.run(['bash', '-c', command], text=True, capture_output=True,
						env=dict(os.environ, TAKTOS_DIR=str(root) + '/', NO_TAKTOS='0'))
					self.assertEqual(result.returncode, 0, result.stderr)
					self.assertEqual(set(re.findall(r'^LIB=(.*)$', result.stdout, re.M)), expected)
			source = (INSTALLER / 'build_iosonata_lib_win.ps1').read_text()
			predicate = re.search(r"if \(\$rel -match '([^']+)'\) \{\s+# Preserve the exclusions", source).group(1)
			for rel in expected | excluded:
				if rel in ('ARM/cm55/ioc', 'RISCV/esp32c3/ioc'):
					continue  # Explicit legacy exclusions follow the predicate.
				self.assertEqual(bool(re.match(predicate, rel.replace('/', '\\'))), rel in expected, rel)
			self.assertIn('foreach ($isa in @("imc", "imac", "imafc", "imafdc"))', source)
			self.assertIn('foreach ($profile in @("Debug", "Release"))', source)
			self.assertIn('$file.Length -gt 0', source)
			self.assertIn('if ($missing)', source)

	def test_rv32_all_archives_required(self):
		for platform in ('linux', 'macos'):
			for arch in ('clint', 'clic', 'intmtx'):
				with self.subTest(platform=platform, arch=arch), tempfile.TemporaryDirectory() as directory:
					root = Path(directory)
					for name in ('.project', '.cproject'):
						(root / name).touch()
					ide = root / 'ide'
					ide.write_text('#!/bin/bash\nexit 0\n')
					ide.chmod(0o755)
					archives = []
					for profile in ('Debug', 'Release'):
						for isa in ('imc', 'imac', 'imafc', 'imafdc'):
							path = root / f'{profile}_{isa}/libTaktOS_RV32_{arch.upper()}.a'
							path.parent.mkdir()
							path.write_bytes(b'!<arch>\n')
							archives.append(path)
					source = (INSTALLER / f'build_iosonata_lib_{platform}.sh').read_text()
					function = re.search(r'^build_project\(\) \{.*?^\}', source, re.M | re.S).group()
					command = function + f'\nbuild_project "$PROJECT" "TaktOS/RISCV/rv32/{arch}/ioc" "libTaktOS*.a"'
					for state in ('complete', 'missing', 'empty'):
						if state == 'missing':
							archives[-1].unlink()
						elif state == 'empty':
							archives[-1].touch()
						result = subprocess.run(['bash', '-c', command], text=True, capture_output=True,
							env=dict(os.environ, IDE_BIN=str(ide), IDE_NAME='mock', PROJECT=str(root)))
						self.assertEqual(result.returncode == 0, state == 'complete', result.stdout + result.stderr)
						if state == 'complete':
							for archive in archives:
								self.assertIn(str(archive), result.stdout)
						else:
							self.assertIn(str(archives[-1]), result.stderr)
							self.assertNotIn('Library build completed', result.stdout)

	def test_installers_sync_sources_before_post_setup_builds(self):
		for platform in ['macos', 'linux', 'win']:
			name = f'install_iocdevtools_{platform}.' + ('ps1' if platform == 'win' else 'sh')
			source = (INSTALLER / name).read_text()
			with self.subTest(platform=platform):
				self.assertNotIn('CLONE_INVOKED_BUILD', source)
				if platform == 'win':
					self.assertIn('"-NoBuild"', source)
					self.assertLess(source.index('Install-IOcomposer -Runtime'), source.index('& $BS -SdkHome'))
					self.assertIn('Write-Warning "Library build', source)
				else:
					self.assertIn('CLONE_ARGS=(--home "$ROOT" --no-build)', source)
					self.assertLess(source.index('install_iocomposer '), source.index('bash "$BUILD_SCRIPT"'))
					self.assertIn('if ! bash "$BUILD_SCRIPT"', source)
				if platform == 'macos':
					self.assertLess(source.index('sudo codesign --verify'), source.index('capture_instances snapshot'))
					self.assertLess(source.index('capture_instances snapshot'), source.index('Initializing signed IOcomposer'))
					self.assertLess(source.index('Initializing signed IOcomposer'), source.index('Found Eclipse settings: $INSTANCE_CFG'))

	def test_iocomposer_release_plugin_distribution_requires_complete_set(self):
		plugins = ('org.iosonata.embedcdt.templates.wizard',
			'com.iocomposer.embedcdt.ai',
			'com.iocomposer.embedcdt.ui')
		for platform in ['macos', 'linux', 'win']:
			path = INSTALLER / ('install_iocdevtools_win.ps1' if platform == 'win'
				else f'install_iocdevtools_{platform}.sh')
			source = path.read_text()
			with self.subTest(platform=platform):
				for plugin in plugins:
					self.assertIn(plugin, source)
				self.assertIn('0.1.7', source)
				self.assertNotIn('com.iocomposer.embedcdt.bletest', source)
				self.assertNotIn('install_iosonata_plugin()', source)
				self.assertNotIn('function Install-Plugin {', source)
				if platform == 'win':
					self.assertLess(source.index('foreach ($id in $ids)'),
						source.index('# Stage all three required plugins'))
				else:
					self.assertIn('unzip -tq "$stage/$plugin.jar"', source)
					self.assertIn('No published IOcomposer plugin found:', source)

	def test_help_and_invalid_arguments_have_no_side_effects(self):
		for platform, shell in self.shells():
			with tempfile.TemporaryDirectory() as directory:
				env = dict(os.environ, HOME=directory, PATH=directory)
				for args, expected in [(['--help'], 0), (['--home'], 1), (['--mode'], 1), (['--mode', 'typo'], 1)]:
					result = subprocess.run([shutil.which(shell), str(INSTALLER / f'clone_iosonata_sdk_{platform}.sh'), *args],
						env=env, text=True, capture_output=True, timeout=5)
					self.assertEqual(result.returncode, expected, result.stderr)
				self.assertEqual(list(Path(directory).iterdir()), [])
		with tempfile.TemporaryDirectory() as directory:
			Path(directory, 'cat').symlink_to(shutil.which('cat'))
			for arg in ['--help', '--version']:
				result = subprocess.run([shutil.which('bash'), str(INSTALLER / 'install_iocdevtools_linux.sh'), arg],
					env=dict(os.environ, HOME=directory, PATH=directory), text=True, capture_output=True)
				self.assertEqual(result.returncode, 0, result.stderr)
			self.assertEqual([f.name for f in Path(directory).iterdir()], ['cat'])


if __name__ == '__main__':
	unittest.main(verbosity=2)
