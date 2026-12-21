#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Compare IOsonata SHA-1 with pinned Espressif/wpa_supplicant software SHA-1.

Native results are CPU time on the executing host, not C6 measurements. Optional
RV32 results count executed instructions under Unicorn, not hardware cycles.
Both implementations must match hashlib before they are timed. Upstream sources
are fetched at one revision, SHA-256 checked and compiled without modification.
Use --compare-source to compare against an earlier IOsonata implementation.
"""
import argparse
import ctypes
import hashlib
import json
import os
from pathlib import Path
import platform
import statistics
import subprocess
import tempfile
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[2]
REV = 'fcae32885b0296b32044cb99ecbdc50d98dddb83'
BASE = f'https://raw.githubusercontent.com/espressif/esp-idf/{REV}/components/wpa_supplicant/'
FILES = {
    'README': '17ccbcf4b17a910795292fb4a95f4742d2ecda37d06fcf20d60ffbd70cfbc609',
    'src/crypto/sha1-internal.c': '5907d5f9ca7a5d26804d106f14e2bea84fc8e6c10a7b1aa09bab33dd4627a237',
    'src/crypto/sha1_i.h': '9645c3f5c56855192a32c63b907cbd37cb048ed0572c26b155dea975a1d8bcb4',
    'src/crypto/sha1.h': 'f09d331edebc87573d1324f6be49b1df178f2883eef47d9545cb5e9d4db8983d',
    'src/crypto/sha1.c': '31624aef199f166128332ed92b9ec22afb21f78d996b0d3821ae3fc0531a86fc',
    'src/crypto/sha1-pbkdf2.c': '848b78838c8bd1fa3fa2988f85ff571a9aa2bdf98916af612a31b2a23fcb227b',
}
INCLUDES = '''#include <stdint.h>
#include <stddef.h>
#include <string.h>
#define CONFIG_CRYPTO_INTERNAL 1
'''
COMMON = '''#ifndef BENCH_COMMON_H
#define BENCH_COMMON_H
typedef uint8_t u8;
typedef uint32_t u32;
#define __must_check
#define TEST_FAIL() 0
#define os_memcpy memcpy
#define os_memset memset
#define os_strlen strlen
void BenchWipe(void *, size_t);
#define forced_memzero BenchWipe
#endif
'''
CRYPTO = 'int sha1_vector(size_t, const uint8_t *[], const size_t *, uint8_t *);\n'
ADAPTER = r'''
#include <stdint.h>
#include <stddef.h>
#include "isha1.h"

void BenchWipe(void *, size_t);

int Ios_sha1_vector(size_t Count, const uint8_t *Data[], const size_t *Lengths,
					uint8_t *pDigest)
{
	Sha1Context_t context;
	size_t i;
	int result = -1;

	Sha1Init(&context);
	for (i = 0; i < Count; i++)
	{
		if (!Sha1Update(&context, Data[i], Lengths[i]))
		{
			BenchWipe(&context, sizeof(context));
			return -1;
		}
	}
	if (Sha1Final(&context, pDigest))
	{
		result = 0;
	}
	return result;
}
'''
BRIDGE = r'''
#include <stdint.h>
#include <stddef.h>

int Ios_sha1_vector(size_t, const uint8_t *[], const size_t *, uint8_t *);
int Ref_sha1_vector(size_t, const uint8_t *[], const size_t *, uint8_t *);
int Ios_pbkdf2_sha1(const char *, const uint8_t *, size_t, int, uint8_t *, size_t);
int Ref_pbkdf2_sha1(const char *, const uint8_t *, size_t, int, uint8_t *, size_t);
uint8_t BenchInput[4096];
uint8_t BenchOutput[32];
volatile uint32_t BenchSink;

void BenchWipe(void *pData, size_t Len)
{
	volatile uint8_t *data = (volatile uint8_t *)pData;

	while (Len > 0U)
	{
		*data++ = 0U;
		Len--;
	}
}

void BenchPrepare(void)
{
	unsigned i;

	for (i = 0; i < sizeof(BenchInput); i++)
	{
		BenchInput[i] = (uint8_t)(17U * i + (i >> 3));
	}
}

int BenchOne(unsigned Which, unsigned Length)
{
	const uint8_t *data = BenchInput;
	size_t length = Length;

	if (Length > sizeof(BenchInput))
	{
		return -1;
	}
	if (Which == 0U)
	{
		return Ios_sha1_vector(1, &data, &length, BenchOutput);
	}
	return Ref_sha1_vector(1, &data, &length, BenchOutput);
}

int BenchBatch(unsigned Which, unsigned Length, unsigned Count)
{
	unsigned i;
	int result = 0;

	for (i = 0; i < Count; i++)
	{
		result |= BenchOne(Which, Length);
		BenchSink ^= BenchOutput[0];
	}
	return result;
}

int BenchPbkdf2(unsigned Which)
{
	if (Which == 0U)
	{
		return Ios_pbkdf2_sha1("password", (const uint8_t *)"IEEE", 4, 4096, BenchOutput, 32);
	}
	return Ref_pbkdf2_sha1("password", (const uint8_t *)"IEEE", 4, 4096, BenchOutput, 32);
}
'''
PREFIX_NAMES = ('sha1_vector', 'hmac_sha1_vector', 'hmac_sha1', 'pbkdf2_sha1',
                'SHA1Init', 'SHA1Update', 'SHA1Final', 'SHA1Transform')
UTILITY_NAMES = ('Sha1', 'Sha1Init', 'Sha1Update', 'Sha1Final', 'Sha1Compute',
                 'Sha1Wipe', 'Sha1Block', 'Sha1Schedule', 'ROTL', 'CH', 'MAJ', 'PAR')
LENGTHS = (0, 20, 64, 84, 100, 1024, 4096)


def run(cmd):
    subprocess.run([str(x) for x in cmd], check=True)


def prepare(out, reference, source=None, compare_source=None):
    for name, expected in FILES.items():
        data = (reference / name).read_bytes() if reference else urllib.request.urlopen(BASE + name, timeout=60).read()
        if hashlib.sha256(data).hexdigest() != expected:
            raise ValueError('Changed upstream file: ' + name)
        (out / Path(name).name).write_bytes(data)
    (out / 'ios-source.c').write_bytes((source or ROOT / 'src/isha1.c').read_bytes())
    if compare_source:
        (out / 'compare-source.c').write_bytes(compare_source.read_bytes())
    for name, text in [('includes.h', INCLUDES), ('common.h', COMMON),
                       ('crypto.h', CRYPTO), ('md5.h', '/* Not used by SHA-1. */\n'),
                       ('adapter.c', ADAPTER), ('bridge.c', BRIDGE)]:
        (out / name).write_text(text)


def compile_objects(out, cc, opt, target):
    flags = ['-std=c17', opt, '-ffunction-sections', '-fdata-sections',
             '-I' + str(out), '-I' + str(ROOT / 'include')]
    flags += ['-march=rv32imc_zicsr', '-mabi=ilp32', '-msmall-data-limit=0', '-fstack-usage'] if target else ['-fPIC']
    sources = [(out / 'ios-source.c', 'ios.o', []),
               (out / 'adapter.c', 'adapter.o', []),
               (out / 'bridge.c', 'bridge.o', [])]
    if (out / 'compare-source.c').exists():
        defines = ['-D' + n + '=Ref_' + n for n in UTILITY_NAMES]
        sources += [(out / 'compare-source.c', 'ref.o', defines),
                    (out / 'adapter.c', 'ref-adapter.o', defines + ['-DIos_sha1_vector=Ref_sha1_vector'])]
    else:
        sources.append((out / 'sha1-internal.c', 'ref.o', ['-D' + n + '=Ref_' + n for n in PREFIX_NAMES]))
    for name in ('sha1.c', 'sha1-pbkdf2.c'):
        for which in ('Ios', 'Ref'):
            sources.append((out / name, which + '-' + name + '.o',
                            ['-D' + n + '=' + which + '_' + n for n in PREFIX_NAMES]))
    objects = []
    for source, name, defines in sources:
        obj = out / name
        run([cc, *flags, *defines, '-c', source, '-o', obj])
        objects.append(obj)
    return objects, flags


def native(out, opt, rounds):
    objects, flags = compile_objects(out, 'gcc', opt, False)
    lib = out / ('native' + opt + '.so')
    run(['gcc', '-shared', *flags, *objects, '-o', lib])
    dll = ctypes.CDLL(str(lib))
    dll.BenchOne.argtypes = (ctypes.c_uint, ctypes.c_uint)
    dll.BenchBatch.argtypes = (ctypes.c_uint, ctypes.c_uint, ctypes.c_uint)
    dll.BenchPbkdf2.argtypes = (ctypes.c_uint,)
    dll.BenchPrepare()
    data = bytes((17 * i + (i >> 3)) & 255 for i in range(4096))
    output = (ctypes.c_ubyte * 32).in_dll(dll, 'BenchOutput')
    # Check all boundary lengths before measuring either implementation.
    for length in range(4097):
        expected = hashlib.sha1(data[:length]).digest()
        for which in (0, 1):
            assert dll.BenchOne(which, length) == 0
            assert bytes(output)[:20] == expected, (which, length)
    kdf = hashlib.pbkdf2_hmac('sha1', b'password', b'IEEE', 4096, 32)
    for which in (0, 1):
        assert dll.BenchPbkdf2(which) == 0 and bytes(output) == kdf
    samples = []
    for length in LENGTHS:
        count = max(1000, 4000000 // (length + 64))
        times = [[], []]
        for which in (0, 1):
            assert dll.BenchBatch(which, length, 100) == 0
        for trial in range(rounds):
            for which in ((0, 1) if trial % 2 == 0 else (1, 0)):
                start = time.process_time_ns()
                result = dll.BenchBatch(which, length, count)
                elapsed = time.process_time_ns() - start
                assert result == 0
                times[which].append(elapsed / count)
        samples.append({'bytes': length, 'ios_ns': statistics.median(times[0]),
                        'reference_ns': statistics.median(times[1]),
                        'iterations_per_trial': count,
                        'ios_range_ns': [min(times[0]), max(times[0])],
                        'reference_range_ns': [min(times[1]), max(times[1])]})
    times = [[], []]
    for trial in range(rounds):
        for which in ((0, 1) if trial % 2 == 0 else (1, 0)):
            start = time.process_time_ns()
            assert dll.BenchPbkdf2(which) == 0
            times[which].append(time.process_time_ns() - start)
    return {'compiler': subprocess.check_output(['gcc', '--version'], text=True).splitlines()[0],
            'sha1': samples, 'pbkdf2_4096_32': {
                'ios_ms': statistics.median(times[0]) / 1e6,
                'reference_ms': statistics.median(times[1]) / 1e6,
                'ios_range_ms': [min(times[0]) / 1e6, max(times[0]) / 1e6],
                'reference_range_ms': [min(times[1]) / 1e6, max(times[1]) / 1e6]}}


def rv32(out, prefix, opt):
    from elftools.elf.elffile import ELFFile
    from unicorn import Uc, UC_ARCH_RISCV, UC_MODE_RISCV32, UC_HOOK_BLOCK, UC_HOOK_CODE
    from unicorn.riscv_const import UC_RISCV_REG_SP, UC_RISCV_REG_RA, UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_PC
    objects, flags = compile_objects(out, prefix + 'gcc', opt, True)
    elf = out / 'rv32.elf'
    run([prefix + 'gcc', *flags, '-nostartfiles', '-nostdlib', *objects,
         '-Wl,--gc-sections,--no-relax,-e,BenchPrepare,-u,BenchOne',
         '-Wl,-Ttext=0x10000,-Tdata=0x200000', '-Wl,--start-group', '-lc_nano',
         '-lgcc', '-lnosys', '-Wl,--end-group', '-o', elf])
    cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
    cpu.mem_map(0x1000, 0x400000)
    with elf.open('rb') as stream:
        image = ELFFile(stream)
        for segment in image.iter_segments():
            if segment['p_type'] == 'PT_LOAD':
                cpu.mem_write(segment['p_vaddr'], segment.data())
        symbols = {s.name: (s['st_value'], s['st_size'], s['st_info']['type']) for s in
                   image.get_section_by_name('.symtab').iter_symbols() if s.name}
    def call(name, a0=0, a1=0):
        cpu.reg_write(UC_RISCV_REG_SP, 0x2e0000)
        cpu.reg_write(UC_RISCV_REG_RA, 0x2f0000)
        cpu.reg_write(UC_RISCV_REG_A0, a0)
        cpu.reg_write(UC_RISCV_REG_A1, a1)
        cpu.emu_start(symbols[name][0], 0x2f0000, count=20000000)
        assert cpu.reg_read(UC_RISCV_REG_PC) == 0x2f0000
        return cpu.reg_read(UC_RISCV_REG_A0)
    call('BenchPrepare')
    cache = {}
    executed = [0]
    def block(uc, address, size, _):
        key = (address, size)
        if key not in cache:
            data = bytes(uc.mem_read(address, size))
            offset = count = 0
            while offset < size:
                width = 4 if data[offset] & 3 == 3 else 2
                offset += width
                count += 1
            assert offset == size
            cache[key] = count
        executed[0] += cache[key]
    hook = cpu.hook_add(UC_HOOK_BLOCK, block)
    values = []
    data = bytes((17 * i + (i >> 3)) & 255 for i in range(4096))
    for length in LENGTHS:
        counts = []
        for which in (0, 1):
            executed[0] = 0
            assert call('BenchOne', which, length) == 0
            digest = bytes(cpu.mem_read(symbols['BenchOutput'][0], 20))
            assert digest == hashlib.sha1(data[:length]).digest()
            counts.append(executed[0])
        values.append({'bytes': length, 'ios_instructions': counts[0],
                       'reference_instructions': counts[1]})
    cpu.hook_del(hook)
    # Observe SP at every instruction, separately from instruction counting.
    # This includes the common caller, vector adapter and C library functions.
    stack_min = [0x2e0000]
    def stack(uc, address, size, _):
        stack_min[0] = min(stack_min[0], uc.reg_read(UC_RISCV_REG_SP))
    hook = cpu.hook_add(UC_HOOK_CODE, stack)
    peaks = []
    for which in (0, 1):
        stack_min[0] = 0x2e0000
        for length in (0, 56, 64, 4096):
            assert call('BenchOne', which, length) == 0
            assert bytes(cpu.mem_read(symbols['BenchOutput'][0], 20)) == hashlib.sha1(data[:length]).digest()
        peaks.append(0x2e0000 - stack_min[0])
    cpu.hook_del(hook)
    ios_symbols = {name: size for name, (_, size, kind) in symbols.items() if kind == 'STT_FUNC' and
                   (name.startswith('Sha1') or name in ('CH', 'MAJ', 'PAR', 'ROTL', 'Ios_sha1_vector', 'BenchWipe'))}
    ref_symbols = {name: size for name, (_, size, kind) in symbols.items() if kind == 'STT_FUNC' and
                   (name.startswith('Ref_') or name == 'BenchWipe')}
    ios = sum(ios_symbols.values())
    ref = sum(ref_symbols.values())
    frames = {}
    for obj in ('ios', 'adapter', 'ref', 'ref-adapter', 'bridge'):
        usage = out / (obj + '.su')
        if usage.exists():
            for line in usage.read_text().splitlines():
                location, count, kind = line.split('\t')
                name = location.rsplit(':', 1)[-1]
                if name in ios_symbols or name in ref_symbols:
                    frames[name] = {'bytes': int(count), 'kind': kind}
    object_bytes = {}
    for obj in ('ios', 'ref'):
        sizes = {'code': 0, 'readonly_data': 0, 'data': 0, 'bss': 0}
        with (out / (obj + '.o')).open('rb') as stream:
            for section in ELFFile(stream).iter_sections():
                flags = section['sh_flags']
                if not flags & 2:  # SHF_ALLOC
                    continue
                if section['sh_type'] == 'SHT_NOBITS':
                    kind = 'bss'
                elif flags & 4:  # SHF_EXECINSTR
                    kind = 'code'
                elif flags & 1:  # SHF_WRITE
                    kind = 'data'
                else:
                    kind = 'readonly_data'
                sizes[kind] += section['sh_size']
        object_bytes['ios' if obj == 'ios' else 'reference'] = sizes
    return {'compiler': subprocess.check_output([prefix + 'gcc', '--version'], text=True).splitlines()[0],
            'sha1': values, 'function_text_bytes': {'ios': ios, 'reference': ref},
            'function_sizes': {'ios': ios_symbols, 'reference': ref_symbols},
            'peak_stack_bytes': {'ios': peaks[0], 'reference': peaks[1]},
            'function_stack_frames': frames, 'source_object_bytes': object_bytes}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', type=Path, help='offline pinned components/wpa_supplicant directory')
    parser.add_argument('--source', type=Path, default=ROOT / 'src/isha1.c', help='IOsonata SHA-1 source to measure')
    parser.add_argument('--compare-source', type=Path, help='earlier IOsonata SHA-1 source using the same public context')
    parser.add_argument('--prefix', help='RISC-V compiler prefix; enables instruction/code-size comparison')
    parser.add_argument('--rounds', type=int, default=7)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    assert args.rounds >= 3
    affinity = None
    if hasattr(os, 'sched_getaffinity'):
        try:
            affinity = min(os.sched_getaffinity(0))
            os.sched_setaffinity(0, {affinity})
        except OSError:
            affinity = None
    cpu = next((line.split(':', 1)[1].strip() for line in Path('/proc/cpuinfo').read_text().splitlines()
                if line.startswith('model name')), platform.machine()) if Path('/proc/cpuinfo').exists() else platform.machine()
    result = {'host': cpu, 'affinity_cpu': affinity, 'rounds': args.rounds,
              'time_measure': 'median process CPU time', 'reference_commit': REV,
              'source_sha256': hashlib.sha256(args.source.read_bytes()).hexdigest(),
              'compare_source_sha256': hashlib.sha256(args.compare_source.read_bytes()).hexdigest() if args.compare_source else None,
              'reference_sha1': 'IOsonata comparison source' if args.compare_source else 'Espressif/wpa_supplicant unrolled SHA-1',
              'builds': {}}
    with tempfile.TemporaryDirectory(prefix='iosonata-sha1-benchmark-') as tmp:
        out = Path(tmp)
        prepare(out, args.reference, args.source, args.compare_source)
        for opt in ('-Os', '-O2'):
            result['builds'][opt] = {'native': native(out, opt, args.rounds)}
            if args.prefix:
                result['builds'][opt]['rv32'] = rv32(out, args.prefix, opt)
            print(json.dumps({opt: result['builds'][opt]}), flush=True)
    if args.output:
        args.output.write_text(json.dumps(result, indent=2) + '\n')
    else:
        print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
