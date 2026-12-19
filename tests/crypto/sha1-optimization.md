# Compact SHA-1 optimization

Measured on 2026-12-19 against `f23b08efb84cefc4c422d125c44398f025f1493c`
on `network/esp32-wifi`. This follows the original
[software comparison](sha1-benchmark.md).

The optimization reduces the C6 Release (`-Os`) RV32 instruction count for a
4096-byte digest by 21.1%. The entire SHA-1 object has four fewer code bytes,
and the compression function stack frame falls from 368 to 176 bytes.

## Implementation

- Retain the compact 80-round loop and all public functions and context fields.
- Keep two copies of the 16 live schedule words in a 32-word array, replacing
  the previous 80-word array. The duplicate copy makes each lookback a fixed
  positive offset from the current word, including across the ring boundary.
- Use equivalent factored forms of the choice and majority operations.
- Wipe the entire aligned word array with volatile word stores, four per cleanup
  iteration. Context and digest wiping remain in place.

Allocation remains fixed or caller-owned. No driver, interrupt handling, timer,
event loop, public header, or managed project is changed.

## Before and after

Target measurements use xPack GCC 15.2.0, C17,
`-march=rv32imc_zicsr -mabi=ilp32 -msmall-data-limit=0`, and newlib-nano.
Executed instruction counts come from Unicorn. Stack peaks observe SP at every
instruction for message lengths 0, 56, 64 and 4096. Function frames also come
from GCC `-fstack-usage`.

| RV32 measurement | Before Os | After Os | Before O2 | After O2 |
| --- | ---: | ---: | ---: | ---: |
| Instructions, 64-byte digest | 10518 | 8611 | 9796 | 8262 |
| Instructions, 4096-byte digest | 293577 | 231631 | 275656 | 225801 |
| Whole SHA-1 object code, bytes | 1334 | 1330 | 1546 | 1548 |
| Linked SHA-1/vector/wipe functions, bytes | 1170 | 1166 | 1318 | 1320 |
| Compression function frame, bytes | 368 | 176 | 368 | 192 |
| Peak stack in measured SHA-1 call path, bytes | 592 | 400 | 592 | 416 |

The object retains 17 bytes of read-only data and 145 bytes of zero-initialized
global storage in both builds. The code figures exclude those data bytes.
The stack peak includes the benchmark caller, vector adapter, SHA-1 context,
and C library calls. PBKDF2 and application callers add their own stack.

Native CPU timings use an AMD EPYC 9V74 and GCC 14.2.0. Both implementations
are measured in one process with alternating order, pinned to one available CPU.
Values are medians of 21 trials. Host variability remains substantial; ranges
are retained in the JSON. These times are host observations, not C6 timings.

| Host measurement | Before Os | After Os | Before O2 | After O2 |
| --- | ---: | ---: | ---: | ---: |
| SHA-1 64 bytes, us | 0.746 | 0.575 | 0.657 | 0.623 |
| SHA-1 4096 bytes, us | 20.200 | 15.422 | 19.339 | 15.332 |
| PBKDF2, ms | 12.824 | 10.092 | 11.915 | 10.168 |

PBKDF2 uses the same pinned HMAC/PBKDF2 implementation on both sides with only
SHA-1 substituted: password `password`, SSID `IEEE`, 4096 iterations, 32-byte
output. The baseline comparison source has exactly the same public context.

## Comparison with the unrolled implementation

The pinned Espressif/wpa_supplicant reference is unchanged. The compact version
still trades some speed for code size:

| RV32 measurement | IOsonata Os | Unrolled Os | IOsonata O2 | Unrolled O2 |
| --- | ---: | ---: | ---: | ---: |
| Instructions, 4096 bytes | 231631 | 154757 | 225801 | 150269 |
| Linked SHA-1/vector/wipe function bytes | 1166 | 5646 | 1320 | 5686 |

The compact Os implementation uses about one fifth of the unrolled code size.
All measured implementations produce matching digests and PBKDF2 results.
This is software implementation benchmarking; C6 cycles, flash/cache effects,
radio coexistence, and firmware stack margin require board measurements.

## Validation and reproduction

The existing correctness suite passes at O0, Os and O2 with AddressSanitizer and
UndefinedBehaviorSanitizer. It covers all lengths 0 through 4096, unaligned
input, fragmented and interleaved contexts, the standard vectors including
one million `a` bytes, output bounds, length overflow, and context wiping.

The benchmark separately checks every length 0 through 4096 and the full
PBKDF2 result against hashlib before native timing. Reported RV32 digests and
the extra stack-measurement lengths also match hashlib.

From the repository root, with GCC/G++, OpenSSL development files, Python,
Unicorn 2.1.4, pyelftools 0.33, and xPack RISC-V GCC available:

```sh
python3 tests/crypto/run_sha1.py
git show f23b08efb84cefc4c422d125c44398f025f1493c:src/isha1.c > /tmp/isha1-before.c
python3 tests/crypto/benchmark_sha1.py \
  --compare-source /tmp/isha1-before.c \
  --prefix riscv-none-elf- --rounds 21 --output before-after.json
python3 tests/crypto/benchmark_sha1.py \
  --prefix riscv-none-elf- --rounds 21 --output versus-unrolled.json
```

Omit `--prefix` for native timing only. `--source` measures an alternate
IOsonata source file; `--compare-source` selects an older implementation with
the same public context. Without it, the comparison uses the pinned unrolled
reference. The pinned vendor sources are temporary benchmark dependencies.
The offline `--reference` option is described in the original comparison.

Raw results, compiler versions, source hashes, individual function sizes and
stack frames: [sha1-optimization.json](sha1-optimization.json).
