# SHA-1 software benchmark

Measured on 2026-12-19 while working on `network/esp32-wifi`, starting from
`865e3879ccf3bc9b792141a54fb025cc35379c10`.

The comparison uses the corrected IOsonata streaming SHA-1 at `f23b08e`.
For the subsequent optimization, see [sha1-optimization.md](sha1-optimization.md).
The original revision fails the documented 56-byte vector and a 64-byte message;
its internal hexadecimal output array has 34 bytes instead of the required 41.
Those are functional defects. The correction retains the existing 80-round
calculation and the public `Sha1()` signature, and adds caller-owned contexts
with raw 20-byte output. These numbers do not measure the original faulty code.

The reference is the unrolled software SHA-1 from Espressif/wpa_supplicant at
[`fcae32885b0296b32044cb99ecbdc50d98dddb83`](https://github.com/espressif/esp-idf/blob/fcae32885b0296b32044cb99ecbdc50d98dddb83/components/wpa_supplicant/src/crypto/sha1-internal.c).
It is compiled unchanged with benchmark-only compatibility headers. No vendor
SHA-1 source or runtime dependency is added to IOsonata.

## Method

- Both implementations hash the same bytes and return raw digests. Hexadecimal
  conversion is excluded from both. Initialization, padding, and cleanup are included.
- Native: AMD EPYC 9V74, GCC 14.2.0, C17, `-Os` and `-O2`, `-fPIC`, no LTO.
  Each result is the median of 21 trials of process CPU time. Execution is pinned
  to one available CPU and the implementation order alternates between trials.
- RV32: xPack GCC 15.2.0, `-march=rv32imc_zicsr -mabi=ilp32`,
  `-msmall-data-limit=0`, no LTO, linked with newlib-nano.
  Unicorn 2.1.4 counts executed instructions, including compressed instructions.
  Neither implementation uses SHA hardware.
- Both vector entry points are in separate translation units from the benchmark
  caller, so neither gains an inlining advantage from placement in the harness.
- PBKDF2 uses identical pinned HMAC/PBKDF2 code with the SHA-1 implementation
  substituted underneath: password `password`, SSID `IEEE`, 4096 iterations,
  and a 32-byte result. Only native PBKDF2 timing was measured.

Before timing, both implementations match Python hashlib for every message
length from 0 through 4096 and for PBKDF2. Every reported RV32 digest also
matches hashlib. The IOsonata utility separately passes standard vectors,
fragmented/interleaved input, output bounds and context wiping checks against
OpenSSL under AddressSanitizer and UndefinedBehaviorSanitizer at O0, Os and O2.

## Native results

Time per complete digest, in microseconds. Lower is better. These are host
measurements, not ESP32-C6 measurements. Host timings have substantial spread;
the JSON records every minimum and maximum. Small timing differences are not
a reliable basis for choosing an implementation.

| Bytes | IOsonata Os | Reference Os | IOsonata O2 | Reference O2 |
| ---: | ---: | ---: | ---: | ---: |
| 0 | 0.497 | 0.715 | 0.372 | 0.466 |
| 20 | 0.460 | 0.507 | 0.359 | 0.342 |
| 64 | 0.805 | 0.810 | 0.592 | 0.531 |
| 84 | 0.718 | 0.639 | 0.644 | 0.474 |
| 100 | 0.771 | 0.509 | 0.626 | 0.379 |
| 1024 | 7.368 | 4.021 | 4.560 | 2.304 |
| 4096 | 20.083 | 10.296 | 17.530 | 8.288 |

PBKDF2 time, in milliseconds:

| Build | IOsonata median (range) | Reference median (range) |
| --- | ---: | ---: |
| -Os | 11.71 (10.59-24.19) | 10.41 (9.63-14.77) |
| -O2 | 12.20 (9.54-17.51) | 9.20 (7.78-11.59) |

## RV32 results

Executed instructions per complete digest. These are deterministic emulator
counts, not cycles or measured C6 throughput. Flash wait states, cache effects,
interrupts and radio activity are not represented.

| Bytes | IOsonata Os | Reference Os | IOsonata O2 | Reference O2 |
| ---: | ---: | ---: | ---: | ---: |
| 0 | 6024 | 6331 | 5579 | 6057 |
| 20 | 6086 | 5371 | 5640 | 5157 |
| 64 | 10517 | 9038 | 9796 | 8709 |
| 84 | 10579 | 8078 | 9860 | 7809 |
| 100 | 10611 | 7310 | 9892 | 7089 |
| 1024 | 77912 | 43733 | 73096 | 42413 |
| 4096 | 293576 | 154757 | 275656 | 150269 |

Function code bytes, including the vector adapters and wipe helpers. This
excludes the shared benchmark caller, C library routines, alignment, data and
HMAC/PBKDF2. It is not a firmware image size. The JSON lists the counted symbols.

| Build | IOsonata | Reference |
| --- | ---: | ---: |
| -Os | 1170 | 5646 |
| -O2 | 1318 | 5686 |

The current C6 managed library Release configuration selects `-Os`.
For 4096 bytes the reference uses 47.3% fewer instructions at Os and 45.5%
fewer at O2. Its function code occupies about 4.8 times as many bytes at Os
and 4.3 times as many at O2. The bulk host timing advantage is about 2x;
it does not imply a 2x improvement in WPA startup or on the C6.

The reference expands all 80 rounds and uses a 16-word rolling workspace.
IOsonata retains its loop and 80-word workspace. Both wipe working storage;
the amount of storage and their final-padding code differ. This benchmark
measures the complete implementations, not only the round calculation.

The corrected IOsonata implementation puts the 80-word workspace in the call
instead of the original shared static array so independent contexts cannot
overwrite each other. GCC reports a 368-byte RV32 stack frame for `Sha1Block`
at both Os and O2; callers and their contexts require additional stack.
Board timing and stack validation remain outstanding.

## Reproduction

Use revision `f23b08e` to reproduce these historical measurements. Run from
the repository root. The correctness test needs GCC/G++ and OpenSSL
development files. The native benchmark needs GCC and Python. RV32 instruction
counts additionally need the RISC-V toolchain, Unicorn and pyelftools.

```sh
python3 tests/crypto/run_sha1.py
python3 -m pip install unicorn==2.1.4 pyelftools==0.33
python3 tests/crypto/benchmark_sha1.py \
  --prefix riscv-none-elf- \
  --rounds 21 --output sha1-benchmark.json
```

Omit `--prefix` for native timing only. By default the script downloads the
pinned reference files and verifies their SHA-256 values. For offline use,
pass `--reference /path/to/esp-idf/components/wpa_supplicant` from that revision.
All reference compilation uses temporary directories.

Full measured values and source hashes: [sha1-benchmark.json](sha1-benchmark.json).
