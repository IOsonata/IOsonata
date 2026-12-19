# SHA download utilities and software engine validation

`Sha256()` retains its existing C signature and hexadecimal download output.
The repair corrects final padding at 56..63 bytes and complete block boundaries,
fragmented input buffering, unsigned big-endian loads, and C inline linkage.
It tracks the total byte length in 64 bits and writes all eight length bytes.
No crypto engine or C++ runtime is required by this utility.

`CryptoSoftSha1Hash` implements the existing `HashEngine` interface;
`CryptoSoftSha1` adds `MacEngine` for HMAC-SHA-1. They use the caller-context
SHA-1 functions already in `isha1.c`, retaining the optimized compression code.
The legacy `Sha1()` download stream stays independent. The new algorithm enum
is appended, preserving the existing SHA-256 value.

The software engine is linked into the 43 managed libraries that already
include `CryptoSoftSha256`. Six of those libraries also require the existing
`isha1.c` source link. These are project-resource additions, not changes to MCU
drivers.

The following integration adds SHA-1 one-shot and streaming selection to the
application `Crypto` object and all its target binding methods. Explicit
`CRYPTO_MAC_HMAC_SHA1` selects HMAC-SHA-1; existing `CRYPTO_MAC_HMAC` callers
keep HMAC-SHA-256. The software engine wraps the unchanged raw SHA-1 context
with a private identity tag. Contexts remain caller-owned and fit the common
128-byte storage; no object layout or vtable changes are required. Hardware
register operations, clocks, polling and interrupt sections are unchanged.
On LPC54628, selecting SHA-1 on storage that owns a SHA-256 stream closes that
stream through the existing release operation before reusing its storage.

## Repeatable host checks

Requires GCC/G++ and OpenSSL development files:

```sh
python3 tests/crypto/run_isha256.py
python3 tests/crypto/run_softsha1.py
python3 tests/crypto/run_sha1.py
python3 tests/crypto/run_sha256.py
python3 tests/crypto/run_hash_selection.py
```

Each runner builds at `-O0`, `-Os`, and `-O2` with address and undefined-behavior
sanitizers. C utilities are compiled as C17, separately from the C++ test. The four utility/engine runners passed on 2026-12-19; the generic
selection runner is recorded separately below.

| Test | Coverage |
|---|---|
| `run_isha256.py` | OpenSSL comparison for every length 0..4096; unaligned binary input; all two-part splits through 129 bytes; one-byte fragments in separate arrays; empty/zero-length final calls; caller/internal result buffers; guard bytes; standard 56-byte and 112-byte vectors; million `a`; invalid-input stream reset. At `-O2`, a real 512 MiB + 1 byte stream verifies the length field beyond 32 bits using fixed 4 KiB input storage. |
| `run_softsha1.py` | Raw and fragmented SHA-1 for lengths 0..4096; two interleaved contexts and simultaneous legacy downloads; context size/alignment and wiping; self-tests; HMAC against OpenSSL with 0, 1, 20, 63, 64, 65 and 131-byte keys; truncation through 20 bytes; overlapping message/output; failure at every streaming HMAC step stops processing and clears output; invalid arguments and asynchronous composition rejected. |
| `run_sha1.py` | Existing SHA-1 utility and caller-context regression suite. |
| `run_sha256.py` | Existing SHA-256 engine and HMAC regression suite. |
| `run_hash_selection.py` | Real generic `Crypto` archive; both algorithms against OpenSSL for lengths 0..4096; interleaved streaming, two objects, HMAC key boundaries and truncation, exact output bounds, invalid calls and preserved enum values. |

## RV32 checks

The production C utilities, new C++ engine, `Device`, `DeviceIntrf`, and existing
RISC-V atomic support were compiled with xPack GCC 15.2, `rv32imc_zicsr` / `ilp32`,
and executed in Unicorn. Each optimization level (`-O0`, `-Os`, `-O2`) passed
145 checks: 24 message lengths covering padding and block boundaries through
4096 bytes, direct and fragmented SHA-256/SHA-1, HMAC with short and long keys,
and the engine self-test. Expected outputs came from Python hashlib/HMAC.

The test link includes `RISCV/src/iatomic.c`, as the real managed library does.
Its existing unsigned-long versus unsigned-int builtin declaration warnings
are suppressed only for that unchanged support file. The hash sources compile
with warnings treated as errors. No production source is altered for the test.

These are software correctness and RV32 execution results. They do not claim
C6 board timing or full Eclipse builds of all 43 managed libraries. Project XML,
unique link names, required source links and source exclusions were checked.

## Generic object and target integration checks

`CryptoTest` now checks raw SHA-1, interleaved SHA-1/SHA-256 streams through
one object, context reuse, a long-key HMAC-SHA-1 known answer, truncation and
the unchanged meaning of the original HMAC selector. Host runners include the
new software source and compile `isha1.c` as C. Copied binding fixtures select
the new algorithm; their register behavior remains unchanged.

Additional target checks cover ESP32-C3/C6 selection without accessing the
SHA-256 peripheral, continued hardware timeout reporting, and LPC54628 stream
ownership when selecting SHA-1. The existing minimal CryptoCell/ST archive
checks still reject unwanted software AES/SHA-256 or RNG implementations.

These checks do not replace the maintainer's hardware validation. No UART,
I2C, SPI, NVM, MPSL, timer or interrupt driver is changed by this integration.

Recorded on 2026-12-19:

| Check | Result |
|---|---|
| Generic archive and standalone SHA-1/SHA-256 engines | PASS at O0, Os, O2 with ASan/UBSan; generic object suite also PASS at O0/O2. |
| ESP32-C3/C6, CryptoCell FIFO, STM32H753/L4S9, RA4M1, SAM4E/4LC/4LS and CryptoMaster models | PASS at O0/O2, including the shared CryptoTest SHA-1 checks. |
| LPC54628 crypto register model | PASS at O2 with UBSan; separate SHA-1 stream preserves SHA-256 ownership; reusing the owner storage releases it. |
| Actual Nordic binding and CryptoCell/BA414EP archive | Existing PKA suite and minimal links PASS; minimal links retain hardware SHA-256 without its software compression. |
| WBA65 minimal archive | PASS at O0/Os; required SHA-1 dependency resolves without adding software P-256 or RNG. |
| Binding compile matrix | PASS for 15 Nordic/ST configurations. |
| RV32 generic `Crypto` execution | 192 checks per optimization at O0/Os/O2 (576 total), using xPack GCC 15.2 and Unicorn. Both hashes, interleaved streams, short/long-key HMAC against Python hashlib/HMAC. |
| Managed source dependencies | All 43 existing SHA-256 libraries retain SHA-1 source links. |

The RV32 generic-object test links the normal C++ assertion runtime at O0;
no library source is changed for the emulator. Full Eclipse MCU builds and
physical-board execution of these new SHA-1 selections were not run here.
