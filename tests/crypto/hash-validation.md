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
drivers. The application `Crypto` object's SHA-1 selection is not implemented
by this change; its existing SHA-256 methods and HMAC selection are unchanged.

## Repeatable host checks

Requires GCC/G++ and OpenSSL development files:

```sh
python3 tests/crypto/run_isha256.py
python3 tests/crypto/run_softsha1.py
python3 tests/crypto/run_sha1.py
python3 tests/crypto/run_sha256.py
```

Each runner builds at `-O0`, `-Os`, and `-O2` with address and undefined-behavior
sanitizers. C utilities are compiled as C17, separately from the C++ test. All
four runners passed on 2026-12-19.

| Test | Coverage |
|---|---|
| `run_isha256.py` | OpenSSL comparison for every length 0..4096; unaligned binary input; all two-part splits through 129 bytes; one-byte fragments in separate arrays; empty/zero-length final calls; caller/internal result buffers; guard bytes; standard 56-byte and 112-byte vectors; million `a`; invalid-input stream reset. At `-O2`, a real 512 MiB + 1 byte stream verifies the length field beyond 32 bits using fixed 4 KiB input storage. |
| `run_softsha1.py` | Raw and fragmented SHA-1 for lengths 0..4096; two interleaved contexts and simultaneous legacy downloads; context size/alignment and wiping; self-tests; HMAC against OpenSSL with 0, 1, 20, 63, 64, 65 and 131-byte keys; truncation through 20 bytes; overlapping message/output; failure at every streaming HMAC step stops processing and clears output; invalid arguments and asynchronous composition rejected. |
| `run_sha1.py` | Existing SHA-1 utility and caller-context regression suite. |
| `run_sha256.py` | Existing SHA-256 engine and HMAC regression suite. |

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
