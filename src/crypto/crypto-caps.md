# Crypto capabilities in the object model

Applications use one directly declared `Crypto` object. Its generic methods provide
working software defaults. The MCU library overrides the
operations it accelerates; missing acceleration does not remove software
support. Applications check the result of each operation and do not select
separate cipher, hash or key-agreement pointers.

The capability interfaces below describe the class hierarchy used by the
implementations. They do not require application-level provider selection.
See [the crypto example guide](../../exemples/crypto/README.md) for test
coverage and recorded hardware measurements.

## Interfaces

| Interface | Operation | Algorithm argument | Values today |
|---|---|---|---|
| `CipherEngine` | `Cipher` | `CRYPTO_CIPHER_ALG` | `CRYPTO_CIPHER_ECB`, `CRYPTO_CIPHER_CTR`, `CRYPTO_CIPHER_CBC` (AES-128/256); XTS reserved |
| `MacEngine` | `Mac` | `CRYPTO_MAC_ALG` | `CRYPTO_MAC_CMAC` (AES engines), `CRYPTO_MAC_HMAC` (HMAC-SHA-256 on `Crypto`), `CRYPTO_MAC_HMAC_SHA1`; GMAC reserved |
| `AeadEngine` | `Seal`, `Open` | `CRYPTO_AEAD_ALG` | `CRYPTO_AEAD_AES_CCM` (RFC 3610), `CRYPTO_AEAD_AES_GCM` (SP 800-38D, 96 bit IV) |
| `HashEngine` | `Hash`; `HashInit` / `HashUpdate` / `HashFinal` | `CRYPTO_HASH_ALG` | `CRYPTO_HASH_SHA256`, `CRYPTO_HASH_SHA1`, one-shot and streaming on `Crypto` |
| `KeyAgreeEngine` | `KeyGen`, `KeyImport`, `Agree` | `CRYPTO_CURVE` | `CRYPTO_CURVE_P256` |
| `SignEngine` | `Sign`, `Verify` | `CRYPTO_CURVE` | `CRYPTO_CURVE_P256` (ECDSA) |
| `RngEngine` | `Random` | none | hardware or software source |

Streaming hash contexts are caller storage of `HashCtxSize()` bytes aligned to
`HashCtxAlign()`; generic consumers reserve `CRYPTO_HASHCTX_MAX` aligned to
`CRYPTO_HASHCTX_ALIGN_MAX`. Key-agreement contexts follow the same size/alignment
rule through `KeyCtxSize()` and `KeyCtxAlign()`. `CRYPTO_STATUS_BUSY` marks transient accelerator
contention: outputs are cleared and a caller-held single-use key survives for
retry, while `CRYPTO_STATUS_FAIL` always consumes it.

New primitives are added by extending an algorithm enum (a new
`CRYPTO_CIPHER_*` or `CRYPTO_HASH_*` value) or, for a new primitive family, by
adding an interface. Existing values are never renumbered.

## Engine descriptive properties

The object exposes a few descriptive predicates instead of a `Props` word:

- `IsAsync()` : the engine completes later through the completion handler rather
  than in-call. Default false. A consumer that must have synchronous behavior
  checks `!IsAsync()`.
- `IsSecure()` (on `RngEngine`) : the source is hardware-grade entropy, not a
  statistical PRNG. A security-path caller must use a secure source.

Whether an engine is hardware-backed or keeps its key in a secure keystore is a
property of which concrete class was constructed (`Ba414ep`, `CryptoCc3xx`),
known at the point of construction, so it does not need a runtime property
bit.

## Which engine implements which interface

| Engine | Interfaces |
|---|---|
| `CryptoUecc` | `KeyAgreeEngine`, `SignEngine` |
| `Ba414ep` | `KeyAgreeEngine`, `SignEngine` (software import and ECDSA inherited) |
| `CryptoCc3xx` | `KeyAgreeEngine`, `SignEngine` (software import and ECDSA inherited) |
| `CryptoWbaPka` | `KeyAgreeEngine`, `SignEngine` (hardware operations; common key-context type) |
| `CryptoSoftAes` | `CipherEngine`, `MacEngine`, `AeadEngine` |
| `CryptoMaster` | `CipherEngine`, `MacEngine`, `AeadEngine` |
| `CryptoSoftSha256` | `HashEngine`, `MacEngine` (HMAC-SHA-256) |
| `CryptoSoftSha1` | `HashEngine`, `MacEngine` (HMAC-SHA-1) |
| `CryptoSoftRng`, `CryptoRngNrf`, `CryptoRngStm32` | `RngEngine` |
| `CryptoCtlrAes`, `CryptoCtlrRng` | `CipherEngine`, `RngEngine`, respectively (Bluetooth-owned HCI adapters) |
| `CryptoCtlrMac`, `CryptoCtlrAead`, `CryptoCtlrHash`, `CryptoCtlrSign` | Controller extensions for MAC, AEAD, hash/HMAC and signatures; available only when the selected controller supplies the required commands |

## AES and HMAC composition

`CryptoAesModes` implements AES-128 CMAC, CCM and GCM over the protected virtual
block primitive `AesEcbEncrypt`, inside one `AesOpBegin` / `AesOpEnd` bracket per
operation. It contains no software AES primitive. Complete hardware AES engines
derive from it directly; `CryptoSoftAes` adds software AES-128/256 ECB/CBC/CTR.
The GCM GHASH field multiply remains constant-time software.

`CryptoHmacSha256` implements RFC 2104 over a supplied synchronous `HashEngine`.
It chains virtual streaming calls without requiring software SHA compression.
Software SHA and complete hardware hash implementations share this composition.
STM32H753/L4S9 retain their hardware one-shot HMAC implementation and software
streaming SHA until a streaming hardware implementation is provided.

## SHA-1 software engine

`CryptoSoftSha1Hash` implements raw 20-byte SHA-1 digests and streaming over
caller-owned contexts. `CryptoSoftSha1` adds HMAC-SHA-1 with 1..20 output bytes.
`CryptoHmacSha1` composes the virtual synchronous streaming methods, following
the SHA-256 engine pattern. Temporary key material and hash contexts are wiped when an
operation completes. The engine reuses `Sha1Init` / `Sha1Update` / `Sha1Final`
from `isha1.c`; it never calls the shared-state hexadecimal `Sha1()` function.

The generic `Crypto` object selects this software implementation for
`CRYPTO_HASH_SHA1` on every integrated MCU. Its existing SHA-256 route remains
software or hardware according to the linked target library. An accelerator
error is still returned to the caller; it never causes a software retry.
`CRYPTO_MAC_HMAC_SHA1` explicitly selects HMAC-SHA-1 on `Crypto`.
`CRYPTO_MAC_HMAC` retains HMAC-SHA-256 on `Crypto` / `CryptoSoftSha256`, even
when the caller requests a truncated 20-byte result. The concrete
`CryptoSoftSha1` accepts both HMAC selectors for its SHA-1 implementation.

`HashInit()` records SHA-1's identity inside its opaque caller-owned context.
`HashUpdate()` and `HashFinal()` use that identity; the object stores no current
algorithm, so SHA-1 and SHA-256 streams can be interleaved. Query context size
and alignment after `Init()`; the result accommodates either algorithm.
The standalone `Sha1Context_t` layout and optimized compression are unchanged.
Finalization wipes the context, including its identity. If an invalid object
receives an unrecognized or already-finalized context, `HashFinal()` reports
failure without guessing an output size or writing beyond a SHA-1 buffer.

## Download validation utilities

`Sha256()` in `src/isha256.c` / `include/isha256.h` and `Sha1()` in
`src/isha1.c` / `include/isha1.h` are standalone C utilities for download / DFU
digest checking. Each keeps one independent stream, accepts arbitrary chunk
sizes, and returns an uppercase hexadecimal string on the final call. Callers
provide 65 bytes for SHA-256 or 41 bytes for SHA-1, including the terminating
NUL, or request the internal result buffer with NULL. A zero-length final call
is allowed. Finalization or invalid input resets that utility's stream for the
next download. These legacy APIs are not reentrant.

The engine interfaces return raw digest bytes and use caller-owned contexts.
`CryptoSoftSha256` has its own implementation; `CryptoSoftSha1` shares the
caller-context SHA-1 routines without sharing the legacy download stream.
See [hash validation tests](../../tests/crypto/hash-validation.md).

## Generic object initialization

Declare `Crypto g_Crypto` and call `g_Crypto.Init()` after system startup. The
compiler supplies object storage and alignment. The MCU library binds its
hardware methods at link time; software-only targets retain the generic
software definitions. No raw buffer, public factory or placement new is
required. All capabilities are methods on the same application object.

The caller checks operation status. Missing acceleration does not make a
software-supported operation optional. P-256 key import and AES-128/256
cipher tests are required on every configured target. Initialization failure, busy and
failed operations must not be hidden as unsupported. A non-secure software RNG
cannot be used for key generation or signing; CryptoTest reports those cases
explicitly. Disabling one object does not disable the library's shared hardware
implementation used by another object.

## Software cipher base and hardware overrides

AES-128 and AES-256 ECB/CBC/CTR are implemented by `CryptoSoftAes`. Hardware
classes override the operations they accelerate. STM32WBA uses the software
cipher for AES-256. CryptoMaster, CryptoCell, H753, L4S9, SAM4E, RA4M1 and
ESP32-C3/C6 accelerate both key sizes. SAM4LC requires software AES-256; SAM4LS has no AES engine and uses the software engine for both key sizes. The nRF52/nRF5340 ECB class inherits the mode implementation and replaces
its AES-128 block hooks; AES-256 uses the software block without acquiring
that peripheral. The application and generic object perform no retry based
on unsupported status. Busy and failed operations remain errors.

AES-256 shares the AES core and cipher-mode loops with AES-128, uses the
256-bit key expansion and 14 rounds, and wipes its round keys. Key location
and usage checks still apply in the software base. CMAC/CCM/GCM currently
accept AES-128 keys; this cipher change does not add 256-bit keys to those
constructions. AES-256 cipher tests are required on every target.
