#!/usr/bin/env python3
# Test images for the DFU host tests, signed with MCUboot imgtool.
#
# Usage: mkimages.py <out dir> <slot 0 address>
#
# Writes two P-256 keys, the DER public keys, and a set of images: good ones
# with small and padded headers, one signed with the other key, one with no
# signature, one with a protected TLV, one with a payload byte changed after
# signing and one whose reset vector points outside the payload. And images
# with security counters, and altered copies of them.

import hashlib
import base64
import os
import random
import struct
import subprocess
import sys

from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec, utils

out = sys.argv[1]
slot0 = int(sys.argv[2], 0)
os.makedirs(out, exist_ok=True)


def run(*args):
    subprocess.run(args, check=True, stdout=subprocess.DEVNULL)


def key(name):
    pem = os.path.join(out, name + ".pem")
    if not os.path.exists(pem):
        run("imgtool", "keygen", "-k", pem, "-t", "ecdsa-p256")
    k = serialization.load_pem_private_key(open(pem, "rb").read(), None)
    der = k.public_key().public_bytes(
        serialization.Encoding.DER,
        serialization.PublicFormat.SubjectPublicKeyInfo)
    open(os.path.join(out, name + ".der"), "wb").write(der)
    return pem


def payload(name, size, seed, reset_off=0x101):
    rnd = random.Random(seed)
    data = bytearray(rnd.getrandbits(8) for _ in range(size))
    struct.pack_into("<II", data, 0, 0x20008000, slot0 + reset_off)
    path = os.path.join(out, name + ".bin")
    open(path, "wb").write(data)
    return path


def sign(src, dst, ver, pem=None, hdr="0x20", extra=()):
    args = ["imgtool", "sign", "--header-size", hdr, "--pad-header",
            "--align", "4", "-v", ver, "-S", "0x10FF0", *extra]
    if pem:
        args += ["-k", pem]
    run(*args, src, os.path.join(out, dst))


k1 = key("key1")
k2 = key("key2")

p1 = payload("app1", 8 * 1024 + 3, 1)
p2 = payload("app2", 20 * 1024, 2)
pbad = payload("appvec", 4096, 3, reset_off=0x20001)
p3 = payload("app3", 56 * 1024 + 1, 4)

# A page of ones inside the payload, as a gap filled binary has.
p4 = payload("app4", 12 * 1024, 5)
d4 = bytearray(open(p4, "rb").read())
d4[4096:8192] = b"\xff" * 4096
open(p4, "wb").write(d4)

sign(p1, "v1.bin", "1.0.0", k1)
sign(p2, "v2.bin", "2.1.3+7", k1, hdr="0x200")
sign(p2, "v2_key2.bin", "2.1.3", k2)
sign(p2, "v2_nosig.bin", "2.1.3")
sign(pbad, "vec.bin", "1.0.1", k1)
# Across the 32 KB sector of the SECT memory kind.
sign(p3, "v3.bin", "3.0.0", k1)
sign(p4, "v4.bin", "4.0.0", k1)
# A protected TLV of a type the loader does not use, inside the hashed range.
# The security counter images are further down.
sign(p2, "v2_prot.bin", "2.2.0", k1, extra=("--custom-tlv", "0xa0", "0xdeadbeef"))
# Signature padded to a fixed 72 bytes, zeros after the DER sequence.
for i in range(8):
    sign(p1, "v1_padsig%d.bin" % i, "1.0.%d" % i, k1, extra=("--pad-sig",))

# Security counters, protected TLV 0x50. Versions go up with the counter
# except cnt9_old, an older version with a high counter.
sign(p1, "cnt1.bin", "1.0.0", k1, extra=("-s", "1"))
sign(p2, "cnt3.bin", "3.0.0", k1, extra=("-s", "3"))
sign(p2, "cnt3b.bin", "3.1.0", k1, extra=("-s", "3"))
sign(p1, "cnt2.bin", "2.0.0", k1, extra=("-s", "2"))
sign(p1, "cnt9.bin", "4.0.0", k1, extra=("-s", "9"))
sign(p1, "cnt9_old.bin", "0.9.0", k1, extra=("-s", "9"))


for counter, files in ((2, (p1, p4)), (3, (p4, p1))):
    group = os.path.join(out, "group-raw.bin")
    run(sys.executable, "../../Python/dfu_group.py", p1, group,
        "--member", "2", files[0], "--member", "7", files[1])
    sign(group, f"group{counter}.bin", f"{counter}.0.0", k1, extra=("-s", str(counter)))

def varint(value):
    encoded = bytearray()
    while value >= 128:
        encoded.append(128 | (value & 127))
        value >>= 7
    return bytes(encoded) + bytes([value])


def field(number, value):
    if isinstance(value, int):
        return varint(number << 3) + varint(value)
    return varint(number << 3 | 2) + varint(len(value)) + value


# Nordic dfu-cc.proto. The firmware hash and the two signature integers
# use little-endian byte order on the wire.
def nordic_init(kind, binary, signing_key):
    digest = hashlib.sha256(binary).digest()[::-1]
    init = field(1, 2) + field(2, 52) + field(3, varint(0x100)) + field(4, kind)
    if kind == 0:
        init += field(7, len(binary))
    elif kind == 3:
        init += field(5, 4096) + field(6, len(binary) - 4096)
    else:
        init += field(4 + kind, len(binary))
    init += field(8, field(1, 3) + field(2, digest))
    sig = signing_key.sign(init, ec.ECDSA(hashes.SHA256()))
    r, s = utils.decode_dss_signature(sig)
    command = field(1, 1) + field(2, init)
    signed_packet = field(1, command) + field(2, 0) + field(3, r.to_bytes(32, "little") + s.to_bytes(32, "little"))
    return field(2, signed_packet)


with open(k1, "rb") as source:
    nordic_key = serialization.load_pem_private_key(source.read(), None)
for kind in range(4):
    with open(os.path.join(out, f"nordic{kind}.dat"), "wb") as stream:
        stream.write(nordic_init(kind, open(p1, "rb").read(), nordic_key))

for algorithm in ("lzma2", "lzma2armthumb"):
    sign(p4, algorithm + ".bin", "4.0.0", k1, hdr="0x200",
         extra=("--compression", algorithm, "-s", "4", "--custom-tlv", "0xa0", "0x1234"))

for bits in (128, 256):
    kek = os.path.join(out, f"test-kek-{bits}.b64")
    with open(kek, "wb") as stream:
        stream.write(base64.b64encode(bytes(range(bits // 8))))
    sign(p1, f"enc{bits}.bin", "2.0.0", k1,
         extra=("--encrypt", kek, "--encrypt-keylen", str(bits), "-s", "2"))


def tlvs(img):
    # (offset of the protected area, its size, offset of the unprotected area)
    hs, ps, isz = struct.unpack_from("<HHI", img, 8)
    prot = hs + isz
    return prot, ps, prot + ps


# The counter changed after signing: the hash covers the protected area.
d = bytearray(open(os.path.join(out, "cnt9.bin"), "rb").read())
prot, ps, unp = tlvs(d)
pos = prot + 4
while pos < prot + ps:
    t, l = struct.unpack_from("<HH", d, pos)
    if t == 0x50:
        struct.pack_into("<I", d, pos + 4, 0x7FFFFFFF)
    pos += 4 + l
open(os.path.join(out, "cnt9_tamper.bin"), "wb").write(d)

# A counter in the unprotected area is not signed and must not count.
d = bytearray(open(os.path.join(out, "v1.bin"), "rb").read())
prot, ps, unp = tlvs(d)
magic, ilen = struct.unpack_from("<HH", d, unp)
struct.pack_into("<HH", d, unp, magic, ilen + 8)
d += struct.pack("<HHI", 0x50, 4, 0x7FFFFFFF)
open(os.path.join(out, "v1_unp_cnt.bin"), "wb").write(d)

# A signature byte changed on an image with a high counter.
d = bytearray(open(os.path.join(out, "cnt9.bin"), "rb").read())
d[-10] ^= 0x01
open(os.path.join(out, "cnt9_badsig.bin"), "wb").write(d)

# A payload byte changed on an image with a high counter.
d = bytearray(open(os.path.join(out, "cnt9.bin"), "rb").read())
d[0x20 + 100] ^= 0x01
open(os.path.join(out, "cnt9_tamper_pl.bin"), "wb").write(d)

# A payload byte changed after signing: hash no longer matches.
d = bytearray(open(os.path.join(out, "v1.bin"), "rb").read())
d[0x20 + 100] ^= 0x01
open(os.path.join(out, "v1_tamper.bin"), "wb").write(d)

# Signature bytes changed, hash intact.
d = bytearray(open(os.path.join(out, "v1.bin"), "rb").read())
d[-10] ^= 0x01
open(os.path.join(out, "v1_badsig.bin"), "wb").write(d)
