#!/usr/bin/env python3
# mkslot.py APP.bin OUT.bin : wrap a C5 app image for the S3's c5a/c5b slot
import hashlib, struct, sys, zlib
raw = open(sys.argv[1], "rb").read()
raw += b"\xff" * (-len(raw) % 4)
ver = raw[48:80].split(b"\0")[0]
z = zlib.compress(raw, 9)
hdr = b"C5IM" + struct.pack("<II", len(raw), len(z)) + hashlib.md5(raw).digest() + ver.ljust(32, b"\0") + b"\0" * 4
assert len(hdr) == 64
out = hdr + raw + b"\0" * (-len(raw) % 4) + z
open(sys.argv[2], "wb").write(out)
print(sys.argv[2], "version", ver.decode(), "raw", len(raw), "deflate", len(z), "slot bytes", len(out))
