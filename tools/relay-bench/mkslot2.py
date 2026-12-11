#!/usr/bin/env python3
# mkslot2.py OUT.bin VERSION ADDR:FILE [ADDR:FILE ...]
# A multi-region image for the S3's c5a/c5b slot: every region compressed.
import hashlib, struct, sys, zlib
out, ver, regions = sys.argv[1], sys.argv[2].encode(), []
for arg in sys.argv[3:]:
    addr, path = arg.split(":", 1)
    raw = open(path, "rb").read()
    raw += b"\xff" * (-len(raw) % 4)
    regions.append((int(addr, 0), raw, zlib.compress(raw, 9)))
head = b"C5MR" + struct.pack("<I", len(regions)) + ver[:23].ljust(24, b"\0")
off = 32 + 32 * len(regions)
table, data = b"", b""
for addr, raw, z in regions:
    table += struct.pack("<IIII", addr, len(raw), len(z), off + len(data)) + hashlib.md5(raw).digest()
    data += z + b"\0" * (-len(z) % 4)
blob = head + table + data
open(out, "wb").write(blob)
for addr, raw, z in regions:
    print("  0x%06x raw %7d deflate %7d" % (addr, len(raw), len(z)))
print(out, "version", ver.decode(), "bytes", len(blob))
