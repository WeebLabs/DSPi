#!/usr/bin/env python3
"""Rewrite VERNUM and DIALNORM in every frame of a 16-bit big-endian DTS
stream without a header CRC (dialogue normalisation test).

Usage: patch_header.py in.dts out.dts VERNUM DIALNORM"""

import sys


def main():
    data = bytearray(open(sys.argv[1], "rb").read())
    vernum, dialnorm = int(sys.argv[3]), int(sys.argv[4])
    pos = 0
    while pos + 16 <= len(data):
        if data[pos:pos + 4] != b"\x7f\xfe\x80\x01":
            raise SystemExit("no 16-bit big-endian sync at %d" % pos)
        hdr = int.from_bytes(data[pos:pos + 16], "big")
        get = lambda o, n: (hdr >> (128 - o - n)) & ((1 << n) - 1)
        if get(38, 1):
            raise SystemExit("frame at %d carries a header CRC" % pos)
        fsize = get(46, 14) + 1
        # VERNUM at bit 89, DIALNORM at bit 100 when CPF is 0
        hdr &= ~(0xF << (128 - 89 - 4)) & ~(0xF << (128 - 100 - 4))
        hdr |= (vernum << (128 - 89 - 4)) | (dialnorm << (128 - 100 - 4))
        data[pos:pos + 16] = hdr.to_bytes(16, "big")
        pos += fsize
    open(sys.argv[2], "wb").write(data)


if __name__ == "__main__":
    main()
