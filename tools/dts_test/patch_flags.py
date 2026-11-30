#!/usr/bin/env python3
"""Set header fields of every frame of a 16-bit big-endian DTS stream without
a header CRC: --sumf, --sums (front and surround sum/difference flags) and
--amode N.  The fields are fixed width, so nothing else moves.
Usage: patch_flags.py in.dts out.dts [--sumf] [--sums] [--amode N]"""

import sys


def main():
    data = bytearray(open(sys.argv[1], "rb").read())
    args = sys.argv[3:]
    fields = []                                 # (bit offset, width, value)
    if "--sumf" in args:
        fields.append((98, 1, 1))
    if "--sums" in args:
        fields.append((99, 1, 1))
    if "--amode" in args:
        fields.append((60, 6, int(args[args.index("--amode") + 1])))
    pos = 0
    while pos + 16 <= len(data):
        if data[pos:pos + 4] != b"\x7f\xfe\x80\x01":
            raise SystemExit("no 16-bit big-endian sync at %d" % pos)
        hdr = int.from_bytes(data[pos:pos + 16], "big")
        if (hdr >> (128 - 38 - 1)) & 1:
            raise SystemExit("frame at %d carries a header CRC" % pos)
        fsize = ((hdr >> (128 - 46 - 14)) & 0x3FFF) + 1
        for off, width, value in fields:
            shift = 128 - off - width
            hdr = (hdr & ~(((1 << width) - 1) << shift)) | (value << shift)
        data[pos:pos + 16] = hdr.to_bytes(16, "big")
        pos += fsize
    open(sys.argv[2], "wb").write(data)


if __name__ == "__main__":
    main()
