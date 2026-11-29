#!/usr/bin/env python3
"""Set every transmitted scale factor adjustment index (ADJ) of a 16-bit
big-endian DTS stream without CRC words to one value, in place (fixed-width
fields, so nothing else moves).  Optionally only for code book ABITS n.
Usage: patch_adj.py in.dts out.dts ADJ [--abits N]"""

import sys


def main():
    data = bytearray(open(sys.argv[1], "rb").read())
    adj = int(sys.argv[3])
    only = int(sys.argv[5]) if len(sys.argv) > 5 and sys.argv[4] == "--abits" else None
    pos = patched = 0
    while pos + 16 <= len(data):
        if data[pos:pos + 4] != b"\x7f\xfe\x80\x01":
            raise SystemExit("no 16-bit big-endian sync at %d" % pos)
        bits = int.from_bytes(data[pos:pos + 64], "big")
        nb = 64 * 8
        get = lambda o, n: (bits >> (nb - o - n)) & ((1 << n) - 1)
        if get(38, 1):
            raise SystemExit("frame at %d carries CRC words" % pos)
        fsize = get(46, 14) + 1
        o = 104 + 4                                 # coding header after SUBFS
        pchs = get(o, 3) + 1
        o += 3 + pchs * (5 + 5 + 3 + 2 + 3 + 3)     # SUBS VQSUB JOINX THUFF SHUFF BHUFF
        sel = [[0] * 10 for _ in range(pchs)]
        for n, width in [(0, 1)] + [(n, 2) for n in range(1, 5)] + [(n, 3) for n in range(5, 10)]:
            for ch in range(pchs):
                sel[ch][n] = get(o, width)
                o += width
        for n in range(10):
            limit = 1 if n == 0 else 3 if n < 5 else 7
            for ch in range(pchs):
                if sel[ch][n] < limit:
                    if only is None or only == n + 1:
                        bits = (bits & ~(3 << (nb - o - 2))) | (adj << (nb - o - 2))
                        patched += 1
                    o += 2
        data[pos:pos + 64] = bits.to_bytes(64, "big")
        pos += fsize
    open(sys.argv[2], "wb").write(data)
    print("patched %d ADJ fields" % patched)


if __name__ == "__main__":
    main()
