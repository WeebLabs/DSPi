#!/usr/bin/env python3
"""Repack a 16-bit big-endian DTS stream: --word14 for 14 bits per word
sign-extended into bits 15:14 (DTS CD), --le to swap each word's bytes.
Frames are padded to whole words.
Usage: repack.py in.dts out.dts [--word14] [--le]"""

import argparse
import sys


def frames(b):
    pos = 0
    while pos + 16 <= len(b):
        if b[pos:pos + 4] != b"\x7f\xfe\x80\x01":
            raise SystemExit("no 16-bit big-endian sync at %d" % pos)
        hdr = int.from_bytes(b[pos:pos + 8], "big")
        fsize = ((hdr >> (64 - 46 - 14)) & 0x3FFF) + 1
        yield b[pos:pos + fsize]
        pos += fsize


def to14(frame):
    bits = int.from_bytes(frame, "big")
    nbits = len(frame) * 8
    nwords = (nbits + 13) // 14
    bits <<= nwords * 14 - nbits
    out = bytearray()
    for i in range(nwords):
        w = (bits >> ((nwords - 1 - i) * 14)) & 0x3FFF
        if w & 0x2000:
            w |= 0xC000
        out += w.to_bytes(2, "big")
    return bytes(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--word14", action="store_true")
    ap.add_argument("--le", action="store_true")
    a = ap.parse_args()
    data = open(a.src, "rb").read()
    out = bytearray()
    for f in frames(data):
        f = to14(f) if a.word14 else f + b"\0" * (len(f) & 1)
        if a.le:
            f = b"".join(f[i + 1:i + 2] + f[i:i + 1] for i in range(0, len(f), 2))
        out += f
    open(a.dst, "wb").write(out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
