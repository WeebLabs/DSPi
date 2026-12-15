#!/usr/bin/env python3
"""ALAC packets for raop_client.py: a stereo test tone as an AirPlay 1 sender sends it
(fmtp 352 0 16 40 10 14 2 255 0 0 44100), compressed (order-0 prediction, adaptive Rice) or as
escape frames, plus a CAF writer so ffmpeg can check them. Standard library only."""
from __future__ import annotations

import math
import struct

FRAMES = 352
PB, MB, KB = 40, 10, 14
CHANBITS = 17           # 16-bit stereo: one bit of headroom for the mid/side the encoder does not use


class Bits:
    def __init__(self):
        self.v = 0
        self.n = 0

    def put(self, v, n):
        self.v = (self.v << n) | (v & ((1 << n) - 1))
        self.n += n

    def bytes(self):
        pad = -self.n % 8
        return (self.v << pad).to_bytes((self.n + pad) // 8, "big")


def _golomb(w, n, k, esc):
    m = (1 << k) - 1
    q, r = (n, 0) if k == 1 else divmod(n, m)
    if q >= 9:
        w.put(0x1FF, 9)
        w.put(n, esc)
        return
    w.put((1 << q) - 1, q)
    w.put(0, 1)
    if k == 1:
        return
    if r == 0:
        w.put(0, k - 1)
    else:
        w.put(r + 1, k)


def _rice(w, x):
    """The decoder's adaptive Rice coder over residuals x (order 0: the samples themselves)."""
    mb, zmode, i, n = MB, 0, 0, len(x)
    while i < n:
        f = 2 * x[i] if x[i] >= 0 else -2 * x[i] - 1
        k = min((((mb >> 9) + 3).bit_length() - 1), KB)
        _golomb(w, f - zmode, k, CHANBITS)
        i += 1
        mb = (PB * f + mb - ((PB * mb) >> 9)) & 0xFFFFFFFF
        if f - zmode > 0xFFFF:
            mb = 0xFFFF
        zmode = 0
        if (mb << 2) & 0xFFFFFFFF < 512 and i < n:
            zmode = 1
            k = (32 - mb.bit_length()) - 24 + ((mb + 16) >> 6)
            z = 0
            while i + z < n and x[i + z] == 0 and z < 60000:
                z += 1
            _golomb(w, z, k, 16)
            i += z
            mb = 0


def encode(left, right, escape=False):
    """One stereo packet of FRAMES frames (lists of int16): its ALAC bytes."""
    w = Bits()
    w.put(1, 3)                      # CPE
    w.put(0, 16)                     # element instance, 12 unused bits
    if not escape:
        w.put(0, 4)                  # no partial size, no shift, not escaped
        w.put(0, 16)                 # mixbits, mixres: left and right as they are
        for _ in range(2):
            w.put(9, 8)              # mode 0, denominator shift 9
            w.put(4 << 5, 8)         # pb factor 4, order 0
        _rice(w, left)
        _rice(w, right)
        w.put(7, 3)
        b = w.bytes()
        if len(b) <= 8 + 4 * FRAMES:
            return b
        w = Bits()
        w.put(1, 3)
        w.put(0, 16)
    w.put(1, 4)                      # escaped: raw samples follow
    raw = b"".join(struct.pack(">hh", left[i], right[i]) for i in range(FRAMES))
    w.put(int.from_bytes(raw, "big"), len(raw) * 8)
    w.put(7, 3)
    return w.bytes()


def tone(hz, level_db, cycle=64):
    """cycle packets of a stereo sine whose period divides them, so they repeat seamlessly: the frequency
    used (rounded to that grid), and the PCM as (left, right) list pairs. Right is the left inverted."""
    span = cycle * FRAMES
    k = max(1, round(hz * span / 44100))
    amp = 32767 * 10 ** (level_db / 20)
    pcm = []
    for p in range(cycle):
        left = [int(round(amp * math.sin(2 * math.pi * k * (p * FRAMES + i) / span))) for i in range(FRAMES)]
        pcm.append((left, [-v for v in left]))
    return k * 44100 / span, pcm


def write_caf(path, packets):
    """packets as a CAF file ffmpeg reads (alac_test.c caf_write() is the same layout)."""
    def chunk(cid, body):
        return cid + struct.pack(">q", len(body)) + body
    desc = struct.pack(">d4sIIIII", 44100.0, b"alac", 0, 0, FRAMES, 2, 0)
    kuki = struct.pack(">IBBBBBBHII", FRAMES, 0, 16, PB, MB, KB, 2, 255, 0, 0) + struct.pack(">I", 44100)
    sizes = b""
    for p in packets:
        v, t = len(p), [len(p) & 0x7F]
        while v >> 7:
            v >>= 7
            t.append((v & 0x7F) | 0x80)
        sizes += bytes(reversed(t))
    pakt = struct.pack(">qqii", len(packets), len(packets) * FRAMES, 0, 0) + sizes
    data = struct.pack(">I", 1) + b"".join(packets)
    with open(path, "wb") as f:
        f.write(b"caff\0\1\0\0" + chunk(b"desc", desc) + chunk(b"kuki", kuki) + chunk(b"pakt", pakt) + chunk(b"data", data))
