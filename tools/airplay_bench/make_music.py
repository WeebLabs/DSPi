#!/usr/bin/env python3
"""Seeded synthetic music as 352-frame ALAC packets from afconvert, one slice per file, for raop_client.py --alac.

Writes [u16 LE length][packet] records plus OUT.s16 (the PCM) for bit-exact host checks. Needs numpy and macOS.
  make_music.py OUT.bin [--seconds 12] [--noise 0.0016] [--seed 7]
"""
import argparse
import os
import struct
import subprocess
import sys
import tempfile
import wave

import numpy as np

RATE, FRAMES = 44100, 352


def synth(seconds, noise, seed):
    rng = np.random.default_rng(seed)
    n = int(seconds * RATE) // FRAMES * FRAMES
    t = np.arange(n) / RATE
    out = np.zeros((n, 2))
    chords = [(220.0, 277.18, 329.63, 440.0), (196.0, 246.94, 293.66, 392.0), (174.61, 220.0, 261.63, 349.23),
              (164.81, 207.65, 246.94, 329.63)]
    bar = 2.0
    for ci in range(int(seconds / bar) + 1):
        a, b = int(ci * bar * RATE), min(n, int((ci + 1) * bar * RATE))
        if a >= n:
            break
        tt = t[a:b] - t[a]
        env = np.minimum(1.0, tt / 0.02) * np.exp(-tt * 0.6)
        for vi, f in enumerate(chords[ci % len(chords)]):
            pan = 0.2 + 0.6 * vi / 3
            for h in range(1, 10):
                amp = 0.05 / h ** 1.2
                for ch, det in ((0, 1.0), (1, 1.0015)):
                    g = (1 - pan) if ch == 0 else pan
                    out[a:b, ch] += g * amp * env * np.sin(2 * np.pi * f * det * h * tt + vi + h)
        bass = chords[ci % len(chords)][0] / 2
        for h in range(1, 6):
            out[a:b, :] += (0.12 / h) * np.exp(-tt * 1.5)[:, None] * np.sin(2 * np.pi * bass * h * tt)[:, None]
    for k in range(int(seconds / 0.25)):   # drums: noise bursts on the beat, a low thump every bar
        a = int(k * 0.25 * RATE)
        m = min(n - a, int(0.18 * RATE))
        if m <= 0:
            break
        d = np.exp(-np.arange(m) / (0.03 * RATE))
        out[a:a + m, :] += (0.012 if k % 2 else 0.006) * d[:, None] * rng.standard_normal((m, 2))
        if k % 8 == 0:
            out[a:a + m, :] += 0.4 * d[:, None] * np.sin(2 * np.pi * 55 * np.arange(m) / RATE)[:, None]
    bed = np.cumsum(rng.standard_normal((n, 2)), axis=0)   # brown noise, high-passed, then white on top
    bed -= np.convolve(bed[:, 0], np.ones(64) / 64, "same")[:, None] * [1, 0] + \
        np.convolve(bed[:, 1], np.ones(64) / 64, "same")[:, None] * [0, 1]
    bed /= np.max(np.abs(bed)) + 1e-9
    out += noise * (bed + 0.5 * rng.standard_normal((n, 2)))
    out *= 0.9 / np.max(np.abs(out))
    return np.round(out * 32767).astype("<i2")


def packet_of(caf):
    """The one ALAC packet of a single-packet CAF (size from the pakt table)."""
    b = open(caf, "rb").read()
    at, data, pakt = 8, None, None
    while at + 12 <= len(b):
        cid, ln = b[at:at + 4], struct.unpack(">q", b[at + 4:at + 12])[0]
        body = b[at + 12:at + 12 + ln]
        if cid == b"data":
            data = body[4:]
        elif cid == b"pakt":
            pakt = body
        at += 12 + ln
    p, v, j = pakt[24:], 0, 0
    while True:
        c = p[j]
        v, j = (v << 7) | (c & 0x7F), j + 1
        if not c & 0x80:
            return data[:v]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--noise", type=float, default=0.0016)
    ap.add_argument("--seed", type=int, default=7)
    a = ap.parse_args()
    pcm = synth(a.seconds, a.noise, a.seed)
    root, _ = os.path.splitext(a.out)
    pcm.tofile(root + ".s16")
    recs, sizes = [], []
    with tempfile.TemporaryDirectory() as tmp:
        for i in range(len(pcm) // FRAMES):
            w, c = os.path.join(tmp, "s.wav"), os.path.join(tmp, "s.caf")
            with wave.open(w, "wb") as f:
                f.setnchannels(2)
                f.setsampwidth(2)
                f.setframerate(RATE)
                f.writeframes(pcm[i * FRAMES:(i + 1) * FRAMES].tobytes())
            subprocess.run(["afconvert", "-f", "caff", "-d", "alac", w, c], check=True, capture_output=True)
            p = packet_of(c)
            recs.append(struct.pack("<H", len(p)) + p)
            sizes.append(len(p))
    open(a.out, "wb").write(b"".join(recs))
    print(f"{a.out}: {len(sizes)} packets, mean {sum(sizes) / len(sizes):.0f} B, min {min(sizes)}, max {max(sizes)}, "
          f"escapes {sum(s >= 1416 for s in sizes)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
