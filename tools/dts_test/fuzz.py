#!/usr/bin/env python3
"""Differential fuzz against stock libdca: random bit flips in single frames,
each decoded fresh by the port and by stock; every block the port accepts must
match stock bit for bit (README.md, "Coverage").
Usage: fuzz.py dts_test_ds stock_test workdir cases seed vector.dts [...]"""

import random
import subprocess
import sys
from pathlib import Path

BLOCK_BYTES = 256 * 6 * 4


def frames(data):
    pos = 0
    while pos + 16 <= len(data):
        hdr = int.from_bytes(data[pos:pos + 8], "big")
        fsize = ((hdr >> (64 - 46 - 14)) & 0x3FFF) + 1
        yield data[pos:pos + fsize]
        pos += fsize


def main():
    ours, stock, work, cases, seed = sys.argv[1:6]
    work = Path(work)
    rng = random.Random(int(seed))
    pool = [f for v in sys.argv[6:] for f in frames(Path(v).read_bytes())]
    accepted = blocks = rejected = 0
    for case in range(int(cases)):
        frame = bytearray(rng.choice(pool))
        nbits = len(frame) * 8
        for _ in range(rng.choice((1, 1, 2, 3, 8))):
            # Bias to the headers and side info; keep sync, NBLKS and FSIZE.
            b = rng.randrange(32, min(nbits, 2400) if rng.random() < 0.8 else nbits)
            if 39 <= b < 60:
                continue
            frame[b // 8] ^= 0x80 >> (b % 8)
        src = work / "fuzz.dts"
        src.write_bytes(bytes(frame))
        subprocess.run([ours, "decode", str(src), str(work / "fuzz_d.f32"), "--raw"],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        a = (work / "fuzz_d.f32").read_bytes() if (work / "fuzz_d.f32").exists() else b""
        if not a:
            rejected += 1
            continue
        r = subprocess.run([stock, str(src), str(work / "fuzz_s.f32")],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        s = (work / "fuzz_s.f32").read_bytes() if r.returncode >= 0 else b""
        if s[:len(a)] != a:
            print("FAIL case %d: port and stock differ (frame kept in %s)" % (case, src))
            (work / ("fuzz_fail_%d.dts" % case)).write_bytes(bytes(frame))
            return 1
        accepted += 1
        blocks += len(a) // BLOCK_BYTES
    print("PASS fuzz: %d frames matched stock (%d blocks), %d rejected by the port"
          % (accepted, blocks, rejected))
    return 0


if __name__ == "__main__":
    sys.exit(main())
