#!/usr/bin/env python3
"""SBC decode timing on the target (DSPI_RADIO_BENCH; bluetooth_audio_subplan.md stage 1).
  sbc_bench.py [--passes N]: DIAG.RADIO_SBC_BENCH over the 24 generated bitpool-53 frames"""
from __future__ import annotations

import argparse
import struct
import sys
import time
from pathlib import Path

DIAG_SBC = 0xF07C
FRAME_MS = 128 / 44.1   # 16 blocks x 8 subbands at 44.1 kHz


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--passes", type=int, default=10, help="passes over the 24 frames (1..255)")
    a = ap.parse_args(argv)
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from tools.dspi_test.device import DspiDevice
    dev = DspiDevice()
    dev.pset(DIAG_SBC, bytes([max(1, min(255, a.passes))]))
    t0 = time.monotonic()
    while True:
        r = dev.pget(DIAG_SBC, length=32)
        if r[0] != 1 or time.monotonic() - t0 > 30:
            break
        time.sleep(0.05)
    st, ok, passes, done = r[0:4]
    frames, cpu, steps, wall = struct.unpack_from("<4I", r, 4)
    fmin, fmax, bworst, sworst = struct.unpack_from("<4H", r, 20)
    avg = cpu / frames if frames else 0
    print(f"state {st} checksum {'match' if ok else 'MISMATCH'} passes {done}/{passes} frames {frames} "
          f"steps {steps} wall {wall / 1000:.1f} ms")
    print(f"per frame: avg {avg:.0f} us, min {fmin} us, max {fmax} us ({100 * avg / 1000 / FRAME_MS:.1f} % of one "
          f"core in real time); worst block {bworst} us, worst step {sworst} us")
    return 0 if st == 2 and ok and frames == 24 * passes else 1


if __name__ == "__main__":
    sys.exit(main())
