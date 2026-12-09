#!/usr/bin/env python3
"""SBC decode timing on the target (DSPI_RADIO_BENCH; bluetooth_audio_subplan.md stage 1).
  sbc_bench.py [--passes N] [--prof]: DIAG.RADIO_SBC_BENCH over the 24 generated bitpool-53 frames;
  --prof adds the stage cycles of DIAG.RADIO_SBC_PROF (DSPI_SBC_PROF builds only)"""
from __future__ import annotations

import argparse
import struct
import sys
import time
from pathlib import Path

DIAG_SBC = 0xF07C
DIAG_SBC_PROF = 0xF081
STAGES = ("frame begin", "bit allocation", "unpack + dequant", "joint stereo", "matrixing (DCT)", "window + output")
LAPS = (2, 1, 16, 16, 16, 16)   # laps closing each stage per bench frame (16 blocks)
FRAME_MS = 128 / 44.1   # 16 blocks x 8 subbands at 44.1 kHz


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--passes", type=int, default=10, help="passes over the 24 frames (1..255)")
    ap.add_argument("--prof", action="store_true", help="print the stage cycles per frame (DSPI_SBC_PROF)")
    ap.add_argument("--lap", choices=("flash", "ram"), default="flash",
                    help="where the block code runs, for the net figures (default flash)")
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
    if a.prof:
        print_prof(dev, a.lap)
    return 0 if st == 2 and ok and frames == 24 * passes else 1


# Per frame averages. "net" takes off one lap per lap the stage holds: RAM cost for the frame begin,
# --lap for the block stages. "other" is call cycles no stage holds (calls, dispatch, returns).
def print_prof(dev, lap_at):
    for kind, name in ((1, "PCM16"), (0, "Q31")):
        r = dev.pget(DIAG_SBC_PROF, addr=kind, length=92)
        nst = r[0]
        hz, frames, fmin, fmax = struct.unpack_from("<4I", r, 4)
        total, = struct.unpack_from("<Q", r, 20)
        st = struct.unpack_from(f"<{nst}Q", r, 28)
        xacc, xhit, lap, lap_ram = struct.unpack_from("<4I", r, 76)
        if not frames:
            print(f"{name}: no frames")
            continue
        cyc_us = hz / 1e6
        avg = total / frames
        print(f"{name} frames {frames} at {hz / 1e6:.1f} MHz: {avg:.0f} cycles per frame ({avg / cyc_us:.1f} us), "
              f"min {fmin} max {fmax}; lap {lap} cycles in flash, {lap_ram} in RAM; XIP per frame {xacc / frames:.0f} accesses, "
              f"{(xacc - xhit) / frames:.1f} misses")
        cost = lap if lap_at == "flash" else lap_ram
        net = 0
        for i, v in enumerate(st):
            n = v / frames - (LAPS[i] * (lap_ram if i < 2 else cost) if i < len(LAPS) else 0)
            net += n
            print(f"  {STAGES[i] if i < len(STAGES) else i:<18} {v / frames:9.0f} cycles  {100 * v / total:5.1f} %"
                  f"   net {n:7.0f}")
        print(f"  {'other':<18} {(total - sum(st)) / frames:9.0f} cycles  {100 * (total - sum(st)) / total:5.1f} %")
        print(f"  {'stages net of laps':<18} {net:9.0f} cycles ({net / cyc_us:.1f} us)")


if __name__ == "__main__":
    sys.exit(main())
