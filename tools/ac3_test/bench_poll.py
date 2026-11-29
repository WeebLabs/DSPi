#!/usr/bin/env python3
"""Run the on-device AC-3 or DTS core decode bench and print the result in
CPU terms.

Needs a DSPI_AC3_BENCH firmware (build-rp2350-ac3bench*) and pyusb, like
tools/dspi_poke.  Starts a run of N passes over the embedded frame set of
the chosen codec (wIndex 0 AC-3, 1 DTS), polls REQ_AC3_BENCH (0x9F) until it
finishes, then reports microseconds per frame and the share of one core that
real-time decode would take.

Usage: bench_poll.py [--passes N] [--codec ac3|dts]
"""

import argparse
import struct
import sys
import time

import usb.core

VID, PID = 0x2E8B, 0xFEAA
BM_VENDOR_IN = 0xC0
REQ_AC3_BENCH = 0x9F
FMT = "<BBBBIIIIIIIIIIBBH"   # Ac3BenchResult, 48 bytes (44 before DTS)
FIELDS = ("state", "ram_hot", "frames", "checksum_ok", "passes", "total_us",
          "min_frame_us", "max_frame_us", "header_us", "block_us", "sys_clk_hz",
          "checksum", "expected", "errors", "codec", "blocks_per_frame", "frame_samples")
CODECS = {"ac3": 0, "dts": 1}


def read(dev, wvalue=0, codec=0):
    buf = bytes(dev.ctrl_transfer(BM_VENDOR_IN, REQ_AC3_BENCH, wvalue, codec, 48, timeout=2000))
    if len(buf) == 44:
        # Firmware from before the DTS bench: AC-3 only.
        buf += struct.pack("<BBH", 0, 6, 1536)
    if len(buf) != 48:
        sys.exit("got %d bytes: not a DSPI_AC3_BENCH firmware?" % len(buf))
    return dict(zip(FIELDS, struct.unpack(FMT, buf)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--passes", type=int, default=50)
    ap.add_argument("--codec", choices=sorted(CODECS), default="ac3")
    a = ap.parse_args()
    codec = CODECS[a.codec]
    dev = usb.core.find(idVendor=VID, idProduct=PID)
    if dev is None:
        sys.exit("no DSPi found")

    read(dev, a.passes, codec)
    # The run blocks the main loop, so poll gently.
    for _ in range(200):
        time.sleep(0.1)
        r = read(dev)
        if r["state"] == 2 and r["passes"] == a.passes:
            break
    else:
        sys.exit("bench did not finish")
    if r["codec"] != codec:
        sys.exit("firmware ran codec %d, asked for %d: bench build without DTS?" % (r["codec"], codec))

    frames = r["frames"] * r["passes"]
    us_frame = r["total_us"] / frames
    mhz = r["sys_clk_hz"] / 1e6
    # Real-time budget at 48 kHz: 32 ms per AC-3 frame, 10.7 ms per DTS frame.
    rt_pct = 100.0 * us_frame / (r["frame_samples"] / 48000.0 * 1e6)
    print("codec %s, variant: %s, sys_clk %.1f MHz, %d frames x %d passes, errors %d"
          % (("AC-3", "DTS")[r["codec"]],
             ("XIP-only", "kernels in RAM", "kernels + parsers in RAM")[min(r["ram_hot"], 2)],
             mhz, r["frames"], r["passes"], r["errors"]))
    print("checksum: 0x%08x expected 0x%08x -> %s"
          % (r["checksum"], r["expected"], "OK" if r["checksum_ok"] else "MISMATCH"))
    print("per frame: mean %.0f us (min %d, max %d) = %.2f M cycles"
          % (us_frame, r["min_frame_us"], r["max_frame_us"], us_frame * mhz / 1e6))
    print("  header %.0f us, blocks %.0f us (%.0f us per block)"
          % (r["header_us"] / frames, r["block_us"] / frames,
             r["block_us"] / frames / r["blocks_per_frame"]))
    print("real-time share of one core at 48 kHz: %.1f %%" % rt_pct)
    return 0


if __name__ == "__main__":
    sys.exit(main())
