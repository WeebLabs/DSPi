#!/usr/bin/env python3
"""Run the on-device AC-3 or DTS core decode bench and print the result in
CPU terms.

Needs a DSPI_AC3_BENCH firmware (build-rp2350-ac3bench*) and pyusb, like
tools/dspi_poke.  Starts a run of N passes over the embedded frame set of the
chosen codec with DIAG.AC3_BENCH_RUN, polls DIAG.AC3_BENCH_RESULT until it
finishes, then reports microseconds per frame and the share of one core that
real-time decode would take.  Paged protocol (firmware 1.1.7 and later) only.

Usage: bench_poll.py [--passes N] [--codec ac3|dts]
"""

import argparse
import struct
import sys
import time

import usb.core

VID, PID = 0x2E8B, 0xFEAA
VENDOR_IFACE = 2
BM_VENDOR_IN = 0xC1          # device -> host, vendor, interface
BM_VENDOR_OUT = 0x41         # host -> device, vendor, interface
SYS_PAGE, DIAG_PAGE = 0x01, 0xF0
CMD_PROTOCOL_INFO, CMD_PAGE_COMMANDS = 0x10, 0x12
CMD_BENCH_RUN, CMD_BENCH_RESULT = 0x60, 0x61   # DIAG.AC3_BENCH_RUN / _RESULT
FMT = "<BBBBIIIIIIIIIIBBH"   # Ac3BenchResult, 48 bytes
FIELDS = ("state", "ram_hot", "frames", "checksum_ok", "passes", "total_us",
          "min_frame_us", "max_frame_us", "header_us", "block_us", "sys_clk_hz",
          "checksum", "expected", "errors", "codec", "blocks_per_frame", "frame_samples")
CODECS = {"ac3": 0, "dts": 1}
NOT_BENCH = ("this firmware is not a decode bench build: DIAG.AC3_BENCH_RUN is absent.  "
             "Configure with -DDSPI_AC3_BENCH=ON (build-rp2350-ac3bench) and flash that build.")


def is_stall(e):
    return getattr(e, "errno", None) == 32 or "pipe" in str(e).lower()


def get(dev, page, cmd, addr, n):
    wi = (page << 8) | VENDOR_IFACE
    return bytes(dev.ctrl_transfer(BM_VENDOR_IN, cmd, addr, wi, n, timeout=2000))


def put(dev, page, cmd, addr, payload):
    wi = (page << 8) | VENDOR_IFACE
    dev.ctrl_transfer(BM_VENDOR_OUT, cmd, addr, wi, payload, timeout=2000)


def probe(dev):
    """PROTOCOL_INFO first (older firmware ignores the page), then the DIAG page bitmap."""
    try:
        r = get(dev, SYS_PAGE, CMD_PROTOCOL_INFO, 0, 16)
    except usb.core.USBError as e:
        if is_stall(e):
            sys.exit("the device STALLed SYS.PROTOCOL_INFO: firmware 1.1.6 or older, which "
                     "has no paged protocol and no decode bench.")
        sys.exit(f"USB error on the SYS.PROTOCOL_INFO probe: {e}")
    if r[:4] != b"DSPi":
        sys.exit(f"SYS.PROTOCOL_INFO without the DSPi magic ({r.hex(' ')}); refusing")
    try:
        bm = get(dev, SYS_PAGE, CMD_PAGE_COMMANDS, DIAG_PAGE, 64)
    except usb.core.USBError as e:
        if is_stall(e):
            sys.exit(NOT_BENCH)   # VC_ERR_ADDRESS: no DIAG page on this build
        sys.exit(f"USB error reading SYS.PAGE_COMMANDS: {e}")
    # The SET bitmap is the second 32 bytes.
    if not bm[32 + (CMD_BENCH_RUN >> 3)] >> (CMD_BENCH_RUN & 7) & 1:
        sys.exit(NOT_BENCH)


def read(dev):
    buf = get(dev, DIAG_PAGE, CMD_BENCH_RESULT, 0, 48)
    if len(buf) != 48:
        sys.exit("DIAG.AC3_BENCH_RESULT returned %d bytes, expected 48" % len(buf))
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
    probe(dev)

    put(dev, DIAG_PAGE, CMD_BENCH_RUN, 0, struct.pack("<BI", codec, a.passes))
    # The run blocks the main loop, so poll gently.
    for _ in range(200):
        time.sleep(0.1)
        r = read(dev)
        if r["state"] == 2 and r["passes"] == a.passes:
            break
    else:
        sys.exit("bench did not finish")
    if r["codec"] != codec:
        sys.exit("firmware ran codec %d, asked for %d" % (r["codec"], codec))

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
