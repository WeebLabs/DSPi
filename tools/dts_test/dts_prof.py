#!/usr/bin/env python3
"""Read the DTS stage profiler (DIAG.DTS_PROF*, DSPI_AC3_BENCH builds) as a table
of cycles per frame and share of core 0.

  dts_prof.py bench [--passes N]   run the DTS bench, report its stages
  dts_prof.py live [--seconds S]   reset, sample decode_cpu_pct for S seconds, report

Needs pyusb and tools/dspi_poke.  Stage order matches firmware/DSPi/dts_prof.h.
"""

import argparse
import os
import struct
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "dspi_poke"))
import dspi_poke as dp  # noqa: E402

DIAG, INPUT = 0xF0, 0x03
CMD_RUN, CMD_RESULT, CMD_PROF, CMD_INFO, CMD_RESET = 0x60, 0x61, 0x62, 0x63, 0x64
CMD_BS_STATUS = 0x28   # INPUT.SPDIF_RX_BITSTREAM_STATUS: byte 12 decode_cpu_pct, 15 late blocks
STAGES = ("stream_check", "frame_header", "subframe_hdr", "ext_huff", "ext_block", "ext_raw",
          "ext_zero", "dequant", "adpcm", "vq", "dsync", "joint", "pred_hist", "qmf_pair",
          "qmf_dct", "qmf_hist", "qmf_fir", "lfe", "subframe_ftr", "sumdiff", "output",
          "BLOCK", "DECODE_DUE", "DECODE_IDLE", "DRAIN", "CAPTURE")
# Stages inside dts_decoder_block; their sum against BLOCK shows the probe's own cost.
IN_BLOCK = ("subframe_hdr", "ext_huff", "ext_block", "ext_raw", "ext_zero", "dequant", "adpcm",
            "vq", "dsync", "joint", "pred_hist", "qmf_pair", "qmf_dct", "qmf_hist", "qmf_fir",
            "lfe", "subframe_ftr", "sumdiff", "output")
FRAMES_PER_S = 48000 / 512


def retry(fn, *a):
    for i in range(6):
        try:
            return fn(*a)
        except Exception as e:  # the bench blocks the loop; transfers time out meanwhile
            err = e
            time.sleep(0.3)
    raise err


def read_all(d, bench):
    off = 0x100 if bench else 0
    st = {}
    for i, name in enumerate(STAGES):
        lo, hi, calls, units, mn, mx = struct.unpack("<IIIIII", retry(d.get, DIAG, CMD_PROF, off | i, 24))
        st[name] = dict(cyc=lo | hi << 32, calls=calls, units=units, min=mn, max=mx)
    b = retry(d.get, DIAG, CMD_INFO, 1 if bench else 0, 52)
    n, clk = struct.unpack_from("<II", b, 0)
    xip = struct.unpack_from("<6I", b, 8)
    meter_us, bc_lo, bc_hi, bframes, bmin = struct.unpack_from("<IIIII", b, 32)
    if n != len(STAGES):
        sys.exit(f"firmware has {n} stages, this tool knows {len(STAGES)}")
    info = dict(clk=clk, xip=xip, meter_us=meter_us, bench_cyc=bc_lo | bc_hi << 32,
                bench_frames=bframes, bench_min_sum=bmin)
    return st, info


def report(st, info, frames, pct_of):
    clk = info["clk"]
    print(f"clk_sys {clk / 1e6:.1f} MHz, {frames:.1f} frames")
    print(f"{'stage':14} {'cyc/frame':>10} {'% core':>7} {'calls':>8} {'units/fr':>9} "
          f"{'mean/call':>10} {'min':>9} {'max':>9}")
    for name in STAGES:
        s = st[name]
        if not s["calls"]:
            continue
        print(f"{name:14} {s['cyc'] / frames:10.0f} {pct_of(s['cyc']):7.2f} {s['calls']:8d} "
              f"{s['units'] / frames:9.1f} {s['cyc'] / s['calls']:10.0f} {s['min']:9d} {s['max']:9d}")
    inner = sum(st[n]["cyc"] for n in IN_BLOCK)
    blk = st["BLOCK"]["cyc"]
    if blk:
        print(f"sum of in-block stages / BLOCK = {inner / blk:.4f} "
              f"(frame_header + BLOCK = {(st['frame_header']['cyc'] + blk) / frames:.0f} cyc/frame)")
    names = ("frame_begin", "block", "decode_due")
    for w in range(3):
        acc, hit = info["xip"][2 * w], info["xip"][2 * w + 1]
        if acc:
            print(f"XIP {names[w]:11}: {acc / frames:9.1f} acc/frame, {(acc - hit) / frames:8.1f} "
                  f"miss/frame, hit {100.0 * hit / acc:.2f} %")


def bench(d, passes):
    d.set(DIAG, CMD_RUN, 0, struct.pack("<BI", 1, passes))
    for _ in range(300):
        time.sleep(0.2)
        try:
            r = d.get(DIAG, CMD_RESULT, 0, 48)
        except Exception:
            continue
        state, ram_hot, fc, ok = r[0], r[1], r[2], r[3]
        p, total_us = struct.unpack_from("<II", r, 4)
        if state == 2 and p == passes:
            break
    else:
        sys.exit("bench did not finish")
    hdr_us, blk_us, clk, cks, exp, errs = struct.unpack_from("<IIIIII", r, 20)
    nfr = fc * passes
    print(f"DTS bench: ram_hot {ram_hot}, {fc} frames x {passes} passes, errors {errs}, "
          f"checksum 0x{cks:08x} vs 0x{exp:08x} {'OK' if ok else 'MISMATCH'}")
    us = total_us / nfr
    print(f"time_us_32: {us:.1f} us/frame = {100 * us * FRAMES_PER_S / 1e6:.2f} % of a core; "
          f"header {hdr_us / nfr:.1f} us, blocks {blk_us / nfr:.1f} us per frame")
    st, info = read_all(d, True)
    frames = st["BLOCK"]["calls"] / 2
    report(st, info, frames, lambda c: 100.0 * c / frames * FRAMES_PER_S / info["clk"])
    if info["bench_frames"]:
        mean = info["bench_cyc"] / info["bench_frames"]
        per_pass_min = info["bench_min_sum"] / fc
        print(f"frame cycles, passes 2+: mean {mean:.0f}, mean of per-frame minima {per_pass_min:.0f}, "
              f"excess {100 * (mean - per_pass_min) / mean:.2f} %")


def live(d, seconds):
    d.set(DIAG, CMD_RESET, 0, b"")
    t0 = time.time()
    pcts = []
    while time.time() - t0 < seconds:
        s = retry(d.get, INPUT, CMD_BS_STATUS, 0, 16)
        pcts.append(s[12])
        time.sleep(0.5)
    st, info = read_all(d, False)
    el = time.time() - t0
    s = retry(d.get, INPUT, CMD_BS_STATUS, 0, 16)
    print(f"live window {el:.1f} s, stream type {s[1]}, Pd {struct.unpack_from('<H', s, 4)[0]} bits, "
          f"late_blocks {s[15]}")
    print(f"decode_cpu_pct samples: n {len(pcts)}, min {min(pcts)}, mean {sum(pcts) / len(pcts):.2f}, "
          f"max {max(pcts)}")
    print(f"meter busy time: {info['meter_us'] / 1e4 / el:.2f} % of the window")
    frames = st["BLOCK"]["calls"] / 2
    report(st, info, frames, lambda c: 100.0 * c / (el * info["clk"]))
    due = st["DECODE_DUE"]["cyc"] + st["DECODE_IDLE"]["cyc"]
    print(f"decode_due total {100.0 * due / (el * info['clk']):.2f} % of the window "
          f"(blocks/s {st['BLOCK']['calls'] / el:.1f})")


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="mode", required=True)
    b = sub.add_parser("bench")
    b.add_argument("--passes", type=int, default=50)
    lv = sub.add_parser("live")
    lv.add_argument("--seconds", type=float, default=30)
    a = ap.parse_args()
    d = dp.Device(2000)
    if a.mode == "bench":
        bench(d, a.passes)
    else:
        live(d, a.seconds)


if __name__ == "__main__":
    main()
