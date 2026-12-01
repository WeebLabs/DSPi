#!/usr/bin/env python3
"""Read the DTS stage profiler (DIAG.DTS_PROF*, DSPI_AC3_BENCH builds) as a table
of cycles per frame and share of core 0.

  dts_prof.py bench [--passes N] [--codec ac3|dts]   run a bench, report its stages
  dts_prof.py live [--seconds S]   reset, sample decode_cpu_pct for S seconds, report
  dts_prof.py grab [--frames F] [--passes N]   bench F live AC-3 frames, N passes each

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
CMD_RUN, CMD_RESULT, CMD_PROF, CMD_INFO, CMD_RESET, CMD_IRQ = 0x60, 0x61, 0x62, 0x63, 0x64, 0x65
CMD_BS_STATUS = 0x28   # INPUT.SPDIF_RX_BITSTREAM_STATUS: byte 12 decode_cpu_pct, 15 late blocks
STAGES = ("stream_check", "frame_header", "subframe_hdr", "ext_huff", "ext_block", "ext_raw",
          "ext_zero", "dequant", "adpcm", "vq", "dsync", "joint", "pred_hist", "qmf_pair",
          "qmf_dct", "qmf_hist", "qmf_fir", "lfe", "subframe_ftr", "sumdiff", "output",
          "BLOCK", "DECODE_DUE", "DECODE_IDLE", "DRAIN", "CAPTURE",
          "a3_check", "a3_crc", "a3_frame", "a3_side", "a3_exp", "a3_ba_params", "a3_bitalloc",
          "a3_dmix_coeff", "a3_mant", "a3_cpl", "a3_zero", "a3_remat", "a3_lfe", "a3_imdct",
          "a3_imdct_pre", "a3_imdct_fft", "a3_imdct_post", "a3_imdct_256", "A3_BLOCK", "ROWMAP")
# AC-3 stages inside ac3_decoder_block; the nested IMDCT parts are inside lfe and imdct.
A3_IN_BLOCK = ("a3_side", "a3_exp", "a3_ba_params", "a3_bitalloc", "a3_dmix_coeff", "a3_mant",
               "a3_cpl", "a3_zero", "a3_remat", "a3_lfe", "a3_imdct")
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
        lo, hi, calls, units, mn, mx, ilo, ihi, xa, xh = struct.unpack(
            "<10I", retry(d.get, DIAG, CMD_PROF, off | i, 40))
        st[name] = dict(cyc=lo | hi << 32, calls=calls, units=units, min=mn, max=mx,
                        irq=ilo | ihi << 32, xacc=xa, xhit=xh)
    b = retry(d.get, DIAG, CMD_INFO, 1 if bench else 0, 64)
    n, clk = struct.unpack_from("<II", b, 0)
    xip = struct.unpack_from("<6I", b, 8)
    meter_us, bc_lo, bc_hi, bframes, bmin = struct.unpack_from("<IIIII", b, 32)
    if n != len(STAGES):
        sys.exit(f"firmware has {n} stages, this tool knows {len(STAGES)}")
    ilo, ihi, irq_n = struct.unpack_from("<III", b, 52)
    vec = {}
    for v in range(16 + 52):
        c, n = struct.unpack("<II", retry(d.get, DIAG, CMD_IRQ, off | v, 8))
        if n:
            vec[v] = (c, n)
    info = dict(clk=clk, xip=xip, meter_us=meter_us, bench_cyc=bc_lo | bc_hi << 32,
                bench_frames=bframes, bench_min_sum=bmin, irq=ilo | ihi << 32, irq_n=irq_n, vec=vec)
    return st, info


def report(st, info, frames, pct_of):
    clk = info["clk"]
    print(f"clk_sys {clk / 1e6:.1f} MHz, {frames:.1f} frames")
    print(f"{'stage':14} {'cyc/frame':>10} {'% core':>7} {'calls':>8} {'units/fr':>9} "
          f"{'mean/call':>10} {'min':>9} {'max':>9} {'irq/fr':>8} {'xacc/fr':>9} {'xmiss/fr':>8}")
    for name in STAGES:
        s = st[name]
        if not s["calls"]:
            continue
        print(f"{name:14} {s['cyc'] / frames:10.0f} {pct_of(s['cyc']):7.2f} {s['calls']:8d} "
              f"{s['units'] / frames:9.1f} {s['cyc'] / s['calls']:10.0f} {s['min']:9d} {s['max']:9d} "
              f"{s['irq'] / frames:8.0f} {s['xacc'] / frames:9.1f} {(s['xacc'] - s['xhit']) / frames:8.1f}")
    a3 = st["A3_BLOCK"]["cyc"]
    if a3:
        inner = sum(st[n]["cyc"] for n in A3_IN_BLOCK)
        print(f"sum of AC-3 in-block stages / A3_BLOCK = {inner / a3:.4f}")
    if info["irq_n"]:
        print(f"handlers in decode windows: {info['irq'] / frames:.0f} cyc/frame, "
              f"{info['irq_n'] / frames:.1f} entries/frame, {pct_of(info['irq']):.2f} % core")
        for v, (c, n) in sorted(info["vec"].items(), key=lambda kv: -kv[1][0]):
            print(f"  exception {v:3d} (IRQ {v - 16:3d}): {c / frames:9.0f} cyc/frame, {n / frames:7.2f} /frame, "
                  f"{c / n:7.0f} cyc each")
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


def frames_of(st):
    if st["A3_BLOCK"]["calls"]:
        return st["A3_BLOCK"]["calls"] / 6
    return st["BLOCK"]["calls"] / 2


def bench(d, passes, codec=1):
    d.set(DIAG, CMD_RUN, 0, struct.pack("<BI", codec, passes))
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
    print(f"bench codec {codec}: ram_hot {ram_hot}, {fc} frames x {passes} passes, errors {errs}, "
          f"checksum 0x{cks:08x} vs 0x{exp:08x} {'OK' if ok else 'MISMATCH'}")
    fps = 48000 / (1536 if codec != 1 else 512)
    us = total_us / nfr
    print(f"time_us_32: {us:.1f} us/frame = {100 * us * fps / 1e6:.2f} % of a core; "
          f"header {hdr_us / nfr:.1f} us, blocks {blk_us / nfr:.1f} us per frame")
    st, info = read_all(d, True)
    frames = frames_of(st)
    report(st, info, frames, lambda c: 100.0 * c / frames * fps / info["clk"])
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
    frames = frames_of(st)
    report(st, info, frames, lambda c: 100.0 * c / (el * info["clk"]))
    due = st["DECODE_DUE"]["cyc"] + st["DECODE_IDLE"]["cyc"]
    print(f"decode_due total {100.0 * due / (el * info['clk']):.2f} % of the window, "
          f"{due / frames:.0f} cyc/frame (frames/s {frames / el:.2f})")


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="mode", required=True)
    b = sub.add_parser("bench")
    b.add_argument("--passes", type=int, default=50)
    b.add_argument("--codec", choices=("ac3", "dts"), default="dts")
    lv = sub.add_parser("live")
    lv.add_argument("--seconds", type=float, default=30)
    g = sub.add_parser("grab")
    g.add_argument("--passes", type=int, default=20)
    g.add_argument("--frames", type=int, default=1)
    a = ap.parse_args()
    d = dp.Device(2000)
    if a.mode == "bench":
        bench(d, a.passes, 0 if a.codec == "ac3" else 1)
    elif a.mode == "grab":
        for i in range(a.frames):
            print(f"=== live frame {i}")
            bench(d, a.passes, 2)
            time.sleep(1.0)
    else:
        live(d, a.seconds)


if __name__ == "__main__":
    main()
