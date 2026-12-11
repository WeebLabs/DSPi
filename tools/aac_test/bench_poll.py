#!/usr/bin/env python3
"""AAC-LC decode timing on the target (DSPI_AAC_BENCH; bluetooth_aac_plan.md Phase 2).
  bench_poll.py [--passes N] [--frames]: runs DIAG.AAC_BENCH over the embedded Apple 256 kbit/s
  frames, then prints cycles per stage, us at the device clock and % of core 0 at 307.2 MHz."""
from __future__ import annotations

import argparse
import struct
import sys
import time
from pathlib import Path

DIAG_AAC_BENCH, DIAG_AAC_STAGE, DIAG_AAC_FRAMES = 0xF066, 0xF067, 0xF068
RESULT_LEN = 152
STAGES = ("LATM + frame begin", "element side info", "Huffman + dequant", "stereo, PNS, zero bands", "TNS",
          "pre-rot + 1st FFT stage", "FFT, short-window IMDCT", "bit reversal + post-rot", "window, overlap, PCM16",
          "overlap save")
CALLS = ("LATM + begin", "element step", "spectrum step", "TNS step", "IMDCT step", "output run")
VECTORS = ("Apple 256 kbit/s VBR", "Apple 256 kbit/s CBR")   # CMakeLists.txt order
STATES = ("idle", "loading tables", "decoding", "done", "aborted (S/PDIF took the input)")
FRAME_US = 1024 / 44100 * 1e6   # 23.22 ms
REF_HZ = 307.2e6


def parse(r):
    f = {}
    (f["state"], f["ok"], f["passes"], f["done"], f["vectors"], f["stages"], f["out_run"]) = struct.unpack_from("<6BH", r, 0)
    (f["hz"], f["errors"], f["calls"], f["steps"], f["wall_us"]) = struct.unpack_from("<5I", r, 8)
    f["step_worst_us"], f["frame_calls_max"] = struct.unpack_from("<2H", r, 28)
    (f["table_bytes"], f["table_cyc"], f["table_chunk"], f["xip_acc_k"], f["xip_miss"], f["laps"],
     f["lap_cyc"]) = struct.unpack_from("<7I", r, 32)
    f["record_max"], f["worst_frame"] = struct.unpack_from("<2H", r, 60)
    f["worst"] = struct.unpack_from("<6I", r, 64)
    f["vec"] = []
    for v in range(2):
        frames, s, exp, lo, hi, fmax, fmin, msum = struct.unpack_from("<8I", r, 88 + 32 * v)
        f["vec"].append(dict(frames=frames, sum=s, expected=exp, cyc=lo | hi << 32, fmax=fmax, fmin=fmin, min_sum=msum))
    return f


def pct(cyc):
    return 100.0 * cyc / (REF_HZ * FRAME_US / 1e6)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--passes", type=int, default=3, help="passes over all frames (1..255); 2 or more gives clean minima")
    ap.add_argument("--timeout", type=float, default=600, help="seconds to wait for the run")
    ap.add_argument("--frames", action="store_true", help="also print the slowest frames by their fewest cycles")
    a = ap.parse_args(argv)
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from tools.dspi_test.device import DspiDevice, PagedStall
    dev = DspiDevice()
    if 0x66 not in dev.paged_commands().get(0xF0, (set(), set()))[1]:
        sys.exit("this firmware has no DIAG.AAC_BENCH: flash a -DDSPI_AAC_BENCH=ON build (build-rp2350-aacbench)")
    try:
        dev.pset(DIAG_AAC_BENCH, bytes([max(1, min(255, a.passes))]))
    except PagedStall as e:
        sys.exit(f"DIAG.AAC_BENCH refused ({e.result}): a run is going, or S/PDIF holds codec_dec or the capture arena")
    t0, last = time.monotonic(), None
    while True:
        r = parse(dev.pget(DIAG_AAC_BENCH, length=RESULT_LEN))
        if r["state"] >= 3 or time.monotonic() - t0 > a.timeout:
            break
        if (r["state"], r["done"]) != last:
            print(f"  {STATES[r['state']]}, pass {r['done'] + 1} of {r['passes']} ...", flush=True)
            last = (r["state"], r["done"])
        time.sleep(0.25)
    if r["state"] != 3:
        sys.exit(f"bench ended {STATES[min(r['state'], 4)]} after {time.monotonic() - t0:.0f} s")

    mhz = r["hz"] / 1e6
    print(f"done: {r['done']} passes, clk_sys {mhz:.1f} MHz, {r['calls']} decoder calls in {r['steps']} job steps, "
          f"wall {r['wall_us'] / 1e6:.1f} s, failed frames {r['errors']}")
    good = True
    for i, v in enumerate(r["vec"][:r["vectors"]]):
        n = v["frames"] * r["done"]
        mean = v["cyc"] / n if n else 0
        cmin = v["min_sum"] / v["frames"] if v["frames"] else 0
        match = v["sum"] == v["expected"]
        good = good and match
        print(f"{VECTORS[i]}: {v['frames']} frames, PCM checksum 0x{v['sum']:08x} expected 0x{v['expected']:08x} "
              f"-> {'OK' if match else 'MISMATCH'}")
        print(f"  per frame: mean {mean:,.0f} cycles ({mean / mhz:.0f} us, {pct(mean):.2f} % of core 0 at 307.2 MHz), "
              f"mean of per-frame minima {cmin:,.0f} ({pct(cmin):.2f} %)")
        print(f"             worst {v['fmax']:,} cycles ({v['fmax'] / mhz:.0f} us, {pct(v['fmax']):.2f} %), "
              f"best {v['fmin']:,}")
    total = sum(v["cyc"] for v in r["vec"][:r["vectors"]])
    frames = sum(v["frames"] for v in r["vec"][:r["vectors"]]) * r["done"] - r["errors"]
    print(f"stages, both vectors, mean per frame ({frames} frames):")
    staged = 0
    for s in range(r["stages"]):
        lo, hi, smax, sframes = struct.unpack("<4I", dev.pget(DIAG_AAC_STAGE, addr=s, length=16))
        cyc = lo | hi << 32
        staged += cyc
        per = cyc / frames if frames else 0
        name = STAGES[s] if s < len(STAGES) else str(s)
        print(f"  {name:<26} {per:9,.0f} cycles {per / mhz:7.1f} us {pct(per):6.3f} %   worst frame {smax:9,}"
              f"   in {sframes} frames")
    other = (total - staged) / frames if frames else 0
    laps = r["laps"] * r["lap_cyc"] / frames if frames else 0
    print(f"  {'outside every lap':<26} {other:9,.0f} cycles (call entry and exit)")
    print(f"  profiler laps cost about {laps:,.0f} cycles per frame ({r['lap_cyc']} per lap), included above")
    print("longest single call, cycles (us):")
    for k, c in enumerate(r["worst"]):
        print(f"  {CALLS[k]:<14} {c:9,} ({c / mhz:6.1f} us)")
    print(f"  the longest of all was in frame {r['worst_frame']}; worst job step {r['step_worst_us']} us, "
          f"most calls in one frame {r['frame_calls_max']} (output in runs of {r['out_run']} pairs)")
    print(f"tables: {r['table_bytes']} B copied into codec_dec in {r['table_cyc']:,} cycles "
          f"({r['table_cyc'] / mhz:.0f} us), worst 1 KB chunk {r['table_chunk']:,} cycles")
    if frames:
        print(f"XIP inside decoder calls per frame: {r['xip_acc_k'] * 1024 / frames:,.0f} accesses, "
              f"{r['xip_miss'] / frames:,.1f} misses")
    if a.frames:
        mins, n = [], sum(v["frames"] for v in r["vec"][:r["vectors"]])
        for chunk in range((n + 63) // 64):
            mins += struct.unpack("<64I", dev.pget(DIAG_AAC_FRAMES, addr=chunk, length=256))
        mins = mins[:n]
        ranked = sorted((c, i) for i, c in enumerate(mins) if c != 0xFFFFFFFF)[::-1][:10]
        print("slowest frames by fewest cycles (global index: vector 0 first):")
        for c, i in ranked:
            print(f"  frame {i:4d}: {c:,} cycles ({pct(c):.2f} %)")
    print("PASS" if good and r["errors"] == 0 else "FAIL")
    return 0 if good and r["errors"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
