#!/usr/bin/env python3
"""aptX and aptX HD decode timing on the target (DSPI_APTX_BENCH, build-rp2350-aptxbench).
  bench_poll.py [--passes N] [--unit B] [--code-off C] [--state-off S] [--tab-off T] [--alt-code] [--alt-tab]
                [--alt-state] [--warm-xip] [--mask M] [--json PATH]: runs DIAG.APTX_BENCH over both embedded vectors in the selected variants,
  then prints cycles per stereo block (4 sample pairs), us, and the share of one core at 48 and 44.1 kHz. Min,
  max and the histogram are per timed call (B blocks), in cycles per block.
  bench_poll.py --micro [--json PATH]: runs every DIAG.APTX_MICRO probe and prints cycles per body."""
from __future__ import annotations

import argparse
import json
import struct
import sys
import time
from pathlib import Path

DIAG_BENCH, DIAG_RUN, DIAG_MICRO, DIAG_HIST = 0xF069, 0xF06A, 0xF06B, 0xF06C
STATES = ("idle", "running", "done")
BIN_CYC = 64
MICRO_NAMES = (
    "empty loop", "adds chain 16", "adds,adds 16 indep", "add.w,add.w indep", "movs,adds 16", "lsls,adds 16",
    "asrs,adcs 16", "asrs.w,adc.w #127", "cmp,it,movgt 16", "cmp,it,movgt.w", "cmp,itee,mov,cmn,rsb (clip)",
    "adds,it,addgt 16", "add.w,it,addgt.w", "ldr", "ldr,add.w", "ldr,adds 16", "ldrd", "ldrd,add.w",
    "ldr,use", "str", "str,add.w", "strd", "strd,add.w", "str,str,add.w", "b.w taken,add.w (aligned)",
    "b.w taken,nop,add.w straddling,nop", "add.w,nop,nop", "smlal chain", "lsls,lsrs 16", "eors.w asr,adc.w",
    "movs,movs 16", "adds #1,adds #1 16", "adds,adds 16 dependent", "ldr,ldr", "ldr,str", "str,ldr",
    "ldrd,strd", "strd,ldrd", "ldr high reg", "ldr.w", "tap (kernel)", "tap 16-bit rounding",
    "tap pair (kernel)", "tap pair, two str early", "tap pair, interleaved", "adds,lsls 16", "adds 16,add.w",
    "nop.n", "ldr,ldr,add.w", "ldrd,ldrd",
    "add.w lsl", "adds.w lsl", "eors.w lsl", "eors.w asr#32", "eor.w asr#31", "eors.w asr#31", "eors.w",
    "adds; sub.w shifted use", "adds; sub.w plain use", "adds; sub.w unshifted use", "adc.w; sub.w shifted use",
    "adc.w; sub.w plain use", "adc.w; add.w; sub.w shifted use", "sub.w; smlal use", "ssat", "usat", "sbfx", "pkhbt",
    "ssub16,sel", "smulbb", "mul", "smull; adds use lo", "smlal; adds use lo", "ldr; eor.w shifted use",
    "ldrd; eor.w shifted use", "sign: adds,asr.w,it,orrne", "sign: 16-bit before it", "sign: branchless",
    "OUT rounding", "asrs.w,adc.w (tap)", "ldr; add.w; eor shifted use", "ldrd; add.w; eor shifted use",
    "ldrd; use first", "ldrd; use second", "ldrd; add.w; use first", "smull,smlal", "mul; use", "ssat; use",
    "lsl.w; add.w shifted use", "add.w lsl; use", "cbz not taken", "cmp; bne.w taken", "cmp; bne.w not taken",
    "movw,movt", "str; adds", "strd,str", "ldr,ldr; use first", "ldrd; add.w; use", "ubfx; ldr indexed by it",
    "sub.w shifted; smlal use", "ldrd; add.w; use second", "smull; use hi", "smull; add.w; use lo",
    "smulbb; add.w; use", "adc.w lsl; add.w; ssat use", "adc.w lsl; ssat use", "lsls; sbcs #imm", "strd; ldr",
    "ldrb,ldrb,orr lsl", "two OUTs interleaved", "ldr; ldrd", "mul; add.w; use", "tap without eors asr",
    "tap pair without eors asr", "that pair, two str", "that pair, four ldr", "ldrd; 2 x add.w; use second",
    "smlal; add.w; use hi", "lsls; sbcs other regs", "lsls; sbcs reads it", "lsls; adds reads it",
    "asrs.w r12; adc.w writes r12", "asrs.w r2; adc.w writes r12", "asrs.w r12; add.w writes r12",
    "lsls; add.w; sbcs reads it", "lsl.w; adds reads it", "adds; adcs reads it",
    "sbcs.w #0x80000000", "subs.w #0x80000000", "sbc.w #0x80000000 (no flags)", "sbcs.w reg", "lsls; sbcs.w reg",
    "adcs.w #0x10000", "cmp.w #0x80000000", "sbcs.w #255",
    "sbcs.w reg lsl #31", "mov.w #0x300000", "and.w #0x00ff00ff", "rsb #0x3c0000", "add.w #0x10000 (no flags)",
    "lsls; sbcs lsl #31; adc lsl")


def parse(r):
    f = {}
    f["state"], f["ok"], f["passes"], f["done"], f["variants"], f["vectors"], f["hd_mask"], f["unit"] = r[:8]
    (f["hz"], f["wall_us"], f["steps"], f["step_worst_us"], f["dwt"], f["state_bytes"]) = struct.unpack_from("<6I", r, 8)
    f["vec_blocks"] = struct.unpack_from("<2I", r, 32)
    f["vec_expected"] = struct.unpack_from("<2I", r, 40)
    f["table_bytes"] = struct.unpack_from("<2I", r, 48)
    f["code_off"], f["state_off"], f["tab_off"], f["flags"] = r[56:60]
    f["mask"], f["code_addr"], f["state_addr"], f["tab_addr"] = struct.unpack_from("<4I", r, 60)
    return f


def run_stats(b):
    lo, hi, blocks, mn, mx, mx_at, s, bad, xacc, xmiss, code = struct.unpack_from("<11I", b)
    name = b[44:56].split(b"\0")[0].decode()
    return dict(cyc=lo | hi << 32, blocks=blocks, min=mn, max=mx, max_at=mx_at, sum=s, bad=bad, xacc=xacc,
                xmiss=xmiss, code=code, name=name)


def pctile(hist, frac):
    total, acc = sum(hist), 0
    for i, n in enumerate(hist):
        acc += n
        if acc >= frac * total:
            return (i + 1) * BIN_CYC
    return len(hist) * BIN_CYC


def micro(dev, out):
    rows, base = [], None
    for t in range(256):
        try:
            cyc, bodies, insns, count = struct.unpack("<4I", dev.pget(DIAG_MICRO, addr=t, length=16))
        except Exception:
            break
        if base is None:
            base = cyc
        per = (cyc - base) / bodies
        name = MICRO_NAMES[t] if t < len(MICRO_NAMES) else f"probe {t}"
        rows.append(dict(t=t, name=name, cycles=cyc, bodies=bodies, insns=insns, per_body=per))
        print(f"  {t:2} {name:<36} {per:6.3f} cyc/body  {insns} insns  {per / insns if insns else 0:5.3f} cyc/insn")
        if t + 1 >= count:
            break
    if out:
        Path(out).write_text(json.dumps(rows, indent=1))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--passes", type=int, default=3, help="passes over every variant and vector (1..255)")
    ap.add_argument("--unit", type=int, default=2, help="blocks per timed aptx_dec_stream() call (1..110)")
    ap.add_argument("--code-off", type=int, default=0)
    ap.add_argument("--state-off", type=int, default=0)
    ap.add_argument("--tab-off", type=int, default=0)
    ap.add_argument("--alt-code", action="store_true", help="copied kernels in the second code buffer")
    ap.add_argument("--warm-xip", action="store_true", help="read a flash kernel through XIP before each call")
    ap.add_argument("--alt-tab", action="store_true", help="tables in the second buffer (SRAM0 to 3)")
    ap.add_argument("--alt-state", action="store_true", help="decoder state in the second buffer (SRAM0 to 3)")
    ap.add_argument("--mask", type=lambda x: int(x, 0), default=0, help="variants to run (0 all)")
    ap.add_argument("--timeout", type=float, default=900, help="seconds to wait for the run")
    ap.add_argument("--json", help="also write the raw status, per-run stats and histograms here")
    ap.add_argument("--micro", action="store_true", help="run the DIAG.APTX_MICRO probes instead")
    a = ap.parse_args(argv)
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from tools.dspi_test.device import DspiDevice, PagedStall
    dev = DspiDevice()
    if 0x69 not in dev.paged_commands().get(0xF0, (set(), set()))[1]:
        sys.exit("this firmware has no DIAG.APTX_BENCH: flash a -DDSPI_APTX_BENCH=ON build (build-rp2350-aptxbench)")
    if a.micro:
        return micro(dev, a.json)
    flags = (1 if a.alt_code else 0) | (2 if a.warm_xip else 0) | (4 if a.alt_tab else 0) | (8 if a.alt_state else 0)
    cfg = bytes([max(1, min(255, a.passes)), a.unit, a.code_off, a.state_off, a.tab_off, flags]) + struct.pack("<I", a.mask)
    try:
        dev.pset(DIAG_BENCH, cfg)
    except PagedStall as e:
        sys.exit(f"DIAG.APTX_BENCH refused ({e.result}): a run is going or the settings are out of range")
    t0, last = time.monotonic(), None
    while True:
        r = parse(dev.pget(DIAG_BENCH, length=76))
        if r["state"] >= 2 or time.monotonic() - t0 > a.timeout:
            break
        if r["done"] != last:
            print(f"  pass {r['done'] + 1} of {r['passes']} ...", flush=True)
            last = r["done"]
        time.sleep(0.25)
    if r["state"] != 2:
        sys.exit(f"bench still {STATES[min(r['state'], 2)]} after {time.monotonic() - t0:.0f} s")

    mhz = r["hz"] / 1e6
    print(f"done: {r['done']} passes, clk_sys {mhz:.1f} MHz, {r['unit']} blocks per call, {r['steps']} job steps "
          f"(worst {r['step_worst_us']} us), wall {r['wall_us'] / 1e6:.1f} s, empty timed region {r['dwt']} cycles")
    print(f"placement: kernel 0x{r['code_addr']:08x} (+{r['code_off']}), state 0x{r['state_addr']:08x} "
          f"(+{r['state_off']}, {r['state_bytes']} B), tables 0x{r['tab_addr']:08x} (+{r['tab_off']}), flags {r['flags']}, "
          f"mask 0x{r['mask']:x}")
    good = r["ok"] == 1
    raw = dict(status=r, runs={})
    for k in range(r["vectors"]):
        hd = bool(r["hd_mask"] >> k & 1)
        print(f"{'aptX HD' if hd else 'aptX'}: {r['vec_blocks'][k]} blocks per pass, expected digest 0x{r['vec_expected'][k]:08x}")
        for v in range(r["variants"]):
            if not r["mask"] >> v & 1:
                continue
            s = run_stats(dev.pget(DIAG_RUN, addr=v * 2 + k, length=56))
            hist = struct.unpack("<64I", dev.pget(DIAG_HIST, addr=v * 2 + k, length=256))
            mean = s["cyc"] / s["blocks"] if s["blocks"] else 0
            match = s["sum"] == r["vec_expected"][k] and s["bad"] == 0
            good = good and match
            p999 = pctile(hist, 0.999)
            raw["runs"][f"{s['name']}|{'hd' if hd else 'aptx'}"] = dict(s, hist=hist, bin_cyc=BIN_CYC, variant=v)
            print(f"  {v:2} {s['name']:<11} mean {mean:7.1f} cyc ({mean / mhz:5.2f} us)  min {s['min']:5}  max {s['max']:6} "
                  f"(block {s['max_at']})  99.9% <= {p999}  core {mean * 12000 / r['hz'] * 100:5.2f} % at 48 kHz, "
                  f"{mean * 11025 / r['hz'] * 100:5.2f} % at 44.1 kHz  XIP acc/miss per block "
                  f"{s['xacc'] / max(1, s['blocks']):.2f}/{s['xmiss'] / max(1, s['blocks']):.3f}  code {s['code']} B  "
                  f"digest {'OK' if match else 'MISMATCH'}")
    print("PASS" if good else "FAIL")
    if a.json:
        Path(a.json).write_text(json.dumps(raw, indent=1))
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
