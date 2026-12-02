"""Sweeps the modulator candidates and prints one metrics row per case.

Usage: python3.14 run_sweep.py [suite ...]   (suites: pdm, edge, spline, de, iters, order, jitter)
"""
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import pwm_model as pm

FS = 48000
N_FRAME = 6400
NS = 16384
PAD = 3   # extra samples the interpolator consumes, so the record stays NS frames

TESTS = [
    ("10k -1", [10000], -1), ("19k -1", [19000], -1),
    ("1k -1", [1000], -1), ("1k -60", [1000], -60), ("6k -1", [6000], -1),
    ("40 -1", [40], -1), ("18+19k -1", [18000, 19000], -1),
]


def run_pwm(cfg, tones, dbfs, jitter_ps=0.0, asym_ps=0.0, fs=FS, n_frame=N_FRAME):
    pm.FSYS = fs * n_frame if cfg.get("fsys") is None else cfg["fsys"]
    x, used = pm.tone(NS + PAD, fs, tones, dbfs, NS)
    kw = {k: v for k, v in cfg.items() if k != "fsys"}
    rise, fall, p, mod = pm.modulate(x, n_frame, **kw)
    w = pm.waveform(rise, fall, len(rise) * p, jitter_ps, asym_ps)
    return pm.analyse(w, used, mod / 2)


def run_pdm(reverse, tones, dbfs, jitter_ps=0.0, asym_ps=0.0):
    pm.FSYS = FS * N_FRAME
    x, used = pm.tone(NS, FS, tones, dbfs)
    bits = pm.pdm_legacy(x, reverse_words=reverse)
    rise, fall = pm.bits_to_edges(bits, N_FRAME // 256)
    w = pm.waveform(rise, fall, len(bits) * (N_FRAME // 256), jitter_ps, asym_ps)
    return pm.analyse(w, used, 0.5 * 29500 / 32768)


def job(args):
    label, kind, cfg, tname, tones, dbfs, extra = args
    r = run_pdm(cfg, tones, dbfs, **extra) if kind == "pdm" else run_pwm(cfg, tones, dbfs, **extra)
    return label, tname, r


def cases(suite):
    base = dict(k=8, edge="se", interp="lin", natural=True, order=3)
    out = []

    def add(label, cfg, kind="pwm", tests=TESTS, **extra):
        for tname, tones, dbfs in tests:
            out.append((label, kind, cfg, tname, tones, dbfs, extra))

    if suite == "pdm":
        add("PDM as shipped (words reversed)", True, "pdm")
        add("PDM bit order fixed", False, "pdm")
        add("PDM as shipped +300ps edge asym", True, "pdm", asym_ps=300)
        add("PDM fixed +300ps edge asym", False, "pdm", asym_ps=300)
    if suite == "edge":
        for k in (4, 8, 16):
            add(f"K={k:<2} se uniform", dict(base, k=k, natural=False))
            add(f"K={k:<2} se lin exact", dict(base, k=k))
            add(f"K={k:<2} se cubic exact", dict(base, k=k, poly="cubic"))
            add(f"K={k:<2} se hb+cubic exact", dict(base, k=k, poly="cubic", interp="hb"))
        add("K=8  se cubic exact no quantiser", dict(base, poly="cubic", order=0))
        add("K=8  se hb+cubic no quantiser", dict(base, poly="cubic", interp="hb", order=0))
        add("K=8  alt lin exact", dict(base, edge="alt"))
        add("K=8  se zoh", dict(base, interp="zoh"))
    if suite == "spline":
        for k in (4, 8):
            for poly in ("bs2", "bs3"):
                add(f"K={k} {poly} 48k", dict(base, k=k, poly=poly))
                add(f"K={k} {poly} hb 96k", dict(base, k=k, poly=poly, interp="hb"))
        add("K=8 bs3 48k no quantiser", dict(base, poly="bs3", order=0))
        add("K=8 bs3 48k iters=1", dict(base, poly="bs3", iters=1))
        add("K=8 bs3 48k iters=2", dict(base, poly="bs3", iters=2))
    if suite == "de":
        de = dict(base, edge="de", poly="bs3")
        for k, step in ((4, 2), (4, 1), (8, 2), (8, 1)):
            add(f"K={k} de step={step} uncorrected", dict(de, k=k, step=step, natural=False))
            add(f"K={k} de step={step} corrected", dict(de, k=k, step=step))
            add(f"K={k} de step={step} corrected o4", dict(de, k=k, step=step, order=4))
        add("K=4 de corrected no quantiser", dict(de, k=4, order=0))
        add("K=4 de step=2 o3 integer taps", dict(de, k=4, step=2, optimised=False))
        add("K=4 de step=2 o2", dict(de, k=4, step=2, order=2))
    if suite == "iters":
        for it in (1, 2, 3, 4):
            add(f"K=8 se cubic iters={it}", dict(base, poly="cubic", iters=it))
            add(f"K=8 se hb+cubic iters={it}", dict(base, poly="cubic", interp="hb", iters=it))
    if suite == "order":
        for k in (4, 8, 16):
            for order in (1, 2, 3, 4, 5):
                for opt in (False, True):
                    add(f"K={k:<2} se o{order} opt={int(opt)}",
                        dict(base, k=k, order=order, optimised=opt, poly="bs3"), tests=TESTS[2:4])
    if suite == "jitter":
        for k in (4, 8, 16):
            for jit in (0, 10, 30, 100, 300):
                add(f"K={k:<2} se jitter={jit}ps", dict(base, k=k, poly="bs3"),
                    tests=TESTS[2:4], jitter_ps=jit)
        add("K=8  se +300ps edge asym", dict(base, poly="bs3"), asym_ps=300)
    return out


def main():
    suites = sys.argv[1:] or ["pdm", "edge", "spline", "de", "order", "jitter"]
    for suite in suites:
        todo = cases(suite)
        t0 = time.time()
        with ProcessPoolExecutor(8) as ex:
            res = list(ex.map(job, todo))
        print(f"\n== {suite} ({time.time() - t0:.0f}s)  columns per test: THD+N dB / dist dBFS / noise dBFS")
        tnames = list(dict.fromkeys(r[1] for r in res))
        print(f"{'case':<34}" + "".join(f"{t:>22}" for t in tnames))
        rows = {}
        for label, tname, r in res:
            rows.setdefault(label, {})[tname] = r
        for label, d in rows.items():
            line = f"{label:<34}"
            for t in tnames:
                if t in d:
                    r = d[t]
                    line += f"{r['thdn']:>8.1f}/{r['dist']:>6.1f}/{r['noise']:>6.1f}"
                else:
                    line += " " * 22
            print(line)


if __name__ == "__main__":
    main()
