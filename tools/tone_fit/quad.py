#!/usr/bin/env python3
"""Fits tone_quad[] in tone.c: the Quad 33 and 34 tone controls as two filters.

Needs numpy and scipy, takes about 20 seconds. "quad.py refs" prints tools/tone_test/quad_ref.h instead. Design: Documentation/Features/tone_quad_modes_spec.md.
"""
import os
import sys

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")   # one process per start instead
os.environ.setdefault("VECLIB_MAXIMUM_THREADS", "1")
import numpy as np
from concurrent.futures import ProcessPoolExecutor
from scipy.optimize import brentq, least_squares

BASS_HZ, TREBLE_HZ, Q = 105.0, 3500.0, 2048
RATES = (44100, 48000, 96000)
SMOOTH, WALL = {33: 1e-4, 34: 1e-3}, 1000
ONE_KNOB, BETWEEN = 1.5, 0.2         # weights: settings with one knob in use; the 34 between its marked positions
LEVEL = 0.75                         # share of a level error that is forgiven: the cut sets the level anyway
MODES = {33: (np.linspace(-12, 12, 7), np.linspace(-12, 12, 7)),    # bass dB at 40 Hz, treble dB at 10 kHz
         34: (np.linspace(-9, 9, 7), np.linspace(-3, 3, 7))}        # Lift and Step position, tilt dB
TILT_POT = 74.15e3                                                  # from the measured curves, like the next three
WIPER = [0.8425, 0.7245, 0.6106, 0.5, 0.3894, 0.2755, 0.1575]     # tilt -3 to +3, up is brighter
LIFT, STEP = [11228, 6101, 3355], [10200, 6000, 3400]


# ---- the circuits, by nodal analysis: parts are (node, node, admittance of s) ----

def solve(parts, nodes, f, rule):
    at = {n: i for i, n in enumerate(nodes)}
    out = []
    for s in 2j * np.pi * np.asarray(f, float):
        y, b = np.zeros((len(at),) * 2, complex), np.zeros(len(at), complex)
        for p, q, g in parts:
            for a, c in ((p, q), (q, p)):
                if a in at:
                    y[at[a], at[a]] += g(s)
                    if c in at:
                        y[at[a], at[c]] -= g(s)
                    elif c == "in":
                        b[at[a]] += g(s)
        rule(y, b, at)
        out.append(np.linalg.solve(y, b)[at["o"]])
    return 20 * np.log10(np.abs(out))


def r_(r): return lambda s: 1 / max(r, 1e-3)
def c_(c): return lambda s: s * c
def rc(r, c): return lambda s: 1 / (r + 1 / (s * c))


def quad34(f, wiper=0.5, lift=None, step=None):
    parts = [("in", "a", c_(220e-9)), ("b", "o", c_(220e-9)), ("a", "p", rc(91e3, 3.3e-9)), ("a", "p", rc(56e3, 1e-9)),
             ("a", "q", r_(91e3)), ("b", "q", rc(91e3, 3.3e-9)), ("b", "q", rc(56e3, 1e-9)), ("b", "p", r_(91e3)),
             ("p", "w", r_(TILT_POT * wiper)), ("w", "q", r_(TILT_POT * (1 - wiper))), ("w", "m", c_(68e-9)),
             ("a", "m", r_(820e3)), ("m", "o", r_(820e3)), ("a", "g", r_(2.2e6))]
    if step:
        parts.append(("a", "g", lambda s: 1 / (step + 1 / (1 / 100e3 + s * 220e-9))))
    if lift:
        parts.append(("b", "g", r_(lift)))

    def opamp(y, b, at):
        y[at["o"]] = 0
        y[at["o"], at["m"]], b[at["o"]] = 1, 0
    return solve(parts, ["a", "b", "p", "q", "w", "m", "o"], f, opamp)


def quad33(f, bass=0.5, treble=0.5):
    parts = [("in", "i", c_(2.2e-6)), ("i", "l", r_(5.6e3)), ("l", "m", r_(47e3 * bass)), ("l", "m", c_(33e-9)),
             ("m", "r", r_(47e3 * (1 - bass))), ("m", "r", c_(33e-9)), ("r", "t", r_(5.6e3)), ("i", "x", c_(33e-9)),
             ("x", "y", r_(10e3)), ("x", "w", r_(10e3 * treble)), ("w", "y", r_(10e3 * (1 - treble))), ("w", "m", r_(560)),
             ("y", "m", r_(1e6)), ("y", "t", c_(33e-9)), ("m", "k", c_(2.2e-6)), ("k", "g", r_(7.7e3)), ("k", "g", r_(73e3)),
             ("o", "t", r_(1800)), ("t", "g", r_(470))]

    def amp(y, b, at):     # two transistors, gain about 2600
        y[at["o"]] = 0
        y[at["o"], at["o"]], y[at["o"], at["k"]], b[at["o"]] = 1, 2600, 0
    return solve(parts, ["i", "l", "r", "x", "y", "w", "m", "k", "o", "t"], f, amp)


def targets(mode, xs, ys, f):
    """dB against the flat setting, for every pair of knob values."""
    if mode == 33:
        def pot(v, hz, k):
            return brentq(lambda p: (quad33([hz], **{k: p}) - quad33([hz]))[0] - v, 0, 1)
        bs, ts = [pot(v, 40, "bass") for v in xs], [pot(v, 10000, "treble") for v in ys]
        return np.array([[quad33(f, b, t) for t in ts] for b in bs]) - quad33(f)

    def one(x, y):
        w = np.interp(y, MODES[34][1], WIPER)
        base = quad34(f, w)
        if x == 0:
            return base
        r = np.exp(np.interp(max(abs(x), 3), [3, 6, 9], np.log(LIFT if x > 0 else STEP)))
        return base + (quad34(f, w, **{"lift" if x > 0 else "step": r}) - base) * min(abs(x) / 3, 1)
    return np.array([[one(x, y) for y in ys] for x in xs]) - quad34(f)


# ---- the table: logs of n0, n1, d0, d1 for bass, then treble ----

def grid(mode, xs, ys):
    def w(k, v):
        return np.array([np.interp(v, k, e) for e in np.eye(7)]).T
    kx, ky = MODES[mode]
    return np.einsum("ia,jb->ijab", w(kx, xs), w(ky, ys)).reshape(-1, 49)


def section(p, x):
    n0, n1, d0, d1 = np.exp(p).T[..., None]
    k = 10 / np.log(10)
    n, d = (n0 - x) ** 2 + n1 * n1 * x, (d0 - x) ** 2 + d1 * d1 * x
    return k * np.log(n / d), 2 * k * np.stack([n0 * (n0 - x) / n, n1 * n1 * x / n, -d0 * (d0 - x) / d, -d1 * d1 * x / d], -1)


def response(p, f, fs):
    w = np.tan(np.pi * f / fs)
    b, jb = section(p[:, :4], (w / np.tan(np.pi * BASS_HZ / fs)) ** 2)
    t, jt = section(p[:, 4:], (np.tan(np.pi * TREBLE_HZ / fs) / w) ** 2)
    return b + t, np.concatenate([jb, jt], -1)


FREE = [k for k in range(392) if not (k // 8 == 24 and k % 4 >= 2)]   # the middle entry has d = n: exactly flat
EXPAND = np.zeros((392, len(FREE)))
EXPAND[FREE, range(len(FREE))] = 1
for _d, _n in ((2, 0), (3, 1), (6, 4), (7, 5)):
    EXPAND[192 + _d] = EXPAND[192 + _n]


# Each a sum of logs that must not pass a limit. A bass pole or zero under about 12 Hz, or a treble one under
# 100 Hz, rounds badly on RP2040, moves with a click and lets the gain rise below hearing.
def walls(points):
    rows, limit = [], []
    for k in range(points):
        for a in (0, 2):
            for at, sign, top in (((a,), -1, 3.6), ((a + 1, a), (1, -1), 2.2), ((a + 1,), 1, 2.3),
                                  ((a + 5,), 1, 3.5), ((a + 4,), 1, 6.0), ((a + 5, a + 4), (1, -1), 1.6)):
                r = np.zeros(points * 8)
                r[[k * 8 + q for q in at]] = sign
                rows.append(r)
                limit.append(top)
    return np.array(rows), np.array(limit)


def bend():
    rows = []
    for i in range(7):
        for j in range(7):
            for a, b in ((1, 0), (0, 1)):
                if 0 < i < 7 - a and a <= i and b <= j < 7 - b or (a == 0 and b <= j < 7 - b):
                    for q in range(8):
                        r = np.zeros(392)
                        r[(i * 7 + j) * 8 + q] = -2
                        r[((i - a) * 7 + j - b) * 8 + q] = r[((i + a) * 7 + j + b) * 8 + q] = 1
                        rows.append(r)
    return np.array(rows) @ EXPAND


def prepare(mode):
    xs, ys = (np.linspace(k[0], k[-1], 13) for k in MODES[mode])
    f = np.concatenate([np.geomspace(0.5, 18, 12), np.geomspace(20, 20000, 42)])
    return f, targets(mode, xs, ys, f).reshape(169, -1)


def one_setting(job):
    """Several separate solutions for one setting: the table needs neighbours that blend."""
    want, f, seed = job
    rng, wall = np.random.default_rng(seed), walls(1)
    peak, found = want[12:].max(), []

    def res(p):
        e = response(p[None], f, 48000)[0][0] - want
        e = e - e[12:].mean()
        return np.concatenate([e[12:], 3 * np.maximum(e[:12] + want[:12] - peak, 0), 30 * np.maximum(wall[0] @ p - wall[1], 0)])

    def jac(p):
        e, j = response(p[None], f, 48000)
        e, j = e[0] - want, j[0] - j[0][12:].mean(0)
        e = e - e[12:].mean()
        return np.concatenate([j[12:], 3 * j[:12] * (e[:12] + want[:12] > peak)[:, None],
                               30 * wall[0] * (wall[0] @ p > wall[1])[:, None]])
    for _ in range(40):
        z = []
        for q in rng.normal(0, 1.0, 2):
            w = rng.uniform(0.3, 1.0, 2)
            z += [2 * q, q + w[0], 2 * q + rng.normal(0, 0.5), q + w[1]]
        r = least_squares(res, np.clip(z, -8, 8), jac, bounds=(-9, 9), max_nfev=60)
        found.append((np.ptp(r.fun[:len(f) - 12]) / 2, r.x))
    best = min(v for v, _ in found)
    return np.array([x for v, x in found if v < best + 0.12])


def choose(found, mode, seed, f, want):
    """One solution per table point, so that the settings halfway between points come out best."""
    rng = np.random.default_rng(seed)
    flat = rng.normal(0, 1.0, (300, 2))
    flat = np.stack([2 * flat[:, 0], flat[:, 0] + rng.uniform(.3, 1, 300)] * 2 + [2 * flat[:, 1], flat[:, 1] + rng.uniform(.3, 1, 300)] * 2, -1)
    found = list(found)
    found[24] = flat[(walls(1)[0] @ flat.T < walls(1)[1][:, None]).all(0)]
    pairs, want = {}, want.reshape(13, 13, -1)
    for k in range(49):
        for step, gi, gj in ((7, 1, 0), (1, 0, 1)):
            if k + step > 48 or (step == 1 and k % 7 == 6):
                continue
            a, b = found[k], found[k + step]
            mid = ((a[:, None] + b[None]) / 2).reshape(-1, 8)
            e = response(mid, f, 48000)[0] - want[2 * (k // 7) + gi, 2 * (k % 7) + gj]
            e = np.ptp(e[:, 12:], axis=1).reshape(len(a), len(b))
            pairs[k, k + step], pairs[k + step, k] = e ** 2, e.T ** 2
    best = (np.inf, None)
    for _ in range(60):
        at = [int(rng.integers(len(c))) for c in found]
        for _ in range(30):
            old = list(at)
            for k in rng.permutation(49):
                at[k] = int(np.argmin(sum(pairs[k, n][:, at[n]] for n in range(49) if (k, n) in pairs)))
            if at == old:
                break
        c = sum(pairs[k, n][at[k], at[n]] for k, n in pairs if k < n)
        if c < best[0]:
            best = (c, at)
    return np.array([found[k][best[1][k]] for k in range(49)]).ravel()


def fit(job):
    mode, seed, f, want, found = job
    xs, ys = (np.linspace(k[0], k[-1], 13) for k in MODES[mode])
    mix = grid(mode, xs, ys)
    # One knob in use matters most. The 34 had switches, so only its marked positions have a true answer.
    sw = np.array([(ONE_KNOB if x == 0 or y == 0 else 1.0) * (BETWEEN if mode == 34 and (i | j) & 1 else 1.0)
                   for i, x in enumerate(xs) for j, y in enumerate(ys)])
    smooth, (wall, limit) = bend(), walls(49)
    smooth, wall = smooth.T @ smooth, wall @ EXPAND
    peak = want[:, 12:].max(1)[:, None]
    base = np.outer(sw, np.where(f < 15, 0.01, 1.0))
    mean = (f >= 15) / (f >= 15).sum()

    def error(z, jac=False):
        e, j = response(mix @ (EXPAND @ z).reshape(49, 8), f, 48000)
        e = e - want
        e = e - LEVEL * (e @ mean)[:, None]
        over = (f < 15) & (want + e > peak)           # below hearing the curve only has to stay under its peak
        e = e + np.where(over, 99.0 * (want + e - peak), 0)
        pull = np.where(over, 100.0, 1.0)[..., None]
        return (e, (j - LEVEL * np.einsum("sfq,f->sq", j, mean)[:, None, :]) * pull) if jac else e

    def run(z, w, steps):                 # Levenberg-Marquardt on the normal equations: each setting touches 4 entries
        def cost(z):
            return ((w * error(z)) ** 2).sum() + SMOOTH[mode] * z @ smooth @ z + WALL * (np.maximum(wall @ z - limit, 0) ** 2).sum()
        mu, now = 1e-2, cost(z)
        for _ in range(steps):
            e, j = error(z, True)
            wj, past = j * w[..., None], np.maximum(wall @ z - limit, 0)
            g = EXPAND.T @ np.einsum("sk,sq->kq", mix, np.einsum("sfq,sf->sq", wj, w * e)).ravel()
            g = g + SMOOTH[mode] * smooth @ z + WALL * wall.T @ past
            h = np.einsum("sfq,sfr->sqr", wj, wj)
            h = np.einsum("skl,sqr->kqlr", mix[:, :, None] * mix[:, None, :], h, optimize=True).reshape(392, 392)
            h = EXPAND.T @ h @ EXPAND + SMOOTH[mode] * smooth + WALL * (wall * (past > 0)[:, None]).T @ wall
            for _ in range(8):
                y = np.clip(z - np.linalg.solve(h + mu * np.diag(np.diag(h) + 1e-6), g), -9, 9)
                c = cost(y)
                if c < now:
                    break
                mu *= 5
            else:
                break
            done, z, now, mu = now - c < 1e-6 * now, y, c, mu * 0.3
            if done:
                break
        return z

    z = run(choose(found, mode, seed, f, want)[FREE], base, 60)
    w = base
    for _ in range(25):                   # weights toward the smallest worst case
        e = np.abs(error(z)) * base
        w = w * (0.5 + np.minimum(e / e[:, 12:].max(), 2))
        w *= base.mean() / w.mean()
        z = run(z, w, 5)
    table = np.round(EXPAND @ z * Q).astype(int)
    e, level = score(mode, table, 48000, want[:, 12:], f[12:])
    return mode, seed, table, (e * sw.reshape(13, 13) / 1.5).max()


def score(mode, table, fs, want=None, f=np.geomspace(20, 20000, 61)):
    """Shape error in dB, 13 by 13 settings; and the level error."""
    xs, ys = (np.linspace(k[0], k[-1], 13) for k in MODES[mode])
    if want is None:
        want = targets(mode, xs, ys, f).reshape(169, -1)
    e = response(grid(mode, xs, ys) @ (table / Q).reshape(49, 8), f, fs)[0] - want
    return (np.ptp(e, axis=1) / 2).reshape(13, 13), np.abs(e.mean(1)).max()


def refs():
    """Circuit model curves for tone_test, on the table points and halfway next to the middle."""
    f = [20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000]
    print("// Printed by tools/tone_fit/quad.py refs: dB of the Quad circuit models at 20, 50, 100 .. 20000 Hz.")
    print("static const struct { float bass, other, db[10]; } QUAD_REF[2][81] = {")
    for m, scale in ((33, (4, 4)), (34, (3, 1))):
        xs, ys = (np.array([-3, -2, -1, -0.5, 0, 0.5, 1, 2, 3]) * k for k in scale)
        print("    {   // Quad %d" % m)
        for x, row in zip(xs, targets(m, xs, ys, f)):
            for y, c in zip(ys, row):
                print("        { %g, %g, { " % (x, y) + ", ".join("%.2f" % (v + 0.0) for v in c) + " } },")
        print("    },")
    print("};")


def main():
    if sys.argv[1:] == ["refs"]:
        return refs()
    starts = int(sys.argv[1]) if len(sys.argv) > 1 else 12
    data = {m: prepare(m) for m in MODES}
    with ProcessPoolExecutor(8) as ex:
        jobs = [(data[m][1].reshape(13, 13, -1)[2 * i, 2 * j], data[m][0], i * 7 + j) for m in MODES for i in range(7) for j in range(7)]
        found = list(ex.map(one_setting, jobs))
        found = {m: found[49 * k:49 * k + 49] for k, m in enumerate(MODES)}
        runs = list(ex.map(fit, [(m, s) + data[m] + (found[m],) for s in range(starts) for m in MODES]))
    for m in MODES:
        mine = sorted((r for r in runs if r[0] == m), key=lambda r: r[3])
        _, seed, table, _ = mine[0]
        print(f"// Quad {m}, start {seed}; best merits " + " ".join(f"{r[3]:.2f}" for r in mine[:6]))
        for fs in RATES:
            e, level = score(m, table, fs)
            p = e[::2, ::2]
            print(f"//   {fs}: table points median {np.median(p):.2f}, worst {p.max():.2f}, one knob {max(p[3].max(), p[:, 3].max()):.2f};"
                  f" all median {np.median(e):.2f}, worst {e.max():.2f}, level {level:.2f} dB")
        for row in table.reshape(7, 7, 8):
            print("    { " + ",\n      ".join("{ " + ", ".join(f"{v:6d}" for v in c) + " }" for c in row) + " },")


if __name__ == "__main__":
    main()
