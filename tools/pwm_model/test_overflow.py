"""Checks that no intermediate of the PWM modulator kernel leaves int32, for any input in range.

Two parts. A wide-integer shadow of the kernel (numpy int64, no wrap) runs extreme stimuli at every
supported rate and level and flags any value outside int32; its output must also match the C
reference word for word, which proves the shadow models the kernel. Then an interval bound over
the worst case of every intermediate, for every K and TOP pwm_mod_config accepts.
Usage: python3.14 test_overflow.py
"""
import functools
import sys

import numpy as np

import pwm_fw as fw

RATES = [("44.1k", 44100, 9, 387), ("48k", 48000, 8, 400), ("96k", 96000, 4, 400)]
N = 2400
FS24 = 8388607
I32 = (-2**31, 2**31 - 1)
PRE_IN_MAX = 262143
PRE_H = [1.7255390, -0.4623569, 0.1238882, -0.0331957, 0.0088948]
# Low and Medium are one kernel; High has a 32x32 form (RP2350) and a 16-bit one (RP2040).
KERNELS = [(fw.LOW, 0, "Low"), (fw.MEDIUM, 0, "Medium"), (fw.HIGH, 1, "High RP2350"), (fw.HIGH, 0, "High RP2040")]
HIGH_K_MIN, HIGH_TOP_MIN, HIGH_TOP_MAX, TOP_MAX, K_MAX = 1, 16, 1000, 1024, 16   # as in pwm_mod.h


def coeffs(level, k, top, mod=0.97):
    """pwm_mod_config's taps and shift, computed independently."""
    cubic, correct = level != fw.LOW, level == fw.HIGH
    gain = k ** 3 if cubic else 1
    full = 2.0 ** 30 if correct else top * 2.0 ** 20
    g = mod * 0.5 * full / 262144.0 / gain
    sh = 0
    while g * (PRE_H[0] if cubic else 1.0) * 2 ** sh < 512.0:
        sh += 1
    c = []
    for i in range(5):
        h = (PRE_H[i] if cubic else (1.0 if i == 0 else 0.0)) * g * 2 ** sh
        c.append(int(h + (-0.5 if h < 0 else 0.5)))
    return c, sh


def high_sh(top, mul32):
    """The halving that keeps TOP << 22 inside int32 in the 32x32 form."""
    return int(bool(mul32) and top > 511)


def high_d0(top, mul32):
    """High's low-fraction origin: 1/2, plus the half count an odd TOP idles low, rounded to 2^(10 + sh)."""
    sh = high_sh(top, mul32)
    return (1 << 29) + ((((1 << (19 - sh)) + top // 2) // top) << (10 + sh) if top & 1 else 0)


def high_consts(top):
    """The 32x32 form's TOP and correction multipliers (kt, kc), as run_high sets them."""
    sh = high_sh(top, 1)
    return top << (22 - sh), (top * 2831155) >> sh


def cube(d, top, mul32):
    """The cube of a Q30 low fraction: 32x32 in Q26, clamped to [0, 1) only when TOP is halved. Otherwise
    clamped on 15 bits, in Q30."""
    if mul32:
        d = np.clip(d, 0, 2**30 - 1) if high_sh(top, 1) else np.asarray(d)
        return (((d * d) >> 32) * d) >> 32
    w = np.clip(np.asarray(d) >> 15, 0, 32767)
    return ((w * w) >> 15) * w


class Watch:
    """Running max |value| per named intermediate; anything past int32 is an overflow."""

    def __init__(self):
        self.lo, self.hi = {}, {}

    def __call__(self, name, a):
        lo, hi = int(np.min(a)), int(np.max(a))
        assert -2**62 < lo and hi < 2**62
        self.lo[name] = min(self.lo.get(name, lo), lo)
        self.hi[name] = max(self.hi.get(name, hi), hi)
        return a

    def overflows(self):
        return [n for n in self.lo if self.lo[n] < I32[0] or self.hi[n] > I32[1]]


def shadow(level, k, top, x, mul32):
    """Kernel on columns of x (int64, one channel stream per column), exact integers. Returns (q, watch)."""
    c, sh = coeffs(level, k, top)
    w = Watch()
    n, m = x.shape
    hist = np.zeros((9, m), np.int64)
    z = np.zeros((4, m), np.int64)
    i1 = np.zeros(m, np.int64); i2 = i1.copy(); i3 = i1.copy(); i4 = i1.copy()
    e1 = i1.copy(); e2 = i1.copy(); e3 = i1.copy()
    c1 = np.full(m, cube(high_d0(top, mul32), top, mul32), np.int64); c2 = c1.copy()   # a zeroed state is the idle history
    half = (top >> 1) << 20                       # centre: the hold word floor(TOP/2), Q20
    d0 = high_d0(top, mul32)
    out = np.zeros((n * k, m), np.int64)

    def quant(v):
        nonlocal e1, e2, e3
        q = w("quant round", v + (1 << 19)) >> 20
        e3, e2 = e2, e1
        e1 = w("quant err", v - w("q<<20", q << 20))
        return q

    def shape3(v):
        df = w("df", e1 - e2)
        return w("shaped v", v + w("shaper fb", w("3df - df/16", w("3df", 3 * df) - (df >> 4)) + e3))

    for f in range(n):
        xin = np.clip(x[f], -FS24, FS24) >> 5
        if level == fw.LOW:
            u = w("pre", c[0] * xin) >> sh
            v0 = w("v0", half + u)
            for j in range(k):
                v = w("shaped v", v0 + w("shaper fb", w("2e1 - e1/32", 2 * e1 - (e1 >> 5)))) - e2
                w("shaped v", v)
                out[f * k + j] = quant(v)
            continue
        hist[1:] = hist[:-1]
        hist[0] = xin
        acc = w("pre", c[0] * hist[4])
        for i in range(1, 5):
            acc = w("pre", acc + w("pre", c[i] * w("pre", hist[4 - i] + hist[4 + i])))
        t = acc >> sh
        for i in range(4):
            t, z[i] = t - z[i], t
            w("comb", t)
        i1 = w("i1", i1 + t)
        for j in range(k):
            p = i4
            i2 = w("i2", i2 + i1); i3 = w("i3", i3 + i2); i4 = w("i4", i4 + i3)
            if level == fw.MEDIUM:
                v = w("v", half + p)
            else:
                d = w("d", d0 - p)
                cn = w("cube", cube(w("d", d0 - i4), top, mul32))
                t2 = w("t2", cn - 2 * c1 + c2)
                c2, c1 = c1, cn
                centre = w("centre", half + (d0 >> 10) * top)
                if mul32:
                    kt, kc = high_consts(top)
                    a = w("duty", w("d*top", -(d * w("kt", kt)) >> 32) + ((t2 * w("kc", kc)) >> 32))
                    v = w("v", centre + w("duty<<sh", a << high_sh(top, 1)))
                else:
                    x20 = w("x", (d >> 10) - (w("corr product", (t2 >> 10) * 691) >> 14))
                    v = w("v", centre - w("x*top", x20 * top))
            out[f * k + j] = quant(shape3(v))
    return np.clip(out, 0, top), w


def stimuli(fs, seed):
    """Columns of S24-in-int32 input, every one at or past full scale."""
    rng = np.random.default_rng(seed)
    t = np.arange(N)
    cols = []
    for f in [15000, 19000, 20000, 40000, 0.40 * fs, 0.45 * fs, 0.49 * fs, 0.499 * fs]:
        if f < fs / 2:
            for ph in (0.0, 0.7):
                cols.append(np.round(FS24 * np.sin(2 * np.pi * f * t / fs + ph)))
    for amp in (1.0, 0.8):
        cols.append(np.round(amp * FS24) * np.where(t % 2, -1, 1))           # Nyquist alternation
    for period in (3, 4, 5, 6, 8, 12, 16, 64, 400):
        cols.append(np.where((t % period) < period / 2, FS24, -FS24))       # squares, steps
    cols.append(np.clip(rng.normal(0, 3 * FS24, N), -FS24, FS24))            # clipped noise
    cols.append(rng.choice([FS24, -FS24], N))                               # random +-FS steps
    cols.append(rng.integers(-2**31, 2**31 - 1, N, dtype=np.int64))          # past the clamp
    return [np.asarray(col, np.int64) for col in cols]


@functools.lru_cache(maxsize=None)
def spline_taps(k, frames=8):
    """Exact integer responses of p, i3 (after and before the pulse) and i2 to a unit u impulse."""
    z = [0] * 4
    i1 = i2 = i3 = i4 = 0
    p_r, a_r, i3_r, i2_r, i1_r = ([[] for _ in range(k)] for _ in range(5))
    for f in range(frames):
        t = 1 if f == 0 else 0
        for i in range(4):
            t, z[i] = t - z[i], t
        i1 += t
        for j in range(k):
            p, sp = i4, i3
            i2 += i1; i3 += i2; i4 += i3
            p_r[j].append(p); a_r[j].append(i3 + sp); i3_r[j].append(i3); i2_r[j].append(i2)
            i1_r[j].append(i1)
    return p_r, a_r, i3_r, i2_r, i1_r


def adversarial(level, k, top):
    """Inputs whose signs match the composite response of p, slope and curvature at each phase."""
    c, sh = coeffs(level, k, top)
    pre = np.array([c[4], c[3], c[2], c[1], c[0], c[1], c[2], c[3], c[4]], float)
    cols = []
    for resp in spline_taps(k)[:4]:
        for j in range(k):
            h = np.convolve(pre, np.array(resp[j], float))
            pat = np.where(h[::-1] >= 0, FS24, -FS24)
            reps = -(-N // len(pat))
            cols += [np.tile(pat, reps)[:N], -np.tile(pat, reps)[:N]]
    return [np.asarray(col, np.int64) for col in cols]


class Iv:
    """Closed integer interval with the kernel's operations (>> is a floor shift)."""

    def __init__(self, lo, hi):
        self.lo, self.hi = int(lo), int(hi)

    def __add__(s, o): return Iv(s.lo + o.lo, s.hi + o.hi)
    def __sub__(s, o): return Iv(s.lo - o.hi, s.hi - o.lo)
    def __rshift__(s, n): return Iv(s.lo >> n, s.hi >> n)

    def __mul__(s, o):
        if isinstance(o, int):
            o = Iv(o, o)
        ps = [s.lo * o.lo, s.lo * o.hi, s.hi * o.lo, s.hi * o.hi]
        return Iv(min(ps), max(ps))

    def sq(s):
        hi = max(s.lo * s.lo, s.hi * s.hi)
        return Iv(0 if s.lo <= 0 <= s.hi else min(s.lo * s.lo, s.hi * s.hi), hi)

    def mag(s): return max(-s.lo, s.hi)


def worst_case(level, k, top, mul32):
    """Interval bound of every intermediate. Returns {name: max |value|}."""
    c, sh = coeffs(level, k, top)
    r = {}

    def note(name, iv):
        r[name] = max(r.get(name, 0), iv.mag())
        return iv

    x = Iv(-PRE_IN_MAX, PRE_IN_MAX)
    l1 = abs(c[0]) + 2 * sum(abs(v) for v in c[1:])
    note("pre", x * l1)
    u = Iv(-PRE_IN_MAX * l1, PRE_IN_MAX * l1) >> sh
    half = Iv((top >> 1) << 20, (top >> 1) << 20)
    e = Iv(-(1 << 19), (1 << 19) - 1)
    df = note("df", e - e)
    fb3 = note("shaper fb", note("3df - df/16", note("3df", df * 3) - (df >> 4)) + e)
    fb2 = note("shaper fb", note("2e1 - e1/32", e * 2 - (e >> 5)) - e)
    if level == fw.LOW:
        v = note("v", half + u)
        sv = note("shaped v", v + fb2)
    else:
        p_r, a_r, i3_r, i2_r, i1_r = spline_taps(k)
        um = u.mag()

        def lin(resp, div=1):
            m = max(sum(abs(t) for t in resp[j]) for j in range(k)) * um // div + 1
            return Iv(-m, m)

        p, i3, i2, i1 = lin(p_r), lin(i3_r), lin(i2_r), lin(i1_r)
        note("i4", p)
        # Both read only i4 (p); the combs and i1..i3 are exact mod 2^32 by design.
        if level == fw.MEDIUM:
            v = note("v", half + p)
        else:
            d0 = high_d0(top, mul32)
            d = note("d", Iv(d0, d0) - p)
            # Every cube lies in one interval, so the second difference is bounded from any history.
            centre = note("centre", half + Iv((d0 >> 10) * top, (d0 >> 10) * top))
            if mul32:
                dc = Iv(0, 2**30 - 1) if high_sh(top, 1) else d
                c = note("cube", (dc.sq() >> 32) * dc >> 32)
                t2 = note("t2", c - c * 2 + c)
                kt, kc = high_consts(top)
                note("kt", Iv(kt, kt)); note("kc", Iv(kc, kc))
                a = note("duty", note("d*top", (d * -kt) >> 32) + ((t2 * kc) >> 32))
                v = note("v", centre + note("duty<<sh", a * (1 << high_sh(top, 1))))
            else:
                c = note("cube", Iv(0, (((32767 * 32767) >> 15) * 32767)))
                t2 = note("t2", c - c * 2 + c)
                x20 = note("x", (d >> 10) - (note("corr product", (t2 >> 10) * 691) >> 14))
                v = note("v", centre - note("x*top", x20 * top))
        sv = note("shaped v", v + fb3)
    q = note("quant round", sv + Iv(1 << 19, 1 << 19)) >> 20
    note("q<<20", Iv(q.lo << 20, q.hi << 20))
    return r


def main():
    fails = 0
    print("Shadow run: largest |value| seen against int32, per rate and level")
    for rname, fs, k, top in RATES:
        for level, mul32, name in KERNELS:
            cols = stimuli(fs, fs) + adversarial(level, k, top)
            x = np.stack(cols, axis=1)
            q, w = shadow(level, k, top, x, mul32)
            bad = w.overflows()
            proto = fw.build_proto(k, top, level, mul32)
            match = True
            for ci in range(0, x.shape[1], 2):
                left = x[:, ci].astype(np.int32)
                right = x[:, min(ci + 1, x.shape[1] - 1)].astype(np.int32)
                ref, _ = fw.proto_block(proto, k, left, right)
                halves = np.stack([ref & 0xFFFF, ref >> 16]).astype(np.int64)
                halves = np.clip(np.where(halves >= 32768, halves - 65536, halves), 0, top)
                cl = q[:, ci]
                cr = q[:, min(ci + 1, x.shape[1] - 1)]
                match &= np.array_equal(halves[0], cl) and np.array_equal(halves[1], cr)
            worst = max(max(-w.lo[nm], w.hi[nm]) for nm in w.lo)
            ok = not bad and match
            fails += not ok
            print(f"  {rname:>6} K={k} TOP={top} {name:<11} {x.shape[1]:>3} streams  "
                  f"max {worst / 2**31:.3f} x 2^31  {'PASS' if ok else 'FAIL'}"
                  + (f"  overflow in: {', '.join(bad)}" if bad else "")
                  + ("" if match else "  shadow differs from the C reference"))
    print("\nWorst-case interval bound over every accepted config (largest |value| / 2^31)")
    for level, mul32, name in KERNELS:
        ks = range(HIGH_K_MIN if level == fw.HIGH else 1, K_MAX + 1)
        tops = range(HIGH_TOP_MIN if level == fw.HIGH else 2, (HIGH_TOP_MAX if level == fw.HIGH else TOP_MAX) + 1)
        worst, where = 0.0, None
        for k in ks:
            for top in tops:
                for term, mag in worst_case(level, k, top, mul32).items():
                    if mag / 2**31 > worst:
                        worst, where = mag / 2**31, (k, top, term)
        ok = worst < 1.0
        fails += not ok
        print(f"  {name:<11} K {ks[0]}..{ks[-1]}, TOP <= {tops[-1]}: {worst:.4f} "
              f"(K={where[0]} TOP={where[1]} {where[2]})  {'PASS' if ok else 'FAIL'}")
    for mul32, k, top in ((m, k, t) for m in (1, 0) for k, t in ((4, 400), (8, 400), (9, 387), (6, 907))):
        r = worst_case(fw.HIGH, k, top, mul32)
        print(f"  High {'RP2350' if mul32 else 'RP2040'} K={k} TOP={top}: " + ", ".join(f"{n} {v / 2**31:.3f}" for n, v in r.items()))
    fw.cleanup()
    print("\nALL PASS" if not fails else f"\n{fails} FAILED")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
