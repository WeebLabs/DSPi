#!/usr/bin/env python3
"""Fits tone_blend in tone.c: one filter doing a steep shelf and part of the tilt.  Needs numpy and scipy.
Design and results: Documentation/Features/tone_control_spec.md 3.3."""
import numpy as np
from scipy.optimize import least_squares
from fit import BASS, TREBLE, warp

F = 20 * 1000 ** (np.arange(61) / 60)
KNOB = (1, 2, 3, 4.5, 6, 8, 10, 12)
GRID = np.array([(b, s * t) for b in KNOB for t in KNOB for s in (1, -1)], float)   # cuts mirror boosts
LN_DB, LN_SQRT2 = np.log(10) / 40, np.log(2) / 2


def basis(b, t, u, w):
    return w[:, None] * np.stack([np.ones_like(b), u, w, b / 12, t / 12, u * b / 12, u * t / 12], -1)


def end(fs, treble):
    """Frequencies, target curves and the uncorrected ln n0, n1, d0, d1 for every grid setting."""
    f1, f2, w1, w2 = TREBLE[fs] if treble else BASS
    w0 = warp(3500.0 if treble else 105.0, fs)
    rel = (lambda f: w0 / warp(f, fs)) if treble else (lambda f: warp(f, fs) / w0)
    x, c = rel(F) ** 2, np.array([rel(f1), rel(f2)])
    b, t = GRID.T
    A = 10 ** (b / 40)[:, None]
    q = 2 * A * x
    want = 20 * np.log10(A) + 10 * np.log10(((A - x) ** 2 + q) / ((1 - A * x) ** 2 + q))
    r = np.exp(np.outer(t, (w1, w2)) * LN_DB)
    for i in range(2):
        want += 10 * np.log10((x + (c[i] * r[:, i:i + 1]) ** 2) / (x + (c[i] / r[:, i:i + 1]) ** 2))
    u, w, a = b * b / (b * b + t * t), b * t / (b * b + t * t), b * LN_DB
    mid0, side0 = (1 - u) * np.log(c.prod()), a + np.log(r.prod(1))
    mid1 = u * (LN_SQRT2 - np.log(c.sum()))
    base = (mid0 + side0, mid1 + a / 2 + np.log((c * r).sum(1)), mid0 - side0, mid1 - a / 2 + np.log((c / r).sum(1)))
    return x, want, base, basis(b, t, u, w), basis(-b, -t, u, w)


def error(v, ends):
    out = []
    for x, want, (n0, n1, d0, d1), up, down in ends:
        e = lambda y: np.exp(np.clip(y, -12, 12))[:, None]
        num = (e(n0 + up @ v[:7]) - x) ** 2 + e(2 * (n1 + up @ v[7:])) * x
        den = (e(d0 + down @ v[:7]) - x) ** 2 + e(2 * (d1 + down @ v[7:])) * x
        out.append(10 * np.log10(num / den) - want)
    return np.concatenate(out)


def fit(ends):
    small, against = abs(GRID).min(1), GRID.prod(1) < 0
    weight = np.tile(1 / np.where(against, .15 + .10 * small, .15 + .02 * small), len(ends))[:, None]
    v = np.zeros(14)
    for power in (1, 2, 3):
        scale = abs(error(v, ends) * weight).max()
        v = least_squares(lambda y: (np.sign(e := error(y, ends) * weight / scale) * abs(e) ** power).ravel(),
                          v, max_nfev=60, x_scale="jac").x
    return v, abs(error(v, ends)).max(1), np.tile(against, len(ends))


if __name__ == "__main__":
    for name, ends in (("bass", [end(48000.0, False)]), ("treble", [end(fs, True) for fs in TREBLE])):
        v, e, against = fit(ends)
        print(f"{name}: peak error {e[~against].max():.2f} dB with Tilt pulling the same way, {e[against].max():.2f} dB against it")
        for row in v.reshape(2, 7):
            print("  { " + ", ".join(f"{y:.4f}f" for y in row) + " }")
