#!/usr/bin/env python3
"""Fits the tone block's two filters to a straight tilt line.  Needs numpy and scipy.
Design and results: Documentation/Features/tone_control_spec.md."""
import numpy as np
from scipy.optimize import least_squares

RATES = (44100.0, 48000.0, 96000.0)
F = np.logspace(np.log10(20), np.log10(20000), 181)
LINE = np.log(F / np.sqrt(20 * 20000.0)) / np.log(1000.0)   # -0.5 at 20 Hz, +0.5 at 20 kHz

# Constants in the spec: corner 1 and 2 in Hz, weight 1 and 2.
BASS = (36.5, 246.5, 0.594, 0.544)
TREBLE = {44100.0: (1654.0, 8969.0, 0.560, 0.434),
          48000.0: (1627.0, 8913.0, 0.549, 0.456),
          96000.0: (1611.0, 10038.0, 0.540, 0.549)}


def warp(f, fs):
    return np.tan(np.pi * f / fs)


def step_db(fc, weight, gain, treble, fs):
    """One first-order shelf step.  Moving pole and zero equally keeps gains additive."""
    r, t, s = 10 ** (gain * weight / 40), warp(fc, fs), 1j * warp(F, fs)
    h = (1 + s * r / t) / (1 + s / (r * t)) if treble else (s + t * r) / (s + t / r)
    return 20 * np.log10(abs(h))


def filter_db(p, gain, treble, fs):
    return step_db(p[0], p[2], gain, treble, fs) + step_db(p[1], p[3], gain, treble, fs)


def tilt_db(bass, treble, tilt, fs):
    return filter_db(bass, -tilt, False, fs) + filter_db(treble, tilt, True, fs)


def unpack(x, i=0):
    y = np.concatenate([x[:4], x[4 + 4 * i:8 + 4 * i]])
    return ((np.exp(y[0]), np.exp(y[1]), y[2], y[3]), (np.exp(y[4]), np.exp(y[5]), y[6], y[7]))


def error(x):
    """Error per dB of end-to-end spread, over every rate at tilt 2, 7 and 12."""
    return np.concatenate([tilt_db(*unpack(x, i), t, fs) / (2 * t) - LINE
                           for i, fs in enumerate(RATES) for t in (2.0, 7.0, 12.0)])


def fit():
    ln = np.log
    x = np.array([ln(37), ln(245), .5, .6] + [ln(1370), ln(8900), .5, .5] * 3)
    lo = [ln(15), ln(60), .1, .1] + [ln(500), ln(3000), .1, .1] * 3
    hi = [ln(100), ln(700), 2, 2] + [ln(4000), ln(18000), 2, 2] * 3
    for power in (1, 2, 4, 8):      # rising power walks least squares toward the smallest peak error
        scale = np.max(abs(error(x)))
        x = least_squares(lambda v: np.sign(error(v)) * abs(error(v) / scale) ** power, x, bounds=(lo, hi)).x
    return x


def report(name, sets):
    print(name)
    for fs, (bass, treble) in zip(RATES, sets):
        e = [tilt_db(bass, treble, t, fs) - 2 * t * LINE for t in (3, 6, 12, -12)]
        print(f"  {fs:6.0f} Hz  peak/rms dB at tilt +3, +6, +12, -12: " +
              "  ".join(f"{np.max(abs(v)):.3f}/{np.sqrt(np.mean(v ** 2)):.3f}" for v in e))


if __name__ == "__main__":
    report("Spec constants", [(BASS, TREBLE[fs]) for fs in RATES])
    x = fit()
    report("Fresh fit", [unpack(x, i) for i in range(3)])
    for i, fs in enumerate(RATES):
        b, t = unpack(x, i)
        print(f"  {fs:6.0f} Hz  bass {np.round(b, 4)}  treble {np.round(t, 4)}")
