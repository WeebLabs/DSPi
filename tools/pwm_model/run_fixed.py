"""Runs the C kernel (pwm_kernel.c) natively and measures its output as hardware phase-correct PWM.

Usage: python3.14 run_fixed.py [rates|tiers]
"""
import ctypes
import os
import subprocess
import sys
import tempfile

import numpy as np

import pwm_model as pm

NS = 16384
PAD = 64
HERE = os.path.dirname(os.path.abspath(__file__))
TESTS = [("1k -1", [1000], -1), ("1k -60", [1000], -60), ("100 -1", [100], -1), ("6k -1", [6000], -1),
         ("10k -1", [10000], -1), ("19k -1", [19000], -1), ("18+19k -1", [18000, 19000], -1)]


class Ch(ctypes.Structure):
    _fields_ = [("hist", ctypes.c_int32 * 9), ("z", ctypes.c_uint32 * 4), ("i", ctypes.c_uint32 * 4),
                ("e", ctypes.c_int32 * 3), ("c", ctypes.c_int32 * 2)]


def build(k, top, interp=3, correct=1, order=3):
    out = os.path.join(tempfile.gettempdir(), f"pwm_kernel_{k}_{top}_{interp}_{correct}_{order}.dylib")
    subprocess.check_call(["cc", "-O2", "-shared", "-fwrapv", f"-DPWM_K={k}", f"-DPWM_TOP={top}",
                           f"-DPWM_INTERP={interp}", f"-DPWM_CORRECT={correct}", f"-DPWM_ORDER={order}",
                           "-o", out, os.path.join(HERE, "pwm_kernel.c")])
    return ctypes.CDLL(out)


def run(lib, k, top, fs, tones, dbfs, mod=0.97, jitter_ps=0.0):
    n_frame = 2 * top * k
    pm.FSYS = fs * n_frame
    x, used = pm.tone(NS + PAD, fs, tones, dbfs, NS)
    xi = np.round(x * 8388607).astype(np.int32)
    coef = (ctypes.c_int32 * 6)()
    lib.pwm_coeffs.argtypes = [ctypes.c_double, ctypes.c_void_p]
    lib.pwm_coeffs(mod, coef)
    left, right = Ch(), Ch()
    words = np.zeros(len(xi) * k, dtype=np.uint32)
    silent = np.zeros(len(xi), dtype=np.int32)
    lib.pwm_block(ctypes.byref(left), ctypes.byref(right), coef, xi.ctypes, silent.ctypes,
                  ctypes.c_uint32(len(xi)), words.ctypes)
    cc = (words & 0xFFFF).astype(np.float64)[PAD * k:]
    t0 = np.arange(len(cc)) * 2.0 * top
    w = pm.waveform(t0 + 2 * top - cc, t0 + cc, len(cc) * 2 * top, jitter_ps)
    r = pm.analyse(w, used, mod / 2)
    r["cc"] = (cc.min(), cc.max())
    return r


RATES = [
    ("48k   K=8 TOP=400", 8, 400, 48000, dict(), 0),
    ("44.1k K=9 TOP=387", 9, 387, 44100, dict(), 0),
    ("96k   K=4 TOP=400", 4, 400, 96000, dict(), 0),
    ("48k   10ps jitter", 8, 400, 48000, dict(), 10),
    ("48k   30ps jitter", 8, 400, 48000, dict(), 30),
    ("48k   100ps jitter", 8, 400, 48000, dict(), 100),
]

TIERS = [
    ("A cubic + correction, 3rd", 8, 400, 48000, dict(), 0),
    ("B cubic, 3rd", 8, 400, 48000, dict(correct=0), 0),
    ("C cubic, 2nd", 8, 400, 48000, dict(correct=0, order=2), 0),
    ("D linear, 3rd", 8, 400, 48000, dict(interp=1, correct=0), 0),
    ("E linear, 2nd", 8, 400, 48000, dict(interp=1, correct=0, order=2), 0),
    ("F hold, 2nd", 8, 400, 48000, dict(interp=0, correct=0, order=2), 0),
    ("G hold, 1st", 8, 400, 48000, dict(interp=0, correct=0, order=1), 0),
    ("H hold, pattern table", 8, 400, 48000, dict(interp=0, correct=0, order=0), 0),
    ("I 4 pulses TOP=800 cubic, 3rd", 4, 800, 48000, dict(correct=0), 0),
    ("J 4 pulses TOP=800 linear, 2nd", 4, 800, 48000, dict(interp=1, correct=0, order=2), 0),
    ("K 4 pulses TOP=800 hold, 2nd", 4, 800, 48000, dict(interp=0, correct=0, order=2), 0),
]


def main():
    cases = TIERS if "tiers" in sys.argv[1:] else RATES
    print("columns per test: THD+N dB / dist dBFS / noise dBFS; last column is the 19 kHz level re 1 kHz")
    print(f"{'case':<32}" + "".join(f"{t[0]:>22}" for t in TESTS) + "   droop")
    for label, k, top, fs, opts, jit in cases:
        lib = build(k, top, **opts)
        line = f"{label:<32}"
        fund = {}
        for name, tones, dbfs in TESTS:
            r = run(lib, k, top, fs, tones, dbfs, jitter_ps=jit)
            fund[name] = r["fund"]
            line += f"{r['thdn']:>8.1f}/{r['dist']:>6.1f}/{r['noise']:>6.1f}"
        print(line + f"   {fund['19k -1'] - fund['1k -1']:+.2f} dB")


if __name__ == "__main__":
    main()
