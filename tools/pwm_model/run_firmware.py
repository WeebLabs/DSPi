"""Measures the firmware modulator (pwm_mod.c) through the edge model, beside the plan's figures.

Runs the RP2350 arithmetic; add rp2040 for the other form of High.
Usage: python3.14 run_firmware.py [rp2040] [quality] [rates] [delay]   (default: all three)
quality: the plan's Quality levels table at 48 kHz. rates: every level at each rate.
delay: low-frequency delay of the PWM waveform against the input, versus pwm_mod_delay_frames, and
the slot alignment left after the per-level offsets of pwm_fifo_math.h and the half-pulse preload.
"""
import ctypes
import os
import subprocess
import sys

import numpy as np

import pwm_fw as fw
import pwm_model as pm

NS = 16384
PAD = 64
MOD = 0.97
RATES = [("48k", 48000, 8, 400), ("44.1k", 44100, 9, 387), ("96k", 96000, 4, 400)]
# Plan doc "Quality levels": noise dBFS, THD+N dB at 1k/10k/19k, 19 kHz level re 1 kHz.
PLAN = {fw.LOW: (-93, -91, -60, -67, -2.4), fw.MEDIUM: (-108, -96, -58, -79, -1.4),
        fw.HIGH: (-108, -107, -105, -106, -1.4)}
TESTS = [("1k -1", [1000], -1), ("10k -1", [10000], -1), ("19k -1", [19000], -1)]


def waveform(words, k, top):
    """Pin level from the low-half compare values; the period's low part is centred."""
    cc = (words & 0xFFFF).astype(np.float64)
    t0 = np.arange(len(cc)) * 2.0 * top
    return pm.waveform(t0 + 2 * top - cc, t0 + cc, len(cc) * 2 * top)


def measure(lib, level, k, top, fs, tones, dbfs):
    pm.FSYS = fs * 2 * top * k
    x, used = pm.tone(NS + PAD, fs, tones, dbfs, NS)
    xi = np.round(x * 8388607).astype(np.int32)
    words, _ = fw.fw_stream(lib, level, k, top, xi, np.zeros_like(xi), chunks=[37, 5, 50, 1, 23])
    return pm.analyse(waveform(words[PAD * k:], k, top), used, MOD / 2)


def row(lib, level, k, top, fs):
    r = {name: measure(lib, level, k, top, fs, tones, dbfs) for name, tones, dbfs in TESTS}
    return (r["1k -1"]["noise"], r["1k -1"]["thdn"], r["10k -1"]["thdn"], r["19k -1"]["thdn"],
            r["19k -1"]["fund"] - r["1k -1"]["fund"])


def quality(lib):
    print("Quality levels at 48 kHz, firmware kernel (plan value in brackets)")
    print(f"{'level':<8}{'noise dBFS':>16}{'1k THD+N':>16}{'10k THD+N':>16}{'19k THD+N':>16}{'treble 19k':>16}")
    worst = 0.0
    for level in (fw.LOW, fw.MEDIUM, fw.HIGH):
        got = row(lib, level, 8, 400, 48000)
        worst = max(worst, max(abs(g - p) for g, p in zip(got, PLAN[level])))
        print(f"{fw.LEVEL_NAMES[level]:<8}" + "".join(f"{g:>9.1f} [{p:>4}]" for g, p in zip(got, PLAN[level])))
    print(f"largest difference from the plan: {worst:.2f} dB ({'within' if worst <= 1.0 else 'OUTSIDE'} 1 dB)\n")
    return worst <= 1.0


def rates(lib):
    print("Each level at each rate, firmware kernel")
    print(f"{'rate':<7}{'level':<8}{'noise dBFS':>11}{'1k THD+N':>10}{'10k THD+N':>11}{'19k THD+N':>11}{'treble':>8}")
    for rname, fs, k, top in RATES:
        for level in (fw.LOW, fw.MEDIUM, fw.HIGH):
            got = row(lib, level, k, top, fs)
            print(f"{rname:<7}{fw.LEVEL_NAMES[level]:<8}{got[0]:>11.1f}{got[1]:>10.1f}{got[2]:>11.1f}"
                  f"{got[3]:>11.1f}{got[4]:>+8.2f}")
    print()


OFFSETS_SRC = r"""
#include "pico/pwm_fifo_math.h"
uint32_t off_d(int lv, uint32_t k) { return pwm_fifo_offset((pwm_level_t)lv, k).d; }
uint32_t off_n(int lv, uint32_t k) { return pwm_fifo_offset((pwm_level_t)lv, k).n; }
int32_t off_err(int lv, uint32_t k) { return pwm_fifo_offset_error_halfpulses((pwm_level_t)lv, k); }
uint32_t pipeline_pulses(void) { return PWM_PIPELINE_PULSES; }
"""


def build_offsets():
    """ctypes view of the firmware's per-level offsets (header-only, so compiled here)."""
    src = os.path.join(fw.BUILD, "offsets.c")
    out = os.path.join(fw.BUILD, "offsets.dylib")
    open(src, "w").write(OFFSETS_SRC)
    subprocess.check_call(["cc", "-O2", "-shared", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                           "-I", os.path.join(fw.LIB_DIR, "include"), "-o", out, src, fw.FW_SRC])
    o = ctypes.CDLL(out)
    for name in ("off_d", "off_n", "pipeline_pulses"):
        getattr(o, name).restype = ctypes.c_uint32
    o.off_err.restype = ctypes.c_int32
    return o


def delay(lib):
    """Phase delay at low frequency. Time zero for frame f is the start of pulse period f*K. The
    start preload advances every slot half a pulse, so the compensation is d*K + (n - pipeline) + 1/2."""
    print("Modulator delay: measured vs pwm_mod_delay_frames + residual, and the offset left after compensation")
    offs = build_offsets()
    pipe = offs.pipeline_pulses()
    ok = True
    for rname, fs, k, top in RATES:
        period = 2 * top
        pm.FSYS = fs * period * k
        for level in (fw.LOW, fw.MEDIUM, fw.HIGH):
            res = []
            for f0 in (fs / 128, fs / 64):
                n = 8192
                f = np.arange(n + PAD)
                xi = np.round(0.5 * 8388607 * np.sin(2 * np.pi * f0 * f / fs + 0.4)).astype(np.int32)
                words, _ = fw.fw_stream(lib, level, k, top, xi, np.zeros_like(xi))
                w = waveform(words, k, top)
                t = (np.arange(len(w)) + 0.5) * pm.BIN                    # bin centres, sys cycles
                sl = slice(PAD * k * period // pm.BIN, (PAD + n) * k * period // pm.BIN)
                ph_out = np.angle(np.sum(w[sl] * np.exp(-2j * np.pi * f0 * t[sl] / pm.FSYS)))
                # Input as sin(phi(t)), phi = 2 pi f0 t + 0.4, so its correlation phase is 0.4 - pi/2.
                lag = np.mod(0.4 - np.pi / 2 - ph_out, 2 * np.pi) / (2 * np.pi * f0) * pm.FSYS
                res.append(lag / period)
            d = lib.pwm_mod_delay_frames(level)
            r = lib.pwm_mod_delay_residual_halfpulses(level, k) / 2
            expect = d * k + r
            ok &= all(abs(m - expect) < 0.05 for m in res)
            # Left after compensation: negative means the slot plays early. Only Low at even K may be off.
            comp = offs.off_d(level, k) * k + (offs.off_n(level, k) - pipe) + 0.5
            left = [m - comp for m in res]
            want = offs.off_err(level, k) / 2
            ok &= offs.off_d(level, k) == d and all(abs(x - want) < 0.05 for x in left)
            ok &= want == (-0.5 if level == fw.LOW and k % 2 == 0 else 0.0)
            us = left[0] * period / pm.FSYS * 1e6
            print(f"{rname:<7}{fw.LEVEL_NAMES[level]:<8} measured {res[0]:7.3f} / {res[1]:7.3f} pulses   "
                  f"expected {d} frames + {r:.1f} pulses = {expect:.1f}   n={offs.off_n(level, k)}   "
                  f"after compensation {left[0]:+.3f} pulses ({us:+.2f} us)")
    print("delay check", "PASS" if ok else "FAIL", "\n")
    return ok


def main():
    want = [a for a in sys.argv[1:] if a != "rp2040"] or ["quality", "rates", "delay"]
    lib = fw.build_fw(mul32=int("rp2040" not in sys.argv))
    ok = True
    if "quality" in want:
        ok &= quality(lib)
    if "rates" in want:
        rates(lib)
    if "delay" in want:
        ok &= delay(lib)
    fw.cleanup()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
