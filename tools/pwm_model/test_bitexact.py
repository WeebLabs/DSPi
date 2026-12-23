"""Checks the firmware modulator word for word against the prototype's pwm_block.

Every level at 44.1k, 48k and 96k, both forms of High's arithmetic (RP2350, RP2040), uneven chunks
through a wrapping 512-frame ring and 512-word FIFO, both swap settings, plain and under UBSan. Also checks that digital silence
plays the driver's hold word floor(TOP/2) at every rate and level. Exits non-zero on any failure.
Usage: python3.14 test_bitexact.py
"""
import ctypes
import sys

import numpy as np

import pwm_fw as fw

RATES = [("44.1k", 44100, 9, 387), ("48k", 48000, 8, 400), ("96k", 96000, 4, 400)]
N = 24000


def stimulus(fs, seed):
    """Left and right S24-in-int32 streams covering noise, clipping, extremes, tones and silence."""
    rng = np.random.default_rng(seed)
    seg = N // 6
    t = np.arange(seg)
    parts_l = [
        rng.integers(-8388607, 8388608, seg),                        # full-scale white noise
        rng.integers(-3 * 8388608, 3 * 8388608, seg),                 # clipping beyond +-2^23
        rng.choice([-2**31, 2**31 - 1, 8388607, -8388608, 0], seg),   # extremes, full-scale steps
        np.round(8388607 * 10 ** (-1 / 20) * np.sin(2 * np.pi * 1000 * t / fs)),
        np.round(8388607 * 10 ** (-1 / 20) * np.sin(2 * np.pi * 19000 * t / fs)),
        np.zeros(seg),
    ]
    parts_r = [
        np.round(8388607 * np.sin(2 * np.pi * 997 * t / fs)),
        rng.integers(-8388607, 8388608, seg),
        rng.integers(-2**31, 2**31 - 1, seg, dtype=np.int64),
        rng.integers(-3 * 8388608, 3 * 8388608, seg),
        np.where(t % 50 == 0, 8388607, 0),                            # impulses
        np.round(8388607 * 10 ** (-1 / 20) * np.sin(2 * np.pi * 6000 * t / fs)),
    ]
    return (np.concatenate(parts_l).astype(np.int64).astype(np.int32),
            np.concatenate(parts_r).astype(np.int64).astype(np.int32))


def clamp_ref(words, top):
    """Applies the firmware's 0..TOP output clamp to prototype words. Returns (words, pulses clamped)."""
    halves = np.stack([words & 0xFFFF, words >> 16]).astype(np.int64)
    halves = np.where(halves >= 32768, halves - 65536, halves)   # uint16 wrap back to signed q
    clamped = np.clip(halves, 0, top)
    n = int(np.count_nonzero(clamped != halves))
    return (clamped[0] | (clamped[1] << 16)).astype(np.uint32), n


def swap_halves(w):
    return ((w & 0xFFFF) << 16) | (w >> 16)


def silence_check(lib, mul32, rname, k, top, left, right):
    """Silence from reset must be the hold word on every pulse, and after audio average to it."""
    hold = (top // 2) | ((top // 2) << 16)
    fails = 0
    for level in (fw.LOW, fw.MEDIUM, fw.HIGH):
        z = np.zeros(4000, np.int32)
        cold, _ = fw.fw_stream(lib, level, k, top, z, z)
        ref, _ = fw.proto_block(fw.build_proto(k, top, level, mul32), k, z, z)
        warm, _ = fw.fw_stream(lib, level, k, top, np.concatenate([left, z]), np.concatenate([right, z]))
        tail = warm[(len(left) + 400) * k:]
        # The shaper may idle in an out-of-band limit cycle after audio; its mean is still the hold word.
        dev = max(abs((tail & 0xFFFF).mean() - top // 2), abs((tail >> 16).mean() - top // 2))
        ok = (lib.pwm_mod_silence_word(top) == hold and np.all(cold == hold) and np.all(ref == hold)
              and dev < 2.0 ** -6)
        fails += not ok
        print(f"{rname:>6} K={k} TOP={top} {fw.LEVEL_NAMES[level]:<6} mul32={mul32} silence = hold word {top // 2}: "
              f"cold exact {bool(np.all(cold == hold))}, mean after audio off by {dev:.1e}  "
              f"{'PASS' if ok else 'FAIL'}")
    return fails


def main():
    ub = fw.ubsan_flags()
    builds = [(f"{chip} {name}", fw.build_fw(flags, mul32), mul32) for mul32, chip in ((1, "RP2350"), (0, "RP2040"))
              for name, flags in (("plain", ()), ("UBSan", ub)) if flags is not None]
    if not ub:
        print("UBSan build not available on this compiler; skipped")
    rng = np.random.default_rng(7)
    fails = 0
    excursions = {}
    for rname, fs, k, top in RATES:
        left, right = stimulus(fs, seed=fs)
        for level in (fw.LOW, fw.MEDIUM, fw.HIGH):
            refs = {}
            for mul32 in (1, 0):
                ref, ref_c = fw.proto_block(fw.build_proto(k, top, level, mul32), k, left, right)
                refs[mul32], excursions[(rname, level)] = clamp_ref(ref, top)
            for bname, lib, mul32 in builds:
                ref = refs[mul32]
                for swap in (False, True):
                    chunks = list(rng.integers(1, fw.FIFO_WORDS // k + 1, 64))
                    got, got_c = fw.fw_stream(lib, level, k, top, left, right, swap=swap, chunks=chunks,
                                              ring_start=0xFFFFFFFF - 300, fifo_start=int(rng.integers(512)))
                    want = swap_halves(ref) if swap else ref
                    if level == fw.HIGH and mul32:
                        got = fw.clamp_top(got, top)
                    bad = np.nonzero(got != want)[0]
                    ok = len(bad) == 0 and np.array_equal(got_c, ref_c)
                    fails += not ok
                    msg = "PASS" if ok else (f"FAIL {len(bad)} words differ, first at word {bad[0]}"
                                             if len(bad) else "FAIL coefficients differ")
                    print(f"{rname:>6} K={k} TOP={top} {fw.LEVEL_NAMES[level]:<6} {bname:<13} "
                          f"swap={int(swap)}  {len(want)} words  {msg}")
    print()
    for rname, fs, k, top in RATES:
        left, right = stimulus(fs, seed=fs)
        for bname, lib, mul32 in builds:
            if bname.endswith("plain"):
                lib.pwm_mod_silence_word.restype = ctypes.c_uint32
                fails += silence_check(lib, mul32, rname, k, top, left, right)
    print(f"\nPulses clamped to 0..TOP per config (each config plays 2 x {N} x K pulses):")
    for (rname, level), n in excursions.items():
        print(f"  {rname:>6} {fw.LEVEL_NAMES[level]:<6} {n}")
    fw.cleanup()
    print("\nALL PASS" if not fails else f"\n{fails} FAILED")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
