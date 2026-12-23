"""ctypes binding for the firmware modulator (pico_audio_pwm_multi/pwm_mod.c) and the prototype kernel."""
import ctypes
import os
import shutil
import subprocess
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
LIB_DIR = os.path.join(REPO, "firmware", "pico-extras", "src", "rp2_common", "pico_audio_pwm_multi")
FW_SRC = os.path.join(LIB_DIR, "pwm_mod.c")
PROTO_SRC = os.path.join(HERE, "pwm_kernel.c")
BUILD = tempfile.mkdtemp(prefix="pwm_fw_")
FIFO_WORDS = 512
LOW, MEDIUM, HIGH = 0, 1, 2
LEVEL_NAMES = {LOW: "Low", MEDIUM: "Medium", HIGH: "High"}
# Prototype build options that each firmware level must reproduce exactly.
LEVEL_PROTO = {LOW: dict(interp=0, correct=0, order=2), MEDIUM: dict(interp=3, correct=0, order=3),
               HIGH: dict(interp=3, correct=1, order=3)}


class Ch(ctypes.Structure):
    _fields_ = [("hist", ctypes.c_int32 * 9), ("z", ctypes.c_uint32 * 4), ("i", ctypes.c_uint32 * 4),
                ("e", ctypes.c_int32 * 3), ("c", ctypes.c_int32 * 2)]


class Cfg(ctypes.Structure):
    _fields_ = [("c", ctypes.c_int32 * 6), ("k", ctypes.c_uint32), ("top", ctypes.c_uint32),
                ("level", ctypes.c_uint8)]


def build_fw(extra=(), mul32=1):
    """mul32 picks High's arithmetic: 1 as on the RP2350, 0 as on the RP2040."""
    extra = [*extra, f"-DPWM_MOD_HIGH_MUL32={mul32}"]
    tag = "_".join(a.strip("-").replace("=", "") for a in extra) or "plain"
    out = os.path.join(BUILD, f"pwm_mod_{tag}.dylib")
    subprocess.check_call(["cc", "-O2", "-shared", "-std=gnu11", "-Wall", "-Wextra", "-Werror", *extra,
                           "-I", os.path.join(LIB_DIR, "include"), "-o", out, FW_SRC])
    lib = ctypes.CDLL(out)
    lib.pwm_mod_config.restype = ctypes.c_bool
    lib.pwm_mod_config.argtypes = [ctypes.POINTER(Cfg), ctypes.c_int, ctypes.c_uint32, ctypes.c_uint32]
    lib.pwm_mod_run.restype = None
    lib.pwm_mod_run.argtypes = [ctypes.POINTER(Cfg), ctypes.POINTER(Ch), ctypes.c_void_p, ctypes.c_uint32,
                                ctypes.c_uint32, ctypes.c_bool, ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32]
    lib.pwm_mod_delay_frames.restype = ctypes.c_uint32
    lib.pwm_mod_delay_residual_halfpulses.restype = ctypes.c_uint32
    return lib


def ubsan_flags():
    """Returns UBSan flags if this compiler can build and load a sanitized dylib, else None."""
    flags = ["-fsanitize=undefined", "-fno-sanitize-recover=all"]
    try:
        build_fw(flags)
        return flags
    except (subprocess.CalledProcessError, OSError):
        return None


def build_proto(k, top, level, mul32=1):
    o = LEVEL_PROTO[level]
    out = os.path.join(BUILD, f"pwm_kernel_{k}_{top}_{level}_{mul32}.dylib")
    subprocess.check_call(["cc", "-O2", "-shared", "-fwrapv", f"-DPWM_K={k}", f"-DPWM_TOP={top}",
                           f"-DPWM_INTERP={o['interp']}", f"-DPWM_CORRECT={o['correct']}",
                           f"-DPWM_ORDER={o['order']}", f"-DPWM_MUL32={mul32}", "-o", out, PROTO_SRC])
    lib = ctypes.CDLL(out)
    lib.pwm_coeffs.argtypes = [ctypes.c_double, ctypes.c_void_p]
    return lib


def proto_block(lib, k, left, right, mod=0.97):
    coef = (ctypes.c_int32 * 6)()
    lib.pwm_coeffs(mod, coef)
    l, r = Ch(), Ch()
    left = np.ascontiguousarray(left, dtype=np.int32)
    right = np.ascontiguousarray(right, dtype=np.int32)
    words = np.zeros(len(left) * k, dtype=np.uint32)
    lib.pwm_block(ctypes.byref(l), ctypes.byref(r), coef, left.ctypes, right.ctypes,
                  ctypes.c_uint32(len(left)), words.ctypes)
    return words, np.array(coef[:], dtype=np.int64)


def clamp_top(words, top):
    """The compare values as the pin plays them: anything past TOP is the same fully high pulse."""
    return np.minimum(words & 0xFFFF, top) | (np.minimum(words >> 16, top) << 16)


def fw_stream(lib, level, k, top, left, right, swap=False, chunks=None, ring_frames=512,
              ring_start=0, fifo_start=0):
    """Runs the firmware kernel through a wrapping ring and FIFO the way the pump does."""
    cfg = Cfg()
    if not lib.pwm_mod_config(ctypes.byref(cfg), level, k, top):
        raise ValueError(f"pwm_mod_config rejected level {level} k {k} top {top}")
    ch = (Ch * 2)()
    ring = np.zeros(2 * ring_frames, dtype=np.int32)
    fifo = np.zeros(FIFO_WORDS, dtype=np.uint32)
    n_total = len(left)
    out = np.empty(n_total * k, dtype=np.uint32)
    chunks = chunks if chunks is not None else [min(FIFO_WORDS // k, n_total)]
    pos, ci = 0, 0
    rf, fw = ring_start & 0xFFFFFFFF, fifo_start % FIFO_WORDS
    mask = ring_frames - 1
    while pos < n_total:
        n = int(min(chunks[ci % len(chunks)], n_total - pos))
        ci += 1
        idx = (rf + np.arange(n, dtype=np.int64)) & mask
        ring[2 * idx] = left[pos:pos + n]
        ring[2 * idx + 1] = right[pos:pos + n]
        lib.pwm_mod_run(ctypes.byref(cfg), ch, ring.ctypes, mask, rf, swap, fifo.ctypes, fw, n)
        widx = (fw + np.arange(n * k)) % FIFO_WORDS
        out[pos * k:(pos + n) * k] = fifo[widx]
        pos += n
        rf = (rf + n) & 0xFFFFFFFF
        fw = (fw + n * k) % FIFO_WORDS
    return out, np.array(cfg.c[:], dtype=np.int64)


def cleanup():
    shutil.rmtree(BUILD, ignore_errors=True)
