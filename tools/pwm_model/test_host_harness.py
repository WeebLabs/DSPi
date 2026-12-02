"""Builds the unmodified pico_audio_pwm_multi library against fake RP2040/RP2350 registers and runs
the scenario tests in host_harness/harness.c (setup, ramps, stops, flash windows, pump timing).

Builds both platforms, plain and under ASan/UBSan. Exits non-zero on any FAIL or XPASS.
Usage: python3.14 test_host_harness.py [name-filter] [--no-sanitize]
"""
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
LIB = os.path.join(REPO, "firmware", "pico-extras", "src", "rp2_common", "pico_audio_pwm_multi")
HARNESS = os.path.join(HERE, "host_harness")
CFLAGS = ["-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
          "-I", os.path.join(HARNESS, "stubs"), "-I", os.path.join(LIB, "include"), "-I", LIB,
          "-I", os.path.join(REPO, "firmware", "DSPi")]
SANITIZE = ["-fsanitize=address,undefined", "-fno-sanitize-recover=undefined"]


def build(out_dir, rp2350, extra):
    tag = ("rp2350" if rp2350 else "rp2040") + ("_san" if extra else "")
    exe = os.path.join(out_dir, "harness_" + tag)
    defs = [f"-DPICO_RP2350={1 if rp2350 else 0}"]
    mod_obj = os.path.join(out_dir, f"pwm_mod_{tag}.o")
    subprocess.check_call(["cc", *CFLAGS, *defs, *extra, "-Dpwm_mod_run=pwm_mod_run_real", "-c",
                           os.path.join(LIB, "pwm_mod.c"), "-o", mod_obj])
    subprocess.check_call(["cc", *CFLAGS, *defs, *extra, os.path.join(HARNESS, "harness.c"), mod_obj,
                           "-lm", "-o", exe])
    return tag, exe


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    sanitize = "--no-sanitize" not in sys.argv
    flt = args[:1]
    failed = False
    with tempfile.TemporaryDirectory(prefix="pwm_harness_") as tmp:
        variants = [(rp, []) for rp in (False, True)]
        if sanitize:
            variants += [(rp, SANITIZE) for rp in (False, True)]
        for rp2350, extra in variants:
            tag, exe = build(tmp, rp2350, extra)
            print(f"== {tag}", flush=True)
            r = subprocess.run([exe, *flt], capture_output=True, text=True)
            sys.stdout.write(r.stdout)
            if r.stderr:
                sys.stdout.write(r.stderr)
            if r.returncode != 0:
                failed = True
    print("FAILED" if failed else "OK")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
