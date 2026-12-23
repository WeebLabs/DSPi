#!/usr/bin/env python3
"""PWM wire measurements on the DSPI_WIRECAP build (clock master, USB input, signal generator).

  pwm_wire.py run -o out.json [--rate 48000] [--pins 10]   whole PWM measurement set
Slot 0 is PWM on GPIO pins/pins+1; slots 1..3 stay on their pins (S/PDIF by default) as references.
Decoder: pwm_decode.py. Everything it changes is live state; nothing is saved to flash unless --flash.
"""

from __future__ import annotations

import argparse
import json
import struct
import sys
import time

import numpy as np

from rig import Rig, BCK_PIN, LRCK_PIN
import decode
import pwm_decode

LEVEL_NAMES = {0: "low", 1: "medium", 2: "high"}
NOISE_DB = -6.0
SINE_HZ = 3000.0
SINE_DB = -3.0


def log(*a):
    print(*a, flush=True)


class PwmBench:
    def __init__(self, rig: Rig, left_pin: int):
        self.r = rig
        self.d = rig.d
        self.lp = left_pin
        self.nout = self.d.pget("SYS.PLATFORM")[3]

    def tryset(self, cmd, data=b"", addr=0):
        from dspi_test.device import PagedStall
        try:
            self.d.pset(cmd, data, addr)
            return "VC_OK"
        except PagedStall as s:
            return s.result_name

    def settle(self, s=0.8):
        time.sleep(s)
        self.d.wait_ready(timeout_s=8)
        time.sleep(0.3)

    def siggen(self, kind=2, level=NOISE_DB, p1=0.0):
        cfg = struct.pack("<BBHHBBfIHH4f", 1, kind, (1 << self.nout) - 1, 0, 0x01, 0, level, 0, 0, 0,
                          p1, 0, 0, 0)
        return self.tryset("MEAS.SIGGEN_CONFIG", cfg), self.tryset("MEAS.SIGGEN_START")

    def siggen_running(self):
        return self.d.pget("MEAS.SIGGEN_STATUS")[1] in (1, 2, 3)

    def types(self):
        return [self.d.pget("OUTPUT.TYPE", i)[0] for i in range(4)]

    def set_type(self, slot, ty):
        r = self.tryset("OUTPUT.TYPE", bytes([ty]), slot)
        self.settle(1.0)
        for _ in range(30):
            if self.d.pget("OUTPUT.TYPE", slot)[0] == ty:
                break
            time.sleep(0.2)
        return r

    def set_level(self, lv):
        r = self.tryset("OUTPUT.PWM_LEVEL", bytes([lv]), 0)
        self.settle(1.0)
        return r

    def kt(self, rate):
        # Mirrors pwm_fifo_derive_rate(): smallest K with an exact split, TOP <= 400 and K * fs <= 396.9 kHz.
        div = round(struct.unpack("<I", self.d.pget("SYS.SYSTEM_STATUS")[0:4])[0] / rate)
        for k in range(1, 17):
            if div % (2 * k) == 0 and div // (2 * k) <= 400 and rate * k <= 396900:
                return k, div // (2 * k)
        return None, None

    def counters(self):
        from dspi_test import telemetry as t
        p = t.pipeline_stats(self.d); x = t.spdif_tx_stats(self.d)
        return dict(late=p["pwm_late_writes"], und=p["ring_underruns"], drops=p["ring_drops"],
                    starv=[x[f"dma_starvations_{i}"] for i in range(4)])

    def capture(self, base, count, div, tries=4):
        for _ in range(tries):
            c = self.r.capture(base, count, div)
            if not c.stalled:
                return c
        return c

    def measure(self, rate, tag, ref_slots=(1, 2, 3), sig="sine", polarity=1):
        """One alignment measurement: 8 pins from GPIO 6 at divider 2 (153.6 MS/s, 640 us)."""
        k, top = self.kt(rate)
        types = self.types()
        base = min(6, self.lp)
        cap = self.capture(base, 8, 2)
        fs = cap.rate_hz
        res = dict(tag=tag, rate=rate, k=k, top=top, types=types, fs=fs, stalled=cap.stalled,
                   level=self.d.pget("OUTPUT.PWM_LEVEL", 0)[0], counters=self.counters())
        pl = pwm_decode.pwm_pulses(cap.line(self.lp), fs, cap.clk_hz, top)
        pr = pwm_decode.pwm_pulses(cap.line(self.lp + 1), fs, cap.clk_hz, top)
        res["pwm_left"] = {kk: v for kk, v in pl.items() if kk not in ("centre", "cc")}
        res["pwm_right"] = {kk: v for kk, v in pr.items() if kk not in ("centre", "cc")}
        if pl["n"] and pr["n"]:
            # Both channels of one slice share the counter, so their low centres coincide.
            m = min(pl["n"], pr["n"])
            res["lr_centre_offset_cycles"] = float(np.median(pr["centre"][:m] - pl["centre"][:m]) * pl["cycles_per_tick"])
        res["refs"] = {}
        res["phase_ns"] = None
        for s in ref_slots:
            pin = 6 + s if s else None
            if pin is None or types[s] != 0 or not (base <= pin < base + 8):
                continue
            sp = decode.spdif_decode(cap.line(pin), fs, rate)
            fr = sp.get("frames", [])
            e = dict(frames=len(fr), errors=sp.get("errors"))
            if res["phase_ns"] is None and len(fr) >= 8 and pl["n"]:
                res["phase_ns"] = pwm_decode.pulse_phase_ns(pl, fr, fs, rate * k)
            if sig == "sine":
                e["sine"] = pwm_decode.sine_delay(pl, fr, fs, rate, SINE_HZ, polarity=polarity)
            else:
                e["noise"] = pwm_decode.pwm_delay(pl, fr, fs, rate, chan=1)
                if res["level"] == 0:
                    e["hold"] = pwm_decode.hold_delay(pl, fr, fs, rate, k)
            res["refs"][str(s)] = e
        # S/PDIF to S/PDIF reference residuals (sanity: identical clock, exact frames).
        lines = {s: decode.spdif_decode(cap.line(6 + s), fs, rate) for s in ref_slots if types[s] == 0}
        res["spdif_pairs"] = {f"{a}-{b}": decode.match_offset(lines[a], lines[b], fs, rate)
                              for a in lines for b in lines if a < b}
        return res

    def i2s_measure(self, rate, slot, polarity=1):
        """32 pins at divider 2 (160 us): PWM delay against an I2S slot (data on 6 + slot, clocks 24/25)."""
        k, top = self.kt(rate)
        cap = self.capture(0, 32, 2)
        fs = cap.rate_hz
        pl = pwm_decode.pwm_pulses(cap.line(self.lp), fs, cap.clk_hz, top)
        i2 = decode.i2s_decode(cap.line(BCK_PIN), cap.line(LRCK_PIN), cap.line(6 + slot), fs)
        fr = i2.get("frames", [])
        return dict(rate=rate, slot=slot, frames=len(fr), errors=i2.get("errors"), stalled=cap.stalled,
                    sine=pwm_decode.sine_delay(pl, fr, fs, rate, SINE_HZ, polarity=polarity))

    def idle(self, rate):
        k, top = self.kt(rate)
        cap = self.capture(min(6, self.lp), 8, 2)
        pl = pwm_decode.pwm_pulses(cap.line(self.lp), cap.rate_hz, cap.clk_hz, top)
        out = {kk: v for kk, v in pl.items() if kk not in ("centre", "cc")}
        if pl["n"]:
            vals, cnt = np.unique(np.rint(pl["cc"]).astype(int), return_counts=True)
            out["cc_hist"] = {int(v): int(c) for v, c in zip(vals, cnt)}
        out["expected_idle_cc"] = top // 2
        return out

    def ramp(self, action, rate, div=128):
        """One pin at a slow rate (2.4 MS/s, about 330 ms) around an action, as a duty curve."""
        st0 = self.r.cap_status()["seq"]
        nbytes = self.r.buffer_bytes()
        self.d.pset("DIAG.WIRECAP_ARM", struct.pack("<BBHBBI", self.lp, 1, div, 0, 0, nbytes))
        t0 = time.monotonic()
        time.sleep(0.02)
        r = action()
        while self.r.cap_status()["state"] != 2 and time.monotonic() - t0 < 3:
            time.sleep(0.01)
        st = self.r.cap_status()
        raw = bytearray()
        for chunk in range((nbytes + 255) // 256):
            raw += self.d.pget("DIAG.WIRECAP_READ", chunk, length=256)
        words = np.frombuffer(bytes(raw[:nbytes]), dtype="<u4")
        bits = ((words[:, None] >> np.arange(32, dtype=np.uint32)[None, :]) & 1).astype(np.uint8).ravel()
        fs = st["clk_hz"] / div
        t_us, duty = pwm_decode.duty_curve(bits, fs, 200.0)
        return dict(action_result=r, fs=fs, stalled=st["stalled"], t_us=t_us.round(1).tolist(),
                    duty=duty.round(4).tolist(), seq=(st0, st["seq"]))


def summarize_ramp(rp: dict) -> dict:
    """Duty curve summary. S/PDIF on the same pin also reads 50 %, so the dip to 0 % marks the switch."""
    t = np.array(rp["t_us"]); d = np.array(rp["duty"])
    out = dict(start_duty=float(d[:5].mean()), end_duty=float(d[-5:].mean()), curve_t_us=rp["t_us"],
               curve_duty=rp["duty"], min_duty=float(d.min()), t_min_us=float(t[np.argmin(d)]))
    low = np.flatnonzero(d < 0.02)
    if len(low):
        out["zero_from_us"] = float(t[low[0]]); out["zero_to_us"] = float(t[low[-1]])
        after = d[low[-1] + 1:]; ta = t[low[-1] + 1:]
        for frac in (0.1, 0.5, 0.9):
            i = np.flatnonzero(after > 0.5 * frac)
            if len(i):
                out[f"rise_{int(frac * 100)}pct_us"] = float(ta[i[0]])
        before = d[:low[0]]; tb = t[:low[0]]
        for frac in (0.9, 0.5, 0.1):
            i = np.flatnonzero(before > 0.5 * frac)
            if len(i):
                out[f"fall_last_above_{int(frac * 100)}pct_us"] = float(tb[i[-1]])
    lo, hi = min(d[:5].mean(), d[-5:].mean()), max(d[:5].mean(), d[-5:].mean())
    if hi - lo > 0.2:
        a = lo + 0.1 * (hi - lo); b = lo + 0.9 * (hi - lo)
        rising = d[-5:].mean() > d[:5].mean()
        idx = np.flatnonzero(d > a if rising else d < b)
        idx2 = np.flatnonzero(d > b if rising else d < a)
        if len(idx) and len(idx2):
            out["t10_us"] = float(t[idx[0]]); out["t90_us"] = float(t[idx2[0]])
            out["ramp_10_90_ms"] = round((t[idx2[0]] - t[idx[0]]) / 1000, 2)
        out["monotonic_steps_violations"] = int(np.sum(np.diff(d) * (1 if rising else -1) < -0.03))
    return out


def cmd_run(args):
    rig = Rig()
    b = PwmBench(rig, args.pins)
    d = b.d
    doc = dict(started=time.strftime("%Y-%m-%d %H:%M:%S"), left_pin=args.pins, rate=args.rate,
               build=d.pget("SYS.BUILD_INFO", length=64)[:48].split(b"\0")[0].decode(), steps=[])
    meas = doc["steps"]

    def add(step, **kw):
        kw["step"] = step
        meas.append(kw)
        log(json.dumps(kw, default=str)[:600])

    # Setup: master, USB input, rate, slot 0 pins, all S/PDIF, generator on.
    if d.pget("CLOCK.I2S_CLOCK_MODE")[0] != 0:
        b.tryset("CLOCK.I2S_CLOCK_MODE", b"\x00")
    if d.pget("INPUT.SOURCE")[0] != 0:
        b.tryset("INPUT.SOURCE", b"\x00"); b.settle(1.0)
    if rig.rate() != args.rate:
        rig.request_rate(args.rate); rig.wait_settled(args.rate)
    for s in range(4):
        if b.types()[s] != 0:
            b.set_type(s, 0)
    if d.pget("OUTPUT.PIN", 0)[0] != args.pins:
        add("pin0", r=b.tryset("OUTPUT.PIN", bytes([args.pins]), 0)); b.settle(1.0)
    add("pins", left=d.pget("OUTPUT.PIN", 0)[0], right=d.pget("OUTPUT.PIN_R", 0)[0], rate=rig.rate())
    for o in range(b.nout):
        if not d.pget("ROUTE.OUTPUT_ENABLE", o)[0]:
            b.tryset("ROUTE.OUTPUT_ENABLE", b"\x01", o)
    b.set_level(args.level)
    # Full-scale reference: master volume to 0 dB for the run, put back at the end.
    mv0 = d.pget("ROUTE.MASTER_VOLUME")
    add("master_volume", was=struct.unpack("<f", mv0)[0], r=b.tryset("ROUTE.MASTER_VOLUME", struct.pack("<f", 0.0)))

    # Start ramp, then idle duty with the generator off.
    add("ramp_start", **summarize_ramp(b.ramp(lambda: b.tryset("OUTPUT.TYPE", b"\x02", 0), args.rate)))
    b.settle(1.0)
    add("idle", **b.idle(args.rate))

    pol = 1
    for lv in args.levels:
        add("level_set", level=lv, r=b.set_level(lv))
        b.siggen(); time.sleep(0.8)
        m = b.measure(args.rate, f"L{lv}_noise", sig="noise")
        add(f"noise_level{lv}", **m)
        g = [r["noise"]["gain"] for r in m["refs"].values() if r.get("noise") and "gain" in r["noise"]]
        if g:
            pol = 1 if np.median(g) > 0 else -1
        b.siggen(kind=0, level=SINE_DB, p1=SINE_HZ); time.sleep(0.8)
        for rep in range(args.reps):
            add(f"sine_level{lv}_rep{rep}", **b.measure(args.rate, f"L{lv}_sine", polarity=pol))
    doc["polarity"] = pol
    b.set_level(args.level)
    # Level changes are live swaps: High -> Low -> High must land the same offset.
    for rep in range(args.reps):
        b.set_level(0); b.set_level(2)
        if not b.siggen_running():
            b.siggen(kind=0, level=SINE_DB, p1=SINE_HZ)
        time.sleep(0.6)
        add(f"after_level_cycle{rep}", **b.measure(args.rate, "level_cycle", polarity=pol))

    # Repeated synchronized starts: type switch away and back, pin-preserving.
    for rep in range(args.reps):
        b.set_type(0, 0); b.set_type(0, 2)
        if not b.siggen_running():
            b.siggen(kind=0, level=SINE_DB, p1=SINE_HZ)
        time.sleep(0.6)
        add(f"after_type_cycle{rep}", **b.measure(args.rate, "type_cycle", polarity=pol))
    # Other slot switched (restarts every slot together).
    b.set_type(2, 1); b.set_type(2, 0)
    if not b.siggen_running():
        b.siggen(kind=0, level=SINE_DB, p1=SINE_HZ)
    time.sleep(0.6)
    add("after_other_slot_cycle", **b.measure(args.rate, "other_slot_cycle", polarity=pol))
    # Bulk re-apply (deferred full restart, no flash).
    blob = d.pget("STORE.ALL_PARAMS")
    add("bulk_reapply", r=b.tryset("STORE.ALL_PARAMS", blob)); b.settle(1.5)
    if not b.siggen_running():
        b.siggen(kind=0, level=SINE_DB, p1=SINE_HZ)
    time.sleep(0.6)
    add("after_bulk_reapply", **b.measure(args.rate, "bulk", polarity=pol))
    if args.flash:
        for rep in range(2):
            add(f"flash_write{rep}", r=b.tryset("STORE.PRESET_SAVE", b"", 9)); b.settle(2.0)
            if not b.siggen_running():
                b.siggen(kind=0, level=SINE_DB, p1=SINE_HZ)
            time.sleep(0.6)
            add(f"after_flash_write{rep}", **b.measure(args.rate, "flash", polarity=pol))
    # I2S reference: slot 2 I2S (BCK must sit on 24 for the 32-pin capture).
    if args.i2s:
        if d.pget("CLOCK.I2S_BCK_PIN", 0)[0] != BCK_PIN:
            add("bck", r=b.tryset("CLOCK.I2S_BCK_PIN", bytes([BCK_PIN]), 0)); b.settle(1.0)
        b.set_type(2, 1)
        if not b.siggen_running():
            b.siggen(kind=0, level=SINE_DB, p1=SINE_HZ)
        time.sleep(0.6)
        for rep in range(2):
            add(f"i2s_ref{rep}", **b.i2s_measure(args.rate, 2, polarity=pol))
        add("mixed_spdif_ref", **b.measure(args.rate, "mixed", polarity=pol))
        b.set_type(2, 0)
    # Stop ramp: type switch away from PWM.
    b.tryset("MEAS.SIGGEN_STOP_NOW"); time.sleep(0.3)
    add("ramp_stop", **summarize_ramp(b.ramp(lambda: b.tryset("OUTPUT.TYPE", b"\x00", 0), args.rate)))
    b.settle(1.0)
    add("master_volume_restore", r=b.tryset("ROUTE.MASTER_VOLUME", mv0))
    doc["finished"] = time.strftime("%Y-%m-%d %H:%M:%S")
    with open(args.output, "w") as f:
        json.dump(doc, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    log(f"wrote {args.output}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("-o", "--output", required=True)
    r.add_argument("--rate", type=int, default=48000)
    r.add_argument("--pins", type=int, default=10)
    r.add_argument("--level", type=int, default=2)
    r.add_argument("--levels", type=lambda s: [int(x) for x in s.split(",")], default=[0, 1, 2])
    r.add_argument("--reps", type=int, default=3)
    r.add_argument("--flash", action="store_true", help="also measure across preset saves to slot 9")
    r.add_argument("--i2s", action="store_true", help="also measure against an I2S slot")
    args = ap.parse_args()
    if args.cmd == "run":
        cmd_run(args)


if __name__ == "__main__":
    sys.exit(main())
