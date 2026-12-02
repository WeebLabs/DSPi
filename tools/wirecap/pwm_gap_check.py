#!/usr/bin/env python3
"""All four slots PWM (pins 10/11, 12/13, 8/9, 6/7) under a sine: count hold-word runs (silence gaps)
per slot in several captures. Usage: pwm_gap_check.py out.json rate level captures."""
import json, struct, sys, time
import numpy as np
from rig import Rig
from pwm_wire import PwmBench, SINE_DB, SINE_HZ
import pwm_decode

out, rate, level, n = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
rig = Rig(); b = PwmBench(rig, 10); d = b.d
if rig.rate() != rate:
    rig.request_rate(rate); rig.wait_settled(rate); b.settle(1.0)
mv0 = d.pget("ROUTE.MASTER_VOLUME"); b.tryset("ROUTE.MASTER_VOLUME", struct.pack("<f", 0.0))
for s in range(4):
    if d.pget("OUTPUT.PWM_LEVEL", s)[0] != level:
        b.tryset("OUTPUT.PWM_LEVEL", bytes([level]), s); b.settle(0.8)
want = [2, 2, 2, 2]
for s in range(4):
    if b.types()[s] != 2:
        print("type", s, b.set_type(s, 2))
b.siggen(kind=0, level=SINE_DB, p1=SINE_HZ); time.sleep(1.0)
k, top = b.kt(rate)
pins = {s: d.pget("OUTPUT.PIN", s)[0] for s in range(4)}
pins_r = {s: d.pget("OUTPUT.PIN_R", s)[0] for s in range(4)}
res = dict(rate=rate, level=level, k=k, top=top, pins=pins, caps=[], counters0=b.counters())
for i in range(n):
    cap = b.capture(6, 8, 2)
    row = {}
    for s, p in pins.items():
        pl = pwm_decode.pwm_pulses(cap.line(p), cap.rate_hz, cap.clk_hz, top)
        cc = np.rint(pl["cc"]).astype(int)
        hold = (cc == top // 2)
        # A gap is K or more consecutive exact hold words; a -3 dBFS sine passes through the centre once.
        runs, cur = [], 0
        for h in hold:
            cur = cur + 1 if h else 0
            if cur == k: runs.append(1)
        # Same signal on both channels, so a pulse whose halves differ, or where one half is the hold
        # value and the other is not, points at a torn FIFO word.
        pr = pwm_decode.pwm_pulses(cap.line(pins_r[s]), cap.rate_hz, cap.clk_hz, top)
        ccr = np.rint(pr["cc"]).astype(int)
        jr = np.searchsorted(pr["centre"], pl["centre"])
        ok = (jr < len(ccr)) & (np.abs(pr["centre"][np.minimum(jr, len(ccr) - 1)] - pl["centre"]) < 2)
        a, bb = cc[ok], ccr[jr[ok]]
        lr_diff = int(np.sum(np.abs(a - bb) > 1))
        half_hold = int(np.sum(((a == top // 2) ^ (bb == top // 2)) & (np.abs(a - bb) > 3)))
        row[str(s)] = dict(n=pl["n"], holds=int(hold.sum()), gap_runs=len(runs), cc_min=pl.get("cc_min"),
                           paired=int(ok.sum()), lr_diff=lr_diff, half_hold=half_hold,
                           cc_max=pl.get("cc_max"), period=pl.get("period_cycles_mean"), stalled=cap.stalled)
    res["caps"].append(row); print(json.dumps(row), flush=True)
    time.sleep(0.2)
res["counters1"] = b.counters()
res["alive"] = d.is_alive()
b.tryset("ROUTE.MASTER_VOLUME", mv0)
json.dump(res, open(out, "w"), indent=1)
print(res["counters0"], res["counters1"], res["alive"])
