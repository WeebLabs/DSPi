#!/usr/bin/env python3
"""Repeat synchronized restarts and record the PWM-to-S/PDIF offset after each: tau_ns from the sine
fit, and phase_ns, the pulse centre after each frame start modulo one pulse period (edges only, sub-ns).
Usage: pwm_restart_scan.py out.json rate n [event]  event: type (slot 0 away and back) or bulk."""
import json, struct, sys, time
from rig import Rig
from pwm_wire import PwmBench, SINE_DB, SINE_HZ

out, rate, n = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
ev = sys.argv[4] if len(sys.argv) > 4 else "type"
rig = Rig(); b = PwmBench(rig, 10); d = b.d
if rig.rate() != rate:
    rig.request_rate(rate); rig.wait_settled(rate); b.settle(1.0)
mv0 = d.pget("ROUTE.MASTER_VOLUME"); b.tryset("ROUTE.MASTER_VOLUME", struct.pack("<f", 0.0))
if b.types()[0] != 2:
    b.set_type(0, 2)
rows = []
for i in range(n):
    if ev == "type":
        b.set_type(0, 0); b.set_type(0, 2)
    else:
        b.tryset("STORE.ALL_PARAMS", d.pget("STORE.ALL_PARAMS")); b.settle(1.5)
    if not b.siggen_running():
        b.siggen(kind=0, level=SINE_DB, p1=SINE_HZ)
    time.sleep(0.6)
    m = b.measure(rate, ev)
    r = m["refs"].get("1", {}).get("sine") or {}
    row = dict(i=i, phase_ns=m["phase_ns"], level=m["level"], k=m["k"], top=m["top"], frames=r.get("frames"),
               tau_ns=round(r.get("tau_ns", float("nan")), 1), period=m["pwm_left"].get("period_cycles_mean"),
               late=m["counters"]["late"])
    rows.append(row); print(json.dumps(row), flush=True)
b.tryset("ROUTE.MASTER_VOLUME", mv0)
json.dump(rows, open(out, "w"), indent=1)
