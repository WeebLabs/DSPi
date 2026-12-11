#!/usr/bin/env python3
"""Bluetooth AAC stream layer on a radio-less RP2350 (DIAG.BT_AAC_INJECT, -DDSPI_RADIO_BENCH=ON -DDSPI_BT_AAC=ON).
  bt_aac_inject.py [--vector vbr|cbr] [--secs S] [--ppm P] [--jitter MS] [--phone] [--stall MS] [--drop N]
  [--burst N] [--tsmp] [--frag] [--pcm] [--heavy] [--sbc]: selects Bluetooth live, runs the injector, prints the
  figures and the Phase 5 device gates. --sbc sends SBC tone packets through the SBC path instead (step kinds: frame
  begin, and blocks as output run; elements count packets, losses count frames). Nothing is saved; the input and any --heavy DSP load are put back at the end."""
from __future__ import annotations

import argparse
import json
import struct
import sys
import time
from pathlib import Path

DIAG_AAC_INJECT = 0xF083
INPUT_BT = 7
LEN = 256
STATES = ("IDLE", "FILL", "RUN", "UNDER", "REFILL")
KINDS = ("table chunk", "frame begin", "decoder step", "output run")
FRAME_US = 1024 / 44100 * 1e6
GATE_CALL_US, GATE_SLICE_US, GATE_TRIM_PPM, GATE_CPU_PCT = 60, 100, 300, 5.5
GATE_LOSS_TRIM_PPM, GATE_RECOVER_MS = 50, 1000   # runs with packet loss; runs with a stall past the depth
PHASES = ("idle", "element", "spectrum", "TNS", "IMDCT", "output", "ICS")
SETTLE_BAND_PPM = 3.0
PCM_SUM = (0xE6925CB3, 0xC99F9148)   # tools/aac_test vectors' .sum: VBR, CBR


def parse(r):
    f = {}
    f["run"], f["vec"], f["flags"], f["jitter"] = r[0:4]
    f["ppm_set"], f["drop"], f["stall"] = struct.unpack_from("<hHH", r, 4)
    f["state"], f["pflags"] = r[10], r[11]
    f["ms"], = struct.unpack_from("<I", r, 12)
    f["pkts"], f["pkt_lost"], f["elems"], f["frags"], f["bytes"] = struct.unpack_from("<5I", r, 16)
    f["slices"], f["steps"], f["dec_us"], f["long_slices"] = struct.unpack_from("<4I", r, 36)
    f["worst_slice"], f["worst_step"] = struct.unpack_from("<2H", r, 52)
    f["worst_kind"] = struct.unpack_from("<4H", r, 56)
    f["waits"], f["inline_dlv"] = struct.unpack_from("<2H", r, 64)
    f["inl_n"], f["inl_us"], f["inl_steps"] = struct.unpack_from("<3I", r, 68)
    f["inl_max"], f["worst_deliver"] = struct.unpack_from("<2H", r, 80)
    (f["under"], f["under_ms"], f["late"], f["overflow"], f["trimmed"], f["cuts"], f["bad"], f["gaps"],
     f["open_drops"], f["pushed"]) = struct.unpack_from("<10I", r, 84)
    f["played"], = struct.unpack_from("<I", r, 124)
    f["used_min"], f["used_max"], f["used_mean"], f["cap"] = struct.unpack_from("<4H", r, 128)
    f["fill_min"], f["fill_max"], f["fill_mean"] = struct.unpack_from("<3I", r, 136)
    f["ppm"] = struct.unpack_from("<i", r, 148)[0] / 100.0
    f["cpu_permille"], f["depth"] = struct.unpack_from("<2H", r, 152)
    f["h_elems"], f["h_hdr_errs"], f["h_skipped"], f["h_frame_errs"], f["h_gaps"] = struct.unpack_from("<5I", r, 156)
    f["pcm_loops"], f["pcm_first"], f["over_first"], f["over_all"], f["pcm_ref"], f["pcm_match"], f["pcm_mismatch"] = \
        struct.unpack_from("<2I2H3I", r, 176)
    f["pcm_expect"] = PCM_SUM[f["vec"] & 1]
    f["windows"], f["windows_used"], f["ref_ms10"], f["fill_ms10"] = struct.unpack_from("<2H2h", r, 200)
    f["pauses"], = struct.unpack_from("<I", r, 208)
    f["n_kind"] = struct.unpack_from("<4I", r, 212)
    f["us_kind"] = struct.unpack_from("<4I", r, 228)
    f["over_kind"] = struct.unpack_from("<4B", r, 244)
    f["worst_at"] = struct.unpack_from("<4H", r, 248)
    return f


def parse1(r):
    """Page 1: loss concealment, underrun recovery, the worst decoder step's state."""
    f = {}
    f["lost_elems"], f["lost_unsure"] = struct.unpack_from("<2I", r, 0)
    f["concealed"], f["restarts"] = struct.unpack_from("<2H", r, 8)
    f["fill_now"], = struct.unpack_from("<I", r, 12)
    f["rec_max_ms"], f["rec_late"] = struct.unpack_from("<2H", r, 16)
    f["post_min"], f["recoveries"], tag = struct.unpack_from("<3I", r, 20)
    f["worst_dec"] = dict(phase=PHASES[tag & 15] if (tag & 15) < len(PHASES) else tag & 15, ch=(tag >> 4) & 15,
                          sub=(tag >> 8) & 255, g=(tag >> 16) & 255, sfb=tag >> 24)
    f["burst"] = r[32]
    return f


def settle(trace, final):
    """Seconds from the first sample to the point after which the trim stays within the band of its final value."""
    if not trace:
        return None
    t_in = None
    for t, ppm in trace:
        if abs(ppm - final) <= SETTLE_BAND_PPM:
            t_in = t if t_in is None else t_in
        else:
            t_in = None
    return t_in


def wait_input(dev, src, timeout=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        try:
            if dev.pget_u8("INPUT.SOURCE") == src:
                return True
        except Exception:  # noqa: BLE001  (busy while the switch runs)
            pass
        time.sleep(0.1)
    return False


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--vector", choices=("vbr", "cbr"), default="vbr")
    ap.add_argument("--secs", type=float, default=60)
    ap.add_argument("--ppm", type=int, default=0, help="sender clock offset")
    ap.add_argument("--jitter", type=int, default=0, help="each packet late by up to this many ms")
    ap.add_argument("--phone", action="store_true", help="the iPhone arrival pattern (link opens every 10 to 80 ms)")
    ap.add_argument("--stall", type=int, default=0, help="every 10 s, hold this many ms of packets")
    ap.add_argument("--drop", type=int, default=0, help="lose every Nth packet")
    ap.add_argument("--burst", type=int, default=0, help="every 10 s from 10 s on, lose this many packets in a row")
    ap.add_argument("--tsmp", action="store_true", help="RTP time in samples instead of the iPhone's milliseconds")
    ap.add_argument("--frag", action="store_true", help="every element in two packets")
    ap.add_argument("--pcm", action="store_true", help="checksum the decoded PCM against the host decode")
    ap.add_argument("--noirq", action="store_true", help="A/B: time decode steps with interrupts masked")
    ap.add_argument("--fullrun", action="store_true", help="A/B: start output runs only with room for a whole run")
    ap.add_argument("--sbc", action="store_true", help="SBC instead: eight 119 B tone frames a packet, the vector ignored")
    ap.add_argument("--heavy", action="store_true", help="live 4-way DSP load (latency_bench profile) during the run")
    ap.add_argument("--warm", type=float, default=10, help="seconds excluded from the steady CPU figure")
    ap.add_argument("--interval", type=float, default=1.0)
    ap.add_argument("--serial", default=None, help="refuse unless the one DSPi attached has this USB serial")
    ap.add_argument("--label", default="")
    ap.add_argument("--json", default=None, help="append the summary as one JSON line to this file")
    a = ap.parse_args(argv)
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    import usb.core
    from tools.dspi_test.device import DspiDevice
    from tools.dspi_test import lifecycle, telemetry
    from tools.dspi_test.profile import build_profile

    found = list(usb.core.find(find_all=True, idVendor=0x2E8B, idProduct=0xFEAA))
    if len(found) != 1 or (a.serial and found[0].serial_number != a.serial):
        sys.exit(f"want one DSPi{' with serial ' + a.serial if a.serial else ''}; found "
                 f"{[d.serial_number for d in found]}")
    dev = DspiDevice(usb_dev=found[0])
    if 0x83 not in dev.paged_commands().get(0xF0, (set(), set()))[1]:
        sys.exit("no DIAG.BT_AAC_INJECT: flash a -DDSPI_RADIO_BENCH=ON -DDSPI_BT_AAC=ON build (build-rp2350-btaac-bench)")
    prof = build_profile(dev)
    src0 = dev.pget_u8("INPUT.SOURCE")
    bulk0 = lifecycle.read_bulk(dev, prof) if a.heavy else None
    trace, rows = [], []
    try:
        if a.heavy:
            from tools.latency_bench.latency_bench import apply_4way
            apply_4way(dev, prof)
        if src0 != INPUT_BT:
            dev.pset_u8("INPUT.SOURCE", INPUT_BT)
            if not wait_input(dev, INPUT_BT):
                sys.exit("Bluetooth would not become the input")
            time.sleep(0.5)
        flags = (1 if a.frag else 0) | (2 if a.phone else 0) | (4 if a.pcm else 0) | (8 if a.noirq else 0) | \
            (16 if a.fullrun else 0) | (32 if a.tsmp else 0) | (64 if a.sbc else 0)
        dev.pset(DIAG_AAC_INJECT, struct.pack("<BBhBBHHB", 1, 0 if a.vector == "vbr" else 1, a.ppm,
                                              min(a.jitter, 255), flags, a.drop, a.stall, min(a.burst, 255)))
        t0 = time.monotonic()
        warm = None
        cpu0 = []
        while True:
            time.sleep(a.interval)
            r = parse(dev.pget(DIAG_AAC_INJECT, length=LEN))
            r1 = parse1(dev.pget(DIAG_AAC_INJECT, addr=1, length=LEN))
            t = time.monotonic() - t0
            ss = telemetry.system_status(dev)
            rows.append((t, r["ms"], r["dec_us"], r["inl_us"]))
            if r["state"] == 2:
                trace.append((t, r["ppm"]))
            if warm is None and t >= a.warm:
                warm = rows[-1]
            if t >= a.warm:
                cpu0.append(ss["cpu0_load"])
            if t >= a.secs:
                break
        dev.pset(DIAG_AAC_INJECT, struct.pack("<BBhBBHHB", 0, 0, 0, 0, 0, 0, 0, 0))
        vcxo = telemetry.input_status(dev)["vcxo_ppm_x100"] / 100.0
        clk = ss["clk_sys_hz"]
    finally:
        if src0 != INPUT_BT:
            time.sleep(1.0)
            dev.pset_u8("INPUT.SOURCE", src0)
            wait_input(dev, src0)
        if bulk0 is not None:
            time.sleep(0.5)
            lifecycle.push_bulk(dev, bulk0)

    wall_us = r["ms"] * 1000.0
    dec_pct = 100.0 * (r["dec_us"] + r["inl_us"]) / wall_us if wall_us else 0.0
    if warm and rows[-1][1] > warm[1]:
        span = (rows[-1][1] - warm[1]) * 1000.0
        steady = 100.0 * ((rows[-1][2] - warm[2]) + (rows[-1][3] - warm[3])) / span
    else:
        steady = dec_pct
    tail = [p for t, p in trace if t >= trace[-1][0] - 30] if trace else []
    final = sum(tail) / len(tail) if tail else 0.0
    settle_s = settle(trace, final)
    trim_max = max((abs(p) for _, p in trace), default=0.0)
    s = dict(label=a.label, vector=a.vector, secs=round(rows[-1][0]), ppm_set=a.ppm, jitter=a.jitter, phone=a.phone,
             stall=a.stall, drop=a.drop, burst=a.burst, tsmp=a.tsmp, sbc=a.sbc, frag=a.frag, heavy=a.heavy, noirq=a.noirq, fullrun=a.fullrun, clk_mhz=clk / 1e6, dec_pct=round(dec_pct, 3),
             dec_pct_steady=round(steady, 3), cpu_permille_last=r["cpu_permille"],
             cpu0_load_mean=round(sum(cpu0) / len(cpu0), 1) if cpu0 else None, cpu0_load_max=max(cpu0) if cpu0 else None,
             trim_final=round(final, 2), trim_max_abs=round(trim_max, 2), vcxo_ppm=vcxo,
             settle_s=round(settle_s, 1) if settle_s is not None else None,
             **{"r_" + k: (list(v) if isinstance(v, tuple) else v) for k, v in r.items()},
             **{"p1_" + k: v for k, v in r1.items()}, fill_ms_min=round(r["fill_min"] / 44.1, 1),
             fill_ms_mean=round(r["fill_mean"] / 44.1, 1), fill_ms_max=round(r["fill_max"] / 44.1, 1))

    print(f"{a.label or 'run'}: {'SBC' if a.sbc else a.vector.upper()} {rows[-1][0]:.0f} s at {clk / 1e6:.1f} MHz, sender {a.ppm:+d} ppm, "
          f"jitter {a.jitter} ms, phone {a.phone}, stall {a.stall} ms, drop 1/{a.drop or '-'}, burst {a.burst}, "
          f"RTP time in {'samples' if a.tsmp else 'ms'}, frag {a.frag}, "
          f"heavy {a.heavy}{', IRQs masked in steps' if a.noirq else ''}{', whole output runs' if a.fullrun else ''}")
    print(f"  packets {r['pkts']} (dropped {r['pkt_lost']}), elements {r['elems']} ({r['frags']} in two packets), "
          f"AVDTP elements {r['h_elems']}, header errors {r['h_hdr_errs']}, skipped {r['h_skipped']}, "
          f"sequence gaps {r['h_gaps']}")
    print(f"  playout {STATES[r['state']] if r['state'] < 5 else r['state']}, frames pushed {r['pushed']} begun "
          f"{r['played']}; underruns {r['under']} ({r['under_ms']} ms), late {r['late']}, overflow {r['overflow']}, "
          f"trimmed {r['trimmed']}, cuts {r['cuts']}, bad {r['bad']}, gaps {r['gaps']}, open drops {r['open_drops']}")
    print(f"  ring bytes {r['used_min']} / {r['used_mean']} / {r['used_max']} of {r['cap']} (min/mean/max), "
          f"queued samples {r['fill_min']} / {r['fill_mean']} / {r['fill_max']} "
          f"({s['fill_ms_min']} / {s['fill_ms_mean']} / {s['fill_ms_max']} ms), depth {r['depth']}")
    print(f"  decode {dec_pct:.2f} % of core 0 over the run, {steady:.2f} % after {a.warm:.0f} s; "
          f"decode+delivery+servo {r['cpu_permille'] / 10:.1f} % (last s); cpu0_load mean {s['cpu0_load_mean']} max "
          f"{s['cpu0_load_max']}")
    print(f"  slices {r['slices']}, steps {r['steps']}, worst slice {r['worst_slice']} us, slices past 100 us "
          f"{r['long_slices']}, worst step {r['worst_step']} us (" +
          ", ".join(f"{k} {v}" for k, v in zip(KINDS, r["worst_kind"])) + ")")
    print(f"  steps past 60 us: {r['over_all']}, of which {r['over_first']} opened their slice")
    print("  steps by kind: " + "; ".join(
        f"{k} {n} x {u / n if n else 0:.1f} us mean, {o} past 60 us, worst at frame {w}"
        for k, n, u, o, w in zip(KINDS, r["n_kind"], r["us_kind"], r["over_kind"], r["worst_at"])))
    print(f"  inline: pulls that decoded {r['inl_n']} ({r['inl_steps']} steps, {r['inl_us']} us, longest "
          f"{r['inl_max']} us), deliveries forced {r['inline_dlv']}, waited {r['waits']}, worst delivery "
          f"{r['worst_deliver']} us")
    post = "none" if r1["post_min"] == 0xFFFFFFFF else f"{r1['post_min']} ({r1['post_min'] / 44.1:.1f} ms)"
    print(f"  loss: AVDTP reported {r1['lost_elems']} elements lost ({r1['lost_unsure']} reports unsure or unknown), "
          f"played as silence {r1['concealed']}, refills {r1['restarts']}; recoveries {r1['recoveries']}, longest "
          f"{r1['rec_max_ms']} ms, over {GATE_RECOVER_MS} ms {r1['rec_late']}, lowest queue 1 to 6 s after one {post}")
    print(f"  worst decoder step began in {r1['worst_dec']}")
    print(f"  trim final {final:+.2f} ppm (VCXO {vcxo:+.2f}), max |trim| {trim_max:.2f}, settled within "
          f"{SETTLE_BAND_PPM} ppm after {s['settle_s']} s; windows {r['windows']} used {r['windows_used']}, "
          f"reference {r['ref_ms10'] / 10} ms, filtered fill {r['fill_ms10'] / 10} ms, playout moves {r['pauses']}")
    if a.pcm:
        lost = bool(r["pflags"] & 2)
        ok1 = r["pcm_loops"] >= 1 and r["pcm_first"] == r["pcm_expect"]
        print(f"  PCM: loops judged {r['pcm_loops']}{' (a frame was lost, judging stopped)' if lost else ''}; first "
              f"0x{r['pcm_first']:08x} expected 0x{r['pcm_expect']:08x} {'OK' if ok1 else 'MISMATCH/none'}; "
              f"second 0x{r['pcm_ref']:08x}, later loops matching {r['pcm_match']}, not {r['pcm_mismatch']}")
        s["pcm_first_ok"] = ok1
    gates = [("no underrun", r["under"] == 0, f"{r['under']}"),
             ("no inline decode", r["inl_n"] == 0 and r["inline_dlv"] == 0, f"{r['inl_n']} pulls, {r['inline_dlv']} forced"),
             (f"no call over {GATE_CALL_US} us", r["worst_step"] <= GATE_CALL_US, f"{r['worst_step']} us"),
             (f"no slice over {GATE_SLICE_US} us", r["worst_slice"] <= GATE_SLICE_US, f"{r['worst_slice']} us"),
             (f"trim inside +-{GATE_TRIM_PPM} ppm", trim_max <= GATE_TRIM_PPM, f"{trim_max:.1f} ppm"),
             (f"mean decode <= {GATE_CPU_PCT} %", steady <= GATE_CPU_PCT, f"{steady:.2f} %")]
    if a.drop or a.burst:
        gates.append((f"loss: trim inside +-{GATE_LOSS_TRIM_PPM} ppm", trim_max <= GATE_LOSS_TRIM_PPM, f"{trim_max:.1f} ppm"))
    if a.stall > 200 and r["under"]:   # a stall past the 200 ms depth must underrun; it must also come back
        gates[0] = ("no underrun (stall past depth: n/a)", True, f"{r['under']}")
        gates.append((f"recovery within {GATE_RECOVER_MS} ms", r1["rec_late"] == 0 and r1["recoveries"] > 0,
                      f"longest {r1['rec_max_ms']} ms, {r1['rec_late']} late"))
    for name, ok, val in gates:
        print(f"  gate {name:<24} {'PASS' if ok else 'FAIL'}  ({val})")
    s["gates"] = {name: ok for name, ok, _ in gates}
    s["trim_trace"] = [(round(t, 1), p) for t, p in trace]
    if a.json:
        with open(a.json, "a") as fh:
            fh.write(json.dumps(s) + "\n")
    return 0 if all(ok for _, ok, _ in gates) else 1


if __name__ == "__main__":
    sys.exit(main())
