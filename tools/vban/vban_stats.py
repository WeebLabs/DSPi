#!/usr/bin/env python3
"""Reads the VBAN arrival probe (DIAG.VBAN_PROBE, DSPI_VBAN_PROBE bench builds) and prints the miss table.
collect: drains the board's per-packet arrival log to DIR while a run goes; report: analyses DIR, with the
vban_send.py log to split sender stalls from link stalls. Run with /Users/weeblabs/venv/bin/python.
"""
from __future__ import annotations

import argparse
import json
import statistics
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.dspi_test.device import DspiDevice  # noqa: E402

VBAN_PROBE, VBAN_PROBE_LOG, VBAN_PROBE_RADIO_LOG = 0xF084, 0xF085, 0xF087
DEPTHS_MS = (20, 30, 50, 80, 100, 150, 200)
GAP_MARKS_MS = (20, 50, 100, 150)


def parse_summary(r: bytes) -> dict:
    k = ("pkts bytes bad other lost reorder dup stale starts c_first c_high gap_max_us gap_max_frame "
         "late_max_us floor_us span_ms rate").split()
    d = dict(zip(k, struct.unpack_from("<17I", r, 0)))
    d["floor_us"] = struct.unpack_from("<i", r, 56)[0]
    d["hdr"] = list(r[68:72])
    d["src"] = ".".join(str(b) for b in struct.pack(">I", struct.unpack_from("<I", r, 72)[0]))
    d["sport"], d["len"] = struct.unpack_from("<HH", r, 76)
    d["name"] = r[80:96].split(b"\0")[0].decode("ascii", "replace")
    d["depths"] = list(struct.unpack_from("<7H", r, 96))
    d["miss"] = list(struct.unpack_from("<7I", r, 112))
    d["events"] = list(struct.unpack_from("<7I", r, 140))
    k2 = "win_stream win_idle q8_stream_sum q8_idle_sum passes_stream passes_idle".split()
    d.update(zip(k2, struct.unpack_from("<6I", r, 168)))
    d["q8_stream_max"], d["q8_now"] = struct.unpack_from("<HH", r, 192)
    k3 = "hook_us_sum hook_us_max log_w log_cap now_us passes gap_max_t_ms t_first".split()
    d.update(zip(k3, struct.unpack_from("<8I", r, 196)))
    d["live"] = r[228]
    return d


def read_pages(dev) -> dict:
    p = {i: dev.pget(VBAN_PROBE, i, 256) for i in range(4)}
    s = parse_summary(p[0])
    s["gap_hist"] = list(struct.unpack_from("<64I", p[1], 0))
    s["late_hist_4ms"] = list(struct.unpack_from("<64I", p[2], 0))
    n = struct.unpack_from("<I", p[3], 0)[0]
    w = [struct.unpack_from("<3I", p[3], 4 + 12 * i) for i in range(n)]
    s["worst_gaps"] = sorted(({"gap_us": g, "t_ms": t, "frame": f} for g, t, f in w if g),
                             key=lambda x: -x["gap_us"])
    return s


def cpu_line(s: dict) -> str:
    st = s["q8_stream_sum"] / s["win_stream"] / 256 if s["win_stream"] else float("nan")
    idle = s["q8_idle_sum"] / s["win_idle"] / 256 if s["win_idle"] else float("nan")
    ps = s["passes_stream"] / s["win_stream"] if s["win_stream"] else float("nan")
    pi = s["passes_idle"] / s["win_idle"] if s["win_idle"] else float("nan")
    hook = s["hook_us_sum"] / s["pkts"] if s["pkts"] else 0
    return (f"radio share of core 0: streaming {st:.2f} % mean over {s['win_stream']} windows "
            f"(max {s['q8_stream_max'] / 256:.2f} %), idle {idle:.2f} % over {s['win_idle']} windows; "
            f"main-loop passes/s streaming {ps:.0f}, idle {pi:.0f}; probe hook mean {hook:.1f} us, "
            f"max {s['hook_us_max']} us")


def cmd_status(dev, a):
    s = read_pages(dev)
    print(f"packets {s['pkts']} lost {s['lost']} reordered {s['reorder']} dup {s['dup']} stale {s['stale']} "
          f"bad {s['bad']} other {s['other']} timeline starts {s['starts']} frames {s['c_first']}..{s['c_high']}")
    print(f"stream '{s['name']}' from {s['src']}:{s['sport']}, {s['len']} B, rate {s['rate']}, "
          f"{s['hdr'][1] + 1} samples, span {s['span_ms'] / 1000:.1f} s")
    print(f"max gap {s['gap_max_us'] / 1000:.1f} ms at {s['gap_max_t_ms'] / 1000:.1f} s; "
          f"max lateness {s['late_max_us'] / 1000:.1f} ms")
    for d, m, e in zip(s["depths"], s["miss"], s["events"]):
        print(f"  board floor, {d:3d} ms: {m} missed in {e} events")
    print(cpu_line(s))


def cmd_clear(dev, a):
    dev.pset(VBAN_PROBE, b"\x01")
    print("cleared")


def cmd_collect(dev, a):
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    if a.clear:
        dev.pset(VBAN_PROBE, b"\x01")
    s0 = parse_summary(dev.pget(VBAN_PROBE, 0, 256))
    cursor = 0 if a.clear else max(0, s0["log_w"] - s0["log_cap"])
    lost_recs = 0
    witness = a.radio_log
    if witness:
        from tools.vban.radio_witness import drain_log, drops
        d0 = drops(dev)
        (out / "drops_before.json").write_text(json.dumps(d0, indent=1))
        rcur, rlost = d0["log_w"], 0
    t_end = time.monotonic() + a.duration
    next_sum = next_cc = 0.0
    if a.chip_counters_s:
        from tools.vban.chip_counters import read as read_cc
    with open(out / "arrivals.bin", "ab") as fa, open(out / "summary.jsonl", "a") as fs, \
            open(out / "radio_log.bin", "ab") as fr, open(out / "chip_counters.jsonl", "a") as fc:
        while time.monotonic() < t_end:
            if a.chip_counters_s and time.monotonic() >= next_cc:
                next_cc = time.monotonic() + a.chip_counters_s
                try:
                    c = read_cc(dev)
                    c["_board_us"] = struct.unpack_from("<I", dev.pget(VBAN_PROBE, 0, 256), 212)[0]
                    fc.write(json.dumps(c) + "\n")
                except Exception as e:  # noqa: BLE001
                    fc.write(json.dumps({"error": str(e), "_host_t": time.time()}) + "\n")
            if witness:
                recs, rcur, l = drain_log(dev, rcur)
                rlost += l
                for rec in recs:
                    fr.write(struct.pack("<IHHI", *rec))
            while True:
                r = dev.pget(VBAN_PROBE_LOG, cursor & 0xFFFF, 256)
                w, start, n, cap = struct.unpack_from("<IIHH", r, 0)
                if start > cursor:
                    lost_recs += start - cursor
                if n:
                    fa.write(r[12:12 + 8 * n])
                cursor = start + n
                if cursor >= w:
                    break
            now = time.monotonic()
            if now >= next_sum:
                s = parse_summary(dev.pget(VBAN_PROBE, 0, 256))
                sysst = dev.pget("SYS.SYSTEM_STATUS")
                s["cpu0_load"] = sysst[12] if len(sysst) > 12 else None
                s["host_t"] = time.time()
                s["log_lost"] = lost_recs
                fs.write(json.dumps(s) + "\n")
                fs.flush()
                print(f"{time.strftime('%H:%M:%S')} pkts {s['pkts']} lost {s['lost']} max gap "
                      f"{s['gap_max_us'] / 1000:.1f} ms late max {s['late_max_us'] / 1000:.1f} ms "
                      f"radio {s['q8_now'] / 256:.1f} % cpu0 {s['cpu0_load']} log lost {lost_recs}", flush=True)
                next_sum = now + a.summary_s
            time.sleep(a.poll_s)
    final = read_pages(dev)
    final["log_lost"] = lost_recs
    if witness:
        recs, rcur, l = drain_log(dev, rcur)
        with open(out / "radio_log.bin", "ab") as fr:
            for rec in recs:
                fr.write(struct.pack("<IHHI", *rec))
        final["radio_log_lost"] = rlost + l
        (out / "drops_after.json").write_text(json.dumps(drops(dev), indent=1))
    (out / "final.json").write_text(json.dumps(final, indent=1))
    print(f"collected; arrival records lost to log overrun: {lost_recs}")


# ---- offline analysis ----

def load_arrivals(path: Path):
    b = path.read_bytes()
    rows = [struct.unpack_from("<II", b, i) for i in range(0, len(b) - 7, 8)]
    out, hi, last = [], 0, None
    for f, t in rows:
        if last is not None and t < last and last - t > 0x80000000:
            hi += 1 << 32
        last = t
        out.append((f, t + hi))
    return out


def load_send(path: Path):
    b = path.read_bytes()
    assert b[:4] == b"VBSL"
    ver, wall0, num, rate, samples = struct.unpack_from("<IQQII", b, 4)
    assert ver == 2
    rows = [struct.unpack_from("<Iqqq", b, i) for i in range(32, len(b) - 27, 28)]
    return dict(wall0=wall0, rate=rate, samples=samples, rows=rows)


def pct(v, q):
    if not v:
        return 0.0
    v = sorted(v)
    return v[min(len(v) - 1, int(q * (len(v) - 1) + 0.5))]


def floor_fit(t, x, win_us=10_000_000):
    """Lower envelope of x(t): Theil-Sen line through 10 s window minima, lowered to touch them."""
    mins, w0, best = [], t[0], None
    for ti, xi in zip(t, x):
        if ti - w0 >= win_us:
            if best:
                mins.append(best)
            w0, best = ti, None
        if best is None or xi < best[1]:
            best = (ti, xi)
    if best:
        mins.append(best)
    if len(mins) < 2:
        return 0.0, min(x)
    mt = [m[0] for m in mins]
    mx = [m[1] for m in mins]
    slope = statistics.median((mx[j] - mx[i]) / (mt[j] - mt[i])
                              for i in range(len(mt)) for j in range(i + 1, len(mt)) if mt[j] != mt[i])
    icpt = min(b - slope * a for a, b in zip(mt, mx))
    return slope, icpt


def miss_table(frames, late_of, dur_min):
    """late_of: frame -> lateness us, absent = never arrived. Returns rows per depth."""
    rows = []
    for d in DEPTHS_MS:
        lim = d * 1000
        miss = events = 0
        prev = False
        for f in frames:
            m = f not in late_of or late_of[f] > lim
            if m:
                miss += 1
                if not prev:
                    events += 1
            prev = m
        rows.append(dict(depth_ms=d, missed=miss, pct=100.0 * miss / len(frames) if frames else 0,
                         dropouts=events, per_min=events / dur_min if dur_min else 0))
    return rows


def fmt_table(title, rows):
    s = [title, "  depth ms   missed   percent   dropouts   dropouts/min"]
    for r in rows:
        s.append(f"  {r['depth_ms']:8d} {r['missed']:8d} {r['pct']:9.4f} {r['dropouts']:10d} {r['per_min']:14.3f}")
    return "\n".join(s)


def gap_summary(label, g_us, t_s, marks=GAP_MARKS_MS):
    g_ms = [g / 1000 for g in g_us]
    lines = [f"{label}: n {len(g_ms)}, median {pct(g_ms, .5):.2f} ms, p99 {pct(g_ms, .99):.2f}, "
             f"p99.9 {pct(g_ms, .999):.2f}, max {max(g_ms):.1f} ms"]
    for m in marks:
        at = [t for g, t in zip(g_ms, t_s) if g > m]
        iv = [b - a for a, b in zip(at, at[1:])]
        ivs = f", intervals s median {pct(iv, .5):.1f} min {min(iv):.1f} max {max(iv):.1f}" if len(iv) >= 2 else ""
        lines.append(f"  over {m} ms: {len(at)}{ivs}")
    return "\n".join(lines)


def cmd_report(a):
    d = Path(a.dir)
    arr = load_arrivals(d / "arrivals.bin")
    final = json.loads((d / "final.json").read_text())
    rate, spp = final["rate"], final["hdr"][1] + 1
    send = load_send(Path(a.send_log)) if a.send_log else None
    out = []
    # First arrival of each frame; the run is the frames the sender sent (or the board's range).
    first, dups, reorder, hi = {}, 0, 0, None
    for f, t in arr:
        if f in first:
            dups += 1
            continue
        if hi is not None and f < hi:
            reorder += 1
        hi = f if hi is None or f > hi else hi
        first[f] = t
    if send:
        sent = {r[0]: r for r in send["rows"]}
        frames = sorted(sent)
    else:
        frames = list(range(min(first), max(first) + 1))
    f0 = frames[0]
    dur_s = len(frames) * spp / rate
    lost = [f for f in frames if f not in first]
    out.append(f"run: {len(frames)} frames sent ({dur_s / 60:.2f} min of audio at {rate} Hz, {spp} samples), "
               f"received {sum(1 for f in frames if f in first)}, lost {len(lost)}, reordered {reorder}, "
               f"duplicates {dups}, arrival log records lost {final.get('log_lost', 0)}")
    back = sum(1 for p, q in zip(arr, arr[1:]) if q[1] < p[1])
    out.append(f"arrival log: {len(arr)} records, {back} with a timestamp earlier than the one before")
    out.append(f"board counters: pkts {final['pkts']} lost {final['lost']} reorder {final['reorder']} "
               f"dup {final['dup']} bad {final['bad']} other {final['other']} timeline starts {final['starts']}")

    order = [(t, f) for f, t in first.items()]
    order.sort()
    ta = [t for t, _ in order]
    t_first = ta[0]
    gaps = [b - a for a, b in zip(ta, ta[1:])]
    gap_t = [(b - t_first) / 1e6 for b in ta[1:]]
    out.append(gap_summary("board inter-arrival gaps", gaps, gap_t))

    # Lateness at the board against the arrival floor (sender and link together).
    fs = sorted(first)
    t = [first[f] for f in fs]
    x = [first[f] - (f - f0) * spp * 1e6 / rate for f in fs]
    slope, icpt = floor_fit(t, x)
    late = {f: xi - (slope * ti + icpt) for f, ti, xi in zip(fs, t, x)}
    out.append(f"arrival floor slope {slope * 1e6:+.1f} ppm (board clock against media time); "
               f"lateness median {pct(list(late.values()), .5) / 1000:.2f} ms, p99.9 "
               f"{pct(list(late.values()), .999) / 1000:.2f} ms, max {max(late.values()) / 1000:.1f} ms")
    rows = miss_table(frames, late, dur_s / 60)
    out.append(fmt_table("miss table, board arrivals (sender and link):", rows))
    late_only = dict(late)
    late_only.update((f, 0.0) for f in lost)
    rows_lo = miss_table(frames, late_only, dur_s / 60)
    out.append(fmt_table(f"miss table, lateness only (the {len(lost)} lost packets counted as on time):", rows_lo))
    out.append("board's own floor (online, 200 ppm rise): " + ", ".join(
        f"{dd} ms {m}/{e}" for dd, m, e in zip(final["depths"], final["miss"], final["events"])) + " (missed/events)")

    result = dict(frames=len(frames), lost=len(lost), reorder=reorder, dups=dups, board=rows, late_only=rows_lo,
                  slope_ppm=slope * 1e6, duration_s=dur_s)
    if send:
        s_due = {r[0]: r[1] / 1e3 for r in send["rows"]}
        s_sent = {r[0]: r[2] / 1e3 for r in send["rows"]}   # when sendto() was called
        ins = [(r[3] - r[2]) / 1e3 for r in send["rows"]]
        out.append(f"time inside sendto(): median {pct(ins, .5):.0f} us, p99.9 {pct(ins, .999):.0f}, "
                   f"max {max(ins):.0f} us")
        sl = [s_sent[f] - s_due[f] for f in frames]
        out.append(f"sender lateness (sent minus due): median {pct(sl, .5):.0f} us, p99 {pct(sl, .99):.0f}, "
                   f"p99.9 {pct(sl, .999):.0f}, max {max(sl):.0f} us; over 5/10/20 ms: "
                   f"{sum(v > 5000 for v in sl)}/{sum(v > 10000 for v in sl)}/{sum(v > 20000 for v in sl)}")
        st = sorted(s_sent[f] for f in frames)
        sg = [b - a for a, b in zip(st, st[1:])]
        out.append(gap_summary("sender send gaps", sg, [(b - st[0]) / 1e6 for b in st[1:]]))
        # Link only: arrival minus send time against its own floor, as if the sender were perfect.
        y = [first[f] - s_sent[f] for f in fs]
        s2, i2 = floor_fit(t, y)
        nl = {f: yi - (s2 * ti + i2) for f, ti, yi in zip(fs, t, y)}
        out.append(f"link delay floor slope {s2 * 1e6:+.1f} ppm (board clock against Mac clock); link lateness "
                   f"median {pct(list(nl.values()), .5) / 1000:.2f} ms, p99.9 {pct(list(nl.values()), .999) / 1000:.2f}"
                   f" ms, max {max(nl.values()) / 1000:.1f} ms")
        rows2 = miss_table(frames, nl, dur_s / 60)
        out.append(fmt_table("miss table, link only (sender jitter removed):", rows2))
        result["link"] = rows2
        # Each board gap over 20 ms: how much of it the sender's own send gap explains.
        big = []
        for (ta_, fa), (tb, fb) in zip(order, order[1:]):
            g = tb - ta_
            if g > 20_000:
                sgap = s_sent[fb] - s_sent[fa]
                big.append(dict(t_s=round((tb - t_first) / 1e6, 2), gap_ms=round(g / 1000, 1),
                                sender_gap_ms=round(sgap / 1000, 1), frames=fb - fa,
                                cause="sender" if sgap >= 0.5 * g else "link"))
        result["big_gaps"] = big
        out.append(f"board gaps over 20 ms: {len(big)}, {sum(b['cause'] == 'sender' for b in big)} explained by "
                   f"the sender (its own send gap at least half the board gap)")
        for b in sorted(big, key=lambda b: -b["gap_ms"])[:a.top]:
            out.append(f"  t {b['t_s']:9.2f} s  gap {b['gap_ms']:6.1f} ms  sender gap {b['sender_gap_ms']:6.1f} ms  "
                       f"frames {b['frames']}  {b['cause']}")
    out.append(cpu_line(final))
    text = "\n".join(out)
    print(text)
    (d / "report.txt").write_text(text + "\n")
    (d / "report.json").write_text(json.dumps(result, indent=1))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    sub.add_parser("clear")
    c = sub.add_parser("collect")
    c.add_argument("out")
    c.add_argument("--duration", type=float, required=True)
    c.add_argument("--clear", action="store_true")
    c.add_argument("--poll-s", type=float, default=0.25)
    c.add_argument("--summary-s", type=float, default=10.0)
    c.add_argument("--radio-log", action="store_true", help="also drain the radio witness log and drop page")
    c.add_argument("--chip-counters-s", type=float, default=0.0, help="read the radio's counters this often")
    r = sub.add_parser("report")
    r.add_argument("dir")
    r.add_argument("--send-log")
    r.add_argument("--top", type=int, default=25)
    a = ap.parse_args()
    if a.cmd == "report":
        cmd_report(a)
        return 0
    dev = DspiDevice()
    {"status": cmd_status, "clear": cmd_clear, "collect": cmd_collect}[a.cmd](dev, a)
    return 0


if __name__ == "__main__":
    sys.exit(main())
