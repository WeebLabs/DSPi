#!/usr/bin/env python3
"""Measure how far ahead of real time a RAOP (AirPlay 1) sender delivers audio.

Reads a pcap or pcapng capture. Exit 0 = pass, 1 = fail, 2 = unusable input.
"""
import argparse
import csv
import ipaddress
import struct
import sys
from collections import Counter

RATE = 44100
DEFAULT_FPP = 352
PT_AUDIO = 96
PT_RETRANS = 0x56
PT_SYNC = 0x54
SETTLE_S = 0.1
LIMIT_S = 0.1
GAP_NEW_SEGMENT_S = 1.0
TS_JUMP = RATE

LT_NULL, LT_ETHERNET, LT_RAW, LT_RAW2, LT_LOOP, LT_SLL = 0, 1, 101, 12, 108, 113


class InputError(Exception):
    pass


def read_pcap(f, first4):
    """Yield (time_ns, linktype, bytes) from a classic libpcap file."""
    for endian in ("<", ">"):
        magic = struct.unpack(endian + "I", first4)[0]
        if magic in (0xA1B2C3D4, 0xA1B23C4D):
            break
    else:
        raise InputError("not a pcap or pcapng file (bad magic)")
    frac_ns = 1 if magic == 0xA1B23C4D else 1000
    hdr = f.read(20)
    if len(hdr) < 20:
        raise InputError("truncated pcap header")
    linktype = struct.unpack(endian + "IIIII", hdr)[4] & 0x0FFFFFFF
    while True:
        rec = f.read(16)
        if len(rec) < 16:
            return
        sec, frac, incl, _orig = struct.unpack(endian + "IIII", rec)
        data = f.read(incl)
        if len(data) < incl:
            return
        yield sec * 1_000_000_000 + frac * frac_ns, linktype, data


def read_pcapng(f):
    """Yield (time_ns, linktype, bytes) from a pcapng file (SPBs carry no time and are skipped)."""
    endian = "<"
    ifaces = []
    while True:
        head = f.read(8)
        if len(head) < 8:
            return
        btype = struct.unpack("<I", head[:4])[0]
        if btype == 0x0A0D0D0A:
            raw = f.read(4)
            if len(raw) < 4:
                return
            endian = "<" if struct.unpack("<I", raw)[0] == 0x1A2B3C4D else ">"
            blen = struct.unpack(endian + "I", head[4:8])[0]
            f.read(max(blen - 16, 0))
            f.read(4)
            ifaces = []
            continue
        btype, blen = struct.unpack(endian + "II", head)
        if blen < 12:
            raise InputError("corrupt pcapng block")
        body = f.read(blen - 12)
        if len(body) < blen - 12:
            return
        f.read(4)
        if btype == 1 and len(body) >= 8:
            lt = struct.unpack(endian + "H", body[:2])[0]
            ifaces.append([lt, 6])
            pos = 8
            while pos + 4 <= len(body):
                code, olen = struct.unpack(endian + "HH", body[pos:pos + 4])
                if code == 0:
                    break
                if code == 9 and olen >= 1:
                    ifaces[-1][1] = body[pos + 4]
                pos += 4 + ((olen + 3) & ~3)
        elif btype == 6 and len(body) >= 20:
            ifid, hi, lo, cap, _orig = struct.unpack(endian + "IIIII", body[:20])
            if ifid >= len(ifaces):
                continue
            lt, res = ifaces[ifid]
            ticks = (hi << 32) | lo
            if res & 0x80:
                ns = (ticks * 1_000_000_000) >> (res & 0x7F)
            else:
                ns = ticks * 1_000_000_000 // (10 ** res)
            yield ns, lt & 0x0FFFFFFF, body[20:20 + cap]


def read_packets(path):
    with open(path, "rb") as f:
        first4 = f.read(4)
        if len(first4) < 4:
            raise InputError("file too short")
        if first4 == b"\x0a\x0d\x0d\x0a":
            f.seek(0)
            yield from read_pcapng(f)
        else:
            yield from read_pcap(f, first4)


def skip_ipv6_ext(data, off, nh):
    while nh in (0, 43, 60) and len(data) >= off + 8:
        nh, ln = data[off], data[off + 1]
        off += 8 + ln * 8
    return nh, off


def parse_ip(data, off):
    """Return (src, dst, sport, dport, payload) for a UDP datagram, else None."""
    if len(data) <= off:
        return None
    ver = data[off] >> 4
    if ver == 4:
        if len(data) < off + 20:
            return None
        ihl = (data[off] & 15) * 4
        frag = struct.unpack(">H", data[off + 6:off + 8])[0] & 0x1FFF
        if data[off + 9] != 17 or frag:
            return None
        src = ipaddress.ip_address(bytes(data[off + 12:off + 16]))
        dst = ipaddress.ip_address(bytes(data[off + 16:off + 20]))
        udp = off + ihl
    elif ver == 6:
        if len(data) < off + 40:
            return None
        nh, udp = skip_ipv6_ext(data, off + 40, data[off + 6])
        if nh != 17:
            return None
        src = ipaddress.ip_address(bytes(data[off + 8:off + 24]))
        dst = ipaddress.ip_address(bytes(data[off + 24:off + 40]))
    else:
        return None
    if len(data) < udp + 8:
        return None
    sport, dport = struct.unpack(">HH", data[udp:udp + 4])
    return src, dst, sport, dport, data[udp + 8:]


def parse_frame(linktype, data):
    if linktype == LT_ETHERNET:
        off = 12
        while len(data) >= off + 2:
            etype = struct.unpack(">H", data[off:off + 2])[0]
            off += 2
            if etype in (0x8100, 0x88A8):
                off += 2
                continue
            return parse_ip(data, off) if etype in (0x0800, 0x86DD) else None
        return None
    if linktype in (LT_NULL, LT_LOOP):
        return parse_ip(data, 4)
    if linktype == LT_SLL:
        if len(data) < 16 or struct.unpack(">H", data[14:16])[0] not in (0x0800, 0x86DD):
            return None
        return parse_ip(data, 16)
    if linktype in (LT_RAW, LT_RAW2):
        return parse_ip(data, 0)
    return None


def signed32(x):
    x &= 0xFFFFFFFF
    return x - (1 << 32) if x & 0x80000000 else x


def collect(path, src_filter, port_filter):
    """Return (audio packets, retransmission count, sync count, flow, flow counts)."""
    rtp = []
    t_first = None
    for t_ns, lt, data in read_packets(path):
        if t_first is None:
            t_first = t_ns
        udp = parse_frame(lt, data)
        if udp is None or len(udp[4]) < 12 or udp[4][0] >> 6 != 2:
            continue
        pt = udp[4][1] & 0x7F
        if pt in (PT_AUDIO, PT_RETRANS, PT_SYNC):
            rtp.append(((t_ns - t_first) / 1e9, udp[:4], pt, udp[4]))
    counts = Counter()
    for _t, (s, d, sp, dp), pt, _pl in rtp:
        if pt == PT_AUDIO and (src_filter is None or str(s) == src_filter) \
                and (port_filter is None or dp == port_filter):
            counts[(str(s), sp, str(d), dp)] += 1
    if not counts:
        raise InputError("no RTP payload type 96 packets found (check --src and --port)")
    flow = counts.most_common(1)[0][0]
    audio, retrans, syncs = [], 0, 0
    for t, (s, d, sp, dp), pt, pl in rtp:
        if pt == PT_AUDIO and (str(s), sp, str(d), dp) == flow:
            seq, ts = struct.unpack(">HI", pl[2:8])
            audio.append((t, seq, ts, bool(pl[1] & 0x80)))
        elif str(s) == flow[0] and pt == PT_RETRANS:
            retrans += 1
        elif str(s) == flow[0] and pt == PT_SYNC:
            syncs += 1
    return audio, retrans, syncs, flow, counts


def split_segments(audio):
    """Split arrival-ordered packets into segments, each tagged with why it began."""
    segs = []
    last_t = max_ts = None
    for pkt in audio:
        t, _seq, ts, marker = pkt
        reason = None
        if not segs:
            reason = "start"
        elif marker:
            reason = "marker"
        elif t - last_t > GAP_NEW_SEGMENT_S:
            reason = "gap"
        elif abs(signed32(ts - max_ts)) > TS_JUMP:
            reason = "timestamp jump"
        if reason:
            segs.append({"reason": reason, "pkts": []})
            max_ts = ts
        segs[-1]["pkts"].append(pkt)
        if signed32(ts - max_ts) > 0:
            max_ts = ts
        last_t = t
    return segs


def analyze_segment(seg, index):
    pkts = seg["pkts"]
    t0, _seq0, ts0, _m = pkts[0]
    steps = Counter()
    gaps = reorder = dups = 0
    last_seq = pkts[0][1]
    seen_max = 0
    prev_off = None
    for t, seq, ts, _m in pkts[1:]:
        d = ((seq - last_seq + 0x8000) & 0xFFFF) - 0x8000
        off = signed32(ts - ts0)
        if d == 0:
            dups += 1
        elif d < 0:
            reorder += 1
        else:
            gaps += d - 1
            if d == 1 and prev_off is not None and off > prev_off:
                steps[off - prev_off] += 1
            last_seq = seq
        prev_off = off if d > 0 else prev_off
    fpp = steps.most_common(1)[0][0] if steps else DEFAULT_FPP
    series = []
    max_off = -(1 << 31)
    for t, _seq, ts, _m in pkts:
        max_off = max(max_off, signed32(ts - ts0))
        series.append((t, (max_off + fpp) / RATE - (t - t0)))
    after = [lv for t, lv in series if t - t0 >= SETTLE_S]
    at3 = next((lv for t, lv in series if t - t0 >= 3.0), None)
    half = series[len(series) // 2:]
    rate = None
    if len(half) > 1 and half[-1][0] > half[0][0]:
        rate = (len(half) - 1) / (half[-1][0] - half[0][0])
    return {
        "index": index, "reason": seg["reason"], "t_start": t0, "duration": pkts[-1][0] - t0,
        "packets": len(pkts), "fpp": fpp, "max_lead": max(lv for _t, lv in series),
        "max_lead_after": max(after) if after else None, "lead_at_3s": at3,
        "rate": rate, "gaps": gaps, "reorder": reorder, "dups": dups, "series": series,
    }


def percentile(sorted_vals, p):
    if not sorted_vals:
        return 0.0
    k = max(0, min(len(sorted_vals) - 1, -(-len(sorted_vals) * p // 100) - 1))
    return sorted_vals[int(k)]


def analyze(path, src=None, port=None):
    audio, retrans, syncs, flow, counts = collect(path, src, port)
    segs = [analyze_segment(s, i + 1) for i, s in enumerate(split_segments(audio))]
    iat = []
    for seg in split_segments(audio):
        ts_ = [p[0] for p in seg["pkts"]]
        iat += [(b - a) * 1000 for a, b in zip(ts_, ts_[1:])]
    iat.sort()
    evaluated = [s for s in segs if s["max_lead_after"] is not None]
    worst = max((s["max_lead_after"] for s in evaluated), default=None)
    longest = max(segs, key=lambda s: s["packets"])
    return {
        "flow": flow, "flows": counts, "packets": len(audio), "retrans": retrans, "syncs": syncs,
        "segments": segs, "evaluated": len(evaluated), "max_lead": max(s["max_lead"] for s in segs),
        "max_lead_after": worst, "rate": longest["rate"],
        "iat_mean": sum(iat) / len(iat) if iat else 0.0,
        "iat_p99": percentile(iat, 99), "iat_max": iat[-1] if iat else 0.0,
        "gaps": sum(s["gaps"] for s in segs), "reorder": sum(s["reorder"] for s in segs),
        "dups": sum(s["dups"] for s in segs),
        "pass": worst is not None and worst <= LIMIT_S + 1e-9,
    }


def fmt(v, scale=1000.0, unit="ms"):
    return "n/a" if v is None else f"{v * scale:.1f} {unit}"


def report(r):
    out = []
    s, sp, d, dp = r["flow"]
    out.append(f"Audio flow: {s}:{sp} -> {d}:{dp} ({r['packets']} packets, {len(r['flows'])} candidate flow(s))")
    out.append(f"Retransmissions (type 0x56): {r['retrans']}   Sync packets (0x54): {r['syncs']}")
    out.append(f"Sequence gaps: {r['gaps']}   Reordered: {r['reorder']}   Duplicates: {r['dups']}")
    out.append(f"Inter-arrival: mean {r['iat_mean']:.2f} ms, p99 {r['iat_p99']:.2f} ms, max {r['iat_max']:.2f} ms")
    rate = r["rate"]
    out.append("Steady packet rate: " + ("n/a" if rate is None else f"{rate:.2f} pkt/s (nominal 125.28)"))
    out.append(f"Max lead overall: {fmt(r['max_lead'])}")
    out.append(f"Max lead after first 100 ms of each segment: {fmt(r['max_lead_after'])}")
    first = r["segments"][0]
    out.append(f"Lead at 3 s (first segment): {fmt(first['lead_at_3s'])}")
    out.append(f"Segments: {len(r['segments'])}")
    for g in r["segments"]:
        out.append(
            f"  #{g['index']} {g['reason']:<14} start {g['t_start']:8.3f} s  len {g['duration']:7.3f} s  "
            f"pkts {g['packets']:6d}  fpp {g['fpp']}  maxL {fmt(g['max_lead'])}  "
            f"maxL>100ms {fmt(g['max_lead_after'])}  L@3s {fmt(g['lead_at_3s'])}  "
            f"gaps {g['gaps']} reord {g['reorder']}")
    if r["max_lead_after"] is None:
        out.append("VERDICT: UNUSABLE (no segment lasted past 100 ms)")
    elif r["pass"]:
        out.append(f"VERDICT: PASS, max lead {fmt(r['max_lead_after'])} <= 100 ms after the first 100 ms of every segment")
    else:
        out.append(f"VERDICT: FAIL, max lead {fmt(r['max_lead_after'])} > 100 ms after the first 100 ms of a segment")
    return "\n".join(out)


def write_csv(path, r):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time_s", "segment", "lead_s"])
        for g in r["segments"]:
            for t, lv in g["series"]:
                w.writerow([f"{t:.6f}", g["index"], f"{lv:.6f}"])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("pcap")
    ap.add_argument("--src", help="sender IP address of the audio flow")
    ap.add_argument("--port", type=int, help="destination UDP port of the audio flow")
    ap.add_argument("--csv", help="write time and lead per packet to this file")
    args = ap.parse_args(argv)
    try:
        r = analyze(args.pcap, args.src, args.port)
    except (InputError, OSError, struct.error) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    print(report(r))
    if args.csv:
        write_csv(args.csv, r)
    if r["max_lead_after"] is None:
        return 2
    return 0 if r["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
