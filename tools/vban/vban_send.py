#!/usr/bin/env python3
"""VBAN audio sender for the DIAG.VBAN_PROBE bench (stdlib only), standing in for Voicemeeter.
Absolute-deadline pacing; logs each packet's due and sent time so sender stalls show apart from link
stalls. Log: b"VBSL", <u32 version 2, u64 start wall ns, u64 ns per packet x rate, u32 rate, u32 samples>,
then <u32 frame, i64 due, i64 sendto() called, i64 sendto() returned> per packet, ns from the start.
"""
from __future__ import annotations

import argparse
import gc
import math
import signal
import socket
import struct
import sys
import time

RATES = [6000, 12000, 24000, 48000, 96000, 192000, 384000, 8000, 16000, 32000, 64000, 128000, 256000,
         512000, 11025, 22050, 44100, 88200, 176400, 352800, 705600]
IP_BOUND_IF = 25   # macOS <netinet/in.h>: pin the socket to one interface
# macOS sleeps overshoot by milliseconds, so the last 10 ms (every packet here) is a busy wait.
SPIN_NS = 10_000_000


def header(rate: int, samples: int, channels: int, name: bytes, frame: int) -> bytes:
    return (b"VBAN" + bytes([RATES.index(rate), samples - 1, channels - 1, 0x01]) +
            name.ljust(16, b"\0")[:16] + struct.pack("<I", frame & 0xFFFFFFFF))


def tone(samples: int, channels: int, periods: int) -> list[bytes]:
    """periods packets of a 1 kHz-ish 16-bit tone at -20 dBFS that loops without a seam."""
    out = []
    total = samples * periods
    for p in range(periods):
        b = bytearray()
        for i in range(samples):
            v = int(3277 * math.sin(2 * math.pi * 21 * (p * samples + i) / total))
            b += struct.pack("<h", v) * channels
        out.append(bytes(b))
    return out


def pct(sorted_v, q):
    if not sorted_v:
        return 0
    return sorted_v[min(len(sorted_v) - 1, int(q * (len(sorted_v) - 1) + 0.5))]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("host")
    ap.add_argument("--port", type=int, default=6980)
    ap.add_argument("--rate", type=int, default=48000, choices=RATES)
    ap.add_argument("--samples", type=int, default=256, help="samples per packet, 1 to 256")
    ap.add_argument("--channels", type=int, default=2)
    ap.add_argument("--duration", type=float, default=60.0, help="seconds")
    ap.add_argument("--iface", help="pin the socket to this interface (macOS IP_BOUND_IF), e.g. en12")
    ap.add_argument("--name", default="Stream1")
    ap.add_argument("--start-frame", type=int, default=0)
    ap.add_argument("--log", help="binary per-packet send log")
    a = ap.parse_args()
    if not 1 <= a.samples <= 256 or not 1 <= a.channels <= 256:
        ap.error("samples and channels must be 1 to 256")
    if 28 + a.samples * a.channels * 2 > 1464:
        ap.error("packet over the VBAN 1,464 B limit")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    if a.iface:
        sock.setsockopt(socket.IPPROTO_IP, IP_BOUND_IF, socket.if_nametoindex(a.iface))
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
    dest = (a.host, a.port)
    name = a.name.encode("ascii")
    pcm = tone(a.samples, a.channels, 16)
    # Exact schedule: frame n is due at n * samples * 1e9 / rate ns after the start.
    num, den = a.samples * 1_000_000_000, a.rate
    count = int(a.duration * a.rate / a.samples)

    stop = False

    def on_sig(*_):
        nonlocal stop
        stop = True
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    gc.disable()   # a collection pause would read as a sender stall
    recs = bytearray()
    errors = 0
    perf = time.perf_counter_ns
    wall0, perf0 = time.time_ns(), perf()
    t0 = perf0 + 200_000_000
    n = 0
    while n < count and not stop:
        due = t0 + n * num // den
        now = perf()
        if due - now > SPIN_NS:
            time.sleep((due - now - SPIN_NS) / 1e9)
        while perf() < due:
            pass
        frame = a.start_frame + n
        pre = perf()
        try:
            sock.sendto(header(a.rate, a.samples, a.channels, name, frame) + pcm[n & 15], dest)
        except OSError:
            errors += 1
        sent = perf()
        recs += struct.pack("<Iqqq", frame & 0xFFFFFFFF, due - t0, pre - t0, sent - t0)
        n += 1

    if a.log:
        with open(a.log, "wb") as f:
            f.write(b"VBSL" + struct.pack("<IQQII", 2, wall0 + (t0 - perf0), num, a.rate, a.samples))
            f.write(recs)
    rows = [struct.unpack_from("<Iqqq", recs, 28 * i) for i in range(n)]
    late = sorted((r[2] - r[1]) / 1e3 for r in rows)
    inside = sorted((r[3] - r[2]) / 1e3 for r in rows)
    sent_t = [r[2] for r in rows]
    gaps = sorted((sent_t[i] - sent_t[i - 1]) / 1e3 for i in range(1, n))
    over = {ms: sum(1 for v in late if v > ms * 1000) for ms in (1, 2, 5, 10, 20)}
    print(f"sent {n} packets of {28 + a.samples * a.channels * 2} B to {a.host}:{a.port}, {errors} send errors, "
          f"{n * a.samples / a.rate:.1f} s of audio")
    print(f"send lateness us: median {pct(late, .5):.0f} p99 {pct(late, .99):.0f} p99.9 {pct(late, .999):.0f} "
          f"max {late[-1] if late else 0:.0f}; over 1/2/5/10/20 ms: {over[1]}/{over[2]}/{over[5]}/{over[10]}/{over[20]}")
    print(f"time inside sendto() us: median {pct(inside, .5):.0f} p99.9 {pct(inside, .999):.0f} max {inside[-1]:.0f}")
    print(f"send gap us: median {pct(gaps, .5):.0f} p99.9 {pct(gaps, .999):.0f} max {gaps[-1] if gaps else 0:.0f}")
    return 0 if errors == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
