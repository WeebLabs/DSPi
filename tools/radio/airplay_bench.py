#!/usr/bin/env python3
"""Bench checks for AirPlay stages 2 and 3 (DSPI_RADIO_BENCH; airplay_plan.md).
  big HOST [--rate 125 --seconds 10 | --burst N] [--size 1472]: UDP port 9 sink vs DIAG.RADIO_BIG_STATUS
  rsa {sign,unwrap,aes} [--repeat N]: one DIAG.RADIO_RSA_BENCH operation and its timings"""
from __future__ import annotations

import argparse
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

SINK_PORT = 9
DIAG_BIG, DIAG_RSA = 0xF079, 0xF07A
OPS = {"sign": 1, "unwrap": 2, "aes": 3}
STATES = ["idle", "running", "done", "failed"]


def device():
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from tools.dspi_test.device import DspiDevice
    return DspiDevice()


def big_status(dev):
    r = dev.pget(DIAG_BIG, length=44)
    keys = "dgrams bytes sum gaps reorder wrong_src other_port".split()
    s = dict(zip(keys, struct.unpack_from("<7I", r, 0)))
    s["min_len"], s["max_len"], s["last_seq"] = struct.unpack_from("<HHI", r, 28)
    s["flags"], s["cap"] = r[36], struct.unpack_from("<H", r, 38)[0]
    return s


def payload(seq, size):
    body = struct.pack(">I", seq) + bytes((seq * 7 + i) & 0xFF for i in range(size - 4))
    return body, sum(struct.unpack_from("<%dI" % (size // 4), body)) & 0xFFFFFFFF


def cmd_big(a):
    if a.size % 4 or not 644 <= a.size <= 1472:
        sys.exit("--size must be a multiple of 4 from 644 to 1472")
    dev = device()
    dev.pset(DIAG_BIG, bytes([1]))   # sink on, any source, counters cleared
    time.sleep(0.3)
    s0 = big_status(dev)
    if not s0["flags"] & 2:
        sys.exit(f"sink buffer not lent (flags {s0['flags']}): is Wi-Fi joined?")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sent = 0
    want = 0
    t0 = time.monotonic()
    if a.burst:
        for seq in range(1, a.burst + 1):
            body, s = payload(seq, a.size)
            sock.sendto(body, (a.host, SINK_PORT))
            want = (want + s) & 0xFFFFFFFF
            sent += 1
    else:
        n = int(a.rate * a.seconds)
        for seq in range(1, n + 1):
            body, s = payload(seq, a.size)
            due = t0 + (seq - 1) / a.rate
            while (d := due - time.monotonic()) > 0:
                time.sleep(min(d, 0.002))
            sock.sendto(body, (a.host, SINK_PORT))
            want = (want + s) & 0xFFFFFFFF
            sent += 1
    took = time.monotonic() - t0
    time.sleep(0.5)
    s1 = big_status(dev)
    lost = sent - s1["dgrams"]
    print(f"sent {sent} x {a.size} B in {took:.2f} s ({sent / took:.0f}/s)")
    print(f"received {s1['dgrams']} lost {lost} gaps {s1['gaps']} reorder {s1['reorder']} "
          f"len {s1['min_len']}..{s1['max_len']} last seq {s1['last_seq']} cap {s1['cap']}")
    ok_sum = s1["sum"] == want if lost == 0 else None
    print(f"checksum {'match' if ok_sum else 'MISMATCH' if ok_sum is False else 'n/a (losses)'}")
    return 0 if lost == 0 and ok_sum else 1


def aes_expect():
    # The firmware decrypts input bytes 0..255 repeating with key 00..0F and IV 0; openssl checks it.
    pt = bytes(i & 0xFF for i in range(1408))
    out = subprocess.run(["openssl", "enc", "-d", "-aes-128-cbc", "-nopad", "-K",
                          bytes(range(16)).hex(), "-iv", "00" * 16], input=pt, capture_output=True, check=True).stdout
    return sum(struct.unpack("<352I", out)) & 0xFFFFFFFF


def rsa_status(dev):
    r = dev.pget(DIAG_RSA, length=40)
    st, op, ok, err = r[0:4]
    wall, cpu, steps = struct.unpack_from("<3I", r, 4)
    wstep, wgap = struct.unpack_from("<HH", r, 16)
    units, passes, aes_bps, aes_ns, aes_chk = struct.unpack_from("<5I", r, 20)
    return dict(state=st, op=op, ok=ok, err=err, wall=wall, cpu=cpu, steps=steps, wstep=wstep, wgap=wgap,
                units=units, passes=passes, aes_bps=aes_bps, aes_ns=aes_ns, aes_chk=aes_chk)


def cmd_rsa(a):
    dev = device()
    fails = 0
    for _ in range(a.repeat):
        dev.pset(DIAG_RSA, bytes([OPS[a.op]]))
        t0 = time.monotonic()
        while (r := rsa_status(dev))["state"] == 1 and time.monotonic() - t0 < 30:
            time.sleep(0.05)
        name = STATES[r["state"]] if r["state"] < 4 else str(r["state"])
        line = (f"{a.op}: {name} ok {r['ok']} err {r['err']} wall {r['wall'] / 1000:.1f} ms cpu {r['cpu'] / 1000:.1f} ms "
                f"steps {r['steps']} worst step {r['wstep']} us worst gap {r['wgap']} us units {r['units']} "
                f"passes {r['passes']}")
        if a.op == "aes":
            good = r["aes_chk"] == aes_expect()
            r["ok"] = r["ok"] and good
            line += f" | {r['aes_bps'] / 1e6:.3f} MB/s, {r['aes_ns'] / 1000:.1f} us per 1408 B, check {'match' if good else 'MISMATCH'}"
        print(line)
        fails += 0 if r["state"] == 2 and r["ok"] else 1
    return 1 if fails else 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("big")
    b.add_argument("host")
    b.add_argument("--rate", type=float, default=125.0)
    b.add_argument("--seconds", type=float, default=10.0)
    b.add_argument("--size", type=int, default=1472)
    b.add_argument("--burst", type=int, default=0, help="send N back to back instead of paced")
    r = sub.add_parser("rsa")
    r.add_argument("op", choices=OPS)
    r.add_argument("--repeat", type=int, default=1)
    a = ap.parse_args(argv)
    return cmd_big(a) if a.cmd == "big" else cmd_rsa(a)


if __name__ == "__main__":
    sys.exit(main())
