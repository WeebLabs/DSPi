#!/usr/bin/env python3
"""Bench check of the firmware TCP (radio/net_tcp.c) against the DSPI_RADIO_BENCH echo on port 7.

Runs: one echo round trip, N sequential connections, an idle hold, a refused second connection,
and optionally a traffic soak. --usb also prints DIAG.RADIO_TCP_STATUS before and after.
  tcp_echo_check.py HOST [--count 100] [--idle 30] [--soak SECONDS] [--usb]
"""
from __future__ import annotations

import argparse
import os
import socket
import struct
import sys
import time
from pathlib import Path

PORT = 7
DIAG_TCP_STATUS = 0xF078
STATES = "CLOSED SYN_RCVD ESTABLISHED CLOSE_WAIT LAST_ACK FIN_WAIT_1 FIN_WAIT_2 CLOSING TIME_WAIT".split()
COUNTERS = "segs_in segs_out retransmits bad accepted refused closed_port rst_in rst_out ooo timeouts".split()


def tcp_status(dev):
    r = dev.pget(DIAG_TCP_STATUS, length=44)
    st, flags, retries, why = r[0:4]
    lport, pport, pip, swnd, txl, rto, mss = struct.unpack_from("<HHIHHHH", r, 4)
    c = dict(zip(COUNTERS, struct.unpack_from("<11H", r, 20)))
    name = STATES[st] if st < len(STATES) else str(st)
    return name, c, f"state {name} retries {retries} why {why} rto {rto} ms txl {txl}"


def recv_exact(s, n):
    buf = b""
    while len(buf) < n:
        chunk = s.recv(n - len(buf))
        if not chunk:
            raise ConnectionError(f"closed after {len(buf)} of {n} bytes")
        buf += chunk
    return buf


def echo_once(host, payload, timeout=3.0):
    t0 = time.monotonic()
    with socket.create_connection((host, PORT), timeout=timeout) as s:
        s.sendall(payload)
        got = recv_exact(s, len(payload))
        s.shutdown(socket.SHUT_WR)
        rest = s.recv(16)   # the echo closes after our FIN
    if got != payload or rest:
        raise ValueError(f"echo mismatch ({len(got)} bytes, {len(rest)} extra)")
    return time.monotonic() - t0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("host")
    ap.add_argument("--count", type=int, default=100)
    ap.add_argument("--idle", type=float, default=30.0)
    ap.add_argument("--soak", type=float, default=0.0, help="echo traffic for this many seconds, then stop")
    ap.add_argument("--only-soak", action="store_true")
    ap.add_argument("--usb", action="store_true")
    a = ap.parse_args(argv)
    dev = None
    if a.usb:
        sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
        from tools.dspi_test.device import DspiDevice
        dev = DspiDevice()
        print("before:", tcp_status(dev)[2], tcp_status(dev)[1])
    fails = 0

    def check(ok, what):
        nonlocal fails
        print(("PASS " if ok else "FAIL ") + what)
        fails += 0 if ok else 1

    if not a.only_soak:
        try:
            dt = echo_once(a.host, b"hello DSPi\n")
            check(True, f"echo round trip {dt * 1000:.1f} ms")
        except Exception as e:
            check(False, f"echo round trip: {e}")
        times, errs = [], []
        for i in range(a.count):
            payload = os.urandom(1 + (i * 97) % 3000)
            try:
                times.append(echo_once(a.host, payload))
            except Exception as e:
                errs.append(f"{i}: {e}")
        if times:
            times.sort()
            print(f"     {len(times)} ok, median {times[len(times) // 2] * 1000:.1f} ms, "
                  f"worst {times[-1] * 1000:.1f} ms, payload 1..3000 B")
        check(not errs, f"{a.count} sequential connections ({len(errs)} failed{': ' + errs[0] if errs else ''})")

        try:
            with socket.create_connection((a.host, PORT), timeout=3.0) as s:
                s.sendall(b"first")
                check(recv_exact(s, 5) == b"first", "held connection echoes")
                try:
                    s2 = socket.create_connection((a.host, PORT), timeout=3.0)
                    s2.close()
                    check(False, "second simultaneous connection refused (it was accepted)")
                except ConnectionRefusedError:
                    check(True, "second simultaneous connection refused (RST)")
                time.sleep(a.idle)
                s.sendall(b"after idle")
                check(recv_exact(s, 10) == b"after idle", f"echo after {a.idle:.0f} s idle")
        except Exception as e:
            check(False, f"idle hold: {e}")

    if a.soak:
        n, nbytes, t_end = 0, 0, time.monotonic() + a.soak
        try:
            with socket.create_connection((a.host, PORT), timeout=3.0) as s:
                while time.monotonic() < t_end:
                    p = os.urandom(1000)
                    s.sendall(p)
                    if recv_exact(s, len(p)) != p:
                        raise ValueError("mismatch")
                    n += 1
                    nbytes += len(p)
            check(True, f"soak {a.soak:.0f} s: {n} echoes, {nbytes * 8 / a.soak / 1000:.0f} kbit/s each way")
        except Exception as e:
            check(False, f"soak after {n} echoes: {e}")

    if dev:
        time.sleep(2.5)   # past TIME_WAIT
        name, c, line = tcp_status(dev)
        print("after: ", line, c)
    print("RESULT", "PASS" if not fails else f"{fails} FAILED")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
