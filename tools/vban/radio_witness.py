#!/usr/bin/env python3
"""Radio witness tools for DSPI_VBAN_PROBE builds: the ioctl knob (DIAG.RADIO_KNOB), the receive drop
page (DIAG.VBAN_PROBE page 4) and the witness log (DIAG.VBAN_PROBE_RADIO_LOG). Run with
/Users/weeblabs/venv/bin/python. Layouts: firmware/DSPi/vban_probe.c.
"""
from __future__ import annotations

import argparse
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.dspi_test.device import DspiDevice  # noqa: E402

VBAN_PROBE, RADIO_KNOB, RADIO_LOG = 0xF084, 0xF086, 0xF087
DROP_NAMES = ("filter", "hdr", "busy", "cut", "bus", "event", "abort", "take", "chan", "big_udp", "frame")
KINDS = {1: "chip", 2: "ioctl", 3: "tx", 4: "drop", 5: "seq", 6: "flow", 7: "knob"}


def knob(dev, op: int, name: str = "", cmd: int = 0, val: bytes = b"", resp_len: int = 4, timeout=3.0):
    """Runs one ioctl through the board; returns (result, status, response bytes)."""
    p = struct.pack("<BBHI", op, len(val), resp_len, cmd) + name.encode().ljust(24, b"\0")[:24] + val
    dev.pset(RADIO_KNOB, p)
    t_end = time.monotonic() + timeout
    while True:
        h = dev.pget(RADIO_KNOB, 0, 256)
        if h[0] == 3:
            break
        if time.monotonic() > t_end:
            raise TimeoutError(f"knob state {h[0]}")
        time.sleep(0.02)
    got, r, st = struct.unpack_from("<Hii", h, 2)
    data = bytearray(h[16:16 + min(got, 240)])
    k = 1
    while len(data) < got:
        c = dev.pget(RADIO_KNOB, k, 256)
        data += c[16:16 + min(got - len(data), 240)]
        k += 1
    return r, st, bytes(data)


def iovar_get(dev, name, resp_len=4, inp=b""):
    return knob(dev, 3, name, 0, inp, resp_len)


def iovar_get_big(dev, name, resp_len=1984, inp=b""):
    return knob(dev, 5, name, 0, inp, resp_len)


def iovar_set_u32(dev, name, v):
    return knob(dev, 4, name, 0, struct.pack("<I", v & 0xFFFFFFFF), 0)


def ioctl_get(dev, cmd, resp_len=4, inp=b""):
    return knob(dev, 1, "", cmd, inp, resp_len)


def ioctl_set_u32(dev, cmd, v):
    return knob(dev, 2, "", cmd, struct.pack("<I", v & 0xFFFFFFFF), 0)


def drops(dev) -> dict:
    r = dev.pget(VBAN_PROBE, 4, 256)
    d = dict(zip(DROP_NAMES, struct.unpack_from(f"<{len(DROP_NAMES)}I", r, 0)))
    k = "seq_frames seq_gaps seq_gap_events flow_on flow_off chip_events tx log_w log_cap".split()
    d.update(zip(k, struct.unpack_from("<9I", r, 64)))
    return d


def drain_log(dev, cursor: int):
    """Returns (records, new cursor, records lost to overrun). Each record: (t_us, kind, a, b)."""
    recs, lost = [], 0
    while True:
        r = dev.pget(RADIO_LOG, cursor & 0xFFFF, 256)
        w, start, n, _cap = struct.unpack_from("<IIHH", r, 0)
        if start > cursor:
            lost += start - cursor
        for i in range(n):
            recs.append(struct.unpack_from("<IHHI", r, 12 + 12 * i))
        cursor = start + n
        if cursor >= w:
            return recs, cursor, lost


def fmt_rec(t, kind, a, b) -> str:
    k = KINDS.get(kind, str(kind))
    if kind == 1:
        return f"{t:10d} chip   type {a:3d} status {b >> 16} reason {b & 0xFFFF}"
    if kind == 2:
        tag = struct.pack("<I", b).split(b"\0")[0].decode("ascii", "replace") if b else ""
        return f"{t:10d} ioctl  {'SET' if a & 0x8000 else 'GET'} {a & 0x7FFF} {tag}"
    if kind == 3:
        return f"{t:10d} tx     type 0x{a:04x} proto {b >> 16} dport {b & 0xFFFF}"
    if kind == 4:
        return f"{t:10d} drop   {DROP_NAMES[a] if a < len(DROP_NAMES) else a} len {b}"
    return f"{t:10d} {k:6s} a {a} b {b}"


def parse_val(s: str) -> bytes:
    if s.startswith("hex:"):
        return bytes.fromhex(s[4:])
    return struct.pack("<i" if s.startswith("-") else "<I", int(s, 0))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("get", help="iovar GET")
    g.add_argument("name")
    g.add_argument("--len", type=int, default=4)
    g.add_argument("--in", dest="inp", default="")
    gb = sub.add_parser("getbig", help="iovar GET with a buffer past the packet buffer")
    gb.add_argument("name")
    gb.add_argument("--len", type=int, default=1984)
    gb.add_argument("--in", dest="inp", default="")
    gb.add_argument("--text", action="store_true")
    s = sub.add_parser("set", help="iovar SET (u32, or hex:...)")
    s.add_argument("name")
    s.add_argument("value")
    ig = sub.add_parser("ioctl-get")
    ig.add_argument("num", type=int)
    ig.add_argument("--len", type=int, default=4)
    ig.add_argument("--in", dest="inp", default="")
    iset = sub.add_parser("ioctl-set")
    iset.add_argument("num", type=int)
    iset.add_argument("value")
    sub.add_parser("drops")
    lg = sub.add_parser("log")
    lg.add_argument("--all", action="store_true")
    a = ap.parse_args()
    dev = DspiDevice()
    if a.cmd in ("get", "ioctl-get"):
        inp = parse_val(a.inp) if a.inp else b""
        r, st, d = iovar_get(dev, a.name, a.len, inp) if a.cmd == "get" else ioctl_get(dev, a.num, a.len, inp)
        print(f"result {r} status {st} bytes {len(d)}")
        if len(d) >= 4:
            print("u32[0]", struct.unpack_from("<I", d, 0)[0], "i32[0]", struct.unpack_from("<i", d, 0)[0])
        print(d.hex())
    elif a.cmd == "getbig":
        r, st, d = iovar_get_big(dev, a.name, a.len, parse_val(a.inp) if a.inp else b"")
        print(f"result {r} status {st} bytes {len(d)}")
        print(d.split(b"\0")[0].decode("ascii", "replace") if a.text else d.hex())
    elif a.cmd in ("set", "ioctl-set"):
        v = parse_val(a.value)
        r, st, _ = knob(dev, 4, a.name, 0, v, 0) if a.cmd == "set" else knob(dev, 2, "", a.num, v, 0)
        print(f"result {r} status {st}")
    elif a.cmd == "drops":
        for k, v in drops(dev).items():
            print(f"{k:16s} {v}")
    else:
        d = drops(dev)
        recs, _, lost = drain_log(dev, max(0, d["log_w"] - d["log_cap"]))
        for rec in recs:
            if a.all or rec[1] != 2 or (rec[2] & 0x7FFF) not in (262, 263):
                print(fmt_rec(*rec))
        print(f"{len(recs)} records, {lost} lost")
    return 0


if __name__ == "__main__":
    sys.exit(main())
