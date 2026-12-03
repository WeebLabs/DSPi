#!/usr/bin/env python3
"""Reads the bench HCI capture (DIAG.BT_SNOOP_READ) and writes a btsnoop file for Wireshark.
Usage: bt_snoop_dump.py out.btsnoop [--print]. Needs a radio bench build; run with the venv python.
"""
from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.dspi_test.device import DspiDevice  # noqa: E402

DIAG_BT_SNOOP = 0xF072
CHUNK = 192
# btsnoop epoch offset: microseconds from 0 AD to 1970 (RFC 1761 format used by Wireshark).
EPOCH_DELTA_US = 0x00DCDDB30F2F8000
HCI_UART_DLT = 1002            # "HCI UART (H4)": each record starts with the packet type byte
TYPE_NAMES = {1: "CMD", 2: "ACL", 3: "SCO", 4: "EVT"}


def read_log(dev):
    first = dev.pget(DIAG_BT_SNOOP, 0, length=CHUNK + 4)
    used, dropped = struct.unpack_from("<HH", first, 0)
    log = bytearray(first[4:])
    while len(log) < used:
        log += dev.pget(DIAG_BT_SNOOP, len(log), length=CHUNK + 4)[4:]
    return bytes(log[:used]), dropped


def parse(log):
    out, i = [], 0
    while i + 8 <= len(log):
        tag, keep, orig, t_us = struct.unpack_from("<BBHI", log, i)
        out.append(dict(dir=tag >> 7, type=tag & 0x7F, orig=orig, t_us=t_us, data=log[i + 8:i + 8 + keep]))
        i += (8 + keep + 3) & ~3
    return out


def write_btsnoop(path, recs):
    with open(path, "wb") as f:
        f.write(b"btsnoop\0" + struct.pack(">II", 1, HCI_UART_DLT))
        t0 = recs[0]["t_us"] if recs else 0
        for r in recs:
            pkt = bytes([r["type"]]) + r["data"]
            flags = (1 if r["dir"] else 0) | (2 if r["type"] in (1, 4) else 0)
            ts = EPOCH_DELTA_US + 946684800 * 1_000_000 + ((r["t_us"] - t0) & 0xFFFFFFFF)
            f.write(struct.pack(">IIIIq", r["orig"] + 1, len(pkt), flags, 0, ts) + pkt)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out")
    ap.add_argument("--print", action="store_true", help="also list the records")
    a = ap.parse_args(argv)
    dev = DspiDevice()
    log, dropped = read_log(dev)
    recs = parse(log)
    write_btsnoop(a.out, recs)
    print(f"{len(recs)} records ({len(log)} bytes, {dropped} dropped) written to {a.out}")
    if a.print and recs:
        t0 = recs[0]["t_us"]
        for r in recs:
            arrow = "<-" if r["dir"] else "->"
            print(f"{(r['t_us'] - t0) / 1000:9.3f} ms {arrow} {TYPE_NAMES.get(r['type'], r['type'])} "
                  f"{r['orig']:3d} B  {r['data'].hex(' ')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
