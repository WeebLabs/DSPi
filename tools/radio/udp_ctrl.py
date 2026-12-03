#!/usr/bin/env python3
"""UDP control transport tool for radio builds: discover, provision over USB, and the Phase 4 bench
checks (wired-only list, bad tokens, soak, chunked bulk, notifications). Run with
/Users/weeblabs/venv/bin/python from the repo root. Wire format: current_architecture.md, "UDP control
transport (Phase 4)". The token lives only in the --token-file given; nothing here prints it.
"""
from __future__ import annotations

import argparse
import json
import os
import random
import secrets
import statistics
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.dspi_test.device import (UDP_GET, UDP_PORT_DEFAULT, UDP_SET, DspiDevice, PagedStall,  # noqa: E402
                                    Timeout, UdpDspiDevice, UdpLink, discover, load_registry)

CTRL_CONFIG, CTRL_TOKEN, CTRL_STATUS = 0x0D40, 0x0D41, 0x0D42
WIFI_COUNTRY = 0x0D22
LIM_THRESHOLD, LIM_RELEASE = 0x0711, 0x0712
STORE_ALL_PARAMS, STORE_CHUNK = 0x0240, 0x0241
POLL_PEAKS = 0xF076
COUNTERS = ("datagrams dispatched malformed bad_token limited disabled dedupe busy tx_lost notifies "
            "discovers worst_us worst_id").split()


def usb():
    d = DspiDevice()
    d.wait_ready(8)
    return d


def read_token(path):
    with open(path) as f:
        return bytes.fromhex(f.read().strip())


def ctrl_status(dev):
    r = dev.pget(CTRL_STATUS, length=40)
    st = dict(zip(COUNTERS, struct.unpack_from("<13H", r, 12)))
    st.update(flags=r[0], port=struct.unpack_from("<H", r, 2)[0], peer=".".join(map(str, r[4:8])),
              peer_port=struct.unpack_from("<H", r, 8)[0], peer_ms=struct.unpack_from("<H", r, 10)[0],
              note_drops=struct.unpack_from("<H", r, 38)[0])
    return st


def ctrl_config(dev):
    r = dev.pget(CTRL_CONFIG, length=8)
    return {"bits": r[0], "flags": r[1], "stored_port": struct.unpack_from("<H", r, 2)[0],
            "port": struct.unpack_from("<H", r, 4)[0], "queued": r[6]}


def wait_write(dev, timeout=8.0):
    """Until no radio settings write is queued (RADIO.WIFI_COUNTRY flag 2)."""
    t = time.monotonic()
    while time.monotonic() - t < timeout:
        try:
            if not dev.pget(WIFI_COUNTRY, length=6)[4] & 2:
                return True
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.1)
    return False


def set_busy(dev, cid, payload):
    for _ in range(50):
        try:
            return dev.pset(cid, payload)
        except PagedStall as e:
            if e.result_name != "VC_ERR_BUSY":
                raise
            time.sleep(0.1)
    raise RuntimeError("busy")


# ---- commands --------------------------------------------------------------------------------------

def cmd_discover(a):
    r = discover(a.host or "255.255.255.255", a.port, a.wait)
    for ip, p in r:
        print(ip, json.dumps(p))
    if not r:
        print("no reply")
    return 0


def cmd_provision(a):
    dev = usb()
    tok = secrets.token_bytes(8)
    fd = os.open(a.token_file, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
        f.write(tok.hex() + "\n")
    set_busy(dev, CTRL_TOKEN, tok)
    wait_write(dev)
    set_busy(dev, CTRL_CONFIG, struct.pack("<BBH", 1, 0, a.cfg_port))
    wait_write(dev)
    print("config", ctrl_config(dev))
    return 0


def cmd_disable(a):
    dev = usb()
    keep = ctrl_config(dev)["stored_port"]
    set_busy(dev, CTRL_CONFIG, struct.pack("<BBH", 0, 0, keep))
    wait_write(dev)
    print("config", ctrl_config(dev))
    return 0


def cmd_status(a):
    dev = usb()
    print("config", ctrl_config(dev))
    print("status", ctrl_status(dev))
    return 0


def link(a, **kw):
    return UdpLink(a.host, read_token(a.token_file), a.port, **kw)


def cmd_get(a):
    lk = link(a)
    cid = int(a.command, 0)
    t, st, d = lk.request(UDP_GET, cid & 0xFF, a.addr, (cid >> 8) << 8, a.len)
    print(f"type 0x{t:02X} status 0x{st:02X} len {len(d)} {d.hex()}")
    return 0


def cmd_badtoken(a):
    lk = UdpLink(a.host, secrets.token_bytes(8), a.port)
    auth = silent = 0
    for _ in range(a.n):
        try:
            t, st, _d = lk.request(UDP_GET, 0x20, 0, 0x0100, 7, retries=(0.15,))
            auth += st == 0x08
        except Timeout:
            silent += 1
    print(f"bad-token requests {a.n}: AUTH replies {auth}, unanswered {silent}")
    return 0


def cmd_wired(a):
    """Every SET the registry marks WIRED_ONLY, USB_ONLY or SET_USB_ONLY must be BLOCKED over UDP. Each
    is sent with a payload one byte longer than allowed, so a missing block could only fail the length."""
    reg = json.loads((Path(__file__).resolve().parents[2] / "Documentation/protocol/dspi_commands.json").read_text())
    dev = UdpDspiDevice(a.host, read_token(a.token_file), a.port)
    present = dev.paged_commands()
    res = {}
    for pg in reg["pages"]:
        for c in pg["commands"]:
            if not c["set"] or not set(c["flags"]) & {"WIRED_ONLY", "USB_ONLY", "SET_USB_ONLY"}:
                continue
            if c["cmd"] not in present.get(pg["page"], (set(), set()))[1]:
                continue
            name = f"{pg['mnemonic']}.{c['name']}"
            if name == "STORE.ALL_PARAMS_CHUNK":
                continue   # the one USB-only command UDP carries (chunked bulk)
            n = min((c["set_max"] or 0) + 1, 64)
            try:
                dev.pset((pg["page"] << 8) | c["cmd"], bytes(n))
                res[name] = "OK (NOT BLOCKED)"
            except PagedStall as e:
                res[name] = e.result_name or f"status {getattr(e.__cause__, 'status', '?')}"
    bad = {k: v for k, v in res.items() if v != "VC_ERR_BLOCKED"}
    for k, v in sorted(res.items()):
        print(f"  {k:32s} {v}")
    print(f"wired-only and USB-only SETs over UDP: {len(res)} checked, {len(res) - len(bad)} blocked")
    return 1 if bad else 0


def _f32(b):
    return struct.unpack("<f", b)[0]


def cmd_soak(a):
    """Random SET then GET pairs on limiter threshold and release of outputs 1-3 (no audio effect while
    those limiters are off), plus random GETs, with a share of replies ignored by the client."""
    usbdev = usb()
    tok = read_token(a.token_file)
    rng = random.Random(a.seed)
    lk = UdpLink(a.host, tok, a.port, drop_reply=a.drop, rng=rng)
    dev = UdpDspiDevice(a.host, tok, a.port)
    dev.link = lk
    outs = [1, 2, 3]
    saved = {(cid, o): usbdev.pget(cid, o, 4) for cid in (LIM_THRESHOLD, LIM_RELEASE) for o in outs}
    s0 = ctrl_status(usbdev)
    mismatches = sets = gets = errors = 0
    errs = []
    t0 = time.monotonic()
    try:
        for i in range(a.n):
            if rng.random() < 0.5:
                cid, o = rng.choice((LIM_THRESHOLD, LIM_RELEASE)), rng.choice(outs)
                v = float(rng.randint(-30, 0)) if cid == LIM_THRESHOLD else float(rng.randint(10, 1000))
                try:
                    dev.pset(cid, struct.pack("<f", v), o)
                    sets += 1
                    got = _f32(dev.pget(cid, o, 4))
                    gets += 1
                    if got != v:
                        mismatches += 1
                        errs.append((i, hex(cid), o, v, got))
                except Exception as e:  # noqa: BLE001
                    errors += 1
                    errs.append((i, type(e).__name__, str(e)[:80]))
            else:
                try:
                    r = dev.pget(rng.choice(("SYS.PLATFORM", "SYS.SYSTEM_STATUS", "RADIO.NET_STATUS",
                                             "RADIO.CTRL_STATUS", "MEAS.LEVELS")))
                    gets += 1
                    if not r:
                        mismatches += 1
                except Exception as e:  # noqa: BLE001
                    errors += 1
                    errs.append((i, type(e).__name__, str(e)[:80]))
            if a.progress and i and i % a.progress == 0:
                print(f"  {i} done, {mismatches} mismatches, {errors} errors", flush=True)
    finally:
        el = time.monotonic() - t0
        for (cid, o), v in saved.items():
            usbdev.pset(cid, v, o)
    s1 = ctrl_status(usbdev)
    d = {k: (s1[k] - s0[k]) & 0xFFFF for k in COUNTERS[:11]}
    logical = sets + gets
    rt = sorted(lk.rtts)
    print(f"soak n={a.n} in {el:.1f} s: SET {sets} GET {gets}, mismatches {mismatches}, errors {errors}, "
          f"busy retries {dev.busy_retries}")
    print(f"client: datagrams {lk.sent}, resends {lk.resent}, replies ignored {lk.dropped}")
    print(f"device: dispatched {d['dispatched']}, deduplicated {d['dedupe']}, busy {d['busy']}, "
          f"replies lost {d['tx_lost']}, worst dispatch {s1['worst_us']} us (cmd 0x{s1['worst_id']:04X})")
    # Every SET runs once: dispatches = SETs + GET datagrams that reached the device + BUSY repeats.
    get_sends = lk.sent_by.get(UDP_GET, 0)
    dup = d['dispatched'] - d['busy'] - get_sends - sets
    print(f"duplicate SET executions: {dup} (device dispatches - busy - GET datagrams {get_sends} - SETs; "
          f"negative only if a request datagram was lost before the device)")
    if rt:
        print(f"RTT ms: median {1000 * statistics.median(rt):.2f}, p99 {1000 * rt[int(0.99 * (len(rt) - 1))]:.2f}, "
              f"max {1000 * rt[-1]:.2f} (n={len(rt)}; retried requests include their waits)")
    for e in errs[:10]:
        print("  ", e)
    return 0 if mismatches == 0 and errors == 0 and dup <= 0 else 1


def cmd_bulk(a):
    usbdev = usb()
    dev = UdpDspiDevice(a.host, read_token(a.token_file), a.port)
    n = len(usbdev.pget("STORE.ALL_PARAMS", length=8192))
    t = time.monotonic()
    via_udp = dev.pget("STORE.ALL_PARAMS", length=n)
    t_udp = time.monotonic() - t
    t = time.monotonic()
    via_usb = usbdev.pget("STORE.ALL_PARAMS", length=n)
    t_usb = time.monotonic() - t
    print(f"STORE.ALL_PARAMS {n} B: UDP chunks {len(via_udp)} B in {1000 * t_udp:.1f} ms, USB {len(via_usb)} B "
          f"in {1000 * t_usb:.1f} ms, identical {via_udp == via_usb}")
    t = time.monotonic()
    dev.pset("STORE.ALL_PARAMS", via_udp)
    t_set = time.monotonic() - t
    time.sleep(0.6)
    usbdev.wait_ready()
    after = usbdev.pget("STORE.ALL_PARAMS", length=n)
    print(f"chunked SET over UDP in {1000 * t_set:.1f} ms, state unchanged {after == via_usb}")
    return 0 if via_udp == via_usb and after == via_usb else 1


def cmd_notify(a):
    usbdev = usb()
    lk = link(a)
    st = lk.hello()
    print("HELLO status", st)
    vol = usbdev.pget("ROUTE.MASTER_VOLUME", length=4)
    lat = []
    for k in range(a.n):
        lk.notes.clear()
        v = struct.pack("<f", -40.0 - (k % 5))
        t = time.monotonic()
        usbdev.pset("ROUTE.MASTER_VOLUME", v)
        deadline = t + 1.0
        while time.monotonic() < deadline and not lk.notes:
            lk._recv(-1, min(deadline, time.monotonic() + 0.05))
        lat.append((lk.notes[0][0] - t) * 1000 if lk.notes else None)
    usbdev.pset("ROUTE.MASTER_VOLUME", vol)
    ok = [x for x in lat if x is not None]
    print(f"volume change over USB -> UDP notification: {len(ok)}/{len(lat)} arrived, "
          f"ms median {statistics.median(ok):.1f} max {max(ok):.1f}" if ok else "no notifications")
    # Expiry: no request from now; the peer must vanish 10 s after this HELLO.
    lk.hello()
    t = time.monotonic()
    gone = None
    while time.monotonic() - t < 14:
        if not ctrl_status(usbdev)["flags"] & 4:
            gone = time.monotonic() - t
            break
        time.sleep(0.1)
    print(f"peer expired {gone:.2f} s after the last HELLO" if gone else "peer did not expire in 14 s")
    return 0 if ok and len(ok) == len(lat) and max(ok) < 50 and gone and 9.5 < gone < 10.8 else 1


def cmd_cost(a):
    """Dispatch time of every GET with no address, one by one: the device's worst-dispatch figure is
    cleared over USB (DIAG.RADIO_POLL_PEAKS SET, bench builds) before each UDP GET."""
    usbdev = usb()
    lk = link(a)
    reg = json.load(open(Path(__file__).resolve().parents[2] / "Documentation/protocol/dspi_commands.json"))
    rows = []
    for page in reg["pages"]:
        for c in page["commands"]:
            if not c["get"] or c["addr"] != "NONE":
                continue
            n = c["get_len"] if isinstance(c["get_len"], int) and c["get_len"] > 0 else 512
            usbdev.pset(POLL_PEAKS)
            _t, st, _d = lk.request(UDP_GET, c["id"] & 0xFF, 0, c["id"] & 0xFF00, n)
            s = ctrl_status(usbdev)
            us = s["worst_us"] if s["worst_id"] == c["id"] else 0
            rows.append((us, f"{page['mnemonic']}.{c['name']}", st))
    rows.sort(reverse=True)
    print(f"{len(rows)} GETs; slowest dispatch (us, command, status):")
    for us, name, st in rows[:a.top]:
        print(f"  {us:6d}  {name:32s} 0x{st:02X}")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--host", help="device address; found with DISCOVER when omitted")
    ap.add_argument("--port", type=int, default=UDP_PORT_DEFAULT)
    ap.add_argument("--token-file", default=os.path.expanduser("~/.dspi_udp_token"))
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("discover")
    p.add_argument("--wait", type=float, default=1.0)
    p = sub.add_parser("provision", help="over USB: new random token into --token-file, then enable UDP")
    p.add_argument("--cfg-port", type=int, default=0, help="stored port, 0 for the default")
    sub.add_parser("disable", help="over USB: switch UDP control off (token and port kept)")
    sub.add_parser("status", help="over USB: RADIO.CTRL_CONFIG and RADIO.CTRL_STATUS")
    p = sub.add_parser("get")
    p.add_argument("command")
    p.add_argument("--addr", type=int, default=0)
    p.add_argument("--len", type=int, default=256)
    p = sub.add_parser("badtoken")
    p.add_argument("--n", type=int, default=20)
    sub.add_parser("wired")
    p = sub.add_parser("soak")
    p.add_argument("--n", type=int, default=10000)
    p.add_argument("--drop", type=float, default=0.10)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--progress", type=int, default=0)
    sub.add_parser("bulk")
    p = sub.add_parser("cost", help="per-command UDP dispatch time (bench builds)")
    p.add_argument("--top", type=int, default=15)
    p = sub.add_parser("notify")
    p.add_argument("--n", type=int, default=20)
    a = ap.parse_args()
    if a.host is None and a.cmd != "discover":
        found = discover(port=a.port)
        if not found:
            sys.exit("no device answered DISCOVER: pass --host")
        a.host = found[0][0]
    return globals()["cmd_" + a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
