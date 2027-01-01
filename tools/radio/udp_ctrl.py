#!/usr/bin/env python3
"""UDP control transport tool for radio builds: discover, provision over USB, and the Phase 4 bench
checks (wired-only list, bad tokens, soak, chunked bulk, notifications, the one-controller duel, telemetry),
and `listen`, which prints every notification as it arrives. Run with
/Users/weeblabs/venv/bin/python from the repo root. Wire format: current_architecture.md, "UDP control
transport (Phase 4)" and "One network controller". The token lives only in the --token-file given; nothing
here prints it. A missing token file sends a zero token, which only open mode accepts.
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
from tools.dspi_test.device import (UDP_GET, UDP_IN_USE, UDP_PORT_DEFAULT, UDP_SET, DspiDevice,  # noqa: E402
                                    PagedStall, Timeout, UdpDspiDevice, UdpLink, UdpStall, discover,
                                    load_registry, udp_name)
from tools.dspi_test.wire import device_blob  # noqa: E402

CTRL_CONFIG, CTRL_TOKEN, CTRL_STATUS, CTRL_HOLDER = 0x0D40, 0x0D41, 0x0D42, 0x0D46
TELEMETRY = 0x0D47                        # RADIO.TELEMETRY: subscribe SET, state GET
UDP_TELEM, TELEM_HDR = 0x42, 13   # header: ..., part, part count, subscription epoch
# Push section id -> (name, the GET whose reply it carries). current_architecture.md "Telemetry push".
TELEM_SECTIONS = {1: ("levels", 0x0910), 2: ("rta_bands", 0x0923), 3: ("rta_status", 0x0925),
                  4: ("limiter", 0x0718), 5: ("subharm", 0x082F), 6: ("upmix", 0x0881),
                  7: ("system", 0x0140), 8: ("siggen", 0x0941)}
TELEM_END = "none unsubscribed BYE holder_changed lapsed config token restart address_lost".split()
CTRL_UDP, CTRL_OPEN = 0x01, 0x04          # RADIO.CTRL_CONFIG enable bits
VC_ERR_STATE = 0x18
HOLDER_COUNTERS = "claims takeovers reclaims in_use releases lapses taken_sent".split()
WIFI_COUNTRY = 0x0D22
LIM_THRESHOLD, LIM_RELEASE = 0x0711, 0x0712
OUT_TYPE, OUT_PIN, OUT_PIN_AVAIL, OUT_PIN_R = 0x0410, 0x0411, 0x0412, 0x0413
ADAT_TX_PIN, DAC_MUTE_CONFIG = 0x0431, 0x0440
OUTPUT_TYPE_PWM = 2
RADIO_GPIOS = (23, 24, 25, 29)   # the CYW43439 bus; the firmware refuses them, the tool never asks
STORE_ALL_PARAMS, STORE_CHUNK = 0x0240, 0x0241
POLL_PEAKS = 0xF076
COUNTERS = ("datagrams dispatched malformed bad_token limited disabled dedupe busy tx_lost notifies "
            "discovers worst_us worst_id").split()


def usb():
    d = DspiDevice()
    d.wait_ready(8)
    return d


def read_token(path):
    """The provisioned token, or 8 zero bytes when the file does not exist (open mode)."""
    if not os.path.exists(path):
        return bytes(8)
    with open(path) as f:
        return bytes.fromhex(f.read().strip())


def client_id(a):
    """--id as 16 hex digits, else the persistent random ID in --id-file (created on first use)."""
    if a.id:
        b = bytes.fromhex(a.id)
        if len(b) != 8 or not any(b):
            sys.exit("--id is 16 hex digits, not all zero")
        return b
    if os.path.exists(a.id_file):
        with open(a.id_file) as f:
            return bytes.fromhex(f.read().strip())
    b = secrets.token_bytes(8)
    fd = os.open(a.id_file, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
        f.write(b.hex() + "\n")
    return b


def ctrl_holder(dev):
    r = dev.pget(CTRL_HOLDER, length=56)
    st = dict(zip(HOLDER_COUNTERS, struct.unpack_from("<7H", r, 42)))
    st.update(held=bool(r[0] & 1), open=bool(r[0] & 2), anonymous=bool(r[0] & 4), notice_owed=bool(r[0] & 8),
              ms_left=struct.unpack_from("<H", r, 2)[0], ip=".".join(map(str, r[4:8])),
              port=struct.unpack_from("<H", r, 8)[0], id=r[10:18].hex(), name=udp_name(r[18:42]))
    return st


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
    r = discover(a.host, a.port, a.wait)
    for ip, p in r:
        print(ip, json.dumps(p))
        if "held" in p:
            who = f"held by {p.get('holder') or 'an anonymous client'}" if p["held"] else "free"
            print(f"  open mode {'on' if p['open'] else 'off'}, token {'required' if p['token_required'] else 'not required'}"
                  f" ({'one' if p['token_provisioned'] else 'none'} provisioned), control {who}")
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
    set_busy(dev, CTRL_CONFIG, struct.pack("<BBH", CTRL_UDP | (CTRL_OPEN if a.open else 0), 0, a.cfg_port))
    wait_write(dev)
    print("config", ctrl_config(dev))
    return 0


def cmd_open(a):
    """Over USB: open mode on or off; the other enable bits and the stored port are kept."""
    dev = usb()
    c = ctrl_config(dev)
    bits = (c["bits"] | CTRL_OPEN) if a.state == "on" else (c["bits"] & ~CTRL_OPEN)
    set_busy(dev, CTRL_CONFIG, struct.pack("<BBH", bits, 0, c["stored_port"]))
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
    try:
        print("holder", ctrl_holder(dev))
    except PagedStall:
        print("holder: RADIO.CTRL_HOLDER not in this firmware")
    return 0


_LINKS = []   # links this run claimed with; each says BYE at exit unless the command keeps control


def link(a, hello=True, keep=False, **kw):
    """A link with this tool's client ID and name. hello: claim control first (or take it with --take), so a
    run straight after another one with the same ID reclaims silently instead of meeting IN_USE."""
    lk = UdpLink(a.host, read_token(a.token_file), a.port, client_id=client_id(a), name=a.name, **kw)
    if not keep:
        _LINKS.append(lk)
    if hello:
        st = lk.hello(take=a.take)
        if st == UDP_IN_USE:
            sys.exit(f"in use by {lk.holder or 'an anonymous client'}: pass --take to take control")
        if st != 0:
            sys.exit(f"HELLO refused: status 0x{st:02X}")
    return lk


def udp_dev(a, lk=None):
    lk = lk or link(a)
    return UdpDspiDevice(a.host, lk.token, a.port, link=lk)


def cmd_hello(a):
    lk = link(a, hello=False, keep=True)
    st = lk.hello(take=a.take)
    print("HELLO", "OK" if st == 0 else f"IN_USE, held by {lk.holder or 'an anonymous client'}"
          if st == UDP_IN_USE else f"status 0x{st:02X}")
    return 0 if st == 0 else 1


def cmd_take(a):
    a.take = True
    lk = link(a, keep=True)
    print("control taken; holding", a.hold, "s")
    t = time.monotonic()
    while time.monotonic() - t < a.hold:
        time.sleep(min(5.0, a.hold - (time.monotonic() - t)))
        if lk.hello() != 0:
            print("lost control to", lk.holder or "an anonymous client")
            return 1
    return 0


def cmd_bye(a):
    """BYE goes by address and port: HELLO with the ID first reclaims control for this socket."""
    lk = link(a, hello=False, keep=True)
    st = lk.hello()
    if st == UDP_IN_USE:
        print("not the holder: held by", lk.holder or "an anonymous client")
        return 1
    print("BYE", "OK" if lk.bye() == 0 else "refused")
    return 0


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


def pin_outputs(dev):
    """Number of pin outputs: OUTPUT.PIN GETs until the address is refused."""
    n = 0
    while n < 8:
        try:
            dev.pget(OUT_PIN, n, 1)
        except PagedStall:
            break
        n += 1
    return n


def check_air_pin_sets(dev, present):
    """The output pin SETs must pass the wireless gate. Each is sent with a payload that provably changes
    nothing: PIN, PIN_R and ADAT_TX_PIN their current value, DAC_MUTE_CONFIG an out-of-range hold.
    Returns {check: (result, passed)}; a skipped check passes."""
    have = present.get(OUT_PIN >> 8, (set(), set()))[1]
    res = {}

    def try_set(name, cid, payload, addr, want="OK"):
        try:
            dev.pset(cid, payload, addr)
            got = "OK"
        except PagedStall as e:
            got = e.result_name or f"status {getattr(e.__cause__, 'status', '?')}"
        res[name] = (got, got == want)

    def same(name, ok, now):
        res[name] = ("unchanged" if ok else f"CHANGED to {now}", ok)

    for i in range(pin_outputs(dev)):
        pin_l, pin_r = dev.pget(OUT_PIN, i, 1)[0], dev.pget(OUT_PIN_R, i, 1)[0]
        if pin_r != 0xFF:   # 0xFF would mean reset to default, not the current value
            try_set(f"OUTPUT.PIN_R[{i}] = {pin_r}", OUT_PIN_R, bytes([pin_r]), i)
        # The left pin's SET recomputes the right pin; only when it is already the partner is that a no-op.
        if pin_l != 0xFF and pin_r == pin_l ^ 1:
            try_set(f"OUTPUT.PIN[{i}] = {pin_l}", OUT_PIN, bytes([pin_l]), i)
        else:
            res[f"OUTPUT.PIN[{i}]"] = (f"skipped: right pin {pin_r} is not the partner of {pin_l}", True)
        now = (dev.pget(OUT_PIN, i, 1)[0], dev.pget(OUT_PIN_R, i, 1)[0])
        same(f"OUTPUT.PIN, PIN_R[{i}] read back", now == (pin_l, pin_r), now)
    if (ADAT_TX_PIN & 0xFF) in have:
        cur = dev.pget(ADAT_TX_PIN, 0, 1)[0]
        if cur != 0xFF:
            try_set(f"OUTPUT.ADAT_TX_PIN = {cur}", ADAT_TX_PIN, bytes([cur]), 0)
            now = dev.pget(ADAT_TX_PIN, 0, 1)[0]
            same("OUTPUT.ADAT_TX_PIN read back", now == cur, now)
    if (DAC_MUTE_CONFIG & 0xFF) in have:
        before = dev.pget(DAC_MUTE_CONFIG, 0, 16)
        # Even the stored value queues a flash write and a restart; a zero hold is refused before that.
        try_set("OUTPUT.DAC_MUTE_CONFIG, hold 0 ms", DAC_MUTE_CONFIG,
                struct.pack("<BBBBHH8x", 1, 0, 0xFF, 0, 0, 0), 0, want="VC_ERR_VALUE")
        now = dev.pget(DAC_MUTE_CONFIG, 0, 16)
        same("OUTPUT.DAC_MUTE_CONFIG read back", now == before, now.hex())
    return res


def cmd_wired(a):
    """Every SET the registry marks WIRED_ONLY, USB_ONLY or SET_USB_ONLY, and not SET_UDP, must be BLOCKED over UDP. Each
    is sent with a payload one byte longer than allowed, so a missing block could only fail the length.
    Then the output pin SETs, allowed over the air, must get past the gate (check_air_pin_sets)."""
    reg = json.loads((Path(__file__).resolve().parents[2] / "Documentation/protocol/dspi_commands.json").read_text())
    dev = udp_dev(a)
    present = dev.paged_commands()
    res = {}
    for pg in reg["pages"]:
        for c in pg["commands"]:
            if not c["set"] or "SET_UDP" in c["flags"] or not set(c["flags"]) & {"WIRED_ONLY", "USB_ONLY", "SET_USB_ONLY"}:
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
    air = check_air_pin_sets(dev, present)
    for k, (v, ok) in air.items():
        print(f"  {k:40s} {v}{'' if ok else '  FAIL'}")
    air_bad = [k for k, (_v, ok) in air.items() if not ok]
    print(f"output pin SETs over UDP: {len(air)} checks, {len(air) - len(air_bad)} passed "
          "(current values; DAC_MUTE_CONFIG must reach its handler and be refused there)")
    return 1 if bad or air_bad else 0


def _f32(b):
    return struct.unpack("<f", b)[0]


TRANSIENT = (0x01, 0x04, 0x17)   # transport busy, bulk locked, VC_ERR_BUSY: not saved for dedupe, a retry runs


def soak_account(lk, d, others):
    """Duplicate SET executions from the device counters and the link's own records, HELLO and BYE included.
    Exact when no request or reply was lost on the network; a loss can only push the result below 0."""
    sent = sum(lk.sent_by.values())
    replies = sum(lk.replies_by.values())
    ours = d["datagrams"] - d["discovers"] - others      # less other hosts' DISCOVERs and refused requests
    lost_req = sent - ours
    lost_rep = ours - d["tx_lost"] - replies             # every datagram of ours that arrives is answered once
    get_sends = lk.sent_by.get(UDP_GET, 0)
    get_busy = sum(n for (k, st), n in lk.replies_by.items() if k == UDP_GET and st in TRANSIENT)
    set_ran = sum(n for (k, st), n in lk.calls_by.items() if k == UDP_SET and st is not None and st not in TRANSIENT)
    # Device SET runs = dispatches - GET dispatches; each SET request runs once, plus its transient runs.
    dup = d["dispatched"] - get_sends - set_ran - (d["busy"] - get_busy)
    return dup, lost_req, lost_rep


def cmd_soak(a):
    """Random SET then GET pairs on limiter threshold and release of outputs 1-3 (no audio effect while
    those limiters are off), plus random GETs, with a share of replies ignored by the client."""
    usbdev = usb()
    rng = random.Random(a.seed)
    outs = [1, 2, 3]
    saved = {(cid, o): usbdev.pget(cid, o, 4) for cid in (LIM_THRESHOLD, LIM_RELEASE) for o in outs}
    s0, h0 = ctrl_status(usbdev), ctrl_holder(usbdev)   # before HELLO: every datagram of this run is counted
    lk = link(a, keep=True, drop_reply=a.drop, rng=rng)
    dev = udp_dev(a, lk)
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
        lk.drop_reply = 0.0
        try:
            lk.bye()
        except Timeout:
            pass
        for (cid, o), v in saved.items():
            usbdev.pset(cid, v, o)
    s1, h1 = ctrl_status(usbdev), ctrl_holder(usbdev)
    d = {k: (s1[k] - s0[k]) & 0xFFFF for k in COUNTERS[:11]}
    others = (h1["in_use"] - h0["in_use"]) & 0xFFFF
    rt = sorted(lk.rtts)
    print(f"soak n={a.n} in {el:.1f} s: SET {sets} GET {gets}, mismatches {mismatches}, errors {errors}, "
          f"busy retries {dev.busy_retries}")
    print(f"client: datagrams {lk.sent} ({', '.join(f'0x{k:02X}: {n}' for k, n in sorted(lk.sent_by.items()))}), "
          f"resends {lk.resent}, replies ignored {lk.dropped}")
    print(f"device: datagrams {d['datagrams']}, dispatched {d['dispatched']}, deduplicated {d['dedupe']}, "
          f"busy {d['busy']}, replies lost {d['tx_lost']}, worst dispatch {s1['worst_us']} us "
          f"(cmd 0x{s1['worst_id']:04X})")
    dup, lost_req, lost_rep = soak_account(lk, d, others)
    exact = lost_req == 0 and lost_rep == 0
    print(f"duplicate SET executions: {dup} ({'exact' if exact else 'not exact'}: request datagrams lost "
          f"{lost_req}, replies lost {lost_rep}; other clients refused {others}, DISCOVERs {d['discovers']})")
    if rt:
        print(f"RTT ms: median {1000 * statistics.median(rt):.2f}, p99 {1000 * rt[int(0.99 * (len(rt) - 1))]:.2f}, "
              f"max {1000 * rt[-1]:.2f} (n={len(rt)}; retried requests include their waits)")
    for e in errs[:10]:
        print("  ", e)
    why = []
    if mismatches:
        why.append(f"{mismatches} read-back mismatches")
    if errors:
        why.append(f"{errors} errors")
    if dup > 0:
        why.append(f"{dup} duplicate SET executions")
    elif dup < 0 and (exact or -dup > max(lost_req, 0) + max(lost_rep, 0)):
        why.append(f"accounting off by {dup} with no network loss to explain it")
    print("soak: PASS" if not why else "soak: FAIL (" + "; ".join(why) + ")")
    return 0 if not why else 1


def cmd_bulk(a):
    usbdev = usb()
    dev = udp_dev(a)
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
    dev.pset("STORE.ALL_PARAMS", device_blob(via_udp))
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


# Notify event names by ID (notification_protocol_v2_spec.md section 3.3).
EVENTS = {0x02: "PARAM_CHANGED", 0x03: "BULK_INVALIDATED", 0x04: "PRESET_LOADED", 0x05: "INPUT_FORMAT",
          0x07: "SIGGEN_STATE", 0x08: "ADAT_STATE", 0x09: "I2S_SLAVE_STATE", 0x0A: "CS_IR_LEARN",
          0x0B: "ADAT_INPUT_STATE", 0x0C: "CS_AUX", 0x0D: "RTA_CONFIG", 0x0E: "SPDIF_FORMAT",
          0x0F: "INPUT_SOURCE_NAME", 0x10: "DEVICE_NAME", 0x11: "PIN_MAP_CHANGED", 0x12: "RADIO",
          0x13: "BT_STATE", 0x14: "BT_NOW_PLAYING"}
BT_PLAY = ("no phone", "stopped", "paused", "playing")


def describe_note(p):
    """One notify packet as a line; the Bluetooth events decoded field by field."""
    if len(p) < 4:
        return f"short packet {p.hex()}"
    head = f"seq {p[3]:3d} {EVENTS.get(p[1], f'event 0x{p[1]:02X}')}"
    if p[1] == 0x13 and len(p) >= 8:
        link = [n for b, n in ((1, "connected"), (2, "streaming"), (4, "avrcp"), (8, "return armed")) if p[4] & b]
        moved = [n for b, n in ((1, "auto switch to Bluetooth"), (2, "returned")) if p[6] & b]
        ret = "none" if p[7] == 0xFF else str(p[7])
        play = BT_PLAY[p[5]] if p[5] < len(BT_PLAY) else str(p[5])
        return (f"{head}: link [{', '.join(link) or 'down'}] play {play} moved [{', '.join(moved) or '-'}] "
                f"return input {ret}")
    if p[1] == 0x14 and len(p) >= 8:
        return f"{head}: text change count {p[4]} (GET RADIO.BT_NOW_PLAYING)"
    if p[1] == 0x12 and len(p) >= 8:
        return f"{head}: subsystem {p[4]} state {p[5]} reason {p[6]}"
    return f"{head}: {p[4:].hex()}"


def cmd_listen(a):
    """Hold control and print every notification as it arrives, until Ctrl-C or --secs."""
    lk = link(a)
    t0 = last = time.monotonic()
    print("listening; Ctrl-C to stop")
    try:
        while not a.secs or time.monotonic() - t0 < a.secs:
            if time.monotonic() - last > 3.0:   # the holder lapses after 10 s without a request
                lk.hello()
                last = time.monotonic()
            lk._recv(-1, time.monotonic() + 0.2)
            for t, p in lk.notes:
                print(f"{t - t0:9.3f} s  {describe_note(p)}", flush=True)
            lk.notes.clear()
    except KeyboardInterrupt:
        pass
    return 0


def cmd_duel(a):
    """Two clients from one process on two sockets: claim, IN_USE with the holder's name, take, the
    control-taken notice, BYE and reclaim, lapse, and takeovers in the middle of chunked bulk transfers.
    Works in token and open mode. Needs USB for the holder status and the bulk consistency check."""
    usbdev = usb()
    tok = read_token(a.token_file)
    mode = "open" if ctrl_config(usbdev)["flags"] & 8 else "token"
    A = UdpLink(a.host, tok, a.port, client_id=secrets.token_bytes(8), name="duel A")
    B = UdpLink(a.host, tok, a.port, client_id=secrets.token_bytes(8), name="duel B")
    res = []

    def check(cond, what):
        res.append(bool(cond))
        print("  ok  " if cond else "  FAIL", what, flush=True)

    def probe(lk):   # SYS.PLATFORM GET status
        return lk.request(UDP_GET, 0x20, 0, 0x0100, 7)[1]

    def wait_taken(lk, secs=1.0):
        deadline = time.monotonic() + secs
        while not lk.taken and time.monotonic() < deadline:
            lk._recv(-1, min(deadline, time.monotonic() + 0.05))
        return lk.taken[-1][1] if lk.taken else None

    h = ctrl_holder(usbdev)
    if h["held"]:
        if not a.take:
            sys.exit(f"control is held by {h['name'] or 'an anonymous client'}: free it, or pass --take")
        A.hello(take=True)
        A.bye()
    print(f"duel in {mode} mode")
    h0, s0 = ctrl_holder(usbdev), ctrl_status(usbdev)
    lim = usbdev.pget(LIM_THRESHOLD, 1, 4)

    check(A.hello() == 0 and ctrl_holder(usbdev)["name"] == "duel A", "A claims")
    d0 = ctrl_status(usbdev)["dispatched"]
    st_get = probe(B)
    st_set = B.request(UDP_SET, LIM_THRESHOLD & 0xFF, 1, LIM_THRESHOLD & 0xFF00, 4, lim)[1]
    st_hello = B.hello()
    check(st_get == UDP_IN_USE and st_set == UDP_IN_USE, "B's GET and SET: IN_USE")
    check(st_hello == UDP_IN_USE and B.holder == "duel A", "B's HELLO: IN_USE, in use by duel A")
    check(ctrl_status(usbdev)["dispatched"] == d0, "nothing of B's ran")
    check(B.hello(take=True) == 0 and ctrl_holder(usbdev)["name"] == "duel B", "B takes control")
    check(wait_taken(A) == "duel B", "A receives the control-taken notice naming duel B")
    check(probe(A) == UDP_IN_USE, "A's GET afterwards: IN_USE")
    check(A.hello() == UDP_IN_USE and A.holder == "duel B", "A's HELLO: IN_USE, in use by duel B")
    check(probe(B) == 0, "B is served")
    check(B.bye() == 0 and not ctrl_holder(usbdev)["held"], "B says BYE: control free")
    check(A.hello() == 0 and ctrl_holder(usbdev)["name"] == "duel A", "A reclaims without a prompt")
    t = time.monotonic()
    gone = None
    while time.monotonic() - t < 14:
        if not ctrl_holder(usbdev)["held"]:
            gone = time.monotonic() - t
            break
        time.sleep(0.1)
    check(gone and 9.5 < gone < 10.8, f"A's control lapses after silence ({gone and round(gone, 2)} s)")
    check(B.hello() == 0, "B claims after the lapse")
    B.bye()

    # Bulk: a takeover mid-transfer discards the transfer; the new holder cannot continue it.
    n = len(usbdev.pget("STORE.ALL_PARAMS", length=8192))
    before = usbdev.pget("STORE.ALL_PARAMS", length=n)
    devA = UdpDspiDevice(a.host, tok, a.port, link=A)
    devB = UdpDspiDevice(a.host, tok, a.port, link=B)

    def chunk_status(dev, is_get, off, data_or_len):
        try:
            dev._chunk(is_get, off, data_or_len)
            return 0
        except UdpStall as e:
            return e.status

    A.hello()
    check(chunk_status(devA, True, 0, 512) == 0 and chunk_status(devA, True, 512, 512) == 0, "A reads two chunks")
    B.hello(take=True)
    check(chunk_status(devA, True, 1024, 512) == UDP_IN_USE, "A's next chunk after B takes: IN_USE")
    check(chunk_status(devB, True, 1024, 512) == VC_ERR_STATE, "B cannot continue A's read")
    via_b = devB.pget("STORE.ALL_PARAMS", length=n)
    check(via_b == before, "B's own full read matches USB")
    A.hello(take=True)
    check(chunk_status(devA, False, 0, before[:512]) == 0, "A writes chunk 0 of a SET")
    B.hello(take=True)
    check(chunk_status(devB, False, 512, before[512:1024]) == VC_ERR_STATE, "B cannot continue A's write")
    check(chunk_status(devA, False, 512, before[512:1024]) == UDP_IN_USE, "A's next chunk: IN_USE")
    B.bye()
    time.sleep(0.6)
    usbdev.wait_ready()
    check(usbdev.pget("STORE.ALL_PARAMS", length=n) == before, "device state unchanged")
    h1 = ctrl_holder(usbdev)
    d = {k: (h1[k] - h0[k]) & 0xFFFF for k in HOLDER_COUNTERS}
    check(not h1["held"] and not h1["notice_owed"], "control free, no notice owed")
    check(d["takeovers"] == 4 and d["taken_sent"] == 4, f"4 takeovers, 4 notices sent ({d})")
    check(d["in_use"] >= 7 and d["releases"] >= 3 and d["lapses"] >= 1, "IN_USE, release and lapse counters moved")
    A.close()
    B.close()
    print(f"duel ({mode} mode): {sum(res)} of {len(res)} passed")
    return 0 if all(res) else 1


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


def _pct(xs, q):
    """Nearest-rank percentile of a non-empty list."""
    xs = sorted(xs)
    return xs[min(len(xs) - 1, max(0, int(round(q / 100 * len(xs) + 0.5)) - 1))]


def _spread(name, xs):
    if not xs:
        return f"{name}: none"
    return (f"{name} ms: p50 {_pct(xs, 50):.1f}  p90 {_pct(xs, 90):.1f}  p99 {_pct(xs, 99):.1f}  "
            f"max {max(xs):.1f}  (n {len(xs)})")


def telem_sections(d):
    """[(section id, payload)] of one push, or None when the lengths do not add up."""
    if len(d) < TELEM_HDR or struct.unpack_from("<H", d, 4)[0] != len(d) - TELEM_HDR:
        return None
    out, o = [], TELEM_HDR
    while o < len(d):
        if o + 3 > len(d):
            return None
        sid, n = d[o], struct.unpack_from("<H", d, o + 1)[0]
        if o + 3 + n > len(d):
            return None
        out.append((sid, d[o + 3:o + 3 + n]))
        o += 3 + n
    return out


def telem_state(lk):
    _t, st, d = lk.request(UDP_GET, TELEMETRY & 0xFF, 0, TELEMETRY & 0xFF00, 24)
    if st != 0 or len(d) < 24:
        return None
    v = struct.unpack("<BBHHHHBBHHHHHH", d[:24])
    keys = ("flags end interval mask rta_mask slow_mask slow_div epoch seq sent skipped cut worst_us last_us").split()
    return dict(zip(keys, v))


def telem_mask(names):
    by = {v[0]: k for k, v in TELEM_SECTIONS.items()}
    m = 0
    for n in filter(None, names.split(",")):
        if n not in by:
            sys.exit(f"unknown section {n}; one of {', '.join(by)}")
        m |= 1 << by[n]
    return m


def run_push(a, lk):
    mask, slow = telem_mask(a.sections), telem_mask(a.slow)
    payload = struct.pack("<HHHHBB", a.interval, mask, a.rta_mask, slow, a.slow_div, 0)
    _t, st, _d = lk.request(UDP_SET, TELEMETRY & 0xFF, 0, TELEMETRY & 0xFF00, len(payload), payload)
    if st != 0:
        sys.exit(f"subscribe refused: status 0x{st:02X}")
    lk.telem.clear()
    t0 = time.monotonic()
    end, keep = t0 + a.secs, t0 + a.keepalive
    while time.monotonic() < end:
        if time.monotonic() >= keep:   # pushes are not requests: re-send the SET before the 10 s lapse
            lk.request(UDP_SET, TELEMETRY & 0xFF, 0, TELEMETRY & 0xFF00, len(payload), payload)
            keep = time.monotonic() + a.keepalive
        lk._recv(-1, min(end, keep))
    # Only this subscription's epoch: anything else is a late datagram of an earlier one.
    state = telem_state(lk)
    epoch = state["epoch"] if state else None
    stale = sum(1 for _t, d in lk.telem if len(d) >= TELEM_HDR and d[12] != epoch)
    got = [(t, d) for t, d in lk.telem if len(d) >= TELEM_HDR and d[12] == epoch]
    lk.request(UDP_SET, TELEMETRY & 0xFF, 0, TELEMETRY & 0xFF00, 10, bytes(10))   # unsubscribe
    secs = time.monotonic() - t0
    # Loss from sequence gaps; a step back or a repeat is counted as reordered, not lost.
    expected, reordered, prev = 0, 0, None
    for _t, d in got:
        seq = struct.unpack_from("<H", d, 2)[0]
        if prev is None:
            expected = 1
        else:
            step = (seq - prev) & 0xFFFF
            if step == 0 or step >= 0x8000:
                reordered += 1
                continue
            expected += step
        prev = seq
    lost = expected - (len(got) - reordered)
    firsts = [(t, d) for t, d in got if d[10] == 0]
    gaps = [(b[0] - a_[0]) * 1000 for a_, b in zip(firsts, firsts[1:])]
    dev_gaps = [((struct.unpack_from("<I", b[1], 6)[0] - struct.unpack_from("<I", a_[1], 6)[0]) & 0xFFFFFFFF) / 1000
                for a_, b in zip(firsts, firsts[1:])]
    seen, bad, nbytes = {}, 0, 0
    for _t, d in got:
        nbytes += len(d)
        secs_ = telem_sections(d)
        if secs_ is None:
            bad += 1
            continue
        for sid, pl in secs_:
            seen.setdefault(sid, []).append(len(pl))
    two = sum(1 for _t, d in got if d[11] == 2) // 2
    print(f"push: {len(got)} datagrams in {secs:.1f} s ({len(got) / secs:.1f}/s, {len(firsts)} refreshes, "
          f"{two} in two parts), {nbytes / secs / 1000:.1f} kB/s, malformed {bad}")
    print(f"  epoch {epoch}: loss {lost} of {expected} ({100 * lost / expected if expected else 0:.2f} %), "
          f"reordered {reordered}, other epochs {stale}")
    print("  " + _spread("refresh inter-arrival (host)", gaps))
    print("  " + _spread("refresh spacing (device clock)", dev_gaps))
    for sid in sorted(seen):
        name = TELEM_SECTIONS.get(sid, (f"id{sid}",))[0]
        ls = seen[sid]
        print(f"  section {sid} {name:10s} {len(ls):6d} seen, {min(ls)} to {max(ls)} B")
    if state:
        print(f"  device: epoch {state['epoch']}, interval {state['interval']} ms, mask 0x{state['mask']:03X}, sent {state['sent']}, "
              f"skipped {state['skipped']}, cut {state['cut']}, build us worst {state['worst_us']} last "
              f"{state['last_us']}")
    return {"rate": len(got) / secs, "lost": lost, "expected": expected, "gaps": gaps, "datagrams_out": lk.sent}


def run_poll(a, lk, nch):
    """The DSPi Console pattern over Wi-Fi before push: per tick MEAS.LEVELS and one MEAS.RTA_BANDS per channel,
    MEAS.RTA_STATUS every 0.5 s; one send per request, a lost reply is not resent (Console's poll delivery)."""
    chans = [c for c in range(16) if a.rta_mask >> c & 1]
    one = (a.poll_timeout,)
    t0 = time.monotonic()
    end, nxt, status_at = t0 + a.secs, t0, t0
    reqs = lost = ticks = 0
    tick_ms, level_at = [], []
    while time.monotonic() < end:
        now = time.monotonic()
        if now < nxt:
            time.sleep(nxt - now)
        nxt += a.poll_interval / 1000
        ts = time.monotonic()
        plan = [(0x10, 0, 2 * nch + 7)] + [(0x23, c, 82) for c in chans]
        if ts >= status_at:
            plan.append((0x25, 0, 24))
            status_at = ts + 0.5
        for breq, wv, n in plan:
            reqs += 1
            try:
                _t, st, _d = lk.request(UDP_GET, breq, wv, 0x0900, n, retries=one)
                if breq == 0x10 and st == 0:
                    level_at.append(time.monotonic())
            except Timeout:
                lost += 1
        ticks += 1
        tick_ms.append((time.monotonic() - ts) * 1000)
    secs = time.monotonic() - t0
    gaps = [(b - a_) * 1000 for a_, b in zip(level_at, level_at[1:])]
    print(f"poll: {ticks} ticks in {secs:.1f} s, {reqs} requests ({2 * reqs / secs:.1f} datagrams/s both ways), "
          f"lost {lost} ({100 * lost / reqs if reqs else 0:.2f} %)")
    print("  " + _spread("tick duration", tick_ms))
    print("  " + _spread("LEVELS inter-arrival (host)", gaps))
    return {"rate": len(level_at) / secs, "lost": lost, "expected": reqs, "gaps": gaps}


def cmd_telemetry(a):
    """Claims control, then push (subscribe, receive, unsubscribe), the old polling pattern, or both in turn."""
    lk = link(a)
    _t, st, d = lk.request(UDP_GET, 0x10, 0, 0x0900, 256)
    if st != 0:
        sys.exit(f"MEAS.LEVELS refused: status 0x{st:02X}")
    nch = (len(d) - 7) // 2
    print(f"{nch} metered channels; RTA channels 0x{a.rta_mask:04X}; {a.secs:.0f} s per mode")
    res = {}
    if a.mode in ("poll", "both"):
        res["poll"] = run_poll(a, lk, nch)
    if a.mode in ("push", "both"):
        res["push"] = run_push(a, lk)
    if len(res) == 2:
        p, q = res["poll"], res["push"]
        print(f"compare: display updates/s poll {p['rate']:.1f} push {q['rate']:.1f}; "
              f"p99 gap poll {_pct(p['gaps'], 99) if p['gaps'] else 0:.1f} ms push "
              f"{_pct(q['gaps'], 99) if q['gaps'] else 0:.1f} ms")
    return 0


def free_output_pins(dev, out):
    """Free GPIOs for pin output `out` from OUTPUT.PIN_AVAIL: status, flags, groups, roles, generation,
    then a valid and a free u64 mask."""
    r = dev.pget(OUT_PIN_AVAIL, out, 24)
    free = struct.unpack_from("<Q", r, 16)[0]
    return [g for g in range(64) if free >> g & 1 and g not in RADIO_GPIOS]


def cmd_pinmove(a):
    """Bench: move one output pin over UDP to a free GPIO and back. Checks each reply arrives (resends are
    reported), control stays with this client, Wi-Fi stays joined and the pin reads back over UDP and USB.
    The original pins are restored over USB at the end whatever happened. Moving restarts the outputs."""
    from tools.radio.wifi_setup import ST_JOINED, get_wifi
    usbdev = usb()
    lk = link(a)
    dev = udp_dev(a, lk)
    out = a.out
    orig = (usbdev.pget(OUT_PIN, out, 1)[0], usbdev.pget(OUT_PIN_R, out, 1)[0])
    if usbdev.pget(OUT_TYPE, out, 1)[0] == OUTPUT_TYPE_PWM:
        sys.exit(f"output {out} runs PWM: its pin pair moves together, pick a slot that is not PWM")
    if orig[1] != orig[0] ^ 1:
        sys.exit(f"output {out}: right pin {orig[1]} is not the partner of {orig[0]}, so moving the left pin "
                 "back would not restore it exactly")
    free = free_output_pins(dev, out)
    target = a.pin if a.pin is not None else next((g for g in free if g != orig[0]), None)
    if target is None or target not in free or target == orig[0]:
        sys.exit(f"no usable target pin (free: {free}); pass --pin with one of them")
    w0, h0, s0 = get_wifi(usbdev), ctrl_holder(usbdev), ctrl_status(usbdev)
    if w0["state"] != ST_JOINED:
        sys.exit("Wi-Fi is not joined")
    me = client_id(a).hex()
    res = []

    def check(cond, what):
        res.append(bool(cond))
        print("  ok  " if cond else "  FAIL", what, flush=True)

    def move(pin, label):
        sent = lk.resent
        t = time.monotonic()
        try:
            dev.pset(OUT_PIN, bytes([pin]), out)
            ok, why = True, "OK"
        except (PagedStall, Timeout) as e:
            ok, why = False, str(e)[:80]
        ms = 1000 * (time.monotonic() - t)
        check(ok, f"{label}: reply {why} in {ms:.1f} ms after {lk.resent - sent} resends")
        # Requests through the settle keep the holder alive and show the radio still answers.
        t_end = time.monotonic() + a.settle
        while time.monotonic() < t_end:
            dev.pget(OUT_PIN, out, 1)
            time.sleep(0.2)
        check(dev.pget(OUT_PIN, out, 1)[0] == pin and usbdev.pget(OUT_PIN, out, 1)[0] == pin,
              f"{label}: pin {pin} reads back over UDP and USB")
        h, w = ctrl_holder(usbdev), get_wifi(usbdev)
        check(h["held"] and h["id"] == me, f"{label}: control still held by this client")
        check(w["state"] == ST_JOINED and w["losses"] == w0["losses"] and w["joins"] == w0["joins"],
              f"{label}: Wi-Fi joined, no loss or rejoin")

    print(f"output {out}: pins {orig[0]}/{orig[1]}, moving to {target} and back")
    try:
        move(target, f"to GPIO {target}")
        move(orig[0], f"back to GPIO {orig[0]}")
        check(usbdev.pget(OUT_PIN_R, out, 1)[0] == orig[1], f"right pin {orig[1]} restored")
    finally:
        now = (usbdev.pget(OUT_PIN, out, 1)[0], usbdev.pget(OUT_PIN_R, out, 1)[0])
        if now != orig:
            print(f"restoring pins {orig[0]}/{orig[1]} over USB (found {now[0]}/{now[1]})")
            if now[0] != orig[0]:
                usbdev.pset(OUT_PIN, bytes([orig[0]]), out)
            if usbdev.pget(OUT_PIN_R, out, 1)[0] != orig[1]:
                usbdev.pset(OUT_PIN_R, bytes([orig[1]]), out)
            res.append(False)
    h1, s1 = ctrl_holder(usbdev), ctrl_status(usbdev)
    d = {k: (h1[k] - h0[k]) & 0xFFFF for k in ("lapses", "takeovers")}
    check(d["lapses"] == 0 and d["takeovers"] == 0, f"no lapse or takeover ({d})")
    print(f"device: dedupe answers {(s1['dedupe'] - s0['dedupe']) & 0xFFFF}, replies lost "
          f"{(s1['tx_lost'] - s0['tx_lost']) & 0xFFFF}, worst dispatch {s1['worst_us']} us")
    print(f"pinmove: {sum(res)} of {len(res)} passed")
    return 0 if all(res) else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--host", help="device address; found with DISCOVER when omitted")
    ap.add_argument("--port", type=int, default=UDP_PORT_DEFAULT)
    ap.add_argument("--token-file", default=os.path.expanduser("~/.dspi_udp_token"),
                    help="the provisioned token; when the file is missing a zero token is sent (open mode)")
    ap.add_argument("--id", help="client ID, 16 hex digits; default: the persistent one in --id-file")
    ap.add_argument("--id-file", default=os.path.expanduser("~/.dspi_udp_client_id"))
    ap.add_argument("--name", default="udp_ctrl", help="display name other clients see (24 bytes UTF-8)")
    ap.add_argument("--take", action="store_true", help="take control if another client holds it")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("discover")
    p.add_argument("--wait", type=float, default=1.0)
    p = sub.add_parser("provision", help="over USB: new random token into --token-file, then enable UDP")
    p.add_argument("--cfg-port", type=int, default=0, help="stored port, 0 for the default")
    p.add_argument("--open", action="store_true", help="also switch open mode on (no token check)")
    p = sub.add_parser("open", help="over USB: open mode on or off (other bits and the port kept)")
    p.add_argument("state", choices=("on", "off"))
    sub.add_parser("disable", help="over USB: switch UDP control off (token and port kept)")
    sub.add_parser("status", help="over USB: RADIO.CTRL_CONFIG, CTRL_STATUS and CTRL_HOLDER")
    sub.add_parser("hello", help="claim control with --id and --name (--take to take it) and keep it")
    p = sub.add_parser("take", help="take control and keep it for --hold seconds")
    p.add_argument("--hold", type=float, default=0.0)
    sub.add_parser("bye", help="reclaim with this ID, then release control")
    sub.add_parser("duel", help="two-client self-check of the one-controller rules (needs USB)")
    p = sub.add_parser("get")
    p.add_argument("command")
    p.add_argument("--addr", type=int, default=0)
    p.add_argument("--len", type=int, default=256)
    p = sub.add_parser("badtoken")
    p.add_argument("--n", type=int, default=20)
    sub.add_parser("wired", help="wired-only SETs blocked over UDP, output pin SETs let through (no change)")
    p = sub.add_parser("pinmove", help="bench: move an output pin over UDP to a free GPIO and back (restarts "
                                       "the outputs; needs USB; a free GPIO may still be wired on the bench)")
    p.add_argument("--out", type=int, default=0, help="pin output index")
    p.add_argument("--pin", type=int, help="target GPIO; default the lowest free one")
    p.add_argument("--settle", type=float, default=1.0, help="seconds after each move before checking")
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
    p = sub.add_parser("listen", help="hold control and print every notification, Bluetooth events decoded")
    p.add_argument("--secs", type=float, default=0.0, help="stop after this many seconds (0: until Ctrl-C)")
    p = sub.add_parser("telemetry", help="subscribe to telemetry push and measure it, or run the old polling "
                                         "pattern for comparison")
    p.add_argument("--mode", choices=("push", "poll", "both"), default="push")
    p.add_argument("--secs", type=float, default=30.0, help="seconds per mode")
    p.add_argument("--interval", type=int, default=60, help="push interval ms (device clamps to 33..5000)")
    p.add_argument("--sections", default="levels,rta_bands,rta_status",
                   help="comma list: " + ",".join(v[0] for v in TELEM_SECTIONS.values()))
    p.add_argument("--slow", default="rta_status", help="sections sent only every --slow-div-th push")
    p.add_argument("--slow-div", type=int, default=8)
    p.add_argument("--rta-mask", type=lambda x: int(x, 0), default=0x0003, help="RTA channels, bit per channel")
    p.add_argument("--keepalive", type=float, default=3.0, help="seconds between SET re-sends (holder lapse 10 s)")
    p.add_argument("--poll-interval", type=int, default=60, help="poll mode tick ms (Console: 60)")
    p.add_argument("--poll-timeout", type=float, default=0.15, help="poll mode wait for one reply, s")
    a = ap.parse_args()
    if a.host is None and a.cmd != "discover":
        found = discover(port=a.port)
        if not found:
            sys.exit("no device answered DISCOVER: pass --host")
        a.host = found[0][0]
    try:
        return globals()["cmd_" + a.cmd](a)
    finally:
        for lk in _LINKS:
            try:
                lk.bye()
            except (Timeout, OSError):
                pass


if __name__ == "__main__":
    sys.exit(main())
