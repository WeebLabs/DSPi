#!/usr/bin/env python3
"""BLE control transport tool for radio builds: switch BLE control on or off over USB, read its status, and
talk to the device over Bluetooth LE with the same messages as UDP (discover, hello, get, soak, listen).
Needs bleak (pip install bleak), not installed by this repo. Run from the repo root with
/Users/weeblabs/venv/bin/python. Wire contract: current_architecture.md, "BLE control transport (Phase 8)".
"""
from __future__ import annotations

import argparse
import asyncio
import os
import queue
import socket
import statistics
import struct
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.dspi_test.device import (UDP_DISCOVER, UDP_GET, UDP_IN_USE, DspiDevice,  # noqa: E402
                                    PagedStall, Timeout, UdpDspiDevice, UdpLink, udp_name)

SVC_UUID = "dcdd934e-90a2-4b1b-acfe-65cb2a3eb724"
CMD_UUID = "dcdd934f-90a2-4b1b-acfe-65cb2a3eb724"   # write / write without response: requests
RPL_UUID = "dcdd9350-90a2-4b1b-acfe-65cb2a3eb724"   # notify: replies, notifications, telemetry
FRAG_FIRST, FRAG_LAST, FRAG_INDEX = 0x80, 0x40, 0x3F
MSG_MAX = 276                       # largest message either way; GET replies are cut to 268 B of data
BLE_CHUNK = 256                     # STORE.ALL_PARAMS_CHUNK size that fits one message
BLE_RETRY_S = (1.0, 2.0, 3.0)       # the link layer retransmits; a resend covers a dropped request

CTRL_CONFIG, BLE_STATUS = 0x0D40, 0x0D48
CTRL_UDP, CTRL_BLE, CTRL_OPEN = 0x01, 0x02, 0x04
BLE_FLAGS = ("on", "host", "advertising", "connected", "notify", "address", "holder", "adv_halted")
BLE_COUNTERS = ("conns disconnects rejects att_in att_err msg_in msg_out frag_drop preempt rsp_drop notify_off "
                "adv_err smp").split()


def _need_bleak():
    try:
        import bleak  # noqa: F401
    except ImportError:
        sys.exit("bleak is not installed: pip install bleak")


class _BleSock:
    """Stands in for UdpLink's socket: sendto writes one message as fragments, recvfrom takes the next
    reassembled message. A bleak client runs on its own event loop thread."""

    def __init__(self, address: str | None, name: str | None, scan_s: float):
        _need_bleak()
        self.rx = queue.Queue()
        self.timeout = None
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self.loop.run_forever, daemon=True)
        self.thread.start()
        self.buf, self.next_idx, self.seg, self.idx = None, 0, 19, 0
        self.lost = False
        self.client = self._run(self._connect(address, name, scan_s), scan_s + 20)

    def _run(self, coro, timeout=10.0):
        return asyncio.run_coroutine_threadsafe(coro, self.loop).result(timeout)

    async def _connect(self, address, name, scan_s):
        from bleak import BleakClient, BleakScanner
        if address:
            dev = await BleakScanner.find_device_by_address(address, timeout=scan_s)
        else:
            dev = await BleakScanner.find_device_by_filter(
                lambda d, ad: SVC_UUID in [u.lower() for u in ad.service_uuids] and
                (not name or (ad.local_name or d.name or "") == name), timeout=scan_s)
        if dev is None:
            raise Timeout("no DSPi advertising the control service" + (f" at {address}" if address else ""))
        c = BleakClient(dev, disconnected_callback=self._on_lost)
        await c.connect()
        await c.start_notify(RPL_UUID, self._on_note)
        ch = c.services.get_characteristic(CMD_UUID)
        room = getattr(ch, "max_write_without_response_size", 0) or (getattr(c, "mtu_size", 23) - 3)
        self.seg = max(19, min(room, 244)) - 1
        return c

    def _on_lost(self, _c):
        self.lost = True
        self.rx.put(None)

    def _check(self):
        # The device itself drops a central that hands it no request for 30 s (ble_control_spec.md 4.4).
        if self.lost:
            raise OSError("BLE link lost")

    def _on_note(self, _sender, data: bytearray):
        if not data:
            return
        h = data[0]
        if h & FRAG_FIRST:
            self.buf, self.next_idx = bytearray(), 0
        if self.buf is None or (h & FRAG_INDEX) != self.next_idx:
            self.buf = None    # a lost fragment loses the message; the request is resent
            return
        self.buf += data[1:]
        self.next_idx = (self.next_idx + 1) & FRAG_INDEX
        if h & FRAG_LAST:
            self.rx.put(bytes(self.buf))
            self.buf = None

    async def _write(self, msg: bytes):
        n = max(1, (len(msg) + self.seg - 1) // self.seg)
        for i in range(n):
            part = msg[i * self.seg:(i + 1) * self.seg]
            h = (FRAG_FIRST if i == 0 else 0) | (FRAG_LAST if i == n - 1 else 0) | (i & FRAG_INDEX)
            await self.client.write_gatt_char(CMD_UUID, bytes([h]) + part, response=False)

    def sendto(self, d, _addr=None):
        if len(d) > MSG_MAX:
            raise ValueError(f"a BLE message is at most {MSG_MAX} bytes ({len(d)})")
        self._check()
        self._run(self._write(bytes(d)))

    def settimeout(self, t):
        self.timeout = t

    def recvfrom(self, _n=0):
        self._check()
        try:
            d = self.rx.get(timeout=self.timeout)
        except queue.Empty:
            raise socket.timeout() from None
        self._check()
        return d, ("ble", 0)

    def close(self):
        try:
            self._run(self.client.disconnect(), 5.0)
        except Exception:  # noqa: BLE001
            pass
        self.loop.call_soon_threadsafe(self.loop.stop)


class BleLink(UdpLink):
    """UdpLink over the BLE control service: same framing, token, HELLO and holder rules."""

    def __init__(self, token: bytes = bytes(8), address: str | None = None, ble_name: str | None = None,
                 scan_s: float = 10.0, **kw):
        super().__init__("ble", token, 0, **kw)
        self.sock.close()
        self.sock = _BleSock(address, ble_name, scan_s)
        self.addr = ("ble", 0)

    def request(self, kind, breq=0, wvalue=0, windex=0, wlength=0, payload=b"", token=None,
                retries=BLE_RETRY_S):
        return super().request(kind, breq, wvalue, windex, wlength, payload, token, retries)

    def discover(self):
        """DISCOVER over BLE: the same payload as the UDP reply (token not needed)."""
        _t, st, d = self.request(UDP_DISCOVER, token=bytes(8))
        return st, d


class BleDspiDevice(UdpDspiDevice):
    """DspiDevice over BLE; STORE.ALL_PARAMS moves in 256-byte chunks."""

    CHUNK = BLE_CHUNK

    def __init__(self, token: bytes = bytes(8), address: str | None = None, ble_name: str | None = None,
                 timeout_ms: int = 3000, registry=None, link: BleLink | None = None):
        super().__init__("ble", token, 0, timeout_ms, registry, link or BleLink(token, address, ble_name))


# ---- USB side ---------------------------------------------------------------------------------------

def usb():
    d = DspiDevice()
    d.wait_ready(8)
    return d


def ble_status(dev):
    r = dev.pget(BLE_STATUS, length=52)
    out = {f: bool(r[0] & (1 << i)) for i, f in enumerate(BLE_FLAGS)}
    out.update(adv_steps=r[1], msg_state=r[2], le_free=r[3], own=r[4:10].hex(":"), central=r[10:16].hex(":"),
               central_type=r[16], le_bufs=r[17])
    out["mtu"], out["dl_tx"], out["le_buf_len"], n = struct.unpack_from("<4H", r, 18)
    out.update(zip(BLE_COUNTERS, struct.unpack_from(f"<{min(n, 13)}H", r, 26)))
    return out


def set_ble(dev, on: bool):
    r = dev.pget(CTRL_CONFIG, length=8)
    bits = (r[0] | CTRL_BLE) if on else (r[0] & ~CTRL_BLE)
    for _ in range(50):
        try:
            dev.pset(CTRL_CONFIG, struct.pack("<BBH", bits, 0, struct.unpack_from("<H", r, 2)[0]))
            return bits
        except PagedStall as e:
            if e.result_name != "VC_ERR_BUSY":
                raise
            time.sleep(0.1)
    raise RuntimeError("busy")


# ---- commands --------------------------------------------------------------------------------------

def read_token(path):
    if not path or not os.path.exists(path):
        return bytes(8)
    with open(path) as f:
        return bytes.fromhex(f.read().strip())


def client_id(a):
    if a.id:
        return bytes.fromhex(a.id)
    if os.path.exists(a.id_file):
        with open(a.id_file) as f:
            return bytes.fromhex(f.read().strip())
    return None


def link(a, hello=True):
    lk = BleLink(read_token(a.token_file), a.address, a.ble_name, client_id=client_id(a), name=a.name)
    if hello:
        st = lk.hello(take=a.take)
        if st == UDP_IN_USE:
            lk.close()
            sys.exit(f"in use by {lk.holder or 'an anonymous client'}: pass --take to take control")
        if st != 0:
            lk.close()
            sys.exit(f"HELLO refused: status 0x{st:02X}")
    return lk


def cmd_enable(a):
    dev = usb()
    print(f"CTRL_CONFIG bits 0x{set_ble(dev, a.state == 'on'):02X}")
    time.sleep(0.5)
    print(ble_status(dev))
    return 0


def cmd_status(a):
    print(ble_status(usb()))
    return 0


def cmd_scan(a):
    _need_bleak()
    from bleak import BleakScanner

    async def go():
        return await BleakScanner.discover(timeout=a.secs, return_adv=True)
    found = [(d, ad) for d, ad in asyncio.run(go()).values()
             if SVC_UUID in [u.lower() for u in ad.service_uuids]]
    for d, ad in found:
        print(d.address, repr(ad.local_name or d.name), f"rssi {ad.rssi}")
    if not found:
        print("no DSPi advertising the control service")
    return 0 if found else 1


def cmd_discover(a):
    lk = link(a, hello=False)
    try:
        st, d = lk.discover()
        print(f"status 0x{st:02X} len {len(d)}")
        if st == 0 and len(d) >= 48:
            print(f"  wire {d[0]} platform {d[1]} version {tuple(d[2:6])} flags 0x{d[7]:02X} "
                  f"name {udp_name(d[16:48])!r}")
            if len(d) >= 97:
                held = d[64] & 2
                print(f"  open {bool(d[64] & 1)} held {bool(held)} holder on BLE {bool(d[64] & 4)}"
                      + (f" by {udp_name(d[73:97]) or 'an anonymous client'}" if held else ""))
    finally:
        lk.close()
    return 0


def cmd_hello(a):
    lk = link(a)
    print("control held over BLE; Ctrl-C to release")
    try:
        while True:
            time.sleep(3.0)
            if lk.hello() != 0:
                print("lost control to", lk.holder or "an anonymous client")
                return 1
    except KeyboardInterrupt:
        lk.bye()
    finally:
        lk.close()
    return 0


def cmd_get(a):
    lk = link(a)
    try:
        cid = int(a.command, 0)
        t, st, d = lk.request(UDP_GET, cid & 0xFF, a.addr, (cid >> 8) << 8, a.len)
        print(f"type 0x{t:02X} status 0x{st:02X} len {len(d)} {d.hex()}")
        lk.bye()
    finally:
        lk.close()
    return 0


def cmd_soak(a):
    """n round trips alternating a GET and a SET of the same value; RTT and errors at the end."""
    lk = link(a)
    dev = BleDspiDevice(link=lk)
    errs = 0
    try:
        vol = dev.pget("ROUTE.MASTER_VOLUME") if a.set else None
        for i in range(a.n):
            try:
                if a.set and i & 1:
                    dev.pset("ROUTE.MASTER_VOLUME", vol)
                else:
                    dev.pget("SYS.PLATFORM")
            except (PagedStall, Timeout) as e:
                errs += 1
                print(f"#{i}: {e}")
            if a.progress and (i + 1) % a.progress == 0:
                print(f"{i + 1}: median {1000 * statistics.median(lk.rtts):.1f} ms")
        r = sorted(lk.rtts)
        print(f"{a.n} round trips, {errs} errors, {lk.resent} resends; RTT ms median "
              f"{1000 * statistics.median(r):.1f} p95 {1000 * r[int(0.95 * (len(r) - 1))]:.1f} "
              f"p99 {1000 * r[int(0.99 * (len(r) - 1))]:.1f} max {1000 * r[-1]:.1f}")
        lk.bye()
    finally:
        lk.close()
    return 0 if errs == 0 else 1


def cmd_listen(a):
    lk = link(a)
    t0 = time.monotonic()
    try:
        while not a.secs or time.monotonic() - t0 < a.secs:
            lk.wait_notes(1.0)
            for t, p in lk.notes:
                print(f"{t - t0:8.2f} notify {p.hex()}")
            for t, d in lk.telem:
                print(f"{t - t0:8.2f} telemetry {len(d)} B")
            for t, who in lk.taken:
                print(f"{t - t0:8.2f} control taken by {who}")
            lk.notes.clear(), lk.telem.clear(), lk.taken.clear()
            if lk.hello() != 0:
                print("lost control")
                return 1
    except KeyboardInterrupt:
        pass
    finally:
        lk.bye()
        lk.close()
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--address", help="BLE address (macOS: the CoreBluetooth UUID); default: first one found")
    ap.add_argument("--ble-name", help="only a device advertising this name")
    ap.add_argument("--token-file", default=os.path.expanduser("~/.dspi_udp_token"),
                    help="the shared control token; a missing file sends zeros (open mode)")
    ap.add_argument("--id", help="client ID, 16 hex digits; default: the one in --id-file, if any")
    ap.add_argument("--id-file", default=os.path.expanduser("~/.dspi_udp_client_id"))
    ap.add_argument("--name", default="ble_ctrl", help="display name other clients see")
    ap.add_argument("--take", action="store_true", help="take control if another client holds it")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("enable", help="over USB: BLE control on or off (other bits kept)")
    p.add_argument("state", choices=("on", "off"))
    sub.add_parser("status", help="over USB: RADIO.BLE_STATUS")
    p = sub.add_parser("scan", help="list devices advertising the control service")
    p.add_argument("--secs", type=float, default=5.0)
    sub.add_parser("discover", help="DISCOVER over BLE")
    sub.add_parser("hello", help="claim control over BLE and keep it until Ctrl-C")
    p = sub.add_parser("get")
    p.add_argument("command")
    p.add_argument("--addr", type=int, default=0)
    p.add_argument("--len", type=int, default=256)
    p = sub.add_parser("soak", help="n round trips; reports errors and RTT")
    p.add_argument("--n", type=int, default=1000)
    p.add_argument("--set", action="store_true", help="alternate GETs with SETs of an unchanged value")
    p.add_argument("--progress", type=int, default=0)
    p = sub.add_parser("listen", help="hold control and print notifications and telemetry")
    p.add_argument("--secs", type=float, default=0.0)
    a = ap.parse_args()
    try:
        return globals()["cmd_" + a.cmd](a)
    except OSError as e:
        sys.exit(f"{a.cmd}: {e}")


if __name__ == "__main__":
    sys.exit(main())
