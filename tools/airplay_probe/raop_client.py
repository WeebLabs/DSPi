#!/usr/bin/env python3
"""Mac-side RAOP (AirPlay 1) sender for the DSPi receiver, stage 4 (airplay_plan.md).

Plays the part of an iPhone: OPTIONS with an Apple-Challenge (the signature is checked against the
public key in the committed PEM), ANNOUNCE with an OAEP-wrapped AES key, SETUP, RECORD, then
--seconds of encrypted ALAC-sized RTP at 125 packets/s, FLUSH, TEARDOWN and a reconnect. The sent
counts are compared with RADIO.AIRPLAY_STATUS read over USB.

  raop_client.py HOST [--seconds 20] [--no-usb] [--peaks]
Run with the venv python (pyusb) for the USB comparison. Standard library and openssl only.
"""
from __future__ import annotations

import argparse
import base64
import os
import random
import socket
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "tools" / "airplay_key"))
import gen_key_header as gk  # noqa: E402

KEY = ROOT / "firmware" / "DSPi" / "radio" / "airplay_key.pem"
RATE = 125
FRAMES = 352
SIZES = (44, 1424)          # RTP datagram bytes (12-byte header included)
SSRC = 0x5A5A1234


class RaopError(Exception):
    pass


class Rtsp:
    def __init__(self, host, port, timeout=5.0):
        self.host = host
        self.s = socket.create_connection((host, port), timeout=timeout)
        self.local_ip = self.s.getsockname()[0]
        self.cseq = 0
        self.buf = b""

    def request(self, method, uri="*", headers=None, body=b""):
        h = [f"{method} {uri} RTSP/1.0", f"CSeq: {self.cseq}", "DACP-ID: 0123456789ABCDEF",
             "Active-Remote: 1234567", "User-Agent: AirPlay/980.77.1"]
        for k, v in (headers or {}).items():
            h.append(f"{k}: {v}")
        if body:
            h.append(f"Content-Length: {len(body)}")
        msg = ("\r\n".join(h) + "\r\n\r\n").encode() + body
        self.cseq += 1
        t0 = time.monotonic()
        self.s.sendall(msg)
        status, hdrs, rbody = self._reply()
        if int(hdrs.get("cseq", "-1")) != self.cseq - 1:
            raise RaopError(f"{method}: reply CSeq {hdrs.get('cseq')} for {self.cseq - 1}")
        return status, hdrs, rbody, time.monotonic() - t0

    def _reply(self):
        while b"\r\n\r\n" not in self.buf:
            d = self.s.recv(4096)
            if not d:
                raise RaopError("connection closed by the receiver")
            self.buf += d
        head, self.buf = self.buf.split(b"\r\n\r\n", 1)
        lines = head.decode("latin-1").split("\r\n")
        status = int(lines[0].split()[1])
        hdrs = {}
        for ln in lines[1:]:
            k, _, v = ln.partition(":")
            hdrs[k.strip().lower()] = v.strip()
        n = int(hdrs.get("content-length", "0"))
        while len(self.buf) < n:
            self.buf += self.s.recv(4096)
        body, self.buf = self.buf[:n], self.buf[n:]
        return status, hdrs, body

    def wait_close(self, timeout=3.0):
        self.s.settimeout(timeout)
        try:
            return self.s.recv(1) == b""
        except OSError:
            return False

    def close(self):
        self.s.close()


def verify_response(n, e, resp_b64, challenge, ip, mac):
    sig = base64.b64decode(resp_b64 + "=" * (-len(resp_b64) % 4))
    em = pow(int.from_bytes(sig, "big"), e, n).to_bytes(256, "big")
    msg = challenge + socket.inet_aton(ip) + mac
    msg += bytes(32 - len(msg))
    return em == b"\x00\x01" + b"\xff" * (256 - 3 - len(msg)) + b"\x00" + msg


def make_payloads(key, iv, count=64, seed=20261204):
    """count ALAC-sized payloads: whole 16-byte blocks AES-CBC encrypted (IV restarts per packet),
    the trailing partial block left plain, as an iPhone sends them."""
    rng = random.Random(seed)
    out = []
    with tempfile.TemporaryDirectory() as tmp:
        src = os.path.join(tmp, "p.bin")
        for i in range(count):
            size = SIZES[0] + (SIZES[1] - SIZES[0]) * i // (count - 1)
            plen = size - 12
            pt = bytes([0x20, 0x00, 0x12]) + bytes(rng.getrandbits(8) for _ in range(plen - 3))
            whole = plen // 16 * 16
            with open(src, "wb") as f:
                f.write(pt[:whole])
            ct = subprocess.run(["openssl", "enc", "-aes-128-cbc", "-e", "-nopad", "-K", key.hex(), "-iv", iv.hex(),
                                 "-in", src], check=True, capture_output=True).stdout
            out.append(ct + pt[whole:])
    rng.shuffle(out)
    return out


def usb_device():
    sys.path.insert(0, str(ROOT))
    from tools.dspi_test.device import DspiDevice
    from tools.radio import radio_status as rs
    return DspiDevice(), rs


class Client:
    def __init__(self, a):
        self.a = a
        self.n, self.e = gk.load(str(KEY))[:2]
        self.aes_key, self.iv = os.urandom(16), os.urandom(16)
        self.payloads = make_payloads(self.aes_key, self.iv)
        self.ctl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.ctl.bind(("", 0))
        self.tim = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.tim.bind(("", 0))
        self.audio = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq, self.ts = random.randrange(65536), random.randrange(1 << 32)
        self.sent = self.sent_bytes = 0
        self.mac = bytes.fromhex(a.mac.replace(":", "")) if a.mac else None

    def connect(self):
        t0 = time.monotonic()
        r = Rtsp(self.a.host, self.a.port)
        st, h, _b, _t = r.request("OPTIONS")
        if st != 200:
            raise RaopError(f"OPTIONS: {st}")
        chal = os.urandom(16)
        st, h, _b, t_sign = r.request("OPTIONS", headers={"Apple-Challenge": base64.b64encode(chal).decode().rstrip("=")})
        resp = h.get("apple-response")
        ok = st == 200 and resp and self.mac and verify_response(self.n, self.e, resp, chal, self.a.host, self.mac)
        print(f"OPTIONS    challenge answered in {t_sign * 1000:.0f} ms, signature {'VERIFIED' if ok else 'BAD'}")
        if not ok:
            raise RaopError("Apple-Response does not verify")
        wrapped = gk.oaep_encrypt(self.n, self.e, self.aes_key, os.urandom(20))
        sdp = (f"v=0\r\no=AirTunes 1 0 IN IP4 {r.local_ip}\r\ns=AirTunes\r\ni=DSPi bench\r\nc=IN IP4 {r.local_ip}\r\n"
               f"t=0 0\r\nm=audio 0 RTP/AVP 96\r\na=rtpmap:96 AppleLossless\r\n"
               f"a=fmtp:96 352 0 16 40 10 14 2 255 0 0 44100\r\n"
               f"a=rsaaeskey:{base64.b64encode(wrapped).decode().rstrip('=')}\r\n"
               f"a=aesiv:{base64.b64encode(self.iv).decode().rstrip('=')}\r\n"
               f"a=min-latency:11025\r\na=max-latency:88200\r\n").encode()
        uri = f"rtsp://{self.a.host}/1234567890"
        st, h, _b, t_unwrap = r.request("ANNOUNCE", uri, {"Content-Type": "application/sdp"}, sdp)
        print(f"ANNOUNCE   {st} in {t_unwrap * 1000:.0f} ms (key unwrap)")
        if st != 200:
            raise RaopError(f"ANNOUNCE: {st}")
        tr = (f"RTP/AVP/UDP;unicast;mode=record;timing_port={self.tim.getsockname()[1]};"
              f"control_port={self.ctl.getsockname()[1]}")
        st, h, _b, _t = r.request("SETUP", uri, {"Transport": tr})
        ports = dict(kv.split("=") for kv in h.get("transport", "").split(";") if "=" in kv)
        self.server_port, self.control_port = int(ports["server_port"]), int(ports["control_port"])
        st, h, _b, _t = r.request("RECORD", uri, {"Range": "npt=0-", "RTP-Info": f"seq={self.seq};rtptime={self.ts}"})
        print(f"SETUP/RECORD server_port {self.server_port} control_port {self.control_port}, Audio-Latency "
              f"{h.get('audio-latency')}; connect {(time.monotonic() - t0) * 1000:.0f} ms client side")
        if st != 200:
            raise RaopError(f"RECORD: {st}")
        st, _h, _b, _t = r.request("SET_PARAMETER", uri, {"Content-Type": "text/parameters"}, b"volume: -20.000000\r\n")
        self.rtsp, self.uri = r, uri

    def stream(self, seconds):
        n = int(seconds * RATE)
        t0 = time.monotonic()
        next_ka = t0 + self.a.keepalive if self.a.keepalive > 0 else float("inf")
        next_sync = t0
        for i in range(n):
            due = t0 + i / RATE
            while (d := due - time.monotonic()) > 0:
                time.sleep(min(d, 0.002))
            body = self.payloads[i % len(self.payloads)]
            hdr = struct.pack(">BBHII", 0x80, 0xE0 if i == 0 else 0x60, self.seq, self.ts, SSRC)
            self.audio.sendto(hdr + body, (self.a.host, self.server_port))
            self.sent += 1
            self.sent_bytes += len(hdr) + len(body)
            self.seq = (self.seq + 1) & 0xFFFF
            self.ts = (self.ts + FRAMES) & 0xFFFFFFFF
            now = time.monotonic()
            if now >= next_sync:   # sync packet to the control port, as a sender does every second
                self.ctl.sendto(struct.pack(">BBHIQI", 0x80, 0xD4, 7, self.ts, 0, self.ts), (self.a.host, self.control_port))
                next_sync += 1.0
            if now >= next_ka:
                self.rtsp.request("OPTIONS")
                next_ka += self.a.keepalive
        took = time.monotonic() - t0
        print(f"stream     {n} packets, {self.sent_bytes} bytes so far, in {took:.2f} s ({n / took:.1f}/s)")

    def finish(self, reconnect_s):
        st, *_ = self.rtsp.request("FLUSH", self.uri, {"RTP-Info": f"seq={self.seq};rtptime={self.ts}"})
        st2, h, *_ = self.rtsp.request("TEARDOWN", self.uri)
        closed = self.rtsp.wait_close()
        print(f"pause      FLUSH {st}, TEARDOWN {st2} ({h.get('connection', '')}), receiver closed: {closed}")
        self.rtsp.close()
        time.sleep(0.5)
        self.connect()
        self.stream(reconnect_s)
        st, *_ = self.rtsp.request("TEARDOWN", self.uri)
        self.rtsp.wait_close()
        self.rtsp.close()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("host")
    ap.add_argument("--port", type=int, default=5000)
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--reconnect-seconds", type=float, default=2.0)
    ap.add_argument("--keepalive", type=float, default=2.0, help="OPTIONS keepalive period while streaming, 0 = none")
    ap.add_argument("--mac", help="receiver MAC (default: read over USB)")
    ap.add_argument("--no-usb", action="store_true", help="no USB: no MAC read and no status comparison")
    ap.add_argument("--peaks", action="store_true", help="clear and print the bench poll peaks around each phase")
    a = ap.parse_args(argv)
    dev = rs = None
    if not a.no_usb:
        dev, rs = usb_device()
        if not a.mac:
            a.mac = ":".join(f"{b:02X}" for b in rs.get_status(dev)["mac"])
    c = Client(a)
    before = rs.get_airplay(dev) if dev else None
    if dev and a.peaks:
        dev.pset(rs.DIAG_POLL_PEAKS)
    try:
        c.connect()
        if dev and a.peaks:
            print("-- poll peaks across the connect (RSA sign and unwrap)")
            rs.cmd_poll_peaks(dev, True)
        c.stream(a.seconds)
        if dev and a.peaks:
            print("-- poll peaks across the stream")
            rs.cmd_poll_peaks(dev, True)
        c.finish(a.reconnect_seconds)
    except (OSError, RaopError) as e:
        print(f"FAILED: {e}")
        return 1
    if not dev:
        return 0
    time.sleep(0.5)
    after = rs.get_airplay(dev)
    print(rs.fmt_airplay(after, rs.get_airplay_config(dev)))
    got = after["packets"] - before["packets"]
    got_b = after["bytes"] - before["bytes"]
    ok = got == c.sent and got_b == c.sent_bytes
    print(f"compare    sent {c.sent} packets / {c.sent_bytes} B, receiver counted {got} / {got_b} B: "
          f"{'MATCH' if ok else 'DIFFERENT'}; sessions +{after['sessions'] - before['sessions']}, "
          f"key proofs +{after['proofs_ok'] - before['proofs_ok']} good +{after['proofs_bad'] - before['proofs_bad']} bad")
    return 0 if ok and after["proofs_bad"] == before["proofs_bad"] else 1


if __name__ == "__main__":
    sys.exit(main())
