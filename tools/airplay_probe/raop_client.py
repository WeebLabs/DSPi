#!/usr/bin/env python3
"""Mac-side RAOP (AirPlay 1) sender for the DSPi receiver, stages 4 to 9 (airplay_plan.md).

Plays the part of an iPhone: OPTIONS with an Apple-Challenge (the signature is checked against the
public key in the committed PEM), ANNOUNCE with an OAEP-wrapped AES key, SETUP, RECORD, then
--seconds of encrypted ALAC (a stereo test tone, raop_alac.py) at 44100/352 packets/s, FLUSH, TEARDOWN
and a reconnect. The sent counts are compared with RADIO.AIRPLAY_STATUS read over USB. With AirPlay the
selected input the tone plays: --tone and --level set it, --escape sends uncompressed frames, --alac FILE
sends pre-encoded packets instead (tools/airplay_bench/make_music.py),
--volume the sender volume (dB, -144 mute), --pause S a FLUSH mid-stream and a resume S seconds later.

--iphone adds what a real iPhone does around the audio: bursts of three packets every 24 ms, sync
packets in its format, DMAP and progress SET_PARAMETERs, volume changes and large mDNS queries.
--loss, --reorder, --dup and --stall inject faults; resend requests are answered unless --no-resend.
With any of those the stream counters (RADIO.AIRPLAY_STREAM) are compared with what was injected.

  raop_client.py HOST [--seconds 20] [--no-usb] [--peaks]
  raop_client.py HOST --iphone --seconds 60 --loss 1 --reorder 1 --stall 50,100,200 --once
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
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "tools" / "airplay_key"))
import gen_key_header as gk  # noqa: E402
sys.path.insert(0, str(HERE))
import raop_alac  # noqa: E402

KEY = ROOT / "firmware" / "DSPi" / "radio" / "airplay_key.pem"
FRAMES = 352
RATE = 44100 / FRAMES      # packets per second: pacing at 125 makes the sender 2268 ppm slow
SSRC = 0x5A5A1234
SENDER_LATENCY = 77175      # the sync packets' RTP-minus-latency gap seen from an iPhone (88200 - 11025)
LEAD_FRAMES = 1984          # an iPhone's audio runs about 45 ms ahead of its sync "now"
DEPTHS = (40, 60, 100, 150, 200, 250, 300)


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


def make_payloads(key, iv, hz, level_db, escape):
    """A cycle of ALAC packets of the test tone, in order (payload i plays at RTP time ts0 + 352 i): whole
    16-byte blocks AES-CBC encrypted (IV restarts per packet), the trailing partial block left plain."""
    used, pcm = raop_alac.tone(hz, level_db)
    out = []
    with tempfile.TemporaryDirectory() as tmp:
        src = os.path.join(tmp, "p.bin")
        for left, right in pcm:
            pt = raop_alac.encode(left, right, escape)
            whole = len(pt) // 16 * 16
            with open(src, "wb") as f:
                f.write(pt[:whole])
            ct = subprocess.run(["openssl", "enc", "-aes-128-cbc", "-e", "-nopad", "-K", key.hex(), "-iv", iv.hex(),
                                 "-in", src], check=True, capture_output=True).stdout
            out.append(ct + pt[whole:])
    sizes = sorted(len(p) for p in out)
    print(f"audio      {used:.1f} Hz tone at {level_db:g} dBFS, {'escape' if escape else 'compressed'} ALAC, "
          f"{sizes[0]} to {sizes[-1]} B a packet")
    return out


def make_file_payloads(key, iv, path):
    """Pre-encoded ALAC packets from a file of [u16 little-endian length][packet] records (as
    tools/airplay_bench/make_music.py writes), encrypted as make_payloads() does, played in a loop."""
    blob = Path(path).read_bytes()
    out, at = [], 0
    with tempfile.TemporaryDirectory() as tmp:
        src = os.path.join(tmp, "p.bin")
        while at + 2 <= len(blob):
            n = struct.unpack_from("<H", blob, at)[0]
            pt = blob[at + 2:at + 2 + n]
            at += 2 + n
            whole = len(pt) // 16 * 16
            with open(src, "wb") as f:
                f.write(pt[:whole])
            ct = subprocess.run(["openssl", "enc", "-aes-128-cbc", "-e", "-nopad", "-K", key.hex(), "-iv", iv.hex(),
                                 "-in", src], check=True, capture_output=True).stdout
            out.append(ct + pt[whole:])
    sizes = [len(p) for p in out]
    print(f"audio      {len(out)} ALAC packets from {path}, mean {sum(sizes) / len(sizes):.0f} B, "
          f"{min(sizes)} to {max(sizes)} B")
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
        self.payloads = (make_file_payloads(self.aes_key, self.iv, a.alac) if a.alac else
                         make_payloads(self.aes_key, self.iv, a.tone, a.level, a.escape))
        self.ctl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.ctl.bind(("", 0))
        self.tim = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.tim.bind(("", 0))
        self.audio = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq, self.ts = random.randrange(65536), random.randrange(1 << 32)
        self.sent = self.sent_bytes = 0
        self.mac = bytes.fromhex(a.mac.replace(":", "")) if a.mac else None
        self.history = {}           # seq -> datagram, for resend replies
        self.lock = threading.Lock()
        self.inj = dict(lost=0, reordered=0, dups=0, stalled=0, rs_req=0, rs_pkts=0, rs_sent=0, rs_unknown=0,
                        syncs=0, rtsp=0, mdns=0)
        self.delay = []             # per packet: ms it was held back on purpose (None lost for good)
        self.pkt_base = 0           # packets of the tone sent before this stream
        self.stop = threading.Event()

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
        self.rtsp, self.uri = r, uri
        self.set_volume(self.a.volume)

    def set_volume(self, db):
        st, *_ = self.rtsp.request("SET_PARAMETER", self.uri, {"Content-Type": "text/parameters"},
                                   f"volume: {db:.6f}\r\n".encode())
        print(f"volume     {db:g} dB: {st}")

    def _send_sync(self, ts, first):
        # 0x90 (extension bit) on the first sync after RECORD or FLUSH, as an iPhone sends it.
        now_ts = (ts - LEAD_FRAMES) & 0xFFFFFFFF
        ntp = int((time.time() + 2208988800) * (1 << 32))
        pkt = struct.pack(">BBHIQI", 0x90 if first else 0x80, 0xD4, 7, (now_ts - SENDER_LATENCY) & 0xFFFFFFFF, ntp, now_ts)
        self.ctl.sendto(pkt, (self.a.host, self.control_port))
        self.inj["syncs"] += 1

    def _resender(self):
        # Answers 0x55 resend requests from the receiver with 0x56 replies holding the original packets.
        self.ctl.settimeout(0.05)
        while not self.stop.is_set():
            try:
                d, _addr = self.ctl.recvfrom(2048)
            except OSError:
                continue
            if len(d) < 8 or d[1] & 0x7F != 0x55:
                continue
            _seq, first, count = struct.unpack_from(">HHH", d, 2)
            self.inj["rs_req"] += 1
            self.inj["rs_pkts"] += count
            if self.a.no_resend:
                continue
            for k in range(count):
                q = (first + k) & 0xFFFF
                with self.lock:
                    pkt = self.history.get(q)
                if pkt is None:
                    self.inj["rs_unknown"] += 1
                    continue
                self.ctl.sendto(struct.pack(">BBH", 0x80, 0xD6, 1) + pkt, (self.a.host, self.control_port))
                self.inj["rs_sent"] += 1

    def _rtsp_noise(self, t_end):
        # While audio plays: DMAP metadata, progress, volume steps and keepalives over the same connection.
        k = 0
        while not self.stop.is_set() and time.monotonic() < t_end:
            time.sleep(1.0)
            k += 1
            try:
                if k % 5 == 1:
                    dmap = b"mlit" + struct.pack(">I", 300) + bytes(random.getrandbits(8) for _ in range(300))
                    self.rtsp.request("SET_PARAMETER", self.uri, {"Content-Type": "application/x-dmap-tagged"}, dmap)
                elif k % 5 == 2:
                    self.rtsp.request("SET_PARAMETER", self.uri, {"Content-Type": "text/parameters"},
                                      f"progress: {self.ts}/{self.ts + 44100}/{self.ts + 441000}\r\n".encode())
                elif k % 5 == 3:
                    self.rtsp.request("SET_PARAMETER", self.uri, {"Content-Type": "text/parameters"},
                                      f"volume: {-30 + 3 * (k % 7):.6f}\r\n".encode())
                else:
                    self.rtsp.request("OPTIONS")
                self.inj["rtsp"] += 1
            except (OSError, RaopError) as e:
                print(f"rtsp noise stopped: {e}")
                return

    def _mdns_noise(self, t_end):
        # Large known-answer queries for _raop._tcp, as an iPhone browsing for receivers sends them.
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 255)

        def name(*labels):
            return b"".join(bytes([len(x)]) + x for x in labels) + b"\0"
        q = struct.pack(">6H", 0, 0, 1, 12, 0, 0) + name(b"_raop", b"_tcp", b"local") + struct.pack(">HH", 12, 1)
        for i in range(12):
            inst = f"{i:012X}@Living Room Speaker {i}".encode()
            rd = name(inst, b"_raop", b"_tcp", b"local")
            q += b"\xc0\x0c" + struct.pack(">HHIH", 12, 1, 4500, len(rd)) + rd
        while not self.stop.is_set() and time.monotonic() < t_end:
            s.sendto(q, ("224.0.0.251", 5353))
            self.inj["mdns"] += 1
            time.sleep(1.0)
        s.close()

    def _plan(self, n):
        """Per packet: (send time offset s, lost for good?) with loss, reorder, dup and stalls applied."""
        rng = random.Random(self.a.seed)
        gap = 1 / RATE
        when = [(i - i % 3) * gap if self.a.iphone else i * gap for i in range(n)]
        lost = [False] * n
        dup = [False] * n
        self.delay = [0.0] * n
        for i in range(n):
            x = rng.random() * 100
            if x < self.a.loss:
                lost[i] = True
            elif x < self.a.loss + self.a.reorder and i + 1 < n:
                when[i] = when[i + 1] + 0.002
                self.delay[i] = when[i] - i * gap
                self.inj["reordered"] += 1
            if rng.random() * 100 < self.a.dup:
                dup[i] = True
        stalls = [int(v) for v in self.a.stall.split(",")] if self.a.stall else []
        for j, ms in enumerate(stalls):   # spread over the stream: packets held, then sent at once
            start = int(n * (j + 1) / (len(stalls) + 1))
            held = int(ms / 1000 * RATE)
            for i in range(start, min(n, start + held)):
                when[i] = max(when[i], (start + held) * gap)
                self.delay[i] = max(self.delay[i], when[i] - i * gap)
                self.inj["stalled"] += 1
        for i in range(n):
            if lost[i]:
                self.delay[i] = None
                self.inj["lost"] += 1
        self.inj["dups"] = sum(1 for i in range(n) if dup[i] and not lost[i])
        order = sorted(range(n), key=lambda i: (when[i], i))
        return when, lost, dup, order

    def stream(self, seconds, first=True):
        n = int(seconds * RATE)
        when, lost, dup, order = self._plan(n)
        seq0, ts0 = self.seq, self.ts
        threads = [threading.Thread(target=self._resender, daemon=True)]
        t_end = time.monotonic() + seconds
        if self.a.iphone and not self.a.quiet:
            threads += [threading.Thread(target=self._rtsp_noise, args=(t_end,), daemon=True),
                        threading.Thread(target=self._mdns_noise, args=(t_end,), daemon=True)]
        self.stop.clear()
        for t in threads:
            t.start()
        t0 = time.monotonic()
        next_ka = t0 + self.a.keepalive if self.a.keepalive > 0 and not self.a.iphone else float("inf")
        next_sync = t0
        first_sync = True
        for i in order:
            due = t0 + when[i]
            while (d := due - time.monotonic()) > 0:
                time.sleep(min(d, 0.002))
            seq, ts = (seq0 + i) & 0xFFFF, (ts0 + i * FRAMES) & 0xFFFFFFFF
            body = self.payloads[(self.pkt_base + i) % len(self.payloads)]   # the tone runs on across a pause
            pkt = struct.pack(">BBHII", 0x80, 0xE0 if i == 0 and first else 0x60, seq, ts, SSRC) + body
            with self.lock:
                self.history[seq] = pkt
                self.history.pop((seq - 1024) & 0xFFFF, None)
            if not lost[i]:
                for _ in range(2 if dup[i] else 1):
                    self.audio.sendto(pkt, (self.a.host, self.server_port))
                self.sent += 1
                self.sent_bytes += len(pkt)
            now = time.monotonic()
            if now >= next_sync:
                if self.a.iphone:
                    self._send_sync(ts, first_sync)
                else:
                    self.ctl.sendto(struct.pack(">BBHIQI", 0x80, 0xD4, 7, ts, 0, ts), (self.a.host, self.control_port))
                first_sync = False
                next_sync += 1.0
            if now >= next_ka:
                self.rtsp.request("OPTIONS")
                next_ka += self.a.keepalive
        self.seq, self.ts = (seq0 + n) & 0xFFFF, (ts0 + n * FRAMES) & 0xFFFFFFFF
        self.pkt_base += n
        took = time.monotonic() - t0
        time.sleep(0.4)   # late resend requests still answered
        self.stop.set()
        for t in threads:
            t.join(2.0)
        print(f"stream     {n} packets planned, {self.sent} sent, {self.sent_bytes} bytes so far, in {took:.2f} s "
              f"({n / took:.1f}/s)")
        inj = self.inj
        print(f"injected   lost {inj['lost']}, reordered {inj['reordered']}, duplicated {inj['dups']}, held by stalls "
              f"{inj['stalled']}; resend requests {inj['rs_req']} for {inj['rs_pkts']} packets, {inj['rs_sent']} answered; "
              f"syncs {inj['syncs']}, RTSP during audio {inj['rtsp']}, mDNS queries {inj['mdns']}")

    def expect(self, lat_ms):
        """What the receiver should count, from the plan: misses at lat_ms and at each hypothetical depth.
        Lateness is against the earliest arrivals; in --iphone mode those are 16 ms early (bursts of three)."""
        answered = not self.a.no_resend
        burst = 2000 / RATE if self.a.iphone else 0.0
        late = [0] * len(DEPTHS)
        missed = 0
        for d in self.delay:
            ms = None if d is None else d * 1000 + burst
            if ms is None and answered:
                ms = 20.0 + burst   # lost, then resent: about one packet time plus the round trip
            if ms is None or ms > lat_ms:
                missed += 1
            for k, depth in enumerate(DEPTHS):
                if ms is None or ms > depth:
                    late[k] += 1
        return missed, late

    def pause(self, seconds, resume_s):
        """A pause as an iPhone makes one: FLUSH up to the next packet, silence, then the stream resumes
        where it stopped (a new RTP marker and a first sync)."""
        st, *_ = self.rtsp.request("FLUSH", self.uri, {"RTP-Info": f"seq={self.seq};rtptime={self.ts}"})
        print(f"pause      FLUSH {st}, resuming in {seconds:g} s")
        time.sleep(seconds)
        self.stream(resume_s)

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
    ap.add_argument("--iphone", action="store_true", help="iPhone-like bursts, syncs, metadata, volume and mDNS")
    ap.add_argument("--loss", type=float, default=0.0, metavar="PCT", help="packets never sent (resent on request)")
    ap.add_argument("--reorder", type=float, default=0.0, metavar="PCT", help="packets sent after the next one")
    ap.add_argument("--dup", type=float, default=0.0, metavar="PCT", help="packets sent twice")
    ap.add_argument("--stall", metavar="MS,MS", help="stalls spread over the stream: packets held, then sent at once")
    ap.add_argument("--no-resend", action="store_true", help="ignore resend requests")
    ap.add_argument("--once", action="store_true", help="no reconnect: FLUSH and TEARDOWN after the stream")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--quiet", action="store_true", help="with --iphone: no RTSP or mDNS traffic during the audio")
    ap.add_argument("--tone", type=float, default=1000.0, metavar="HZ", help="test tone (rounded to repeat every 64 packets)")
    ap.add_argument("--level", type=float, default=-20.0, metavar="DBFS")
    ap.add_argument("--escape", action="store_true", help="uncompressed (escape) ALAC frames")
    ap.add_argument("--alac", metavar="FILE", help="send these 352-frame ALAC packets in a loop instead of the tone")
    ap.add_argument("--volume", type=float, default=-20.0, metavar="DB", help="sender volume: -30 to 0, -144 mute")
    ap.add_argument("--pause", type=float, default=0.0, metavar="S", help="FLUSH after the stream, resume S s later")
    ap.add_argument("--resume-seconds", type=float, default=5.0)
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
        if a.pause:
            c.pause(a.pause, a.resume_seconds)
        if dev and a.peaks:
            print("-- poll peaks across the stream")
            rs.cmd_poll_peaks(dev, True)
        if a.once:
            st, *_ = c.rtsp.request("FLUSH", c.uri, {"RTP-Info": f"seq={c.seq};rtptime={c.ts}"})
            stream = rs.get_airplay_stream(dev, 0) if dev else None
            c.rtsp.request("TEARDOWN", c.uri)
            c.rtsp.wait_close()
            c.rtsp.close()
        else:
            c.finish(a.reconnect_seconds)
    except (OSError, RaopError) as e:
        print(f"FAILED: {e}")
        return 1
    if not dev:
        return 0
    time.sleep(0.5)
    after = rs.get_airplay(dev)
    if a.once:
        return compare_stream(c, rs, stream, before, after)
    print(rs.fmt_airplay(after, rs.get_airplay_config(dev)))
    got = after["packets"] - before["packets"]
    got_b = after["bytes"] - before["bytes"]
    ok = got == c.sent and got_b == c.sent_bytes
    print(f"compare    sent {c.sent} packets / {c.sent_bytes} B, receiver counted {got} / {got_b} B: "
          f"{'MATCH' if ok else 'DIFFERENT'}; sessions +{after['sessions'] - before['sessions']}, "
          f"key proofs +{after['proofs_ok'] - before['proofs_ok']} good +{after['proofs_bad'] - before['proofs_bad']} bad")
    return 0 if ok and after["proofs_bad"] == before["proofs_bad"] else 1


def compare_stream(c, rs, d, before, after):
    """Stage 5: the receiver's stream counters against what this client sent and injected."""
    print(rs.fmt_stream(d))
    lat = d["lat_ms"] or d["lat_set"] or d["lat_default"]   # 0 in use once the stream has stopped
    missed, late = c.expect(lat)
    inj = c.inj
    # Tolerances: Wi-Fi drops a few datagrams and adds its own late ones; below about 60 ms receive jitter
    # alone causes misses. A resend reply for a packet already held may count as a duplicate.
    sent = c.sent + inj["dups"]
    useless = d["rs_got"] - d["rs_useful"]
    rows = [("arrived", d["arrived"], sent, max(3, sent // 200)),
            ("duplicates (plus useless resends)", d["dup"], inj["dups"], 2 + useless),
            ("resend replies received", d["rs_got"], inj["rs_sent"], max(2, inj["rs_sent"] // 50)),
            ("resend requests", d["rs_req"], inj["rs_req"], max(2, inj["rs_req"] // 50)),
            ("missed at the latency in use", d["missed"], missed, None if lat < 60 else max(6, missed // 4)),
            ("key proofs bad", after["proofs_bad"] - before["proofs_bad"], 0, 0)]
    rows += [(f"hypothetical {ms} ms missed", got, want, None if ms < 60 else max(6, want // 4))
             for ms, got, want in zip(DEPTHS, d["hyp_miss"], late)]
    ok = True
    print(f"{'counter':32s} {'receiver':>9s} {'expected':>9s}")
    for name, got, want, tol in rows:
        good = tol is None or abs(got - want) <= tol
        ok &= good
        note = "   (information: below 60 ms receive jitter dominates)" if tol is None else "" if good else "   <-- differs"
        print(f"{name:32s} {got:9d} {want:9d}{note}")
    print(f"compare    {'MATCH' if ok else 'DIFFERENT'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
