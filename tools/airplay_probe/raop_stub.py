#!/usr/bin/env python3
"""Stand-in AirPlay 1 (RAOP) receiver that records when each audio packet arrives.

Advertises itself, answers the sender's RTSP, never decrypts audio, and writes one pcap
per session for raop_pacing.py. Procedure in README.md, protocol in research_codecs_airplay.md 8.
"""
import argparse
import base64
import datetime
import ipaddress
import json
import os
import select
import signal
import socket
import statistics
import struct
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import raop_pacing as rp  # noqa: E402

SCRATCH = ("/private/tmp/claude-501/-Users-weeblabs--claude-spares-spare-n7dZKJ/"
           "57dfc92b-862b-40de-bef4-f318a5e00a66/scratchpad/airplay")
DEFAULT_KEY = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                            "..", "..", "firmware", "DSPi", "radio", "airplay_key.pem"))
DEFAULT_NAME = "DSPi Probe"
# Locally administered bit set (0x02), so it cannot clash with a vendor-assigned MAC.
DEFAULT_HW = "02:44:53:50:69:01"
# IPv4-only mode uses its own name and hardware id so the phone keeps the two receivers apart.
DEFAULT_NAME_V4 = "DSPi Probe v4"
DEFAULT_HW_V4 = "02:44:53:50:69:04"
V4_HOST = "dspi-probe-v4.local"
RESERVED_PORTS = (5000, 7000)
PORT_SCAN = range(5100, 5200)
SNAP_PAYLOAD = 32
NTP_EPOCH = 2208988800
TIMING_FIRST = (0.3, 0.6, 0.9)
TIMING_EVERY = 3.0

# Classic AirPort Express style record; see README "What was assumed" before changing.
DEFAULT_TXT = [
    ("txtvers", "1"), ("ch", "2"), ("cn", "0,1"), ("et", "0,1"), ("ek", "1"),
    ("md", "0,1,2"), ("pw", "false"), ("sm", "false"), ("sr", "44100"), ("ss", "16"),
    ("sv", "false"), ("tp", "UDP"), ("vn", "65537"), ("vs", "105.1"), ("da", "true"),
    ("sf", "0x4"), ("fv", "76400.10"), ("am", "DSPiProbe1,1"),
]

PUBLIC = "ANNOUNCE, SETUP, RECORD, PAUSE, FLUSH, TEARDOWN, OPTIONS, GET_PARAMETER, SET_PARAMETER, POST, GET"


class RsaKeyError(Exception):
    pass


# ---------------------------------------------------------------- RSA

def _der(buf, pos):
    """Return (tag, content, next_pos) for the DER element at pos."""
    tag, ln = buf[pos], buf[pos + 1]
    pos += 2
    if ln & 0x80:
        n = ln & 0x7F
        ln = int.from_bytes(buf[pos:pos + n], "big")
        pos += n
    if pos + ln > len(buf):
        raise RsaKeyError("truncated DER")
    return tag, buf[pos:pos + ln], pos + ln


def _der_children(content):
    out, pos = [], 0
    while pos < len(content):
        tag, body, pos = _der(content, pos)
        out.append((tag, body))
    return out


class RsaKey:
    def __init__(self, n, e, d, p, q, dp, dq, qinv):
        self.n, self.e, self.d, self.p, self.q = n, e, d, p, q
        self.dp, self.dq, self.qinv = dp, dq, qinv
        self.size = (n.bit_length() + 7) // 8

    def check(self):
        lam = (self.p - 1) * (self.q - 1) // _gcd(self.p - 1, self.q - 1)
        if self.n != self.p * self.q or (self.e * self.d) % lam != 1:
            raise RsaKeyError("key fails n == p*q or e*d == 1 mod lcm(p-1, q-1)")
        if self.dp != self.d % (self.p - 1) or self.dq != self.d % (self.q - 1) \
                or (self.qinv * self.q) % self.p != 1:
            raise RsaKeyError("key CRT parameters are inconsistent")

    def private(self, m):
        """m^d mod n by CRT, verified with the public exponent so a fault cannot leak a bad result."""
        m1, m2 = pow(m, self.dp, self.p), pow(m, self.dq, self.q)
        s = m2 + ((self.qinv * (m1 - m2)) % self.p) * self.q
        if pow(s, self.e, self.n) != m:
            raise ArithmeticError("RSA private operation self-check failed")
        return s

    def sign_type1(self, data):
        """PKCS#1 v1.5 type 1 padding with no DigestInfo, like OpenSSL RSA_private_encrypt."""
        if len(data) > self.size - 11:
            raise ValueError("data too long for key")
        em = b"\x00\x01" + b"\xff" * (self.size - 3 - len(data)) + b"\x00" + data
        return self.private(int.from_bytes(em, "big")).to_bytes(self.size, "big")


def _gcd(a, b):
    while b:
        a, b = b, a % b
    return a


def load_key(path):
    try:
        with open(path, encoding="ascii", errors="strict") as f:
            text = f.read()
    except FileNotFoundError:
        raise RsaKeyError(f"key file not found: {path} (see README.md, 'The key file')") from None
    except (OSError, UnicodeDecodeError) as e:
        raise RsaKeyError(f"cannot read key file {path}: {e}") from None
    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    try:
        begin = next(i for i, ln in enumerate(lines) if ln.startswith("-----BEGIN "))
        end = next(i for i, ln in enumerate(lines) if ln.startswith("-----END ") and i > begin)
    except StopIteration:
        raise RsaKeyError("no PEM block in key file") from None
    kind = lines[begin][11:].rstrip("-").strip()
    if kind not in ("RSA PRIVATE KEY", "PRIVATE KEY") or any(":" in ln for ln in lines[begin + 1:end]):
        raise RsaKeyError(f"unsupported PEM type '{kind}' (need an unencrypted RSA private key)")
    der = base64.b64decode("".join(lines[begin + 1:end]))
    _t, seq, _p = _der(der, 0)
    items = _der_children(seq)
    if kind == "PRIVATE KEY":
        _t, seq, _p = _der(items[2][1], 0)
        items = _der_children(seq)
    ints = [int.from_bytes(body, "big") for tag, body in items if tag == 0x02]
    if len(ints) < 9 or ints[0] != 0:
        raise RsaKeyError("not a two-prime RSAPrivateKey")
    key = RsaKey(*ints[1:9])
    key.check()
    return key


def b64_nopad(data):
    return base64.b64encode(data).decode("ascii").rstrip("=")


def b64_lenient(text):
    text = text.strip()
    return base64.b64decode(text + "=" * (-len(text) % 4))


def apple_response(key, challenge_b64, local_ip, hw, bad=False):
    """Sign challenge + receiver IP (as the sender reached it) + MAC, zero padded to 32 bytes.
    bad signs the message with its first byte inverted: well formed, but wrong."""
    msg = b64_lenient(challenge_b64) + ipaddress.ip_address(local_ip).packed + hw
    msg += b"\x00" * max(0, 32 - len(msg))
    if bad:
        msg = bytes([msg[0] ^ 0xFF]) + msg[1:]
    return b64_nopad(key.sign_type1(msg))


# ---------------------------------------------------------------- RTSP

class Request:
    def __init__(self, method, uri, version, headers, body):
        self.method, self.uri, self.version = method, uri, version
        self.headers, self.body = headers, body

    def get(self, name, default=None):
        name = name.lower()
        return next((v for k, v in self.headers if k.lower() == name), default)


class RtspParser:
    """Incremental parser: feed() any slice of the TCP stream, get back whole requests."""
    MAX_HEAD = 64 * 1024

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            while self.buf[:2] == b"\r\n":
                del self.buf[:2]
            end = self.buf.find(b"\r\n\r\n")
            if end < 0:
                if len(self.buf) > self.MAX_HEAD:
                    raise ValueError("RTSP header too long")
                return out
            lines = bytes(self.buf[:end]).decode("utf-8", "replace").split("\r\n")
            parts = lines[0].split(" ")
            if len(parts) != 3:
                raise ValueError(f"bad request line: {lines[0]!r}")
            headers = [tuple(s.strip() for s in ln.split(":", 1)) for ln in lines[1:] if ":" in ln]
            req = Request(parts[0], parts[1], parts[2], headers, b"")
            clen = int(req.get("Content-Length", "0"))
            if len(self.buf) < end + 4 + clen:
                return out
            req.body = bytes(self.buf[end + 4:end + 4 + clen])
            del self.buf[:end + 4 + clen]
            out.append(req)


def parse_sdp(body):
    info = {"codec": None, "fmtp": None, "rsaaeskey": False, "aesiv": False}
    for ln in body.decode("utf-8", "replace").splitlines():
        if ln.startswith("a=rtpmap:"):
            info["codec"] = ln[9:]
        elif ln.startswith("a=fmtp:"):
            info["fmtp"] = ln[7:]
        elif ln.startswith("a=rsaaeskey:"):
            info["rsaaeskey"] = True
            info["rsaaeskey_bytes"] = len(b64_lenient(ln[12:]))
        elif ln.startswith("a=aesiv:"):
            info["aesiv"] = True
            info["aesiv_bytes"] = len(b64_lenient(ln[8:]))
        elif ln.startswith(("a=min-latency:", "a=max-latency:")):
            info[ln[2:ln.index(":")].replace("-", "_")] = ln.split(":", 1)[1]
        elif ln.startswith("o="):
            info["origin"] = ln[2:]
    return info


def redact_sdp(text):
    out = []
    for ln in text.splitlines():
        for tag in ("a=rsaaeskey:", "a=aesiv:"):
            if ln.startswith(tag):
                ln = f"{tag}<{len(ln) - len(tag)} chars, not logged>"
        out.append(ln)
    return "\n".join(out)


def transport_params(value):
    return dict(p.split("=", 1) for p in value.split(";") if "=" in p)


# ---------------------------------------------------------------- capture

def norm_ip(addr):
    """Strip any %scope and unwrap IPv4-mapped IPv6 so 4-byte senders compare and pack as IPv4."""
    ip = ipaddress.ip_address(addr.split("%")[0])
    if ip.version == 6 and ip.ipv4_mapped:
        ip = ip.ipv4_mapped
    return str(ip)


def _ip_checksum(hdr):
    s = sum(struct.unpack(">10H", hdr))
    s = (s & 0xFFFF) + (s >> 16)
    return ~((s & 0xFFFF) + (s >> 16)) & 0xFFFF


class PcapWriter:
    """Classic microsecond pcap with synthesized Ethernet/IP/UDP; payload kept to SNAP_PAYLOAD bytes."""

    def __init__(self, path, hw):
        self.f = open(path, "wb")
        self.hw = hw
        self.f.write(struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1))

    def write(self, wall_ns, src, sport, dst, dport, payload):
        snap = payload[:SNAP_PAYLOAD]
        udp = struct.pack(">HHHH", sport, dport, 8 + len(payload), 0)
        s, d = ipaddress.ip_address(src), ipaddress.ip_address(dst)
        if s.version == 4 and d.version == 4:
            hdr = struct.pack(">BBHHHBBH4s4s", 0x45, 0, 28 + len(payload), 0, 0x4000, 64, 17, 0,
                              s.packed, d.packed)
            hdr = hdr[:10] + struct.pack(">H", _ip_checksum(hdr)) + hdr[12:]
            etype, full = 0x0800, 28 + len(payload)
        else:
            s6 = s.packed if s.version == 6 else ipaddress.IPv6Address("::ffff:" + str(s)).packed
            d6 = d.packed if d.version == 6 else ipaddress.IPv6Address("::ffff:" + str(d)).packed
            hdr = struct.pack(">IHBB", 6 << 28, 8 + len(payload), 17, 64) + s6 + d6
            etype, full = 0x86DD, 48 + len(payload)
        frame = self.hw + b"\x02\x00\x00\x00\x00\x01" + struct.pack(">H", etype) + hdr + udp + snap
        sec, usec = divmod(wall_ns // 1000, 1_000_000)
        self.f.write(struct.pack("<IIII", sec, usec, len(frame), 14 + full) + frame)

    def flush(self):
        self.f.flush()

    def close(self):
        self.f.close()


def ntp_now():
    t = time.time() + NTP_EPOCH
    return (int(t) << 32) | int((t % 1) * (1 << 32))


def ntp_to_s(v):
    return (v >> 32) + (v & 0xFFFFFFFF) / (1 << 32)


# ---------------------------------------------------------------- session

class Session:
    def __init__(self, index, conn, sender, local, out_dir, hw, t_start, family="IPv4"):
        self.index, self.conn, self.sender, self.local = index, conn, sender, local
        self.family = family
        self.t_start, self.t_end, self.end_reason = t_start, None, None
        self.pcap_path = os.path.join(out_dir, f"session-{index:02d}.pcap")
        self.pcap = PcapWriter(self.pcap_path, hw)
        self.user_agent = self.dacp_id = self.active_remote = None
        self.sdp = {}
        self.sender_control = self.sender_timing = None
        self.audio = []
        self.sizes = []
        self.sync = self.retrans = self.other_ctrl = 0
        self.timing_sent = 0
        self.timing_due = []
        self.rtt = []
        self.volume = None
        self.events = []
        self.seg_cache = {}
        self.analysis = None
        self.report_text = None

    def live(self):
        """(packets, current lead, worst lead after 100 ms) using raop_pacing's own segment logic."""
        if not self.audio:
            return 0, None, None
        segs = rp.split_segments(self.audio)
        worst = None
        for i, seg in enumerate(segs):
            last = i == len(segs) - 1
            if last or i not in self.seg_cache:
                self.seg_cache[i] = rp.analyze_segment(seg, i + 1)
            m = self.seg_cache[i]["max_lead_after"]
            if m is not None:
                worst = m if worst is None else max(worst, m)
        return len(self.audio), self.seg_cache[len(segs) - 1]["series"][-1][1], worst

    def summary(self, t0):
        a = self.analysis
        out = {
            "index": self.index, "sender": self.sender, "family": self.family, "user_agent": self.user_agent,
            "dacp_id": self.dacp_id, "active_remote": self.active_remote,
            "start_s": round(self.t_start - t0, 3),
            "end_s": None if self.t_end is None else round(self.t_end - t0, 3),
            "end_reason": self.end_reason, "announce": self.sdp, "volume_last": self.volume,
            "pcap": self.pcap_path, "audio_packets": len(self.audio),
            "control": {"sync": self.sync, "retransmit": self.retrans, "other": self.other_ctrl},
            "timing": {"requests_sent": self.timing_sent, "replies": len(self.rtt),
                       "rtt_min_ms": round(min(self.rtt) * 1000, 3) if self.rtt else None,
                       "rtt_median_ms": round(statistics.median(self.rtt) * 1000, 3) if self.rtt else None},
            "events": self.events,
        }
        if self.sizes:
            out["payload_bytes"] = {"min": min(self.sizes), "mean": round(statistics.fmean(self.sizes), 1),
                                    "max": max(self.sizes)}
        if a is not None:
            ms = lambda v: None if v is None else round(v * 1000, 3)  # noqa: E731
            out["analysis"] = {
                "verdict": "UNUSABLE" if a["max_lead_after"] is None else ("PASS" if a["pass"] else "FAIL"),
                "packet_rate": a["rate"], "max_lead_ms": ms(a["max_lead"]),
                "max_lead_after_100ms_ms": ms(a["max_lead_after"]),
                "lead_at_3s_ms": ms(a["segments"][0]["lead_at_3s"]),
                "iat_mean_ms": a["iat_mean"], "iat_p99_ms": a["iat_p99"], "iat_max_ms": a["iat_max"],
                "gaps": a["gaps"], "reorder": a["reorder"], "dups": a["dups"],
                "segments": [{k: (ms(v) if k.startswith(("max_lead", "lead_")) else v)
                              for k, v in g.items() if k != "series"} for g in a["segments"]],
            }
        elif self.report_text:
            out["analysis"] = {"verdict": "UNUSABLE", "error": self.report_text}
        return out


# ---------------------------------------------------------------- receiver

class Receiver:
    def __init__(self, args, key):
        self.args, self.key = args, key
        self.hw = bytes.fromhex(args.hw.replace(":", ""))
        self.t0 = time.monotonic()
        self.wall0_ns = time.time_ns() - time.monotonic_ns()
        stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
        self.out_dir = os.path.join(args.out, f"run-{stamp}-{os.getpid()}")
        os.makedirs(self.out_dir, exist_ok=True)
        self.transcript = open(os.path.join(self.out_dir, "rtsp_transcript.txt"), "w")
        self.lock = threading.RLock()
        self.stop = threading.Event()
        self.session = None
        self.sessions = []
        self.orphans = 0
        self.volume = -15.0
        self.threads = []

    # -- sockets

    def open(self):
        self.v4 = self.args.ipv4_only
        self.listener = self._bind_tcp(self.args.port)
        self.port = self.listener.getsockname()[1]
        self.audio_sock, self.control_sock, self.timing_sock = (self._bind_udp() for _ in range(3))
        self.udp_ports = {s.getsockname()[1]: name for s, name in
                          ((self.audio_sock, "audio"), (self.control_sock, "control"), (self.timing_sock, "timing"))}

    def _bind_tcp(self, port):
        candidates = [port] if port else list(PORT_SCAN)
        for p in candidates:
            if p in RESERVED_PORTS:
                raise SystemExit(f"error: port {p} is used by macOS's own AirPlay Receiver; pick another")
            s = socket.socket(socket.AF_INET if self.v4 else socket.AF_INET6, socket.SOCK_STREAM)
            if not self.v4:
                s.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
            try:
                s.bind(("0.0.0.0" if self.v4 else "::", p))
            except OSError:
                s.close()
                continue
            s.listen(4)
            return s
        raise SystemExit(f"error: no free TCP port in {candidates[0]}..{candidates[-1]}")

    def _bind_udp(self):
        s = socket.socket(socket.AF_INET if self.v4 else socket.AF_INET6, socket.SOCK_DGRAM)
        if not self.v4:
            s.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        s.bind(("0.0.0.0" if self.v4 else "::", 0))
        return s

    # -- logging

    def now(self):
        return time.monotonic() - self.t0

    def say(self, text):
        print(f"[{self.now():8.3f}] {text}", flush=True)

    def log(self, direction, peer, text):
        with self.lock:
            self.transcript.write(f"[{self.now():9.3f}] {direction} {peer}\n{text.rstrip()}\n\n")
            self.transcript.flush()

    @staticmethod
    def body_text(headers, body):
        ctype = next((v for k, v in headers if k.lower() == "content-type"), "")
        if not body:
            return ""
        if ctype.startswith("text/"):
            return body.decode("utf-8", "replace")
        if ctype == "application/sdp":
            return redact_sdp(body.decode("utf-8", "replace"))
        return f"<{len(body)} bytes {ctype or 'binary'}, not logged>"

    # -- RTSP

    def serve(self, duration=None):
        for fn in (self._udp_loop, self._tick_loop):
            t = threading.Thread(target=fn, daemon=True)
            t.start()
            self.threads.append(t)
        deadline = None if not duration else time.monotonic() + duration
        while not self.stop.is_set():
            if deadline and time.monotonic() >= deadline:
                self.say(f"--duration {duration} s reached")
                break
            try:
                r, _w, _x = select.select([self.listener], [], [], 0.2)
            except OSError:
                if self.stop.is_set():
                    return
                raise
            if r:
                conn, peer = self.listener.accept()
                t = threading.Thread(target=self._conn_loop, args=(conn, peer), daemon=True)
                t.start()

    def _conn_loop(self, conn, peer):
        sender = norm_ip(peer[0])
        local = norm_ip(conn.getsockname()[0])
        if self.args.ip:
            local = self.args.ip
        tag = f"{sender}:{peer[1]}"
        family = "IPv4" if ipaddress.ip_address(sender).version == 4 else "IPv6"
        self.say(f"RTSP connection from {tag} [{family}] (receiver address as seen by sender: {local})")
        parser = RtspParser()
        reason = "connection closed"
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            while not self.stop.is_set():
                r, _w, _x = select.select([conn], [], [], 0.5)
                if not r:
                    continue
                data = conn.recv(65536)
                if not data:
                    break
                for req in parser.feed(data):
                    if self._handle(conn, sender, local, tag, family, req):
                        reason = "TEARDOWN"
                        return
        except (OSError, ValueError) as e:
            reason = f"connection error: {e}"
            self.say(f"RTSP {tag}: {reason}")
        finally:
            self._end_session_for(conn, reason)
            try:
                conn.close()
            except OSError:
                pass
            self.say(f"RTSP connection from {tag} closed")

    def _handle(self, conn, sender, local, tag, family, req):
        head = f"{req.method} {req.uri} {req.version}\n" + "\n".join(f"{k}: {v}" for k, v in req.headers)
        self.log("<<<", tag, head + "\n\n" + self.body_text(req.headers, req.body))
        status, extra, body, ctype, note = 200, [], b"", None, ""
        sess = self._session_for(conn)
        m = req.method

        challenge = req.get("Apple-Challenge")
        delay = 0.0
        if challenge:
            extra.append(("Apple-Response", apple_response(self.key, challenge, local, self.hw,
                                                           self.args.bad_response)))
            note = " (Apple-Challenge answered{})".format(", wrong signature" if self.args.bad_response else "")
            delay += self.args.options_delay
        if m == "ANNOUNCE":
            delay += self.args.announce_delay
        if m == "OPTIONS":
            extra.append(("Public", PUBLIC))
        elif m == "ANNOUNCE":
            sess = self._new_session(conn, sender, local, req, family)
            sess.sdp = parse_sdp(req.body)
            sd = sess.sdp
            note += (f" codec={sd['codec']} fmtp={sd['fmtp']} rsaaeskey={'yes' if sd['rsaaeskey'] else 'no'}"
                     f" aesiv={'yes' if sd['aesiv'] else 'no'}")
        elif m == "SETUP":
            if sess is None:
                sess = self._new_session(conn, sender, local, req, family)
            tp = transport_params(req.get("Transport", ""))
            sess.sender_control = int(tp["control_port"]) if "control_port" in tp else None
            sess.sender_timing = int(tp["timing_port"]) if "timing_port" in tp else None
            ports = {v: k for k, v in self.udp_ports.items()}
            extra += [("Transport", f"RTP/AVP/UDP;unicast;mode=record;server_port={ports['audio']};"
                                    f"control_port={ports['control']};timing_port={ports['timing']}"),
                      ("Session", "1")]
            if sess.sender_timing and not self.args.no_timing:
                now = time.monotonic()
                sess.timing_due = [now + d for d in TIMING_FIRST]
            note += (f" sender control_port={sess.sender_control} timing_port={sess.sender_timing};"
                     f" ours audio={ports['audio']} control={ports['control']} timing={ports['timing']}")
        elif m == "RECORD":
            extra.append(("Audio-Latency", str(self.args.latency)))
            note += f" RTP-Info: {req.get('RTP-Info')}"
        elif m == "FLUSH":
            note += f" RTP-Info: {req.get('RTP-Info')}"
        elif m == "SET_PARAMETER":
            note += self._set_parameter(sess, req)
        elif m == "GET_PARAMETER":
            asked = req.body.decode("utf-8", "replace")
            if "volume" in asked:
                body, ctype = f"volume: {self.volume:.6f}\r\n".encode(), "text/parameters"
        elif m == "TEARDOWN":
            extra.append(("Connection", "close"))
        elif m == "POST" and req.uri == "/feedback":
            pass
        elif m not in ("PAUSE",):
            status = 501
        if sess is not None:
            sess.events.append({"t": round(self.now(), 3), "method": m, "status": status})
        reason = {200: "OK", 501: "Not Implemented"}[status]
        lines = [f"RTSP/1.0 {status} {reason}", f"CSeq: {req.get('CSeq', '0')}",
                 "Server: AirTunes/105.1", "Audio-Jack-Status: connected; type=analog"] \
            + [f"{k}: {v}" for k, v in extra]
        if body:
            lines += [f"Content-Type: {ctype}", f"Content-Length: {len(body)}"]
        reply = ("\r\n".join(lines) + "\r\n\r\n").encode() + body
        if delay > 0:
            # Stands in for the firmware's RSA time: the request is held, the connection stays open.
            self.say(f"RTSP {m}: holding the reply {delay:.3f} s")
            time.sleep(delay)
            note += f" (reply held {delay:.3f} s)"
            if sess is not None:
                sess.events[-1]["held_s"] = delay
        conn.sendall(reply)
        self.log(">>>", tag, "\n".join(lines) + ("\n\n" + body.decode() if body else ""))
        self.say(f"RTSP {m} {req.uri} -> {status}{note}")
        return m == "TEARDOWN"

    def _set_parameter(self, sess, req):
        ctype = req.get("Content-Type", "")
        if ctype != "text/parameters":
            return f" {ctype} {len(req.body)} bytes"
        note = ""
        for ln in req.body.decode("utf-8", "replace").splitlines():
            k, _sep, v = ln.partition(":")
            k, v = k.strip(), v.strip()
            if k == "volume":
                try:
                    self.volume = float(v)
                except ValueError:
                    pass
                if sess:
                    sess.volume = self.volume
            note += f" {k}={v}"
        return note

    def _session_for(self, conn):
        with self.lock:
            s = self.session
            return s if s is not None and s.conn is conn else None

    def _new_session(self, conn, sender, local, req, family):
        with self.lock:
            old = self.session
        if old is not None:
            self._end_session(old, "replaced by a new ANNOUNCE")
            if old.conn is not conn:
                try:
                    old.conn.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
        with self.lock:
            s = Session(len(self.sessions) + 1, conn, sender, local, self.out_dir, self.hw, time.monotonic(), family)
            s.user_agent = req.get("User-Agent")
            s.dacp_id, s.active_remote = req.get("DACP-ID"), req.get("Active-Remote")
            self.sessions.append(s)
            self.session = s
        self.say(f"session {s.index} started, sender {sender} ({family}), user agent {s.user_agent!r}")
        return s

    def _end_session_for(self, conn, reason):
        s = self._session_for(conn)
        if s is not None:
            self._end_session(s, reason)

    def _end_session(self, s, reason):
        with self.lock:
            if self.session is s:
                self.session = None
            if s.t_end is not None:
                return
            s.t_end, s.end_reason = time.monotonic(), reason
            s.pcap.close()
        self.say(f"session {s.index} ended ({reason}); analysing {s.pcap_path}")
        try:
            s.analysis = rp.analyze(s.pcap_path)
            s.report_text = rp.report(s.analysis)
        except rp.InputError as e:
            s.report_text = f"no usable audio: {e}"
        print(s.report_text, flush=True)
        self.write_summary()

    # -- UDP

    def _udp_loop(self):
        socks = [self.audio_sock, self.control_sock, self.timing_sock]
        while not self.stop.is_set():
            try:
                ready, _w, _x = select.select(socks, [], [], 0.2)
            except OSError:
                return
            for sock in ready:
                try:
                    data, peer = sock.recvfrom(4096)
                except OSError:
                    continue
                t = time.monotonic_ns()
                self._datagram(sock, data, peer, t)

    def _datagram(self, sock, data, peer, t_ns):
        src = norm_ip(peer[0])
        local_port = sock.getsockname()[1]
        kind = self.udp_ports[local_port]
        with self.lock:
            s = self.session
            if s is None:
                self.orphans += 1
                return
            if kind == "timing":
                self._timing(s, sock, data, peer)
                return
            s.pcap.write(self.wall0_ns + t_ns, src, peer[1], s.local, local_port, data)
            if len(data) < 12 or data[0] >> 6 != 2 or src != s.sender:
                return
            pt = data[1] & 0x7F
            if kind == "audio" and pt == rp.PT_AUDIO:
                seq, ts = struct.unpack(">HI", data[2:8])
                s.audio.append((t_ns / 1e9 - self.t0, seq, ts, bool(data[1] & 0x80)))
                s.sizes.append(len(data))
            elif kind == "control" and pt == rp.PT_SYNC:
                s.sync += 1
            elif kind == "control" and pt == rp.PT_RETRANS:
                s.retrans += 1
            else:
                s.other_ctrl += 1

    def _timing(self, s, sock, data, peer):
        if len(data) < 32:
            return
        if data[1] & 0x7F == 0x53:
            origin, recv, xmit = struct.unpack(">QQQ", data[8:32])
            rtt = (ntp_to_s(ntp_now()) - ntp_to_s(origin)) - (ntp_to_s(xmit) - ntp_to_s(recv))
            s.rtt.append(max(rtt, 0.0))
            if len(s.rtt) == 1:
                self.say(f"timing reply from sender, round trip {rtt * 1000:.2f} ms")
        elif data[1] & 0x7F == 0x52:
            now = ntp_now()
            reply = bytes([0x80, 0xD3]) + data[2:8] + data[24:32] + struct.pack(">QQ", now, now)
            sock.sendto(reply, peer)

    def _tick_loop(self):
        last_status = time.monotonic()
        last_key = (0, 0)
        while not self.stop.wait(0.05):
            now = time.monotonic()
            with self.lock:
                s = self.session
                if s is not None and s.timing_due and now >= s.timing_due[0]:
                    s.timing_due.pop(0)
                    if not s.timing_due:
                        s.timing_due.append(now + TIMING_EVERY)
                    req = bytes([0x80, 0xD2, 0x00, 0x07]) + b"\x00" * 20 + struct.pack(">Q", ntp_now())
                    try:
                        self.timing_sock.sendto(req, (s.sender, s.sender_timing))
                        s.timing_sent += 1
                    except OSError as e:
                        self.say(f"timing request failed: {e}")
            if now - last_status < 1.0:
                continue
            last_status = now
            with self.lock:
                s = self.session
                if s is None:
                    continue
                n, lead, worst = s.live()
                rate = n - (last_key[1] if last_key[0] == s.index else 0)
                last_key = (s.index, n)
            if rate == 0:
                continue
            fmt = rp.fmt
            self.say(f"session {s.index}: audio {n} pkt ({rate}/s), sync {s.sync}, retx {s.retrans} | "
                     f"lead now {fmt(lead)}, worst after first 100 ms {fmt(worst)}")

    # -- output

    def write_summary(self):
        with self.lock:
            data = {
                "receiver": {"name": self.args.name, "hw": self.args.hw, "rtsp_port": self.port,
                             "ipv4_only": self.v4, "listener_family": self.listener.family.name,
                             "udp_ports": {v: k for k, v in self.udp_ports.items()},
                             "timing_requests": not self.args.no_timing, "audio_latency": self.args.latency,
                             "options_delay_s": self.args.options_delay,
                             "announce_delay_s": self.args.announce_delay,
                             "bad_response": self.args.bad_response, "txt_overrides": self.args.txt or []},
                "orphan_datagrams": self.orphans,
                "sessions": [s.summary(self.t0) for s in self.sessions],
            }
        with open(os.path.join(self.out_dir, "summary.json"), "w") as f:
            json.dump(data, f, indent=2, default=str)

    def close(self):
        self.stop.set()
        with self.lock:
            s = self.session
        if s is not None:
            self._end_session(s, "receiver stopped")
        for sock in (self.listener, self.audio_sock, self.control_sock, self.timing_sock):
            sock.close()
        for t in self.threads:
            t.join(timeout=1)
        self.write_summary()
        self.transcript.close()

    def exit_code(self):
        done = [s.analysis for s in self.sessions if s.analysis and s.analysis["max_lead_after"] is not None]
        if not done:
            return 2
        return 0 if all(a["pass"] for a in done) else 1


# ---------------------------------------------------------------- mDNS

class Advertiser:
    """Runs `dns-sd -R` (or `-P` with a proxy host) behind a shell that kills it when our stdin closes."""
    SCRIPT = 'dns-sd "$@" & p=$!; trap \'kill $p 2>/dev/null\' EXIT HUP INT TERM; read _; exit 0'

    def __init__(self, instance, port, txt, say, proxy=None):
        """proxy is (host, ipv4) so the service resolves to a host with only that A record."""
        head = ["-R", instance, "_raop._tcp", "local", str(port)]
        if proxy:
            head = ["-P", instance, "_raop._tcp", "local", str(port), proxy[0], proxy[1]]
        self.args = head + [f"{k}={v}" for k, v in txt]
        self.say = say
        self.proc = None

    def start(self):
        self.proc = subprocess.Popen(["/bin/sh", "-c", self.SCRIPT, "sh"] + self.args,
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True, start_new_session=True)
        threading.Thread(target=self._pump, daemon=True).start()

    def _pump(self):
        for line in self.proc.stdout:
            line = line.strip()
            if line and not line.startswith(("Registering Service", "DATE:")) and "STARTING" not in line:
                self.say(f"dns-sd: {line}")

    def stop(self):
        if self.proc is None or self.proc.poll() is not None:
            return
        try:
            self.proc.stdin.close()
            self.proc.wait(timeout=3)
        except (OSError, subprocess.TimeoutExpired):
            self.proc.kill()
            self.proc.wait()
        self.say("mDNS registration withdrawn")


# ---------------------------------------------------------------- main

def guess_ip(iface):
    for name in [iface] if iface else ["en0", "en1"]:
        try:
            ip = subprocess.run(["ipconfig", "getifaddr", name], capture_output=True,
                                text=True, timeout=2).stdout.strip()
        except (OSError, subprocess.TimeoutExpired):
            ip = ""
        if ip:
            return ip, name
    return None, None


def firewall_hint():
    try:
        out = subprocess.run(["/usr/libexec/ApplicationFirewall/socketfilterfw", "--getglobalstate"],
                             capture_output=True, text=True, timeout=2).stdout
    except (OSError, subprocess.TimeoutExpired):
        return "unknown"
    return "on" if "enabled" in out else ("off" if "disabled" in out else "unknown")


def build_txt(overrides):
    txt = dict(DEFAULT_TXT)
    for item in overrides or []:
        k, _sep, v = item.partition("=")
        if v:
            txt[k] = v
        else:
            txt.pop(k, None)
    return list(txt.items())


def parse_args(argv):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--name", help=f"name shown in the AirPlay list (default '{DEFAULT_NAME}', "
                    f"'{DEFAULT_NAME_V4}' with --ipv4-only)")
    ap.add_argument("--port", type=int, default=0, help="RTSP TCP port (default: first free in 5100-5199)")
    ap.add_argument("--out", default=os.environ.get("RAOP_STUB_OUT", SCRATCH),
                    help="output directory; each run gets its own subdirectory")
    ap.add_argument("--key", default=DEFAULT_KEY, help="RSA private key PEM for the Apple-Response (default: %(default)s)")
    ap.add_argument("--iface", help="interface to report the receiver address for (default en0, en1)")
    ap.add_argument("--ip", help="receiver address to use in the Apple-Response instead of the socket's")
    ap.add_argument("--hw", help=f"hardware address advertised and signed (default {DEFAULT_HW}, "
                    f"{DEFAULT_HW_V4} with --ipv4-only)")
    ap.add_argument("--ipv4-only", action="store_true",
                    help=f"IPv4 sockets only, advertised by proxy as {V4_HOST} with no AAAA record")
    ap.add_argument("--no-timing", action="store_true", help="do not send timing requests to the sender")
    ap.add_argument("--no-advertise", action="store_true", help="skip the mDNS registration (tests)")
    ap.add_argument("--latency", type=int, default=11025, help="Audio-Latency frames in the RECORD reply")
    ap.add_argument("--txt", action="append", metavar="KEY=VALUE",
                    help="override a TXT record; KEY= removes it (repeatable)")
    ap.add_argument("--duration", type=float, help="stop after this many seconds")
    ap.add_argument("--options-delay", type=float, default=0.0, metavar="SECONDS",
                    help="hold every reply that carries an Apple-Response this long (the signing time)")
    ap.add_argument("--announce-delay", type=float, default=0.0, metavar="SECONDS",
                    help="hold the ANNOUNCE reply this long (the key unwrap time)")
    ap.add_argument("--bad-response", action="store_true",
                    help="answer Apple-Challenge with a well-formed but wrong signature")
    args = ap.parse_args(argv)
    if args.options_delay < 0 or args.announce_delay < 0:
        ap.error("delays must not be negative")
    args.name = args.name or (DEFAULT_NAME_V4 if args.ipv4_only else DEFAULT_NAME)
    args.hw = args.hw or (DEFAULT_HW_V4 if args.ipv4_only else DEFAULT_HW)
    if len(bytes.fromhex(args.hw.replace(":", ""))) != 6:
        ap.error("--hw needs 6 bytes")
    return args


def main(argv=None):
    args = parse_args(argv)
    try:
        key = load_key(args.key)
    except RsaKeyError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    rx = Receiver(args, key)
    rx.open()
    ip, iface = (args.ip, None) if args.ip else guess_ip(args.iface)
    instance = args.hw.replace(":", "").upper() + "@" + args.name
    rx.say(f"key: RSA-{key.n.bit_length()}, loaded from {args.key}")
    rx.say(f"receiver '{instance}' RTSP port {rx.port}, UDP "
           + ", ".join(f"{v} {k}" for k, v in rx.udp_ports.items()))
    rx.say(f"address family: {'IPv4 only' if args.ipv4_only else 'IPv4 and IPv6'}"
           f"{f', proxy host {V4_HOST}' if args.ipv4_only and not args.no_advertise else ''}")
    if args.options_delay or args.announce_delay or args.bad_response:
        rx.say(f"stage 0 test: Apple-Response reply held {args.options_delay:.3f} s, ANNOUNCE reply held "
               f"{args.announce_delay:.3f} s, signature {'WRONG' if args.bad_response else 'correct'}")
    if args.txt:
        rx.say("TXT overrides: " + " ".join(args.txt))
    rx.say(f"this Mac: {ip or 'address unknown'}{f' on {iface}' if iface else ''}; "
           f"firewall {firewall_hint()}; output {rx.out_dir}")
    adv = None
    signal.signal(signal.SIGTERM, lambda *_a: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        if not args.no_advertise:
            if args.ipv4_only and not ip:
                print("error: --ipv4-only needs an IPv4 address; use --ip or --iface", file=sys.stderr)
                return 2
            adv = Advertiser(instance, rx.port, build_txt(args.txt), rx.say,
                             (V4_HOST, ip) if args.ipv4_only else None)
            adv.start()
        rx.say("ready: pick this receiver in the AirPlay list; Ctrl-C to stop")
        rx.serve(args.duration)
    except KeyboardInterrupt:
        rx.say("stopping")
    finally:
        if adv:
            adv.stop()
        rx.close()
    for s in rx.sessions:
        verdict = (s.summary(rx.t0).get("analysis") or {}).get("verdict", "UNUSABLE")
        print(f"session {s.index}: {verdict}  ({s.pcap_path})")
    print(f"transcript and summary.json in {rx.out_dir}", flush=True)
    return rx.exit_code()


if __name__ == "__main__":
    sys.exit(main())
