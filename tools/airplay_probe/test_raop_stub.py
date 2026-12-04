import base64
import contextlib
import io
import json
import os
import random
import socket
import struct
import sys
import tempfile
import threading
import time
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import raop_pacing as rp  # noqa: E402
import raop_stub as stub  # noqa: E402

FPP, RATE = 352, 44100
PKT_S = FPP / RATE


# ---------------------------------------------------------------- throwaway key

def _is_prime(n, rng):
    if n < 2:
        return False
    for p in (2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37):
        if n % p == 0:
            return n == p
    d, r = n - 1, 0
    while d % 2 == 0:
        d, r = d // 2, r + 1
    for _ in range(24):
        x = pow(rng.randrange(2, n - 1), d, n)
        if x in (1, n - 1):
            continue
        for _ in range(r - 1):
            x = pow(x, 2, n)
            if x == n - 1:
                break
        else:
            return False
    return True


def _prime(bits, rng, e):
    while True:
        c = rng.getrandbits(bits) | (3 << (bits - 2)) | 1
        if (c - 1) % e and _is_prime(c, rng):
            return c


def _der_len(n):
    if n < 0x80:
        return bytes([n])
    b = n.to_bytes((n.bit_length() + 7) // 8, "big")
    return bytes([0x80 | len(b)]) + b


def _der_int(v):
    b = v.to_bytes(v.bit_length() // 8 + 1, "big")
    return b"\x02" + _der_len(len(b)) + b


def make_test_key(path, bits=1024, seed=1234):
    """Write a non-secret PKCS#1 PEM made here, so the real AirPort key never enters tests."""
    rng = random.Random(seed)
    e = 65537
    p, q = _prime(bits // 2, rng, e), _prime(bits // 2, rng, e)
    lam = (p - 1) * (q - 1) // stub._gcd(p - 1, q - 1)
    d = pow(e, -1, lam)
    body = b"".join(_der_int(v) for v in (0, p * q, e, d, p, q, d % (p - 1), d % (q - 1), pow(q, -1, p)))
    der = b"\x30" + _der_len(len(body)) + body
    b64 = base64.b64encode(der).decode()
    with open(path, "w") as f:
        f.write("-----BEGIN RSA PRIVATE KEY-----\n")
        f.write("\n".join(b64[i:i + 64] for i in range(0, len(b64), 64)))
        f.write("\n-----END RSA PRIVATE KEY-----\n")
    return p * q, e


# ---------------------------------------------------------------- synthetic sender

def rtp(seq, ts, marker=False, size=200):
    return struct.pack(">BBHII", 0x80, 0x60 | (0x80 if marker else 0), seq & 0xFFFF, ts & 0xFFFFFFFF, 7) \
        + bytes(size - 12)


class Sender:
    def __init__(self, port, split=None):
        self.tcp = socket.create_connection(("127.0.0.1", port))
        self.tcp.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.cseq = 0
        self.split = split
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.ctrl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.timing = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for s in (self.udp, self.ctrl, self.timing):
            s.bind(("127.0.0.1", 0))
        self.timing.settimeout(0.1)
        self.timing_requests = 0
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._timing_loop, daemon=True)
        self.thread.start()
        self.ports = None

    def _timing_loop(self):
        while not self.stop.is_set():
            try:
                data, peer = self.timing.recvfrom(64)
            except (socket.timeout, OSError):
                continue
            if len(data) == 32 and data[1] == 0xD2:
                self.timing_requests += 1
                now = stub.ntp_now()
                self.timing.sendto(b"\x80\xd3\x00\x07" + bytes(4) + data[24:32] + struct.pack(">QQ", now, now), peer)

    def request(self, method, uri="rtsp://127.0.0.1/1", headers=(), body=b""):
        self.cseq += 1
        lines = [f"{method} {uri} RTSP/1.0", f"CSeq: {self.cseq}", "User-Agent: TestSender/1.0"]
        lines += [f"{k}: {v}" for k, v in headers]
        if body:
            lines.append(f"Content-Length: {len(body)}")
        raw = ("\r\n".join(lines) + "\r\n\r\n").encode() + body
        cuts = sorted(set(self.split(raw))) if self.split else []
        for a, b in zip([0] + cuts, cuts + [len(raw)]):
            self.tcp.sendall(raw[a:b])
            if self.split:
                time.sleep(0.01)
        return self._read_reply()

    def _read_reply(self):
        buf = b""
        while b"\r\n\r\n" not in buf:
            chunk = self.tcp.recv(4096)
            if not chunk:
                raise ConnectionError("closed")
            buf += chunk
        head, _sep, rest = buf.partition(b"\r\n\r\n")
        lines = head.decode().split("\r\n")
        hdr = dict(ln.split(": ", 1) for ln in lines[1:])
        n = int(hdr.get("Content-Length", 0))
        while len(rest) < n:
            rest += self.tcp.recv(4096)
        return int(lines[0].split()[1]), hdr, rest

    def handshake(self, challenge=None):
        hdrs = [("Apple-Challenge", challenge)] if challenge else []
        opt = self.request("OPTIONS", "*", hdrs)
        sdp = (b"v=0\r\no=iTunes 1 0 IN IP4 127.0.0.1\r\ns=iTunes\r\nm=audio 0 RTP/AVP 96\r\n"
               b"a=rtpmap:96 AppleLossless\r\na=fmtp:96 352 0 16 40 10 14 2 255 0 0 44100\r\n"
               b"a=rsaaeskey:QUJDREVGR0hJSktMTU5PUA\r\na=aesiv:MDEyMzQ1Njc4OWFiY2RlZg\r\n")
        ann = self.request("ANNOUNCE", headers=[("Content-Type", "application/sdp")], body=sdp)
        tp = (f"RTP/AVP/UDP;unicast;interleaved=0-1;mode=record;control_port={self.ctrl.getsockname()[1]};"
              f"timing_port={self.timing.getsockname()[1]}")
        setup = self.request("SETUP", headers=[("Transport", tp)])
        self.ports = stub.transport_params(setup[1]["Transport"])
        rec = self.request("RECORD", headers=[("Range", "npt=0-"), ("RTP-Info", "seq=100;rtptime=1000")])
        return opt, ann, setup, rec

    def send_audio(self, seconds, seq, ts, burst_s=0.0):
        """Send burst_s of audio at once, then the rest at real-time rate."""
        dest = ("127.0.0.1", int(self.ports["server_port"]))
        nb, n = int(burst_s / PKT_S), int(seconds / PKT_S)
        t0 = time.monotonic()
        for k in range(n):
            due = t0 + max(0, k - nb) * PKT_S
            while (left := due - time.monotonic()) > 0:
                time.sleep(min(0.002, left))
            self.udp.sendto(rtp(seq + k, ts + k * FPP, marker=k == 0), dest)
        return seq + n, ts + n * FPP

    def control(self, pkt):
        self.ctrl.sendto(pkt, ("127.0.0.1", int(self.ports["control_port"])))

    def close(self):
        self.stop.set()
        self.thread.join()
        for s in (self.tcp, self.udp, self.ctrl, self.timing):
            s.close()


# ---------------------------------------------------------------- tests

class StubTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.key_path = os.path.join(cls.tmp.name, "test_key.pem")
        cls.n, cls.e = make_test_key(cls.key_path)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def start(self, *extra):
        out = tempfile.mkdtemp(dir=self.tmp.name)
        args = stub.parse_args(["--no-advertise", "--key", self.key_path, "--out", out, *extra])
        self.log = io.StringIO()
        redirect = contextlib.redirect_stdout(self.log)
        redirect.__enter__()
        self.addCleanup(redirect.__exit__, None, None, None)
        rx = stub.Receiver(args, stub.load_key(self.key_path))
        rx.open()
        t = threading.Thread(target=rx.serve, daemon=True)
        t.start()
        self.addCleanup(lambda: (rx.stop.set(), t.join(2), rx.close()))
        return rx

    def wait_ended(self, rx, count):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            done = [s for s in rx.sessions if s.report_text]
            if len(done) >= count:
                return done[count - 1]
            time.sleep(0.05)
        self.fail("session did not end")

    def check_apple_response(self, challenge_raw, resp, hw):
        sig = int.from_bytes(stub.b64_lenient(resp), "big")
        em = pow(sig, self.e, self.n).to_bytes(128, "big")
        msg = challenge_raw + bytes([127, 0, 0, 1]) + hw
        msg += bytes(32 - len(msg))
        self.assertEqual(em, b"\x00\x01" + b"\xff" * (128 - 3 - 32) + b"\x00" + msg)
        self.assertNotIn("=", resp)

    def test_full_session_paced_then_burst(self):
        rx = self.start()
        snd = Sender(rx.port)
        self.addCleanup(snd.close)
        raw = os.urandom(16)
        opt, ann, setup, rec = snd.handshake(base64.b64encode(raw).decode().rstrip("="))
        self.assertEqual(opt[0], 200)
        self.assertIn("ANNOUNCE", opt[1]["Public"])
        self.check_apple_response(raw, opt[1]["Apple-Response"], rx.hw)
        self.assertEqual(ann[0], 200)
        self.assertEqual(setup[1]["Session"], "1")
        self.assertEqual(rec[1]["Audio-Latency"], "11025")

        seq, ts = snd.send_audio(1.5, 100, 1000)
        snd.control(struct.pack(">BBHI", 0x80, 0xD4, 7, ts) + bytes(12))
        snd.control(b"\x80\xd6\x00\x01" + rtp(seq - 3, ts - 3 * FPP))
        self.assertEqual(snd.request("FLUSH", headers=[("RTP-Info", f"seq={seq};rtptime={ts}")])[0], 200)
        time.sleep(0.3)
        snd.send_audio(0.6, seq, ts + 44100 * 5)
        self.assertEqual(snd.request("SET_PARAMETER", headers=[("Content-Type", "text/parameters")],
                                     body=b"volume: -20.500000\r\n")[0], 200)
        code, hdr, body = snd.request("GET_PARAMETER", headers=[("Content-Type", "text/parameters")],
                                      body=b"volume\r\n")
        self.assertEqual(body, b"volume: -20.500000\r\n")
        self.assertEqual(snd.request("TEARDOWN")[0], 200)
        s1 = self.wait_ended(rx, 1)
        self.assertTrue(s1.analysis["pass"], s1.report_text)
        self.assertEqual([g["reason"] for g in s1.analysis["segments"]], ["start", "marker"])
        self.assertEqual(s1.analysis["retrans"], 1)
        self.assertEqual(s1.analysis["syncs"], 1)
        self.assertGreater(snd.timing_requests, 0)
        self.assertTrue(s1.rtt)

        independent = rp.analyze(s1.pcap_path)
        self.assertEqual(independent["packets"], s1.analysis["packets"])
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(rp.main([s1.pcap_path]), 0)

        snd2 = Sender(rx.port)
        self.addCleanup(snd2.close)
        snd2.handshake()
        snd2.send_audio(2.0, 5000, 90000, burst_s=1.5)
        snd2.request("TEARDOWN")
        s2 = self.wait_ended(rx, 2)
        self.assertFalse(s2.analysis["pass"])
        self.assertGreater(s2.analysis["max_lead_after"], 1.0)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(rp.main([s2.pcap_path]), 1)

        with open(os.path.join(rx.out_dir, "summary.json")) as f:
            summary = json.load(f)
        a, b = summary["sessions"]
        self.assertEqual((a["analysis"]["verdict"], b["analysis"]["verdict"]), ("PASS", "FAIL"))
        self.assertEqual(a["user_agent"], "TestSender/1.0")
        self.assertEqual(a["payload_bytes"], {"min": 200, "mean": 200.0, "max": 200})
        self.assertTrue(a["announce"]["rsaaeskey"] and a["announce"]["aesiv"])
        self.assertEqual(a["volume_last"], -20.5)
        with open(os.path.join(rx.out_dir, "rtsp_transcript.txt")) as f:
            text = f.read()
        self.assertIn("Apple-Response", text)
        self.assertNotIn("QUJDREVGR0hJSktMTU5PUA", text)
        self.assertIn("VERDICT: PASS", self.log.getvalue())
        self.assertIn("VERDICT: FAIL", self.log.getvalue())

    def test_split_requests_over_tcp_and_no_timing(self):
        rx = self.start("--no-timing")
        rng = random.Random(5)
        snd = Sender(rx.port, split=lambda raw: [1, 2, len(raw) - 1] + [rng.randrange(1, len(raw))
                                                                     for _ in range(6)])
        self.addCleanup(snd.close)
        raw = bytes(range(16))
        opt, ann, setup, rec = snd.handshake(base64.b64encode(raw).decode().rstrip("="))
        self.check_apple_response(raw, opt[1]["Apple-Response"], rx.hw)
        self.assertTrue(all(r[0] == 200 for r in (ann, setup, rec)))
        self.assertEqual(snd.request("SET_PARAMETER", headers=[("Content-Type", "text/parameters")],
                                     body=b"volume: -7.000000\r\n")[0], 200)
        self.assertEqual(rx.volume, -7.0)
        self.assertEqual(snd.request("BOGUS")[0], 501)
        time.sleep(1.2)
        self.assertEqual(snd.timing_requests, 0)

    def test_ipv4_only_mode(self):
        args = stub.parse_args(["--ipv4-only", "--no-advertise"])
        self.assertEqual((args.name, args.hw), (stub.DEFAULT_NAME_V4, stub.DEFAULT_HW_V4))
        self.assertNotEqual(stub.DEFAULT_HW_V4, stub.DEFAULT_HW)
        rx = self.start("--ipv4-only")
        self.assertEqual(rx.listener.family, socket.AF_INET)
        self.assertTrue(all(s.family == socket.AF_INET
                            for s in (rx.audio_sock, rx.control_sock, rx.timing_sock)))
        with self.assertRaises(OSError):
            socket.create_connection(("::1", rx.port), timeout=1)
        snd = Sender(rx.port)
        self.addCleanup(snd.close)
        snd.handshake()
        snd.request("TEARDOWN")
        s1 = self.wait_ended(rx, 1)
        self.assertEqual(s1.family, "IPv4")
        with open(os.path.join(rx.out_dir, "summary.json")) as f:
            summary = json.load(f)
        self.assertTrue(summary["receiver"]["ipv4_only"])
        self.assertEqual(summary["sessions"][0]["family"], "IPv4")
        self.assertIn("[IPv4]", self.log.getvalue())

    def test_proxy_advertiser_args(self):
        adv = stub.Advertiser("I", 5100, [("a", "b")], print, ("h.local", "10.0.0.2"))
        self.assertEqual(adv.args, ["-P", "I", "_raop._tcp", "local", "5100", "h.local", "10.0.0.2", "a=b"])
        self.assertEqual(stub.Advertiser("I", 5100, [], print).args[:2], ["-R", "I"])

    def test_parser_every_split_point(self):
        a = b"OPTIONS * RTSP/1.0\r\nCSeq: 1\r\n\r\n"
        b = b"SET_PARAMETER rtsp://x/1 RTSP/1.0\r\nCSeq: 2\r\nContent-Length: 11\r\n\r\nvolume: -3\n"
        stream = a + b"\r\n" + b
        for i in range(1, len(stream)):
            for j in range(i, len(stream)):
                p = stub.RtspParser()
                reqs = p.feed(stream[:i]) + p.feed(stream[i:j]) + p.feed(stream[j:])
                self.assertEqual([r.method for r in reqs], ["OPTIONS", "SET_PARAMETER"])
                self.assertEqual(reqs[1].body, b"volume: -3\n")
        p = stub.RtspParser()
        reqs = [r for byte in stream for r in p.feed(bytes([byte]))]
        self.assertEqual(reqs[1].get("cseq"), "2")

    def test_missing_key_is_clear_error(self):
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            code = stub.main(["--no-advertise", "--key", os.path.join(self.tmp.name, "nope.pem")])
        self.assertEqual(code, 2)
        self.assertIn("key file not found", err.getvalue())

    def test_stage0_delays_and_bad_response(self):
        rx = self.start("--options-delay", "0.4", "--announce-delay", "0.3", "--bad-response",
                        "--txt", "md=0")
        snd = Sender(rx.port)
        self.addCleanup(snd.close)
        raw = os.urandom(16)
        hdrs = [("Apple-Challenge", base64.b64encode(raw).decode().rstrip("="))]
        t0 = time.monotonic()
        code, hdr, _b = snd.request("OPTIONS", "*", hdrs)
        held = time.monotonic() - t0
        self.assertEqual(code, 200)
        self.assertGreaterEqual(held, 0.4)
        # Well formed (type 1 padding verifies) but signed over the wrong message.
        sig = int.from_bytes(stub.b64_lenient(hdr["Apple-Response"]), "big")
        em = pow(sig, self.e, self.n).to_bytes(128, "big")
        self.assertEqual(em[:2], b"\x00\x01")
        msg = raw + bytes([127, 0, 0, 1]) + rx.hw
        msg += bytes(32 - len(msg))
        self.assertEqual(em[-32:], bytes([msg[0] ^ 0xFF]) + msg[1:])
        with self.assertRaises(AssertionError):
            self.check_apple_response(raw, hdr["Apple-Response"], rx.hw)
        t0 = time.monotonic()
        self.assertEqual(snd.request("OPTIONS", "*")[0], 200)
        self.assertLess(time.monotonic() - t0, 0.25)   # no challenge: not held
        sdp = b"v=0\r\nm=audio 0 RTP/AVP 96\r\na=rtpmap:96 AppleLossless\r\n"
        t0 = time.monotonic()
        self.assertEqual(snd.request("ANNOUNCE", headers=[("Content-Type", "application/sdp")], body=sdp)[0], 200)
        self.assertGreaterEqual(time.monotonic() - t0, 0.3)
        t0 = time.monotonic()
        self.assertEqual(snd.request("ANNOUNCE", headers=hdrs + [("Content-Type", "application/sdp")],
                                     body=sdp)[0], 200)
        self.assertGreaterEqual(time.monotonic() - t0, 0.7)   # both delays add, as on the board
        snd.request("TEARDOWN")
        rx.write_summary()
        with open(os.path.join(rx.out_dir, "summary.json")) as f:
            r = json.load(f)["receiver"]
        self.assertEqual((r["options_delay_s"], r["announce_delay_s"], r["bad_response"], r["txt_overrides"]),
                         (0.4, 0.3, True, ["md=0"]))
        self.assertIn("holding the reply", self.log.getvalue())
        held = [e.get("held_s") for e in rx.sessions[-1].events if e["method"] == "ANNOUNCE"]
        self.assertTrue(held and abs(held[-1] - 0.7) < 1e-9)
        self.assertEqual(dict(stub.build_txt(["md=0"]))["md"], "0")

    def test_default_key_is_the_repo_key(self):
        self.assertTrue(stub.DEFAULT_KEY.endswith(os.path.join("firmware", "DSPi", "radio", "airplay_key.pem")))
        with self.assertRaises(SystemExit):
            with contextlib.redirect_stderr(io.StringIO()):
                stub.parse_args(["--options-delay", "-1"])

    def test_reserved_port_refused(self):
        args = stub.parse_args(["--no-advertise", "--key", self.key_path, "--out", self.tmp.name,
                                "--port", "7000"])
        rx = stub.Receiver(args, stub.load_key(self.key_path))
        self.addCleanup(rx.transcript.close)
        with self.assertRaises(SystemExit):
            rx.open()


if __name__ == "__main__":
    unittest.main()
