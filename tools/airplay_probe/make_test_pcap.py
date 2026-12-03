#!/usr/bin/env python3
"""Generate synthetic RAOP sender captures (paced, burst, pause and resume) for testing raop_pacing.py."""
import argparse
import random
import socket
import struct

FPP = 352
RATE = 44100
PKT_S = FPP / RATE
SENDER, RECEIVER = "192.168.1.50", "192.168.1.20"
AUDIO_PORT, CONTROL_PORT, SENDER_PORT = 6000, 6001, 50123


def rtp(seq, ts, marker=False, pt=0x60, payload=b"\x00" * 100):
    return struct.pack(">BBHII", 0x80, pt | (0x80 if marker else 0), seq & 0xFFFF, ts & 0xFFFFFFFF, 0x1234) + payload


def retransmit(seq, ts):
    return struct.pack(">BBH", 0x80, 0xD6, 1) + rtp(seq, ts)


def paced(t_start=0.0, seconds=10.0, seq=100, ts=1000, jitter=0.001, rng=None, first_marker=True, lead_s=0.0):
    """Packets at real-time rate; lead_s sets a constant lead after the first packet."""
    rng = rng or random.Random(1)
    out = []
    n = int(seconds / PKT_S)
    for k in range(n):
        t = t_start + k * PKT_S - lead_s + (rng.uniform(-jitter, jitter) if k else 0)
        out.append((max(t, t_start - lead_s), rtp(seq + k, ts + k * FPP, marker=first_marker and k == 0)))
    return out, seq + n, ts + n * FPP, t_start + n * PKT_S


def burst(burst_audio_s=2.0, burst_wall_s=0.2, seconds=10.0, seq=100, ts=1000):
    """First burst_audio_s of audio is sent in burst_wall_s, then the sender paces in real time."""
    out = []
    nb = int(burst_audio_s / PKT_S)
    n = int(seconds / PKT_S)
    for k in range(n):
        t = k * burst_wall_s / nb if k < nb else burst_wall_s + (k - nb) * PKT_S
        out.append((t, rtp(seq + k, ts + k * FPP, marker=k == 0)))
    return out


def pause_resume(play_s=5.0, pause_s=3.0, tail_s=5.0):
    first, seq, ts, t_end = paced(seconds=play_s)
    second, *_ = paced(t_start=t_end + pause_s, seconds=tail_s, seq=seq, ts=ts + 4410)
    return first + second


def with_retransmissions(pkts, every=50):
    extra = [(t + 0.01, retransmit(*struct.unpack(">HI", p[2:8]))) for i, (t, p) in enumerate(pkts)
             if i % every == 10]
    return sorted(pkts + extra, key=lambda x: x[0])


def _ip_udp(src, dst, sport, dport, payload, v6):
    udp = struct.pack(">HHHH", sport, dport, 8 + len(payload), 0) + payload
    if v6:
        s, d = socket.inet_pton(socket.AF_INET6, src), socket.inet_pton(socket.AF_INET6, dst)
        return struct.pack(">IHBB", 6 << 28, len(udp), 17, 64) + s + d + udp, 0x86DD
    s, d = socket.inet_aton(src), socket.inet_aton(dst)
    hdr = struct.pack(">BBHHHBBH", 0x45, 0, 20 + len(udp), 0, 0, 64, 17, 0) + s + d
    return hdr + udp, 0x0800


def frame(pkt, linktype, vlan):
    if pkt["v6"]:
        src, dst = "fe80::1", "fe80::2"
    else:
        src, dst = pkt["src"], pkt["dst"]
    ip, etype = _ip_udp(src, dst, pkt["sport"], pkt["dport"], pkt["payload"], pkt["v6"])
    if linktype == 1:
        eth = b"\x02\x00\x00\x00\x00\x01\x02\x00\x00\x00\x00\x02"
        return eth + (struct.pack(">HH", 0x8100, 5) if vlan else b"") + struct.pack(">H", etype) + ip
    if linktype == 0:
        return struct.pack("<I", 24 if pkt["v6"] else 2) + ip
    raise ValueError("unsupported link type")


def write_capture(path, pkts, byteorder="<", nano=False, linktype=1, v6=False, vlan=False,
                  noise=True, fmt="pcap", audio_src=SENDER):
    """Write (time, rtp_bytes) pairs as audio, with control-port packets for type 0x56 and 0x54."""
    rows = []
    for t, p in pkts:
        ctrl = (p[1] & 0x7F) in (0x56, 0x54)
        rows.append((t, {"src": audio_src, "dst": RECEIVER, "sport": SENDER_PORT + (1 if ctrl else 0),
                         "dport": CONTROL_PORT if ctrl else AUDIO_PORT, "payload": p, "v6": v6}))
    if noise:
        rows += [(0.001 * i, {"src": RECEIVER, "dst": "224.0.0.251", "sport": 5353, "dport": 5353,
                              "payload": b"\x00" * 40, "v6": v6}) for i in range(5)]
    rows.sort(key=lambda r: r[0])
    base = 1_700_000_000
    with open(path, "wb") as f:
        if fmt == "pcapng":
            _write_pcapng(f, rows, base, linktype, vlan)
            return
        magic = 0xA1B23C4D if nano else 0xA1B2C3D4
        f.write(struct.pack(byteorder + "IHHiIII", magic, 2, 4, 0, 0, 65535, linktype))
        for t, pk in rows:
            data = frame(pk, linktype, vlan)
            ns = int(round(t * 1e9))
            frac = ns % 1_000_000_000 if nano else ns // 1000 % 1_000_000
            f.write(struct.pack(byteorder + "IIII", base + ns // 1_000_000_000, frac, len(data), len(data)))
            f.write(data)


def _block(f, btype, body):
    body += b"\x00" * (-len(body) % 4)
    f.write(struct.pack("<II", btype, len(body) + 12) + body + struct.pack("<I", len(body) + 12))


def _write_pcapng(f, rows, base, linktype, vlan):
    _block(f, 0x0A0D0D0A, struct.pack("<IHHq", 0x1A2B3C4D, 1, 0, -1))
    _block(f, 1, struct.pack("<HHI", linktype, 0, 65535) + struct.pack("<HHBxxx", 9, 1, 9) + struct.pack("<HH", 0, 0))
    for t, pk in rows:
        data = frame(pk, linktype, vlan)
        ticks = base * 1_000_000_000 + int(round(t * 1e9))
        _block(f, 6, struct.pack("<IIIII", 0, ticks >> 32, ticks & 0xFFFFFFFF, len(data), len(data)) + data)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("kind", choices=["paced", "burst", "pause"])
    ap.add_argument("out")
    a = ap.parse_args()
    pk = {"paced": lambda: paced()[0], "burst": burst, "pause": pause_resume}[a.kind]()
    write_capture(a.out, pk)


if __name__ == "__main__":
    main()
