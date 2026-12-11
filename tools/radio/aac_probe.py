#!/usr/bin/env python3
"""Bluetooth AAC capture report (DSPI_AAC_PROBE; bluetooth_aac_plan.md section 7, Phase 0).
  aac_probe.py [--clear] [--watch SECONDS] [--selftest]: reads DIAG.BT_AAC_PROBE, decodes the
  negotiated configuration and the LATM frame starts, and prints the Phase 0 gate verdicts."""
from __future__ import annotations

import argparse
import struct
import sys
import time
from pathlib import Path

DIAG_AAC = 0xF082
REPLY_LEN = 140
VERSION = 2
HEAD = 24
BINS = 13
FRAME_SAMPLES = 1024
FRAME_MAX = 1536            # plan section 7: largest frame gate
RING_CONTENT = 9422         # plan section 4.3: depth, packet, trim room, worst frame (no record headers)
BITRATE_MAX = 256000
SFI_HZ = (96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000, 7350)
GA_AOTS = (1, 2, 3, 4, 6, 7, 17, 19, 20, 21, 22, 23)


def parse_reply(r: bytes) -> dict:
    if len(r) < REPLY_LEN:
        raise ValueError(f"reply is {len(r)} bytes, expected {REPLY_LEN}")
    d = {"version": r[0], "on": bool(r[1] & 1), "cfg": bytes(r[2:8])}
    (d["packets"], d["bytes"], d["frames"], d["fragments"], d["lost"], d["ts_odd"],
     w12, w13, w43, d["span_us"]) = struct.unpack_from("<10I", r, 8)
    d["win"] = {12: w12, 13: w13, 43: w43}
    (d["pkt_max"], d["frame_max"], d["frame_min"], d["ts_step"], d["forms"], d["markers"]) = struct.unpack_from("<6H", r, 48)
    d["hist"] = list(struct.unpack_from(f"<{BINS}H", r, 60))
    d["first"] = bytes(r[86:86 + HEAD])
    d["big"] = bytes(r[110:110 + HEAD])
    d["frame_bytes"], d["frame_first"] = struct.unpack_from("<IH", r, 134)
    return d


def decode_cfg(c: bytes) -> dict:
    """A2DP 1.3 section 4.5.2 AAC codec information element (the six bytes after 00 02)."""
    types = [n for bit, n in ((7, "MPEG-2 AAC LC"), (6, "MPEG-4 AAC LC"), (5, "MPEG-4 AAC LTP"),
                              (4, "MPEG-4 AAC scalable")) if c[0] >> bit & 1]
    rates = [hz for bit, hz in enumerate((44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000)) if c[1] >> bit & 1]
    rates += [hz for bit, hz in ((7, 48000), (6, 64000), (5, 88200), (4, 96000)) if c[2] >> bit & 1]
    chans = [n for bit, n in ((3, 1), (2, 2)) if c[2] >> bit & 1]
    return {"types": types, "rates": sorted(rates), "channels": chans, "vbr": bool(c[3] & 0x80),
            "bitrate": (c[3] & 0x7F) << 16 | c[4] << 8 | c[5]}


class Bits:
    def __init__(self, data: bytes):
        self.data, self.pos = data, 0

    def get(self, n: int) -> int:
        if self.pos + n > len(self.data) * 8:
            raise EOFError(f"header runs past the {len(self.data)} captured bytes")
        v = 0
        for _ in range(n):
            v = v << 1 | (self.data[self.pos >> 3] >> (7 - (self.pos & 7)) & 1)
            self.pos += 1
        return v

    def latm_value(self) -> int:
        n = self.get(2)
        return self.get(8 * (n + 1))


def parse_latm(data: bytes) -> dict:
    """AudioMuxElement(1) per ISO/IEC 14496-3 1.7.3, for one program and one layer of GA AAC.
    Stops with 'error' set at the first field outside what the plan's parser will accept."""
    b, o = Bits(data), {}
    try:
        o["useSameStreamMux"] = b.get(1)
        if not o["useSameStreamMux"]:
            v = o["audioMuxVersion"] = b.get(1)
            if v and b.get(1):
                o["error"] = "audioMuxVersionA is 1 (reserved syntax)"
                return o
            if v:
                o["taraBufferFullness"] = b.latm_value()
            o["allStreamsSameTimeFraming"] = b.get(1)
            o["numSubFrames"] = b.get(6)
            o["numProgram"] = b.get(4)
            if o["numProgram"]:
                o["error"] = f"numProgram {o['numProgram']} (more than one program)"
                return o
            o["numLayer"] = b.get(3)
            if o["numLayer"]:
                o["error"] = f"numLayer {o['numLayer']} (more than one layer)"
                return o
            asc_len = b.latm_value() if v else None
            start = b.pos
            aot = b.get(5)
            if aot == 31:
                aot = 32 + b.get(6)
            o["audioObjectType"] = aot
            sfi = o["samplingFrequencyIndex"] = b.get(4)
            if sfi == 15:
                o["samplingFrequency"] = b.get(24)
            o["channelConfiguration"] = b.get(4)
            if aot not in GA_AOTS:
                o["error"] = f"audio object type {aot} is not a GA AAC type"
                return o
            o["frameLengthFlag"] = b.get(1)
            o["dependsOnCoreCoder"] = b.get(1)
            if o["dependsOnCoreCoder"]:
                o["coreCoderDelay"] = b.get(14)
            o["extensionFlag"] = b.get(1)
            if o["channelConfiguration"] == 0:
                o["error"] = "channelConfiguration 0 (program_config_element follows)"
                return o
            if aot in (6, 20):
                b.get(3)
            if o["extensionFlag"]:
                if aot == 22:
                    b.get(16)
                if aot in (17, 19, 20, 23):
                    b.get(3)
                b.get(1)
            if asc_len is not None:
                b.get(asc_len - (b.pos - start))
            flt = o["frameLengthType"] = b.get(3)
            if flt != 0:
                o["error"] = f"frameLengthType {flt} (only 0, variable length, is AAC)"
                return o
            o["latmBufferFullness"] = b.get(8)
            o["otherDataPresent"] = b.get(1)
            if o["otherDataPresent"]:
                if v:
                    o["otherDataLenBits"] = b.latm_value()
                else:
                    n, esc = 0, 1
                    while esc:
                        esc = b.get(1)
                        n = n << 8 | b.get(8)
                    o["otherDataLenBits"] = n
            o["crcCheckPresent"] = b.get(1)
            if o["crcCheckPresent"]:
                o["crcCheckSum"] = b.get(8)
            if not o["allStreamsSameTimeFraming"]:
                o["error"] = "allStreamsSameTimeFraming is 0"
                return o
        n, t = 0, 255
        while t == 255:
            t = b.get(8)
            n += t
        o["payloadLength"] = n
        o["rawStartBit"] = b.pos
    except EOFError as e:
        o["error"] = str(e)
    return o


def header_bytes(o: dict) -> int | None:
    return (o["rawStartBit"] + 7) // 8 if "rawStartBit" in o else None


def latm_frame_bytes(o: dict, other_bits: int = 0) -> int | None:
    """The audioMuxElement length its header declares: header, payload and other data, whole bytes.
    other_bits comes from the StreamMuxConfig, which a useSameStreamMux frame does not repeat."""
    if "payloadLength" not in o or "error" in o:
        return None
    return (o["rawStartBit"] + 8 * o["payloadLength"] + o.get("otherDataLenBits", other_bits) + 7) // 8


def stream_rate(cfg: dict, latms) -> int | None:
    if len(cfg["rates"]) == 1:
        return cfg["rates"][0]
    for o in latms:
        sfi = o.get("samplingFrequencyIndex")
        if sfi is not None and sfi < len(SFI_HZ):
            return SFI_HZ[sfi]
    return None


def latm_lines(name: str, data: bytes, o: dict) -> list[str]:
    out = [f"{name} frame start: {data.hex(' ')}"]
    if o.get("useSameStreamMux") == 0:
        keys = ("audioMuxVersion", "taraBufferFullness", "allStreamsSameTimeFraming", "numSubFrames", "numProgram",
                "numLayer", "audioObjectType", "samplingFrequencyIndex", "samplingFrequency", "channelConfiguration",
                "frameLengthFlag", "dependsOnCoreCoder", "coreCoderDelay", "extensionFlag", "frameLengthType",
                "latmBufferFullness", "otherDataPresent", "otherDataLenBits", "crcCheckPresent", "crcCheckSum")
        out.append("  useSameStreamMux 0, StreamMuxConfig follows")
        for k in keys:
            if k in o:
                extra = ""
                if k == "samplingFrequencyIndex" and o[k] < len(SFI_HZ):
                    extra = f" ({SFI_HZ[o[k]]} Hz)"
                elif k == "audioObjectType" and o[k] == 2:
                    extra = " (AAC LC)"
                elif k == "latmBufferFullness" and o[k] == 0xFF:
                    extra = " (0xFF: variable rate)"
                out.append(f"  {k} {o[k]}{extra}")
    elif "useSameStreamMux" in o:
        out.append("  useSameStreamMux 1, no StreamMuxConfig in this frame")
    if "payloadLength" in o:
        out.append(f"  PayloadLengthInfo {o['payloadLength']} bytes; raw AAC frame starts at bit {o['rawStartBit']}"
                   f" (header {header_bytes(o)} bytes rounded up)")
    if "error" in o:
        out.append(f"  DID NOT PARSE AS EXPECTED: {o['error']}")
    return out


def report(d: dict) -> tuple[list[str], bool]:
    """Returns the report lines and whether every gate passed."""
    cfg = decode_cfg(d["cfg"])
    L = [f"probe version {d['version']}, AAC stream configured now: {'yes' if d['on'] else 'no'}",
         f"configuration bytes: {d['cfg'].hex(' ')}",
         f"  object type: {', '.join(cfg['types']) or 'none'}",
         f"  sampling rate: {', '.join(f'{r / 1000:g} kHz' for r in cfg['rates']) or 'none'}",
         f"  channels: {', '.join(str(c) for c in cfg['channels']) or 'none'}",
         f"  VBR: {'yes' if cfg['vbr'] else 'no'}",
         f"  bitrate: {cfg['bitrate']} bit/s{' (unknown)' if cfg['bitrate'] == 0 else ''}"]
    f = d["frames"]
    if d["version"] != VERSION:
        L.append(f"UNKNOWN PROBE VERSION {d['version']}: figures below may be misread")
    first, big = parse_latm(d["first"]), parse_latm(d["big"])
    rate = stream_rate(cfg, (first, big))
    span = d["span_us"] / 1e6
    L += [f"packets {d['packets']}, payload bytes {d['bytes']}, frames {f}, fragments {d['fragments']}, "
          f"marker bits {d['markers']}{'+' if d['markers'] == 0xFFFF else ''}, lost by sequence {d['lost']}",
          f"capture: {span:.1f} s from the first frame's start to the newest's"]
    if not f:
        L.append("no frames captured yet")
        return L, False
    media_s = f * FRAME_SAMPLES / rate if rate else 0
    if rate:
        L.append(f"media time: {media_s:.1f} s at {rate} Hz ({1e3 * FRAME_SAMPLES / rate:.2f} ms per frame)")
        L.append(f"mean bitrate of the counted frames: {8 * d['frame_bytes'] / media_s / 1000:.1f} kbit/s")
    else:
        L.append("stream rate unknown: no single rate negotiated and no parsable header")
    L += [f"mean frame: {d['frame_bytes'] / f:.0f} bytes; smallest {d['frame_min']}, largest {d['frame_max']}; "
          f"largest packet payload {d['pkt_max']}",
          f"RTP timestamp step: last {d['ts_step']}, frames with a step other than 1024: {d['ts_odd']}",
          f"frames whose first 6 bytes differ from the first frame's: {d['forms']}",
          "frame size histogram (bytes: frames):"]
    for i, n in enumerate(d["hist"]):
        lab = f"{i * 128}-{i * 128 + 127}" if i < BINS - 1 else f"{(BINS - 1) * 128}+"
        L.append(f"  {lab:>10}: {n}")
    w = d["win"]
    L.append(f"largest bytes in 12 / 13 / 43 consecutive frames: {w[12]} / {w[13]} / {w[43]}")
    if rate and f >= 43:
        t43 = 43 * FRAME_SAMPLES / rate
        L.append(f"peak one-second bitrate (43 frames = {t43:.3f} s): {8 * w[43] / t43 / 1000:.1f} kbit/s")
    else:
        L.append("peak one-second bitrate: needs 43 frames and a known rate")
    L += latm_lines("first", d["first"], first)
    L += latm_lines("largest", d["big"], big)

    L.append("Phase 0 gates:")
    ok = True

    def gate(name, passed, text):
        nonlocal ok
        ok &= passed
        L.append(f"  {'PASS' if passed else 'FAIL'} {name}: {text}")

    gate("largest frame", d["frame_max"] <= FRAME_MAX, f"{d['frame_max']} bytes, limit {FRAME_MAX}")
    hdrs = [h for h in (header_bytes(first), header_bytes(big)) if h is not None]
    if rate in (44100, 48000) and hdrs:
        n = 12 if rate == 44100 else 13
        lim = RING_CONTENT + n * max(hdrs)
        gate(f"{n}-frame window", w[n] <= lim,
             f"{w[n]} bytes, limit {RING_CONTENT} + {n} x {max(hdrs)} B LATM header = {lim}")
    else:
        gate("ring window", False, "cannot judge: rate is not 44.1 or 48 kHz, or no LATM header parsed")
    # Frames are delimited by RTP timestamp and marker, so the LATM header's own length is the cross-check.
    for name, o, got in (("first", first, d["frame_first"]), ("largest", big, d["frame_max"])):
        want = latm_frame_bytes(o, first.get("otherDataLenBits", 0))
        gate(f"{name} frame length", want == got,
             f"cannot judge: the {name} frame's LATM header did not parse" if want is None else
             f"probe measured {got} bytes, LATM header declares {want}")
    L.append(f"  INFO fragments present: {'yes' if d['fragments'] else 'no'} ({d['fragments']})")
    # Not a gate: phones use RTP units other than samples, and the decoder counts 1,024 samples a frame.
    L.append(f"  INFO RTP step: {d['ts_odd']} frames off 1024, last step {d['ts_step']}")
    gate("bitrate field", cfg["bitrate"] <= BITRATE_MAX, f"{cfg['bitrate']} bit/s, limit {BITRATE_MAX}")
    return L, ok


def bits_to_bytes(s: str) -> bytes:
    s = s.replace(" ", "")
    s += "0" * (-len(s) % 8)
    return bytes(int(s[i:i + 8], 2) for i in range(0, len(s), 8))


def selftest() -> int:
    fails = []

    def check(name, got, want):
        if got != want:
            fails.append(f"{name}: got {got!r}, want {want!r}")

    c = decode_cfg(bytes.fromhex("C0018C83E800"))
    check("cap types", c["types"], ["MPEG-2 AAC LC", "MPEG-4 AAC LC"])
    check("cap rates", c["rates"], [44100, 48000])
    check("cap channels", c["channels"], [1, 2])
    check("cap vbr", c["vbr"], True)
    check("cap bitrate", c["bitrate"], 256000)
    c = decode_cfg(bytes.fromhex("8001048409B6"))
    check("cfg", (c["types"], c["rates"], c["channels"], c["vbr"], c["bitrate"]),
          (["MPEG-2 AAC LC"], [44100], [2], True, 264630))

    # AudioMuxElement for AAC LC 44.1 kHz stereo, field by field, then a 610-byte payload length.
    hdr = bits_to_bytes("0" "0" "1" "000000" "0000" "000"      # useSame, version, sameTime, subframes, prog, layer
                        "00010" "0100" "0010" "0" "0" "0"      # AOT 2, SFI 4, chan 2, GASpecificConfig
                        "000" "11111111" "0" "0"               # frameLengthType, fullness, otherData, crc
                        "11111111" "11111111" "01100100")      # 255 + 255 + 100
    o = parse_latm(hdr + bytes(HEAD - len(hdr)))
    want = {"useSameStreamMux": 0, "audioMuxVersion": 0, "allStreamsSameTimeFraming": 1, "numSubFrames": 0,
            "numProgram": 0, "numLayer": 0, "audioObjectType": 2, "samplingFrequencyIndex": 4,
            "channelConfiguration": 2, "frameLengthFlag": 0, "dependsOnCoreCoder": 0, "extensionFlag": 0,
            "frameLengthType": 0, "latmBufferFullness": 255, "otherDataPresent": 0, "crcCheckPresent": 0,
            "payloadLength": 610, "rawStartBit": 69}
    for k, v in want.items():
        check(f"latm {k}", o.get(k), v)
    check("latm no error", "error" in o, False)
    check("latm header bytes", header_bytes(o), 9)
    same = parse_latm(bits_to_bytes("1" "11111111" "00000010") + bytes(HEAD - 3))
    check("same mux", (same.get("useSameStreamMux"), same.get("payloadLength"), same.get("rawStartBit")), (1, 257, 17))
    bad = parse_latm(bits_to_bytes("0" "0" "1" "000000" "0001") + bytes(HEAD - 2))
    check("two programs refused", "numProgram" in bad.get("error", ""), True)
    check("truncation reported", "captured" in parse_latm(b"\xff" * HEAD).get("error", ""), True)

    hist = [0] * BINS
    hist[5], hist[6] = 900, 100
    head = hdr + bytes(HEAD - len(hdr))    # declares 9 + 610 = 619 bytes

    def reply(frame_max=619, frame_first=619, big=head, version=VERSION):
        return struct.pack("<BB6s10I6H13H24s24sIH", version, 1, bytes.fromhex("8001048409B6"),
                           1000, 700000, 1000, 0, 2, 0, 8900, 9600, 32000, 23219000,
                           740, frame_max, 600, 1024, 0, 1000, *hist, head, big, 619000, frame_first)

    r = reply()
    check("reply length", len(r), REPLY_LEN)
    d = parse_reply(r)
    check("reply fields", (d["version"], d["packets"], d["frames"], d["win"][12], d["frame_max"], d["ts_step"],
                           d["markers"], d["hist"][6], d["frame_bytes"], d["frame_first"]),
          (VERSION, 1000, 1000, 8900, 619, 1024, 1000, 100, 619000, 619))
    lines, ok = report(d)
    text = "\n".join(lines)
    check("gates pass", ok, False)    # bitrate field 264630 is over 256000
    check("window gate", "PASS 12-frame window: 8900 bytes, limit 9422 + 12 x 9 B LATM header = 9530" in text, True)
    check("bitrate gate", "FAIL bitrate field: 264630" in text, True)
    check("peak line", "peak one-second bitrate (43 frames = 0.998 s): 256.4 kbit/s" in text, True)
    check("mean bitrate from counted frames", "mean bitrate of the counted frames: 213.3 kbit/s" in text, True)
    check("length gate first", "PASS first frame length: probe measured 619 bytes, LATM header declares 619" in text, True)
    check("length gate largest", "PASS largest frame length: probe measured 619 bytes, LATM header declares 619" in text, True)
    check("no version warning", "UNKNOWN PROBE VERSION" in text, False)
    text = "\n".join(report(parse_reply(reply(frame_max=820)))[0])
    check("length gate merged", "FAIL largest frame length: probe measured 820 bytes, LATM header declares 619" in text, True)
    text = "\n".join(report(parse_reply(reply(frame_first=310)))[0])
    check("length gate split", "FAIL first frame length: probe measured 310 bytes, LATM header declares 619" in text, True)
    same_mux = bits_to_bytes("1" "11111111" "00000010") + bytes(HEAD - 3)    # 17 bits + 257 bytes = 260
    text = "\n".join(report(parse_reply(reply(frame_max=260, big=same_mux)))[0])
    check("length gate same mux", "PASS largest frame length: probe measured 260 bytes, LATM header declares 260" in text, True)
    text = "\n".join(report(parse_reply(reply(big=b"\xff" * HEAD)))[0])
    check("length gate unparsed", "FAIL largest frame length: cannot judge" in text, True)
    other = parse_latm(bits_to_bytes("1" "00000001") + bytes(HEAD - 2))
    check("other data counted", latm_frame_bytes(other, 20), 5)    # (9 + 8 + 20 + 7) // 8
    text = "\n".join(report(parse_reply(reply(version=1)))[0])
    check("old layout flagged", "UNKNOWN PROBE VERSION 1" in text, True)
    for f in fails:
        print("FAIL", f)
    print("selftest:", "FAIL" if fails else "PASS", f"({len(fails)} failures)")
    if fails:
        print(text)
    return 1 if fails else 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--clear", action="store_true", help="clear the statistics (the configuration stays)")
    ap.add_argument("--watch", type=float, metavar="SECONDS", help="reprint every SECONDS")
    ap.add_argument("--selftest", action="store_true", help="check the decoders without a device")
    a = ap.parse_args(argv)
    if a.selftest:
        return selftest()
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from tools.dspi_test.device import DspiDevice
    dev = DspiDevice()
    if a.clear:
        dev.pset(DIAG_AAC, b"")
        print("statistics cleared")
        return 0
    while True:
        lines, ok = report(parse_reply(dev.pget(DIAG_AAC, length=REPLY_LEN)))
        print("\n".join(lines))
        if not a.watch:
            return 0 if ok else 1
        print(f"--- {time.strftime('%H:%M:%S')}")
        time.sleep(a.watch)


if __name__ == "__main__":
    sys.exit(main())
