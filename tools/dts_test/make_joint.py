#!/usr/bin/env python3
"""Rewrite a 16-bit big-endian DTS stream as ffmpeg's encoder writes it so
channel CH codes subbands from S up by joint intensity from channel SRC, with
joint scale table index J (64 to 127, sent as J - 64 in 6 bits).
Usage: make_joint.py in.dts out.dts CH SRC S J"""

import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
TABLES = HERE.parents[1] / "firmware/DSPi/dts/tables_huffman.h"


def load_books():
    text = TABLES.read_text()
    books = {}
    for m in re.finditer(r"static const huff_entry_t (\w+)\[\] =\s*\{(.*?)\};", text, re.S):
        ents = [tuple(map(int, e)) for e in re.findall(r"\{\s*(-?\d+),\s*(-?\d+),\s*(-?\d+)\}", m.group(2))]
        books[m.group(1)] = {(l, c): v for l, c, v in ents if l}
    groups = {}
    for m in re.finditer(r"static const huff_entry_t \*const (\w+)(\[[^=]*)=\s*\{(.*?)\};", text, re.S):
        rows = re.findall(r"\{([^{}]*)\}", m.group(3)) or [m.group(3)]
        groups[m.group(1)] = [[x.strip() for x in r.split(",") if x.strip() not in ("", "0")] for r in rows]
    return books, groups


BOOKS, GROUPS = load_books()
BITALLOC_12 = GROUPS["bitalloc_12"][0]
TMODE = GROUPS["tmode"][0]
SELECT = GROUPS["bitalloc_select"]


class Reader:
    def __init__(self, bits, pos):
        self.bits, self.pos = bits, pos

    def get(self, n):
        v = int(self.bits[self.pos:self.pos + n] or "0", 2)
        self.pos += n
        return v

    def huff(self, name):
        code = BOOKS[name]
        n = 0
        while True:
            n += 1
            key = (n, int(self.bits[self.pos:self.pos + n], 2))
            if key in code:
                self.pos += n
                return code[key]
            if n > 20:
                raise SystemExit("bad Huffman code in %s" % name)


def rewrite(frame, ch_j, src, start, jscale):
    bits = "".join("{:08b}".format(b) for b in frame)
    r = Reader(bits, 0)
    out = []
    keep = lambda a, b: out.append(bits[a:b])

    if r.get(32) != 0x7FFE8001:
        raise SystemExit("not a 16-bit big-endian frame")
    r.pos = 38
    if r.get(1):
        raise SystemExit("CRC words not supported")
    r.pos = 60
    amode = r.get(6)
    r.pos = 84
    aspf = r.get(1)
    lff = r.get(2)
    r.pos = 75
    mix, dynf, timef, auxf = r.get(1), r.get(1), r.get(1), r.get(1)
    if aspf or timef or auxf:
        raise SystemExit("aspf, timestamp and aux data not supported")
    r.pos = 104
    if r.get(4) != 0:
        raise SystemExit("one subframe only")
    pchs = r.get(3) + 1
    subs = [r.get(5) + 2 for _ in range(pchs)]
    vqsub_pos = r.pos
    vqsub = [r.get(5) + 1 for _ in range(pchs)]
    joinx_pos = r.pos
    joinx = [r.get(3) for _ in range(pchs)]
    thuff = [r.get(2) for _ in range(pchs)]
    shuff = [r.get(3) for _ in range(pchs)]
    bhuff = [r.get(3) for _ in range(pchs)]
    if any(joinx) or start >= subs[src] or start < 2 or subs[ch_j] < start:
        raise SystemExit("unsuitable frame")
    if any(min(v, 32) < s for v, s in zip(vqsub, subs)) or shuff[ch_j] != 6:
        raise SystemExit("VQ subbands or Huffman scale factors not supported")
    sel = [[0] * 27 for _ in range(pchs)]
    for n, w in [(1, 1)] + [(n, 2) for n in range(2, 6)] + [(n, 3) for n in range(6, 11)]:
        for c in range(pchs):
            sel[c][n] = r.get(w)
    for n in range(1, 11):
        lim = 1 if n == 1 else 3 if n < 6 else 7
        for c in range(pchs):
            if sel[c][n] < lim:
                r.get(2)
    # Header: SUBS[j] and VQSUB[j] become start, JOINX[j] = src + 1.
    keep(0, 104 + 7)
    hdr = list(bits[104 + 7:r.pos])
    def put(pos, width, value):
        hdr[pos - 111:pos - 111 + width] = list("{:0{}b}".format(value, width))
    put(111 + 5 * ch_j, 5, start - 2)
    put(vqsub_pos + 5 * ch_j, 5, start - 1)
    put(joinx_pos + 3 * ch_j, 3, src + 1)
    out.append("".join(hdr))
    vqsub = [min(v, 32) for v in vqsub]

    # Side information, dropping channel j's subbands from start up.
    drop = lambda c, k: c == ch_j and k >= start
    ssc = r.get(2) + 1
    if ssc != 2:
        raise SystemExit("two subsubframes only")
    out.append(bits[r.pos - 2:r.pos + 3]); r.pos += 3
    pmode = [[0] * 32 for _ in range(pchs)]
    for c in range(pchs):
        for k in range(subs[c]):
            a = r.pos; pmode[c][k] = r.get(1)
            if not drop(c, k): keep(a, r.pos)
    for c in range(pchs):
        for k in range(subs[c]):
            if pmode[c][k]:
                a = r.pos; r.get(12)
                if not drop(c, k): keep(a, r.pos)
    abits = [[0] * 32 for _ in range(pchs)]
    for c in range(pchs):
        for k in range(vqsub[c]):
            a = r.pos
            abits[c][k] = r.get(5) if bhuff[c] == 6 else r.get(4) if bhuff[c] == 5 else r.huff(BITALLOC_12[bhuff[c]])
            if not drop(c, k): keep(a, r.pos)
    tmode = [[0] * 32 for _ in range(pchs)]
    for c in range(pchs):
        for k in range(subs[c]):
            if ssc > 1 and k < vqsub[c] and abits[c][k] > 0:
                a = r.pos; tmode[c][k] = r.huff(TMODE[thuff[c]])
                if not drop(c, k): keep(a, r.pos)
    width = {5: 6, 6: 7}
    for c in range(pchs):
        for k in range(subs[c]):
            for second in (0, 1):
                if (second == 0 and (k >= vqsub[c] or abits[c][k] > 0)) or \
                   (second == 1 and k < vqsub[c] and tmode[c][k]):
                    a = r.pos
                    if shuff[c] < 5:
                        r.huff("scales_%s_129" % "abcde"[shuff[c]])
                    else:
                        r.get(width.get(shuff[c], 0))
                    if not drop(c, k): keep(a, r.pos)
    # Joint fields: JOIN_SHUFF 5 (6-bit), one scale per joint subband.
    out.append("{:03b}".format(5))
    out.append("".join("{:06b}".format(jscale - 64) for _ in range(start, subs[src])))
    a = r.pos
    if pchs > 2 and mix:
        r.get(14 * pchs)
    if dynf:
        r.get(8)
    if lff:
        r.get(8 * 2 * lff * ssc + 8)
    keep(a, r.pos)

    # Audio data.
    for s in range(ssc):
        for c in range(pchs):
            for k in range(vqsub[c]):
                a = r.pos
                ab = abits[c][k]
                sl = sel[c][ab] if ab < 11 else 0
                if ab == 0:
                    pass
                elif ab < 11 and sl < len(SELECT[ab]):
                    for _ in range(8):
                        r.huff(SELECT[ab][sl])
                elif ab > 7:
                    r.get(8 * (ab - 3))
                else:
                    r.get(2 * [0, 7, 10, 12, 13, 15, 17, 19][ab])
                if not drop(c, k): keep(a, r.pos)
        if s == ssc - 1:
            a = r.pos
            if r.get(16) != 0xFFFF:
                raise SystemExit("lost sync while parsing (DSYNC)")
            keep(a, r.pos)
    body = "".join(out)
    if len(body) > len(bits):
        raise SystemExit("rewritten frame is longer")
    body += "0" * (len(bits) - len(body))
    return bytes(int(body[i:i + 8], 2) for i in range(0, len(body), 8))


def main():
    data = Path(sys.argv[1]).read_bytes()
    ch_j, src, start, jscale = map(int, sys.argv[3:7])
    if not 64 <= jscale < 128:
        raise SystemExit("J must be 64 to 127")
    out = bytearray()
    pos = 0
    while pos + 16 <= len(data):
        fsize = ((int.from_bytes(data[pos:pos + 8], "big") >> (64 - 46 - 14)) & 0x3FFF) + 1
        out += rewrite(data[pos:pos + fsize], ch_j, src, start, jscale)
        pos += fsize
    Path(sys.argv[2]).write_bytes(bytes(out))


if __name__ == "__main__":
    main()
