"""Packs ALAC packets for m33_check.sh: CAF files (cookie and pakt read as alac_test.c reads them) and
[u16 length][packet] blobs (RAOP's fmtp 352/16/40/10/14/2). Records: 'C' + 8 B AlacConfig, 'P' + u32 + bytes.
Usage: pack.py OUT.bin FILE..."""
import struct
import sys


def caf(path):
    b = open(path, "rb").read()
    at, cfg, pakt, data = 8, None, None, None
    while at + 12 <= len(b):
        n = min(struct.unpack(">Q", b[at + 4:at + 12])[0], len(b) - at - 12)
        body = b[at + 12:at + 12 + n]
        if b[at:at + 4] == b"kuki":
            k = body
            for i in range(0, n - 31):
                if body[i:i + 4] == b"alac" and i >= 4 and struct.unpack(">I", body[i - 4:i])[0] >= 36:
                    k = body[i + 8:]
            cfg = (min(struct.unpack(">I", k[:4])[0], 0xFFFF), k[5], k[6], k[7], k[8], k[9])
        elif b[at:at + 4] == b"pakt":
            pakt = body
        elif b[at:at + 4] == b"data":
            data = body[4:]
        at += 12 + n
    count = struct.unpack(">Q", pakt[:8])[0]
    p, off, out = 24, 0, []
    for _ in range(count):
        v = 0
        while True:
            c = pakt[p]
            p += 1
            v = v << 7 | (c & 0x7F)
            if not c & 0x80:
                break
        out.append(data[off:off + v])
        off += v
    return cfg, out


def blob(path):
    b, at, out = open(path, "rb").read(), 0, []
    while at + 2 <= len(b):
        n = struct.unpack_from("<H", b, at)[0]
        out.append(b[at + 2:at + 2 + n])
        at += 2 + n
    return (352, 16, 40, 10, 14, 2), out


with open(sys.argv[1], "wb") as f:
    total = 0
    for path in sys.argv[2:]:
        cfg, pk = caf(path) if path.endswith(".caf") else blob(path)
        f.write(b"C" + struct.pack("<HBBBBBx", *cfg))
        for p in pk:
            f.write(b"P" + struct.pack("<I", len(p)) + p)
        total += len(pk)
    f.write(b"E")
print(f"packed {total} packets from {len(sys.argv) - 2} files")
