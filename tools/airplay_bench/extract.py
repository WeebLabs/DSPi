# extract.py dir N out.bin: single-packet CAFs -> blob of [u16 len][packet] records; prints size stats and cookie
import struct, sys
d, n, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]
recs, sizes, cookie = [], [], None
for i in range(n):
    b = open(f"{d}/{i}.caf", "rb").read()
    at, data, pakt = 8, None, None
    while at + 12 <= len(b):
        cid = b[at:at+4]; ln = struct.unpack(">q", b[at+4:at+12])[0]; body = b[at+12:at+12+ln]
        if cid == b"kuki":
            k = body.find(b"alac"); cookie = body[k+8:k+8+24] if k >= 0 else body[:24]
        if cid == b"data": data = body[4:]
        if cid == b"pakt": pakt = body
        at += 12 + ln
    # one packet: its size is the first pakt varint entry
    np_, = struct.unpack(">q", pakt[:8])
    p = pakt[24:]; v = 0; j = 0
    while True:
        c = p[j]; v = (v << 7) | (c & 0x7f); j += 1
        if not c & 0x80: break
    sizes.append(v); recs.append(struct.pack("<H", v) + data[:v])
open(out, "wb").write(b"".join(recs))
print(d, "packets", len(sizes), "mean", sum(sizes)/len(sizes), "min", min(sizes), "max", max(sizes), "cookie", cookie.hex())
