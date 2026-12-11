#!/usr/bin/env python3
"""Writes aac_tables.h and aac_enc_tables.h. Huffman codes and band offsets come from FFmpeg's
aactab.c (provenance: README.md); windows, twiddles, x^(4/3) and TNS maps are computed here.
Usage: python3 -I gen_tables.py <aactab.c> <aac_tables.h> <aac_enc_tables.h>
"""
import hashlib
import math
import re
import struct
import sys

# Per book: most lookups per codeword and the least first-level width. Chosen for about 1.15
# lookups per codeword within the 16,896 B table target (bluetooth_aac_plan.md 4.4).
BOOKS = {1: (2, 7), 2: (2, 7), 3: (3, 6), 4: (2, 7), 5: (3, 6), 6: (3, 7), 7: (2, 7), 8: (2, 7),
         9: (3, 7), 10: (2, 8), 11: (2, 8)}
SF_BOOK = (3, 7)


def c_array(src, name):
    m = re.search(r'\b' + re.escape(name) + r'\s*\[[^\]]*\]\s*=\s*\{(.*?)\};', src, re.S)
    if not m:
        sys.exit('array %s not found' % name)
    body = re.sub(r'/\*.*?\*/', '', m.group(1), flags=re.S)
    return [int(v, 0) for v in re.findall(r'-?0x[0-9a-fA-F]+|-?\d+', body)]


def c_floats(src, name):
    m = re.search(r'\b' + re.escape(name) + r'\s*\[[^\]]*\]\s*=\s*\{(.*?)\};', src, re.S)
    return [float(v) for v in re.findall(r'-?\d+\.\d+', m.group(1))]


def kraft_check(codes, what):
    total = sum(2.0 ** -ln for _, ln, _ in codes)
    seen = {}
    for c, ln, _ in codes:
        for c2, l2 in seen.items():
            short, long_ = (l2, ln) if l2 <= ln else (ln, l2)
            a, b = (c2[0], c) if l2 <= ln else (c, c2[0])
            if (b >> (long_ - short)) == a:
                sys.exit('%s: not a prefix code' % what)
        seen[(c, ln)] = ln
    return total


def build(codes, levels, min_w0=1):
    """Multi-level lookup with 16-bit entries, fewest entries for at most `levels` lookups.

    Leaf: bit 15 clear, bits 14..11 bits used at this level (0 = invalid), 10..0 payload.
    Node: bit 15 set, bits 14..11 width of the child table, 10..0 child offset from the base.
    """
    memo = {}

    def subset(prefix, plen):
        return [(c, ln, p) for c, ln, p in codes if ln > plen and (c >> (ln - plen)) == prefix] if plen else codes

    def cost(prefix, plen, lv):
        key = (prefix, plen, lv)
        if key in memo:
            return memo[key]
        sub = subset(prefix, plen)
        maxrel = max(ln - plen for _, ln, _ in sub)
        best = None
        for w in range(1, min(15, maxrel) + 1):
            if (lv == 1 and w < maxrel) or (plen == 0 and w < min(min_w0, maxrel)):
                continue
            total = 1 << w
            ok = True
            kids = {}
            for c, ln, _ in sub:
                if ln - plen > w:
                    kids[(c >> (ln - plen - w)) & ((1 << w) - 1)] = True
            for k in kids:
                if lv == 1:
                    ok = False
                    break
                sub_cost = cost((prefix << w) | k, plen + w, lv - 1)
                if sub_cost is None:
                    ok = False
                    break
                total += sub_cost[0]
            if ok and (best is None or total < best[0]):
                best = (total, w)
        memo[key] = best
        return best

    table = []

    def emit(prefix, plen, lv):
        _, w = cost(prefix, plen, lv)
        base = len(table)
        table.extend([0] * (1 << w))
        sub = subset(prefix, plen)
        kids = set()
        for c, ln, p in sub:
            rel = ln - plen
            if rel <= w:
                bits = (c & ((1 << rel) - 1)) << (w - rel)
                for i in range(1 << (w - rel)):
                    assert table[base + bits + i] == 0
                    table[base + bits + i] = (rel << 11) | p
            else:
                kids.add((c >> (rel - w)) & ((1 << w) - 1))
        for k in sorted(kids):
            cw, off = emit((prefix << w) | k, plen + w, lv - 1)
            assert off < 2048 and cw < 16
            table[base + k] = 0x8000 | (cw << 11) | off
        return w, base

    w0, _ = emit(0, 0, levels)
    return w0, table


def check_decode(codes, w0, table):
    """Every codeword decodes to its payload through the emitted table. Returns mean lookups."""
    mean = 0.0
    for c, ln, p in codes:
        looks = 1
        bits = c << (32 - ln)
        pos, w, e = 0, w0, table[(bits >> (32 - w0))]
        while e & 0x8000:
            pos += w
            looks += 1
            w = (e >> 11) & 15
            e = table[(e & 0x7FF) + (((bits << pos) & 0xFFFFFFFF) >> (32 - w))]
        assert ((e >> 11) & 15) + pos == ln and (e & 0x7FF) == p, (c, ln, p)
        mean += looks * 2.0 ** -ln
    return mean


def payload(cb, idx):
    """Unpacked values of codeword index idx, in the decoder's field layout (aac_dec.c)."""
    if cb <= 4:
        v = [idx // 27, (idx // 9) % 3, (idx // 3) % 3, idx % 3]
        return (v[0] << 6) | (v[1] << 4) | (v[2] << 2) | v[3]   # signed books: value + 1
    mod = {5: 9, 6: 9, 7: 8, 8: 8, 9: 13, 10: 13, 11: 17}[cb]
    return ((idx // mod) << 5) | (idx % mod)                    # books 5, 6: value + 4


def kbd(n, alpha):
    def i0(x):
        s, t, k = 1.0, 1.0, 1
        while t > 1e-20 * s:
            t *= (x / (2 * k)) ** 2
            s += t
            k += 1
        return s
    half = n // 2
    w = [i0(math.pi * alpha * math.sqrt(1.0 - ((2.0 * j / half) - 1.0) ** 2)) for j in range(half + 1)]
    tot = sum(w)
    out, acc = [], 0.0
    for j in range(half):
        acc += w[j]
        out.append(math.sqrt(acc / tot))
    return out


def fmt_floats(vals, per=6):
    lines = []
    for i in range(0, len(vals), per):
        f32 = [struct.unpack('<f', struct.pack('<f', v))[0] for v in vals[i:i + per]]
        lines.append('    ' + ' '.join('%.8ef,' % v for v in f32))   # 9 digits round-trip a float
    return '\n'.join(lines)


def fmt_ints(vals, per=12, f='%d'):
    lines = []
    for i in range(0, len(vals), per):
        lines.append('    ' + ' '.join((f % v) + ',' for v in vals[i:i + per]))
    return '\n'.join(lines)


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    raw = open(sys.argv[1], 'rb').read()
    sha = hashlib.sha256(raw).hexdigest()
    src = raw.decode('latin-1')

    sf_code = c_array(src, 'ff_aac_scalefactor_code')
    sf_bits = c_array(src, 'ff_aac_scalefactor_bits')
    assert len(sf_code) == 121 == len(sf_bits)
    books = []
    for cb in range(1, 12):
        codes = c_array(src, 'codes%d' % cb)
        bits = c_array(src, 'bits%d' % cb)
        assert len(codes) == len(bits) == {1: 81, 2: 81, 3: 81, 4: 81, 5: 81, 6: 81, 7: 64, 8: 64,
                                             9: 169, 10: 169, 11: 289}[cb]
        books.append((codes, bits))
    swb_long = c_array(src, 'swb_offset_1024_48')
    swb_short = c_array(src, 'swb_offset_128_48')
    assert len(swb_long) == 50 and swb_long[-1] == 1024 and len(swb_short) == 15 and swb_short[-1] == 128
    num_long = c_array(src, 'ff_aac_num_swb_1024')
    num_short = c_array(src, 'ff_aac_num_swb_128')
    tns_long = c_array(src, 'ff_tns_max_bands_1024')
    tns_short = c_array(src, 'ff_tns_max_bands_128')
    # Index 3 is 48 kHz, 4 is 44.1 kHz; both use the 48 kHz band tables.
    assert num_long[3] == num_long[4] == 49 and num_short[3] == num_short[4] == 14
    lists = re.search(r'ff_swb_offset_1024\[\]\s*=\s*\{(.*?)\};', src, re.S).group(1).split(',')
    assert lists[3].strip() == lists[4].strip() == 'swb_offset_1024_48'

    # Spectral Huffman: one table per book, concatenated.
    spec_tab, spec_base, spec_w0, spec_maxlen, spec_rows = [], [], [], [], []
    for cb in range(1, 12):
        codes, bits = books[cb - 1]
        cl = [(codes[i], bits[i], payload(cb, i)) for i in range(len(codes))]
        k = kraft_check(cl, 'book %d' % cb)
        assert abs(k - 1.0) < 1e-12, 'book %d incomplete (%r)' % (cb, k)
        w0, tab = build(cl, *BOOKS[cb])
        mean = check_decode(cl, w0, tab)
        spec_base.append(len(spec_tab))
        spec_w0.append(w0)
        spec_maxlen.append(max(bits))
        spec_tab.extend(tab)
        spec_rows.append((cb, len(tab), w0, max(bits), mean))
    assert len(spec_tab) < 65536
    sfl = [(sf_code[i], sf_bits[i], i) for i in range(121)]
    k = kraft_check(sfl, 'scalefactor book')
    assert abs(k - 1.0) < 1e-12
    sf_w0, sf_tab = build(sfl, *SF_BOOK)
    sf_mean = check_decode(sfl, sf_w0, sf_tab)

    # Windows; the sine windows are also the pre-rotation twiddles (aac_dec.c imdct).
    sin_long = [math.sin(math.pi * (n + 0.5) / 2048) for n in range(1024)]
    sin_short = [math.sin(math.pi * (n + 0.5) / 256) for n in range(128)]
    kbd_long = kbd(2048, 4.0)
    kbd_short = kbd(256, 6.0)
    quarter = [math.sin(math.pi * i / 1024) for i in range(513)]
    pow43 = [i ** (4.0 / 3.0) for i in range(128)]

    # TNS coefficient maps, 14496-3 4.6.9.3, by (coef_res, coef_compress); cross-checked against
    # FFmpeg's tns_tmp2_map, which holds the same values negated.
    tns = []
    tns_off = []
    for res in (3, 4):
        for comp in (0, 1):
            nb = res - comp
            iq = ((1 << (res - 1)) - 0.5) / (math.pi / 2)
            iqm = ((1 << (res - 1)) + 0.5) / (math.pi / 2)
            vals = []
            for raw_ in range(1 << nb):
                t = raw_ - (1 << nb) if raw_ & (1 << (nb - 1)) else raw_
                vals.append(math.sin(t / (iq if t >= 0 else iqm)))
            ff = c_floats(src, 'tns_tmp2_map_%d_%d' % (comp, res))
            assert len(ff) == len(vals) and max(abs(a + b) for a, b in zip(vals, ff)) < 1e-7
            tns_off.append(len(tns))
            tns.extend(vals)

    out = []
    w = out.append
    w('/*')
    w(' * aac_tables.h: generated by tools/aac_test/gen_tables.py. Do not edit; regenerate.')
    w(' * Huffman codes and band offsets: FFmpeg n7.1.1 libavcodec/aactab.c, sha256')
    w(' * %s (tools/aac_test/README.md). Layout: aac_dec.c.' % sha)
    w(' */')
    w('#ifndef AAC_TABLES_H')
    w('#define AAC_TABLES_H')
    w('')
    w('#include <stdint.h>')
    w('')
    w('#define AAC_HUFF_ENTRIES %d' % len(spec_tab))
    w('')
    w('// The RAM set (codec_dec in firmware, bluetooth_aac_plan.md 4.4): copied from this image at stream start.')
    w('typedef struct {')
    w('    float    sin_long[1024];    // sin(pi (n + 1/2) / 2048): window and long pre-rotation')
    w('    float    kbd_long[1024];    // KBD, alpha 4')
    w('    float    sin_short[128];    // sin(pi (n + 1/2) / 256): window and short pre-rotation')
    w('    float    kbd_short[128];    // KBD, alpha 6')
    w('    float    quarter[513];      // sin(pi i / 1024): post-rotations and FFT twiddles')
    w('    float    pow43[128];        // i^(4/3)')
    w('    uint16_t huff[AAC_HUFF_ENTRIES];   // spectral books 1 to 11, multi-level (aac_dec.c)')
    w('    uint16_t huff_base[11];')
    w('    uint8_t  huff_w0[11];')
    w('} AacTables;')
    w('')
    w('#define AAC_SF_W0 %d' % sf_w0)
    w('#define AAC_TNS_MAPS %d' % len(tns))
    w('')
    w('#ifdef AAC_TABLES_IMPL')
    w('const AacTables aac_tables_rom = {')
    w('    {\n%s\n    },' % fmt_floats(sin_long))
    w('    {\n%s\n    },' % fmt_floats(kbd_long))
    w('    {\n%s\n    },' % fmt_floats(sin_short))
    w('    {\n%s\n    },' % fmt_floats(kbd_short))
    w('    {\n%s\n    },' % fmt_floats(quarter))
    w('    {\n%s\n    },' % fmt_floats(pow43))
    w('    {\n%s\n    },' % fmt_ints(spec_tab, 12, '0x%04X'))
    w('    { %s },' % ', '.join(str(v) for v in spec_base))
    w('    { %s },' % ', '.join(str(v) for v in spec_w0))
    w('};')
    w('')
    w('// Flash only: scalefactor book (index 0..120), band offsets of 44.1 and 48 kHz, TNS maps.')
    w('static const uint16_t aac_sf_huff[%d] = {\n%s\n};' % (len(sf_tab), fmt_ints(sf_tab, 12, '0x%04X')))
    w('static const uint16_t aac_swb_long[50] = {\n%s\n};' % fmt_ints(swb_long, 13))
    w('static const uint8_t aac_swb_short[15] = { %s };' % ', '.join(str(v) for v in swb_short))
    w('static const uint8_t aac_tns_max_long[2] = { %d, %d };   // 48 kHz, 44.1 kHz' % (tns_long[3], tns_long[4]))
    w('#define AAC_TNS_MAX_SHORT %d' % tns_short[3])
    assert tns_short[3] == tns_short[4]
    w('// By (coef_res, coef_compress): offsets into aac_tns_map, which is indexed by the raw coded bits.')
    w('static const uint8_t aac_tns_off[4] = { %s };' % ', '.join(str(v) for v in tns_off))
    w('static const float aac_tns_map[%d] = {\n%s\n};' % (len(tns), fmt_floats(tns)))
    w('#else')
    w('extern const AacTables aac_tables_rom;')
    w('#endif')
    w('')
    w('#endif // AAC_TABLES_H')
    open(sys.argv[2], 'w').write('\n'.join(out) + '\n')

    enc = []
    e = enc.append
    e('// aac_enc_tables.h: generated by gen_tables.py from aactab.c (sha256 %s).' % sha)
    e('// Encoder side of the books for the synthetic stream writer in aac_test.c.')
    e('#include <stdint.h>')
    e('static const uint32_t enc_sf_code[121] = {\n%s\n};' % fmt_ints(sf_code, 8, '0x%05X'))
    e('static const uint8_t enc_sf_bits[121] = {\n%s\n};' % fmt_ints(sf_bits, 16))
    for cb in range(1, 12):
        codes, bits = books[cb - 1]
        e('static const uint16_t enc_codes%d[%d] = {\n%s\n};' % (cb, len(codes), fmt_ints(codes, 10, '0x%04X')))
        e('static const uint8_t enc_bits%d[%d] = {\n%s\n};' % (cb, len(bits), fmt_ints(bits, 16)))
    e('static const uint16_t *const enc_codes[12] = { 0, %s };' % ', '.join('enc_codes%d' % i for i in range(1, 12)))
    e('static const uint8_t *const enc_bits[12] = { 0, %s };' % ', '.join('enc_bits%d' % i for i in range(1, 12)))
    open(sys.argv[3], 'w').write('\n'.join(enc) + '\n')

    print('source sha256 %s' % sha)
    for cb, n, w0, ml, mean in spec_rows:
        print('book %2d: %4d entries (%5d B), first level %d bits, longest code %2d, %.3f lookups'
              % (cb, n, 2 * n, w0, ml, mean))
    print('spectral Huffman: %d entries, %d B (+%d B base and widths)' % (len(spec_tab), 2 * len(spec_tab), 33))
    print('scalefactor Huffman: %d entries, %d B, first level %d bits, %.3f lookups'
          % (len(sf_tab), 2 * len(sf_tab), sf_w0, sf_mean))


if __name__ == '__main__':
    main()
