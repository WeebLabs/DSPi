/*
 * aac_test.c: host tests of the AAC-LC decoder and LATM parser (firmware/DSPi/radio/aac_dec.c,
 * aac_latm.c). run.sh drives the modes below; README.md says what each proves.
 */
#include "aac_dec.h"
#include "aac_enc_tables.h"
#include "codec_owner.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures;
#define CHECK(c, ...) do { if (!(c)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint64_t rng_state = 0x9E3779B97F4A7C15ull;
static uint32_t rnd(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return (uint32_t)(rng_state >> 16);
}
static unsigned rndn(unsigned n) { return n ? rnd() % n : 0; }
static void rnd_seed(uint64_t seed)
{
    uint64_t z = seed + 0x9E3779B97F4A7C15ull;   // splitmix64: never the all-zero xorshift state
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    rng_state = (z ^ (z >> 31)) | 1u;
}

// ---------------------------------------------------------------- bit writer

typedef struct {
    uint8_t buf[8192];
    size_t bits;
} BW;

static void put(BW *w, uint32_t v, unsigned n)
{
    for (int i = (int)n - 1; i >= 0; i--) {
        size_t byte = w->bits >> 3;
        if (byte >= sizeof w->buf)
            abort();
        if (((w->bits) & 7) == 0)
            w->buf[byte] = 0;
        if ((v >> i) & 1u)
            w->buf[byte] |= (uint8_t)(0x80u >> (w->bits & 7));
        w->bits++;
    }
}

static void put_align(BW *w)
{
    while (w->bits & 7)
        put(w, 0, 1);
}

static size_t bw_bytes(const BW *w) { return (w->bits + 7) >> 3; }

// ---------------------------------------------------------------- files

typedef struct {
    uint8_t *data;
    size_t len;
} Blob;

static Blob slurp(const char *path)
{
    Blob b = { 0, 0 };
    FILE *f = fopen(path, "rb");
    if (!f) {
        printf("FAIL cannot open %s\n", path);
        exit(2);
    }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    b.data = malloc(n > 0 ? (size_t)n : 1);
    b.len = n > 0 ? fread(b.data, 1, (size_t)n, f) : 0;
    fclose(f);
    return b;
}

#define MAX_FRAMES 20000
typedef struct {
    Blob file;
    unsigned n, sfi, chans;
    size_t off[MAX_FRAMES];
    unsigned len[MAX_FRAMES];
} Adts;

// Raw data blocks of an ADTS stream (one block per header).
static int adts_load(Adts *a, const char *path)
{
    a->file = slurp(path);
    a->n = 0;
    size_t p = 0;
    const uint8_t *d = a->file.data;
    while (p + 7 <= a->file.len && a->n < MAX_FRAMES) {
        if (d[p] != 0xFF || (d[p + 1] & 0xF6) != 0xF0)
            return -1;
        unsigned prot_absent = d[p + 1] & 1u, profile = d[p + 2] >> 6, sfi = (d[p + 2] >> 2) & 15u;
        unsigned chans = ((d[p + 2] & 1u) << 2) | (d[p + 3] >> 6);
        unsigned flen = ((d[p + 3] & 3u) << 11) | ((unsigned)d[p + 4] << 3) | (d[p + 5] >> 5);
        unsigned blocks = d[p + 6] & 3u, hdr = prot_absent ? 7u : 9u;
        if (profile != 1 || blocks != 0 || flen < hdr || p + flen > a->file.len)
            return -1;
        if (a->n == 0) {
            a->sfi = sfi;
            a->chans = chans;
        } else if (sfi != a->sfi || chans != a->chans) {
            return -1;
        }
        a->off[a->n] = p + hdr;
        a->len[a->n] = flen - hdr;
        a->n++;
        p += flen;
    }
    return a->n ? 0 : -1;
}

// ---------------------------------------------------------------- LATM writer

static void put_latm_value(BW *w, uint32_t v)
{
    unsigned n = v > 0xFFFFFF ? 4 : v > 0xFFFF ? 3 : v > 0xFF ? 2 : 1;
    put(w, n - 1, 2);
    put(w, v, 8 * n);
}

// The iPhone's StreamMuxConfig (plan section 7, Phase 0): version 1, a 22-bit ASC with 6 fill bits.
static void put_smc_iphone(BW *w, unsigned sfi, unsigned chans)
{
    put(w, 1, 1);           // audioMuxVersion
    put(w, 0, 1);           // audioMuxVersionA
    put_latm_value(w, 0xFF);
    put(w, 1, 1);           // allStreamsSameTimeFraming
    put(w, 0, 6);
    put(w, 0, 4);
    put(w, 0, 3);
    put_latm_value(w, 22);  // ascLen
    put(w, 2, 5);
    put(w, sfi, 4);
    put(w, chans, 4);
    put(w, 0, 3);
    put(w, 0, 6);           // fill
    put(w, 0, 3);           // frameLengthType
    put(w, 0xC0, 8);        // latmBufferFullness
    put(w, 0, 1);
    put(w, 0, 1);
}

// Version 0 with other data and a CRC byte, the other syntax the parser accepts.
static void put_smc_v0(BW *w, unsigned sfi, unsigned chans)
{
    put(w, 0, 1);
    put(w, 1, 1);
    put(w, 0, 6);
    put(w, 0, 4);
    put(w, 0, 3);
    put(w, 2, 5);
    put(w, sfi, 4);
    put(w, chans, 4);
    put(w, 0, 3);
    put(w, 0, 3);
    put(w, 0xFF, 8);
    put(w, 1, 1);           // otherDataPresent: 1 escape byte then the length byte
    put(w, 1, 1);
    put(w, 0, 8);
    put(w, 0, 1);
    put(w, 16, 8);
    put(w, 1, 1);
    put(w, 0x5A, 8);        // crcCheckSum
}

enum { FORM_IPHONE = 0, FORM_SAME = 1, FORM_V0 = 2 };

// One AudioMuxElement(1) around a raw frame; FORM_SAME has a 1-bit header, so the payload is not
// byte aligned.
static size_t latm_wrap(uint8_t *out, size_t cap, const uint8_t *raw, unsigned len, unsigned sfi, unsigned chans, int form)
{
    static BW w;
    w.bits = 0;
    if (form == FORM_SAME) {
        put(&w, 1, 1);
    } else {
        put(&w, 0, 1);
        if (form == FORM_IPHONE)
            put_smc_iphone(&w, sfi, chans);
        else
            put_smc_v0(&w, sfi, chans);
    }
    unsigned l = len;
    while (l >= 255) {
        put(&w, 255, 8);
        l -= 255;
    }
    put(&w, l, 8);
    for (unsigned i = 0; i < len; i++)
        put(&w, raw[i], 8);
    if (form == FORM_V0)
        put(&w, 0xA5A5, 16);   // the other data the config announced
    size_t n = bw_bytes(&w);
    if (n > cap)
        abort();
    memcpy(out, w.buf, n);
    return n;
}

// ---------------------------------------------------------------- decode helpers

static AacDec dec;

static void dec_setup(AacDec *d, unsigned sfi, unsigned chans)
{
    aac_dec_init(d, &aac_tables_rom, (uint8_t)sfi, (uint8_t)chans);
    d->s.rng = 0x1f2e3d4cu;   // FFmpeg's PNS seed, so its noise can be compared sample for sample
    d->s.pns_indep = 1;
}

static int decode_raw(AacDec *d, const uint8_t *p, unsigned len, int16_t *pcm)
{
    AacBits b;
    aac_bits_init(&b, p, len ? len : 1, 0, len);
    return aac_dec_frame(d, &b, pcm);
}

// Through LATM, from a ring of ring_size bytes holding the record at start (wrapping).
static int decode_latm_ring(AacDec *d, AacLatm *l, const uint8_t *ring, uint32_t ring_size, uint32_t start, uint32_t len, int16_t *pcm)
{
    AacBits b, rb;
    aac_bits_init(&b, ring, ring_size, start, len);
    AacLatm ref = *l;   // the same parse with the StreamMuxConfig compare off (aac_latm.c smc_same())
    ref.smc_n = 0;
    rb = b;
    int want = aac_latm_parse(&ref, &rb);
    int r = aac_latm_parse(l, &b);
    CHECK(r == want && b.used == rb.used && b.avail == rb.avail && l->have == ref.have && l->version == ref.version &&
          l->other == ref.other, "LATM: the compare path differs from a full parse (%d against %d)", r, want);
    if (r < 0)
        return r;
    return aac_dec_frame(d, &b, pcm);
}

static int decode_latm(AacDec *d, AacLatm *l, const uint8_t *rec, unsigned len, int16_t *pcm)
{
    return decode_latm_ring(d, l, rec, len ? len : 1, 0, len, pcm);
}

// ---------------------------------------------------------------- stats

#ifdef AAC_DEC_STATS
#define NSTAT 40
static void stats_vec(const AacStats *s, uint32_t *v)
{
    unsigned i = 0;
    v[i++] = s->frames;
    for (int k = 0; k < 4; k++) v[i++] = s->seq[k];
    v[i++] = s->shape[0];
    v[i++] = s->shape[1];
    for (int k = 0; k < 16; k++) v[i++] = s->cb[k];
    v[i++] = s->ms_bands;
    v[i++] = s->is_bands[0];
    v[i++] = s->is_bands[1];
    v[i++] = s->pns_bands;
    v[i++] = s->pns_corr;
    v[i++] = s->tns_long;
    v[i++] = s->tns_short;
    v[i++] = s->pulse_frames;
    v[i++] = s->pulses;
    v[i++] = s->escapes;
    v[i++] = s->grouped;
    v[i++] = s->cpe_split;
    v[i++] = s->dse;
    v[i++] = s->fil;
    v[i++] = s->side_max;
    while (i < NSTAT) v[i++] = 0;
}
static const char *const stat_names[NSTAT] = {
    "frames", "long", "start", "short", "stop", "sine", "kbd",
    "cb0", "cb1", "cb2", "cb3", "cb4", "cb5", "cb6", "cb7", "cb8", "cb9", "cb10", "cb11", "cb12", "noise", "is2", "is",
    "ms_bands", "is_out_bands", "is_in_bands", "pns_bands", "pns_corr", "tns_long", "tns_short",
    "pulse_frames", "pulses", "escapes", "grouped", "cpe_split", "dse", "fil", "side_max", "", ""
};
#endif

// ---------------------------------------------------------------- vector mode

static int16_t pcm_a[AAC_FRAME * 2], pcm_b[AAC_FRAME * 2];
static uint8_t rec[8192];

static int16_t ref16(float f)
{
    float v = f * 32768.0f;
    v = rintf(v);
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)v;
}

// Decodes every frame raw and through LATM (the three header forms, rotating) and compares
// with the FFmpeg reference. Prints the error and appends the tool counters to stats_path.
static int run_vector(const char *name, const char *aac, const char *ref, const char *stats_path)
{
    static Adts a;
    if (adts_load(&a, aac) < 0) {
        printf("FAIL %s: not a single-block AAC-LC ADTS stream\n", name);
        return 1;
    }
    Blob r = slurp(ref);
    size_t nref = r.len / (4 * a.chans);
    const float *rf = (const float *)(const void *)r.data;
    static AacDec dl;
    AacLatm l;
    dec_setup(&dec, a.sfi, a.chans);
    dec_setup(&dl, a.sfi, a.chans);
    aac_latm_init(&l, (uint8_t)a.sfi, (uint8_t)a.chans);
    unsigned worst = 0, over = 0, errs = 0, latm_bad = 0, clip = 0;
    double sum = 0, energy = 0;
    size_t cmp = 0;
    for (unsigned f = 0; f < a.n; f++) {
        const uint8_t *p = a.file.data + a.off[f];
        int x = decode_raw(&dec, p, a.len[f], pcm_a);
        size_t n = latm_wrap(rec, sizeof rec, p, a.len[f], a.sfi, a.chans, (int)(f % 3));
        int y = decode_latm(&dl, &l, rec, (unsigned)n, pcm_b);
        if (x != (int)AAC_FRAME) {
            errs++;
            if (errs < 5)
                printf("  %s frame %u: decode error %d\n", name, f, x);
            continue;
        }
        if (y != x || memcmp(pcm_a, pcm_b, sizeof pcm_a))
            latm_bad++;
        for (unsigned i = 0; i < AAC_FRAME; i++) {
            size_t t = (size_t)f * AAC_FRAME + i;
            if (t >= nref)
                break;
            for (unsigned ch = 0; ch < a.chans; ch++) {
                int16_t want = ref16(rf[t * a.chans + ch]);
                int16_t got = pcm_a[2 * i + ch];
                unsigned e = (unsigned)abs(want - got);
                if (want == 32767 || want == -32768)
                    clip++;
                energy += (double)want * want;
                if (e > worst)
                    worst = e;
                if (e > 1) {
                    if (over < 5)
                        printf("  %s frame %u sample %u ch %u: got %d want %d\n", name, f, i, ch, got, want);
                    over++;
                }
                sum += e;
                cmp++;
            }
            if (a.chans == 1 && pcm_a[2 * i + 1] != pcm_a[2 * i])
                latm_bad++;
        }
    }
    bool len_ok = nref == (size_t)a.n * AAC_FRAME;
    unsigned big = 0, run = a.sfi == 4 ? 12u : 13u, most = 0;   // the plan 4.3 ring window
    uint64_t bytes = 0;
    for (unsigned f = 0; f < a.n; f++) {
        big = a.len[f] > big ? a.len[f] : big;
        bytes += a.len[f];
        unsigned w = 0;
        for (unsigned k = f; k < f + run && k < a.n; k++)
            w += a.len[k];
        most = w > most ? w : most;
    }
    printf("%-16s %4s kHz %uch %3u frames %4.0f kbit/s max %4u B %2u-run %5u B  rms %5.0f clipped %4u  worst %u LSB"
           " mean %.5f LSB  >1 LSB %u%s\n", name, a.sfi == 4 ? "44.1" : "48", a.chans, a.n,
           (double)bytes * 8.0 * (a.sfi == 4 ? 44100.0 : 48000.0) / (1024.0 * a.n) / 1000.0, big, run, most,
           cmp ? sqrt(energy / (double)cmp) : 0.0, clip, worst, cmp ? sum / (double)cmp : 0.0, over,
           len_ok ? "" : "  (reference length differs)");
    int bad = errs || over || latm_bad || !len_ok || cmp == 0;
    if (errs) printf("FAIL %s: %u frames failed to decode\n", name, errs);
    if (latm_bad) printf("FAIL %s: %u frames differ through LATM\n", name, latm_bad);
    if (!len_ok) printf("FAIL %s: reference has %zu samples, expected %u\n", name, nref, a.n * AAC_FRAME);
    if (over) printf("FAIL %s: %u samples more than 1 LSB from the reference\n", name, over);
#ifdef AAC_DEC_STATS
    if (stats_path) {
        uint32_t v[NSTAT];
        stats_vec(&dec.st, v);
        FILE *sf = fopen(stats_path, "a");
        fprintf(sf, "%s", name);
        for (int i = 0; i < NSTAT; i++)
            fprintf(sf, " %u", v[i]);
        fprintf(sf, "\n");
        fclose(sf);
    }
#else
    (void)stats_path;
#endif
    free(r.data);
    free(a.file.data);
    return bad;
}

// ---------------------------------------------------------------- ring wrap and truncation

static int run_wrap(const char *aac, unsigned first, unsigned frames)
{
    static Adts a;
    static AacDec base, d;
    if (adts_load(&a, aac) < 0)
        return 1;
    dec_setup(&base, a.sfi, a.chans);
    AacLatm l;
    aac_latm_init(&l, (uint8_t)a.sfi, (uint8_t)a.chans);
    enum { RING = 3001 };
    static uint8_t ring[RING];
    unsigned bad = 0, tried = 0, most = 0;
    if (first > a.n)
        first = a.n;
    if (frames > a.n - first)
        frames = a.n - first;
    for (unsigned f = 0; f < first; f++) {   // the decoder state the records under test start from
        size_t n = latm_wrap(rec, sizeof rec, a.file.data + a.off[f], a.len[f], a.sfi, a.chans, (int)(f & 1));
        decode_latm(&base, &l, rec, (unsigned)n, pcm_a);
    }
    for (unsigned f = first; f < first + frames; f++) {
        const uint8_t *p = a.file.data + a.off[f];
        size_t n = latm_wrap(rec, sizeof rec, p, a.len[f], a.sfi, a.chans, (int)(f & 1));
        most = n > most ? (unsigned)n : most;
        d = base;
        AacLatm l2 = l;
        int want = decode_latm(&d, &l2, rec, (unsigned)n, pcm_a);
        for (unsigned o = 1; o < n; o++) {   // o bytes before the ring end, the rest after
            uint32_t start = RING - o;
            memset(ring, 0xEE, sizeof ring);
            for (size_t i = 0; i < n; i++)
                ring[(start + i) % RING] = rec[i];
            d = base;
            l2 = l;
            int got = decode_latm_ring(&d, &l2, ring, RING, start, (uint32_t)n, pcm_b);
            tried++;
            if (got != want || memcmp(pcm_a, pcm_b, sizeof pcm_a))
                bad++;
        }
        decode_latm(&base, &l, rec, (unsigned)n, pcm_a);
    }
    printf("ring wrap: %u LATM records (largest %u B), %u split points (every byte offset), %u differ from the linear decode\n",
           frames, most, tried, bad);
    if (bad)
        printf("FAIL ring wrap: %u decodes differ from the linear decode\n", bad);
    free(a.file.data);
    return bad != 0;
}

static int run_trunc(const char *aac, unsigned frames)
{
    static Adts a;
    if (adts_load(&a, aac) < 0)
        return 1;
    unsigned ok = 0, rej = 0;
    AacLatm l;
    if (frames > a.n)
        frames = a.n;
    for (unsigned f = 0; f < frames; f++) {
        const uint8_t *p = a.file.data + a.off[f];
        size_t n = latm_wrap(rec, sizeof rec, p, a.len[f], a.sfi, a.chans, FORM_IPHONE);
        AacLatm warm;   // has accepted this StreamMuxConfig, so cut records meet the compare path too
        AacBits wb;
        aac_latm_init(&warm, (uint8_t)a.sfi, (uint8_t)a.chans);
        aac_bits_init(&wb, rec, (uint32_t)n, 0, (uint32_t)n);
        CHECK(aac_latm_parse(&warm, &wb) > 0, "frame %u: whole record refused", f);
        for (unsigned cut = 0; cut < n; cut++) {   // exact-size copies, so ASan sees any overread
            uint8_t *buf = malloc(cut ? cut : 1);
            memcpy(buf, rec, cut);
            dec_setup(&dec, a.sfi, a.chans);
            aac_latm_init(&l, (uint8_t)a.sfi, (uint8_t)a.chans);
            int r = decode_latm(&dec, &l, buf, cut, pcm_a);
            (*(r == (int)AAC_FRAME ? &ok : &rej))++;
            l = warm;
            dec_setup(&dec, a.sfi, a.chans);
            r = decode_latm(&dec, &l, buf, cut, pcm_a);
            (*(r == (int)AAC_FRAME ? &ok : &rej))++;
            free(buf);
            if (cut < a.len[f]) {
                buf = malloc(cut ? cut : 1);
                memcpy(buf, p, cut);
                dec_setup(&dec, a.sfi, a.chans);
                r = decode_raw(&dec, buf, cut, pcm_a);
                (*(r == (int)AAC_FRAME ? &ok : &rej))++;
                free(buf);
            }
        }
    }
    printf("truncation: %u frames cut at every length: %u rejected, %u decoded\n", frames, rej, ok);
    CHECK(ok == 0, "a truncated frame decoded (%u)", ok);
    free(a.file.data);
    return 0;
}

// ---------------------------------------------------------------- fuzz

static int run_fuzz(const char *aac, unsigned iters, uint64_t seed)
{
    static Adts a;
    if (adts_load(&a, aac) < 0)
        return 1;
    rnd_seed(seed);
    unsigned res[8] = { 0 };
    AacLatm l;
    dec_setup(&dec, a.sfi, a.chans);
    aac_latm_init(&l, (uint8_t)a.sfi, (uint8_t)a.chans);
    static uint8_t ring[2048];
    for (unsigned it = 0; it < iters; it++) {
        unsigned f = rndn(a.n);
        bool latm = rnd() & 1;
        size_t n = latm ? latm_wrap(rec, sizeof rec, a.file.data + a.off[f], a.len[f], a.sfi, a.chans, (int)rndn(3))
                        : a.len[f];
        if (!latm)
            memcpy(rec, a.file.data + a.off[f], n);
        switch (rndn(5)) {
        case 0:
        case 1: {
            unsigned k = 1 + rndn(8);
            for (unsigned i = 0; i < k && n; i++)
                rec[rndn((unsigned)n)] ^= (uint8_t)(1u << rndn(8));
            break;
        }
        case 2: {
            unsigned at = rndn((unsigned)n), k = 1 + rndn(16);
            for (unsigned i = 0; i < k && at + i < n; i++)
                rec[at + i] = (uint8_t)rnd();
            break;
        }
        case 3:
            n = rndn((unsigned)n + 1);
            break;
        default:
            n = rndn(1200);
            for (size_t i = 0; i < n; i++)
                rec[i] = (uint8_t)rnd();
            break;
        }
        int r;
        if (rnd() & 1) {
            uint8_t *buf = malloc(n ? n : 1);
            memcpy(buf, rec, n);
            r = latm ? decode_latm(&dec, &l, buf, (unsigned)n, pcm_a) : decode_raw(&dec, buf, (unsigned)n, pcm_a);
            free(buf);
        } else {   // the record wrapping at a random point of a ring
            uint32_t start = rndn(sizeof ring);
            if (n > sizeof ring)
                n = sizeof ring;
            for (size_t i = 0; i < n; i++)
                ring[(start + i) % sizeof ring] = rec[i];
            if (latm) {
                r = decode_latm_ring(&dec, &l, ring, sizeof ring, start, (uint32_t)n, pcm_a);
            } else {
                AacBits b;
                aac_bits_init(&b, ring, sizeof ring, start, (uint32_t)n);
                r = aac_dec_frame(&dec, &b, pcm_a);
            }
        }
        res[r == (int)AAC_FRAME ? 0 : (unsigned)(-r) < 8 ? (unsigned)(-r) : 7]++;
        if (rndn(64) == 0) {
            dec_setup(&dec, a.sfi, a.chans);
            aac_latm_init(&l, (uint8_t)a.sfi, (uint8_t)a.chans);
        }
    }
    printf("fuzz %u records: decoded %u, short %u, syntax %u, unsupported %u, config %u, state %u\n", iters, res[0],
           res[1], res[2], res[3], res[4], res[5]);
    CHECK(res[5] == 0, "state errors in fuzz: %u", res[5]);
    free(a.file.data);
    return 0;
}

// ---------------------------------------------------------------- synthetic streams

/*
 * Random but valid AAC-LC frames that use every tool, pulse data included (no encoder at hand
 * emits pulses). Written as ADTS for FFmpeg to decode as the reference.
 */
typedef struct {
    unsigned sfi, chans, pns, prev_seq[2];
} Synth;

static const uint16_t sw_long[50] = { 0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 48, 56, 64, 72, 80, 88, 96, 108, 120,
    132, 144, 160, 176, 196, 216, 240, 264, 292, 320, 352, 384, 416, 448, 480, 512, 544, 576, 608, 640, 672, 704, 736,
    768, 800, 832, 864, 896, 928, 1024 };
static const uint8_t sw_short[15] = { 0, 4, 8, 12, 16, 20, 28, 36, 44, 56, 68, 80, 96, 112, 128 };

typedef struct {
    unsigned seq, shape, max_sfb, groups, glen[8], grouping;
    unsigned cb[112];
} SIcs;

static void sy_ics_info(BW *w, const SIcs *c)
{
    put(w, 0, 1);
    put(w, c->seq, 2);
    put(w, c->shape, 1);
    if (c->seq == 2) {
        put(w, c->max_sfb, 4);
        put(w, c->grouping, 7);
    } else {
        put(w, c->max_sfb, 6);
        put(w, 0, 1);
    }
}

static void sy_pick_info(Synth *s, SIcs *c, unsigned ch)
{
    unsigned p = s->prev_seq[ch];
    unsigned r = rndn(4);
    if (p == 0 || p == 3)
        c->seq = r == 0 ? 1 : 0;
    else
        c->seq = r == 0 ? 3 : 2;
    c->shape = rnd() & 1;
    if (c->seq == 2) {
        c->max_sfb = rndn(15);
        c->grouping = rndn(128);
        c->groups = 1;
        c->glen[0] = 1;
        for (int i = 6; i >= 0; i--) {
            if ((c->grouping >> i) & 1)
                c->glen[c->groups - 1]++;
            else
                c->glen[c->groups++] = 1;
        }
    } else {
        c->max_sfb = rndn(5) == 0 ? rndn(50) : 30 + rndn(20);
        c->groups = 1;
        c->glen[0] = 1;
    }
}

static unsigned sy_lav(unsigned cb)
{
    static const unsigned lav[12] = { 0, 1, 1, 2, 2, 4, 4, 7, 7, 12, 12, 16 };
    return lav[cb];
}

static void sy_put_esc(BW *w, unsigned m)
{
    unsigned nb = 4;
    while ((1u << (nb + 1)) <= m)
        nb++;
    for (unsigned i = 4; i < nb; i++)
        put(w, 1, 1);
    put(w, 0, 1);
    put(w, m - (1u << nb), nb);
}

static void sy_ics(Synth *s, BW *w, SIcs *c, unsigned ch, bool common, unsigned *pns_ch0)
{
    bool sh = c->seq == 2;
    unsigned gg = 95 + rndn(25);
    put(w, gg, 8);
    if (!common)
        sy_ics_info(w, c);
    // Sections.
    unsigned bits = sh ? 3 : 5, esc = (1u << bits) - 1;
    for (unsigned g = 0; g < c->groups; g++) {
        unsigned k = 0;
        while (k < c->max_sfb) {
            unsigned len = 1 + rndn(c->max_sfb - k < 6 ? c->max_sfb - k : 6);
            unsigned cb;
            unsigned r = rndn(20);
            if (r < 2)
                cb = 0;
            else if (r < 4 && s->pns)
                cb = 13;
            else if (r < 6 && ch == 1 && common)
                cb = 14 + (rnd() & 1);
            else
                cb = 1 + rndn(11);
            put(w, cb, 4);
            unsigned l = len;
            while (l >= esc) {
                put(w, esc, bits);
                l -= esc;
            }
            put(w, l, bits);
            for (unsigned i = 0; i < len; i++)
                c->cb[g * c->max_sfb + k + i] = cb;
            k += len;
        }
    }
    // Scalefactors.
    int sf = (int)gg, is = 0, nrg = (int)gg - 90;
    bool first = true;
    for (unsigned i = 0; i < c->groups * c->max_sfb; i++) {
        unsigned cb = c->cb[i];
        if (cb == 0)
            continue;
        int d = (int)rndn(13) - 6;
        if (cb == 13) {
            if (first) {
                int t = (int)rndn(21) - 10;
                put(w, (uint32_t)(t + 256), 9);
                nrg += t;
                first = false;
                continue;
            }
            nrg += d;
        } else if (cb >= 14) {
            is += d;
        } else {
            if (sf + d < 70 || sf + d > 135)
                d = -d;
            sf += d;
        }
        put(w, enc_sf_code[d + 60], enc_sf_bits[d + 60]);
    }
    (void)is;
    (void)nrg;
    // Pulses, in Huffman-coded bands below max_sfb only.
    unsigned np = 0, ppos[4], pamp[4];
    if (!sh && c->max_sfb > 4 && rndn(3) == 0) {
        unsigned start = rndn(c->max_sfb - 2), pos = sw_long[start];
        np = 1 + rndn(4);
        unsigned limit = sw_long[c->max_sfb];
        unsigned off[4];
        for (unsigned i = 0; i < np; i++) {
            off[i] = rndn(32);
            if (pos + off[i] >= limit)
                off[i] = 0;
            pos += off[i];
            ppos[i] = pos;
            pamp[i] = rndn(16);
        }
        put(w, 1, 1);
        put(w, np - 1, 2);
        put(w, start, 6);
        for (unsigned i = 0; i < np; i++) {
            put(w, off[i], 5);
            put(w, pamp[i], 4);
        }
    } else {
        put(w, 0, 1);
    }
    (void)ppos;
    (void)pamp;
    // TNS.
    if (rndn(2)) {
        put(w, 1, 1);
        unsigned nwin = sh ? 8 : 1;
        for (unsigned win = 0; win < nwin; win++) {
            unsigned nf = rndn(sh ? 2 : 4);
            put(w, nf, sh ? 1 : 2);
            if (!nf)
                continue;
            unsigned res = rnd() & 1;
            put(w, res, 1);
            for (unsigned f = 0; f < nf; f++) {
                put(w, rndn(sh ? 16 : 64), sh ? 4 : 6);
                unsigned order = rndn(sh ? 8 : 13);
                put(w, order, sh ? 3 : 5);
                if (!order)
                    continue;
                unsigned comp = rnd() & 1, nb = res + 3 - comp;
                put(w, rnd() & 1, 1);
                put(w, comp, 1);
                for (unsigned i = 0; i < order; i++) {
                    // Parcors within +-0.43, as encoders send. Order 12 at +-0.78 magnifies the rounding
                    // of FFmpeg's 8-digit TNS constants past 1 LSB (README.md "TNS constants").
                    int v = (int)rndn(3) - 1;
                    put(w, (uint32_t)v & ((1u << nb) - 1), nb);
                }
            }
        }
    } else {
        put(w, 0, 1);
    }
    put(w, 0, 1);   // gain control
    // Spectral data, in bitstream order: group, section band, window, coefficient.
    for (unsigned g = 0; g < c->groups; g++) {
        for (unsigned b = 0; b < c->max_sfb; b++) {
            unsigned cb = c->cb[g * c->max_sfb + b];
            if (cb == 0 || cb >= 13)
                continue;
            unsigned width = sh ? sw_short[b + 1] - sw_short[b] : sw_long[b + 1] - sw_long[b];
            unsigned lav = sy_lav(cb), dim = cb <= 4 ? 4 : 2;
            bool sgn = cb == 1 || cb == 2 || cb == 5 || cb == 6;
            for (unsigned win = 0; win < c->glen[g]; win++) {
                for (unsigned k = 0; k < width; k += dim) {
                    int v[4];
                    unsigned idx = 0;
                    for (unsigned i = 0; i < dim; i++) {
                        unsigned mag = rndn(3) ? rndn(lav + 1) : 0;
                        if (cb == 11 && mag == 16)
                            mag = rndn(4) ? 16 + rndn(48) : 16 + rndn(2000);
                        v[i] = (rnd() & 1) ? -(int)mag : (int)mag;
                        if (!sgn && mag == 0)
                            v[i] = 0;
                    }
                    for (unsigned i = 0; i < dim; i++) {
                        int x = v[i];
                        unsigned code;
                        if (sgn)
                            code = (unsigned)(x + (int)lav);
                        else
                            code = (unsigned)(abs(x) > 16 ? 16 : abs(x));
                        idx = idx * (sgn ? 2 * lav + 1 : (cb == 11 ? 17 : lav + 1)) + code;
                    }
                    put(w, enc_codes[cb][idx], enc_bits[cb][idx]);
                    if (!sgn) {
                        for (unsigned i = 0; i < dim; i++)
                            if (v[i])
                                put(w, v[i] < 0, 1);
                        if (cb == 11)
                            for (unsigned i = 0; i < 2; i++)
                                if (abs(v[i]) >= 16)
                                    sy_put_esc(w, (unsigned)abs(v[i]));
                    }
                }
            }
        }
    }
    (void)pns_ch0;
}

static size_t sy_frame(Synth *s, uint8_t *out)
{
    static BW w;
    w.bits = 0;
    if (rndn(6) == 0) {   // a fill element ahead of the audio
        unsigned cnt = rndn(20);
        put(&w, 6, 3);
        put(&w, cnt < 15 ? cnt : 15, 4);
        if (cnt >= 15)
            put(&w, cnt - 14, 8);
        if (cnt) {
            put(&w, 0, 4);   // EXT_FILL
            put(&w, 0, 4);
            for (unsigned i = 1; i < cnt; i++)
                put(&w, 0xA5, 8);
        }
    }
    if (rndn(8) == 0) {   // a data stream element, byte aligned
        put(&w, 4, 3);
        put(&w, 0, 4);
        put(&w, 1, 1);
        unsigned cnt = rndn(10);
        put(&w, cnt, 8);
        put_align(&w);
        for (unsigned i = 0; i < cnt; i++)
            put(&w, rnd() & 0xFF, 8);
    }
    SIcs c[2];
    memset(c, 0, sizeof c);
    if (s->chans == 1) {
        put(&w, 0, 3);
        put(&w, 0, 4);
        sy_pick_info(s, &c[0], 0);
        sy_ics(s, &w, &c[0], 0, false, 0);
        s->prev_seq[0] = c[0].seq;
    } else {
        put(&w, 1, 3);
        put(&w, 0, 4);
        bool common = rndn(6) != 0 && s->prev_seq[0] == s->prev_seq[1];   // else ch1's transition breaks
        put(&w, common, 1);
        sy_pick_info(s, &c[0], 0);
        if (common) {
            c[1] = c[0];
            s->prev_seq[1] = s->prev_seq[0];
            sy_ics_info(&w, &c[0]);
            unsigned msp = rndn(3);
            put(&w, msp, 2);
            if (msp == 1)
                for (unsigned i = 0; i < c[0].groups * c[0].max_sfb; i++)
                    put(&w, rnd() & 1, 1);
        } else {
            sy_pick_info(s, &c[1], 1);
        }
        sy_ics(s, &w, &c[0], 0, common, 0);
        sy_ics(s, &w, &c[1], 1, common, 0);
        s->prev_seq[0] = c[0].seq;
        s->prev_seq[1] = c[1].seq;
    }
    put(&w, 7, 3);
    put_align(&w);
    size_t n = bw_bytes(&w);
    memcpy(out, w.buf, n);
    return n;
}

static int run_synth(const char *path, uint64_t seed, unsigned frames, unsigned chans, unsigned sfi, unsigned pns)
{
    rnd_seed(seed);
    Synth s = { sfi, chans, pns, { 0, 0 } };
    FILE *f = fopen(path, "wb");
    static uint8_t raw[8192];
    for (unsigned i = 0; i < frames; i++) {
        size_t n = sy_frame(&s, raw);
        unsigned flen = (unsigned)n + 7;
        uint8_t h[7] = { 0xFF, 0xF1, (uint8_t)((1u << 6) | (sfi << 2) | (chans >> 2)),
                         (uint8_t)(((chans & 3u) << 6) | (flen >> 11)), (uint8_t)(flen >> 3),
                         (uint8_t)(((flen & 7u) << 5) | 0x1F), 0xFC };
        fwrite(h, 1, 7, f);
        fwrite(raw, 1, n, f);
    }
    fclose(f);
    return 0;
}

// ---------------------------------------------------------------- correlated PNS

static unsigned corr_bands, corr_bad;
static void corr_hook(const AacDec *d)
{
    const AacSide *s = &d->s;
    if (s->chans != 2 || !s->common)
        return;
    const AacIcs *i0 = &s->ics[0], *i1 = &s->ics[1];
    for (unsigned g = 0, win0 = 0; g < i0->groups; win0 += i0->glen[g], g++) {
        for (unsigned b = 0; b < i0->max_sfb; b++) {
            unsigned idx = g * i0->max_sfb + b;
            if (i0->cb[idx] != 13 || i1->cb[idx] != 13 || !((s->ms[idx >> 3] >> (idx & 7)) & 1))
                continue;
            bool sh = i0->seq == 2;
            unsigned lo = sh ? sw_short[b] : sw_long[b], hi = sh ? sw_short[b + 1] : sw_long[b + 1];
            for (unsigned w = 0; w < i0->glen[g]; w++) {
                const float *l = d->spec[0] + (win0 + w) * 128 + lo, *r = d->spec[1] + (win0 + w) * 128 + lo;
                float k = l[0] != 0.0f ? r[0] / l[0] : 0.0f;
                for (unsigned i = 0; i < hi - lo; i++)
                    if (fabsf(r[i] - k * l[i]) > 1e-4f * fabsf(r[i]) + 1e-20f)
                        corr_bad++;
                corr_bands++;
            }
        }
    }
}

static int run_corr(const char *aac, const char *stats_path)
{
    static Adts a;
    if (adts_load(&a, aac) < 0)
        return 1;
    dec_setup(&dec, a.sfi, a.chans);
    dec.s.pns_indep = 0;
    aac_dec_test_hook = corr_hook;
    unsigned errs = 0;
    for (unsigned f = 0; f < a.n; f++)
        if (decode_raw(&dec, a.file.data + a.off[f], a.len[f], pcm_a) != (int)AAC_FRAME)
            errs++;
    aac_dec_test_hook = 0;
    printf("correlated PNS: %u window bands, %u coefficients off the left channel's vector, %u frame errors\n", corr_bands,
           corr_bad, errs);
    CHECK(corr_bands > 0 && corr_bad == 0 && errs == 0, "correlated noise");
#ifdef AAC_DEC_STATS
    uint32_t v[NSTAT];
    stats_vec(&dec.st, v);
    FILE *sf = fopen(stats_path, "a");
    fprintf(sf, "corr_pns");
    for (int i = 0; i < NSTAT; i++)
        fprintf(sf, " %u", v[i]);
    fprintf(sf, "\n");
    fclose(sf);
#else
    (void)stats_path;
#endif
    free(a.file.data);
    return 0;
}

// ---------------------------------------------------------------- self tests

static void test_huffman(void)
{
    dec_setup(&dec, 4, 2);
    static const unsigned sizes[12] = { 0, 81, 81, 81, 81, 81, 81, 64, 64, 169, 169, 289 };
    unsigned bad = 0, n = 0;
    for (unsigned cb = 1; cb <= 11; cb++) {
        for (unsigned i = 0; i < sizes[cb]; i++) {
            BW w;
            w.bits = 0;
            put(&w, enc_codes[cb][i], enc_bits[cb][i]);
            put(&w, 0x5, 3);
            AacBits b;
            aac_bits_init(&b, w.buf, (uint32_t)bw_bytes(&w), 0, (uint32_t)bw_bytes(&w));
            unsigned e = aac_dec_test_huff(&dec, &b, cb), want;
            if (cb <= 4)
                want = ((i / 27) << 6) | (((i / 9) % 3) << 4) | (((i / 3) % 3) << 2) | (i % 3);
            else {
                unsigned mod = cb <= 6 ? 9 : cb <= 8 ? 8 : cb <= 10 ? 13 : 17;
                want = ((i / mod) << 5) | (i % mod);
            }
            if ((e & 0x7FF) != want || b.used != (int32_t)enc_bits[cb][i] || aac_bits_get(&b, 3) != 5)
                bad++;
            n++;
        }
    }
    for (unsigned i = 0; i < 121; i++) {
        BW w;
        w.bits = 0;
        put(&w, enc_sf_code[i], enc_sf_bits[i]);
        AacBits b;
        aac_bits_init(&b, w.buf, (uint32_t)bw_bytes(&w), 0, (uint32_t)bw_bytes(&w));
        if (aac_dec_test_sf(&b) != i || b.used != (int32_t)enc_sf_bits[i])
            bad++;
        n++;
    }
    printf("huffman: %u codewords of the 11 spectral books and the scalefactor book decode through the compact tables, %u bad\n",
           n, bad);
    CHECK(bad == 0, "huffman round trip");
}

static void test_bits(void)
{
    // A record split over the ring end reads as one stream; reading past it gives zeros and overrun.
    uint8_t ring[8] = { 0x34, 0x56, 0x78, 0, 0, 0, 0x12, 0 };
    AacBits b;
    aac_bits_init(&b, ring, 7, 6, 4);
    uint32_t v = aac_bits_get(&b, 16);
    CHECK(v == 0x1234, "wrap read %x", (unsigned)v);
    v = aac_bits_get(&b, 16);
    CHECK(v == 0x5678 && b.avail == 0, "wrap read 2 %x", (unsigned)v);
    v = aac_bits_get(&b, 8);
    CHECK(v == 0 && b.avail < 0, "overrun gives zeros");
    aac_bits_init(&b, ring, 7, 7, 1);
    CHECK(b.avail < 0, "start outside the ring");
    aac_bits_init(&b, ring, 7, 0, 8);
    CHECK(b.avail < 0, "record longer than the ring");
}

static void test_latm(void)
{
    // The captured iPhone header (plan section 7, Phase 0), then a 3-byte length and a frame.
    static const uint8_t hdr[9] = { 0x47, 0xFC, 0x00, 0x00, 0xB0, 0x90, 0x80, 0x03, 0x00 };
    BW w;
    w.bits = 0;
    put(&w, 0, 1);
    put_smc_iphone(&w, 4, 2);
    CHECK(w.bits == 72 && memcmp(w.buf, hdr, 9) == 0, "writer reproduces the iPhone header");
    uint8_t r[9 + 3 + 743];
    memcpy(r, hdr, 9);
    r[9] = 255;
    r[10] = 255;
    r[11] = 233;
    memset(r + 12, 0, 743);
    AacLatm l;
    AacBits b;
    aac_latm_init(&l, 4, 2);
    aac_bits_init(&b, r, sizeof r, 0, sizeof r);
    int n = aac_latm_parse(&l, &b);
    CHECK(n == 743 && b.avail == 743 * 8 && b.used == 96 && l.have && l.version == 1, "iPhone header parse: %d", n);
    // Against a 48 kHz or mono negotiation the same header is a configuration mismatch.
    aac_latm_init(&l, 3, 2);
    aac_bits_init(&b, r, sizeof r, 0, sizeof r);
    CHECK(aac_latm_parse(&l, &b) == AAC_E_CONFIG && !l.have, "48 kHz mismatch");
    aac_latm_init(&l, 4, 1);
    aac_bits_init(&b, r, sizeof r, 0, sizeof r);
    CHECK(aac_latm_parse(&l, &b) == AAC_E_CONFIG, "mono mismatch");
    // useSameStreamMux before any configuration.
    uint8_t same[3] = { 0x80, 0x80, 0x80 };
    aac_latm_init(&l, 4, 2);
    aac_bits_init(&b, same, 3, 0, 3);
    CHECK(aac_latm_parse(&l, &b) == AAC_E_CONFIG, "useSameStreamMux without a config");
    // Payload longer than the record.
    aac_latm_init(&l, 4, 2);
    aac_bits_init(&b, r, 100, 0, 100);
    CHECK(aac_latm_parse(&l, &b) == AAC_E_SHORT, "payload past the record");
    // Out-of-scope configurations are refused.
    // GA flags 4: 960-sample frames; 1: extensionFlag. mux: subframes, programs, layers.
    struct { unsigned aot, flags, sub, prog, lay; int want; } cases[] = {
        { 5, 0, 0, 0, 0, AAC_E_UNSUPPORTED }, { 29, 0, 0, 0, 0, AAC_E_UNSUPPORTED }, { 1, 0, 0, 0, 0, AAC_E_UNSUPPORTED },
        { 4, 0, 0, 0, 0, AAC_E_UNSUPPORTED }, { 2, 4, 0, 0, 0, AAC_E_UNSUPPORTED }, { 2, 1, 0, 0, 0, AAC_E_UNSUPPORTED },
        { 2, 0, 1, 0, 0, AAC_E_UNSUPPORTED }, { 2, 0, 0, 1, 0, AAC_E_UNSUPPORTED }, { 2, 0, 0, 0, 1, AAC_E_UNSUPPORTED },
        { 2, 0, 0, 0, 0, 8 },
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        w.bits = 0;
        put(&w, 0, 1);
        put(&w, 1, 1);
        put(&w, 0, 1);
        put_latm_value(&w, 0xFF);
        put(&w, 1, 1);
        put(&w, cases[i].sub, 6);
        put(&w, cases[i].prog, 4);
        put(&w, cases[i].lay, 3);
        put_latm_value(&w, 16);
        put(&w, cases[i].aot, 5);
        put(&w, 4, 4);
        put(&w, 2, 4);
        put(&w, cases[i].flags, 3);
        put(&w, 0, 3);
        put(&w, 0xFF, 8);
        put(&w, 0, 2);
        put(&w, 8, 8);
        for (int k = 0; k < 8; k++)
            put(&w, 0, 8);
        aac_latm_init(&l, 4, 2);
        aac_bits_init(&b, w.buf, (uint32_t)bw_bytes(&w), 0, (uint32_t)bw_bytes(&w));
        n = aac_latm_parse(&l, &b);
        CHECK(n == cases[i].want, "config case %u: %d, want %d", i, n, cases[i].want);
    }
    // A backward-compatible SBR signal after the ASC is refused; the same bits as fill are not.
    for (int sbr = 0; sbr < 2; sbr++) {
        w.bits = 0;
        put(&w, 0, 1);
        put(&w, 1, 1);
        put(&w, 0, 1);
        put_latm_value(&w, 0xFF);
        put(&w, 1, 1);
        put(&w, 0, 13);
        put_latm_value(&w, 16 + 17);
        put(&w, 2, 5);
        put(&w, 4, 4);
        put(&w, 2, 4);
        put(&w, 0, 3);
        put(&w, 0x2B7, 11);
        put(&w, 5, 5);
        put(&w, (unsigned)sbr, 1);
        put(&w, 0, 3);
        put(&w, 0xFF, 8);
        put(&w, 0, 2);
        put(&w, 4, 8);
        put(&w, 0, 32);
        aac_latm_init(&l, 4, 2);
        aac_bits_init(&b, w.buf, (uint32_t)bw_bytes(&w), 0, (uint32_t)bw_bytes(&w));
        n = aac_latm_parse(&l, &b);
        CHECK(n == (sbr ? AAC_E_UNSUPPORTED : 4), "sync extension sbr=%d: %d", sbr, n);
    }
}

// Frames with out-of-scope elements and tools are refused, never decoded.
static void test_refusals(void)
{
    struct { const char *what; uint32_t bits[8]; unsigned nb[8]; } cases[] = {
        { "CCE", { 2 }, { 3 } },
        { "LFE", { 3 }, { 3 } },
        { "PCE", { 5 }, { 3 } },
        { "SBR fill", { 6, 2, 13 }, { 3, 4, 4 } },
        { "SBR-CRC fill", { 6, 2, 14 }, { 3, 4, 4 } },
        { "SCE in a stereo stream", { 0, 0 }, { 3, 4 } },
        { "no audio element", { 7 }, { 3 } },
        // CPE, common window, long, max_sfb 0, predictor_data_present (Main/LTP).
        { "prediction", { 1, 0, 1, 0, 0, 0, 0, 1 }, { 3, 4, 1, 1, 2, 1, 6, 1 } },
    };
    dec_setup(&dec, 4, 2);
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        BW w;
        w.bits = 0;
        for (unsigned k = 0; k < 8 && cases[i].nb[k]; k++)
            put(&w, cases[i].bits[k], cases[i].nb[k]);
        for (int k = 0; k < 16; k++)
            put(&w, 0, 8);
        int r = decode_raw(&dec, w.buf, (unsigned)bw_bytes(&w), pcm_a);
        CHECK(r == AAC_E_UNSUPPORTED || r == AAC_E_SYNTAX, "%s: %d", cases[i].what, r);
    }
    // Gain control (SSR) on an otherwise empty SCE in a mono stream.
    dec_setup(&dec, 4, 1);
    BW w;
    w.bits = 0;
    put(&w, 0, 3);
    put(&w, 0, 4);
    put(&w, 100, 8);    // global_gain
    put(&w, 0, 1);
    put(&w, 0, 2);
    put(&w, 0, 1);
    put(&w, 0, 6);      // max_sfb 0
    put(&w, 0, 1);
    put(&w, 0, 1);      // pulse
    put(&w, 0, 1);      // tns
    put(&w, 1, 1);      // gain control
    put(&w, 7, 3);
    put_align(&w);
    CHECK(decode_raw(&dec, w.buf, (unsigned)bw_bytes(&w), pcm_a) == AAC_E_UNSUPPORTED, "gain control");
    // The same frame without gain control decodes to silence, in steps, through the output API.
    w.bits = 0;
    put(&w, 0, 3);
    put(&w, 0, 4);
    put(&w, 100, 8);
    put(&w, 0, 11);
    put(&w, 0, 3);
    put(&w, 7, 3);
    put_align(&w);
    AacBits b;
    aac_bits_init(&b, w.buf, (uint32_t)bw_bytes(&w), 0, (uint32_t)bw_bytes(&w));
    CHECK(aac_dec_begin(&dec, &b) == 0, "begin");
    CHECK(aac_dec_begin(&dec, &b) == AAC_E_STATE, "begin twice");
    int steps = 0, r;
    while ((r = aac_dec_step(&dec)) > 0)
        steps++;
    unsigned got = 0, k;
    while ((k = aac_dec_output(&dec, got < 512 ? pcm_a + 2 * got : NULL, 100)) > 0)
        got += k;
    CHECK(r == 0 && got == AAC_FRAME && pcm_a[0] == 0 && pcm_a[1] == 0, "stepped empty frame (%d steps)", steps);
    CHECK(aac_dec_step(&dec) == AAC_E_STATE, "step with no frame");
}

static void test_codec_owner(void);

static void self_tests(void)
{
    test_bits();
    test_huffman();
    test_latm();
    test_refusals();
    test_codec_owner();
    printf("sizes: AacDec %zu B (spectrum %zu, overlap %zu, side information %zu of %u), AacLatm %zu B, AacBits %zu B\n",
           sizeof(AacDec) - sizeof(((AacDec *)0)->st), sizeof(((AacDec *)0)->spec), sizeof(((AacDec *)0)->ovl),
           sizeof(AacSide), AAC_SIDE_MAX, sizeof(AacLatm), sizeof(AacBits));
    const AacTables *t = &aac_tables_rom;
    printf("RAM tables (AacTables) %zu B: sine long %zu, KBD long %zu, sine short %zu, KBD short %zu, quarter wave %zu, "
           "x^(4/3) %zu, spectral Huffman %zu + %zu base and widths\n",
           sizeof *t, sizeof t->sin_long, sizeof t->kbd_long, sizeof t->sin_short, sizeof t->kbd_short, sizeof t->quarter,
           sizeof t->pow43, sizeof t->huff, sizeof t->huff_base + sizeof t->huff_w0);
}

// ---------------------------------------------------------------- firmware bench vectors

#define BENCH_OUT_RUN 64u    // aac_bench.c AAC_BENCH_OUT_RUN: output in runs, as the device does

static uint32_t fnv1a(uint32_t h, const void *p, size_t n)
{
    const uint8_t *b = p;
    for (size_t i = 0; i < n; i++) {
        h ^= b[i];
        h *= 16777619u;
    }
    return h;
}

// What DIAG.AAC_BENCH must report for this vector: every frame in the iPhone LATM form, decoded
// stepwise from a RAM copy of the tables. Writes "0xPCM 0xRECORDS frames bytes" to sum_path.
static int run_bench_sum(const char *aac, const char *sum_path)
{
    static Adts a;
    static AacTables tabs;
    static AacDec d;
    if (adts_load(&a, aac) < 0 || a.sfi != 4 || a.chans != 2) {
        printf("FAIL %s: bench vectors are 44.1 kHz stereo AAC-LC ADTS\n", aac);
        return 1;
    }
    memcpy(&tabs, &aac_tables_rom, sizeof tabs);
    aac_dec_init(&d, &tabs, (uint8_t)a.sfi, (uint8_t)a.chans);
    AacLatm l;
    aac_latm_init(&l, (uint8_t)a.sfi, (uint8_t)a.chans);
    uint32_t pcm = 2166136261u, recs = 2166136261u, bytes = 0, bad = 0;
    for (unsigned f = 0; f < a.n; f++) {
        size_t n = latm_wrap(rec, sizeof rec, a.file.data + a.off[f], a.len[f], a.sfi, a.chans, FORM_IPHONE);
        recs = fnv1a(recs, rec, n);
        bytes += (uint32_t)n;
        AacBits b;
        aac_bits_init(&b, rec, (uint32_t)n, 0, (uint32_t)n);
        int r = aac_latm_parse(&l, &b);
        if (r >= 0)
            r = aac_dec_begin(&d, &b);
        while (r >= 0 && (r = aac_dec_step(&d)) > 0) {
        }
        if (r < 0) {
            bad++;
            continue;
        }
        for (unsigned k = 0; k < AAC_FRAME; k += BENCH_OUT_RUN)
            aac_dec_output(&d, pcm_a + 2 * k, BENCH_OUT_RUN);
        pcm = fnv1a(pcm, pcm_a, sizeof pcm_a);   // little-endian int16 pairs, as on the device
    }
    printf("bench %s: %u frames, %u record bytes, records 0x%08x, PCM 0x%08x\n", aac, a.n, bytes, recs, pcm);
    CHECK(bad == 0, "%s: %u bench frames failed to decode", aac, bad);
    FILE *o = fopen(sum_path, "w");
    if (!o)
        return 1;
    fprintf(o, "0x%08x 0x%08x %u %u\n", pcm, recs, a.n, bytes);
    fclose(o);
    free(a.file.data);
    return 0;
}

// The codec_dec owner rule (bluetooth_aac_plan.md 4.4): AAC, the AirPlay loan and the S/PDIF codecs never share.
static void test_codec_owner(void)
{
    static const uint8_t all[] = { CODEC_OWNER_NONE, CODEC_OWNER_AC3, CODEC_OWNER_DTS, CODEC_OWNER_AAC, CODEC_OWNER_AIRPLAY };
    for (unsigned i = 0; i < 5; i++) {
        for (unsigned j = 0; j < 5; j++) {
            uint8_t cur = all[i], want = all[j];
            bool spdif = cur == CODEC_OWNER_AC3 || cur == CODEC_OWNER_DTS;
            bool spdif_want = want == CODEC_OWNER_AC3 || want == CODEC_OWNER_DTS;
            bool expect = want != CODEC_OWNER_NONE && (cur == CODEC_OWNER_NONE || cur == want || (spdif && spdif_want));
            CHECK(codec_owner_may_claim(cur, want) == expect, "codec owner %u claim %u", cur, want);
        }
    }
    CHECK(!codec_owner_may_claim(CODEC_OWNER_AC3, CODEC_OWNER_AAC) && !codec_owner_may_claim(CODEC_OWNER_DTS, CODEC_OWNER_AAC) &&
          !codec_owner_may_claim(CODEC_OWNER_AAC, CODEC_OWNER_AC3) && !codec_owner_may_claim(CODEC_OWNER_AAC, CODEC_OWNER_DTS) &&
          !codec_owner_may_claim(CODEC_OWNER_AIRPLAY, CODEC_OWNER_AAC) && !codec_owner_may_claim(CODEC_OWNER_AAC, CODEC_OWNER_AIRPLAY) &&
          !codec_owner_may_claim(CODEC_OWNER_AIRPLAY, CODEC_OWNER_AC3) && !codec_owner_may_claim(CODEC_OWNER_DTS, CODEC_OWNER_AIRPLAY) &&
          !codec_owner_may_claim(CODEC_OWNER_NONE, 5), "codec owner cross-claims");
    printf("codec_dec owner rule: AAC, AirPlay and AC-3/DTS refuse each other, AC-3 and DTS hand over\n");
}

// ---------------------------------------------------------------- coverage

#ifdef AAC_DEC_STATS
static int run_coverage(const char *path)
{
    FILE *f = fopen(path, "r");
    if (!f)
        return 1;
    uint64_t tot[NSTAT] = { 0 };
    uint32_t side_max = 0;
    char name[128], who[NSTAT][160];
    memset(who, 0, sizeof who);
    while (fscanf(f, "%127s", name) == 1) {
        for (int i = 0; i < NSTAT; i++) {
            unsigned v = 0;
            if (fscanf(f, "%u", &v) != 1)
                break;
            tot[i] += v;
            if (i == 37 && v > side_max)
                side_max = v;
            if (v && strlen(who[i]) + strlen(name) + 2 < sizeof who[i])
                snprintf(who[i] + strlen(who[i]), sizeof who[i] - strlen(who[i]), " %s", name);
        }
    }
    fclose(f);
    printf("tool counters over all vectors (from the decoder's own instrumentation), and the vectors that hit them:\n");
    for (int i = 0; i < 37; i++)
        printf("  %-13s %8llu %.100s\n", stat_names[i], (unsigned long long)tot[i], who[i]);
    printf("  largest side information occupied in one frame: %u of %u B\n", side_max, AAC_SIDE_MAX);
    static const int need[] = { 1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 20, 21, 22, 23, 24, 25,
                                26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36 };
    for (unsigned i = 0; i < sizeof need / sizeof need[0]; i++)
        CHECK(tot[need[i]] > 0, "tool never exercised: %s", stat_names[need[i]]);
    CHECK(side_max <= AAC_SIDE_MAX, "side information over its cap");
    return 0;
}
#endif

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    if (argc >= 2 && !strcmp(argv[1], "--self")) {
        self_tests();
    } else if (argc >= 4 && !strcmp(argv[1], "--vec")) {
        failures += run_vector(argv[2], argv[3], argv[4], argc > 5 ? argv[5] : NULL);
    } else if (argc >= 5 && !strcmp(argv[1], "--wrap")) {
        failures += run_wrap(argv[2], (unsigned)atoi(argv[3]), (unsigned)atoi(argv[4]));
    } else if (argc >= 4 && !strcmp(argv[1], "--trunc")) {
        failures += run_trunc(argv[2], (unsigned)atoi(argv[3]));
    } else if (argc >= 5 && !strcmp(argv[1], "--fuzz")) {
        failures += run_fuzz(argv[2], (unsigned)atoi(argv[3]), (uint64_t)atoll(argv[4]));
    } else if (argc >= 8 && !strcmp(argv[1], "--synth")) {
        run_synth(argv[2], (uint64_t)atoll(argv[3]), (unsigned)atoi(argv[4]), (unsigned)atoi(argv[5]),
                  (unsigned)atoi(argv[6]), (unsigned)atoi(argv[7]));
    } else if (argc >= 4 && !strcmp(argv[1], "--bench-sum")) {
        failures += run_bench_sum(argv[2], argv[3]);
    } else if (argc >= 4 && !strcmp(argv[1], "--corr")) {
        failures += run_corr(argv[2], argv[3]);
#ifdef AAC_DEC_STATS
    } else if (argc >= 3 && !strcmp(argv[1], "--coverage")) {
        failures += run_coverage(argv[2]);
#endif
    } else {
        fprintf(stderr, "usage: see tools/aac_test/run.sh\n");
        return 2;
    }
    return failures ? 1 : 0;
}
