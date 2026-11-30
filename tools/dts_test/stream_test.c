/*
 * stream_test.c; host test of firmware/DSPi/codec_stream.c with DTS core
 * (type I bursts, raw DTS CD, switches with AC-3 and PCM) against direct
 * decodes.  Usage and model: README.md "Stream test model".
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../../firmware/DSPi/codec_stream.h"

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; printf("  FAIL %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define MAX_CHUNK 192
#define MAX_FRAMES 4096
#define CH DECODE_CH_COUNT

enum { SEG_PCM, SEG_FSYNC, SEG_AC3, SEG_DTS, SEG_CD };

typedef struct {
    int codec, seg, samples, delay;
    uint8_t *data;        // bytes as the stream stores them (big-endian words)
    int bytes;
    uint8_t *tx;          // bytes put on the carrier (corruption applied)
    size_t anchor;        // carrier frame of Pa or sync word 0
    size_t event_word;    // word that starts its capture (Pd, or sync word 2)
    float *ref, *ref2;    // direct decode, six channels interleaved; ref2 after a reset
    int8_t carries[CH];
    int begun;            // expected to start decoding
    int block1_silent;    // DSYNC failure in block 1
} Frame;

static Frame fr[MAX_FRAMES];
static int nfr = 0;

typedef struct { int kind; size_t first_frame, nframes, word0, words; } Seg;
static Seg seg[32];
static int nseg = 0;

static uint16_t *cw;   // carrier payload words
static size_t ncw = 0, capw = 0;
static void put(uint16_t w) {
    if (ncw == capw) { capw = capw ? capw * 2 : 65536; cw = realloc(cw, capw * sizeof(uint16_t)); }
    cw[ncw++] = w;
}
static uint32_t word_of(uint16_t payload) { return (uint32_t)payload << 12; }

static uint8_t *read_file(const char *path, size_t *len) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(2); }
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    uint8_t *buf = calloc(1, (size_t)n + 8);
    if (fread(buf, 1, (size_t)n, f) != (size_t)n) exit(2);
    fclose(f);
    *len = (size_t)n;
    return buf;
}

static uint8_t *dup_frame(const uint8_t *src, int bytes, int swap16) {
    uint8_t *d = calloc(1, (size_t)bytes + 8);
    for (int i = 0; i < bytes; i++) d[i] = src[swap16 ? (i ^ 1) : i];
    return d;
}

// Split a file into frames of one segment.
static void load_frames(int kind, const char *path, int maxn, int s) {
    size_t len; uint8_t *buf = read_file(path, &len);
    size_t pos = 0;
    seg[s].first_frame = (size_t)nfr;
    while (pos + 16 <= len && (maxn <= 0 || (int)(nfr - seg[s].first_frame) < maxn)) {
        int n;
        if (kind == SEG_AC3) {
            int flags, sr, br;
            n = ac3_decoder_frame_info(buf + pos, &flags, &sr, &br);
        } else {
            DtsFrameInfo fi;
            n = dts_decoder_frame_info(buf + pos, &fi);
            if (n && kind == SEG_CD && (!fi.word14 || fi.big_endian || n != (int)DTSCD_FRAME_BYTES)) {
                fprintf(stderr, "%s: not a 14-bit LE 2048-byte DTS CD stream\n", path); exit(2);
            }
            if (n && kind == SEG_DTS && (!fi.big_endian || n > (int)CODEC_DTS1_MAX_BYTES)) {
                fprintf(stderr, "%s: type I needs big-endian frames of at most 2040 bytes\n", path); exit(2);
            }
        }
        if (!n) { pos++; continue; }
        if (pos + (size_t)n > len) break;
        Frame *f = &fr[nfr++];
        memset(f, 0, sizeof(*f));
        f->codec = kind == SEG_AC3 ? CODEC_AC3 : CODEC_DTS;
        f->seg = s;
        f->samples = kind == SEG_AC3 ? AC3_FRAME_SAMPLES : DTS_FRAME_SAMPLES;
        f->delay = codec_desc[f->codec].delay;
        // The stream stores carrier words big-endian; a DTS CD file is little-endian.
        f->data = dup_frame(buf + pos, n, kind == SEG_CD);
        f->bytes = n;
        f->tx = dup_frame(f->data, n, 0);
        f->begun = 1;
        pos += (size_t)n;
    }
    seg[s].nframes = (size_t)nfr - seg[s].first_frame;
    free(buf);
}

// Direct decode of segment s from its frame `from` with a fresh decoder.
static void direct_decode(int s, size_t from, int second) {
    static Ac3Decoder a; static DtsDecoder d; static DtsAdpcmHistory hist;
    static DecodeBlock blk;
    int codec = fr[seg[s].first_frame].codec;
    if (codec == CODEC_AC3) ac3_decoder_init(&a); else dts_decoder_init(&d, &hist);
    for (size_t j = seg[s].first_frame + from; j < seg[s].first_frame + seg[s].nframes; j++) {
        Frame *f = &fr[j];
        float *out = calloc((size_t)f->samples * CH, sizeof(float));
        if (second) f->ref2 = out; else f->ref = out;
        int err = codec == CODEC_AC3 ? ac3_decoder_frame_begin(&a, f->data)
                                     : dts_decoder_frame_begin(&d, f->data);
        if (err) { fprintf(stderr, "direct decode rejected frame %zu\n", j); exit(2); }
        for (int ch = 0; ch < CH; ch++)
            f->carries[ch] = (int8_t)((codec == CODEC_AC3 ? ac3_decoder_channel_row(&a, ch)
                                                          : dts_decoder_channel_row(&d, ch)) >= 0);
        int nb = f->samples / DECODE_BLOCK_SAMPLES;
        for (int b = 0; b < nb; b++) {
            err = codec == CODEC_AC3 ? ac3_decoder_block(&a, (Ac3Block *)&blk)
                                     : dts_decoder_block(&d, (DtsBlock *)&blk);
            if (err) { fprintf(stderr, "direct decode block error frame %zu\n", j); exit(2); }
            for (int ch = 0; ch < CH; ch++) {
                int row = codec == CODEC_AC3 ? ac3_decoder_channel_row(&a, ch)
                                             : dts_decoder_channel_row(&d, ch);
                for (int i = 0; i < DECODE_BLOCK_SAMPLES; i++)
                    out[(b * DECODE_BLOCK_SAMPLES + i) * CH + ch] = row < 0 ? 0.0f : blk[row][i];
            }
        }
    }
}

// Flip one bit near the end of DTS frame g so that block 0 still decodes to
// the reference and block 1 fails its DSYNC check.
static void make_dsync_failure(int g) {
    static DtsDecoder d, snap; static DtsAdpcmHistory hist, hsnap; static DecodeBlock blk;
    Frame *f = &fr[g];
    int s = f->seg;
    dts_decoder_init(&d, &hist);
    for (size_t j = seg[s].first_frame; j < (size_t)g; j++) {
        dts_decoder_frame_begin(&d, fr[j].data);
        dts_decoder_block(&d, (DtsBlock *)&blk);
        dts_decoder_block(&d, (DtsBlock *)&blk);
    }
    snap = d; memcpy(hsnap, hist, sizeof(hist));
    for (int bit = f->bytes * 8 - 1; bit >= f->bytes * 4; bit--) {
        memcpy(f->tx, f->data, (size_t)f->bytes);
        f->tx[bit >> 3] ^= (uint8_t)(0x80 >> (bit & 7));
        d = snap; memcpy(hist, hsnap, sizeof(hist));
        if (dts_decoder_frame_begin(&d, f->tx)) continue;
        if (dts_decoder_block(&d, (DtsBlock *)&blk)) continue;
        int same = 1;
        for (int ch = 0; ch < CH && same; ch++) {
            int row = dts_decoder_channel_row(&d, ch);
            for (int i = 0; i < DECODE_BLOCK_SAMPLES && same; i++) {
                float v = row < 0 ? 0.0f : blk[row][i];
                same = memcmp(&v, &f->ref[i * CH + ch], 4) == 0;
            }
        }
        if (!same) continue;
        if (dts_decoder_block(&d, (DtsBlock *)&blk) == 0) continue;
        printf("dsync: frame %d bit %d of %d breaks block 1 only\n", g, bit, f->bytes * 8);
        f->block1_silent = 1;
        return;
    }
    fprintf(stderr, "no single-bit DSYNC failure found in frame %d\n", g); exit(2);
}

static void build_burst(Frame *f, int type, int pd_bits, size_t period) {
    if (ncw & 1) put(0);
    size_t w0 = ncw;
    f->anchor = w0 / 2;
    f->event_word = w0 + 3;
    put(IEC61937_PA); put(IEC61937_PB); put((uint16_t)type); put((uint16_t)pd_bits);
    for (int i = 0; i < f->bytes; i += 2) put((uint16_t)((f->tx[i] << 8) | f->tx[i + 1]));
    while (ncw < w0 + period * 2) put(0);
}

static int bits_zero(float v) { uint32_t u; memcpy(&u, &v, 4); return u == 0; }

int main(int argc, char **argv) {
    int chunk = 48, reset_poll = -1, corrupt = -1, badpd = -1, dsync = -1, nosync = -1;
    const char *dump = NULL;
    const char *spec[32]; int nspec = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--chunk") && i + 1 < argc) chunk = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--reset") && i + 1 < argc) reset_poll = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--corrupt") && i + 1 < argc) corrupt = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--badpd") && i + 1 < argc) badpd = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--dsync") && i + 1 < argc) dsync = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--nosync") && i + 1 < argc) nosync = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--dump") && i + 1 < argc) dump = argv[++i];
        else if (nspec < 30) spec[nspec++] = argv[i];
    }
    if (chunk < 1 || chunk > MAX_CHUNK || nspec == 0) { fprintf(stderr, "see the file header for usage\n"); return 2; }
    srand(12345);

    // Segments, frames and direct decodes.
    for (int i = 0; i < nspec; i++) {
        char kindname[8] = {0}, path[512] = {0}; int maxn = 0;
        const char *colon = strchr(spec[i], ':');
        if (!colon || colon - spec[i] > 6) { fprintf(stderr, "bad segment %s\n", spec[i]); return 2; }
        memcpy(kindname, spec[i], (size_t)(colon - spec[i]));
        snprintf(path, sizeof(path), "%s", colon + 1);
        char *last = strrchr(path, ':');
        if (last && last[1] >= '0' && last[1] <= '9') { maxn = atoi(last + 1); *last = 0; }
        Seg *sg = &seg[nseg];
        memset(sg, 0, sizeof(*sg));
        if (!strcmp(kindname, "pcm")) sg->kind = SEG_PCM;
        else if (!strcmp(kindname, "fsync")) sg->kind = SEG_FSYNC;
        else if (!strcmp(kindname, "ac3")) sg->kind = SEG_AC3;
        else if (!strcmp(kindname, "dts")) sg->kind = SEG_DTS;
        else if (!strcmp(kindname, "cd")) sg->kind = SEG_CD;
        else { fprintf(stderr, "bad segment kind %s\n", kindname); return 2; }
        if (sg->kind == SEG_PCM || sg->kind == SEG_FSYNC) sg->words = (size_t)atol(path);
        else { load_frames(sg->kind, path, maxn, nseg); direct_decode(nseg, 0, 0); }
        nseg++;
    }

    // Faults on the carrier copy.
    if (corrupt >= 0) { fr[corrupt].tx[0] ^= 0xFF; fr[corrupt].begun = 0; }
    if (badpd >= 0) fr[badpd].begun = 0;
    if (dsync >= 0) make_dsync_failure(dsync);
    if (nosync >= 0) fr[nosync].begun = 0;
    int bad = corrupt >= 0 ? corrupt : badpd >= 0 ? badpd : dsync >= 0 ? dsync : nosync;

    // Carrier.
    size_t fsync_word = 0;
    for (int s = 0; s < nseg; s++) {
        Seg *sg = &seg[s];
        sg->word0 = ncw;
        if (sg->kind == SEG_PCM || sg->kind == SEG_FSYNC) {
            for (size_t i = 0; i < sg->words; i++) put((uint16_t)rand());
            if (sg->kind == SEG_FSYNC) {
                fsync_word = sg->word0 + sg->words / 2;
                cw[fsync_word] = 0x1FFF; cw[fsync_word + 1] = 0xE800; cw[fsync_word + 2] = 0x07F5;
            }
            continue;
        }
        for (size_t j = sg->first_frame; j < sg->first_frame + sg->nframes; j++) {
            Frame *f = &fr[j];
            if (sg->kind == SEG_AC3) build_burst(f, IEC61937_TYPE_AC3, f->bytes * 8, AC3_FRAME_SAMPLES);
            else if (sg->kind == SEG_DTS)
                build_burst(f, IEC61937_TYPE_DTS1, (f->bytes - ((int)j == badpd ? 2 : 0)) * 8, DTS_FRAME_SAMPLES);
            else {
                size_t w0 = ncw;
                f->anchor = w0 / 2;
                f->event_word = w0 + 2;
                for (int i = 0; i < f->bytes; i += 2) put((uint16_t)((f->tx[i] << 8) | f->tx[i + 1]));
                if ((int)j == nosync) cw[w0] = 0x1234;
            }
        }
        sg->words = ncw - sg->word0;
    }
    // Tail: the last window and the hold play out, then PCM again.
    for (int i = 0; i < 2 * 3072 + (int)IEC61937_HOLD_WORDS + 64; i++) put((uint16_t)rand());
    if (ncw & 1) put(0);
    size_t cf = ncw / 2;

    // Run: poll (feed, drain or skip), then the service as spdif_input.c does.
    static uint8_t frames[CODEC_STREAM_SLOTS][CODEC_STREAM_FRAME_BYTES];
    static DecodeBlock blocks[CODEC_STREAM_BLOCKS];
    static CodecDecoder dec;
    static DtsAdpcmHistory adpcm;
    CodecStream st; Iec61937Detector det;
    iec61937_reset(&det);
    codec_stream_init(&st, frames, blocks, &dec, &adpcm);
    float *out = calloc(cf * CH, sizeof(float));
    uint8_t *held = calloc(cf, 1), *drained = calloc(cf, 1);
    float gain[CH] = {1, 1, 1, 1, 1, 1};
    size_t fpos = 0, reset_at = 0; int poll = 0, blocks_done = 0, decoding = 0, ever_decoding = 0;
    while (fpos < cf) {
        size_t n = cf - fpos; if (n > (size_t)chunk) n = (size_t)chunk;
        for (size_t i = 0; i < n; i++) {
            codec_stream_feed(&st, &det, word_of(cw[(fpos + i) * 2]), (uint32_t)(fpos + i));
            held[fpos + i] = codec_stream_feed(&st, &det, word_of(cw[(fpos + i) * 2 + 1]), (uint32_t)(fpos + i));
            drained[fpos + i] = (uint8_t)decoding;
        }
        float *o[CH]; float tmp[CH][MAX_CHUNK];
        for (int ch = 0; ch < CH; ch++) {
            o[ch] = tmp[ch];
            for (int i = 0; i < MAX_CHUNK; i++) tmp[ch][i] = decoding ? NAN : 0.0f;
        }
        if (decoding) codec_stream_drain(&st, (uint32_t)n, o, gain);
        else codec_stream_skip(&st, (uint32_t)n);
        for (size_t i = 0; i < n; i++)
            for (int ch = 0; ch < CH; ch++) out[(fpos + i) * CH + ch] = tmp[ch][i];
        fpos += n; poll++;
        if (poll == reset_poll) { codec_stream_reset(&st); reset_at = fpos; }
        int now = st.active && det.hold != 0 && st.live != CODEC_NONE;
        if ((decoding && !now) || (!now && st.active && det.hold == 0)) codec_stream_reset(&st);
        decoding = now;
        ever_decoding |= now;
        if (decoding) blocks_done += codec_stream_decode_due(&st);
    }
    if (dump) {
        FILE *f = fopen(dump, "wb");
        if (!f || fwrite(out, sizeof(float) * CH, cf, f) != cf) { perror(dump); return 1; }
        fclose(f);
    }

    // After a reset, the first frame whose capture starts later is decoded by
    // a fresh decoder: model it with a direct decode of its segment from there.
    int k = nfr;
    if (reset_at) {
        for (k = 0; k < nfr && fr[k].event_word < 2 * reset_at; k++) {}
        if (k < nfr) direct_decode(fr[k].seg, (size_t)k - seg[fr[k].seg].first_frame, 1);
    }

    // Model: each begun frame plays from anchor + delay until the next begun
    // frame starts (or its own end, or a reset).
    float *ev = calloc(cf * CH, sizeof(float));
    int *winner = malloc(cf * sizeof(int));
    uint8_t *stub = calloc(cf, 1);
    for (size_t t = 0; t < cf; t++) winner[t] = -1;
    size_t first_window = cf;
    for (int j = 0; j < nfr; j++) {
        Frame *f = &fr[j];
        if (!f->begun) continue;
        size_t w0 = f->anchor + (size_t)f->delay, end = w0 + (size_t)f->samples;
        if (w0 < first_window) first_window = w0;
        size_t stub_from = end;   // a cut block before a codec switch may lose its buffer
        for (int n2 = j + 1; n2 < nfr; n2++)
            if (fr[n2].begun) {
                size_t nw = fr[n2].anchor + (size_t)fr[n2].delay;
                if (nw < end) end = nw;
                if (fr[n2].codec != f->codec && end > w0 && (end - w0) % DECODE_BLOCK_SAMPLES)
                    stub_from = w0 + (end - w0) / DECODE_BLOCK_SAMPLES * DECODE_BLOCK_SAMPLES;
                break;
            }
        const float *src = f->ref;
        if (reset_at) {
            if (j >= k && fr[k].seg == f->seg) src = f->ref2;
            else if (j < k && end > reset_at) end = reset_at > w0 ? reset_at : w0;
        }
        for (size_t t = w0; t < end && t < cf; t++) {
            size_t i = t - w0;
            if (f->block1_silent && i >= DECODE_BLOCK_SAMPLES) continue;
            winner[t] = j;
            stub[t] = t >= stub_from;
            memcpy(&ev[t * CH], &src[i * CH], CH * sizeof(float));
        }
    }

    // Compare.  After a faulted frame the direct decode's history no longer
    // matches the stream's, so values are compared up to its window's end.
    size_t limit = cf;
    if (bad >= 0) limit = fr[bad].anchor + (size_t)fr[bad].delay + (size_t)fr[bad].samples;
    size_t mism = 0, compared = 0, absent_nonzero = 0, silent_nonzero = 0, nan_out = 0, stub_zero = 0;
    for (size_t t = 0; t < cf; t++) {
        int w = winner[t];
        for (int ch = 0; ch < CH; ch++) {
            float a = out[t * CH + ch], b = ev[t * CH + ch];
            if (isnan(a)) { nan_out++; continue; }
            if (w < 0) { if (!bits_zero(a)) silent_nonzero++; continue; }
            if (!fr[w].carries[ch]) { if (!bits_zero(a)) absent_nonzero++; continue; }
            if (t >= limit) continue;
            compared++;
            if (memcmp(&a, &b, 4) == 0) continue;
            if (stub[t] && bits_zero(a)) { stub_zero++; continue; }
            if (mism++ < 4)
                printf("  t=%zu ch=%d out=%g model=%g frame=%d\n", t, ch, a, b, w);
        }
    }
    size_t pre_nonzero = 0;
    for (size_t t = 0; t < first_window && t < cf; t++)
        for (int ch = 0; ch < CH; ch++) if (!bits_zero(out[t * CH + ch])) pre_nonzero++;

    // Mute: frames the detector held, in total and before any sync or burst.
    size_t muted = 0, muted_early = 0, first_event = cf;
    for (int j = 0; j < nfr; j++) if (fr[j].anchor < first_event) first_event = fr[j].anchor;
    if (fsync_word && fsync_word / 2 < first_event) first_event = fsync_word / 2;
    for (size_t t = 0; t < cf; t++) { muted += held[t]; if (t < first_event) muted_early += held[t]; }

    printf("frames=%d carrier=%zu polls=%d blocks=%d decoded=%u dropped=%u late=%u errors=%u muted=%zu\n",
           nfr, cf, poll, blocks_done, st.frames_decoded, st.frames_dropped, st.blocks_late,
           st.decode_errors, muted);
    printf("compared=%zu mismatches=%zu pre_delay_nonzero=%zu absent_nonzero=%zu silent_nonzero=%zu nan=%zu",
           compared, mism, pre_nonzero, absent_nonzero, silent_nonzero, nan_out);
    if (stub_zero) printf(" stub_zero=%zu", stub_zero);
    if (reset_at) printf(" reset_at=%zu first_after=%d", reset_at, k);
    printf("\n");

    CHECK(mism == 0, "output differs from the model");
    CHECK(nan_out == 0, "the drain left samples unwritten");
    CHECK(pre_nonzero == 0, "output before the first window is not silent");
    CHECK(absent_nonzero == 0, "a channel the frame does not carry is not exact zero");
    CHECK(silent_nonzero == 0, "a gap or rejected window is not exact zero");
    CHECK(muted_early == 0, "muted before the first burst or sync");
    CHECK(st.blocks_late == 0 && st.frames_dropped == 0, "scheduler counters");
    if (nfr == 0) {
        // PCM with a false DTS CD sync: one period of mute, never a decode.
        CHECK(muted == DTSCD_PERIOD_WORDS / 2, "false sync muted %zu frames (expected one period)", muted);
        CHECK(!ever_decoding && st.frames_decoded == 0 && st.decode_errors == 0, "a false sync started a decode");
        CHECK(compared == 0, "decoded output from PCM");
    } else if (bad >= 0) {
        int errs = nosync >= 0 ? 0 : 1;
        CHECK(st.decode_errors == (uint32_t)errs, "expected %d rejection(s), got %u", errs, st.decode_errors);
        CHECK(st.frames_decoded == (uint32_t)nfr - 1, "decoded %u of %d frames", st.frames_decoded, nfr);
    } else if (reset_at) {
        CHECK(st.decode_errors == 0, "decode errors");
        CHECK(st.frames_decoded >= (uint32_t)(nfr - k) && st.frames_decoded < (uint32_t)nfr,
              "decoded %u, expected %d after the reset plus those before it", st.frames_decoded, nfr - k);
    } else {
        CHECK(st.decode_errors == 0, "decode errors");
        CHECK(st.frames_decoded == (uint32_t)nfr, "decoded %u of %d frames", st.frames_decoded, nfr);
    }
    for (int s = 0; s < nseg && bad < 0 && !reset_at; s++) {
        // A DTS CD is muted from its first sync's match through its last window.
        if (seg[s].kind != SEG_CD || !seg[s].nframes) continue;
        const Frame *f0 = &fr[seg[s].first_frame], *fl = &fr[seg[s].first_frame + seg[s].nframes - 1];
        size_t gaps = 0, last_end = fl->anchor + (size_t)fl->delay + (size_t)fl->samples;
        for (size_t t = f0->event_word / 2; t < last_end && t < cf; t++) gaps += !held[t];
        CHECK(gaps == 0, "%zu unmuted frames inside DTS CD segment %d", gaps, s);
    }
    // Inside a bitstream segment, from its first preamble or sync's match,
    // every frame is either muted or decoded: never played as PCM.
    size_t leaked = 0;
    for (int s = 0; s < nseg; s++) {
        if (seg[s].kind == SEG_PCM || seg[s].kind == SEG_FSYNC || !seg[s].nframes) continue;
        size_t t0 = fr[seg[s].first_frame].event_word / 2, t1 = (seg[s].word0 + seg[s].words) / 2;
        for (size_t t = t0; t < t1 && t < cf; t++) leaked += !held[t] && !drained[t];
    }
    printf("leaked=%zu\n", leaked);
    CHECK(leaked == 0, "%zu bitstream frames neither muted nor decoded", leaked);
    CHECK(!held[cf - 1], "still muted at the end of the carrier");
    printf(failures ? "FAIL\n" : "PASS\n");
    return failures ? 1 : 0;
}
