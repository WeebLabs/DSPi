/*
 * stream_test.c; host test of firmware/DSPi/codec_stream.c on AC-3.  Wraps an .ac3
 * file into an IEC 61937 word stream, runs it through the detector, the
 * capture, the drain and the just-in-time scheduler the way the S/PDIF poll
 * and the main-loop service do, and checks the output against a model built
 * from direct decodes (see expected_output() for the rules).
 *
 * stream_test <in.ac3> [--swap] [--stall N] [--chunk N] [--corrupt N]
 *             [--pcerr N] [--shift F:D] [--reset P]
 *   --swap      byte-swap the payload words (sources that send 0x770B)
 *   --stall N   skip the service for N polls once, mid-stream (late blocks)
 *   --chunk N   frames per simulated poll (default 48, at most 192)
 *   --corrupt N flip a payload word of frame N (CRC gate must silence it)
 *   --pcerr N   set the Pc error flag on burst N (must be left silent)
 *   --shift F:D move bursts F onward by D carrier frames (D < 0: early burst
 *               overlapping frame F-1, D > 0: late burst leaving a gap)
 *   --reset P   call codec_stream_reset() in the service after poll P
 *   --dump FILE write the stream output (float32, six channels interleaved)
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../../firmware/DSPi/codec_stream.h"

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; printf("  FAIL %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define LEAD_WORDS 64   // 32 carrier frames before the first burst
#define MAX_CHUNK  192
static uint32_t word_of(uint16_t payload) { return (uint32_t)payload << 12; }

static uint8_t *read_file(const char *path, size_t *len) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(1); }
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    uint8_t *buf = calloc(1, (size_t)n + 4);
    if (fread(buf, 1, (size_t)n, f) != (size_t)n) exit(1);
    fclose(f);
    *len = (size_t)n;
    return buf;
}

typedef struct {
    float *pcm;     // interleaved six channels, 1536 frames per AC-3 frame
    int   *flags;   // output flags of each frame
    int    nframes;
} Decoded;

// Direct decode with a fresh decoder from sync frame `first` onward.
static Decoded direct_decode(const uint8_t *buf, size_t len, int first) {
    static Ac3Decoder d;
    static Ac3Block blk;
    ac3_decoder_init(&d);
    Decoded r = {0};
    size_t cap = 64, pos = 0; int index = 0;
    r.pcm = malloc(cap * AC3_FRAME_SAMPLES * AC3_CH_COUNT * sizeof(float));
    r.flags = malloc(cap * sizeof(int));
    while (pos + AC3_HEADER_BYTES <= len) {
        int flags, sr, br;
        int n = ac3_decoder_frame_info(buf + pos, &flags, &sr, &br);
        if (!n) { pos++; continue; }
        if (pos + (size_t)n > len) break;
        if (index++ < first) { pos += n; continue; }
        if ((size_t)r.nframes == cap) {
            cap *= 2;
            r.pcm = realloc(r.pcm, cap * AC3_FRAME_SAMPLES * AC3_CH_COUNT * sizeof(float));
            r.flags = realloc(r.flags, cap * sizeof(int));
        }
        if (ac3_decoder_frame_begin(&d, buf + pos)) { pos += n; continue; }
        r.flags[r.nframes] = d.flags;
        for (int b = 0; b < AC3_BLOCKS_PER_FRAME; b++) {
            ac3_decoder_block(&d, &blk);
            float *dst = r.pcm + ((size_t)r.nframes * AC3_FRAME_SAMPLES + b * AC3_BLOCK_SAMPLES) * AC3_CH_COUNT;
            for (int ch = 0; ch < AC3_CH_COUNT; ch++) {
                const float *src = ac3_decoder_channel(&d, &blk, ch);
                for (int i = 0; i < AC3_BLOCK_SAMPLES; i++) dst[i * AC3_CH_COUNT + ch] = src ? src[i] : 0.0f;
            }
        }
        r.nframes++;
        pos += n;
    }
    return r;
}

// Build the IEC 61937 carrier: one burst per frame at a 1536-frame period
// (frames shift_from onward moved by shift), zero stuffing between.  anchor[f]
// receives the carrier frame of burst f's preamble.  Returns words.
static uint16_t *build_carrier(const uint8_t *buf, int nframes, int swap,
                               int corrupt, int pcerr, int shift_from, int shift,
                               size_t *anchor, size_t *nwords) {
    // PCM-ish lead-in, the bursts, then two silent periods so the last
    // frame's playback window lies inside the carrier.
    size_t total = LEAD_WORDS + 2 * ((size_t)(nframes + 2) * AC3_FRAME_SAMPLES + (shift > 0 ? shift : 0));
    uint16_t *w = calloc(total, sizeof(uint16_t));
    for (int i = 0; i < LEAD_WORDS; i++) w[i] = (uint16_t)(1000 + i);
    size_t pos = 0, prev_end = LEAD_WORDS; int f = 0;
    while (f < nframes) {
        int flags, sr, br;
        int fl = ac3_decoder_frame_info(buf + pos, &flags, &sr, &br);
        if (!fl) { pos++; continue; }
        long start_frame = (long)LEAD_WORDS / 2 + (long)f * AC3_FRAME_SAMPLES + (f >= shift_from ? shift : 0);
        size_t n = (size_t)start_frame * 2;
        if (n < prev_end) { fprintf(stderr, "shift %d overlaps burst %d's payload\n", shift, f - 1); exit(2); }
        anchor[f] = (size_t)start_frame;
        w[n++] = IEC61937_PA; w[n++] = IEC61937_PB;
        w[n++] = (uint16_t)(IEC61937_TYPE_AC3 | (f == pcerr ? 0x80 : 0));
        w[n++] = (uint16_t)(fl * 8);
        for (int i = 0; i < fl; i += 2) {
            uint16_t v = (uint16_t)((buf[pos + i] << 8) | buf[pos + i + 1]);
            if (f == corrupt && i == 100) v ^= 0x5A5A;   // past the header, inside CRC1
            if (swap) v = (uint16_t)((v >> 8) | (v << 8));
            w[n++] = v;
        }
        prev_end = n;
        pos += fl; f++;
    }
    *nwords = total;
    return w;
}

// Expected output; the rules (a frame plays until the next one starts,
// rejected and reset frames, earlier_wins for a late overlap) are in README.md.
typedef struct {
    float *val;      // carrier frames x six channels
    int   *winner;   // frame index playing at t, -1 = silence
} Expected;

static Expected expected_output(size_t cf, const size_t *anchor, int nframes, int bad,
                                const Decoded *ref, const Decoded *ref2, int k,
                                size_t reset_at, int earlier_wins) {
    Expected e;
    e.val = calloc(cf * AC3_CH_COUNT, sizeof(float));
    e.winner = malloc(cf * sizeof(int));
    for (size_t t = 0; t < cf; t++) e.winner[t] = -1;
    for (int j = 0; j < nframes; j++) {
        int f = earlier_wins ? nframes - 1 - j : j;
        if (f == bad) continue;
        const Decoded *src = ref; int sf = f;
        size_t end_cap = cf;
        if (reset_at) {
            if (f >= k) { src = ref2; sf = f - k; }
            else end_cap = reset_at;
        }
        size_t w0 = anchor[f] + AC3_FRAME_SAMPLES;
        for (size_t i = 0; i < AC3_FRAME_SAMPLES; i++) {
            size_t t = w0 + i;
            if (t >= cf || t >= end_cap) break;
            e.winner[t] = f;
            memcpy(&e.val[t * AC3_CH_COUNT],
                   &src->pcm[((size_t)sf * AC3_FRAME_SAMPLES + i) * AC3_CH_COUNT],
                   AC3_CH_COUNT * sizeof(float));
        }
    }
    return e;
}

static int bits_zero(float v) { uint32_t u; memcpy(&u, &v, 4); return u == 0; }

static int carries(int flags, int ch) {
    static Ac3Decoder probe;
    probe.flags = flags;
    return ac3_decoder_channel_row(&probe, ch) >= 0;
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "stream_test in.ac3 [--swap] [--stall N] [--chunk N] [--corrupt N] [--pcerr N] [--shift F:D] [--reset P] [--dump FILE]\n"); return 2; }
    const char *dump = NULL;
    int swap = 0, stall = 0, chunk = 48, corrupt = -1, pcerr = -1, shift_from = 1 << 30, shift = 0, reset_poll = -1;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--swap")) swap = 1;
        else if (!strcmp(argv[i], "--stall") && i + 1 < argc) stall = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--chunk") && i + 1 < argc) chunk = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--corrupt") && i + 1 < argc) corrupt = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--pcerr") && i + 1 < argc) pcerr = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--shift") && i + 1 < argc) { if (sscanf(argv[++i], "%d:%d", &shift_from, &shift) != 2) return 2; }
        else if (!strcmp(argv[i], "--reset") && i + 1 < argc) reset_poll = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--dump") && i + 1 < argc) dump = argv[++i];
    }
    if (chunk < 1 || chunk > MAX_CHUNK) { fprintf(stderr, "chunk 1..%d\n", MAX_CHUNK); return 2; }
    int bad = corrupt >= 0 ? corrupt : pcerr;   // the one frame expected silent
    size_t len; uint8_t *buf = read_file(argv[1], &len);
    Decoded ref = direct_decode(buf, len, 0);
    int nframes = ref.nframes;
    size_t *anchor = calloc((size_t)nframes, sizeof(size_t));
    size_t nwords; uint16_t *carrier = build_carrier(buf, nframes, swap, corrupt, pcerr,
                                                     shift_from, shift, anchor, &nwords);
    size_t carrier_frames = nwords / 2;

    static uint8_t frames[CODEC_STREAM_SLOTS][CODEC_STREAM_FRAME_BYTES];
    static DecodeBlock blocks[CODEC_STREAM_BLOCKS];
    static CodecDecoder dec;
    static DtsAdpcmHistory adpcm;
    CodecStream st; Iec61937Detector det;
    iec61937_reset(&det);
    codec_stream_init(&st, frames, blocks, &dec, &adpcm);

    float *out = calloc(carrier_frames * AC3_CH_COUNT, sizeof(float));
    float gain[AC3_CH_COUNT] = {1, 1, 1, 1, 1, 1};
    size_t fpos = 0, reset_at = 0; int poll = 0, blocks_done = 0, stalled = 0;
    while (fpos < carrier_frames) {
        size_t n = carrier_frames - fpos; if (n > (size_t)chunk) n = chunk;
        // Poll: feed every word, then drain the batch.  The scratch outputs
        // start as NaN so a sample the drain fails to write cannot pass.
        for (size_t i = 0; i < n; i++) {
            codec_stream_feed(&st, &det, word_of(carrier[(fpos + i) * 2]), (uint32_t)(fpos + i));
            codec_stream_feed(&st, &det, word_of(carrier[(fpos + i) * 2 + 1]), (uint32_t)(fpos + i));
        }
        float *o[AC3_CH_COUNT]; float tmp[AC3_CH_COUNT][MAX_CHUNK];
        for (int ch = 0; ch < AC3_CH_COUNT; ch++) {
            o[ch] = tmp[ch];
            for (int i = 0; i < MAX_CHUNK; i++) tmp[ch][i] = NAN;
        }
        codec_stream_drain(&st, (uint32_t)n, o, gain);
        for (size_t i = 0; i < n; i++)
            for (int ch = 0; ch < AC3_CH_COUNT; ch++) out[(fpos + i) * AC3_CH_COUNT + ch] = tmp[ch][i];
        fpos += n; poll++;
        if (poll == reset_poll) { codec_stream_reset(&st); reset_at = fpos; }
        // Service: at most two blocks per pass, unless stalled.
        if (stall && poll == 200) stalled = stall;
        if (stalled) { stalled--; continue; }
        blocks_done += codec_stream_decode_due(&st);
    }

    if (dump) {
        FILE *f = fopen(dump, "wb");
        if (!f || fwrite(out, sizeof(float) * AC3_CH_COUNT, carrier_frames, f) != carrier_frames) { perror(dump); return 1; }
        fclose(f);
    }

    // After a reset, the first frame whose Pd word arrives later is decoded
    // by a fresh decoder: model it with a direct decode starting there.
    int k = nframes;
    Decoded ref2 = {0};
    if (reset_at) {
        for (k = 0; k < nframes && 2 * anchor[k] + 3 < 2 * reset_at; k++) {}
        ref2 = direct_decode(buf, len, k);
    }
    // An early burst is decoded on time, so must match exactly, when its
    // block 0 fits the buffer the previous frame's block 4 frees (e <= 257 -
    // chunk) or replaces its cut-away block 5 (256 <= e <= 513 - 2 chunk).
    // Otherwise a late sample may be silent or the previous frame's (README.md).
    int e = -shift;
    int loose = shift < 0 && !(e <= 257 - chunk || (e >= 256 && e <= 513 - 2 * chunk));
    Expected ex = expected_output(carrier_frames, anchor, nframes, bad, &ref, &ref2, k, reset_at, 0);
    Expected alt = expected_output(carrier_frames, anchor, nframes, bad, &ref, &ref2, k, reset_at, 1);

    // Compare limits: a rejected frame or a stall beyond the lead leaves the
    // decoder's dither and overlap state out of step with the direct decode,
    // so later frames legitimately differ; compare up to that point.
    size_t limit = carrier_frames;
    int long_stall = (size_t)stall * chunk > CODEC_STREAM_LEAD;
    if (long_stall) limit = (size_t)200 * chunk;
    if (bad >= 0) limit = anchor[bad] + AC3_FRAME_SAMPLES + AC3_FRAME_SAMPLES;
    size_t mism = 0, compared = 0, absent_nonzero = 0, silent_nonzero = 0, late_zero = 0, late_prev = 0;
    double maxd = 0;
    for (size_t t = 0; t < limit; t++) {
        int w = ex.winner[t];
        for (int ch = 0; ch < AC3_CH_COUNT; ch++) {
            float a = out[t * AC3_CH_COUNT + ch], b = ex.val[t * AC3_CH_COUNT + ch];
            compared++;
            if (a == b) {
                // Absent channels and silence must be exact +0.0, not -0.0.
                if (w < 0) { if (!bits_zero(a)) silent_nonzero++; }
                else if (!carries(ref.flags[w], ch) && !bits_zero(a)) absent_nonzero++;
                continue;
            }
            if (loose && bits_zero(a)) { late_zero++; continue; }
            if (loose && a == alt.val[t * AC3_CH_COUNT + ch]) { late_prev++; continue; }
            if (mism++ < 4) printf("  t=%zu ch=%d out=%g model=%g frame=%d\n", t, ch, a, b, w);
            double d = fabs(a - b); if (!(d <= maxd)) maxd = d;
        }
    }
    // Past the limit only silence and absent channels are checked.
    for (size_t t = limit; t < carrier_frames; t++) {
        int w = ex.winner[t];
        for (int ch = 0; ch < AC3_CH_COUNT; ch++) {
            float a = out[t * AC3_CH_COUNT + ch];
            if (isnan(a)) { mism++; continue; }
            if (w < 0) { if (!bits_zero(a)) silent_nonzero++; }
            else if (!carries(ref.flags[w], ch) && !bits_zero(a)) absent_nonzero++;
        }
    }
    size_t pre_nonzero = 0;
    for (size_t t = 0; t < anchor[0] + AC3_FRAME_SAMPLES && t < carrier_frames; t++)
        for (int ch = 0; ch < AC3_CH_COUNT; ch++) if (!bits_zero(out[t * AC3_CH_COUNT + ch])) pre_nonzero++;

    int changes = 0;
    for (int f = 1; f < nframes; f++) changes += ref.flags[f] != ref.flags[f - 1];
    printf("frames=%d layout_changes=%d carrier=%zu polls=%d blocks=%d decoded=%u dropped=%u late=%u errors=%u\n",
           nframes, changes, carrier_frames, poll, blocks_done, st.frames_decoded, st.frames_dropped,
           st.blocks_late, st.decode_errors);
    printf("compared=%zu mismatches=%zu maxdiff=%g pre_delay_nonzero=%zu absent_nonzero=%zu silent_nonzero=%zu",
           compared, mism, maxd, pre_nonzero, absent_nonzero, silent_nonzero);
    if (loose) printf(" late_zero=%zu late_prev=%zu", late_zero, late_prev);
    if (reset_at) printf(" reset_at=%zu first_after=%d", reset_at, k);
    printf("\n");

    CHECK(mism == 0, "output differs from the model");
    CHECK(pre_nonzero == 0, "output before the anchored delay is not silent");
    CHECK(absent_nonzero == 0, "a channel the frame does not carry is not exact zero");
    CHECK(silent_nonzero == 0, "a gap or rejected window is not exact zero");
    if (bad >= 0) {
        CHECK(st.decode_errors == 1, "expected one rejection, got %u", st.decode_errors);
        CHECK(st.frames_decoded == (uint32_t)nframes - 1, "decoded %u of %d frames", st.frames_decoded, nframes);
    } else if (long_stall) {
        CHECK(st.blocks_late > 0 || st.frames_dropped > 0, "stall produced no late blocks");
        CHECK(st.decode_errors == 0, "decode errors after the stall");
        CHECK(st.frames_decoded + st.frames_dropped == (uint32_t)nframes,
              "did not recover: decoded %u dropped %u of %d", st.frames_decoded, st.frames_dropped, nframes);
    } else if (reset_at) {
        CHECK(st.blocks_late == 0 && st.frames_dropped == 0 && st.decode_errors == 0, "scheduler counters");
        CHECK(st.frames_decoded >= (uint32_t)(nframes - k) && st.frames_decoded < (uint32_t)nframes,
              "decoded %u, expected %d after the reset plus those before it", st.frames_decoded, nframes - k);
    } else if (loose) {
        CHECK(st.blocks_late > 0 || late_zero + late_prev == 0, "late output without a late block");
        CHECK(st.frames_dropped == 0 && st.decode_errors == 0, "scheduler counters");
        CHECK(st.frames_decoded == (uint32_t)nframes, "decoded %u of %d frames", st.frames_decoded, nframes);
    } else {
        CHECK(st.blocks_late == 0 && st.frames_dropped == 0 && st.decode_errors == 0, "scheduler counters");
        CHECK(st.frames_decoded == (uint32_t)nframes, "decoded %u of %d frames", st.frames_decoded, nframes);
    }
    printf(failures ? "FAIL\n" : "PASS\n");
    return failures ? 1 : 0;
}
