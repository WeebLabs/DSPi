/*
 * due_test.c; codec_stream_idle() must hold only where decode_due() would do
 * nothing, and skipping those calls must leave every state and sample alike.
 * due_test <ac3 workdir> <dts workdir> [runs] [seed]
 */

#include "carrier.h"
#include <math.h>

#define MAX_CHUNK 192

typedef struct {
    uint8_t frames[CODEC_STREAM_SLOTS][CODEC_STREAM_FRAME_BYTES];
    DecodeBlock blocks[CODEC_STREAM_BLOCKS];
    CodecDecoder dec;
    DtsAdpcmHistory adpcm;
    CodecStream st;
    Iec61937Detector det;
    int decoding;
} Inst;

static Inst A, B;
static long fails = 0;

static int same_stream(const CodecStream *a, const CodecStream *b) {
    CodecStream x = *a, y = *b;
    x.frames = y.frames = NULL; x.blocks = y.blocks = NULL; x.dec = y.dec = NULL;
    x.dts_adpcm = y.dts_adpcm = NULL;
    return memcmp(&x, &y, sizeof x) == 0;
}

static void inst_init(Inst *p) {
    memset(p, 0, sizeof *p);
    iec61937_reset(&p->det);
    codec_stream_init(&p->st, p->frames, p->blocks, &p->dec, &p->adpcm);
}

// The service's reset rule from spdif_input.c, decode always enabled.
static void service_state(Inst *p) {
    int now = p->st.active && p->det.hold != 0 && p->st.live != CODEC_NONE;
    if ((p->decoding && !now) || (!now && p->st.active && p->det.hold == 0)) codec_stream_reset(&p->st);
    p->decoding = now;
}

// Random scheduler states (slots, decode position, blocks, wrap) with real
// frames and a decoder begun on one, so a call that does act decodes safely.
static void synth(long iters) {
    static Inst S;
    static CodecDecoder dec_ac3, dec_dts;
    const CarFrame *fa = &car_src[0].f[0], *fd = &car_src[4].f[0];
    inst_init(&S);
    ac3_decoder_init(&S.dec.ac3);
    if (ac3_decoder_frame_begin(&S.dec.ac3, fa->data)) { printf("  FAIL AC-3 frame\n"); fails++; }
    dec_ac3 = S.dec;
    dts_decoder_init(&S.dec.dts, &S.adpcm);
    if (dts_decoder_frame_begin(&S.dec.dts, fd->data)) { printf("  FAIL DTS frame\n"); fails++; }
    dec_dts = S.dec;
    long idle = 0, acted = 0, missed = 0, cuts = 0, drops = 0;
    for (long it = 0; it < iters; it++) {
        CodecStream *s = &S.st;
        codec_stream_reset(s);
        s->pos = (rnd() & 3) == 0 ? 0xFFFFF000u + rnd_below(0x2000) : rnd();
        for (int i = 0; i < CODEC_STREAM_SLOTS; i++) {
            CodecStreamSlot *sl = &s->slot[i];
            sl->codec = (uint8_t)(rnd() & 1 ? CODEC_AC3 : CODEC_DTS);
            sl->raw = (uint8_t)(sl->codec == CODEC_DTS && rnd_below(4) == 0);
            sl->ready = (uint8_t)(rnd_below(5) < 2);
            sl->held = (uint8_t)(rnd_below(7) == 0 ? 1 + rnd_below(2) : 0);
            sl->anchor = s->pos + (uint32_t)((int32_t)rnd_below(8000) - 5000);
            const CarFrame *f = sl->codec == CODEC_AC3 ? fa : fd;
            sl->bytes = (uint16_t)f->bytes;
            memcpy(S.frames[i], f->data, (size_t)f->bytes);
        }
        s->cap_left = (uint16_t)(rnd_below(3) == 0 ? 1 + rnd_below(1000) : 0);
        s->cap_slot = (uint8_t)rnd_below(CODEC_STREAM_SLOTS);
        if (rnd() & 1) {
            int d = (int)rnd_below(CODEC_STREAM_SLOTS);
            CodecStreamSlot *sl = &s->slot[d];
            sl->ready = 1;
            s->dec_slot = (int8_t)d;
            s->next_block = (uint8_t)rnd_below(codec_desc[sl->codec].blocks_per_frame);
            s->dec_codec = sl->codec;
            s->dec_raw = sl->raw;
            S.dec = sl->codec == CODEC_AC3 ? dec_ac3 : dec_dts;
        } else {
            // The decoder state always belongs to dec_codec, as in the firmware.
            s->dec_codec = (uint8_t)rnd_below(3);
            s->dec_raw = (uint8_t)(rnd() & 1);
            S.dec = s->dec_codec == CODEC_AC3 ? dec_ac3 : dec_dts;
        }
        s->active = true;
        for (int b = 0; b < CODEC_STREAM_BLOCKS; b++) {
            CodecStreamBlock *bk = &s->blk[b];
            bk->valid = (uint8_t)(rnd() & 1);
            bk->start = s->pos + (uint32_t)((int32_t)rnd_below(3000) - 1500);
            bk->len = (uint16_t)(1 + rnd_below(DECODE_BLOCK_SAMPLES));
            bk->codec = (uint8_t)(1 + (rnd() & 1));
        }
        if (s->dec_slot >= 0) {
            const CodecStreamSlot *sl = &s->slot[s->dec_slot];
            uint32_t sk = codec_stream_slot_start(s, s->dec_slot) + (uint32_t)s->next_block * DECODE_BLOCK_SAMPLES;
            if (codec_stream_other_codec_cuts(s, sl->codec, sk) &&
                (int32_t)(sk - (s->pos + CODEC_STREAM_LEAD)) > 0) cuts++;
        }
        int is_idle = codec_stream_idle(s);
        CodecStream before = *s;
        uint32_t dropped = s->frames_dropped;
        int r = codec_stream_decode_due(s);
        int did = r != 0 || memcmp(&before, s, sizeof before) != 0;
        drops += s->frames_dropped != dropped;
        idle += is_idle;
        acted += did;
        if (!is_idle && !did) missed++;
        if (is_idle && did) { if (fails++ < 5) printf("  FAIL synthetic state %ld: idle but decode_due acted\n", it); }
    }
    printf("due synthetic: %ld states, %ld idle, %ld acted, %ld called for nothing, "
           "%ld early codec cuts, %ld stale drops\n", iters, idle, acted, missed, cuts, drops);
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "due_test <ac3 workdir> <dts workdir> [runs] [seed]\n"); return 2; }
    int runs = argc > 3 ? atoi(argv[3]) : 6;
    rng_state = argc > 4 ? strtoull(argv[4], NULL, 0) : 7;
    car_load_all(argv[1], argv[2]);
    synth(300000);
    long calls = 0, idle = 0, b_calls = 0, called_nothing = 0, blocks = 0, polls = 0, resets = 0;
    long frames_decoded = 0, idle_ready = 0, idle_decoding = 0, cut_early = 0, drops = 0, stalls = 0;
    static float oa[DECODE_CH_COUNT][MAX_CHUNK], ob[DECODE_CH_COUNT][MAX_CHUNK];
    static uint32_t words[2 * MAX_CHUNK];
    float gain[DECODE_CH_COUNT] = { 1, 0.5f, 1, 2, 1, 1 };
    for (int run = 0; run < runs; run++) {
        car_build(4u << 20);
        inst_init(&A); inst_init(&B);
        size_t fpos = 0, cf = car_n / 2, stall = 0;
        while (fpos < cf) {
            size_t n = rnd() % 8 == 0 ? 1 + rnd_below(4) : 1 + rnd_below(MAX_CHUNK);
            if (n > cf - fpos) n = cf - fpos;
            for (size_t i = 0; i < 2 * n; i++) words[i] = car_word(2 * fpos + i);
            for (size_t i = 0; i < n; i++) {
                for (int w = 0; w < 2; w++) {
                    codec_stream_feed(&A.st, &A.det, words[2 * i + w], (uint32_t)(fpos + i));
                    codec_stream_feed(&B.st, &B.det, words[2 * i + w], (uint32_t)(fpos + i));
                }
            }
            float *pa[DECODE_CH_COUNT], *pb[DECODE_CH_COUNT];
            for (int ch = 0; ch < DECODE_CH_COUNT; ch++) {
                pa[ch] = oa[ch]; pb[ch] = ob[ch];
                for (int i = 0; i < MAX_CHUNK; i++) oa[ch][i] = ob[ch][i] = NAN;
            }
            if (A.decoding != B.decoding) { fails++; printf("  FAIL decoding flag differs\n"); }
            if (A.decoding) {
                codec_stream_drain(&A.st, (uint32_t)n, pa, gain);
                codec_stream_drain(&B.st, (uint32_t)n, pb, gain);
                if (memcmp(oa, ob, sizeof oa)) { if (fails++ < 5) printf("  FAIL output at frame %zu\n", fpos); }
            } else {
                codec_stream_skip(&A.st, (uint32_t)n);
                codec_stream_skip(&B.st, (uint32_t)n);
            }
            fpos += n; polls++;
            if (rnd_below(3000) == 0) { codec_stream_reset(&A.st); codec_stream_reset(&B.st); resets++; }
            // Now and then the main loop stalls, so frames go stale and blocks late.
            if (stall) { stall--; continue; }
            if (rnd_below(1500) == 0) { stall = 5 + rnd_below(60); stalls++; continue; }
            service_state(&A); service_state(&B);
            if (!A.decoding) continue;
            // Several service passes per poll, as the main loop runs them.
            int m = 1 + (int)rnd_below(8);
            for (int k = 0; k < m; k++) {
                calls++;
                int ia = codec_stream_idle(&A.st);
                // The cases the early exit must not swallow: an abandon before
                // the block is due, and a stale frame dropped.
                if (A.st.dec_slot >= 0) {
                    const CodecStreamSlot *sl = &A.st.slot[A.st.dec_slot];
                    uint32_t sk = codec_stream_slot_start(&A.st, A.st.dec_slot) +
                                  (uint32_t)A.st.next_block * DECODE_BLOCK_SAMPLES;
                    if (codec_stream_other_codec_cuts(&A.st, sl->codec, sk) &&
                        (int32_t)(sk - (A.st.pos + CODEC_STREAM_LEAD)) > 0) cut_early++;
                }
                uint32_t dropped = A.st.frames_dropped;
                static CodecStream snap;
                snap = A.st;
                int ra = codec_stream_decode_due(&A.st);
                if (ia) {
                    idle++;
                    if (A.st.dec_slot >= 0) idle_decoding++;
                    else if (codec_stream_earliest_ready(&A.st) >= 0) idle_ready++;
                    if (ra != 0 || memcmp(&snap, &A.st, sizeof snap)) {
                        if (fails++ < 5) printf("  FAIL idle but decode_due acted (frame %zu)\n", fpos);
                    }
                } else if (ra == 0 && memcmp(&snap, &A.st, sizeof snap) == 0) {
                    called_nothing++;
                }
                blocks += ra;
                if (A.st.frames_dropped != dropped) drops++;
                if (!codec_stream_idle(&B.st)) { b_calls++; codec_stream_decode_due(&B.st); }
                if (!same_stream(&A.st, &B.st) || memcmp(A.blocks, B.blocks, sizeof A.blocks) ||
                    memcmp(&A.det, &B.det, sizeof A.det)) {
                    if (fails++ < 5) printf("  FAIL state differs after a service pass (frame %zu)\n", fpos);
                }
            }
        }
        frames_decoded += A.st.frames_decoded;
    }
    printf("due: %d carriers, %ld polls, %ld service passes while decoding, %ld idle "
           "(%ld mid-frame, %ld frame ready), B called %ld, called and nothing done %ld, "
           "blocks %ld, frames decoded %ld, early codec cuts %ld, stale drops %ld, stalls %ld, resets %ld, "
           "mismatches %ld\n",
           runs, polls, calls, idle, idle_decoding, idle_ready, b_calls, called_nothing, blocks,
           frames_decoded, cut_early, drops, stalls, resets, fails);
    printf(fails ? "FAIL\n" : "PASS\n");
    return fails ? 1 : 0;
}
