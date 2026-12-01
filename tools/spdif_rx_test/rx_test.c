/*
 * rx_test.c; codec_stream_rx() against a frozen copy of the poll loop it
 * replaced, on the same carriers, poll sizes, FIFO splits and decode flags:
 * all state and every sample handed on must match after every poll.
 * rx_test <ac3 workdir> <dts workdir> [runs] [seed]
 */

#include "carrier.h"
#include <math.h>

#define MAX_FRAMES 192
#define GUARD 4

// The receive loop of spdif_input_poll() as of eaed143 (RP2350 build).
static uint32_t rx_ref(CodecStream *s, Iec61937Detector *d, const uint32_t *buf, uint32_t n,
                       uint32_t pos_base, uint32_t sample_idx, float *buf_l, float *buf_r,
                       float preamp_l, float preamp_r, uint32_t na_mask) {
    const float inv_2147483648 = 1.0f / 2147483648.0f;
    for (uint32_t i = 0; i + 1 < n; i += 2) {
        bool was_holding = d->hold != 0;
        codec_stream_feed(s, d, buf[i], pos_base + sample_idx);
        bool holding = codec_stream_feed(s, d, buf[i + 1], pos_base + sample_idx);
        uint32_t keep = holding ? 0u : na_mask;
        if (__builtin_expect(holding && !was_holding, 0) && sample_idx > 0) {
            buf_l[sample_idx - 1] = 0;
            buf_r[sample_idx - 1] = 0;
        }
        int32_t raw_l = (int32_t)(((buf[i]     & 0x0FFFFFF0u) << 4) & keep);
        int32_t raw_r = (int32_t)(((buf[i + 1] & 0x0FFFFFF0u) << 4) & keep);
        buf_l[sample_idx] = (float)raw_l * inv_2147483648 * preamp_l;
        buf_r[sample_idx] = (float)raw_r * inv_2147483648 * preamp_r;
        sample_idx++;
    }
    return sample_idx;
}

typedef struct {
    uint8_t frames[CODEC_STREAM_SLOTS][CODEC_STREAM_FRAME_BYTES];
    DecodeBlock blocks[CODEC_STREAM_BLOCKS];
    CodecDecoder dec;
    DtsAdpcmHistory adpcm;
    CodecStream st;
    Iec61937Detector det;
    float out[DECODE_CH_COUNT][MAX_FRAMES + GUARD];   // buf_l, buf_r, then the extended rows
    int decoding;
    bool bs_muted;
} Inst;

static Inst A, B;

static void inst_init(Inst *p) {
    memset(p, 0, sizeof *p);
    iec61937_reset(&p->det);
    codec_stream_init(&p->st, p->frames, p->blocks, &p->dec, &p->adpcm);
}

static int same(const Inst *a, const Inst *b) {
    CodecStream x = a->st, y = b->st;
    x.frames = y.frames = NULL; x.blocks = y.blocks = NULL; x.dec = y.dec = NULL;
    x.dts_adpcm = y.dts_adpcm = NULL;
    return memcmp(&x, &y, sizeof x) == 0 && memcmp(&a->det, &b->det, sizeof a->det) == 0 &&
           memcmp(a->frames, b->frames, sizeof a->frames) == 0 &&
           memcmp(a->out, b->out, sizeof a->out) == 0 && a->bs_muted == b->bs_muted;
}

typedef struct {
    const uint32_t *words;
    uint32_t need, split;       // split: words in the first FIFO read (need when one read)
    float pre[DECODE_CH_COUNT];
    uint32_t na_mask;
    bool non_audio, decoding;
} Poll;

static long fast_frames = 0;

// One spdif_input_poll() from the FIFO read to bs_muted; returns frames delivered.
static uint32_t poll(Inst *p, const Poll *q, int use_new) {
    uint32_t pos_base = p->st.pos, idx = 0;
    uint32_t reads[2] = { q->split, q->need - q->split };
    const uint32_t *buf = q->words;
    for (int r = 0; r < 2; r++) {
        if (!reads[r]) continue;
        if (use_new) {
            if (q->decoding && p->det.phase == 0) fast_frames++;
            idx = codec_stream_rx(&p->st, &p->det, buf, reads[r], pos_base, idx, p->out[0], p->out[1],
                                  q->pre[0], q->pre[1], q->na_mask, q->decoding);
        } else {
            idx = rx_ref(&p->st, &p->det, buf, reads[r], pos_base, idx, p->out[0], p->out[1],
                         q->pre[0], q->pre[1], q->na_mask);
        }
        buf += reads[r];
    }
    if (q->decoding) {
        float *const dst[DECODE_CH_COUNT] = { p->out[0], p->out[1], p->out[2], p->out[3], p->out[4], p->out[5] };
        codec_stream_drain(&p->st, idx, dst, q->pre);
    } else {
        codec_stream_skip(&p->st, idx);
    }
    p->bs_muted = (p->det.hold != 0) || q->non_audio;
    return idx;
}

static void service(Inst *p) {
    int now = p->st.active && p->det.hold != 0 && p->st.live != CODEC_NONE;
    if ((p->decoding && !now) || (!now && p->st.active && p->det.hold == 0)) codec_stream_reset(&p->st);
    p->decoding = now;
    if (now) for (int k = 0; k < 4; k++) codec_stream_decode_due(&p->st);
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "rx_test <ac3 workdir> <dts workdir> [runs] [seed]\n"); return 2; }
    int runs = argc > 3 ? atoi(argv[3]) : 8;
    rng_state = argc > 4 ? strtoull(argv[4], NULL, 0) : 11;
    car_load_all(argv[1], argv[2]);
    static uint32_t words[2 * MAX_FRAMES + 2];
    long polls = 0, total_words = 0, dec_polls = 0, odd_reads = 0, fails = 0, flips = 0;
    long bursts = 0, cd_syncs = 0, captures = 0;
    for (int run = 0; run < runs; run++) {
        car_build(3u << 20);
        inst_init(&A); inst_init(&B);
        // Runs alternate between firmware-sized polls and tiny ones that split every sync.
        int tiny = run % 3 == 2;
        Poll q;
        for (int ch = 0; ch < DECODE_CH_COUNT; ch++) q.pre[ch] = 1.0f;
        size_t w = 0;
        while (w + 2 <= car_n) {
            uint32_t frames = tiny ? 1 + rnd_below(3) : (rnd_below(6) == 0 ? 1 + rnd_below(8) : 24 + rnd_below(MAX_FRAMES - 23));
            q.need = 2 * frames;
            if (q.need > car_n - w) q.need = (uint32_t)((car_n - w) & ~(size_t)1);
            q.split = q.need;
            if (rnd_below(4) == 0) { q.split = rnd_below(q.need + 1); odd_reads += q.split & 1; }
            for (uint32_t i = 0; i < q.need; i++) words[i] = car_word(w + i);
            q.words = words;
            if (rnd_below(200) == 0)
                for (int ch = 0; ch < DECODE_CH_COUNT; ch++)
                    q.pre[ch] = rnd_below(8) == 0 ? -0.5f : rnd_below(8) == 0 ? 0.0f : (float)(1 + rnd_below(4000)) / 1024.0f;
            q.non_audio = rnd_below(50) == 0;
            q.na_mask = q.non_audio ? 0u : 0xFFFFFFFFu;
            // The service's flag, now and then flipped to cover both paths on every kind of word.
            q.decoding = A.decoding != 0;
            if (rnd_below(12) == 0) { q.decoding = !q.decoding; flips++; }
            uint32_t sentinel = rnd() | 0x7F800001u;   // a NaN no conversion produces
            for (int ch = 0; ch < DECODE_CH_COUNT; ch++)
                for (int i = 0; i < MAX_FRAMES + GUARD; i++) {
                    memcpy(&A.out[ch][i], &sentinel, 4);
                    memcpy(&B.out[ch][i], &sentinel, 4);
                }
            uint32_t bc = A.det.burst_count;
            uint16_t cl = A.st.cap_left;
            uint32_t na = poll(&A, &q, 0), nb = poll(&B, &q, 1);
            bursts += A.det.burst_count != bc;
            cd_syncs += A.det.cd == DTSCD_CONFIRMED && A.det.burst_count != bc;
            captures += cl == 0 && A.st.cap_left != 0;
            if (na != nb || !same(&A, &B)) {
                if (fails++ < 5) printf("  FAIL run %d poll %ld word %zu: frames %u/%u decoding %d\n",
                                        run, polls, w, na, nb, q.decoding);
            }
            polls++; total_words += q.need; dec_polls += q.decoding;
            w += q.need;
            service(&A); service(&B);
        }
    }
    printf("rx: %d carriers, %ld polls (%ld decoding, %ld flag flips, %ld odd FIFO reads), %ld words, "
           "polls with a burst %ld, captures %ld, mismatches %ld\n",
           runs, polls, dec_polls, flips, odd_reads, total_words, bursts, captures, fails);
    (void)cd_syncs;
    printf(fails ? "FAIL\n" : "PASS\n");
    return fails ? 1 : 0;
}
