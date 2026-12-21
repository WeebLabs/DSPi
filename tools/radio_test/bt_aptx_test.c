/*
 * bt_aptx_test.c: aptX HD from AOSP-sized RTP packets through bt_av_rx() into the playout, decoder laid out as
 * bt_audio.c lays it, pulled at 24 bits: bit-exact pull, loss, misalignment caught by parity, the codec_dec owner
 * rule. Given a plain .aptx vector it runs the plain aptX cases instead (no RTP header, so no counted loss).
 * See current_architecture.md "Bluetooth aptX HD stream" and "Plain aptX stream".
 */
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include "test_util.h"
#include "bt_host.h"
#include "bt_play.h"
#include "codec_owner.h"

#define STEP_US  250u
#define STEPS    6
#define BLOCK    48u
#define TARGET   192u
#define FW_RING  25000u
#define WARM_S   5.0

static uint8_t *g_vec;
static uint32_t g_vblocks;
static bool g_hd = true;     // the vector's variant: aptX HD (6-byte blocks, RTP) or plain aptX (4-byte, no RTP)
static unsigned g_bs = APTX_HD_BLOCK;
static int32_t *g_ref;   // straight decode of the vector looped LAPS times: 4 pairs a block
#define LAPS 45u

static bool load(const char *path) {
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    g_vec = malloc(200000);
    size_t n = fread(g_vec, 1, 200000, f);
    fclose(f);
    size_t pl = strlen(path);
    g_hd = pl < 3 || strcmp(path + pl - 3, "_hd") == 0;
    g_bs = g_hd ? APTX_HD_BLOCK : APTX_BLOCK;
    g_vblocks = (uint32_t)(n / g_bs);
    static AptxDec d;
    aptx_dec_init(&d, g_hd);
    g_ref = malloc((size_t)g_vblocks * LAPS * 8u * sizeof(int32_t));
    for (uint32_t b = 0; b < g_vblocks * LAPS; b++)
        aptx_dec_block(&d, g_vec + (b % g_vblocks) * g_bs, g_ref + (size_t)b * 8u);
    return g_vblocks > 1000;
}

// The span as bt_audio.c lays an aptX HD stream out; codec_dec's share and the arena tail for the kernel.
static BtPlay g_p;
static int32_t g_stg[BT_PLAY_APTX_STG][2];
static BtAptx g_a;
static uint8_t g_ring[FW_RING];
static uint8_t g_span[16 * (BT_PLAY_FRAME_MAX + 2u)];
static _Alignas(16) uint8_t g_cd[18976];
static _Alignas(16) uint8_t g_kern[4960];
static BtHost g_h;
static uint32_t g_lost_rep, g_unsure_rep;

static void on_media_aptx(void *ctx, const uint8_t *d, uint16_t n, uint16_t lost) {
    (void)ctx;
    if (!d) {
        g_lost_rep += lost & ~BT_LOST_UNSURE;
        g_unsure_rep += (lost & BT_LOST_UNSURE) != 0;
    }
    bt_play_push_aptx(&g_p, d, n, lost, 0);
}

// Probes on every decode step and kernel call: a step that resets the decoder decodes nothing, and a delivery's
// pull runs at most one step (one record at most).
static bool (*g_step0)(void *);
static AptxKern g_kern0;
static uint32_t g_kblocks, g_reset_decode, g_steps_all, g_resets_seen, g_in_pull, g_pull_steps_max, g_pull_blocks_max;
static uint32_t g_misaligned, g_skip_steps;   // steps leaving swr off a block boundary; steps that began owing a skip
static uint32_t g_ramp_firsts, g_ramp_first_max;   // steps that began a ramp record, and their most blocks
static uint32_t g_quiet_steps, g_quiet_max;   // steps that began hunting or muted, and their most blocks
static unsigned kern_probe(AptxDec *d, const uint8_t *in, int32_t *lr, unsigned n) {
    unsigned k = g_kern0(d, in, lr, n);
    g_kblocks += k + (k < n);   // a block that failed parity was decoded too
    return k;
}
static bool step_probe(void *p) {
    uint32_t r0 = g_a.resets, b0 = g_kblocks;
    g_skip_steps += ((BtPlay *)p)->skip != 0;
    bool first = !g_a.bi && !g_a.fresh && !g_a.hunt && !g_a.mute && (g_a.kept || g_a.ramp);
    bool quiet = !g_a.fresh && (g_a.hunt || g_a.mute);
    bool did = g_step0(p);
    if (quiet) {
        g_quiet_steps++;
        g_quiet_max = g_kblocks - b0 > g_quiet_max ? g_kblocks - b0 : g_quiet_max;
    }
    if (first && g_kblocks != b0) {
        g_ramp_firsts++;
        g_ramp_first_max = g_kblocks - b0 > g_ramp_first_max ? g_kblocks - b0 : g_ramp_first_max;
    }
    g_misaligned += (((BtPlay *)p)->swr & (APTX_PAIRS - 1u)) != 0;
    g_steps_all++;
    g_resets_seen += g_a.resets != r0;
    g_reset_decode += g_a.resets != r0 && g_kblocks != b0;
    g_in_pull += g_in_pull != 0;
    return did;
}

static void start(bool r48) {
    unsigned nc, nt;
    const void *sc, *st;
    aptx_dec_place_sizes(g_hd, &nc, &nt);
    aptx_dec_place_src(g_hd, &sc, &st);
    AptxDec *d = (AptxDec *)(void *)(g_cd + ((nt + 7u) & ~7u) + 8u);   // 8 mod 16 from the kernel, as bt_audio.c
    CHECK(((nt + 7u) & ~7u) + 8u + sizeof(AptxDec) <= sizeof g_cd && nc <= sizeof g_kern, "decoder state, tables and "
          "kernel fit codec_dec and the arena tail (%u + %zu, %u)", nt, sizeof(AptxDec), nc);
    memset(&g_p, 0, sizeof g_p);
    bt_play_init(&g_p, g_span, sizeof g_span);
    bt_aptx_setup(&g_a, d, g_hd, g_stg, g_kern, g_cd, sc, st, NULL, NULL, 0);
    g_step0 = g_a.step;
    g_a.step = step_probe;
    g_kern0 = (AptxKern)d->kern;
    d->kern = (uintptr_t)kern_probe;
    bt_play_codec_aptx(&g_p, &g_a, g_ring, FW_RING);
    bt_play_start(&g_p, r48 ? 48000 : 44100, BT_PLAY_APTX_SPF, 0);
    memset(&g_h, 0, sizeof g_h);
    g_h.ops.media_aptx = on_media_aptx;
    g_h.av.state = BT_AV_STREAMING;
    g_h.av.media = 1;
    g_h.av.codec = g_hd ? BT_CODEC_APTX_HD : BT_CODEC_APTX;
    g_h.av.aptx = r48 ? 0x12 : 0x22;
    g_lost_rep = g_unsure_rep = 0;
}

typedef struct {
    const char *name;
    double dur_s;
    bool r48;
    unsigned drop;           // every drop-th packet lost
    unsigned burst;          // every 10 s from 10 s on, this many packets in a row lost
    unsigned cut_at;         // packet whose payload loses one block silently (misalignment), 0 none
    unsigned flip_at;        // packet whose blocks 40 to 50 are inverted (corruption the parity sees), 0 none
    unsigned stall_at, stall_n;   // plain: from packet stall_at, stall_n packets flushed by the source (a long gap)
    unsigned odd_at;         // plain: packet sent two bytes short (not whole blocks), 0 none
    unsigned l2drop_at;      // plain: before this packet, L2CAP reports a partial media PDU given up, 0 none
} Case;

typedef struct {
    int32_t *out;            // left channel as pulled, INT32_MIN where the pull stood in silence
    uint32_t n_out, cap, under, lost_pkts, exact_from, garbage, lost_odd;   // lost_odd: lost blocks not a multiple of 8
    double ppm_max;
} Res;

static uint16_t g_seq;
static void packet(const uint8_t *d, uint16_t n, uint32_t ts, uint32_t now, bool lose) {
    static uint8_t q[12 + 6 * 120];
    uint16_t seq = g_seq++;
    if (lose) return;
    if (!g_hd) {   // plain aptX: the codewords are the whole media packet
        g_h.now_us = now;
        bt_av_rx(&g_h, 0, d, n);
        return;
    }
    q[0] = 0x80;
    q[1] = 0x60;
    q[2] = (uint8_t)(seq >> 8);
    q[3] = (uint8_t)seq;
    for (unsigned i = 0; i < 4; i++) q[4 + i] = (uint8_t)(ts >> (24 - 8 * i));
    memcpy(q + 8, "TEST", 4);
    memcpy(q + 12, d, n);
    g_h.now_us = now;
    bt_av_rx(&g_h, 0, q, (uint16_t)(12u + n));
}

// Pulls n pairs as pull_apt() does: the copy from the stage when the take allows, else the 24-bit pull.
static uint32_t g_copied, g_pulled;
static void pull(int32_t *l, uint32_t n, uint32_t t, bool *sil) {
    int32_t r[BLOCK];
    float fl[BLOCK], fr[BLOCK];
    uint32_t s0 = g_p.st.silence_samples;
    int32_t rd = bt_play_take32(&g_p, n);
    if (rd >= 0) {
        int32_t pk = bt_play_copy32_f32(&g_p, rd, n, fl, fr, 1.0f, 1.0f, 0);
        int32_t want = 0;
        for (uint32_t i = 0; i < n; i++) {
            l[i] = (int32_t)(fl[i] * 8388608.0f);
            int32_t rr = (int32_t)(fr[i] * 8388608.0f), v = g_stg[(rd + i) & (BT_PLAY_APTX_STG - 1u)][0];
            int32_t a = (v < 0 ? -(v + 1) : v) >> 8, b = (rr < 0 ? -(rr + 1) : rr) >> 8;
            want = a > want ? a : want;
            want = b > want ? b : want;
            if (l[i] != v) CHECK(0, "copy: float sample %u not exact (%d, stage %d)", i, l[i], v);
        }
        CHECK(pk == want, "copy: peak %d is the PCM16 fold of the 24-bit samples (%d)", pk, want);
        g_copied += n;
    } else {
        uint32_t steps = 1, b0 = g_kblocks;
        g_in_pull = 1;
        bt_play_pull32(&g_p, l, r, n, t, &steps);
        g_pull_steps_max = g_in_pull - 1u > g_pull_steps_max ? g_in_pull - 1u : g_pull_steps_max;
        g_pull_blocks_max = g_kblocks - b0 > g_pull_blocks_max ? g_kblocks - b0 : g_pull_blocks_max;
        g_in_pull = 0;
        g_pulled += n;
    }
    *sil = g_p.st.silence_samples != s0;
}

static Res run(const Case *c) {
    Res r;
    memset(&r, 0, sizeof r);
    double rate = c->r48 ? 48000.0 : 44100.0;
    r.cap = (uint32_t)(c->dur_s * rate * 1.01) + 50000u;
    r.out = calloc(r.cap, sizeof(int32_t));
    start(c->r48);
    g_seq = 4000;
    uint32_t k = 0, blk = 0, ts = 0;
    double ideal_us = 0, out_fill = 0;
    bool running = false, prefilled = false;
    unsigned burst_left = 0, burst_per = 0;
    static uint8_t pay[6 * 120];
    const unsigned bs = g_bs;
    for (uint64_t t = 0; t < (uint64_t)(c->dur_s * 1e6); t += STEP_US) {
        while (ideal_us <= (double)t) {   // the phone: AOSP's packet sizes (aptX HD 9 ms, aptX 14 or 15 ms of audio)
            unsigned i = k % 80u, blocks = c->r48 || !i ? 108u : i % 20u ? 99u : 102u, n;
            if (!g_hd) blocks = c->r48 || k % 8u == 7u ? 168u : 165u;
            n = blocks;
            for (unsigned b = 0; b < blocks; b++)
                memcpy(pay + bs * b, g_vec + ((blk + b) % g_vblocks) * bs, bs);
            if (c->cut_at && k == c->cut_at) {   // a block gone from the middle; RTP time still says all were sent
                memmove(pay + bs * 50u, pay + bs * 51u, bs * (blocks - 51u));
                n--;
            }
            if (c->flip_at && k == c->flip_at)
                for (unsigned b = 40; b < 50; b++) pay[bs * b] ^= 0x08, pay[bs * b + 1] ^= 0x5A;
            bool lose = c->drop && (k + 1u) % c->drop == 0;
            lose = lose || (c->stall_n && k >= c->stall_at && k < c->stall_at + c->stall_n);
            if (c->l2drop_at && k == c->l2drop_at) {
                g_h.now_us = (uint32_t)t;
                bt_av_media_drop(&g_h);
            }
            unsigned nb = bs * n - (c->odd_at && k == c->odd_at ? 2u : 0u);
            unsigned p10 = (unsigned)(ideal_us / 10e6);
            if (c->burst && p10 && p10 != burst_per) {
                burst_per = p10;
                burst_left = c->burst;
            }
            if (burst_left) {
                burst_left--;
                lose = true;
            }
            r.lost_pkts += lose;
            r.lost_odd += lose && blocks % 8u;
            packet(pay, (uint16_t)nb, ts, (uint32_t)t, lose);
            blk += blocks;
            ts += 4u * blocks;
            ideal_us += blocks * 4.0 * 1e6 / rate;
            k++;
        }
        for (int s = 0; s < STEPS && bt_play_wants_decode(&g_p); s++)
            if (!bt_play_decode_step(&g_p)) break;
        if (!running && bt_play_ready(&g_p)) running = true;
        if (running) {
            if (prefilled) out_fill -= rate * (1.0 + g_p.ppm * 1e-6) * STEP_US * 1e-6;
            while (out_fill < TARGET) {
                int32_t l[BLOCK];
                bool sil;
                pull(l, BLOCK, (uint32_t)t, &sil);
                for (unsigned i = 0; i < BLOCK && r.n_out < r.cap; i++) r.out[r.n_out++] = sil ? INT32_MIN : l[i];
                out_fill += BLOCK;
            }
            prefilled = true;
        }
        bt_play_tick(&g_p, (uint32_t)t);
        if (t >= (uint64_t)(WARM_S * 1e6) && g_p.state == BT_PLAY_RUN) {
            double a = g_p.ppm < 0 ? -g_p.ppm : g_p.ppm;
            if (a > r.ppm_max) r.ppm_max = a;
        }
    }
    r.under = g_p.st.under_events;
    return r;
}

// The output index of reference pair 0 (the stream's first sample), from a loud stretch at or before output index
// near that matches exactly; the playout delay is under 30000 pairs. -1 none.
static int64_t offset_of(const Res *r, uint32_t near) {
    for (uint32_t from = near - 5000u; from > near - 40000u; from -= 997u) {
        int32_t peak = 0;
        for (uint32_t i = 0; i < 64u; i++) peak = abs(r->out[from + i]) > peak ? abs(r->out[from + i]) : peak;
        if (peak < 100000) continue;
        for (uint32_t at = from > 30000u ? from - 30000u : 0; at <= from; at++) {
            uint32_t i = 0;
            while (i < 64u && r->out[from + i] == g_ref[(size_t)(at + i) * 2u]) i++;
            if (i == 64u) return (int64_t)from - at;
        }
    }
    return -1;
}

// How far back from the end the output equals the reference at offset, without a break.
static uint32_t exact_run(const Res *r, int64_t off) {
    uint32_t n = 0;
    for (int64_t i = (int64_t)r->n_out - 1; i >= 0 && i - off >= 0 && (uint64_t)(i - off) < (uint64_t)g_vblocks * 4u * LAPS;
         i--, n++)
        if (r->out[i] != g_ref[(size_t)(i - off) * 2u]) break;
    return n;
}

// A stream slipping by half a block at block x: its garbage passes parity by chance for a block or more, with the
// reader kept s pairs behind the decoder. Nothing decoded from a slipped block may play at full gain: each sample
// there is silent or below the plain decode of the same bytes (the fade). BT_PLAY_APTX_HOLD=0 shows the failure.
// A skip of 3 pairs owed in steady state (as a trim or the start's held silence owes one): the step that pays it
// keeps the queue past the skip exact, and the stage write stays block aligned (the step probe counts any step that leaves it off).
static void skip_test(void) {
    start(true);
    g_seq = 4000;
    uint32_t pushed = 0, moved = 0, paid = 0, mis0 = g_misaligned;
    uint8_t buf[108 * 6];
    for (int i = 0; i < 3000; i++) {
        while (g_p.frames < 40u) {
            for (uint32_t b = 0; b < 108u; b++) memcpy(buf + b * 6u, g_vec + ((pushed + b) % g_vblocks) * 6u, 6u);
            packet(buf, sizeof buf, pushed * 4u, 0, false);
            pushed += 108u;
        }
        if (g_p.state == BT_PLAY_FILL) bt_play_pull32(&g_p, NULL, NULL, 0, 0, &(uint32_t){ 0 });
        if (i == 2000) g_p.skip += 3u;
        if (bt_play_stage_count(&g_p) > 112u) {
            int32_t l[48], r[48];
            bt_play_pull32(&g_p, l, r, 48, 0, &(uint32_t){ 0 });
        }
        uint32_t f0 = bt_play_fill_samples(&g_p) - g_p.skip, sk = g_p.skip;   // the queue past the skip
        if (!bt_play_decode_step(&g_p)) continue;
        paid += sk && !g_p.skip;
        moved += sk && bt_play_fill_samples(&g_p) - g_p.skip != f0;
    }
    CHECK(paid == 1 && moved == 0 && g_misaligned == mis0, "an odd skip in steady state is paid in one step with the queue "
          "exact and the stage write block aligned (%u paid, %u fill moves, %u misaligned)", paid, moved, g_misaligned - mis0);
}

static void held_tests(void) {
    enum { X0 = 3000, TRIALS = 64, SPAN = 40 };
    static const unsigned svis[] = { 0, 1, 4, 8 };
    uint32_t nb = X0 + TRIALS * 11 + 200;
    uint8_t *bytes = malloc((size_t)nb * APTX_HD_BLOCK + 8);
    int32_t *raw = malloc((size_t)nb * 8u * sizeof(int32_t)), *out = malloc((size_t)nb * 4u * sizeof(int32_t));
    for (unsigned si = 0; si < 4; si++) {
        uint32_t undamped = 0, passed_max = 0, passed_sum = 0, trials = 0, misaligned = 0;
        for (unsigned t = 0; t < TRIALS; t++) {
            uint32_t x = X0 + t * 11u;
            for (uint32_t b = 0; b < nb; b++)
                memcpy(bytes + (size_t)b * 6u, g_vec + ((b < x ? b : b + 1u) % g_vblocks) * 6u, 6u);
            memmove(bytes + (size_t)x * 6u, bytes + (size_t)x * 6u + 3u, (size_t)(nb - x) * 6u - 3u);
            static AptxDec d;
            aptx_dec_init(&d, true);
            for (uint32_t b = 0; b < x + SPAN; b++) aptx_dec_block(&d, bytes + (size_t)b * 6u, raw + (size_t)b * 8u);
            start(true);
            g_seq = 4000;
            uint32_t pushed = 0, n_out = 0, at_fail = UINT32_MAX;
            while (n_out < (x + SPAN) * 4u) {
                while (g_p.frames < 40u && pushed < nb) {
                    uint32_t k = nb - pushed < 108u ? nb - pushed : 108u;
                    packet(bytes + (size_t)pushed * 6u, (uint16_t)(6u * k), pushed * 4u, 0, false);
                    pushed += k;
                }
                if (g_p.state == BT_PLAY_FILL) bt_play_pull32(&g_p, NULL, NULL, 0, 0, &(uint32_t){ 0 });   // running from the first record
                uint32_t st = bt_play_stage_count(&g_p), vis = st > BT_PLAY_APTX_HOLD ? st - BT_PLAY_APTX_HOLD : 0u;
                uint32_t want = vis > svis[si] ? vis - svis[si] : 0u;
                if (want > (x + SPAN) * 4u - n_out) want = (x + SPAN) * 4u - n_out;
                if (want) {
                    int32_t l[256], r[256];
                    if (want > 256u) want = 256u;
                    bt_play_pull32(&g_p, l, r, want, 0, &(uint32_t){ 0 });
                    memcpy(out + n_out, l, want * sizeof(int32_t));
                    n_out += want;
                    continue;
                }
                uint32_t par = g_a.parity;
                if (!bt_play_decode_step(&g_p)) break;
                if (g_a.parity != par && at_fail == UINT32_MAX) at_fail = vis;
            }
            bool ok = n_out == (x + SPAN) * 4u && g_a.parity >= 1u;
            for (uint32_t i = (x - 200u) * 4u; ok && i < (x - 40u) * 4u; i++) ok = out[i] == raw[(size_t)i * 2u];   // fade aside
            if (!ok) {
                misaligned++;
                continue;
            }
            trials++;
            uint32_t fail_blk = x;   // the first slipped block that failed: raw decode parity says which
            {
                static AptxDec e;
                aptx_dec_init(&e, true);
                int32_t o[8];
                for (uint32_t b = 0; b < x + SPAN; b++)
                    if (!aptx_dec_block(&e, bytes + (size_t)b * 6u, o) && b >= x) { fail_blk = b; break; }
            }
            passed_sum += fail_blk - x;
            passed_max = fail_blk - x > passed_max ? fail_blk - x : passed_max;
            for (uint32_t i = x * 4u; i < (x + SPAN) * 4u; i++) {
                int32_t o = out[i], f = raw[(size_t)i * 2u];
                if (o && (abs(o) >= abs(f))) undamped++;
            }
            (void)at_fail;
        }
        printf("  slip, reader %u pairs behind: %u trials, slipped blocks passing parity mean %.2f max %u, %u samples at "
               "full gain\n", svis[si], trials, trials ? (double)passed_sum / trials : 0.0, passed_max, undamped);
        CHECK(trials == TRIALS && !misaligned, "slip, reader %u behind: every trial ran aligned to the plain decode (%u of %u)",
              svis[si], trials, TRIALS);
#if BT_PLAY_APTX_HOLD
        CHECK(undamped == 0, "slip, reader %u behind: nothing from a slipped block plays above the fade (%u samples)", svis[si],
              undamped);
#else
        CHECK(si || undamped > 0, "hold off, reader right behind: slipped garbage reaches the output (%u samples)", undamped);
#endif
    }
    free(bytes);
    free(raw);
    free(out);
}

// A lost 48 kHz plain aptX packet (168 blocks, a multiple of 8) nothing at the sink can see: the decoder runs on
// across it. Measured on the decoder alone: how loud the error gets and how long until it is below -96 dBFS.
static void blind_loss(void) {
    enum { L = 20000, GONE = 168, M = 48000 };
    static AptxDec d;
    aptx_dec_init(&d, false);
    int32_t o[8];
    for (uint32_t b = 0; b < L; b++) aptx_dec_block(&d, g_vec + (b % g_vblocks) * g_bs, o);
    int32_t worst = 0;
    uint32_t last_big = 0;
    for (uint32_t b = L + GONE; b < L + GONE + M; b++) {
        aptx_dec_block(&d, g_vec + (b % g_vblocks) * g_bs, o);
        for (unsigned i = 0; i < 8; i++) {
            int32_t e = abs(o[i] - g_ref[(size_t)b * 8u + i]);
            worst = e > worst ? e : worst;
            if (e > 128) last_big = b - L - GONE + 1u;
        }
    }
    printf("  blind loss of one 168-block packet: worst error %.1f dBFS, above -96 dBFS for %u blocks (%.0f ms at 48 kHz)\n",
           worst ? 20.0 * log10(worst / 8388608.0) : -999.0, last_big, last_big * 4.0 / 48.0);
}

// Plain aptX: no RTP header, so nothing is ever counted lost. What the sink still knows restarts the decoder muted:
// parity (a loss that is not a multiple of 8 blocks), a packet not whole blocks, an arrival gap, an L2CAP drop.
static int plain_main(void) {
    for (int r48 = 0; r48 < 2; r48++) {
        Case c = { .name = r48 ? "plain clean 48 kHz" : "plain clean 44.1 kHz", .dur_s = 30, .r48 = r48 != 0 };
        g_copied = g_pulled = 0;
        Res r = run(&c);
        int64_t off = offset_of(&r, r.n_out);
        uint32_t ex = exact_run(&r, off);
        uint32_t first = 0;
        while (first < r.n_out && (r.out[first] == INT32_MIN || r.out[first] == 0)) first++;
        int64_t muted = off >= 0 ? (int64_t)first - off : -1;
        printf("  %-22s under %u, trim max %.2f ppm, offset %lld, exact for the last %u pairs, start muted %lld pairs, "
               "copied %u pulled %u, resets %u relocks %u parity %u\n", c.name, r.under, r.ppm_max, (long long)off, ex,
               (long long)muted, g_copied, g_pulled, g_a.resets, g_a.relocks, g_a.parity);
        uint32_t settle = (16u + BT_PLAY_APTX_MUTE) * 4u + BT_PLAY_APTX_RAMP;
        CHECK(off >= 0 && ex + settle + 64u >= r.n_out - (uint32_t)off, "%s: bit-exact once the start's hunt, mute and ramp "
              "are over (%u of %u pairs)", c.name, ex, r.n_out - (uint32_t)off);
        CHECK(muted >= (int64_t)BT_PLAY_APTX_MUTE * 4 - 8, "%s: the start stays muted while the decoder converges", c.name);
        CHECK(r.under == 0 && g_a.resets == 1 && g_a.relocks == 1 && g_a.parity == 0 && r.ppm_max < 1.0 && !g_unsure_rep &&
              !g_lost_rep, "%s: one start, sync found once, no parity failure, no loss report, no underrun", c.name);
        CHECK(g_copied > g_pulled, "%s: deliveries mostly copy from the stage (%u copied, %u pulled)", c.name, g_copied, g_pulled);
        free(r.out);
    }

    // 44.1 kHz: most packets are 165 blocks, so a lost one moves the sync index and parity restarts the decoder.
    Case d44 = { .name = "plain 1 in 201, 44.1 kHz", .dur_s = 40, .r48 = false, .drop = 201 };
    Res r = run(&d44);
    printf("  %-26s lost %u packets (%u not a multiple of 8 blocks), parity %u, resets %u, relocks %u, under %u, "
           "reports %u\n", d44.name, r.lost_pkts, r.lost_odd, g_a.parity, g_a.resets, g_a.relocks, r.under, g_unsure_rep);
    CHECK(r.lost_odd > 0 && g_a.parity == r.lost_odd && g_a.resets == 1u + g_a.parity && g_a.relocks == g_a.resets &&
          !g_lost_rep && !g_unsure_rep, "%s: each loss parity can see restarts the decoder once, nothing counted lost", d44.name);
    free(r.out);

    // 48 kHz: every packet is 168 blocks, so a loss leaves the index right and the decoder runs on across it.
    Case d48 = { .name = "plain 1 in 200, 48 kHz", .dur_s = 40, .r48 = true, .drop = 200 };
    r = run(&d48);
    printf("  %-26s lost %u packets, parity %u, resets %u, under %u (loss unseen: the fill drops 14 ms each)\n", d48.name,
           r.lost_pkts, g_a.parity, g_a.resets, r.under);
    CHECK(r.lost_pkts > 0 && r.lost_odd == 0 && g_a.parity == 0 && g_a.resets == 1 && !g_unsure_rep,
          "%s: a whole-packet loss is invisible to the sink (no parity failure, no restart)", d48.name);
    free(r.out);
    blind_loss();

    // What the sink can see without RTP: each restarts the decoder once, muted, and the stream runs on.
    Case seen[] = {
        { .name = "350 ms source flush, 48 kHz", .dur_s = 20, .r48 = true, .stall_at = 700, .stall_n = 25 },
        { .name = "a packet 2 bytes short", .dur_s = 20, .r48 = true, .odd_at = 700 },
        { .name = "an L2CAP media PDU dropped", .dur_s = 20, .r48 = true, .l2drop_at = 700 },
    };
    for (unsigned i = 0; i < sizeof seen / sizeof seen[0]; i++) {
        uint32_t fe = 0;
        r = run(&seen[i]);
        fe = g_h.ms.frame_errs;
        printf("  %-30s reports %u, parity %u, resets %u, relocks %u, under %u, payload errors %u\n", seen[i].name,
               g_unsure_rep, g_a.parity, g_a.resets, g_a.relocks, r.under, fe);
        CHECK(g_unsure_rep == 1 && !g_lost_rep && g_a.parity == 0 && g_a.resets == 2 && g_a.relocks == 2 &&
              fe == (seen[i].odd_at ? 1u : 0u), "%s: one unknown loss, one muted restart, the index found again", seen[i].name);
        CHECK(seen[i].stall_n || r.under == 0, "%s: no underrun", seen[i].name);
        free(r.out);
    }
    CHECK(g_misaligned == 0 && g_reset_decode == 0, "plain: the stage write stays block aligned and no step both resets "
          "and decodes (%u, %u)", g_misaligned, g_reset_decode);
    return test_summary("bt_aptx_test (plain aptX)");
}

int main(int argc, char **argv) {
    const char *path = argc > 1 ? argv[1] : "tools/aptx_test/vectors/bench_music48.aptx_hd";
    if (!load(path)) {
        printf("FAIL: vector not found at %s\n", path);
        return 1;
    }

    // codec_dec: aptX takes it only when free, as AAC and AirPlay do.
    CHECK(codec_owner_may_claim(CODEC_OWNER_NONE, CODEC_OWNER_APTX) && codec_owner_may_claim(CODEC_OWNER_APTX, CODEC_OWNER_APTX) &&
          !codec_owner_may_claim(CODEC_OWNER_AAC, CODEC_OWNER_APTX) && !codec_owner_may_claim(CODEC_OWNER_AIRPLAY, CODEC_OWNER_APTX) &&
          !codec_owner_may_claim(CODEC_OWNER_AC3, CODEC_OWNER_APTX) && !codec_owner_may_claim(CODEC_OWNER_APTX, CODEC_OWNER_AAC) &&
          !codec_owner_may_claim(CODEC_OWNER_APTX, CODEC_OWNER_DTS) && !codec_owner_may_claim(CODEC_OWNER_NONE, CODEC_OWNER_APTX + 1),
          "codec_dec: aptX claims only a free block, and nothing takes it from aptX");
    if (!g_hd) return plain_main();

    // Clean, both rates: once past the start's mute and ramp the pull equals a straight decode exactly.
    for (int r48 = 0; r48 < 2; r48++) {
        Case c = { .name = r48 ? "clean 48 kHz" : "clean 44.1 kHz", .dur_s = 30, .r48 = r48 != 0 };
        g_copied = g_pulled = 0;
        Res r = run(&c);
        int64_t off = offset_of(&r, r.n_out);
        uint32_t ex = exact_run(&r, off);
        uint32_t first = 0;
        while (first < r.n_out && (r.out[first] == INT32_MIN || r.out[first] == 0)) first++;
        int64_t muted = off >= 0 ? (int64_t)first - off : -1;   // reference pairs the start muted
        printf("  %-16s under %u, trim max %.2f ppm, offset %lld, exact for the last %u pairs, start muted %lld pairs, "
               "copied %u pulled %u, resets %u relocks %u parity %u\n", c.name, r.under, r.ppm_max, (long long)off, ex,
               (long long)muted, g_copied, g_pulled, g_a.resets, g_a.relocks, g_a.parity);
        uint32_t settle = (16u + BT_PLAY_APTX_MUTE) * 4u + BT_PLAY_APTX_RAMP;
        CHECK(off >= 0 && ex + settle + 64u >= r.n_out - (uint32_t)off, "%s: bit-exact once the start's hunt, mute and ramp "
              "are over (%u of %u pairs)", c.name, ex, r.n_out - (uint32_t)off);
        CHECK(muted >= (int64_t)BT_PLAY_APTX_MUTE * 4 - 8, "%s: the start stays muted while the decoder converges (%lld)", c.name,
              (long long)muted);
        CHECK(r.under == 0 && g_a.resets == 1 && g_a.relocks == 1 && g_a.parity == 0 && r.ppm_max < 1.0,
              "%s: one start, sync found once, no parity failure, no underrun, trim near zero", c.name);
        CHECK(g_copied > g_pulled, "%s: deliveries mostly copy from the stage (%u copied, %u through the pull)", c.name, g_copied,
              g_pulled);
        free(r.out);
    }

    // Loss: every lost packet's blocks counted from RTP time and played as silence, the decoder kept across each (no
    // restart past the start's), and media time held (the end of the output lines up with the clean reference exactly).
    Case c0 = { .name = "clean", .dur_s = 40, .r48 = true };
    Res r0 = run(&c0);
    int64_t off0 = offset_of(&r0, r0.n_out);
    free(r0.out);
    Case cs[] = {
        { .name = "1 in 200 packets, 48 kHz", .dur_s = 40, .r48 = true, .drop = 200 },
        { .name = "3 in a row every 10 s, 48 kHz", .dur_s = 40, .r48 = true, .burst = 3 },
    };
    for (unsigned i = 0; i < sizeof cs / sizeof cs[0]; i++) {
        Res r = run(&cs[i]);
        int64_t off = offset_of(&r, r.n_out);
        printf("  %-30s lost %u packets, reported %u blocks (unsure %u), silent %u blocks, resets %u, under %u, offset %lld "
               "(clean %lld), trim max %.2f ppm\n", cs[i].name, r.lost_pkts, g_lost_rep, g_unsure_rep, g_a.lost_blocks,
               g_a.resets, r.under, (long long)off, (long long)off0, r.ppm_max);
        CHECK(r.lost_pkts > 0 && g_lost_rep == 108u * r.lost_pkts && !g_unsure_rep && g_a.lost_blocks == g_lost_rep,
              "%s: every lost block reported and played as silence", cs[i].name);
        CHECK(r.under == 0 && off >= 0 && off == off0 && r.ppm_max <= 50.0, "%s: no underrun, media time held (offset %lld)",
              cs[i].name, (long long)off);
        CHECK(g_a.resets == 1u && g_a.relocks == 1u && g_a.parity == 0, "%s: the decoder kept across every counted loss, "
              "no parity failure (resets %u)", cs[i].name, g_a.resets);
        free(r.out);
    }

    // Misalignment and corruption the sequence numbers cannot show: parity marks it within eight blocks, the decoder
    // restarts muted and finds the index again. What played between the fault and the mute is measured and bounded.
    Case bad[2] = { { .name = "a block gone mid-packet", .dur_s = 20, .r48 = true, .cut_at = 1000 },
                    { .name = "ten corrupted blocks", .dur_s = 20, .r48 = true, .flip_at = 1000 } };
    for (unsigned b = 0; b < 2; b++) {
        Res r = run(&bad[b]);
        uint32_t fault = 1000u * 108u * 4u + (b ? 40u : 50u) * 4u;   // stream sample of the first bad block
        int64_t off = offset_of(&r, (uint32_t)(fault + 20000u));
        // Played past the fault before silence: each pair either the true decode under the fade's gain (same sign,
        // no larger) or garbage, whose worst level is reported.
        uint32_t garbage = 0, loud = 0, i0 = (uint32_t)(off + fault);
        int32_t worst = 0;
        for (uint32_t i = i0; off >= 0 && i < i0 + 400u && r.out[i] != INT32_MIN && r.out[i] != 0; i++) {
            int32_t o = r.out[i], f = g_ref[(size_t)(i - off) * 2u];
            loud = i - i0 + 1u;
            if ((o > 0) == (f > 0) && abs(o) <= abs(f) + 1) continue;
            garbage++;
            worst = abs(o) > worst ? abs(o) : worst;
        }
        printf("  %-30s parity %u, resets %u, relocks %u, under %u, %u pairs past the fault before silence (the staged "
               "tail's fade), %u not the faded true decode, worst %.1f dBFS\n", bad[b].name, g_a.parity, g_a.resets,
               g_a.relocks, r.under, loud, garbage, worst ? 20.0 * log10(worst / 8388608.0) : -999.0);
        CHECK(off >= 0 && g_a.parity == 1 && g_a.resets == 2 && g_a.relocks == 2 && r.under == 0, "%s: one parity failure, one "
              "muted restart, the index found again, no underrun", bad[b].name);
        CHECK(loud <= BT_PLAY_FADE && garbage == 0, "%s: nothing but the fading true decode reaches the output (%u pairs, "
              "%u garbage)", bad[b].name, loud, garbage);
        free(r.out);
    }
    printf("  steps %u, restarts %u, a restart with a block decoded in its step %u; a delivery's pull ran at most %u steps "
           "and %u blocks\n", g_steps_all, g_resets_seen, g_reset_decode, g_pull_steps_max, g_pull_blocks_max);
    CHECK(g_resets_seen > 0 && g_reset_decode == 0, "no step both resets the decoder and decodes a block (%u of %u restarts)",
          g_reset_decode, g_resets_seen);
    CHECK(g_pull_steps_max <= 1u && g_pull_blocks_max <= BT_PLAY_APTX_BLOCKS,
          "a delivery decodes one record at most (%u steps, %u blocks)", g_pull_steps_max, g_pull_blocks_max);
    skip_test();
    CHECK(g_quiet_steps > 0 && g_quiet_max <= 2u, "a step that begins hunting or muted decodes 2 blocks at most, the "
          "one where the mute ends included (%u steps, most %u blocks)", g_quiet_steps, g_quiet_max);
    CHECK(g_ramp_firsts > 0 && g_ramp_first_max <= 3u, "a ramp record starts with a step of 3 blocks at most (%u "
          "steps, most %u blocks)", g_ramp_firsts, g_ramp_first_max);
    CHECK(g_skip_steps > 0 && g_misaligned == 0, "the stage write stays block aligned through %u steps owing a skip "
          "(%u steps left it off)", g_skip_steps, g_misaligned);
    held_tests();
    return test_summary("bt_aptx_test");
}
