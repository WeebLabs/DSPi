// Target side of m33_play_check.sh under QEMU (mps2-an505): two aptX HD (APTX_HD 1) or aptX playouts fed the same
// packets, one on the C take, copy and step, one on bt_aptx_m33.S's RAM copies. Every pull, step and state must match.
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "bt_play.h"

#ifndef APTX_HD
#define APTX_HD 1
#endif
#define BS (APTX_HD ? APTX_HD_BLOCK : APTX_BLOCK)

static int sh(int op, void *arg) {
    register int r0 __asm__("r0") = op;
    register void *r1 __asm__("r1") = arg;
    __asm__ volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
    return r0;
}

static void say(const char *s) { sh(4, (void *)s); }   // SYS_WRITE0

static void leave(uintptr_t why) {
    sh(0x18, (void *)why);
    for (;;) {
    }
}

static char *num(char *o, uint32_t v) {
    char t[12];
    int n = 0;
    do t[n++] = (char)('0' + v % 10u); while (v /= 10u);
    while (n) *o++ = t[--n];
    return o;
}

static void fail(const char *what, uint32_t it) {
    char b[96], *o = b;
    for (const char *s = "FAIL m33_play_check: "; *s;) *o++ = *s++;
    for (; *what;) *o++ = *what++;
    for (const char *s = " at step "; *s;) *o++ = *s++;
    o = num(o, it);
    *o++ = '\n';
    *o = 0;
    say(b);
    leave(0x20023);
}

#define RING 25000u
typedef struct {
    BtPlay p;
    BtAptx a;
    _Alignas(16) int32_t stg[BT_PLAY_APTX_STG][2];
    _Alignas(16) uint8_t cd[18976];
    _Alignas(16) uint8_t kern[4960];
    uint8_t ring[RING];
    uint8_t span[16 * (BT_PLAY_FRAME_MAX + 2u)];
} Inst;
static Inst g_i[2];

static float g_out[2][2][48], g_gain[2][2];

// pull_apt()'s path in C: the take and copy, else the 24-bit pull; the RAM pull's fallback too.
static int32_t pull_c(void *pp, uint32_t n, int32_t pk, uint32_t t0) {
    BtPlay *p = pp;
    BtAptx *a = p->apt;
    float *dl = a->dl, *dr = a->dr, g0 = a->g[0], g1 = a->g[1];
    int32_t rd = bt_play_take32(p, n);
    if (rd >= 0) return bt_play_copy32_f32(p, rd, n, dl, dr, g0, g1, pk);
    int32_t l[48], r[48];
    uint32_t steps = 1;
    bt_play_pull32(p, l, r, n, t0, &steps);
    for (uint32_t i = 0; i < n; i++) {
        int32_t x = (l[i] < 0 ? -(l[i] + 1) : l[i]) >> 8, y = (r[i] < 0 ? -(r[i] + 1) : r[i]) >> 8;
        if (x > pk) pk = x;
        if (y > pk) pk = y;
        dl[i] = (float)l[i] * (1.0f / 8388608.0f) * g0;
        dr[i] = (float)r[i] * (1.0f / 8388608.0f) * g1;
    }
    return pk;
}

static uint32_t g_slow_pulls, g_hot_total;
static int32_t pull_count(void *p, uint32_t n, int32_t pk, uint32_t t0) {
    g_slow_pulls++;
    return pull_c(p, n, pk, t0);
}

static void setup(Inst *s, int i) {
    unsigned nc, nt;
    const void *sc, *st;
    uint16_t po, so, hn = bt_aptx_hot_size(&po, &so);
    aptx_dec_place_sizes(APTX_HD, &nc, &nt);
    aptx_dec_place_src(APTX_HD, &sc, &st);
    if (!hn || ((nc + 3u) & ~3u) + hn > sizeof s->kern) fail("hot code missing or past the tail", 0);
    AptxDec *d = (AptxDec *)(void *)(s->cd + ((nt + 7u) & ~7u) + 8u);
    memset(s, 0, sizeof *s);
    bt_play_init(&s->p, s->span, sizeof s->span);
    bt_aptx_setup(&s->a, d, APTX_HD, s->stg, s->kern, s->cd, sc, st, s->kern + ((nc + 3u) & ~3u), i ? bt_aptx_hot_src() : NULL, hn);
    bt_aptx_pull_to(&s->a, i ? pull_count : pull_c, g_out[i][0], g_out[i][1], g_gain[i]);
    bt_play_codec_aptx(&s->p, &s->a, s->ring, RING);
    bt_play_start(&s->p, 48000, BT_PLAY_APTX_SPF, 0);
}

// Counts what the RAM step handed to C: whole steps (-1) and parity failures; the rest it did itself.
static uint32_t g_steps, g_slow_all, g_slow_fail, g_split;
static bool (*g_step)(void *);
static bool (*g_slow)(void *, int32_t);
static bool step_count(void *p) {
    g_steps++;
    g_split += (((BtPlay *)p)->swr & 255u) > 232u;
    return g_step(p);
}
static bool slow_count(void *p, int32_t k) {
    g_slow_all += k < 0;
    g_slow_fail += k >= 0;
    if (k < 0) g_split -= (((BtPlay *)p)->swr & 255u) > 232u;
    return g_slow(p, k);
}

static uint32_t g_rng = 12345u;
static uint32_t rnd(uint32_t n) {
    g_rng = g_rng * 1664525u + 1013904223u;
    return (g_rng >> 8) % n;
}

static void same(uint32_t it) {
    const BtPlay *a = &g_i[0].p, *b = &g_i[1].p;
    if (a->state != b->state || a->srd != b->srd || a->swr != b->swr || a->head != b->head || a->tail != b->tail ||
        a->used != b->used || a->frames != b->frames || a->skip != b->skip || a->cut != b->cut || a->debt != b->debt)
        fail("playout state differs", it);
    if (memcmp(&a->st, &b->st, sizeof a->st)) fail("playout statistics differ", it);
    if (memcmp(g_i[0].stg, g_i[1].stg, sizeof g_i[0].stg)) fail("stage differs", it);
    const BtAptx *x = &g_i[0].a, *y = &g_i[1].a;
    if (x->fresh != y->fresh || x->hunt != y->hunt || x->kept != y->kept || x->mute != y->mute || x->ramp != y->ramp ||
        x->rg != y->rg || x->resets != y->resets || x->parity != y->parity || x->lost_blocks != y->lost_blocks ||
        x->dec->sync != y->dec->sync)
        fail("aptX state differs", it);
}

static uint8_t g_vec[APTX_HD ? 72000 : 48000];
static uint8_t g_pay[6 * 120];

int main(void) {
    __asm volatile("ldr r0, =0xE000ED88\n\tldr r1, [r0]\n\torr r1, r1, #(0xF << 20)\n\tstr r1, [r0]\n\tdsb\n\tisb" ::: "r0", "r1", "memory");
    uintptr_t o[3] = { (uintptr_t)IN_FILE, 1, sizeof IN_FILE - 1 };
    int fi = sh(1, o);
    if (fi < 0) fail("vector missing", 0);
    uintptr_t rq[3] = { (uintptr_t)fi, (uintptr_t)g_vec, sizeof g_vec };
    if (sh(6, rq) != 0) fail("vector short", 0);
    const uint32_t vb = sizeof g_vec / BS;
    setup(&g_i[0], 0);
    setup(&g_i[1], 1);
    static const float gains[3][2] = { { 1.0f, 1.0f }, { 0.70710677f, 1.2589254f }, { 0.031622775f, 0.5f } };
    uint32_t blk = 0, slips = 0, losses = 0;
    int32_t pk[2] = { 0, 0 };
    for (uint32_t it = 0; it < 400000u; it++) {
        uint32_t op = rnd(100);
        if (op < 18 && g_i[0].p.frames < (rnd(4) ? 120u : 640u)) {   // a packet, now and then lost or slipped
            uint32_t nb = 1u + rnd(108);
            uint32_t kind = rnd(200);
            for (uint32_t b = 0; b < nb; b++) memcpy(g_pay + BS * b, g_vec + ((blk + b) % vb) * BS, BS);
            if (kind == 0) {   // half a block gone: garbage the parity must catch
                memmove(g_pay, g_pay + BS / 2u, BS * nb - BS / 2u);
                slips++;
            }
            for (int i = 0; i < 2; i++) {
                if (kind == 1) bt_play_push_aptx(&g_i[i].p, NULL, 0, (uint16_t)nb, 0);
                else if (kind == 2) bt_play_push_aptx(&g_i[i].p, NULL, 0, (uint16_t)(nb | BT_PLAY_LOST_UNSURE), 0);
                else bt_play_push_aptx(&g_i[i].p, g_pay, (uint16_t)(BS * nb), 0, 0);
            }
            losses += kind == 1 || kind == 2;
            blk += nb;
        } else if (op < 19 && rnd(5) == 0) {   // a skip owed or a trim, as the clock servo makes them
            uint32_t f = bt_play_fill_samples(&g_i[0].p), v = rnd(3) ? rnd(200) : rnd(4) ? 0u : f - rnd(f < 150u ? f + 1u : 150u);
            bool cut = rnd(4) == 0;
            for (int i = 0; i < 2; i++) {
                if (g_i[i].p.state != BT_PLAY_RUN) continue;
                g_i[i].p.skip = v;
                g_i[i].p.cut = g_i[i].p.cut || cut;
            }
        } else if (op < 60) {   // decode steps
            if (g_i[1].a.step != step_count && g_i[1].a.len[2] && g_i[1].a.done == g_i[1].a.len[0] + g_i[1].a.len[1] + g_i[1].a.len[2]) {
                g_step = g_i[1].a.step;
                g_slow = g_i[1].a.slow;
                g_i[1].a.step = step_count;
                g_i[1].a.slow = slow_count;
            }
            for (uint32_t k = rnd(4); k--;) {
                bool ra = bt_play_decode_step(&g_i[0].p), rb = bt_play_decode_step(&g_i[1].p);
                if (ra != rb) fail("decode step result differs", it);
            }
        } else {   // a delivery, as bt_audio.c's: the stream's own pull once the take says aptX
            uint32_t n = 1u + rnd(48);
            const float *g = gains[rnd(3)];
            for (int i = 0; i < 2; i++) {
                g_gain[i][0] = g[0];
                g_gain[i][1] = g[1];
                if (bt_play_take(&g_i[i].p, n) != BT_PLAY_TAKE_APTX) fail("take does not hand aptX to its pull", it);
                pk[i] = g_i[i].a.pull(&g_i[i].p, n, pk[i], 0);
                g_hot_total += i;
            }
            if (g_i[1].a.pull == pull_count && g_i[1].a.done == g_i[1].a.len[0] + g_i[1].a.len[1] + g_i[1].a.len[2])
                fail("RAM pull not in place", it);
            if (pk[0] != pk[1] || memcmp(g_out[0], g_out[1], sizeof g_out[0])) fail("pull differs", it);
            if (rnd(64) == 0) pk[0] = pk[1] = 0;
        }
        same(it);
    }
    char b[240], *q = b;
    static const char *const lab[] = { APTX_HD ? "m33_play_check: C and RAM copies identical over 400000 steps, aptX HD (pulls in RAM "
                                               : "m33_play_check: C and RAM copies identical over 400000 steps, aptX (pulls in RAM ",
                                       " of ", ", steps in RAM ", " of ", " (", " split at the stage wrap), parity failures ",
                                       ", losses ", ", slips " };
    uint32_t pulls = g_hot_total, steps_ram = g_steps - g_slow_all;
    const uint32_t v[] = { pulls - g_slow_pulls, pulls, steps_ram, g_steps, g_split, g_slow_fail, losses, slips };
    for (unsigned i = 0; i < 8; i++) {
        for (const char *t = lab[i]; *t;) *q++ = *t++;
        q = num(q, v[i]);
    }
    *q++ = ')';
    *q++ = '\n';
    *q = 0;
    say(b);
    leave(0x20026);
    return 0;
}

extern uint32_t __stack_top, __bss_start__, __bss_end__, __data_load, __data_start, __data_end;

void reset(void) {
    for (uint32_t *p = &__data_start, *s = &__data_load; p < &__data_end;) *p++ = *s++;
    for (uint32_t *p = &__bss_start__; p < &__bss_end__;) *p++ = 0;
    main();
}

void fault(void) { fail("fault", 0); }

__attribute__((section(".vectors"), used)) const void *const vec[16] = { &__stack_top, reset, fault, fault,
                                                                       fault, fault, fault };
