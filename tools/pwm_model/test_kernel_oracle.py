#!/usr/bin/env python3
"""Checks the live modulator (pico_audio_pwm_multi/pwm_mod.c) word for word, in two parts.

Low and Medium against the kernel before the 2026-12-03 speed pass, kept verbatim in
pwm_mod_prev_oracle.c: every FIFO word and every state word after every call must match. Both levels at
K = 8, 9 and 4 (the specialised paths) and at other K (the rolled path), normal, odd, tiny and maximal
TOP, both swaps, calls from 1 frame to past a whole FIFO, every FIFO start including the frames that
straddle its end, counters near 2^32, and stimuli at full scale, past the rails, at the int32 extremes,
silence, impulses and rail DC. The Low clamp bound is probed at its edges with extreme shaper states.

High (cube correction since 2026-12-03) against the reference tools/pwm_model/pwm_kernel.c, built for
each K and TOP: the same chunking, wrap positions, ring masks and swaps, then the final state. Every TOP
High accepts must idle exactly on the hold word from a zeroed state, also right after a reset mid-signal.
Built with Low paired and unpaired, plain and under UBSan. Run with /opt/homebrew/bin/python3.14.
"""
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.join(HERE, "..", "..", "firmware", "pico-extras", "src", "rp2_common", "pico_audio_pwm_multi")
ORACLE = os.path.join(HERE, "pwm_mod_prev_oracle.c")
RENAMES = ["pwm_mod_config", "pwm_mod_reset", "pwm_mod_silence_word", "pwm_mod_delay_frames",
           "pwm_mod_delay_residual_halfpulses", "pwm_mod_run"]

DRIVER = r"""
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/pwm_mod.h"

bool prev_pwm_mod_config(pwm_mod_cfg_t *cfg, pwm_level_t level, uint32_t k, uint32_t top);
void prev_pwm_mod_run(const pwm_mod_cfg_t *cfg, pwm_mod_ch_t ch[2], const int32_t *ring, uint32_t mask,
                      uint32_t frame, bool swap, uint32_t *fifo, uint32_t w, uint32_t n);

#define RF 512u
static int32_t ring[2 * RF];
static uint32_t fifo_new[PWM_FIFO_WORDS], fifo_old[PWM_FIFO_WORDS];
static pwm_mod_ch_t ch_new[2], ch_old[2];
static uint64_t rs = 0x243F6A8885A308D3ull;
static long calls, words, fails, straddles, clamped, edge_frames;

static uint32_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)(rs >> 11); }
static uint32_t rnd_below(uint32_t n) { return rnd() % n; }

static int32_t stim(int kind, uint32_t i) {
    switch (kind) {
    case 0: return (int32_t)(rnd_below(16777215u)) - 8388607;                 // full-scale noise
    case 1: return (int32_t)(rnd_below(50331648u)) - 25165824;                // up to 3x past the rails
    case 2: { static const int32_t e[] = {INT32_MIN, INT32_MAX, 8388607, -8388608, -8388607, 8388608, 0, -1};
              return e[rnd_below(8)]; }
    case 3: return 0;                                                         // silence
    case 4: return (i % 37u) == 0 ? ((rnd() & 1) ? 8388607 : -8388608) : 0;   // impulses
    case 5: return (i / 64u) & 1 ? 8388607 : -8388608;                        // rail square
    case 6: return 8388607;                                                   // rail DC
    case 7: return -8388608;
    default: return (int32_t)rnd();                                           // any int32
    }
}

static void fill_ring(void) {
    int kind = (int)rnd_below(10), kr = (int)rnd_below(10);
    for (uint32_t i = 0; i < RF; i++) {
        ring[2 * i] = stim(kind == 9 ? (int)rnd_below(9) : kind, i);
        ring[2 * i + 1] = stim(kr == 9 ? (int)rnd_below(9) : kr, i + 7u);
    }
}

// A reachable state: shaper errors in [-2^19, 2^19), prefilter history inside the clamp, the rest anything.
static void random_state(pwm_mod_ch_t *c) {
    for (int i = 0; i < 9; i++) c->hist[i] = (int32_t)rnd_below(524288u) - 262144;
    for (int i = 0; i < 4; i++) c->z[i] = rnd();
    c->i1 = rnd(); c->i2 = rnd(); c->i3 = rnd(); c->i4 = rnd();
    c->e1 = (int32_t)rnd_below(1048576u) - 524288;
    c->e2 = (int32_t)rnd_below(1048576u) - 524288;
    c->e3 = (int32_t)rnd_below(1048576u) - 524288;
}

static void call(const pwm_mod_cfg_t *cfg, uint32_t mask, uint32_t frame, bool swap, uint32_t w, uint32_t n,
                 const char *what) {
    uint32_t b = w & (PWM_FIFO_WORDS - 1u);
    for (uint32_t f = 0; f < n; f++) straddles += ((b + f * cfg->k) & (PWM_FIFO_WORDS - 1u)) > PWM_FIFO_WORDS - cfg->k;
    pwm_mod_run(cfg, ch_new, ring, mask, frame, swap, fifo_new, w, n);
    prev_pwm_mod_run(cfg, ch_old, ring, mask, frame, swap, fifo_old, w, n);
    calls++;
    words += n * cfg->k;
    for (uint32_t j = 0; j < n * cfg->k && j < PWM_FIFO_WORDS; j++) {
        uint32_t v = fifo_old[(w + j) & (PWM_FIFO_WORDS - 1u)];
        clamped += (v & 0xFFFFu) == 0 || (v & 0xFFFFu) == cfg->top || (v >> 16) == 0 || (v >> 16) == cfg->top;
    }
    int bad_fifo = memcmp(fifo_new, fifo_old, sizeof fifo_new) != 0;
    int bad_state = memcmp(ch_new, ch_old, sizeof ch_new) != 0;
    if ((bad_fifo || bad_state) && fails++ < 10) {
        uint32_t first = 0;
        while (first < PWM_FIFO_WORDS && fifo_new[first] == fifo_old[first]) first++;
        printf("FAIL %s level %u K=%u TOP=%u swap=%d frame=%u w=%u n=%u: %s%s (first word %u: %08x vs %08x)\n",
               what, cfg->level, cfg->k, cfg->top, swap, frame, w, n, bad_fifo ? "FIFO " : "", bad_state ? "state" : "",
               first, first < PWM_FIFO_WORDS ? fifo_new[first] : 0u, first < PWM_FIFO_WORDS ? fifo_old[first] : 0u);
    }
}

static void stream(const pwm_mod_cfg_t *cfg, bool swap, int ncalls) {
    uint32_t k = cfg->k, chunk = PWM_PUMP_CHUNK_WORDS_FOR_TEST / k ? PWM_PUMP_CHUNK_WORDS_FOR_TEST / k : 1u;
    uint32_t mask = (rnd() & 3) ? RF - 1u : 63u;
    uint32_t frame = (rnd() & 1) ? rnd() : 0xFFFFFFFFu - rnd_below(2000u);
    uint32_t w = (rnd() & 1) ? rnd() : 0xFFFFFFFFu - rnd_below(5000u);
    if (rnd() & 1) { memset(ch_new, 0, sizeof ch_new); }
    else { random_state(&ch_new[0]); random_state(&ch_new[1]); }
    memcpy(ch_old, ch_new, sizeof ch_new);
    for (uint32_t i = 0; i < PWM_FIFO_WORDS; i++) fifo_new[i] = fifo_old[i] = rnd();
    fill_ring();
    for (int c = 0; c < ncalls; c++) {
        uint32_t r = rnd_below(100), n;
        if (r < 40) n = 1u + rnd_below(chunk);                    // pump-sized segments
        else if (r < 55) n = chunk;                               // a full chunk
        else if (r < 70) n = 1u;
        else if (r < 90) n = 1u + rnd_below(PWM_FIFO_WORDS / k);  // up to a whole FIFO
        else n = 1u + rnd_below(2u * PWM_FIFO_WORDS / k + 3u);    // past a whole FIFO
        if (rnd_below(8) == 0) fill_ring();
        if (rnd_below(16) == 0) w = (w & ~(PWM_FIFO_WORDS - 1u)) + PWM_FIFO_WORDS - rnd_below(2u * k + 2u);
        if (rnd_below(32) == 0) { frame += rnd_below(1000); w += rnd_below(5000); }   // a resync jump
        call(cfg, mask, frame, swap, w, n, "stream");
        frame += n;
        w += n * k;
    }
}

// Low only: held values at the edges of the unclamped range, with the shaper errors at their extremes.
static void low_edges(const pwm_mod_cfg_t *cfg) {
    const int32_t half = (int32_t)((cfg->top / 2) << 20) + (1 << 14);
    const int64_t lo = 1048576, hi = ((int64_t)cfg->top + 1) * 1048576 - 2064384;
    const int64_t targets[6] = {lo - 1, lo, lo + 1, hi - 1, hi, hi + 1};
    for (int ti = 0; ti < 6; ti++) {
        // Smallest x whose held value reaches the target (monotone in x).
        int32_t a = -8388608, b = 8388607;
        while (a < b) {
            int32_t m = a + (b - a) / 2;
            int32_t x5 = m >> 5;
            int64_t v = (int64_t)half + (((int32_t)((uint32_t)cfg->c[0] * (uint32_t)x5)) >> cfg->c[5]);
            if (v < targets[ti]) a = m + 1; else b = m;
        }
        for (int e = 0; e < 16; e++) {
            for (int s = 0; s < 2; s++) {
                memset(&ch_new[s], 0, sizeof ch_new[s]);
                int32_t ext[4] = {-524288, 524287, -524288 + (int32_t)rnd_below(64), 524287 - (int32_t)rnd_below(64)};
                ch_new[s].e1 = ext[e & 3];
                ch_new[s].e2 = ext[(e >> 2) & 3];
                ch_new[s].e3 = ext[rnd_below(4)];
            }
            memcpy(ch_old, ch_new, sizeof ch_new);
            for (uint32_t f = 0; f < RF; f++) ring[2 * f] = ring[2 * f + 1] = a + (int32_t)(f % 3u) - 1;
            for (int sw = 0; sw < 2; sw++) {
                call(cfg, RF - 1u, rnd(), sw, rnd(), 1u + rnd_below(4), "low-edge");
                edge_frames++;
            }
        }
    }
}

int main(void) {
    // level, K, TOP: the 307.2 MHz splits, then odd, tiny and maximal TOP, then K for the rolled loop.
    static const uint32_t specs[][2] = {
        {8, 400}, {9, 387}, {4, 400}, {8, 387}, {9, 400}, {4, 401}, {8, 900}, {4, 16}, {9, 17}, {8, 500}, {8, 625},
        {8, 2}, {8, 3}, {9, 5}, {4, 7}, {8, 1024}, {4, 1024}, {9, 1023},
        {1, 400}, {2, 300}, {3, 500}, {5, 640}, {6, 500}, {7, 400}, {10, 500}, {11, 33}, {12, 300}, {16, 200},
        {16, 1024}, {13, 2}};
    long configs = 0;
    for (uint32_t i = 0; i < sizeof specs / sizeof specs[0]; i++) {
        for (int lv = 0; lv < 2; lv++) {   // High: see HIGH_DRIVER
            pwm_mod_cfg_t a, b;
            memset(&a, 0, sizeof a);
            memset(&b, 0, sizeof b);
            bool oa = pwm_mod_config(&a, (pwm_level_t)lv, specs[i][0], specs[i][1]);
            bool ob = prev_pwm_mod_config(&b, (pwm_level_t)lv, specs[i][0], specs[i][1]);
            if (oa != ob || (oa && memcmp(&a, &b, sizeof a))) {
                printf("FAIL config level %d K=%u TOP=%u differs\n", lv, specs[i][0], specs[i][1]);
                fails++;
                continue;
            }
            if (!oa) continue;
            configs++;
            bool main_k = specs[i][0] == 8 || specs[i][0] == 9 || specs[i][0] == 4;
            for (int sw = 0; sw < 2; sw++)
                for (int rep = 0; rep < (main_k ? 6 : 2); rep++) stream(&a, sw, main_k ? 400 : 150);
            if (lv == PWM_LEVEL_LOW) low_edges(&a);
        }
    }
    // High from a zeroed state, and from a reset after a tone, must play the hold word exactly.
    long idle_tops = 0;
    for (uint32_t top = PWM_MOD_HIGH_TOP_MIN; top <= PWM_MOD_HIGH_TOP_MAX; top++) {
        pwm_mod_cfg_t a;
        if (!pwm_mod_config(&a, PWM_LEVEL_HIGH, 8, top)) { printf("FAIL High refused TOP %u\n", top); fails++; continue; }
        uint32_t hold = pwm_mod_silence_word(top);
        for (int pass = 0; pass < 2; pass++) {
            memset(ch_new, 0, sizeof ch_new);
            if (pass) {
                for (uint32_t f = 0; f < RF; f++) ring[2 * f] = ring[2 * f + 1] = stim(0, f);
                pwm_mod_run(&a, ch_new, ring, RF - 1u, 0, false, fifo_new, 0, 40);
                memset(ch_new, 0, sizeof ch_new);
            }
            memset(ring, 0, sizeof ring);
            pwm_mod_run(&a, ch_new, ring, RF - 1u, 100, (top & 1) != 0, fifo_new, 3, 50);
            for (uint32_t j = 0; j < 50u * 8u; j++)
                if (fifo_new[(3u + j) & (PWM_FIFO_WORDS - 1u)] != hold && fails++ < 10)
                    printf("FAIL High idle TOP=%u pass %d word %u: %08x, hold %08x\n", top, pass, j,
                           fifo_new[(3u + j) & (PWM_FIFO_WORDS - 1u)], hold);
        }
        idle_tops++;
    }
    printf("Low/Medium vs oracle: %ld configs, %ld calls, %ld words, %ld straddling frames, %ld rail words, "
           "%ld Low edge frames; High idle exact at %ld TOPs: %ld mismatches\n", configs, calls, words, straddles,
           clamped, edge_frames, idle_tops, fails);
    return fails ? 1 : 0;
}
"""

HIGH_DRIVER = r"""
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/pwm_mod.h"

void pwm_coeffs(double mod, int32_t *c);
void pwm_block(pwm_mod_ch_t *l, pwm_mod_ch_t *r, const int32_t *c, const int32_t *in_l, const int32_t *in_r,
               uint32_t n, uint32_t *words);

#define NF 6000u
#define RF 512u
static int32_t in_l[NF], in_r[NF], ring[2 * RF];
static uint32_t ref[NF * PWM_K], fifo[PWM_FIFO_WORDS];
static pwm_mod_ch_t ch_ref[2], ch_fw[2];
static uint64_t rs = 0x9E3779B97F4A7C15ull;
static long words, fails, straddles;

static uint32_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)(rs >> 11); }

static int32_t stim(int kind, uint32_t i) {
    switch (kind) {
    case 0: return (int32_t)(rnd() % 16777215u) - 8388607;
    case 1: return (int32_t)(rnd() % 50331648u) - 25165824;
    case 2: { static const int32_t e[] = {INT32_MIN, INT32_MAX, 8388607, -8388608, 0, -1}; return e[rnd() % 6]; }
    case 3: return 0;
    case 4: return (i % 37u) == 0 ? 8388607 : 0;
    case 5: return (i / 64u) & 1 ? 8388607 : -8388608;
    case 6: return (i & 1) ? 8388607 : -8388608;
    default: return (int32_t)rnd();
    }
}

// The reference keeps the raw q, so clamp it as the firmware or the pin does.
static uint32_t clamp_word(uint32_t w, bool swap) {
    int32_t a = (int16_t)(w & 0xFFFFu), b = (int16_t)(w >> 16);
    a = a < 0 ? 0 : a > PWM_TOP ? PWM_TOP : a;
    b = b < 0 ? 0 : b > PWM_TOP ? PWM_TOP : b;
    return swap ? (uint32_t)b | ((uint32_t)a << 16) : (uint32_t)a | ((uint32_t)b << 16);
}

int main(void) {
    pwm_mod_cfg_t cfg;
    if (!pwm_mod_config(&cfg, PWM_LEVEL_HIGH, PWM_K, PWM_TOP)) { printf("FAIL config refused\n"); return 1; }
    int32_t c[6];
    pwm_coeffs(PWM_MOD_DEPTH, c);
    if (memcmp(c, cfg.c, sizeof c)) { printf("FAIL taps differ from the reference\n"); return 1; }
    for (int run = 0; run < 12; run++) {
        int kl = (int)(rnd() % 9), kr = (int)(rnd() % 9);
        for (uint32_t i = 0; i < NF; i++) {
            in_l[i] = stim(kl == 8 ? (int)(rnd() % 8) : kl, i);
            in_r[i] = stim(kr == 8 ? (int)(rnd() % 8) : kr, i + 5u);
            if (run == 0 && i >= NF / 2) in_l[i] = in_r[i] = 0;   // audio, then silence
        }
        memset(ch_ref, 0, sizeof ch_ref);
        memset(ch_fw, 0, sizeof ch_fw);
        pwm_block(&ch_ref[0], &ch_ref[1], c, in_l, in_r, NF, ref);
        bool swap = run & 1;
        uint32_t mask = (run & 2) ? 63u : RF - 1u, chunk = PWM_PUMP_CHUNK_WORDS_FOR_TEST / PWM_K;
        uint32_t frame = 0xFFFFFFFFu - rnd() % 3000u, w = (run & 4) ? rnd() : 0xFFFFFFFFu - rnd() % 5000u;
        for (uint32_t pos = 0; pos < NF;) {
            uint32_t r = rnd() % 100, n;
            if (r < 50) n = 1u + rnd() % (chunk ? chunk : 1u);
            else if (r < 70) n = 1u;
            else n = 1u + rnd() % (PWM_FIFO_WORDS / PWM_K);
            if (n > mask + 1u) n = mask + 1u;
            if (n > NF - pos) n = NF - pos;
            if (rnd() % 8 == 0) w = (w & ~(PWM_FIFO_WORDS - 1u)) + PWM_FIFO_WORDS - rnd() % (2u * PWM_K + 2u);
            for (uint32_t f = 0; f < n; f++) {
                uint32_t i = 2u * ((frame + f) & mask);
                ring[i] = in_l[pos + f];
                ring[i + 1u] = in_r[pos + f];
                straddles += ((w + f * PWM_K) & (PWM_FIFO_WORDS - 1u)) > PWM_FIFO_WORDS - PWM_K;
            }
            pwm_mod_run(&cfg, ch_fw, ring, mask, frame, swap, fifo, w, n);
            for (uint32_t j = 0; j < n * PWM_K && j < PWM_FIFO_WORDS; j++) {
                uint32_t want = clamp_word(ref[pos * PWM_K + j], swap), got = fifo[(w + j) & (PWM_FIFO_WORDS - 1u)];
                got = clamp_word(got, false);   // a compare value past TOP plays the same fully high pulse
                if (got != want && fails++ < 10)
                    printf("FAIL K=%u TOP=%u run %d word %u: %08x, reference %08x\n", PWM_K, PWM_TOP, run,
                           pos * PWM_K + j, got, want);
            }
            words += n * PWM_K;
            pos += n;
            frame += n;
            w += n * PWM_K;
        }
        if (memcmp(ch_fw, ch_ref, sizeof ch_fw) && fails++ < 10)
            printf("FAIL K=%u TOP=%u run %d: final state differs from the reference\n", PWM_K, PWM_TOP, run);
    }
    printf("K=%-2u TOP=%-4u %ld words, %ld straddling frames, %ld mismatches\n", PWM_K, PWM_TOP, words, straddles,
           fails);
    return fails ? 1 : 0;
}
"""
# High configurations: the 307.2 MHz splits, the other sys clocks, odd and edge TOP, and the rolled K.
HIGH_SPECS = [(8, 400), (9, 387), (4, 400), (8, 387), (9, 400), (4, 401), (8, 500), (8, 625), (4, 625), (6, 907),
              (8, 1000), (8, 511), (9, 511), (8, 512), (4, 513), (9, 999), (4, 16), (9, 17), (1, 400), (2, 300), (3, 500), (5, 640), (7, 400), (10, 500), (11, 33),
              (12, 300), (16, 200)]


def build_and_run(tmp, name, flags):
    drv = os.path.join(tmp, "driver.c")
    with open(drv, "w") as f:
        f.write(DRIVER)
    inc = ["-I", os.path.join(LIB, "include")]
    # The pump's chunk on the larger of the two platforms, so the "full chunk" calls cover both.
    common = ["cc", "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", "-DPWM_PUMP_CHUNK_WORDS_FOR_TEST=108u", *flags]
    objs = []
    for src, extra in ((os.path.join(LIB, "pwm_mod.c"), []),
                       (ORACLE, [f"-D{n}=prev_{n}" for n in RENAMES]),
                       (drv, [])):
        obj = os.path.join(tmp, f"{name}_{len(objs)}.o")
        subprocess.check_call([*common, *inc, *extra, "-c", src, "-o", obj])
        objs.append(obj)
    exe = os.path.join(tmp, name)
    subprocess.check_call([*common, *objs, "-o", exe])
    r = subprocess.run([exe], capture_output=True, text=True)
    print(f"{name:<22} {r.stdout.strip()}")
    if r.stderr.strip():
        print(r.stderr.strip())
    return r.returncode == 0


def high_vs_reference(tmp, name, mul32, flags):
    """Firmware High against the reference kernel, one build per K and TOP. mul32: RP2350 arithmetic."""
    flags = [*flags, f"-DPWM_MOD_HIGH_MUL32={mul32}", f"-DPWM_MUL32={mul32}"]
    drv = os.path.join(tmp, "high_driver.c")
    with open(drv, "w") as f:
        f.write(HIGH_DRIVER)
    inc = ["-I", os.path.join(LIB, "include")]
    common = ["cc", "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", "-DPWM_PUMP_CHUNK_WORDS_FOR_TEST=108u", *flags]
    fw_obj = os.path.join(tmp, f"{name}_hfw.o")
    subprocess.check_call([*common, *inc, "-c", os.path.join(LIB, "pwm_mod.c"), "-o", fw_obj])
    ok, total = True, [0]
    for k, top in HIGH_SPECS:
        kt = [f"-DPWM_K={k}", f"-DPWM_TOP={top}"]
        ref_obj = os.path.join(tmp, f"{name}_ref_{k}_{top}.o")
        # The reference is the prototype as the model builds it: -fwrapv, High options.
        subprocess.check_call(["cc", "-std=gnu11", "-O2", "-fwrapv", "-w", *flags, *kt, "-DPWM_INTERP=3",
                               "-DPWM_CORRECT=1", "-DPWM_ORDER=3", "-Dpwm_ch_t=pwm_mod_ch_t_ref", "-c",
                               os.path.join(HERE, "pwm_kernel.c"), "-o", ref_obj])
        drv_obj = os.path.join(tmp, f"{name}_hdrv_{k}_{top}.o")
        subprocess.check_call([*common, *inc, *kt, "-c", drv, "-o", drv_obj])
        exe = os.path.join(tmp, f"{name}_high_{k}_{top}")
        subprocess.check_call([*common, fw_obj, ref_obj, drv_obj, "-o", exe])
        r = subprocess.run([exe], capture_output=True, text=True)
        ok &= r.returncode == 0
        total[0] += int(r.stdout.split()[2]) if r.returncode == 0 else 0
        if r.returncode or r.stderr.strip():
            print(f"{name:<22} {r.stdout.strip()} {r.stderr.strip()}")
    print(f"{name:<22} High vs reference, {len(HIGH_SPECS)} K/TOP builds, {total[0]} words: {'PASS' if ok else 'FAIL'}")
    return ok


def low_bound_check():
    """The Low fast-path range, for every TOP: sound (q stays in 0..TOP for any shaper state) and tight
    (one count further out, some state leaves it; the lower edge is one count inside the exact limit, so
    that it encodes as an immediate). Held value v plus 2^14 against errors E in 0..2^20-1."""
    lo = 1048576
    q = lambda v, e1, e2: (v + 2 * e1 - (e1 >> 5) - e2) >> 20
    emax = (1 << 20) - 1
    for top in range(2, 1025):
        hi = (top + 1) * 1048576 - 2064384
        assert hi == lo + ((top + 1) * 1048576 - 3112960)   # LOW_LO + LOW_SPAN(top) in pwm_mod.c
        if not (q(lo, 0, emax) >= 0 and q(hi, emax, 0) <= top and q(lo - 1, 0, emax) >= 0 and
                q(lo - 2, 0, emax) < 0 and q(hi + 1, emax, 0) > top):
            print(f"FAIL Low clamp bound at TOP={top}")
            return False
    print("Low clamp bound: sound and tight for TOP 2..1024")
    return True


def main():
    ub = ["-fsanitize=undefined", "-fno-sanitize-recover=all"]
    rp2350 = ["-DPWM_MOD_LOW_PAIRED=1", "-DPWM_MOD_HIGH_MUL32=1"]
    rp2040 = ["-DPWM_MOD_LOW_PAIRED=0", "-DPWM_MOD_HIGH_MUL32=0"]
    variants = [("rp2350", rp2350), ("rp2040", rp2040), ("rp2350_ubsan", [*rp2350, *ub]),
                ("rp2040_ubsan", [*rp2040, *ub])]
    ok = low_bound_check()
    with tempfile.TemporaryDirectory(prefix="pwm_oracle_") as tmp:
        for name, flags in variants:
            ok &= build_and_run(tmp, name, flags)
        for name, mul32, flags in (("rp2350_high", 1, []), ("rp2040_high", 0, []),
                                   ("rp2350_high_ubsan", 1, ub), ("rp2040_high_ubsan", 0, ub)):
            ok &= high_vs_reference(tmp, name, mul32, flags)
    print("ALL PASS" if ok else "FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
