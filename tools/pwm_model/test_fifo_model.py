#!/usr/bin/env python3
"""Host test of pwm_fifo_math.h: simulates the time-boxed pump (every slot, a continuous DMA clock,
the pass budget, the minimum gap, per-segment play samples and the behind path) and checks every
FIFO invariant, including that no write lands on a word DMA had already fetched.
Run with /opt/homebrew/bin/python3.14; exits non-zero on failure.
"""

import os
import re
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
LIB = os.path.join(REPO, "firmware", "pico-extras", "src", "rp2_common", "pico_audio_pwm_multi")

HARNESS = r"""
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/pwm_fifo_math.h"

// Costs are sys cycles at 307.2 MHz (see COSTS below), scaled by COST_MARGIN_PCT.
#define SYS_HZ 307200000ull
#define MAXI 4
#define CYC(x) ((uint64_t)(x) * COST_MARGIN_PCT / 100u)

typedef struct { uint64_t abs; int kind; } tag_t;   // kind 0 hold, 1 pulse, 2 ramp word

typedef struct {
    tag_t fifo[PWM_FIFO_WORDS];
    pwm_fifo_state_t s;
    pwm_fifo_offset_t off;
    int run;                // 0 ramp up, 1 run
    long ramp_left;
    int flash_hold;
    uint64_t last_T;        // DMA position at the previous sample
    uint64_t cover;         // positions below this are hold or fresh
    int settled;            // one service completed: later jumps mean the pump fell behind
} inst_t;

static inst_t I[MAXI];
static uint32_t K;
static uint64_t pulse_hz, t, T0, Tplayed, us_phase;
static uint64_t rng = 0x9E3779B97F4A7C15ull;
static unsigned rr;

static long fails, passes, cut_passes, frames_written, jumps, flashes, level_changes, stale_stall;
static uint64_t busy_cyc, total_cyc, max_pass_cyc, max_seg_cyc, min_gap_us = ~0ull;
static int64_t min_live_slack = 1 << 30, min_ahead = 1 << 30, max_seg_words;

static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)(rng >> 16); }
static int64_t rnd_range(int64_t lo, int64_t hi) { return lo + (int64_t)(rnd() % (uint32_t)(hi - lo + 1)); }

#define FAIL(...) do { if (fails++ < 20) { printf("FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

static uint64_t near64(uint64_t ref, uint32_t v) { return ref + (int64_t)(int32_t)(v - (uint32_t)ref); }
static uint64_t Tat(uint64_t c) { return T0 + c * pulse_hz / SYS_HZ; }      // words fetched by cycle c
static uint64_t us_at(uint64_t c) { return (c * 1000000ull + us_phase) / SYS_HZ; }
static uint64_t cyc_of_us(uint64_t u) { return (u * SYS_HZ - us_phase + 999999ull) / 1000000ull; }

// Plays (DMA fetches) every word up to cycle c, checking each slot's content.
static void play_to(uint64_t c, int n) {
    uint64_t Tn = Tat(c);
    for (uint64_t x = Tplayed; x < Tn; x++) {
        for (int i = 0; i < n; i++) {
            tag_t *g = &I[i].fifo[x & PWM_FIFO_MASK];
            if (g->kind == 0 || g->abs == x) continue;
            if (x >= I[i].cover) stale_stall++;
            else FAIL("slot %d played a stale word at %llu", i, (unsigned long long)x);
        }
    }
    if (Tn > Tplayed) Tplayed = Tn;
}

static int N;

// A write at cycle c must land on a word not yet fetched and within one FIFO of play.
static void put(inst_t *in, uint64_t ref, uint32_t word, int kind, uint64_t c) {
    play_to(c, N);
    uint64_t x = near64(ref, word);
    if (x < Tplayed) FAIL("kind %d write on fetched word %llu (fetched through %llu)", kind,
                          (unsigned long long)x, (unsigned long long)Tplayed);
    if (x - Tplayed >= PWM_FIFO_WORDS) FAIL("write more than one FIFO ahead: %llu", (unsigned long long)(x - Tplayed));
    if (kind && (int64_t)(x - Tplayed) < min_live_slack) min_live_slack = (int64_t)(x - Tplayed);
    tag_t g = {x, kind};
    in->fifo[x & PWM_FIFO_MASK] = g;
}

// pump_sample: firmware unwrap (delta in the FIFO plus a time-based lap estimate with jitter).
static uint64_t sample(inst_t *in) {
    uint64_t Tn = Tat(t), tru = Tn - in->last_T;
    uint32_t delta = ((uint32_t)Tn - (uint32_t)in->last_T) & PWM_FIFO_MASK;
    int64_t expected = (int64_t)tru + rnd_range(-100, 100);
    if (expected < 0) expected = 0;
    uint32_t w = expected < (int64_t)(PWM_FIFO_WORDS / 2) ? delta : pwm_fifo_lap_words(delta, (uint64_t)expected);
    if (w != tru) FAIL("unwrap: got %u, true %llu", w, (unsigned long long)tru);
    pwm_fifo_play_advance(&in->s.play, w, K, pwm_fifo_kinv(K));
    if (in->s.play.words != (uint32_t)Tn || in->s.play.frames != (uint32_t)(Tn / K) || in->s.play.rem != (uint32_t)(Tn % K))
        FAIL("play tracker diverged from truth");
    in->last_T = Tn;
    return Tn;
}

static void seg_done(uint64_t t0, uint64_t Ts) {
    if (t - t0 > max_seg_cyc) max_seg_cyc = t - t0;
    if ((int64_t)(Tat(t) - Ts) > max_seg_words) max_seg_words = (int64_t)(Tat(t) - Ts);
    if ((t - t0) * 1000000ull > (uint64_t)PWM_PUMP_SEG_MAX_US * SYS_HZ)
        FAIL("segment of %llu cycles is longer than PWM_PUMP_SEG_MAX_US", (unsigned long long)(t - t0));
}

static void gap_fill(inst_t *in, uint64_t Ts, uint32_t word, uint32_t count, uint64_t *c) {
    for (uint32_t i = 0; i < count; i++) { *c += CYC(COST_FILL); put(in, Ts, word + i, 0, *c); }
}

static void maintain(inst_t *in) {
    uint64_t t0 = t, Ts = sample(in);
    pwm_fifo_plan_t p;
    pwm_fifo_plan_erase(&in->s, &p);
    uint64_t c = t0 + CYC(COST_SAMPLE);
    gap_fill(in, Ts, p.erase_word, p.erase_count, &c);
    if (near64(Ts, in->s.erased_word) != Ts + PWM_FIFO_WORDS) FAIL("hold stamping not one FIFO ahead");
    in->cover = Ts + PWM_FIFO_WORDS;
    t = c;
    seg_done(t0, Ts);
    t += CYC(COST_INST);
}

static void check_ahead(inst_t *in, uint64_t Ts) {
    int64_t a = (int64_t)(near64(Ts, in->s.wr_word) - Ts);
    if (!in->s.resync && a < min_ahead) min_ahead = a;
}

// One ramp segment; returns 1 once the slot switched to run.
static int ramp_seg(inst_t *in) {
    uint64_t t0 = t, Ts = sample(in);
    check_ahead(in, Ts);
    pwm_fifo_plan_t q;
    pwm_fifo_plan_words(&in->s, &q);
    jumps += q.jumped && in->settled;
    uint64_t c = t0 + CYC(COST_SAMPLE);
    gap_fill(in, Ts, q.gap_word, q.gap_count, &c);
    uint32_t w = q.word, written = 0;
    int sw = 0;
    for (uint32_t count = q.nwords; count; count--, w++) {
        if (in->ramp_left == 0) { sw = 1; break; }
        in->ramp_left--;
        written++;
    }
    c += CYC((uint64_t)written * COST_RAMP);
    for (uint32_t i = 0; i < written; i++) put(in, Ts, q.word + i, 2, c);
    in->s.wr_word = w;
    if (sw) {
        in->s.erased_word = w;
        pwm_fifo_state_set_n(&in->s, in->off.n);
        in->run = 1;
    }
    t = c;
    seg_done(t0, Ts);
    return sw;
}

// pump_service: segments until the lead is reached (1) or the budget runs out (0).
static int service(inst_t *in, uint64_t start_us) {
    if (!in->run) {
        if (us_at(t) - start_us >= PWM_PUMP_BUDGET_US) return 0;
        if (!ramp_seg(in)) { in->settled = 1; return 1; }
    }
    for (;;) {
        if (us_at(t) - start_us >= PWM_PUMP_BUDGET_US) return 0;
        uint64_t t0 = t, Ts = sample(in);
        check_ahead(in, Ts);
        pwm_fifo_plan_t p;
        pwm_fifo_plan_chunk(&in->s, &p, pwm_fifo_chunk_frames(K));
        jumps += p.jumped && in->settled;
        uint64_t c = t0 + CYC(COST_SAMPLE);
        gap_fill(in, Ts, p.gap_word, p.gap_count, &c);
        if (!p.nframes) {
            int64_t a = (int64_t)(near64(Ts, in->s.wr_word) - Ts);
            if (a > (int64_t)(PWM_PUMP_LEAD_WORDS + K - 1)) FAIL("frontier beyond the lead: %lld", (long long)a);
            if (a <= (int64_t)(PWM_PUMP_LEAD_WORDS - K)) FAIL("lead not held: %lld", (long long)a);
            t = c;
            seg_done(t0, Ts);
            in->settled = 1;
            return 1;
        }
        c += CYC(COST_CALL + (uint64_t)p.nframes * (COST_FRAME + K * COST_PULSE));
        uint32_t lead = pwm_fifo_reader_lead_frames(K, in->off.n, in->off.d);
        uint64_t play_frame = Ts / K;
        for (uint32_t f = 0; f < p.nframes; f++) {
            uint64_t tf = near64(play_frame, p.frame + f);
            if (tf + in->off.d >= play_frame + lead) FAIL("ring read past the reader bound");
            for (uint32_t j = 0; j < K; j++) {
                uint32_t wj = p.word + f * K + j;
                if (near64(Ts, wj) != tf * K + j - in->off.n) FAIL("index lock broken at frame %llu", (unsigned long long)tf);
                put(in, Ts, wj, 1, c);
            }
            frames_written++;
        }
        t = c;
        seg_done(t0, Ts);
    }
}

static void run_scenario(uint64_t t0w, long npass, int with_ramp, int stress) {
    memset(I, 0, sizeof I);
    T0 = t0w;
    Tplayed = T0;
    t = 0;
    us_phase = rnd() % 1000000u;
    rr = 0;
    for (int i = 0; i < N; i++) {
        inst_t *in = &I[i];
        in->settled = 0;
        in->off = pwm_fifo_offset(PWM_LEVEL_HIGH, K);
        for (uint32_t w = 0; w < PWM_FIFO_WORDS; w++) { tag_t z = {T0 + w, 0}; in->fifo[(T0 + w) & PWM_FIFO_MASK] = z; }
        pwm_fifo_play_t p0 = {(uint32_t)T0, (uint32_t)(T0 / K), (uint32_t)(T0 % K)};
        pwm_fifo_state_anchor(&in->s, p0, K, in->off.n);
        in->last_T = T0;
        in->cover = T0 + PWM_FIFO_WORDS;
        in->run = !with_ramp;
        in->ramp_left = with_ramp ? 2000 + 500 * i : 0;
    }
    uint64_t target = us_at(0) + PWM_PUMP_PERIOD_US, end_us = 0;
    for (long it = 0; it < npass; it++) {
        if (stress && rnd() % 4000 == 0) {
            // Flash: FIFOs become hold words, Core 1 parked 15k-20k words, then the consumed re-anchor.
            for (int i = 0; i < N; i++) {
                for (uint32_t w = 0; w < PWM_FIFO_WORDS; w++) { tag_t z = {0, 0}; I[i].fifo[w] = z; }
                I[i].cover = ~0ull;
            }
            t += (uint64_t)rnd_range(15000, 20000) * SYS_HZ / pulse_hz;
            play_to(t, N);
            for (int i = 0; i < N; i++) {
                uint64_t Tn = Tat(t);
                pwm_fifo_play_t pl = {(uint32_t)Tn, (uint32_t)(Tn / K), (uint32_t)(Tn % K)};
                I[i].s.play = pl;
                I[i].last_T = Tn;
                pwm_fifo_state_set_n(&I[i].s, I[i].off.n);
            }
            flashes++;
        }
        if (stress && rnd() % 300 == 0) {
            inst_t *in = &I[rnd() % N];
            if (in->run) {
                in->off = pwm_fifo_offset((pwm_level_t)(rnd() % 3), K);
                pwm_fifo_state_set_n(&in->s, in->off.n);
                level_changes++;
            }
        }
        // Start latency on top of the alarm: higher-priority work, and rare long stalls.
        uint64_t lat_us;
        uint32_t r = rnd() % 1000;
        if (!stress || r < 900) lat_us = rnd_range(0, 5);
        else if (r < 997) lat_us = rnd_range(5, 500);
        else lat_us = rnd_range(500, 75000);
        uint64_t ts = cyc_of_us(target);
        if (ts < t) ts = t;
        t = ts + lat_us * SYS_HZ / 1000000u;
        if (it && us_at(t) - end_us < min_gap_us) min_gap_us = us_at(t) - end_us;
        if (it && us_at(t) - end_us < PWM_PUMP_MIN_GAP_US) FAIL("thread-mode gap below PWM_PUMP_MIN_GAP_US");

        uint64_t pass_t0 = t, start_us = us_at(t);
        t += CYC(COST_IRQ);
        for (int i = 0; i < N; i++) maintain(&I[i]);
        unsigned i = rr < (unsigned)N ? rr : 0u;
        for (int j = 0; j < N; j++, i = (i + 1u < (unsigned)N) ? i + 1u : 0u) {
            if (!service(&I[i], start_us)) { rr = i; cut_passes++; break; }
        }
        t += CYC(COST_IRQ);
        passes++;
        busy_cyc += t - pass_t0;
        if (t - pass_t0 > max_pass_cyc) max_pass_cyc = t - pass_t0;
        if ((t - pass_t0) * 1000000ull > (uint64_t)(PWM_PUMP_BUDGET_US + PWM_PUMP_SEG_MAX_US + 5u) * SYS_HZ)
            FAIL("pass of %llu cycles overran the time box", (unsigned long long)(t - pass_t0));
        end_us = us_at(t);
        target += PWM_PUMP_PERIOD_US;
        if ((int64_t)(target - end_us) < (int64_t)PWM_PUMP_MIN_GAP_US) target = end_us + PWM_PUMP_MIN_GAP_US;
    }
    total_cyc += t;
}

int main(int argc, char **argv) {
    if (argc < 3) return 2;
    N = N_INST;
    K = (uint32_t)atoi(argv[1]);
    int stress = atoi(argv[2]);
    pulse_hz = K == 9 ? 396900u : 384000u;
    long np = stress ? 150000 : 40000;
    if (stress) {
        run_scenario(0, np, 1, 1);                                     // from ring reset, with ramp
        run_scenario((1ull << 32) - 4000000ull, np, 0, 1);             // crosses the 2^32 word wrap
        run_scenario(((1ull << 32) - 300000ull) * K, np, 1, 1);        // crosses the 2^32 frame wrap
    } else {
        run_scenario(0, np, 1, 0);
    }
    printf("k=%u %s: passes=%ld cut=%ld frames=%ld jumps=%ld flashes=%ld level_changes=%ld\n", K,
           stress ? "stress" : "clean ", passes, cut_passes, frames_written, jumps, flashes, level_changes);
    printf("  longest pass %.1f us, longest segment %.1f us (%lld words), min thread gap %llu us, pump share %.1f %%\n",
           max_pass_cyc * 1e6 / SYS_HZ, max_seg_cyc * 1e6 / SYS_HZ, (long long)max_seg_words,
           (unsigned long long)min_gap_us, 100.0 * busy_cyc / (double)total_cyc);
    printf("  min live write slack %lld words, min frontier ahead at a sample %lld words (guard %u)\n",
           (long long)min_live_slack, (long long)min_ahead, (unsigned)PWM_PUMP_GUARD_WORDS);
    printf("  stale words played after a stall outran the hold stamping: %ld\n", stale_stall);
    printf("RESULT jumps=%ld fails=%ld\n", jumps, fails);
    return fails ? 1 : 0;
}
"""

# Pump costs per platform in sys cycles at 307.2 MHz, High, per slot. frame/pulse/call: run_high's
# per-frame, per-pulse and per-call paths, from qemu instruction counts of the compiled kernel times 1.2
# (M33) or 1.4 (M0+) cycles per instruction. sample: play sample and plan before a segment's first write;
# inst: rest of a slot's per-pass cost. Estimates; pwm_output_plan.md "Core 1 load" has the derivation.
# A row with "over" scales the kernel costs so a full chunk at each rate takes 95 % of
# PWM_PUMP_SEG_MAX_US: the most the segment bound allows, which overloads the pass with in-bound segments.
COSTS = {
    "rp2040": dict(n_inst=2, frame=280, pulse=157, call=460, fill=8, ramp=14, sample=200, inst=800, irq=150,
                   margin_pct=110),
    "rp2350": dict(n_inst=4, frame=190, pulse=67, call=250, fill=6, ramp=10, sample=200, inst=600, irq=150,
                   margin_pct=110),
    "rp2350x2": dict(n_inst=2, frame=190, pulse=67, call=250, fill=6, ramp=10, sample=200, inst=600, irq=150,
                     margin_pct=110),
    "rp2040over": dict(n_inst=2, frame=280, pulse=157, call=460, fill=8, ramp=14, sample=200, inst=800, irq=150,
                       margin_pct=110, over=True),
    "rp2350over": dict(n_inst=4, frame=190, pulse=67, call=250, fill=6, ramp=10, sample=200, inst=600, irq=150,
                       margin_pct=110, over=True),
}
SCALED = ("frame", "pulse", "call")
RATES = {44100: 9, 48000: 8, 96000: 4}
SYS_HZ = 307.2e6


HEADER_NAMES = ("PWM_PUMP_PERIOD_US", "PWM_PUMP_BUDGET_US", "PWM_PUMP_MIN_GAP_US", "PWM_PUMP_LEAD_WORDS",
                "PWM_PUMP_CHUNK_WORDS", "PWM_PUMP_SEG_MAX_US", "PWM_PULSE_HZ_MAX", "PWM_PUMP_GUARD_WORDS")


def rp2350(plat):
    return plat.startswith("rp2350")


def header_consts(tmp, is_rp2350):
    """The pump constants as the header resolves them for one platform."""
    src = os.path.join(tmp, "consts.c")
    with open(src, "w") as f:
        f.write('#include <stdio.h>\n#include "pico/pwm_fifo_math.h"\nint main(void) {\n')
        for n in HEADER_NAMES:
            f.write(f'    printf("{n} %u\\n", (unsigned){n});\n')
        f.write("    return 0;\n}\n")
    exe = os.path.join(tmp, "consts")
    subprocess.check_call(["cc", "-std=c11", f"-DPICO_RP2350={int(is_rp2350)}", "-I", os.path.join(LIB, "include"),
                           src, "-o", exe])
    out = subprocess.run([exe], capture_output=True, text=True).stdout
    c = {n: int(v) for n, v in (l.split() for l in out.splitlines())}
    c["GUARD"] = c["PWM_PUMP_GUARD_WORDS"]
    assert c["GUARD"] == -(-c["PWM_PULSE_HZ_MAX"] * c["PWM_PUMP_SEG_MAX_US"] // 1000000) + 1
    return c


def seg_cycles(c, h, k):
    """Longest segment: a play sample, a behind gap fill and one full chunk, with the margin."""
    nf = max(1, h["PWM_PUMP_CHUNK_WORDS"] // k)
    return (c["sample"] + (h["GUARD"] + k) * c["fill"] + c["call"] + nf * (c["frame"] + k * c["pulse"])) \
        * c["margin_pct"] / 100


def scaled(plat, h, k):
    """COSTS[plat], with an "over" row's kernel costs scaled to 95 % of the segment bound at this K."""
    c = dict(COSTS[plat])
    if c.get("over"):
        f = 0.95 * h["PWM_PUMP_SEG_MAX_US"] * SYS_HZ / 1e6 / seg_cycles(c, h, k)
        for n in SCALED:
            c[n] = int(c[n] * f)
    return c


def load_pct(c, fs, k):
    per_pass = c["inst"] + c["sample"] + c["call"]
    per_s = c["n_inst"] * ((c["frame"] + k * (c["pulse"] + c["fill"])) * fs + per_pass * 4000)
    return (per_s + c["irq"] * 2 * 4000) * c["margin_pct"] / 100 / SYS_HZ * 100


def derivation(plat, h):
    G, lead, rate = h["GUARD"], h["PWM_PUMP_LEAD_WORDS"], h["PWM_PULSE_HZ_MAX"]
    slack = lead - G - -(-rate * (h["PWM_PUMP_PERIOD_US"] + h["PWM_PUMP_SEG_MAX_US"]) // 1000000)
    print(f"{plat}: budget {h['PWM_PUMP_BUDGET_US']} us, min gap {h['PWM_PUMP_MIN_GAP_US']} us, period "
          f"{h['PWM_PUMP_PERIOD_US']} us, chunk {h['PWM_PUMP_CHUNK_WORDS']} words, segment max "
          f"{h['PWM_PUMP_SEG_MAX_US']} us")
    print(f"  guard {G} words, lead {lead} words, lead - guard {lead - G} words = "
          f"{(lead - G) / rate * 1e6:.0f} us at {rate} Hz; static-assert slack {slack} words")
    ok = slack > 0
    for fs, k in RATES.items():
        c = scaled(plat, h, k)
        seg_us = seg_cycles(c, h, k) / SYS_HZ * 1e6
        ok &= seg_us <= h["PWM_PUMP_SEG_MAX_US"]
        print(f"  {fs:6d} Hz: longest segment {seg_us:5.1f} us ({seg_us * rate / 1e6:4.1f} words), "
              f"steady load {load_pct(c, fs, k):5.1f} % of Core 1")
    return ok


def fits(c, fs, k, h):
    """True when the modelled steady load fits inside one budget per period."""
    return load_pct(c, fs, k) / 100 * h["PWM_PUMP_PERIOD_US"] < h["PWM_PUMP_BUDGET_US"] * 0.92


def build(tmp, name, plat, h, k, extra=()):
    c = scaled(plat, h, k)
    src = os.path.join(tmp, "harness.c")
    exe = os.path.join(tmp, name)
    defs = [f"-DPICO_RP2350={int(rp2350(plat))}", f"-DN_INST={c['n_inst']}", f"-DCOST_FRAME={c['frame']}u",
            f"-DCOST_PULSE={c['pulse']}u", f"-DCOST_FILL={c['fill']}u", f"-DCOST_RAMP={c['ramp']}u", f"-DCOST_INST={c['inst']}u",
            f"-DCOST_SAMPLE={c['sample']}u", f"-DCOST_CALL={c['call']}u", f"-DCOST_IRQ={c['irq']}u",
            f"-DCOST_MARGIN_PCT={c['margin_pct']}u"]
    cmd = ["cc", "-O2", "-std=c11", "-Wall", "-Wextra", "-I", os.path.join(LIB, "include"), *defs, *extra,
           src, os.path.join(LIB, "pwm_mod.c"), "-o", exe]
    b = subprocess.run(cmd, capture_output=True, text=True)
    if b.returncode != 0 or b.stderr.strip():
        print(b.stdout + b.stderr)
    return exe if b.returncode == 0 else None


def run(exe, k, stress):
    r = subprocess.run([exe, str(k), str(stress)], capture_output=True, text=True)
    jumps = re.search(r"RESULT jumps=(\d+)", r.stdout)
    return r.returncode, r.stdout + r.stderr, int(jumps.group(1)) if jumps else -1


def offsets_and_splits():
    """Per-level offsets, the half-pulse residual, and the rate split with the pulse-rate limit."""
    src = r"""
#include <stdio.h>
#include "pico/pwm_fifo_math.h"
int main(void) {
    int bad = 0;
    const unsigned ks[3] = {9, 8, 4};
    for (int i = 0; i < 3; i++)
        for (int lv = 0; lv < 3; lv++) {
            pwm_fifo_offset_t o = pwm_fifo_offset((pwm_level_t)lv, ks[i]);
            int e = pwm_fifo_offset_error_halfpulses((pwm_level_t)lv, ks[i]);
            printf("k=%u level=%d d=%u n=%u reader_lead=%u offset_error=%d half pulses\n", ks[i], lv, o.d, o.n,
                   pwm_fifo_reader_lead_frames(ks[i], o.n, o.d), e);
            bad |= (e != 0 && e != -1) || (e == -1) != (lv == 0 && ks[i] != 9);
        }
    // div, sample rate, expected K (0 = refused). 384 and 480 MHz splits need a smaller K than TOP <= 400.
    const unsigned c[][3] = {{6966, 44100, 9}, {6400, 48000, 8}, {3200, 96000, 4}, {8707, 44100, 0},
                             {8000, 48000, 8}, {4000, 96000, 4}, {10000, 48000, 8}, {5000, 96000, 4},
                             {10884, 44100, 6}};
    for (unsigned i = 0; i < sizeof c / sizeof c[0]; i++) {
        uint32_t k = 0, top = 0;
        bool ok = pwm_fifo_derive_rate(c[i][0], c[i][1], &k, &top);
        printf("div %u at %u Hz: %s K=%u TOP=%u pulse=%u Hz\n", c[i][0], c[i][1], ok ? "ok" : "refused", ok ? k : 0,
               ok ? top : 0, ok ? c[i][1] * k : 0);
        bad |= ok ? (k != c[i][2] || c[i][1] * k > PWM_PULSE_HZ_MAX || 2u * k * top != c[i][0]) : c[i][2] != 0;
    }
    uint32_t k, top;
    bad |= !pwm_fifo_derive_k_top(8000, &k, &top) || k != 10;   // the unlimited split keeps TOP <= 400
    // The reciprocal play update against plain division, every K, across its 4096 boundary and the wrap.
    for (uint32_t kk = 1; kk <= PWM_MOD_K_MAX; kk++) {
        for (uint32_t t = 0; t < 70000u; t++) {
            uint32_t rem = t % kk, d = t - rem;
            pwm_fifo_play_t p = {0xFFFFFF00u, 7u, rem}, q = p;
            pwm_fifo_play_advance(&p, d, kk, pwm_fifo_kinv(kk));
            q.words += d; q.frames += (rem + d) / kk; q.rem = (rem + d) % kk;
            if (p.words != q.words || p.frames != q.frames || p.rem != q.rem) { bad = 1; break; }
        }
    }
    // No elapsed time up to PWM_LAP_FREE_US can round to half a FIFO at the fastest pulse rate.
    uint32_t q32 = (uint32_t)(((uint64_t)PWM_PULSE_HZ_MAX << 32) / 1000000u);
    bad |= (uint32_t)(((uint64_t)PWM_LAP_FREE_US * q32 + (1ull << 31)) >> 32) >= PWM_FIFO_WORDS / 2u;
    bad |= (uint32_t)(((uint64_t)(PWM_LAP_FREE_US + 1u) * q32 + (1ull << 31)) >> 32) < PWM_FIFO_WORDS / 2u;
    printf("%s\n", bad ? "offsets/splits FAILED" : "offsets/splits PASSED");
    return bad;
}
"""
    with tempfile.TemporaryDirectory() as tmp:
        p = os.path.join(tmp, "o.c")
        open(p, "w").write(src)
        exe = os.path.join(tmp, "o")
        b = subprocess.run(["cc", "-O2", "-std=c11", "-Wall", "-Wextra", "-I", os.path.join(LIB, "include"), p,
                            os.path.join(LIB, "pwm_mod.c"), "-o", exe], capture_output=True, text=True)
        if b.returncode:
            print(b.stderr)
            return False
        r = subprocess.run([exe], capture_output=True, text=True)
        print(r.stdout, end="")
        return r.returncode == 0


def main():
    ok = offsets_and_splits()
    with tempfile.TemporaryDirectory() as tmp:
        hdr = {p: header_consts(tmp, p) for p in (False, True)}
        for plat in COSTS:
            ok &= derivation(plat, hdr[rp2350(plat)])
        with open(os.path.join(tmp, "harness.c"), "w") as f:
            f.write(HARNESS)
        for plat in COSTS:
            h = hdr[rp2350(plat)]
            for fs, k in RATES.items():
                c = scaled(plat, h, k)
                exe = build(tmp, f"h_{plat}_{k}", plat, h, k)
                if not exe:
                    return 1
                fit = fits(c, fs, k, h)
                print(f"--- {plat} {c['n_inst']}x High {fs} Hz ({'fits' if fit else 'overloaded'})")
                for stress in (0, 1):
                    rc, out, jumps = run(exe, k, stress)
                    print(out, end="")
                    ok &= rc == 0
                    if not stress and fit and jumps != 0:
                        print("FAIL: a load that fits the budget fell behind")
                        ok = False
                    if not stress and not fit and jumps <= 0:
                        print("FAIL: an over-budget load never fell behind, so overload went untested")
                        ok = False
                if c.get("over") and fit:
                    print("FAIL: the segment bound leaves no overload to test at this rate")
                    ok = False
        print("--- rp2040, 4-word guard (must fail the fetched-word check)")
        exe = build(tmp, "h_small", "rp2040", hdr[False], 4, ["-DPWM_PUMP_GUARD_WORDS=4u"])
        rc, out, _ = run(exe, 4, 0)
        n = len(re.findall(r"write on fetched word", out))
        print(f"small guard: {n} fetched-word failures reported (exit {rc})")
        ok &= rc != 0 and n > 0
    print("PASSED" if ok else "FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
