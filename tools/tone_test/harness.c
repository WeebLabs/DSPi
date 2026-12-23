// Host checks for tone.c: tone_control_spec.md section 7, run through the live kernels.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tone.h"

uint32_t fake_us = 1000000;
#if PICO_RP2350
void xover_recalculate_all(float fs) { (void)fs; }
void xover_init_default_filters(void) {}
#define TO(x)   ((float)(x))
#define FROM(x) ((double)(x))
#define FULL    1.0
#else
#define TO(x)   ((int32_t)lrint((x) * 268435456.0))
#define FROM(x) ((double)(x) / 268435456.0)
#define FULL    2.0          // RP2040 full scale is 2^29 in Q28
#endif

static const float RATES[3] = { 44100, 48000, 96000 };
static int fails;
static void check(bool ok, const char *what, double got, double limit) {
    printf("  %s  %-58s %9.3f (limit %g)\n", ok ? "ok  " : "FAIL", what, got, limit);
    if (!ok) fails++;
}
static double db(double x) { return 20 * log10(fabs(x) + 1e-30); }

// Gain of a published set at f, from the coefficients alone.
static double set_db(const ToneSet *s, double f, double fs) {
    double w = 2 * M_PI * f / fs, tot = 0;
    for (int j = 0; j < 2; j++) {
        const Filter *q = &s->f[j];
        double nr, ni, dr, di;
#if PICO_RP2350
        // s/g with s = j tan(w/2): H = m0 + (m1 g s + m2 g^2) / (s^2 + k g s + g^2)
        double t = tan(w / 2), g = q->g, k = (1.0 / q->sva1 - 1) / g - g;
        dr = g * g - t * t; di = k * g * t;
        nr = q->svm0 * dr + q->svm2 * g * g; ni = q->svm0 * di + q->svm1 * g * t;
#else
        double c1 = cos(w), s1 = -sin(w), c2 = cos(2 * w), s2 = -sin(2 * w);
        nr = FROM(q->b0) + FROM(q->b1) * c1 + FROM(q->b2) * c2; ni = FROM(q->b1) * s1 + FROM(q->b2) * s2;
        dr = 1 + FROM(q->a1) * c1 + FROM(q->a2) * c2;           di = FROM(q->a1) * s1 + FROM(q->a2) * s2;
#endif
        tot += 10 * log10((nr * nr + ni * ni) / (dr * dr + di * di));
    }
    return tot;
}

static void design(ToneSet *s, float bass, float treble, float tilt, float fs) {
    ToneConfig c = { true, 0xFFFF, bass, treble, tilt };
    float b, t;
    memset(s, 0, sizeof *s);
    tone_filter_gains(&c, &b, &t);
    tone_design(s, b, t, tone_cut_db(b, t), fs);
    s->output_mask = 0xFFFF;
    s->seq = 1;
}

// Steady sine gain through the audio path.
static double kernel_db(const ToneSet *s, double f, double fs) {
    ToneOutput *o = &tone_output[0];
    memset(o, 0, sizeof *o);
    tone_sample_t b[48];
    double w = 2 * M_PI * f / fs, ys = 0, yc = 0, xs = 0, xc = 0;
    long set = (long)(fs * 0.3), len = lrint(ceil(f * 0.2 < 6 ? 6 : f * 0.2) * fs / f);
    for (long n = 0; n < set + len; n += 48) {
        for (int i = 0; i < 48; i++) b[i] = TO(0.1 * sin(w * (n + i)));
        tone_output_block(s, 0, b, 48, true);
        for (int i = 0; i < 48; i++) if (n + i >= set && n + i < set + len) {
            double sn = sin(w * (n + i)), cs = cos(w * (n + i));
            ys += FROM(b[i]) * sn; yc += FROM(b[i]) * cs; xs += 0.1 * sn * sn; xc += 0.1 * sn * cs;
        }
    }
    return 10 * log10((ys * ys + yc * yc) / (xs * xs + xc * xc));
}

// Clear state, with the entry ramp already behind it.
static void settle(const ToneSet *s) {
    tone_sample_t z[192] = { 0 };
    tone_output[0].live = false;
    tone_output_block(s, 0, z, 192, true);
}

static void test_response(void) {
    puts("response");
    for (int r = 0; r < 3; r++) for (int q = 0; q < 4; q++) {
        float tilt = (float[]){ 6, -6, 12, -12 }[q];
        ToneSet s;
        design(&s, 0, 0, tilt, RATES[r]);
        double worst = 0, kern = 0;
        for (int i = 0; i <= 90; i++) {
            double f = 20 * pow(1000, i / 90.0), line = tilt * (i / 45.0 - 1) - fabs(tilt);
            double g = set_db(&s, f, RATES[r]);
            if (fabs(g - line) > worst) worst = fabs(g - line);
            if (i % 15 == 0 && fabs(kernel_db(&s, f, RATES[r]) - g) > kern) kern = fabs(kernel_db(&s, f, RATES[r]) - g);
        }
        char t[80];
        snprintf(t, sizeof t, "%.0f Hz tilt %+.0f, peak error from the line, dB", RATES[r], tilt);
        check(worst < (fabs(tilt) > 6 ? 0.16 : 0.08), t, worst, fabs(tilt) > 6 ? 0.16 : 0.08);
        check(kern < 0.02, "  audio path against its coefficients, dB", kern, 0.02);
    }
}

static void test_never_above_unity(void) {
    puts("loudest frequency");
    double pk = -99, sub = -99;
    for (int r = 0; r < 3; r++) for (int b = -12; b <= 12; b += 4) for (int t = -12; t <= 12; t += 4)
        for (int k = -12; k <= 12; k += 3) {
            ToneSet s;
            design(&s, b, t, k, RATES[r]);
            for (int i = 0; i <= 80; i++) {
                double f = 2 * pow(RATES[r] * 0.499 / 2, i / 80.0), g = set_db(&s, f, RATES[r]);
                if (f >= 20 && f <= 20000) { if (g > pk) pk = g; } else if (g > sub) sub = g;
            }
        }
    check(pk < 0.05, "highest gain 20 Hz to 20 kHz, 1323 settings, dB", pk, 0.05);
    check(sub < 2, "highest gain outside that, dB", sub, 2);
}

static void fill(tone_sample_t *x, int n, double amp) {
    for (int i = 0; i < n; i++) x[i] = TO(amp * (rand() / (double)RAND_MAX * 2 - 1));
}

static void test_exact(void) {
    puts("exactness");
    enum { N = 9600 };
    static tone_sample_t x[N], a[N], b[N];
    fill(x, N, 0.5);
    ToneSet s;
    design(&s, 0, 0, 0, 48000);
    check(s.flat, "knobs at 0 give the flat set", s.flat, 1);
    memcpy(a, x, sizeof a);
    tone_output[0].live = false;
    for (int i = 0; i < N; i += 48) tone_output_block(&s, 0, a + i, 48, true);
    check(!memcmp(a, x, sizeof a), "flat passes every bit", 0, 0);
    // Flat coefficients run as filters must still be exact: the glide ends on them.
    s.f[0].bypass = s.f[1].bypass = s.flat = false;
    tone_output[0].live = false;
    for (int i = 0; i < N; i += 48) tone_output_block(&s, 0, a + i, 48, true);
    check(!memcmp(a, x, sizeof a), "flat coefficients pass every bit", 0, 0);
    int bad = 0;
    static const int SZ[] = { 1, 7, 16, 47, 192 };
    design(&s, 4, -3, 5, 48000);
    memcpy(a, x, sizeof a);
    settle(&s);
    for (int i = 0; i < N; i += 48) tone_output_block(&s, 0, a + i, 48, true);
    for (int z = 0; z < 5; z++) {
        memcpy(b, x, sizeof b);
        settle(&s);
        for (int i = 0; i < N; i += SZ[z]) tone_output_block(&s, 0, b + i, N - i < SZ[z] ? N - i : SZ[z], true);
        // RP2350 state is halved and doubled at block edges, which is exact in float.
        bad += memcmp(a, b, sizeof a) != 0;
    }
    check(bad == 0, "same output for every packet size", bad, 0);
}

static void set_knobs(bool en, uint16_t mask, float b, float t, float k) {
    tone_config.enabled = en; tone_config.output_mask = mask;
    tone_config.bass_db = b; tone_config.treble_db = t; tone_config.tilt_db = k;
}
static void load_flat(void) { set_knobs(true, 0xFFFF, 0, 0, 0); tone_settings_loaded(); tone_service(48000); }

// Plays a sine while the settings step. Packets arrive up to 100 us off time and the main loop runs
// every 20 to 150 us, so the glide's steps and the packets drift against each other as on the device.
// The changes land at sine phase `phase` (0 to 1): a gain corner is worst at the crest.
static double phase;
// Returns the residual above 8 f over the glide; *peak gets the highest output sample.
static double glide(double f, double amp, int block, uint16_t out, void (*change)(int), int steps, double *peak) {
    double al = exp(-2 * M_PI * f * 8 / 48000), h[6] = { 0 }, px[6] = { 0 }, res = 0, t = 0;
    memset(&tone_output[out], 0, sizeof tone_output[out]);
    uint32_t t0 = fake_us;
    int step = 0;
    *peak = 0;
    tone_sample_t b[192];
    uint32_t rnd = 1;
    for (long n = 0; n < 48000 * 2; n += block) {
        rnd = rnd * 1664525u + 1013904223u;
        double due = (n + block) / 48000.0 * 1e6 + (rnd >> 16) % 200 - 100.0;
        for (; t < due; t += 20 + (rnd >> 16) % 130) {
            rnd = rnd * 1664525u + 1013904223u;
            if (step < steps && t >= 1e6 + 3e5 * step + phase * 1e6 / f) change(step++);
            fake_us = t0 + (uint32_t)t;
            tone_service(48000);
        }
        for (int i = 0; i < block; i++) b[i] = TO(amp * sin(2 * M_PI * f * (n + i) / 48000));
        tone_output_block(current_tone_set, out, b, block, true);
        tone_frames += block;
        for (int i = 0; i < block; i++) {
            double x = FROM(b[i]);
            if (fabs(x) > *peak) *peak = fabs(x);
            for (int j = 0; j < 6; j++) { double y = al * (h[j] + x - px[j]); px[j] = x; h[j] = y; x = y; }
            if (n > 40000 && fabs(x) > res) res = fabs(x);
        }
    }
    fake_us = t0 + 2000000;
    return db(res);
}

static void ch_up(int s)   { (void)s; tone_config.tilt_db = 12; tone_settings_changed(); }
static void ch_down(int s) { (void)s; tone_config.tilt_db = -12; tone_settings_changed(); }
static void ch_cross(int s) { tone_config.tilt_db = (float[]){ 12, -12, 3 }[s]; tone_settings_changed(); }
static void ch_onoff(int s) { tone_config.tilt_db = 6; tone_config.bass_db = 5; tone_config.enabled = s & 1; tone_settings_changed(); }
static void ch_mask(int s) { tone_config.output_mask = (s & 1) ? 0xFFFF : 0xFFFD; tone_settings_changed(); }
static void ch_knob(int s) { tone_config.bass_db = s % 3 * 6 - 6; tone_config.treble_db = 9 - s * 6; tone_settings_changed(); }

static void test_glide(void) {
    puts("glide, 60 Hz at -12 dBFS, residual above 480 Hz, dBFS");
    static const int BL[] = { 16, 48, 192 };
    double pk;
    char t[80];
    for (int z = 0; z < 3; z++) {
#define RUN(name, fn, steps, lim) do { \
            snprintf(t, sizeof t, "%s, %d-frame packets", name, BL[z]); \
            ToneConfig keep = tone_config; \
            double r = -999; \
            for (phase = 0; phase < 0.9; phase += 0.125) { \
                tone_config = keep; tone_settings_loaded(); tone_service(48000); \
                r = fmax(r, glide(60, 0.25 * FULL, BL[z], 1, fn, steps, &pk) - db(FULL)); \
            } \
            phase = 0; check(r < lim, t, r, lim); } while (0)
        load_flat(); RUN("tilt 0 to +12", ch_up, 1, -80);
        load_flat(); RUN("tilt 0 to -12", ch_down, 1, -80);
        load_flat(); RUN("tilt to +12, -12, +3", ch_cross, 3, -80);
        load_flat(); RUN("enable on, off, on", ch_onoff, 3, -80);
        load_flat(); RUN("bass and treble steps", ch_knob, 3, -80);
        set_knobs(true, 0xFFFF, 6, 0, -4); tone_settings_loaded(); tone_service(48000);
        RUN("mask off and on while boosting", ch_mask, 2, -80);
    }
    puts("glide, full-scale sine, highest output in dBFS");
    double worst = -99;
    for (int i = 0; i < 6; i++) for (int d = 0; d < 3; d++) {
        load_flat();
        glide((double[]){ 25, 60, 300, 1000, 5000, 15000 }[i], FULL * 0.999, 48, 1,
              (void (*[])(int)){ ch_up, ch_cross, ch_knob }[d], 3, &pk);
        if (db(pk / FULL) > worst) worst = db(pk / FULL);
    }
    check(worst < 0.1, "worst of 18 sweeps", worst, 0.1);
}

static void test_settings(void) {
    puts("settings");
    load_flat();
    set_knobs(true, 0x0003, 0, 0, 6); tone_settings_changed();
    int ms = 0;
    bool early = false;
    uint32_t last = 0;
    for (; ms < 400; ms++) {
        fake_us += 1000; tone_frames += 48; tone_service(48000);
        if (current_tone_set->output_mask != 0x0003 && !current_tone_set->flat) early = true;
        if (current_tone_set->output_mask == 0x0003 && current_tone_set->seq == last) break;
        last = current_tone_set->seq;
    }
    check(!early, "new mask is taken before any filter moves", early, 0);
    check(ms >= 150 && ms < 170, "60 ms hold, then 6 dB in about 100 ms", ms, 170);
    set_knobs(true, 0x0001, 0, 0, 6); tone_settings_changed();
    ToneSet prev = *current_tone_set;
    bool step = false;
    for (int i = 0; i < 300; i++) {
        fake_us += 1000; tone_frames += 48; tone_service(48000);
        if (current_tone_set->output_mask != prev.output_mask && !(prev.flat && current_tone_set->flat == false) && !prev.flat) step = true;
        prev = *current_tone_set;
    }
    check(!step && prev.output_mask == 1 && !prev.flat, "mask changes only at 0 dB, then returns", step, 0);
    fake_us += 5000000;                     // a stalled main loop must not jump
    tone_config.tilt_db = 0; tone_settings_changed(); tone_service(48000);
    fake_us += 5000000; tone_service(48000);
    double g = set_db(current_tone_set, 20, 48000) - set_db(current_tone_set, 20000, 48000);
    check(g < -10.5, "a 5 s stall moves the glide one step", g, -10.5);
    ToneConfigPacket p = { 1, 0, 0x5A5A, NAN, 99, -INFINITY };
    tone_packet_to_config(&p);
    check(tone_config.bass_db == 0 && tone_config.treble_db == 12 && tone_config.tilt_db == 0 &&
          tone_config.output_mask == 0x5A5A, "a loaded image is cleaned", 0, 0);
    ToneConfigPacket q = { 1, 0, 0x1234, -3.5f, 2.25f, 7 }, r;
    tone_packet_to_config(&q);
    tone_config_to_packet(&r);
    check(!memcmp(&q, &r, sizeof q), "image round-trips", 0, 0);
    tone_settings_loaded(); tone_service(96000);
    ToneSet want;
    design(&want, -3.5f, 2.25f, 7, 96000);
    check(!memcmp(want.f, current_tone_set->f, sizeof want.f) && current_tone_set->output_mask == 0x1234,
          "a load goes straight to the final set", 0, 0);
    static const float KN[6][3] = { {0,0,12}, {0,0,-12}, {6,6,0}, {12,12,2}, {-4,3,1}, {0,0,0} };
    int off = 0;
    for (int q = 0; q < 6; q++) {
        set_knobs(true, 0x1234, KN[q][0], KN[q][1], KN[q][2]); tone_settings_changed();
        for (int i = 0; i < 700; i++) { fake_us += 1000; tone_frames += 96; tone_service(96000); }
        design(&want, KN[q][0], KN[q][1], KN[q][2], 96000);
        off += memcmp(want.f, current_tone_set->f, sizeof want.f) != 0 || want.flat != current_tone_set->flat;
    }
    check(!off, "every glide ends on exactly the final set", off, 0);
    uint32_t s0 = current_tone_set->seq;
    for (int i = 0; i < 50; i++) { fake_us += 1000; tone_frames += 96; tone_service(96000); }
    check(current_tone_set->seq == s0, "settled: nothing more is published", current_tone_set->seq - s0, 0);
    // An output that stops running starts again from clear state.
    tone_sample_t b[48];
    fill(b, 48, 0.5); tone_output_block(current_tone_set, 2, b, 48, true);
    tone_output_block(current_tone_set, 2, b, 48, false);
    memset(b, 0, sizeof b); tone_output_block(current_tone_set, 2, b, 48, true);
    double z = 0;
    for (int i = 0; i < 48; i++) z += fabs(FROM(b[i]));
    check(z == 0, "no old state after a skipped packet", z, 0);
}

#if !PICO_RP2350
// Fixed point against double on the signal that drives the output highest, at full scale.
static void test_range(void) {
    puts("Q28 range and DC, worst-case full-scale signals");
    enum { N = 24000 };
    static double h[N];
    static tone_sample_t x[N];
    double worst = 0, peak = 0, dcw = 0;
    for (int r = 0; r < 3; r++) for (int q = 0; q < 10; q++) {
        static const float K[10][3] = { {12,12,0},{12,12,12},{12,12,-12},{0,0,12},{0,0,-12},{12,0,0},{0,12,0},{-12,12,12},{12,-12,-12}, {12,12,2} };
        ToneSet s;
        design(&s, K[q][0], K[q][1], K[q][2], RATES[r]);
        for (int stage = 1; stage <= 2; stage++) {
            // impulse response of the first stage(s) in double, then its sign pattern reversed
            double st[2][2] = { { 0 } };
            for (int i = 0; i < N; i++) {
                double v = i == 0;
                for (int j = 0; j < stage; j++) {
                    const Filter *f = &s.f[j];
                    double y = FROM(f->b0) * v + st[j][0];
                    st[j][0] = FROM(f->b1) * v - FROM(f->a1) * y + st[j][1];
                    st[j][1] = FROM(f->b2) * v - FROM(f->a2) * y;
                    v = y;
                }
                h[i] = v;
            }
            for (int i = 0; i < N; i++) x[i] = TO(h[N - 1 - i] >= 0 ? FULL : -FULL);
            memset(st, 0, sizeof st);
            settle(&s);
            for (int i = 0; i < N; i += 48) {
                double y48[48];
                for (int k = 0; k < 48; k++) {
                    double v = FROM(x[i + k]);
                    for (int j = 0; j < 2; j++) {
                        const Filter *f = &s.f[j];
                        double y = FROM(f->b0) * v + st[j][0];
                        st[j][0] = FROM(f->b1) * v - FROM(f->a1) * y + st[j][1];
                        st[j][1] = FROM(f->b2) * v - FROM(f->a2) * y;
                        v = y;
                    }
                    y48[k] = v;
                    if (fabs(v) > peak) peak = fabs(v);
                }
                tone_output_block(&s, 0, x + i, 48, true);
                for (int k = 0; k < 48; k++) if (fabs(FROM(x[i + k]) - y48[k]) > worst) worst = fabs(FROM(x[i + k]) - y48[k]);
            }
        }
        double sum = 0;
        tone_output[0].live = false;
        tone_sample_t b[48];
        for (long n = 0; n < 96000; n += 48) {
            for (int i = 0; i < 48; i++) b[i] = TO(0.2 * sin(2 * M_PI * 1000 * (n + i) / 48000.0));
            tone_output_block(&s, 0, b, 48, true);
            if (n >= 48000) for (int i = 0; i < 48; i++) sum += FROM(b[i]);
        }
        if (fabs(sum / 48000) > dcw) dcw = fabs(sum / 48000);
    }
    // Low sines at full scale: a slow signal meeting a coefficient near 8.0 is what overflows the multiply.
    double low = 0;
    for (int r = 0; r < 3; r++) for (int q = 0; q < 25; q++) for (int w = 0; w < 3; w++) {
        ToneSet s;
        design(&s, 12, 12, (float)(q - 12), RATES[r]);
        settle(&s);
        double st[2][2] = { { 0 } };
        for (int i = 0; i < N; i += 48) {
            tone_sample_t b[48];
            double y48[48];
            for (int k = 0; k < 48; k++) {
                b[k] = TO(FULL * sin(2 * M_PI * 20 * (1 + w) * (i + k) / RATES[r]));
                double v = FROM(b[k]);
                for (int j = 0; j < 2; j++) {
                    const Filter *f = &s.f[j];
                    double y = FROM(f->b0) * v + st[j][0];
                    st[j][0] = FROM(f->b1) * v - FROM(f->a1) * y + st[j][1];
                    st[j][1] = FROM(f->b2) * v - FROM(f->a2) * y;
                    v = y;
                }
                y48[k] = v;
            }
            tone_output_block(&s, 0, b, 48, true);
            for (int k = 0; k < 48; k++) if (fabs(FROM(b[k]) - y48[k]) > low) low = fabs(FROM(b[k]) - y48[k]);
        }
    }
    check(db(low / FULL) < -90, "the same for full-scale 20 to 60 Hz sines", db(low / FULL), -90);
    check(peak < 8, "highest value reached, of 8.0", peak, 8);
    check(db(worst / FULL) < -90, "largest error against double, dBFS", db(worst / FULL), -90);
    check(db(dcw / FULL) < -100, "DC left by the rounding, dBFS", db(dcw / FULL), -100);
}
#endif

int main(void) {
    printf("== PICO_RP2350=%d\n", PICO_RP2350);
    srand(1);
    test_response();
    test_never_above_unity();
    test_exact();
    test_glide();
    test_settings();
#if !PICO_RP2350
    test_range();
#endif
    printf("%s\n\n", fails ? "FAILED" : "passed");
    return fails != 0;
}
