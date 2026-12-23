/*
 * tone.c: bass, treble and tilt (both platforms). Design, constants and
 * measurements: Documentation/Features/tone_control_spec.md.
 */

#include "tone.h"

#include <math.h>
#include <string.h>
#include "hardware/timer.h"
#include "dsp_cascade.h"
#include "dsp_svf.h"
#include "loudness.h"   // loudness_mul_q28: the PEQ's truncating multiply leaves DC here (spec 5.1)

#define TONE_IDLE_US       10000u    // no audio for this long: glide by the clock instead
#define TONE_GLIDE_DB_US   0.0001f   // 0.1 dB per ms
#define TONE_STEP_MAX_DB   0.5f      // a stalled main loop slows the glide instead of jumping
#define TONE_EASE_US       8000.0f   // time constant that rounds the start and end of a glide, which tick otherwise
#define TONE_SETTLED_DB    0.003f
#define TONE_TAIL_TICKS    50u       // RP2040: a biquad at 0 dB still rings down its bass poles for this long
#define TONE_FLAT_HOLD_US  60000u    // every output has settled on the flat set by then, so the mask can change

volatile ToneConfig tone_config = { .enabled = true, .output_mask = TONE_DEFAULT_OUTPUT_MASK };
ToneOutput tone_output[NUM_OUTPUT_CHANNELS];
uint32_t tone_frames;

// Double buffer: design into the idle one, then publish the pointer.
static ToneSet tone_sets[2];   // zero is a set no output runs, until boot publishes the loaded settings
const ToneSet *volatile current_tone_set = &tone_sets[0];

// ---------------------------------------------------------------------------
// Settings
// ---------------------------------------------------------------------------

void tone_config_defaults(void) {
    tone_config.enabled = true;
    tone_config.output_mask = TONE_DEFAULT_OUTPUT_MASK;
    tone_config.bass_db = tone_config.treble_db = tone_config.tilt_db = 0.0f;
}

void tone_config_to_packet(ToneConfigPacket *out) {
    out->enabled = tone_config.enabled ? 1 : 0;
    out->reserved = 0;
    out->output_mask = tone_config.output_mask;
    out->bass_db = tone_config.bass_db;
    out->treble_db = tone_config.treble_db;
    out->tilt_db = tone_config.tilt_db;
}

static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static float tone_sane_db(float v) {
    return isfinite(v) ? clampf(v, -TONE_RANGE_DB, TONE_RANGE_DB) : 0.0f;
}

void tone_packet_to_config(const ToneConfigPacket *in) {
    tone_config.enabled = in->enabled != 0;
    tone_config.output_mask = in->output_mask;
    tone_config.bass_db = tone_sane_db(in->bass_db);
    tone_config.treble_db = tone_sane_db(in->treble_db);
    tone_config.tilt_db = tone_sane_db(in->tilt_db);
}

// ---------------------------------------------------------------------------
// Filter design (spec 3)
// ---------------------------------------------------------------------------

// Corner 1, corner 2 (Hz), weight 1, weight 2; fitted by tools/tone_fit/fit.py.
static const float tone_bass_shape[4] = { 36.5f, 246.5f, 0.594f, 0.544f };
static const float tone_treble_shape[3][4] = {
    { 1654.0f,  8969.0f, 0.560f, 0.434f },   // 44.1 kHz
    { 1627.0f,  8913.0f, 0.549f, 0.456f },   // 48 kHz
    { 1611.0f, 10038.0f, 0.540f, 0.549f },   // 96 kHz
};

void tone_filter_gains(const ToneConfig *cfg, float *bass_db, float *treble_db) {
    *bass_db = *treble_db = 0.0f;
    if (!cfg->enabled) return;
    *bass_db = fminf(cfg->bass_db - cfg->tilt_db, TONE_FILTER_MAX_DB);
    *treble_db = fminf(cfg->treble_db + cfg->tilt_db, TONE_FILTER_MAX_DB);
}

// One filter from its two first-order steps, times the linear gain lin.
static void tone_filter(Filter *f, const float shape[4], float db, bool treble, float lin, float fs) {
    float z[2], p[2], k = lin;   // zeros, poles, gain at high frequencies
    memset(f, 0, sizeof(*f));
    for (int i = 0; i < 2; i++) {
        float t = tanf(3.1415926535f * shape[i] / fs);
        float r = powf(10.0f, db * shape[2 + i] / 40.0f);
        z[i] = treble ? t / r : t * r;
        p[i] = treble ? t * r : t / r;
        if (treble) k *= r * r;
    }
    f->bypass = db == 0.0f && lin == 1.0f;
#if PICO_RP2350
    f->filter_type = treble ? FILTER_HIGHSHELF : FILTER_LOWSHELF;   // the generic SVF arm, which reads all of m0..m2
    f->use_svf = true;
    float g = sqrtf(p[0] * p[1]), q = (p[0] + p[1]) / g;
    f->g = g;
    f->sva1 = 1.0f / (1.0f + g * (g + q));
    f->sva2 = g * f->sva1;
    f->svm0 = k;
    f->svm1 = db == 0.0f ? 0.0f : k * ((z[0] + z[1]) / g - q);
    f->svm2 = db == 0.0f ? 0.0f : k * (z[0] * z[1] / (g * g) - 1.0f);
#else
    const float one = (float)(1 << FILTER_SHIFT);
    float d = (1.0f + p[0]) * (1.0f + p[1]);   // divided by, not inverted: 0 dB must come out exact
    f->b0 = lrintf(k * ((1.0f + z[0]) * (1.0f + z[1]) / d) * one);
    f->b2 = lrintf(k * ((1.0f - z[0]) * (1.0f - z[1]) / d) * one);
    f->a2 = lrintf((1.0f - p[0]) * (1.0f - p[1]) / d * one);
    // The poles sit near z = 1, so b1 and a1 come from the exact DC sums: rounding them alone bends the bass.
    f->b1 = lrintf(k * (4.0f * z[0] * z[1] / d) * one) - f->b0 - f->b2;
    f->a1 = lrintf(4.0f * p[0] * p[1] / d * one) - (1 << FILTER_SHIFT) - f->a2;
#endif
}

float tone_cut_db(float bass_db, float treble_db) {
    return fmaxf(0.0f, fmaxf(bass_db, treble_db));
}

void tone_design(ToneSet *s, float bass_db, float treble_db, float cut_db, float fs) {
    float gain = cut_db > 0.0f ? powf(10.0f, -cut_db / 20.0f) : 1.0f;
    const float *treble = tone_treble_shape[fs < 46000.0f ? 0 : (fs < 72000.0f ? 1 : 2)];
    tone_filter(&s->f[0], tone_bass_shape, bass_db, false, gain, fs);
    tone_filter(&s->f[1], treble, treble_db, true, 1.0f, fs);
    s->flat = s->f[0].bypass && s->f[1].bypass;
    s->ramp = (uint16_t)(fs * 0.001f);
}

// ---------------------------------------------------------------------------
// Glide (spec 5.2). Main loop only.
// ---------------------------------------------------------------------------

static volatile bool settings_changed, settings_loaded;
static struct {
    float    bass_db, treble_db, cut_db;   // published, following the two below
    float    bass_lin, treble_lin; // straight line toward the settings
    uint16_t output_mask;          // published mask
    uint32_t frame, tick_us, flat_us;
    bool     running;
} glide = { .output_mask = TONE_DEFAULT_OUTPUT_MASK };

void tone_settings_changed(void) { settings_changed = true; }
void tone_settings_loaded(void)  { settings_loaded = true; }

static void tone_publish(float fs) {
    const ToneSet *cur = current_tone_set;
    ToneSet *next = cur == &tone_sets[0] ? &tone_sets[1] : &tone_sets[0];
    tone_design(next, glide.bass_db, glide.treble_db, glide.cut_db, fs);
    next->output_mask = glide.output_mask;
    next->seq = cur->seq + 1;
    current_tone_set = next;
}

static float toward(float v, float target, float step) {
    return v < target ? fminf(v + step, target) : fmaxf(v - step, target);
}

static float ease(float v, float lin, float target, float us) {
    v += (lin - v) * fminf(us / TONE_EASE_US, 1.0f);
    return lin == target && fabsf(target - v) < TONE_SETTLED_DB ? target : v;
}

void tone_service(float fs) {
    if (!glide.running && !settings_changed && !settings_loaded) return;
    // Cleared before the settings are read, so a write that lands meanwhile is not lost.
    bool loaded = settings_loaded;
    settings_changed = settings_loaded = false;
    uint32_t now = time_us_32();
    ToneConfig cfg = tone_config;
    float bass, treble;
    tone_filter_gains(&cfg, &bass, &treble);

    if (loaded) {
        glide.running = false;
        glide.bass_db = glide.bass_lin = bass;
        glide.treble_db = glide.treble_lin = treble;
        glide.cut_db = tone_cut_db(bass, treble);
        glide.output_mask = cfg.output_mask;
        glide.flat_us = now;
        tone_publish(fs);
        return;
    }
    if (!glide.running) {
        glide.running = true;
        glide.frame = tone_frames - (uint32_t)(fs * 0.001f);
        glide.tick_us = now;
    }
    // Step by the audio played, about 1 ms at a time. The clock drifts against the packets, which
    // then get no step or a double one, and that is audible.
    uint32_t frames = tone_frames - glide.frame;
    float us = (float)frames * 1e6f / fs;
    if (us < 900.0f) {
        if (now - glide.tick_us < TONE_IDLE_US) return;
        us = (float)(now - glide.tick_us);
    }
    glide.frame += frames;
    glide.tick_us = now;

    const float old_bass = glide.bass_db, old_treble = glide.treble_db, old_cut = glide.cut_db;
    const uint16_t old_mask = glide.output_mask;
    bool was_flat = old_bass == 0.0f && old_treble == 0.0f && old_cut == 0.0f;
    if (glide.output_mask != cfg.output_mask) {
        // The mask changes only while the sound is flat, so no output steps.
        if (was_flat && now - glide.flat_us >= TONE_FLAT_HOLD_US) glide.output_mask = cfg.output_mask;
        else bass = treble = 0.0f;
    }
    us = fminf(us, TONE_STEP_MAX_DB / TONE_GLIDE_DB_US);
    glide.bass_lin = toward(glide.bass_lin, bass, us * TONE_GLIDE_DB_US);
    glide.treble_lin = toward(glide.treble_lin, treble, us * TONE_GLIDE_DB_US);
    glide.bass_db = ease(glide.bass_db, glide.bass_lin, bass, us);
    glide.treble_db = ease(glide.treble_db, glide.treble_lin, treble, us);
    // Eased from the straight lines, the cut is never less than the eased gains need: 0 dB holds mid-glide.
    glide.cut_db = ease(glide.cut_db, tone_cut_db(glide.bass_lin, glide.treble_lin), tone_cut_db(bass, treble), us);
    if (!was_flat && glide.bass_db == 0.0f && glide.treble_db == 0.0f && glide.cut_db == 0.0f) glide.flat_us = now;
    glide.running = glide.bass_db != bass || glide.treble_db != treble || glide.output_mask != cfg.output_mask
                 || glide.cut_db != tone_cut_db(bass, treble);
    if (glide.bass_db != old_bass || glide.treble_db != old_treble || glide.cut_db != old_cut
        || glide.output_mask != old_mask) tone_publish(fs);
}

// ---------------------------------------------------------------------------
// Audio path
// ---------------------------------------------------------------------------

#if PICO_RP2350
// Run one filter while its mix moves toward t, which it reaches in left samples;
// the poles step.
static inline __attribute__((always_inline))
void tone_ramp(Filter * __restrict f, const Filter * __restrict t, float * __restrict buf, uint32_t n, uint32_t left) {
    const float A1_0 = t->sva1 + t->sva1, a2_0 = t->sva2, g_0 = t->g, inv = 1.0f / (float)left;
    float m0_0 = f->svm0, m1_0 = f->svm1, m2_0 = f->svm2;
    const float d0 = (t->svm0 - m0_0) * inv, d1 = (t->svm1 - m1_0) * inv, d2 = (t->svm2 - m2_0) * inv;
    float h1_0 = 0.5f * f->svic1eq, ic2_0 = f->svic2eq, v1_0, v2_0, v3_0, gv_0;
    for (uint32_t i = 0; i < n; i++) {
        float x = buf[i];
        m0_0 += d0; m1_0 += d1; m2_0 += d2;
        SVF_SHELF(x, buf[i], 0)
    }
    f->sva1 = t->sva1; f->sva2 = t->sva2; f->g = t->g;
    f->svm0 = m0_0; f->svm1 = m1_0; f->svm2 = m2_0;
    SVF_STORE(f, 0)
}

static inline void tone_set_flat(Filter *f)  { f->svm0 = 1.0f; f->svm1 = f->svm2 = 0.0f; }
static inline void tone_finish(Filter * __restrict f, const Filter * __restrict t) {
    f->svm0 = t->svm0; f->svm1 = t->svm1; f->svm2 = t->svm2;
    f->bypass = t->bypass;   // at 0 dB the mix ignores the state, so it can go at once
    if (f->bypass) f->svic1eq = f->svic2eq = 0.0f;
}
#else
// As the PEQ's biquad, with the rounded multiply; d is the per-sample coefficient
// ramp, or NULL for constant coefficients.
static void DSP_TIME_CRITICAL tone_biquad(Filter * __restrict f, const int32_t * __restrict d,
                                          int32_t * __restrict buf, uint32_t n) {
    int32_t s1 = f->s1, s2 = f->s2;
    for (uint32_t i = 0; i < n; i++) {
        if (d) { f->b0 += d[0]; f->b1 += d[1]; f->b2 += d[2]; f->a1 += d[3]; f->a2 += d[4]; }
        int32_t x = buf[i];
        int32_t y = loudness_mul_q28(f->b0, x) + s1;
        s1 = loudness_mul_q28(f->b1, x) - loudness_mul_q28(f->a1, y) + s2;
        s2 = loudness_mul_q28(f->b2, x) - loudness_mul_q28(f->a2, y);
        buf[i] = y;
    }
    f->s1 = s1;
    f->s2 = s2;
}

static inline __attribute__((always_inline))
void tone_ramp(Filter * __restrict f, const Filter * __restrict t, int32_t * __restrict buf, uint32_t n, uint32_t left) {
    int32_t m = (int32_t)left;
    const int32_t d[5] = { (t->b0 - f->b0) / m, (t->b1 - f->b1) / m, (t->b2 - f->b2) / m,
                           (t->a1 - f->a1) / m, (t->a2 - f->a2) / m };
    tone_biquad(f, d, buf, n);
}

static inline void tone_set_flat(Filter *f)  { f->b0 = 1 << FILTER_SHIFT; f->b1 = f->a1; f->b2 = f->a2; }
static inline void tone_finish(Filter * __restrict f, const Filter * __restrict t) {
    f->b0 = t->b0; f->b1 = t->b1; f->b2 = t->b2; f->a1 = t->a1; f->a2 = t->a2;
}
#endif

DSP_TIME_CRITICAL
void tone_output_block(const ToneSet *s, uint32_t out, tone_sample_t *buf, uint32_t n, bool run) {
    ToneOutput *o = &tone_output[out];
    if (!run || !((s->output_mask >> out) & 1u) || (s->flat && !o->live)) {
        o->live = false;
        return;
    }
    if (n == 0) return;
    if (!o->live) {
        for (int j = 0; j < 2; j++) {
            o->f[j] = s->f[j];
            tone_set_flat(&o->f[j]);
        }
        o->live = true;
        o->left = 0;
        o->seq = s->seq - 1;
    }
    if (o->seq != s->seq) {
        o->seq = s->seq;
        o->left = s->ramp;
    } else if (o->left == 0) {
        goto steady;
    }
    uint32_t left = o->left > n ? o->left : n;
    for (int j = 0; j < 2; j++) {
        Filter *f = &o->f[j];
        const Filter *t = &s->f[j];
        if (f->bypass && t->bypass) continue;
        tone_ramp(f, t, buf, n, left);
        f->bypass = false;
        if (left == n) tone_finish(f, t);
    }
    o->left = (uint16_t)(left - n);
#if PICO_RP2350
    if (o->left == 0) o->live = !s->flat;
#else
    o->tail = (uint16_t)(s->ramp * TONE_TAIL_TICKS);
#endif
    return;

steady:
#if PICO_RP2350
    dsp_cascade_block(o->f, 2, buf, n);
#else
    for (int j = 0; j < 2; j++)
        if (!o->f[j].bypass) tone_biquad(&o->f[j], NULL, buf, n);
    if (o->tail > n) {
        o->tail -= (uint16_t)n;
    } else if (o->tail) {
        o->tail = 0;
        for (int j = 0; j < 2; j++) {
            Filter *f = &o->f[j];
            f->bypass = s->f[j].bypass;
            if (f->bypass) f->s1 = f->s2 = 0;
        }
        o->live = !s->flat;
    }
#endif
}
