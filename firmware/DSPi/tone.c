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
#define TONE_STEP_MAX_US   7000.0f   // a stalled main loop slows the glide instead of jumping
#define TONE_EASE_US       12000.0f  // time constant that rounds the start and end of a glide, which tick otherwise
#define TONE_SETTLED_DB    0.003f
#define TONE_TAIL_TICKS    50u       // RP2040: a biquad at 0 dB still rings down its bass poles for this long
#define TONE_FLAT_HOLD_US  60000u    // every output has settled on the flat set by then, so the mask can change
#define TONE_BASS_HZ       105.0f    // the steep shelves, Q 0.707
#define TONE_TREBLE_HZ     3500.0f
#define TONE_PEAK_POINTS   22        // 20 from 20 Hz to 20 kHz, and two below; tone_test checks what falls between
#define TONE_PEAK_AUDIBLE  2         // the first at 20 Hz

// Knob dB per microsecond, by mode: a Quad knob moves its curve by up to several dB per dB.
static const float tone_glide_db_us[TONE_MODE_COUNT] = { 0.00007f, 0.00004f, 0.00001f };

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
    tone_config.mode = TONE_MODE_STANDARD;
    tone_config.output_mask = TONE_DEFAULT_OUTPUT_MASK;
    tone_config.bass_db = tone_config.treble_db = tone_config.tilt_db = 0.0f;
}

void tone_config_to_packet(ToneConfigPacket *out) {
    out->enabled = tone_config.enabled ? 1 : 0;
    out->mode = tone_config.mode;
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
    tone_config.mode = in->mode < TONE_MODE_COUNT ? in->mode : TONE_MODE_STANDARD;
    tone_config.output_mask = in->output_mask;
    tone_config.bass_db = tone_sane_db(in->bass_db);
    tone_config.treble_db = tone_sane_db(in->treble_db);
    tone_config.tilt_db = tone_sane_db(in->tilt_db);
}

// ---------------------------------------------------------------------------
// Filter design (spec 3)
// ---------------------------------------------------------------------------

// Tilt's gentle shelves: corner 1, corner 2 (Hz), weight 1, weight 2; fitted by tools/tone_fit/fit.py.
static const float tone_bass_shape[4] = { 36.5f, 246.5f, 0.594f, 0.544f };
static const float tone_treble_shape[3][4] = {
    { 1654.0f,  8969.0f, 0.560f, 0.434f },   // 44.1 kHz
    { 1627.0f,  8913.0f, 0.549f, 0.456f },   // 48 kHz
    { 1611.0f, 10038.0f, 0.540f, 0.549f },   // 96 kHz
};
// Corrections for a knob and Tilt sharing one filter, for the product and the sum of its
// roots; fitted by tools/tone_fit/blend.py. They vanish when either is 0.
static const float tone_blend[2][2][7] = {
    { { -1.1513f, 0.2680f, 2.2405f, -0.5671f, 0.1362f, 0.4654f, 0.0235f },
      { -1.0895f, 0.9324f, 0.9394f, -0.0288f, 0.1905f, 0.2337f, -0.5033f } },   // bass
    { { -0.8826f, 0.1623f, 2.4518f, -0.3320f, 0.0548f, 0.2788f, 0.1214f },
      { -1.0095f, 0.9913f, 1.0921f, -0.1449f, 0.1809f, 0.2788f, -0.5647f } },   // treble
};

// The Quad modes: 7 x 7 settings, bass first, each ln of n0, n1, d0, d1 for the bass filter and then the
// treble one, in Q11. Printed by tools/tone_fit/quad.py. In the middle entry n must equal d, which is flat.
static const int16_t tone_quad[2][7][7][8] = {
    {   // Quad 33: treble across
        {   // bass -12
            {  -5469,   -963,  -2322,   1967,   4192,   5620,   7342,   5422 },
            {  -5287,   -782,  -1936,   2086,   5993,   6242,   7956,   6003 },
            {  -2951,    -59,    338,   2262,   6909,   6404,   7900,   6218 },
            {   -308,   1618,   2975,   2965,   7373,   6371,   7359,   6183 },
            {   1853,   3408,   5100,   4083,   7224,   5969,   6249,   5687 },
            {   2655,   4170,   6020,   4710,   5749,   4920,   3814,   4539 },
            {   2827,   4332,   6102,   4710,   3532,   3380,    227,   2485 },
        },
        {   // bass -8
            {  -3721,   -446,  -1544,   1312,   5127,   6534,   8282,   6409 },
            {  -3507,   -304,  -1325,   1389,   6580,   6761,   8550,   6624 },
            {  -2499,    146,   -259,   1607,   7673,   6826,   8653,   6684 },
            {   -715,   1209,   1514,   2224,   8312,   7025,   8305,   6837 },
            {   1738,   3098,   4016,   3625,   8084,   7168,   7131,   6941 },
            {   3082,   4326,   5384,   4710,   7896,   6894,   5954,   6638 },
            {   3160,   4465,   5394,   4711,   5064,   4404,   1771,   3883 },
        },
        {   // bass -4
            {  -3018,   -155,  -1907,    663,   5593,   7000,   8745,   6975 },
            {  -1775,    488,   -655,   1109,   7004,   7168,   8940,   7067 },
            {  -2189,    222,  -1067,    937,   8008,   7168,   8982,   7144 },
            {  -1944,    393,   -827,   1096,   8277,   7168,   8285,   7090 },
            {    -51,   1509,    906,   1976,   8601,   7128,   7483,   6876 },
            {   3163,   4015,   4252,   4169,   7986,   6646,   5991,   6507 },
            {   3201,   4117,   4303,   4198,   5239,   4418,   1919,   3972 },
        },
        {   // bass +0
            {  -1580,    638,  -1546,    567,   4133,   5597,   7273,   5751 },
            {   -523,   1416,   -547,   1364,   6895,   7147,   8838,   7172 },
            {  -2315,    202,  -2285,    200,   7970,   7135,   8940,   7168 },
            {  -2527,    233,  -2527,    233,   8270,   6764,   8270,   6764 },
            {  -2718,   -334,  -2788,   -309,   8688,   7168,   7702,   7113 },
            {   2079,   2689,   2055,   2755,   8686,   7243,   6692,   7195 },
            {   2661,   2804,   2731,   2970,   4986,   4274,   1724,   3849 },
        },
        {   // bass +4
            {  -1674,    875,  -2743,    124,   4736,   6181,   7907,   6389 },
            {   -880,   1076,  -1975,    380,   3715,   4162,   5666,   4503 },
            {  -2465,    641,  -3567,   -249,   6206,   5574,   7138,   5697 },
            {  -2537,    542,  -3600,   -313,   7648,   5813,   7685,   5886 },
            {  -2529,    243,  -3576,   -570,   5856,   4917,   4970,   4875 },
            {   1366,   1808,    281,   1455,   8698,   7070,   6697,   7096 },
            {   1246,   1763,    106,   1460,   6174,   4879,   2878,   4713 },
        },
        {   // bass +8
            {  -1834,   1288,  -3940,   -515,   2129,   3717,   5271,   4313 },
            {  -2223,   1216,  -4341,   -645,   1638,   2491,   3598,   3345 },
            {  -1913,   1211,  -3987,   -588,   4421,   4095,   5376,   4409 },
            {  -1871,   1229,  -3985,   -568,   6707,   5064,   6679,   5182 },
            {  -1858,   1177,  -3955,   -594,   6625,   4955,   5676,   5013 },
            {   -823,   1236,  -2916,   -227,   6921,   5567,   4958,   5582 },
            {    662,   1676,  -1527,    482,   8340,   6881,   4996,   6929 },
        },
        {   // bass +12
            {  -2589,   1994,  -5448,   -957,   1801,   3463,   4936,   4196 },
            {  -2017,   1993,  -4914,   -869,   1925,   2657,   3889,   3489 },
            {   -728,   2056,  -3757,   -523,   2954,   3186,   3936,   3767 },
            {   -471,   2117,  -3560,   -459,   4079,   2871,   4004,   3000 },
            {   -793,   2033,  -3896,   -588,   5522,   4134,   4522,   4128 },
            {   -871,   1994,  -3919,   -629,   6371,   4874,   4376,   4947 },
            {   -622,   2292,  -3700,   -346,   8709,   6989,   5418,   7274 },
        },
    },
    {   // Quad 34: tilt across
        {   // bass -9
            {   5312,   4695,   6062,   4704,   7008,   6545,   7746,   6715 },
            {   3020,   3606,   4080,   4149,   7297,   6499,   7866,   6530 },
            {    988,   2752,   2321,   3729,   7497,   6420,   7864,   6391 },
            {   -525,   2183,    991,   3478,   7542,   6284,   7685,   6280 },
            {  -1541,   1750,    169,   3337,   7434,   6062,   7372,   6129 },
            {  -2104,   1433,   -325,   3254,   7282,   5776,   6978,   5871 },
            {  -2448,   1191,   -694,   3225,   7162,   5461,   6563,   5538 },
        },
        {   // bass -6
            {   2806,   3379,   3539,   3355,   7624,   6704,   8312,   6726 },
            {    483,   2243,   1549,   2763,   8057,   6671,   8570,   6559 },
            {  -1427,   1456,    -90,   2419,   8273,   6662,   8594,   6575 },
            {  -2602,   1011,  -1129,   2248,   8356,   6612,   8464,   6602 },
            {  -3098,    795,  -1463,   2296,   8300,   6471,   8204,   6554 },
            {  -2974,    761,  -1201,   2455,   8045,   6236,   7714,   6361 },
            {  -2526,    738,   -655,   2617,   7642,   5924,   7041,   6018 },
        },
        {   // bass -3
            {      4,   1876,    742,   1907,   8345,   6883,   8990,   6678 },
            {  -2043,   1063,   -960,   1475,   8801,   6852,   9194,   6636 },
            {  -3553,    363,  -2380,   1180,   8998,   6926,   9206,   6793 },
            {  -4411,   -223,  -3229,    902,   9156,   6899,   9132,   6904 },
            {  -4405,   -120,  -3134,   1199,   9210,   6840,   9013,   6912 },
            {  -3810,    180,  -2209,   1645,   8912,   6710,   8494,   6796 },
            {  -2714,    565,   -856,   2149,   8209,   6448,   7520,   6509 },
        },
        {   // bass +0
            {  -3390,   1320,  -3648,    665,   8933,   7365,   9573,   7106 },
            {  -3762,    756,  -3935,    312,   9137,   7178,   9540,   6967 },
            {  -4520,    -15,  -4482,   -227,   9578,   7168,   9772,   7037 },
            {  -5386,  -1149,  -5386,  -1149,   9838,   7093,   9838,   7093 },
            {  -4757,   -527,  -4888,   -304,   9946,   7022,   9763,   7168 },
            {  -4004,      6,  -4056,    452,   9739,   6949,   9349,   7188 },
            {  -2643,   1209,  -2611,   1913,   8996,   7106,   8318,   7243 },
        },
        {   // bass +3
            {  -4568,    290,  -6357,  -2718,   9924,   8076,  10547,   7675 },
            {  -3502,    149,  -6041,  -2518,   9739,   7256,  10110,   6927 },
            {  -3685,   -148,  -6174,  -2661,  10253,   7168,  10441,   6963 },
            {  -5143,   -637,  -6599,  -3328,  10724,   7168,  10763,   7124 },
            {  -3771,   -600,  -6295,  -2748,  10182,   7038,  10011,   7168 },
            {  -3573,   -810,  -6099,  -2627,   9802,   6921,   9416,   7183 },
            {  -3305,   -863,  -5840,  -2351,  10725,   7921,  10091,   8302 },
        },
        {   // bass +6
            {  -3345,   1243,  -4917,  -2306,   8910,   7235,   9546,   6934 },
            {  -3573,    936,  -5111,  -2495,   9237,   7170,   9639,   6925 },
            {  -3864,    641,  -5311,  -2691,  10377,   7168,  10539,   6951 },
            {  -4149,    358,  -5473,  -2828,  12233,   7168,  12288,   7093 },
            {  -4052,    226,  -5548,  -2863,  10385,   7094,  10200,   7168 },
            {  -3948,    -23,  -5598,  -2950,   9394,   6995,   8980,   7168 },
            {  -3352,   -233,  -5411,  -2834,   9562,   6961,   8925,   7249 },
        },
        {   // bass +9
            {  -2295,   2222,  -3755,  -1746,   8705,   7170,   9359,   6950 },
            {  -2600,   1907,  -3995,  -1920,   9650,   7169,  10027,   6869 },
            {  -2813,   1693,  -4144,  -2004,  10433,   7168,  10598,   6939 },
            {  -3170,   1385,  -4324,  -2146,  12221,   7172,  12298,   7012 },
            {  -3155,   1351,  -4404,  -2178,   8820,   7168,   8501,   7076 },
            {  -3440,   1066,  -4546,  -2302,   7956,   6433,   7503,   6452 },
            {  -3693,    813,  -4687,  -2440,   8572,   6458,   7913,   6596 },
        },
    },
};

// What depends on the sample rate alone. Kept, because RP2040 computes it slowly.
static struct {
    float fs;
    struct { const float *shape; float w0, c[2], ln_prod, ln_sum; } end[2];   // bass, treble; corners relative to w0
    float x[TONE_PEAK_POINTS];      // tan^2 at the peak search's frequencies
} rate;

static void tone_rate(float fs) {
    if (rate.fs == fs) return;
    rate.fs = fs;
    const float k = 3.1415926535f / fs;
    for (int e = 0; e < 2; e++) {
        const float *shape = e ? tone_treble_shape[fs < 46000.0f ? 0 : (fs < 72000.0f ? 1 : 2)] : tone_bass_shape;
        float w0 = tanf(k * (e ? TONE_TREBLE_HZ : TONE_BASS_HZ)), *c = rate.end[e].c;
        for (int i = 0; i < 2; i++) {
            float t = tanf(k * shape[i]);
            c[i] = e ? w0 / t : t / w0;
        }
        rate.end[e].shape = shape;
        rate.end[e].w0 = w0;
        rate.end[e].ln_prod = logf(c[0] * c[1]);
        rate.end[e].ln_sum = logf(c[0] + c[1]);
    }
    for (int i = 0; i < TONE_PEAK_POINTS; i++) {
        float t = tanf(k * 20.0f * powf(1000.0f, (float)(i - TONE_PEAK_AUDIBLE) / (TONE_PEAK_POINTS - 1 - TONE_PEAK_AUDIBLE)));
        rate.x[i] = t * t;
    }
}

// One filter: K (s^2 + zs s + zp) / (s^2 + ps s + pp).
typedef struct { float k, zs, zp, ps, pp; } ToneCurve;

// From (S^2 + n1 S + n0) / (S^2 + d1 S + d0), S = s / w0 for bass and w0 / s for treble.
static void tone_section(ToneCurve *o, int e, float n0, float n1, float d0, float d1) {
    const float w0 = rate.end[e].w0;
    if (e) {
        o->k = n0 / d0;
        o->zs = n1 / n0 * w0;  o->zp = w0 * w0 / n0;
        o->ps = d1 / d0 * w0;  o->pp = w0 * w0 / d0;
    } else {
        o->k = 1.0f;
        o->zs = n1 * w0;  o->zp = n0 * w0 * w0;
        o->ps = d1 * w0;  o->pp = d0 * w0 * w0;
    }
}

// The filter for one end: its knob on the steep shelf plus Tilt on the gentle one, both in dB at that end.
static void tone_curve(ToneCurve *o, int e, float knob, float tilt) {
    const float ln_db = 0.05756462732f, ln_sqrt2 = 0.34657359028f;   // ln(10) / 40, ln(2) / 2
    const float *shape = rate.end[e].shape, *c = rate.end[e].c;
    float sq = knob * knob + tilt * tilt;
    float u = sq > 0.0f ? knob * knob / sq : 0.0f, w = sq > 0.0f ? knob * tilt / sq : 0.0f;
    float even[2], odd[2];   // swapping boost for cut swaps poles and zeros, so odd parts change sign
    for (int i = 0; i < 2; i++) {
        const float *m = tone_blend[e][i];
        even[i] = w * (m[0] + u * m[1] + w * m[2]);
        odd[i] = w * ((m[3] + u * m[5]) * knob + (m[4] + u * m[6]) * tilt) * (1.0f / 12.0f);
    }
    float r0 = expf(tilt * shape[2] * ln_db), r1 = expf(tilt * shape[3] * ln_db);
    float mid = expf(even[0] + (1.0f - u) * rate.end[e].ln_prod), side = expf(knob * ln_db + odd[0]) * r0 * r1;
    float n0 = mid * side, d0 = mid / side;
    mid = expf(even[1] + u * (ln_sqrt2 - rate.end[e].ln_sum));
    side = expf(0.5f * knob * ln_db + odd[1]);
    float n1 = (c[0] * r0 + c[1] * r1) * mid * side, d1 = (c[0] / r0 + c[1] / r1) * mid / side;
    tone_section(o, e, n0, n1, d0, d1);
}

// Both filters of a Quad mode. a and b are places in the table, 0 to 6.
static void tone_quad_curves(ToneCurve c[2], const int16_t t[7][7][8], float a, float b) {
    int i = a >= 5.0f ? 5 : (int)a, j = b >= 5.0f ? 5 : (int)b;
    a -= (float)i;
    b -= (float)j;
    float v[8];
    for (int q = 0; q < 8; q++) {
        float lo = (float)t[i][j][q] + (float)(t[i][j + 1][q] - t[i][j][q]) * b;
        float hi = (float)t[i + 1][j][q] + (float)(t[i + 1][j + 1][q] - t[i + 1][j][q]) * b;
        v[q] = expf((lo + (hi - lo) * a) * (1.0f / 2048.0f));
    }
    for (int e = 0; e < 2; e++) tone_section(&c[e], e, v[4 * e], v[4 * e + 1], v[4 * e + 2], v[4 * e + 3]);
}

static void tone_curves(ToneCurve c[2], const float db[3], uint8_t mode, float fs) {
    tone_rate(fs);
    if (mode == TONE_MODE_QUAD33) {
        tone_quad_curves(c, tone_quad[0], 3.0f + db[0] * 0.25f, 3.0f + db[1] * 0.25f);
    } else if (mode == TONE_MODE_QUAD34) {
        tone_quad_curves(c, tone_quad[1], 3.0f + db[0] * (1.0f / 3.0f), 3.0f + db[2]);
    } else {
        tone_curve(&c[0], 0, db[0], -db[2]);
        tone_curve(&c[1], 1, db[1], db[2]);
    }
}

// The squared gain of both filters: K^2 (x^2 + a x + b)(x^2 + ...) / (...), x = tan^2.
typedef struct { float kk, a[4], b[4]; } TonePower;

static float tone_power(const TonePower *p, float x) {
    float q[4];
    for (int j = 0; j < 4; j++) q[j] = x * (x + p->a[j]) + p->b[j];
    return p->kk * q[0] * q[1] / (q[2] * q[3]);
}

float tone_cut_db(const float db[3], uint8_t mode, float fs) {
    if (db[0] == 0.0f && db[1] == 0.0f && db[2] == 0.0f) return 0.0f;
    ToneCurve c[2];
    tone_curves(c, db, mode, fs);
    TonePower p = { .kk = c[1].k * c[1].k };
    for (int e = 0; e < 2; e++) {
        p.a[e] = c[e].zs * c[e].zs - 2.0f * c[e].zp;      p.b[e] = c[e].zp * c[e].zp;
        p.a[e + 2] = c[e].ps * c[e].ps - 2.0f * c[e].pp;  p.b[e + 2] = c[e].pp * c[e].pp;
    }
    // Quad 34's bass peaks at 20 Hz, so its search starts below. Standard puts 20 Hz itself at 0 dB.
    int first = mode == TONE_MODE_STANDARD ? TONE_PEAK_AUDIBLE : 0, top = first;
    float y[TONE_PEAK_POINTS];
    for (int i = first; i < TONE_PEAK_POINTS; i++) {
        y[i] = tone_power(&p, rate.x[i]);
        if (y[i] > y[top]) top = i;
    }
    float peak = y[top];
    if (top > first && top < TONE_PEAK_POINTS - 1) {
        // Look halfway to each neighbour, then take the top of a parabola through the three highest points.
        float z[5] = { y[top - 1], tone_power(&p, sqrtf(rate.x[top - 1] * rate.x[top])), peak,
                       tone_power(&p, sqrtf(rate.x[top] * rate.x[top + 1])), y[top + 1] };
        int m = z[1] > z[2] ? 1 : 2;
        if (z[3] > z[m]) m = 3;
        float d = z[m - 1] - z[m + 1], bend = 2.0f * z[m] - z[m - 1] - z[m + 1];
        peak = z[m] + (bend > 0.0f ? d * d / (8.0f * bend) : 0.0f);
    }
    return peak > 1.0f ? 4.342944819f * logf(peak) : 0.0f;
}

static void tone_filter(Filter *f, const ToneCurve *c, float lin) {
    memset(f, 0, sizeof(*f));
    float k = c->k * lin;
    f->bypass = k == 1.0f && c->zs == c->ps && c->zp == c->pp;
#if PICO_RP2350
    f->filter_type = FILTER_LOWSHELF;   // the generic SVF arm, which reads all of m0..m2
    f->use_svf = true;
    float g = sqrtf(c->pp);
    f->g = g;
    f->sva1 = 1.0f / (1.0f + c->ps + c->pp);
    f->sva2 = g * f->sva1;
    f->svm0 = k;
    f->svm1 = k * ((c->zs - c->ps) / g);
    f->svm2 = k * (c->zp / c->pp - 1.0f);
#else
    const float one = (float)(1 << FILTER_SHIFT);
    float d = 1.0f + c->ps + c->pp;   // divided by, not inverted: 0 dB must come out exact
    f->b0 = lrintf(k * ((1.0f + c->zs + c->zp) / d) * one);
    f->b2 = lrintf(k * ((1.0f - c->zs + c->zp) / d) * one);
    f->a2 = lrintf((1.0f - c->ps + c->pp) / d * one);
    // The poles sit near z = 1, so b1 and a1 come from the exact DC sums: rounding them alone bends the bass.
    f->b1 = lrintf(k * (4.0f * c->zp / d) * one) - f->b0 - f->b2;
    f->a1 = lrintf(4.0f * c->pp / d * one) - (1 << FILTER_SHIFT) - f->a2;
#endif
}

void tone_design(ToneSet *s, const float db[3], uint8_t mode, float cut_db, float fs) {
    ToneCurve c[2];
    tone_curves(c, db, mode, fs);
    // Treble runs first and takes its own boost off, so RP2040 coefficients stay below 2.3 and nothing passes full scale.
    float gain = cut_db > 0.0f ? expf(cut_db * -0.1151292546f) : 1.0f, boost = fmaxf(c[1].k, 1.0f);
    tone_filter(&s->f[0], &c[1], 1.0f / boost);
    tone_filter(&s->f[1], &c[0], gain * boost);
    s->flat = s->f[0].bypass && s->f[1].bypass;
    s->ramp = (uint16_t)(fs * 0.001f);
}

// ---------------------------------------------------------------------------
// Glide (spec 5.2). Main loop only.
// ---------------------------------------------------------------------------

static volatile bool settings_changed, settings_loaded;
static struct {
    float    db[3], cut_db;        // published: bass, treble, tilt and the cut, following lin
    float    lin[3];               // straight line toward the settings
    uint16_t output_mask;          // published mask
    uint8_t  mode;                 // published mode, the one db and lin belong to
    uint32_t frame, tick_us, flat_us;
    bool     running;
} glide = { .output_mask = TONE_DEFAULT_OUTPUT_MASK };

void tone_settings_changed(void) { settings_changed = true; }
void tone_settings_loaded(void)  { settings_loaded = true; }

static void tone_publish(float fs) {
    const ToneSet *cur = current_tone_set;
    ToneSet *next = cur == &tone_sets[0] ? &tone_sets[1] : &tone_sets[0];
    tone_design(next, glide.db, glide.mode, glide.cut_db, fs);
    next->output_mask = glide.output_mask;
    next->seq = cur->seq + 1;
    current_tone_set = next;
}

static float toward(float v, float target, float step) {
    return v < target ? fminf(v + step, target) : fmaxf(v - step, target);
}

static float ease(float v, float lin, bool arrived, float us) {
    v += (lin - v) * fminf(us / TONE_EASE_US, 1.0f);
    return arrived && fabsf(lin - v) < TONE_SETTLED_DB ? lin : v;
}

// What the knobs ask of a mode: zero for the knob it does not use, and no more than its table holds.
static void tone_want(float want[3], const ToneConfig *cfg, uint8_t mode) {
    want[0] = cfg->bass_db;
    want[1] = cfg->treble_db;
    want[2] = cfg->tilt_db;
    if (mode == TONE_MODE_QUAD33) want[2] = 0.0f;
    if (mode == TONE_MODE_QUAD34) {
        want[0] = clampf(want[0], -9.0f, 9.0f);
        want[1] = 0.0f;
        want[2] = clampf(want[2], -3.0f, 3.0f);
    }
}

static bool glide_flat(void) {
    return glide.db[0] == 0.0f && glide.db[1] == 0.0f && glide.db[2] == 0.0f && glide.cut_db == 0.0f;
}

void tone_service(float fs) {
    if (!glide.running && !settings_changed && !settings_loaded) return;
    // Cleared before the settings are read, so a write that lands meanwhile is not lost.
    bool loaded = settings_loaded;
    settings_changed = settings_loaded = false;
    uint32_t now = time_us_32();
    ToneConfig cfg = tone_config;
    float want[3];
    tone_want(want, &cfg, loaded ? cfg.mode : glide.mode);
    if (!cfg.enabled) want[0] = want[1] = want[2] = 0.0f;

    if (loaded) {
        glide.running = false;
        for (int i = 0; i < 3; i++) glide.db[i] = glide.lin[i] = want[i];
        glide.mode = cfg.mode;
        glide.cut_db = tone_cut_db(want, glide.mode, fs);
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

    bool was_flat = glide_flat(), switched = false;
    if (glide.output_mask != cfg.output_mask || glide.mode != cfg.mode) {
        // Mask and mode change only while the sound is flat, so no output steps.
        if (was_flat && now - glide.flat_us >= TONE_FLAT_HOLD_US) {
            glide.output_mask = cfg.output_mask;
            glide.mode = cfg.mode;
        }
        switched = glide.mode == cfg.mode && glide.output_mask == cfg.output_mask;
        want[0] = want[1] = want[2] = 0.0f;   // the knobs follow from the next step on
    }
    us = fminf(us, TONE_STEP_MAX_US);
    const float step = us * tone_glide_db_us[glide.mode];
    bool arrived = true, settled = true;
    for (int i = 0; i < 3; i++) {
        glide.lin[i] = toward(glide.lin[i], want[i], step);
        glide.db[i] = ease(glide.db[i], glide.lin[i], glide.lin[i] == want[i], us);
        arrived &= glide.lin[i] == want[i];
        settled &= glide.db[i] == want[i];
    }
    // Eased from the straight lines, the cut is about what the eased knobs need at the least: 0 dB holds mid-glide.
    float cut = tone_cut_db(glide.lin, glide.mode, fs);
    glide.cut_db = ease(glide.cut_db, cut, arrived, us);
    bool flat = glide_flat();
    if (!was_flat && flat) glide.flat_us = now;
    glide.running = !settled || !arrived || glide.cut_db != cut || glide.output_mask != cfg.output_mask
                 || glide.mode != cfg.mode || switched;
    if (!(was_flat && flat) || glide.output_mask != current_tone_set->output_mask) tone_publish(fs);
}

// ---------------------------------------------------------------------------
// Audio path
// ---------------------------------------------------------------------------

#if PICO_RP2350
// Run one filter while its mix and poles move toward t, which it reaches in left samples.
static inline __attribute__((always_inline))
void tone_ramp(Filter * __restrict f, const Filter * __restrict t, float * __restrict buf, uint32_t n, uint32_t left) {
    const float inv = 1.0f / (float)left;
    float A1_0 = f->sva1 + f->sva1, a2_0 = f->sva2, g_0 = f->g;
    const float p0 = (t->sva1 + t->sva1 - A1_0) * inv, p1 = (t->sva2 - a2_0) * inv, p2 = (t->g - g_0) * inv;
    float m0_0 = f->svm0, m1_0 = f->svm1, m2_0 = f->svm2;
    const float d0 = (t->svm0 - m0_0) * inv, d1 = (t->svm1 - m1_0) * inv, d2 = (t->svm2 - m2_0) * inv;
    float h1_0 = 0.5f * f->svic1eq, ic2_0 = f->svic2eq, v1_0, v2_0, v3_0, gv_0;
    for (uint32_t i = 0; i < n; i++) {
        float x = buf[i];
        m0_0 += d0; m1_0 += d1; m2_0 += d2;
        A1_0 += p0; a2_0 += p1; g_0 += p2;
        SVF_SHELF(x, buf[i], 0)
    }
    f->sva1 = 0.5f * A1_0; f->sva2 = a2_0; f->g = g_0;
    f->svm0 = m0_0; f->svm1 = m1_0; f->svm2 = m2_0;
    SVF_STORE(f, 0)
}

static inline void tone_set_flat(Filter *f)  { f->svm0 = 1.0f; f->svm1 = f->svm2 = 0.0f; }
static inline void tone_finish(Filter * __restrict f, const Filter * __restrict t) {
    f->sva1 = t->sva1; f->sva2 = t->sva2; f->g = t->g;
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
