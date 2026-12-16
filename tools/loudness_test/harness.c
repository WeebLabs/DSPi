// Checks loudness.c coefficients and kernel against a double-precision model of the shelf design and the
// ISO 226 target, and drives its update state machine.
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "loudness.h"
#include "bg_job.h"

static BgJob *job;
void bg_job_register(BgJob *j) { job = j; }

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

// ISO 226:2003 Table 1.
static const double F[29]  = { 20, 25, 31.5, 40, 50, 63, 80, 100, 125, 160, 200, 250, 315, 400, 500, 630, 800,
                               1000, 1250, 1600, 2000, 2500, 3150, 4000, 5000, 6300, 8000, 10000, 12500 };
static const double AF[29] = { .532, .506, .480, .455, .432, .409, .387, .367, .349, .330, .315, .301, .288, .276,
                               .267, .259, .253, .250, .246, .244, .243, .243, .243, .242, .242, .245, .254, .271, .301 };
static const double LU[29] = { -31.6, -27.2, -23.0, -19.1, -15.9, -13.0, -10.3, -8.1, -6.2, -4.5, -3.1, -2.0, -1.1,
                               -.4, 0, .3, .5, 0, -2.7, -4.1, -1.0, 1.7, 2.5, 1.2, -2.1, -7.1, -11.2, -10.7, -3.1 };
static const double TF[29] = { 78.5, 68.7, 59.5, 51.1, 44.0, 37.5, 31.5, 26.5, 22.1, 17.9, 14.4, 11.4, 8.6, 6.2, 4.4,
                               3.0, 2.2, 2.4, 3.5, 1.7, -1.3, -4.2, -6.0, -5.4, -1.5, 6.0, 12.6, 13.9, 12.3 };
static double iso_spl(int i, double ph) {
    double af = 4.47e-3 * (pow(10, .025 * ph) - 1.15) + pow(.4 * pow(10, (TF[i] + LU[i]) / 10 - 9), AF[i]);
    return 10 / AF[i] * log10(af) - LU[i] + 94;
}
static double eff_phon(int idx, double spl) { double e = spl + idx - 60; return e < 20 ? 20 : e > spl ? spl : e; }
static double iso_comp(int i, int idx, double spl, double inten) {
    double e = eff_phon(idx, spl);
    if (e >= spl) return 0;
    return ((iso_spl(i, e) - iso_spl(i, spl)) - (e - spl)) * inten / 100;
}

// The intended design: RBJ shelves, gains from the ISO anchors (low at 31.5 Hz x 1.15, high at 12.5 kHz capped at 12 dB).
static bool model_treble = true;   // the treble flag the model expects; false leaves the bass shelf only
static double model_gain(int shelf, int idx, double spl, double inten) {
    if (shelf == 0) return 1.15 * iso_comp(2, idx, spl, inten);
    if (!model_treble) return 0;
    double g = iso_comp(28, idx, spl, inten);
    return g > 12 ? 12 : g;
}
static double rbj_db(double f, double fc, double q, double gdb, int high, double fs) {
    if (fabs(gdb) < 0.01) return 0;
    double A = pow(10, gdb / 40), w = 2 * M_PI * fc / fs, c = cos(w), al = sin(w) / (2 * q), sA = 2 * sqrt(A) * al;
    double b0, b1, b2, a0, a1, a2;
    if (high) { b0 = A*((A+1)+(A-1)*c+sA); b1 = -2*A*((A-1)+(A+1)*c); b2 = A*((A+1)+(A-1)*c-sA);
                a0 = (A+1)-(A-1)*c+sA; a1 = 2*((A-1)-(A+1)*c); a2 = (A+1)-(A-1)*c-sA; }
    else      { b0 = A*((A+1)-(A-1)*c+sA); b1 = 2*A*((A-1)-(A+1)*c); b2 = A*((A+1)-(A-1)*c-sA);
                a0 = (A+1)+(A-1)*c+sA; a1 = -2*((A-1)+(A+1)*c); a2 = (A+1)+(A-1)*c-sA; }
    double complex z = cexp(-I * 2 * M_PI * f / fs);
    return 20 * log10(cabs((b0 + b1*z + b2*z*z) / (a0 + a1*z + a2*z*z)));
}
static double model_db(double f, int idx, double spl, double inten, double fs) {
    return rbj_db(f, 120, 0.4, model_gain(0, idx, spl, inten), 0, fs) +
           rbj_db(f, 10000, 1.0, model_gain(1, idx, spl, inten), 1, fs);
}

// Response of one shelf as the firmware stored it.
static double coeff_db(const LoudnessCoeffs *c, int high, double f, double fs) {
    if (c->bypass) return 0;
    double w = 2 * M_PI * f / fs;
#if PICO_RP2350
    // H = m0 + m1*s/(s^2+ks+1) + m2/(s^2+ks+1), s = j*tan(w/2)/g.  k comes from sva1, the pole coefficient
    // the kernel runs; a mismatch with sva2 or the mix coefficients returns a huge error.
    double k = (1.0 / c->sva1 - 1.0) / c->g - c->g;
    double A = high ? sqrt(c->svm0) : sqrt(c->svm2 + 1.0);
    double k_mix = high ? c->svm1 / ((1.0 - A) * A) : c->svm1 / (A - 1.0);
    if (fabs(c->sva2 - c->g * c->sva1) > 1e-6 * fabs(c->sva2) || fabs(k_mix - k) > 2e-3 * k) return 1e3;
    double complex s = I * tan(w / 2) / c->g, d = s * s + k * s + 1;
    return 20 * log10(cabs(c->svm0 + c->svm1 * s / d + c->svm2 / d));
#else
    double q = 1.0 / (1 << 28);
    double complex z = cexp(-I * w);
    return 20 * log10(cabs((c->b0 * q + c->b1 * q * z + c->b2 * q * z * z) / (1 + c->a1 * q * z + c->a2 * q * z * z)));
#endif
}
static double pair_db(const LoudnessCoeffs *p, double f, double fs) { return coeff_db(&p[0], 0, f, fs) + coeff_db(&p[1], 1, f, fs); }

// Worst deviation of a stored pair from the double model, over the ISO frequencies plus 16 and 20 kHz.
static double model_err(const LoudnessCoeffs *p, int idx, double spl, double inten, double fs) {
    static const double extra[2] = { 16000, 20000 };
    double worst = 0;
    for (int i = 0; i < 31; i++) {
        double f = i < 29 ? F[i] : extra[i - 29];
        if (f >= fs / 2) continue;
        double e = fabs(pair_db(p, f, fs) - model_db(f, idx, spl, inten, fs));
        if (e > worst) worst = e;
    }
    return worst;
}
// RP2040 Q28 coefficients reach about 0.11 dB at 20 Hz with 32 dB of boost at 96 kHz; float stays near 0.
#if PICO_RP2350
#define MODEL_TOL_DB 0.02
#else
#define MODEL_TOL_DB 0.15
#endif
static bool matches(const LoudnessCoeffs *p, int idx, double spl, double inten, double fs) {
    return p && model_err(p, idx, spl, inten, fs) < MODEL_TOL_DB;
}

// Runs the real kernel on a -40 dBFS sine (integer Hz, 1 s window, so whole cycles) after 0.5 s of settling.
// Returns the gain in dB and, through dc_db, the output mean in dBFS.
#if PICO_RP2350
typedef float sample_t;
#define FS_SCALE 1.0
#else
typedef int32_t sample_t;
#define FS_SCALE (double)(1 << 28)
#endif
static double kernel_gain_db(const LoudnessCoeffs *p, double f, double fs, double *dc_db) {
    LoudnessOutputState st;
    memset(&st, 0, sizeof st);
    long settle = (long)(fs / 2), meas = (long)fs;
    double re = 0, im = 0, sum = 0;
    sample_t blk[16];
    for (long n0 = 0; n0 < settle + meas; n0 += 16) {
        for (int k = 0; k < 16; k++) {
            double v = 0.01 * sin(2 * M_PI * f * (n0 + k) / fs) * FS_SCALE;
#if PICO_RP2350
            blk[k] = (float)v;
#else
            blk[k] = (int32_t)lrint(v);
#endif
        }
        loudness_process_output_block(p, &st, blk, 16);
        for (int k = 0; k < 16; k++) {
            long n = n0 + k;
            if (n < settle) continue;
            double y = blk[k] / FS_SCALE, ph = 2 * M_PI * f * n / fs;
            re += y * cos(ph); im += y * sin(ph); sum += y;
        }
    }
    if (dc_db) *dc_db = 20 * log10(fabs(sum / meas) + 1e-30);
    return 20 * log10(2 * sqrt(re * re + im * im) / meas / 0.01);
}

// Firmware state and main loop, as main.c / usb_audio.c drive loudness.c.
static struct { bool en, treble; uint8_t idx; float spl, inten, rate; bool pending; } fw;
static int jobs_run;
static void set_vol(uint8_t i) { fw.idx = i; if (fw.en) fw.pending = true; }
static void set_en(bool e)     { fw.en = e; fw.pending = true; }
static void set_spl(float v)   { fw.spl = v; fw.pending = true; }
static void set_int(float v)   { fw.inten = v; fw.pending = true; }
static void set_rate(float v)  { fw.rate = v; fw.pending = true; }
static void set_treble(bool t) { fw.treble = t; fw.pending = true; }
static void main_pass(void) {
    if (fw.pending) {
        fw.pending = false;
        loudness_update_begin(fw.en, fw.idx, fw.spl, fw.inten, fw.treble, fw.rate);
    }
    if (job && job->active) {
        const LoudnessCoeffs *before = current_loudness_coeffs;
        if (job->step(job->ctx, 0)) job->active = false;
        jobs_run++;
        CHECK(before == NULL || current_loudness_coeffs != before, "published buffer was rewritten in place");
    }
}
static void settle_and_check(const char *what) {
    main_pass(); main_pass();
    CHECK(!fw.pending && !(job && job->active), "%s: did not settle", what);
    if (!fw.en) { CHECK(current_loudness_coeffs == NULL, "%s: not NULL while disabled", what); return; }
    model_treble = fw.treble;
    CHECK(fw.treble || current_loudness_coeffs[1].bypass, "%s: treble shelf not bypassed while off", what);
    CHECK(matches(current_loudness_coeffs, fw.idx, fw.spl, fw.inten, fw.rate),
          "%s: idx %d spl %g int %g rate %g differs from model", what, fw.idx, fw.spl, fw.inten, fw.rate);
}

int main(void) {
    static const float spls[] = { 40, 60, 87, 100 }, ints[] = { 0, 50, 100, 200 }, rates[] = { 44100, 48000, 96000 };
    int ok_n = 0, total = 0;
    double worst = 0;
    for (unsigned s = 0; s < 4; s++) for (unsigned i = 0; i < 4; i++) for (unsigned r = 0; r < 3; r++)
        for (int v = 0; v < LOUDNESS_VOL_STEPS; v++) {
            loudness_update_now(true, (uint8_t)v, spls[s], ints[i], true, rates[r]);
            double e = current_loudness_coeffs ? model_err(current_loudness_coeffs, v, spls[s], ints[i], rates[r]) : 99;
            bool ok = e < MODEL_TOL_DB;
            CHECK(ok, "now: idx %d spl %g int %g rate %g off model by %.3f dB", v, spls[s], ints[i], rates[r], e);
            if (e > worst) worst = e;
            ok_n += ok; total++;
        }
    printf("matches model: %d/%d (vol x spl x intensity x rate), worst %.4f dB\n", ok_n, total, worst);

    // The design itself against ISO 226 at 100 % and 48 kHz: guards a future retune from regressing the fit.
    static const int cases[][2] = { { 87, -10 }, { 87, -20 }, { 87, -30 }, { 87, -40 }, { 75, -20 }, { 75, -35 }, { 45, -20 }, { 45, -30 } };
    double iso_worst = 0;
    for (unsigned c = 0; c < 8; c++) {
        int idx = 60 + cases[c][1];
        loudness_update_now(true, (uint8_t)idx, cases[c][0], 100, true, 48000);
        for (int i = 0; i < 29; i++) {
            double e = fabs(pair_db(current_loudness_coeffs, F[i], 48000) - iso_comp(i, idx, cases[c][0], 100));
            if (e > iso_worst) iso_worst = e;
        }
    }
    printf("ISO 226 fit, worst over 8 cases: %.2f dB\n", iso_worst);
    CHECK(iso_worst < 1.8, "ISO 226 fit regressed: %.2f dB", iso_worst);

    // Kernel in the time domain: gain against the model, and the DC the RP2040 fixed-point loop leaves.
    static const int kidx[] = { 1, 20, 40 };
    static const float kspl[] = { 87, 100 }, kint[] = { 100, 200 }, krate[] = { 48000, 96000 };
    static const double kf[] = { 50, 1000, 12500 };
    double kworst = 0, dcworst = -300;
    for (unsigned a = 0; a < 3; a++) for (unsigned b = 0; b < 2; b++) for (unsigned c = 0; c < 2; c++) for (unsigned d = 0; d < 2; d++) {
        loudness_update_now(true, (uint8_t)kidx[a], kspl[b], kint[c], true, krate[d]);
        for (unsigned e = 0; e < 3; e++) {
            double dc, g = kernel_gain_db(current_loudness_coeffs, kf[e], krate[d], &dc);
            double err = fabs(g - model_db(kf[e], kidx[a], kspl[b], kint[c], krate[d]));
            CHECK(err < 0.2, "kernel: idx %d spl %g int %g rate %g f %g off model by %.3f dB", kidx[a], kspl[b], kint[c], krate[d], kf[e], err);
            CHECK(dc < -90, "kernel: idx %d spl %g int %g rate %g f %g DC %.1f dBFS", kidx[a], kspl[b], kint[c], krate[d], kf[e], dc);
            if (err > kworst) kworst = err;
            if (dc > dcworst) dcworst = dc;
        }
    }
    printf("kernel: worst gain error %.3f dB, worst DC %.1f dBFS\n", kworst, dcworst);

    // Bass only: the treble shelf is bypassed and the kernel passes 12.5 kHz at the bass shelf's own gain there.
    model_treble = false;
    loudness_update_now(true, 10, 87, 200, false, 96000);
    CHECK(current_loudness_coeffs[1].bypass, "treble off: high shelf not bypassed");
    CHECK(matches(current_loudness_coeffs, 10, 87, 200, 96000), "treble off: differs from bass-only model");
    double g12 = kernel_gain_db(current_loudness_coeffs, 12500, 96000, NULL);
    CHECK(fabs(g12 - model_db(12500, 10, 87, 200, 96000)) < 0.2, "treble off: kernel 12.5 kHz gain %.3f dB", g12);
    CHECK(loudness_wire_enable(false, false) == 0 && loudness_wire_enable(true, true) == 1 &&
          loudness_wire_enable(true, false) == 3, "wire enable byte encoding");
    model_treble = true;

    fw.en = true; fw.treble = true; fw.idx = 30; fw.spl = 87; fw.inten = 100; fw.rate = 48000;
    loudness_update_now(fw.en, fw.idx, fw.spl, fw.inten, fw.treble, fw.rate);
    CHECK(matches(current_loudness_coeffs, 30, 87, 100, 48000), "boot publish");

    set_vol(10); settle_and_check("volume change");
    set_vol(20); main_pass(); set_vol(25); settle_and_check("volume change while pending");
    jobs_run = 0;
    for (int v = 0; v <= 60; v++) set_vol((uint8_t)v);
    set_vol(5); settle_and_check("burst");
    CHECK(jobs_run == 1, "burst ran %d computes, want 1", jobs_run);
    set_vol(40); main_pass(); for (int v = 0; v < 50; v++) set_vol((uint8_t)v); settle_and_check("burst across a compute");
    set_spl(60); settle_and_check("ref SPL change");
    set_int(200); settle_and_check("intensity change");
    set_rate(96000); settle_and_check("rate change");
    set_spl(100); set_int(50); set_rate(44100); set_vol(3); settle_and_check("all at once");
    set_en(false); settle_and_check("disable");
    jobs_run = 0; set_vol(55); set_spl(40); settle_and_check("changes while disabled");
    CHECK(jobs_run == 0, "computed while disabled");
    set_en(true); settle_and_check("enable");
    set_vol(12); main_pass(); set_en(false); settle_and_check("disable with compute pending");
    set_vol(33); set_en(true); set_en(false); set_en(true); settle_and_check("toggle burst");
    for (int k = 0; k < 7; k++) { set_vol((uint8_t)(k * 9)); settle_and_check("alternating buffers"); }
    set_treble(false); settle_and_check("treble off");
    set_vol(20); settle_and_check("volume change, treble off");
    set_en(false); settle_and_check("disable, treble off");
    set_en(true); settle_and_check("enable keeps treble off");
    set_treble(true); settle_and_check("treble back on");

    printf("%s: %d checks, %d failed\n", fails ? "FAIL" : "PASS", checks, fails);
    return fails != 0;
}
