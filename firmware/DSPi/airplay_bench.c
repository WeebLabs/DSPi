/*
 * airplay_bench.c: see airplay_bench.h. Bench-only statics; production overlays the RSA scratch
 * on the empty AirPlay ring ("AirPlay crypto (stage 3)" in current_architecture.md).
 */
#include "airplay_bench.h"

#include <string.h>
#include "bg_job.h"
#include "wireless.h"
#include "airplay.h"
#include "radio/net_ip.h"
#include "radio/ap_aes.h"
#include "radio/ap_rsa.h"
#define AP_KEY_BENCH_VECTORS
#include "airplay_key.h"

#define STEP_US       100u   // airplay_plan.md: no crypto step past about 100 us
#define AES_PKT       1408u  // one AirPlay audio payload
#define AES_PKTS      32u
#define AES_UNIT_BLK  2u   // about 20 us on RP2040, so a step stays near STEP_US

static union {
    ApRsaWork w;
    struct { ApAes128 k; uint8_t buf[AES_PKT]; } aes;
} s_scr;
static ap_limb s_io[AP_IO_LIMBS];
static ApRsa s_rsa;
static ApBenchResult s_res;
static uint32_t s_t_start, s_last_step, s_passes0, s_aes_cpu;
static uint16_t s_aes_pkt, s_aes_blk;
static uint8_t s_iv[16];

static bool bench_step(void *ctx, uint32_t deadline_us);
static BgJob s_job;   // filled at the first start, so it stays out of .data

static uint32_t now_us(void) { return time_us_32(); }

static void aes_fill(void) {
    for (unsigned i = 0; i < AES_PKT; i++) s_scr.aes.buf[i] = (uint8_t)i;
    memset(s_iv, 0, sizeof s_iv);
}

static void put_worst(uint16_t *w, uint32_t us) {
    if (us > *w) *w = us > 0xFFFFu ? 0xFFFFu : (uint16_t)us;
}

// One unit is AES_UNIT_BLK blocks (one in mode UNIT1); only the decrypt calls count toward the AES
// rate. The estimate restarts each step and covers the packet-boundary work unless mode OLD_EST.
static bool aes_step(uint32_t deadline_us) {
    uint8_t mode = net_big_prof.mode;
    uint16_t blk = (mode & AP_BENCH_MODE_UNIT1) ? 1u : AES_UNIT_BLK;
    uint32_t est = 0;
    bool first = true;
    do {
        uint32_t t0 = time_us_32();
        ap_aes128_cbc_dec(&s_scr.aes.k, s_iv, s_scr.aes.buf + 16u * s_aes_blk, blk);
        uint32_t t1 = time_us_32(), el = t1 - t0;
        s_aes_cpu += el;
        s_res.units++;
        s_aes_blk += blk;
        bool end = false;
        if (s_aes_blk >= AES_PKT / 16u) {
            if (s_aes_pkt == 0) {
                uint32_t sum = 0;
                for (unsigned i = 0; i < AES_PKT; i += 4)
                    sum += (uint32_t)s_scr.aes.buf[i] | (uint32_t)s_scr.aes.buf[i + 1] << 8 |
                           (uint32_t)s_scr.aes.buf[i + 2] << 16 | (uint32_t)s_scr.aes.buf[i + 3] << 24;
                s_res.aes_check = sum;
            }
            s_aes_blk = 0;
            if (++s_aes_pkt >= AES_PKTS) end = true;
            else aes_fill();
            put_worst(&s_res.edge_worst, time_us_32() - t1);
        }
        uint32_t unit = time_us_32() - t0;
        put_worst(first ? &s_res.unit_first_worst : &s_res.unit_worst, unit);
        first = false;
        if (end) return true;
        uint32_t e = (mode & AP_BENCH_MODE_OLD_EST) ? el : unit;
        if (e > est) est = e;
    } while (!bg_out_of_time(deadline_us, est));
    return false;
}

static void finish(uint32_t t_end) {
    s_res.wall_us = t_end - s_t_start;
    s_res.passes = wireless_passes - s_passes0;
    if (s_res.op == AP_BENCH_AES) {
        uint32_t bytes = AES_PKT * AES_PKTS;
        s_res.aes_bytes_per_s = s_aes_cpu ? (uint32_t)((uint64_t)bytes * 1000000u / s_aes_cpu) : 0;
        s_res.aes_ns_per_1408 = (uint32_t)((uint64_t)s_aes_cpu * 1000u / AES_PKTS);
        s_res.ok = 1;
        s_res.state = AP_RSA_DONE;
        return;
    }
    s_res.units = s_rsa.units;
    s_res.err = s_rsa.err;
    s_res.state = s_rsa.state;
    if (s_res.op == AP_BENCH_SIGN)
        s_res.ok = memcmp(ap_rsa_bytes(&s_rsa), ap_key_bench_sig, AP_RSA_BYTES) == 0;
    else
        s_res.ok = s_rsa.state == AP_RSA_DONE && memcmp(s_rsa.key_out, ap_key_bench_aes, 16) == 0;
}

static bool bench_step(void *ctx, uint32_t deadline_us) {
    (void)ctx;
    uint32_t t0 = time_us_32();
    if (s_res.steps) {
        uint32_t gap = t0 - s_last_step;
        if (gap > s_res.worst_gap_us) s_res.worst_gap_us = gap > 0xFFFFu ? 0xFFFFu : (uint16_t)gap;
    }
    s_last_step = t0;
    uint32_t dl = t0 + STEP_US;
    if ((int32_t)(deadline_us - dl) < 0) dl = deadline_us;
    bool done = s_res.op == AP_BENCH_AES ? aes_step(dl) : ap_rsa_step(&s_rsa, dl) != AP_RSA_BUSY;
    uint32_t t1 = time_us_32(), el = t1 - t0;
    s_res.cpu_us += el;
    s_res.steps++;
    if (el > s_res.worst_step_us) s_res.worst_step_us = el > 0xFFFFu ? 0xFFFFu : (uint16_t)el;
    if (el > STEP_US && s_res.over_100 < 0xFFFFu) s_res.over_100++;
    if (done) finish(t1);
    return done;
}

int airplay_bench_start(uint8_t op) {
    if (bg_job_active(&s_job) || op < AP_BENCH_SIGN || op > AP_BENCH_AES) return -1;
    s_job.id = BG_JOB_AIRPLAY_RSA;
    s_job.step = bench_step;
    bg_job_register(&s_job);
    memset(&s_res, 0, sizeof s_res);
    s_res.op = op;
    s_res.state = AP_RSA_BUSY;
    if (op == AP_BENCH_AES) {
        ap_aes128_dec_key(&s_scr.aes.k, ap_key_bench_aes);
        s_aes_pkt = s_aes_blk = 0;
        s_aes_cpu = 0;
        aes_fill();
    } else {
        ap_rsa_init(&s_rsa, airplay_key(), &s_scr.w, s_io, now_us);
        int e = op == AP_BENCH_SIGN ? ap_rsa_sign_begin(&s_rsa, ap_key_bench_msg, sizeof ap_key_bench_msg)
                                    : (memcpy(ap_rsa_bytes(&s_rsa), ap_key_bench_oaep, AP_RSA_BYTES),
                                       ap_rsa_oaep_begin(&s_rsa));
        if (e) {
            s_res.state = AP_RSA_FAIL;
            s_res.err = (uint8_t)e;
            return -1;
        }
    }
    s_passes0 = wireless_passes;
    s_t_start = time_us_32();
    bg_job_start(&s_job);
    return 0;
}

const ApBenchResult *airplay_bench_result(void) { return &s_res; }
