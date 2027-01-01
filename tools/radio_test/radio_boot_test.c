/*
 * radio_boot_test.c: boot state machine and service against fake_radio.c.
 *   radio_boot_test [fw.bin clm.bin nvram.bin btfw.bin]   (real blobs optional)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bt_snoop.h"
#include "fake_radio.h"
#include "radio_boot.h"
#include "../crc32.h"
#include "test_util.h"
#ifdef DSPI_BT_DUO
#include "bt_duo.h"
#endif

#define PASS_US        80.0
#define CALL_BUDGET_US 100.0   // slice 60 us + one backplane access (about 25 us) + margin
#define BT_CALL_BUDGET_US 250u // bt_ctl_poll(): slice 60 us + a read-modify-write patch unit

static FakeRadio F;
static RadioBoot RB;
static RadioBlobs g_blobs;
static double g_worst_call;      // longest radio_boot_poll() while booting, this run

// ---- blobs ----

static uint8_t *syn_fw, *syn_clm, *syn_nvram;
static uint32_t syn_fw_len = 6001, syn_clm_len = 984, syn_nvram_len;
static uint8_t syn_bt[640];
static uint32_t syn_bt_len;

static void bt_rec(uint32_t *o, uint8_t cnt, uint16_t addr, uint8_t type, const uint8_t *d) {
    uint8_t *p = syn_bt + *o;
    p[0] = cnt;
    p[1] = (uint8_t)(addr >> 8);
    p[2] = (uint8_t)addr;
    p[3] = type;
    memcpy(p + 4, d, cnt);
    *o += 4u + cnt;
}

// Unaligned starts and ends, a shared word between two records, a 4 KB crossing and
// contiguous records that merge into one write.
static void make_synthetic_bt(void) {
    static const char ver[] = "SYNTHETIC_BT_PATCH_FOR_HOST_TESTS";
    uint8_t d[251];
    for (int i = 0; i < 251; i++) d[i] = (uint8_t)(i * 29 + 3);
    syn_bt[0] = (uint8_t)sizeof ver;
    memcpy(syn_bt + 1, ver, sizeof ver);
    uint32_t o = 1u + sizeof ver;
    uint32_t count_at = o++;
    static const uint8_t up21[2] = { 0x00, 0x21 }, up0d[2] = { 0x00, 0x0D }, up20[2] = { 0x00, 0x20 };
    bt_rec(&o, 2, 0, 4, up21);
    bt_rec(&o, 7, 0xE001, 0, d);
    bt_rec(&o, 98, 0xE008, 0, d + 7);
    bt_rec(&o, 5, 0xE06B, 0, d + 105);
    bt_rec(&o, 40, 0xEFF0, 0, d + 111);
    bt_rec(&o, 2, 0, 4, up0d);
    bt_rec(&o, 251, 0x0203, 0, d);
    bt_rec(&o, 2, 0x02FE, 0, d + 151);
    bt_rec(&o, 2, 0, 4, up20);
    bt_rec(&o, 4, 0x38D4, 0, d + 200);
    static const uint8_t end[4] = { 0, 0, 0, 1 };
    memcpy(syn_bt + o, end, 4);
    syn_bt_len = o + 4u;
    syn_bt[count_at] = 11;
}

static void make_synthetic(void) {
    uint32_t x = 0x12345678u;
    syn_fw = malloc(syn_fw_len);
    for (uint32_t i = 0; i < syn_fw_len; i++) {
        x = x * 1664525u + 1013904223u;
        syn_fw[i] = (uint8_t)(x >> 24);
    }
    syn_clm = malloc(syn_clm_len);
    for (uint32_t i = 0; i < syn_clm_len; i++) syn_clm[i] = (uint8_t)(i * 13 + 1);
    static const char nv[] = "xtalfreq=37400\0boardflags=0x00404001\0ccode=ALL\0macaddr=00:A0:50:b5:59:5e\0";
    syn_nvram_len = sizeof nv;          // keeps the final NUL: double NUL at the end
    syn_nvram = malloc(syn_nvram_len);
    memcpy(syn_nvram, nv, syn_nvram_len);
}

static uint8_t *load(const char *path, uint32_t *len) {
    FILE *fp = fopen(path, "rb");
    if (!fp) return NULL;
    fseek(fp, 0, SEEK_END);
    long n = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    uint8_t *p = malloc(n > 0 ? (size_t)n : 1);
    if (n <= 0 || fread(p, 1, (size_t)n, fp) != (size_t)n) {
        fclose(fp);
        free(p);
        return NULL;
    }
    fclose(fp);
    *len = (uint32_t)n;
    return p;
}

// ---- harness ----

static BtSnoop g_snoop;
static void snoop_hook(uint8_t dir, uint8_t type, const uint8_t *p, uint16_t n, uint32_t now_us) {
    bt_snoop_add(&g_snoop, dir, type, p, n, now_us);
}

static void setup(const RadioBlobs *b) {
    if (F.ram) fake_free(&F);
    fake_init(&F);
    g_blobs = *b;
    F.expect_fw = b->fw;
    F.expect_fw_len = b->fw_len;
    F.expect_btfw = b->btfw;
    F.expect_btfw_len = b->btfw_len;
    radio_boot_init(&RB, &fake_ops, &F, &g_blobs);
    RB.bt.snoop = snoop_hook;
    bt_snoop_clear(&g_snoop);
}

static RadioState pass(void) {
    bool booting = RB.state == RADIO_STATE_BOOTING;
    double t0 = F.now;
    RadioState st = radio_boot_poll(&RB);
    double dt = F.now - t0;
    if (booting && dt > g_worst_call) g_worst_call = dt;
    fake_advance(&F, PASS_US);
    return st;
}

static RadioState boot(bool verify) {
    g_worst_call = 0;
    radio_boot_restart(&RB, verify);
    double t0 = F.now;
    while (RB.state == RADIO_STATE_BOOTING && F.now - t0 < 5e6) pass();
    return (RadioState)RB.state;
}

static void passes(int n) {
    for (int i = 0; i < n; i++) pass();
}

// ---- expected ioctl sequence ----

typedef struct {
    uint32_t cmd;
    bool set;
    const char *name;
    int len;                  // value bytes, -1 not checked
    const uint8_t *val;
} Exp;

static const uint8_t v0[4] = { 0 }, v1[4] = { 1 }, v4[4] = { 4 }, v8[4] = { 8 };
// The fixed code with its explicit revision (RADIO_WIFI_COUNTRY_REV 0).
static const uint8_t vcountry[12] = { RADIO_WIFI_COUNTRY[0], RADIO_WIFI_COUNTRY[1], 0, 0, 0, 0, 0, 0,
                                      RADIO_WIFI_COUNTRY[0], RADIO_WIFI_COUNTRY[1], 0, 0 };
_Static_assert(RADIO_WIFI_COUNTRY_REV == 0, "vcountry spells revision 0");
static const uint8_t vevents[28] = { 0, 0, 0, 0, 0x49, 0x1D, 0x81, 0x00, 0x00, 0x40, 0x02, 0x00, 0x20 };
static const uint8_t vgpio[8] = { 3, 0, 0, 0, 3, 0, 0, 0 };

static void check_sequence(uint32_t clm_len) {
    int nclm = (int)((clm_len + 511) / 512);
    Exp tail[] = {
        { 262, false, "clmload_status", 4, NULL },
        { 263, true, "bus:txglom", 4, v0 },
        { 263, true, "apsta", 4, v1 },
        { 263, true, "ampdu_rx", 4, v0 },
        { 263, true, "country", 12, vcountry },
        { 262, false, "country", 12, NULL },
        { 64, true, "", 4, v0 },
        { 263, true, "ampdu_ba_wsize", 4, v8 },
        { 263, true, "ampdu_mpdu", 4, v4 },
        { 263, true, "bsscfg:event_msgs", 28, vevents },
        { 2, true, "", 0, NULL },
        { 110, true, "", 4, v1 },
        { 142, true, "", 4, v0 },
        { 86, true, "", 4, v0 },
        { 262, false, "cur_etheraddr", 6, NULL },
        { 262, false, "ver", RADIO_VER_LEN, NULL },
        { 263, true, "gpioout", 8, vgpio },
    };
    int ntail = (int)(sizeof tail / sizeof tail[0]);
    CHECK(F.nlog == nclm + ntail, "ioctl count %d, expected %d", F.nlog, nclm + ntail);
    for (int i = 0; i < nclm && i < F.nlog; i++)
        CHECK(F.log[i].cmd == 263 && F.log[i].set && strcmp(F.log[i].name, "clmload") == 0,
              "ioctl %d is clmload", i);
    for (int i = 0; i < ntail && nclm + i < F.nlog; i++) {
        const FakeIoctl *e = &F.log[nclm + i];
        const Exp *x = &tail[i];
        CHECK(e->cmd == x->cmd && e->set == x->set && strcmp(e->name, x->name) == 0,
              "ioctl %d: got cmd %u set %d '%s', expected cmd %u set %d '%s'", nclm + i, e->cmd, e->set,
              e->name, x->cmd, x->set, x->name);
        if (x->len >= 0) CHECK(e->len == x->len, "ioctl '%s' value length %u, expected %d", x->name, e->len, x->len);
        if (x->val) CHECK(memcmp(e->data, x->val, (size_t)x->len) == 0, "ioctl %d '%s' value bytes", nclm + i, x->name);
        CHECK(e->iface == 0, "ioctl on interface 0");
    }
    CHECK(F.clm_len == clm_len && memcmp(F.clm, g_blobs.clm, clm_len) == 0, "CLM reassembled intact");
    CHECK(F.clm_chunks == nclm, "%d CLM chunks", nclm);
    if (nclm >= 1) CHECK((F.clm_flags[0] & 0x1002) == 0x1002, "first CLM chunk flag 0x%04X", F.clm_flags[0]);
    if (nclm >= 1) CHECK((F.clm_flags[nclm - 1] & 0x1004) == 0x1004, "last CLM chunk flag");
    if (clm_len == 984) CHECK(F.clm_chunk[0] == 512 && F.clm_chunk[1] == 472 && F.clm_flags[0] == 0x1002 &&
                              F.clm_flags[1] == 0x1004, "984 = 512 + 472, flags 0x1002 then 0x1004");
}

static void check_up(const char *what) {
    CHECK(RB.state == RADIO_STATE_UP, "%s: state UP (state %u error %u step %u)", what, RB.state, RB.error,
          RB.error_step);
    CHECK((RB.chip_id & 0xFFFF) == RADIO_CHIP_ID_43439, "%s: chip id", what);
    CHECK(memcmp(RB.mac, F.mac, 6) == 0, "%s: MAC from cur_etheraddr", what);
    CHECK((RB.mac[0] == 0x28 && RB.mac[1] == 0xCD && RB.mac[2] == 0xC1) ||
          (RB.mac[0] == 0xD8 && RB.mac[1] == 0x3A && RB.mac[2] == 0xDD) ||
          (RB.mac[0] == 0x2C && RB.mac[1] == 0xCF && RB.mac[2] == 0x67), "%s: Raspberry Pi OUI", what);
    CHECK(strstr(RB.ver, "7.95.61") != NULL && strcmp(RB.ver, F.ver) == 0, "%s: whole version '%s'", what, RB.ver);
    CHECK(RB.svc.ref_ver == RB.ver, "%s: service reference version set", what);
    CHECK(F.fw_image_ok, "%s: firmware image in chip RAM", what);
    CHECK(F.sram_bankx == 3 && F.sram_pda == 0, "%s: SOCSRAM bank remap off", what);
    CHECK(F.sdio_intmask == 0xF0 && F.pullup == 0 && F.watermark == 0x20, "%s: post-boot registers", what);
    uint32_t padded = (g_blobs.nvram_len + 3) & ~3u, words = padded / 4;
    uint32_t token = (uint32_t)F.ram[0x7FFFC] | ((uint32_t)F.ram[0x7FFFD] << 8) | ((uint32_t)F.ram[0x7FFFE] << 16) |
                     ((uint32_t)F.ram[0x7FFFF] << 24);
    CHECK(token == (words | ((~words & 0xFFFF) << 16)), "%s: NVRAM token 0x%08X", what, token);
    CHECK(memcmp(F.ram + 0x80000 - 4 - padded, g_blobs.nvram, g_blobs.nvram_len) == 0, "%s: NVRAM placement", what);
    CHECK(F.violations == 0, "%s: no contract violations (%s)", what, F.first_violation);
    CHECK(g_worst_call <= CALL_BUDGET_US, "%s: worst call %.1f us within %.0f us", what, g_worst_call, CALL_BUDGET_US);
}

// ---- tests ----

static void test_crc(void) {
    CHECK(crc32_update(0, "123456789", 9) == 0xCBF43926u, "CRC-32 check value");
    CHECK(crc32_update(crc32_update(0, "1234", 4), "56789", 5) == 0xCBF43926u, "CRC-32 chains");
}

static void test_boot_ok(const RadioBlobs *b, const char *what) {
    setup(b);
    boot(false);
    check_up(what);
    check_sequence(b->clm_len);
    printf("%s: modelled boot %u ms, worst call %.1f us (rb %u us), %u transfers\n", what, RB.boot_ms,
           g_worst_call, RB.worst_step_us, RB.bus.transfers);
    CHECK(RB.boots == 1 && RB.ups == 1 && RB.boot_ms_best == RB.boot_ms && RB.boot_ms_worst == RB.boot_ms,
          "%s: boot counters", what);
    CHECK(RB.bus.status_errors == 0 && RB.svc.stats.frame_errors == 0 && RB.svc.stats.ioctl_timeouts == 0,
          "%s: no bus or frame errors", what);
    CHECK(RB.svc.stats.rx_discards == 2 && RB.svc.stats.events == 0, "%s: the two startup frames dropped (%u)",
          what, RB.svc.stats.rx_discards);
}

static void test_unpadded_responses(void) {
    setup(&g_blobs);
    F.pad_responses = false;
    F.startup_junk = false;
    boot(false);
    check_up("unpadded responses");
    CHECK(RB.svc.stats.rx_discards == 0 && RB.svc.stats.frame_errors == 0, "unpadded: nothing dropped");
}

typedef void (*Inject)(void);
static void inj_no_pattern(void) { F.no_pattern = true; }
static void inj_no_alp(void) { F.no_alp = true; }
static void inj_no_ht(void) { F.no_ht = true; }
static void inj_no_f2(void) { F.no_f2 = true; }
static void inj_apsta(void) { F.fail_iovar = "apsta"; }
static void inj_clmload(void) { F.fail_iovar = "clmload"; }
static void inj_wlc_up(void) { F.fail_cmd = WLC_UP; }
static void inj_clm_status(void) { F.clm_status = 1; }
static void inj_no_resp(void) { F.no_resp = true; }

static void expect_fail(const char *what, Inject inj, uint8_t err, uint8_t step) {
    setup(&g_blobs);
    inj();
    boot(false);
    CHECK(RB.state == RADIO_STATE_ERROR && RB.error == err && RB.error_step == step,
          "%s: state %u error %u step %u, expected error %u step %u", what, RB.state, RB.error, RB.error_step,
          err, step);
    CHECK(!F.powered, "%s: radio powered off after the failure", what);
    CHECK(F.violations == 0, "%s: no contract violations (%s)", what, F.first_violation);
    CHECK(g_worst_call <= CALL_BUDGET_US, "%s: worst call %.1f us", what, g_worst_call);
    // No automatic retry: further polls stay in ERROR with the radio off.
    passes(100);
    CHECK(RB.state == RADIO_STATE_ERROR && !F.powered, "%s: stays in ERROR", what);
}

static void test_faults(void) {
    RadioBlobs good = g_blobs;
    expect_fail("no 0xFEEDBEAD", inj_no_pattern, RADIO_E_NO_PATTERN, RADIO_STEP_TEST_POLL);
    expect_fail("ALP timeout", inj_no_alp, RADIO_E_ALP_TIMEOUT, RADIO_STEP_ALP_WAIT);
    expect_fail("HT timeout", inj_no_ht, RADIO_E_HT_TIMEOUT, RADIO_STEP_HT_WAIT);
    expect_fail("F2 never ready", inj_no_f2, RADIO_E_F2_TIMEOUT, RADIO_STEP_F2_WAIT);
    expect_fail("ioctl error on apsta", inj_apsta, RADIO_E_IOCTL, RADIO_STEP_TUNE);
    CHECK(RB.ioctl_status == -23, "ioctl status kept (%d)", RB.ioctl_status);
    expect_fail("ioctl error on clmload", inj_clmload, RADIO_E_IOCTL, RADIO_STEP_CLM);
    expect_fail("ioctl error on WLC_UP", inj_wlc_up, RADIO_E_IOCTL, RADIO_STEP_WLC_UP);
    expect_fail("clmload_status nonzero", inj_clm_status, RADIO_E_CLM, RADIO_STEP_CLM_STATUS);
    expect_fail("no ioctl response", inj_no_resp, RADIO_E_IOCTL_TIMEOUT, RADIO_STEP_CLM);

    RadioBlobs nb = g_blobs;
    nb.nvram = NULL;
    setup(&nb);
    radio_boot_restart(&RB, false);
    CHECK(RB.state == RADIO_STATE_ERROR && RB.error == RADIO_E_NO_BLOB && RB.error_step == RADIO_STEP_UPLOAD_NVRAM,
          "missing NVRAM: NO_BLOB at UPLOAD_NVRAM");
    nb = g_blobs;
    nb.fw_len = 0;
    setup(&nb);
    radio_boot_restart(&RB, false);
    CHECK(RB.error == RADIO_E_NO_BLOB && RB.error_step == RADIO_STEP_UPLOAD_FW, "missing firmware: NO_BLOB");

    // A failed boot keeps its error across a restart until the next failure.
    setup(&good);
    F.no_ht = true;
    boot(false);
    F.no_ht = false;
    boot(false);
    CHECK(RB.state == RADIO_STATE_UP && RB.error == RADIO_E_HT_TIMEOUT && RB.boots == 2 && RB.ups == 1,
          "restart after a failure reaches UP; last error kept");
    g_blobs = good;
}

static void test_verify(void) {
    setup(&g_blobs);
    boot(true);
    check_up("verify boot");
    uint32_t padded = (g_blobs.fw_len + 3) & ~3u;
    uint8_t *pb = calloc(1, padded);
    memcpy(pb, g_blobs.fw, g_blobs.fw_len);
    uint32_t crc = crc32_update(0, pb, padded);
    free(pb);
    RadioVerify *v = &RB.verify;
    CHECK(v->state == 2 && v->match && v->crc_blob == crc && v->crc_read == crc && v->first_mismatch == 0xFFFFFFFFu &&
          v->bytes == padded, "verify: match, CRC 0x%08X, %u bytes", v->crc_read, v->bytes);
    CHECK(!RB.verify_armed, "verify disarmed after the run");
    F.corrupt_ram_at = 1234;
    boot(true);
    CHECK(RB.state == RADIO_STATE_UP, "a verify mismatch does not fail the boot");
    CHECK(v->state == 2 && !v->match && v->first_mismatch == 1234 && v->crc_read != v->crc_blob,
          "verify: corrupted byte found at %u", v->first_mismatch);
    F.corrupt_ram_at = 0xFFFFFFFFu;
    boot(false);
    CHECK(v->state == 2 && !v->match, "result kept when the next boot is not verified");
}

static void pause_run(uint8_t fn, uint16_t ms) {
    RadioPauseResult *p = &RB.svc.pause;
    uint32_t runs = p->runs, mm = p->mismatches, pf = p->pattern_fails, er = p->errors;
    int v0n = F.violations;
    CHECK(radio_svc_pause_start(&RB.svc, fn, ms) == RADIO_OK, "pause fn %u start", fn);
    CHECK(radio_svc_pause_start(&RB.svc, fn, ms) == RADIO_ERR_BUSY, "second pause start refused");
    int n = 0;
    while (p->state == RADIO_PAUSE_RUNNING && n < 200000) {
        pass();
        n++;
    }
    CHECK(p->state == RADIO_PAUSE_DONE && p->runs == runs + 1, "pause fn %u %u ms completed", fn, ms);
    CHECK(p->mismatches == mm && p->pattern_fails == pf && p->errors == er,
          "pause fn %u %u ms: mismatches %u pattern %u errors %u", fn, ms, p->mismatches - mm,
          p->pattern_fails - pf, p->errors - er);
    CHECK(p->last_held_us >= (uint32_t)ms * 1000u && p->last_held_us <= (uint32_t)ms * 1000u + 400u,
          "pause fn %u held %u us for %u ms", fn, p->last_held_us, ms);
    CHECK(F.violations == v0n, "pause fn %u: no contract violations (%s)", fn, F.first_violation);
}

static void test_pause(void) {
    setup(&g_blobs);
    boot(false);
    check_up("pause boot");
    static const uint16_t holds[3] = { 1, 10, 50 };
    for (int rep = 0; rep < 3; rep++)
        for (int h = 0; h < 3; h++) {
            pause_run(1, holds[h]);
            pause_run(2, holds[h]);
        }
    CHECK(RB.svc.pause.runs == 18 && RB.svc.pause.mismatches == 0, "18 pause runs, zero mismatches");
    CHECK(radio_svc_pause_start(&RB.svc, 3, 1) == RADIO_ERR_ARG, "pause fn 3 rejected");

    // The pause refuses to start while an ioctl is in flight.
    CHECK(radio_iovar_set(&RB.svc, "gpioout", vgpio, 8) == RADIO_OK, "heartbeat ioctl queued");
    CHECK(radio_svc_pause_start(&RB.svc, 1, 1) == RADIO_ERR_BUSY, "pause refused with an ioctl in flight");
    int n = 0;
    uint16_t len;
    int32_t st;
    int r = RADIO_PENDING;
    while ((r = radio_ioctl_poll(&RB.svc, &len, &st)) == RADIO_PENDING && n++ < 10000) pass();
    CHECK(r == RADIO_OK && radio_ioctl_idle(&RB.svc), "heartbeat ioctl completed");
}

static void test_heartbeat(void) {
    // 1 Hz LED heartbeat as wireless.c does it: one ioctl, completion polled on later passes.
    setup(&g_blobs);
    boot(false);
    uint32_t tx0 = RB.svc.stats.f2_tx;
    int done = 0;
    for (int s = 0; s < 5; s++) {
        uint8_t val[8] = { 1, 0, 0, 0, (uint8_t)(s & 1), 0, 0, 0 };
        CHECK(radio_iovar_set(&RB.svc, "gpioout", val, 8) == RADIO_OK, "heartbeat %d queued", s);
        CHECK(radio_iovar_set(&RB.svc, "gpioout", val, 8) == RADIO_ERR_BUSY, "one ioctl in flight");
        for (int i = 0; i < 12500; i++) {   // one simulated second of passes
            pass();
            uint16_t len;
            int32_t st;
            if (!radio_ioctl_idle(&RB.svc) && radio_ioctl_poll(&RB.svc, &len, &st) == RADIO_OK) done++;
        }
    }
    CHECK(done == 5 && RB.svc.stats.f2_tx == tx0 + 5, "5 heartbeats sent and answered");
    CHECK(F.log[F.nlog - 1].data[4] == 0, "last LED value");
    CHECK(radio_boot_uptime_ms(&RB) > 4000, "uptime counts (%u ms)", radio_boot_uptime_ms(&RB));
    CHECK(F.violations == 0, "heartbeat: no violations (%s)", F.first_violation);
}

static void test_quiesce(void) {
    setup(&g_blobs);
    F.f2_busy_us = 400;      // F2 transfers of 64 bytes or more span several passes
    radio_boot_restart(&RB, false);
    int n = 0;
    while (RB.svc.rx_phase != RADIO_RX_BODY && RB.state == RADIO_STATE_BOOTING && n++ < 100000) pass();
    CHECK(RB.svc.rx_phase == RADIO_RX_BODY && RB.bus.state == RADIO_BUS_RUN, "caught an F2 body read in flight");
    CHECK(radio_svc_quiesce(&RB.svc, 5000) == RADIO_OK, "quiesce finished the body read");
    CHECK(RB.svc.rx_phase == RADIO_RX_IDLE && RB.bus.state == RADIO_BUS_IDLE && RB.svc.quiesced, "idle and quiesced");
    uint32_t t0 = F.txns;
    passes(50);
    CHECK(F.txns == t0, "no transaction while quiesced");
    radio_svc_resume(&RB.svc);
    while (RB.state == RADIO_STATE_BOOTING && n++ < 200000) pass();
    CHECK(RB.state == RADIO_STATE_UP, "boot reached UP after the quiesce (error %u step %u)", RB.error, RB.error_step);

    // Quiesce during an F2 write.
    radio_iovar_set(&RB.svc, "country", vcountry, 12);
    for (int i = 0; i < 100 && RB.svc.rx_phase != RADIO_RX_TX; i++) pass();
    CHECK(RB.svc.rx_phase == RADIO_RX_TX, "caught an F2 write in flight");
    CHECK(radio_svc_quiesce(&RB.svc, 5000) == RADIO_OK && RB.svc.ioctl_state == RADIO_IOCTL_WAIT,
          "quiesce finished the write; the ioctl waits for its answer");
    radio_svc_resume(&RB.svc);
    uint16_t len;
    int32_t st;
    int r;
    n = 0;
    while ((r = radio_ioctl_poll(&RB.svc, &len, &st)) == RADIO_PENDING && n++ < 10000) pass();
    CHECK(r == RADIO_OK, "ioctl answered after resume");
    F.f2_busy_us = 0;

    // Quiesce during each kind of pause hold.
    RadioPauseResult *p = &RB.svc.pause;
    uint32_t q0 = p->quiesced, runs = p->runs;
    radio_svc_pause_start(&RB.svc, 1, 50);
    for (int i = 0; i < 100 && RB.svc.rx_phase != RADIO_RX_PAUSE; i++) pass();
    passes(20);
    CHECK(RB.svc.rx_phase == RADIO_RX_PAUSE && RB.bus.state == RADIO_BUS_HELD, "F1 pause hold in progress");
    CHECK(radio_svc_quiesce(&RB.svc, 1000) == RADIO_OK, "quiesce during the F1 hold");
    CHECK(p->quiesced == q0 + 1 && p->runs == runs + 1 && p->state == RADIO_PAUSE_DONE && p->mismatches == 0,
          "F1 hold cut short, data intact");
    CHECK(RB.bus.state == RADIO_BUS_IDLE, "bus idle after the quiesce");
    radio_svc_resume(&RB.svc);

    radio_svc_pause_start(&RB.svc, 2, 50);
    for (int i = 0; i < 1000 && RB.svc.rx_phase != RADIO_RX_HDR; i++) pass();
    passes(20);
    CHECK(RB.svc.rx_phase == RADIO_RX_HDR && RB.bus.state == RADIO_BUS_HELD, "F2 pause hold in progress");
    CHECK(radio_svc_quiesce(&RB.svc, 1000) == RADIO_OK && RB.bus.state == RADIO_BUS_IDLE, "quiesce during the F2 hold");
    CHECK(p->quiesced == q0 + 2, "F2 hold counted as quiesced");
    radio_svc_resume(&RB.svc);
    for (int i = 0; i < 1000 && p->state == RADIO_PAUSE_RUNNING; i++) pass();
    CHECK(p->state == RADIO_PAUSE_DONE && p->runs == runs + 2 && p->mismatches == 0 && p->errors == 0,
          "F2 pause run completed after the quiesce");
    CHECK(F.violations == 0, "quiesce: no violations (%s)", F.first_violation);
}

static void test_main_loop_gap(void) {
    // A 30 ms main-loop stall (long IRQ, USB work) mid-transfer must not abort it.
    setup(&g_blobs);
    F.f2_busy_us = 400;
    radio_boot_restart(&RB, false);
    int n = 0, gaps = 0;
    while (RB.state == RADIO_STATE_BOOTING && n++ < 200000) {
        if (RB.svc.rx_phase == RADIO_RX_BODY || RB.svc.rx_phase == RADIO_RX_TX) {
            fake_advance(&F, 30000.0);
            gaps++;
        }
        pass();
    }
    CHECK(gaps > 10, "stalled %d transfers", gaps);
    CHECK(RB.state == RADIO_STATE_UP, "boot survives main-loop stalls (error %u step %u)", RB.error, RB.error_step);
    CHECK(F.aborts == 0 && F.violations == 0, "no transfer aborted (%u) or violation (%s)", F.aborts,
          F.first_violation);

    // A segment that never finishes is still aborted after 20 ms without progress.
    uint32_t fe = RB.svc.stats.frame_errors, ev = RB.svc.stats.events;
    fake_queue_event(&F, 16, 400);
    for (int i = 0; i < 1000 && RB.svc.rx_phase != RADIO_RX_BODY; i++) pass();
    CHECK(RB.svc.rx_phase == RADIO_RX_BODY, "caught an event body read");
    F.hang_next_seg = true;
    passes(400);
    CHECK(F.aborts == 1 && RB.svc.rx_phase == RADIO_RX_IDLE && RB.svc.stats.frame_errors == fe + 1,
          "hung read aborted (aborts %u phase %u frame errors +%u)", F.aborts, RB.svc.rx_phase,
          RB.svc.stats.frame_errors - fe);
    fake_queue_event(&F, 16, 8);
    passes(400);
    CHECK(RB.svc.stats.events == ev + 1, "service recovers after the abort");
    F.f2_busy_us = 0;
}

static void test_restart(void) {
    setup(&g_blobs);
    boot(false);
    uint32_t first = RB.boot_ms;
    boot(false);
    check_up("restart after UP");
    CHECK(RB.boots == 2 && RB.ups == 2, "two boots, two ups");
    CHECK(RB.boot_ms_best <= first && RB.boot_ms_worst >= first, "best and worst tracked");
    radio_boot_stop(&RB);
    CHECK(RB.state == RADIO_STATE_OFF && !F.powered, "stop powers off");
    passes(10);
    CHECK(RB.state == RADIO_STATE_OFF, "stays off");
}

static void test_frames(void) {
    setup(&g_blobs);
    boot(false);
    RadioSvcStats *s = &RB.svc.stats;
    uint32_t ev = s->events, dis = s->rx_discards, fe = s->frame_errors;
    fake_queue_event(&F, 16, 8);
    passes(400);
    CHECK(s->events == ev + 1 && s->frame_errors == fe, "small event parsed");
    fake_queue_event(&F, 69, 1400);
    passes(400);
    CHECK(s->events == ev + 2 && s->rx_discards == dis + 1, "oversize event parsed, tail discarded");
    fake_queue_data(&F, 300);
    passes(400);
    CHECK(s->rx_discards == dis + 2, "data frame discarded");
    uint8_t bad[40] = { 40, 0, 0, 0 };   // complement wrong
    fake_queue_raw(&F, bad, sizeof bad);
    passes(400);
    CHECK(s->frame_errors == fe + 1, "bad length complement counted");
    fake_queue_zero_len(&F);
    passes(400);
    CHECK(s->frame_errors == fe + 2 && !F.zero_len_pending, "zero-length frame terminated");
    uint8_t ce[12] = { 12, 0, 0xF3, 0xFF, 0, 0, 0, 12, 0, 0, 0, 0 };
    ce[9] = (uint8_t)(RB.svc.sdpcm.tx_seq + 4);
    fake_queue_raw(&F, ce, 12);
    passes(400);
    CHECK(RB.svc.sdpcm.credit == ce[9] && s->frame_errors == fe + 2, "credit-only frame applied");
    CHECK(s->f2_rx > 0 && s->irq_polls > 0, "frames read and IRQ polls counted");
    CHECK(F.q == NULL, "nothing left queued");
    CHECK(F.violations == 0, "frames: no violations (%s)", F.first_violation);
}

static void test_credit_stall(void) {
    setup(&g_blobs);
    F.credit_stall_until = F.now + 250000.0;
    boot(false);
    CHECK(RB.state == RADIO_STATE_UP, "credit stall: still UP (error %u step %u)", RB.error, RB.error_step);
    CHECK(RB.svc.stats.credit_stalls > 0, "credit stalls counted (%u)", RB.svc.stats.credit_stalls);
    CHECK(F.violations == 0, "credit stall: no frame sent without credit (%s)", F.first_violation);
}

static void test_async_boot(void) {
    setup(&g_blobs);
    F.f2_busy_us = 250;
    boot(false);
    CHECK(RB.state == RADIO_STATE_UP && F.violations == 0, "boot with slow F2 transfers (%s)", F.first_violation);
}

// ---- Bluetooth ----

static const uint8_t k_hw_mac[6] = { 0x2c, 0xcf, 0x67, 0x9f, 0xa7, 0xe8 };
static const uint8_t k_bd_want[6] = { 0xe9, 0xa7, 0x9f, 0x67, 0xcf, 0x2c };

typedef struct {
    uint8_t cmd[12], ncmd;
    uint8_t evt[16], nevt;
} Exchange;

// The init script as captured on the Pico W with k_hw_mac.
static const Exchange k_script[9] = {
    { { 0x03, 0x0c, 0x00 }, 3, { 0x0e, 0x04, 0x01, 0x03, 0x0c, 0x00 }, 6 },
    { { 0x01, 0x10, 0x00 }, 3, { 0x0e, 0x0c, 0x01, 0x01, 0x10, 0x00, 0x0b, 0x00, 0x00, 0x0b, 0x31, 0x01, 0x10, 0x23 }, 14 },
    { { 0x01, 0xfc, 0x06, 0xe9, 0xa7, 0x9f, 0x67, 0xcf, 0x2c }, 9, { 0x0e, 0x04, 0x01, 0x01, 0xfc, 0x00 }, 6 },
    { { 0x09, 0x10, 0x00 }, 3, { 0x0e, 0x0a, 0x01, 0x09, 0x10, 0x00, 0xe9, 0xa7, 0x9f, 0x67, 0xcf, 0x2c }, 12 },
    { { 0x03, 0x10, 0x00 }, 3, { 0x0e, 0x0c, 0x01, 0x03, 0x10, 0x00, 0xbf, 0xfe, 0xcf, 0xfe, 0xdb, 0xff, 0x7b, 0x87 }, 14 },
    { { 0x05, 0x10, 0x00 }, 3, { 0x0e, 0x0b, 0x01, 0x05, 0x10, 0x00, 0xfd, 0x03, 0x40, 0x08, 0x00, 0x0a, 0x00 }, 13 },
    { { 0x02, 0x20, 0x00 }, 3, { 0x0e, 0x07, 0x01, 0x02, 0x20, 0x00, 0xfb, 0x00, 0x08 }, 9 },
    { { 0x03, 0x20, 0x00 }, 3, { 0x0e, 0x0c, 0x01, 0x03, 0x20, 0x00, 0xff, 0x40, 0x01, 0x0c, 0x00, 0x00, 0x00, 0x00 }, 14 },
    { { 0x1a, 0x0c, 0x01, 0x00 }, 4, { 0x0e, 0x04, 0x01, 0x1a, 0x0c, 0x00 }, 6 },
};

static void bt_setup(const RadioBlobs *b) {
    setup(b);
    memcpy(F.mac, k_hw_mac, 6);
}

// Passes until Bluetooth leaves BOOTING or max_us of simulated time.
static bool bt_run(double max_us) {
    double t0 = F.now;
    while (RB.state == RADIO_STATE_UP && RB.bt.state == BT_STATE_BOOTING && F.now - t0 < max_us) pass();
    return RB.bt.state == BT_STATE_READY;
}

// Passes until Bluetooth is at step (still booting). False if it never got there.
static bool bt_until_step(uint8_t step) {
    double t0 = F.now;
    while (RB.state == RADIO_STATE_UP && RB.bt.state == BT_STATE_BOOTING && RB.bt.step != step &&
           F.now - t0 < 3e6)
        pass();
    return RB.bt.state == BT_STATE_BOOTING && RB.bt.step == step;
}

static uint16_t f0_enable(void) { return (uint16_t)(F.f0[6] | (F.f0[7] << 8)); }

// Snoop log records in order, compared with the capture.
static void check_snoop(const char *what) {
    int cmds = 0, evts = 0, bad = 0;
    for (uint32_t o = 0; o + 8 <= g_snoop.used;) {
        const uint8_t *d = g_snoop.log + o;
        uint8_t dir = d[0] >> 7, type = d[0] & 0x7F, keep = d[1];
        uint16_t n = (uint16_t)(d[2] | (d[3] << 8));
        if (dir == 0) {
            const Exchange *x = cmds < 9 ? &k_script[cmds] : NULL;
            if (!x || type != 1 || n != x->ncmd || keep != n || memcmp(d + 8, x->cmd, n) != 0) bad++;
            cmds++;
        } else {
            const Exchange *x = evts < 9 ? &k_script[evts] : NULL;
            if (!x || type != 4 || n != x->nevt || keep != n || memcmp(d + 8, x->evt, n) != 0) bad++;
            evts++;
        }
        o += (8u + keep + 3u) & ~3u;
    }
    CHECK(cmds == 9 && evts == 9 && bad == 0 && g_snoop.dropped == 0,
          "%s: snoop holds 9 commands and 9 events matching the capture (%d, %d, %d bad)", what, cmds, evts, bad);
}

static void check_bt_ready(const char *what) {
    BtCtl *c = &RB.bt;
    CHECK(c->state == BT_STATE_READY && c->step == BT_STEP_READY && c->error == BT_E_NONE,
          "%s: Bluetooth READY (state %u step %u error %u at %u detail 0x%04X)", what, c->state, c->step, c->error,
          c->error_step, c->error_detail);
    CHECK(RB.state == RADIO_STATE_UP && F.powered, "%s: Wi-Fi still UP", what);
    uint32_t bad_patch = 0, bad_other = 0;
    fake_bt_patch_check(&F, &bad_patch, &bad_other);
    CHECK(bad_patch == 0 && bad_other == 0 && F.bt_fw_ready, "%s: patch image in Bluetooth memory (%u bad, %u neighbours lost)",
          what, bad_patch, bad_other);
    CHECK(c->ring.base == 0x0006861Cu, "%s: ring base 0x%X", what, c->ring.base);
    CHECK(F.sdio_intmask == 0x20, "%s: host mask 0x%X, Bluetooth bit only", what, F.sdio_intmask);
    CHECK((f0_enable() & RADIO_F0_INT_F1) != 0, "%s: F0 interrupt enable 0x%04X has 0x2000", what, f0_enable());
    CHECK((F.bt_host_ctrl & (BT_HOST_SW_READY | BT_HOST_WAKE)) == (BT_HOST_SW_READY | BT_HOST_WAKE),
          "%s: host control 0x%08X has software ready and wake", what, F.bt_host_ctrl);
    CHECK(memcmp(c->hci.info.bd_addr, k_bd_want, 6) == 0 && F.bt_bdaddr_set &&
          memcmp(F.bt_bdaddr, k_bd_want, 6) == 0, "%s: BD_ADDR is the MAC plus one, read back", what);
    CHECK(c->hci.info.manufacturer == 305 && c->hci.info.le_len == 251, "%s: controller facts parsed", what);
    CHECK(F.bt_doorbells == 19, "%s: doorbells: 1 at host ready + 9 sends + 9 receives (%u)", what, F.bt_doorbells);
    CHECK(F.bt_cmds == 9 && F.bt_events == 9 && c->hci.cmds == 9 && c->hci.events == 9, "%s: 9 commands, 9 events", what);
    check_snoop(what);
    CHECK(c->worst_us <= BT_CALL_BUDGET_US, "%s: worst bt_ctl_poll %u us within %u us", what, c->worst_us,
          BT_CALL_BUDGET_US);
    CHECK(c->readies >= 1 && c->start_ms > 0 && c->total_ms == RB.boot_ms + c->start_ms, "%s: timings recorded", what);
    CHECK(F.violations == 0, "%s: no contract violations (%s)", what, F.first_violation);
}

// Idle after READY: line low, and only the backstop polls touch the bus.
static void check_bt_idle(const char *what) {
    passes(1000);
    uint32_t t0 = RB.bus.transfers;
    double s0 = F.now;
    passes(12500);
    double rate = (RB.bus.transfers - t0) / ((F.now - s0) / 1e6);
    CHECK(rate < 400.0, "%s: %.0f transfers/s at idle", what, rate);
    CHECK(!fake_ops.irq_line(&F), "%s: IRQ line low at idle", what);
    CHECK((F.sdio_int & 0x20u) == 0 && (F.sdio_int & 0x80u) != 0, "%s: ring bit cleared, mailbox bit still set", what);
    CHECK(RB.bt.bus_errors == 0 && RB.bt.ring.faults == 0 && RB.bt.ring.drops == 0, "%s: no ring errors", what);
    CHECK(F.violations == 0, "%s: idle without violations (%s)", what, F.first_violation);
    printf("%s: idle %.0f transfers/s\n", what, rate);
}

static void test_bt_patch_facts(const uint8_t *p, uint32_t n, bool real) {
    FakeBtPatch info;
    bool ok = fake_bt_parse(p, n, &info, NULL, NULL);
    if (real) {
        CHECK(ok && info.declared == 35 && info.records == 34 && info.type4 == 4 && info.type0 == 30 &&
              info.data_bytes == 6746, "real patch: %u declared, %u records (%u type 4, %u type 0), %u data bytes",
              info.declared, info.records, info.type4, info.type0, info.data_bytes);
        CHECK(strncmp(info.ver, "CYW4343A2_001.003.016.0065", 26) == 0, "real patch version '%s'", info.ver);
    } else {
        CHECK(ok && info.declared == 11 && info.records == 10 && info.type4 == 3 && info.type0 == 7 &&
              info.data_bytes == 407, "synthetic patch: %u records, %u data bytes", info.records, info.data_bytes);
    }
}

static void test_bt_ok(const RadioBlobs *b, const char *what) {
    bt_setup(b);
    boot(false);
    check_up(what);
    CHECK(RB.bt.state == BT_STATE_BOOTING && RB.bt.step == BT_STEP_CHECK, "%s: Bluetooth starts at UP", what);
    bt_run(3e6);
    check_bt_ready(what);
    printf("%s: Bluetooth READY %u ms after Wi-Fi UP (patch %u ms, firmware ready %u ms after it, HCI %u ms), "
           "worst bt_ctl_poll %u us, %u patch writes\n", what, RB.bt.start_ms, RB.bt.patch_ms, RB.bt.fw_ready_ms,
           RB.bt.hci_ms, RB.bt.worst_us, F.bt_patch_writes);
    check_bt_idle(what);
}

static void test_bt_irq_line(void) {
    // The boot-time host mask 0xF0 includes a Wi-Fi mailbox bit the firmware leaves set, so
    // with 0x2000 enabled the line would stay high and the service would poll every pass.
    bt_setup(&g_blobs);
    boot(false);
    CHECK(bt_run(3e6), "irq line: Bluetooth READY");
    passes(1000);
    radio_bp_write32(&RB.bus, 0x18002024, 0xF0);
    passes(100);
    uint32_t t0 = RB.bus.transfers;
    double s0 = F.now;
    passes(1250);
    double rate = (RB.bus.transfers - t0) / ((F.now - s0) / 1e6);
    CHECK(fake_ops.irq_line(&F) && rate > 20000.0, "mask 0xF0: line stuck high, %.0f transfers/s", rate);
    printf("irq line: mask 0xF0 regression models %.0f transfers/s\n", rate);
    radio_bp_write32(&RB.bus, 0x18002024, 0x20);
    passes(100);
    CHECK(!fake_ops.irq_line(&F), "mask 0x20: line low again");

    // Writing bit 13 to F0 INT_STATUS does not clear the source; clearing SDIO bit 5 does.
    uint8_t ev[6] = { 0x0e, 0x04, 0x01, 0x00, 0x00, 0x00 };
    uint32_t got = RB.bt.hci.events;
    fake_bt_queue(&F, 4, ev, 6);
    fake_advance(&F, 1.0);
    CHECK(fake_ops.irq_line(&F), "event raises the line");
    radio_reg_write(&RB.bus, RADIO_FN_BUS, RADIO_F0_INT_STATUS, 2, 0x2000);
    CHECK(fake_ops.irq_line(&F), "F0 write-1-to-clear leaves the line up");
    passes(10);
    CHECK(!fake_ops.irq_line(&F) && RB.bt.hci.events == got + 1 && RB.bt.irq_wakes > 0,
          "the service took the event on the interrupt and cleared bit 5");
    CHECK(F.violations == 0, "irq line: no violations (%s)", F.first_violation);
}

// Once READY, a due ring check never shares a pass with a service bus transfer: it runs on the next.
static void test_bt_stagger(void) {
    bt_setup(&g_blobs);
    boot(false);
    CHECK(bt_run(3e6), "stagger: Bluetooth READY");
    passes(1000);
    int shared = 0, deferred = 0;
    for (int k = 0; k < 20; k++) {
        uint32_t now = fake_ops.now_us(&F);
        RB.svc.last_irq_check_us = now - RADIO_IRQ_BACKSTOP_US - 1u;   // interrupt register poll due
        RB.bt.next_check_us = now - 1u;                                // ring check due
        uint32_t x = RB.bus.transfers;
        uint16_t sl = RB.bt.slices;
        pass();
        if (RB.bus.transfers == x) continue;
        if (RB.bt.slices != sl) shared++;
        pass();
        if (RB.bt.slices != sl) deferred++;
    }
    CHECK(shared == 0 && deferred == 20, "stagger: ring check after the register poll, never with it (%d shared, %d next pass)",
          shared, deferred);
    CHECK(F.violations == 0, "stagger: no violations (%s)", F.first_violation);
}

// ---- link mode ring gate: interrupt-driven receive, safety poll, sends never gated ----

static BtHost g_lh;
static BtLink g_link;
#ifdef DSPI_BT_DUO
static BtDuo g_lduo;   // the link's splitter: one host, so everything below must hold unchanged
static BtHost g_lhp;   // test_bt_link_duo() alone: a second host on it, the headphones'
static bool g_link_two;
#endif

static void link_force(void);

// Link mode on a READY controller, the host forced to connected and idle (no script, no scan change).
static void link_connected(void) {
    bt_setup(&g_blobs);
    boot(false);
    CHECK(bt_run(3e6), "link gate: Bluetooth READY");
    memset(&g_link, 0, sizeof g_link);
    g_link.host = &g_lh;
#ifdef DSPI_BT_DUO
    memset(&g_lduo, 0, sizeof g_lduo);
    g_lduo.phone = &g_lh;
    if (g_link_two) {
        memset(&g_lhp, 0, sizeof g_lhp);
        g_lhp.ops.source = true;
        g_lduo.hp = &g_lhp;
        g_lduo.hp_scan = BT_SCAN_PAGE;
    }
    g_link.duo = &g_lduo;
#endif
    bt_ctl_attach(&RB.bt, &g_link);
    link_force();
}

// After the host (re)starts: forced connected and idle.
static void link_force(void) {
    for (int n = 0; n < 100 && g_link.readies != RB.bt.readies; n++) pass();
    CHECK(g_link.readies == RB.bt.readies, "link gate: host started");
    g_link.tx_total = 0;
    g_link.tx_stage = LINK_TX_ROOM;
    g_lh.state = BT_HOST_READY;
    g_lh.waiting = false;
    g_lh.cmd_credits = 1;
    g_lh.scan = g_lh.scan_set = 0;
    g_lh.connected = true;
    g_lh.handle = 0x000B;
#ifdef DSPI_BT_DUO
    if (g_lduo.hp) {   // the second host likewise, on a handle of its own; nothing is out and nothing to write
        g_lhp.state = BT_HOST_READY;
        g_lhp.waiting = false;
        g_lhp.cmd_credits = 1;
        g_lhp.scan = g_lhp.scan_set = 0;
        g_lhp.connected = true;
        g_lhp.handle = 0x000C;
        g_lduo.hp_up = true;
        g_lduo.owner = BT_DUO_NONE;
        g_lduo.credits = 1;
        g_lduo.scan_set = 0;
    }
#endif
    passes(200);
}

// One ACL packet of an iPhone SBC media packet's size, on a channel nobody opened.
static void link_queue_acl(void) {
    static uint8_t p[965];
    memset(p, 0x5A, sizeof p);
    p[0] = 0x0B; p[1] = 0x20;                          // handle 0x000B, first automatically flushable
    p[2] = (uint8_t)(sizeof p - 4); p[3] = (uint8_t)((sizeof p - 4) >> 8);
    p[4] = (uint8_t)(sizeof p - 8); p[5] = (uint8_t)((sizeof p - 8) >> 8);
    p[6] = 0x41; p[7] = 0x00;
    fake_bt_queue(&F, 2, p, sizeof p);
}

// Passes until `want` records have been received in total; the simulated time it took.
static double link_wait_recs(uint32_t want, double max_us) {
    double t0 = F.now;
    while (g_link.rx_recs < want && F.now - t0 < max_us) pass();
    return F.now - t0;
}

#ifdef DSPI_BT_DUO
// An L2CAP echo request on a link: the host connected on that handle answers it.
static void link_echo(uint16_t handle, uint8_t id) {
    uint8_t p[14] = { 0, 0, 10, 0, 6, 0, 0x01, 0x00, 0x08, 0, 2, 0, 0xA5, 0x5A };
    p[0] = (uint8_t)handle;
    p[1] = (uint8_t)(0x20u | handle >> 8);
    p[9] = id;
    fake_bt_queue(&F, 2, p, sizeof p);
}

// Two hosts on the link's splitter, each connected on a handle: a record reaches the host of its handle, and
// that host's answer leaves through the ring.
static void test_bt_link_duo(void) {
    g_link_two = true;
    link_connected();
    g_link_two = false;
    CHECK(g_link.duo == &g_lduo && g_lduo.hp == &g_lhp && g_lhp.connected && g_lh.connected, "link duo: two hosts on the link, both connected");
    CHECK(g_lh.acl_credits_max == 2 && g_lhp.acl_credits_max == 3, "link duo: ACL packets, phone %u and headphones %u", g_lh.acl_credits_max,
          g_lhp.acl_credits_max);
    static const struct { uint16_t handle; uint8_t id; } k[2] = { { 0x000C, 0x31 }, { 0x000B, 0x32 } };
    for (int i = 0; i < 2; i++) {
        BtHost *to = i ? &g_lh : &g_lhp, *other = i ? &g_lhp : &g_lh;
        const char *who = i ? "phone" : "headphone";
        uint16_t in = to->n[BT_N_ACL_IN], out = to->n[BT_N_ACL_OUT], oin = other->n[BT_N_ACL_IN], oout = other->n[BT_N_ACL_OUT];
        uint32_t recs = g_link.rx_recs, h2b = F.bt_h2b_recs;
        link_echo(k[i].handle, k[i].id);
        double dt = link_wait_recs(recs + 1u, 20000.0);
        CHECK(g_link.rx_recs == recs + 1u && to->n[BT_N_ACL_IN] == in + 1 && other->n[BT_N_ACL_IN] == oin,
              "link duo: a record for handle %04X reaches the %s host alone, in %.0f us", k[i].handle, who, dt);
        int n = 0;
        while (F.bt_h2b_recs == h2b && n++ < 50) pass();
        const FakeBtRec *r = fake_bt_h2b(&F, h2b);
        CHECK(F.bt_h2b_recs == h2b + 1u && n <= 4 && to->n[BT_N_ACL_OUT] == out + 1 && other->n[BT_N_ACL_OUT] == oout,
              "link duo: the %s host's answer leaves through the ring in %d passes", who, n);
        CHECK(r && r->type == 2 && r->len == 14 && r->data[0] == (uint8_t)k[i].handle && !(r->data[1] & 0x0F) && r->data[6] == 0x01 &&
              r->data[8] == 0x09 && r->data[9] == k[i].id && r->data[12] == 0xA5,
              "link duo: it is the echo of the %s's request, on its handle", who);
        passes(50);
    }
    // A record for a handle neither is connected on: counted, taken by no host, and nothing is sent for it.
    uint16_t in_p = g_lh.n[BT_N_ACL_IN], in_h = g_lhp.n[BT_N_ACL_IN];
    uint32_t recs = g_link.rx_recs, h2b = F.bt_h2b_recs;
    link_echo(0x0033, 0x33);
    link_wait_recs(recs + 1u, 20000.0);
    passes(50);
    CHECK(g_link.rx_recs == recs + 1u && g_lduo.stray == 1 && g_lhp.n[BT_N_ACL_IN] == in_h && g_lh.n[BT_N_ACL_IN] == in_p && F.bt_h2b_recs == h2b,
          "link duo: a record for no link is counted and dropped (%u stray)", g_lduo.stray);
    CHECK(F.violations == 0, "link duo: no violations (%s)", F.first_violation);
}
#endif

static void test_bt_link_gate(void) {
    link_connected();

    // Connected and idle: the ring is read only by the safety poll.
    uint32_t r0 = F.bt_b2h_in_reads;
    double s0 = F.now;
    passes(12500);
    double rate = (F.bt_b2h_in_reads - r0) / ((F.now - s0) / 1e6);
    CHECK(rate > 150.0 && rate < 260.0, "link gate: idle connected ring reads %.0f/s (safety poll only)", rate);

    // A stream at an iPhone's packet rate: every packet taken on its interrupt, quickly.
    uint32_t recs = g_link.rx_recs, h2b = F.bt_h2b_recs;
    r0 = F.bt_b2h_in_reads;
    s0 = F.now;
    double worst = 0;
    for (int k = 0; k < 86; k++) {
        link_queue_acl();
        double dt = link_wait_recs(recs + 1u + (uint32_t)k, 20000.0);
        if (dt > worst) worst = dt;
        while (F.now - s0 < 23220.0 * (k + 1)) pass();
    }
    double per = (double)(F.bt_b2h_in_reads - r0) / 86.0;
    CHECK(g_link.rx_recs == recs + 86u && g_lh.n[BT_N_ACL_IN] >= 86u, "link gate: 86 packets received (%u)",
          g_link.rx_recs - recs);
    CHECK(worst < 3000.0, "link gate: worst receive %.0f us on the interrupt", worst);
    CHECK(per < 7.0, "link gate: %.1f ring index reads per packet", per);
    CHECK(F.bt_h2b_recs == h2b, "link gate: the stream sent nothing");

    // Records queued behind one interrupt follow at once: the index read covers them, no safety wait.
    recs = g_link.rx_recs;
    passes(100);
    link_queue_acl();
    link_queue_acl();
    link_queue_acl();
    double dt = link_wait_recs(recs + 3u, 20000.0);
    // The payload moves one 64 B read per pass: about 8 more passes a record than 128 B steps.
    CHECK(g_link.rx_recs == recs + 3u && dt < 4500.0 + 3 * 8 * PASS_US, "link gate: three queued records in %.0f us", dt);

    // Missed interrupts: records arrive with the ring bit never raised, each within the safety bound.
    F.bt_no_fc = true;
    worst = 0;
    for (int k = 0; k < 40; k++) {
        recs = g_link.rx_recs;
        fake_advance(&F, 777.0 * (k % 9));
        link_queue_acl();
        dt = link_wait_recs(recs + 1u, 50000.0);
        CHECK(g_link.rx_recs == recs + 1u, "link gate: missed interrupt %d still received", k);
        if (dt > worst) worst = dt;
    }
    CHECK(worst > 3000.0 && worst < 5000.0 + 2500.0, "link gate: worst receive %.0f us with no interrupt", worst);

    // Sends are never gated, and the reply to one is read within RX_POLL_US with no interrupt.
    passes(100);
    r0 = F.bt_b2h_in_reads;
    int n;
    for (n = 0; F.bt_b2h_in_reads == r0 && n < 1000; n++) pass();   // just after a safety check
    h2b = F.bt_h2b_recs;
    bt_host_set_scan(&g_lh, BT_SCAN_PAGE);
    n = 0;
    while (F.bt_h2b_recs == h2b && n++ < 50) pass();
    CHECK(F.bt_h2b_recs == h2b + 1u && n <= 4, "link gate: the command went out in %d passes", n);
    CHECK(g_lh.waiting, "link gate: the host waits for the reply");
    double t0 = F.now;
    while (g_lh.waiting && F.now - t0 < 20000.0) pass();
    CHECK(!g_lh.waiting && F.now - t0 < 500.0 + 500.0 + 1000.0, "link gate: reply in %.0f us with no interrupt",
          F.now - t0);
    F.bt_no_fc = false;

    // Streaming with records announced: the safety read waits RX_STREAM_US. A record it finds first
    // (a missed interrupt) brings the 5 ms bound back until an interrupt announces one again.
    g_lh.av.state = BT_AV_STREAMING;
    recs = g_link.rx_recs;
    link_queue_acl();
    link_wait_recs(recs + 1u, 20000.0);
    r0 = F.bt_b2h_in_reads;
    s0 = F.now;
    passes(12500);
    double srate = (F.bt_b2h_in_reads - r0) / ((F.now - s0) / 1e6);
    CHECK(RB.bt.rx_announced && srate > 35.0 && srate < 65.0, "link gate: streaming ring reads %.0f/s", srate);
    F.bt_no_fc = true;
    double sworst = 0;
    for (int k = 0; k < 2; k++) {
        recs = g_link.rx_recs;
        link_queue_acl();
        dt = link_wait_recs(recs + 1u, 50000.0);
        CHECK(g_link.rx_recs == recs + 1u && !RB.bt.rx_announced, "link gate: streaming missed interrupt %d received", k);
        if (k == 0) sworst = dt;
        else CHECK(dt < 5000.0 + 2500.0, "link gate: the next missed one in %.0f us", dt);
    }
    CHECK(sworst < 20000.0 + 2500.0, "link gate: worst receive %.0f us streaming with no interrupt", sworst);
    F.bt_no_fc = false;
    recs = g_link.rx_recs;
    link_queue_acl();
    link_wait_recs(recs + 1u, 20000.0);
    CHECK(RB.bt.rx_announced, "link gate: an announced record restores the stream interval");
    g_lh.av.state = BT_AV_IDLE;
    CHECK(RB.bt.bus_errors == 0 && RB.bt.ring.faults == 0 && g_link.rx_drops == 0, "link gate: no ring errors");
    CHECK(F.violations == 0, "link gate: no violations (%s)", F.first_violation);
    printf("link gate: idle %.0f ring reads/s, %.1f per packet, worst %.0f us without the interrupt; streaming %.0f/s, "
           "worst %.0f us\n", rate, per, worst, srate, sworst);
    CHECK(!bt_ctl_resets(&RB.bt), "link gate: nothing of an earlier link is left while one runs");
    bt_ctl_detach(&RB.bt, &RB.bus);
    CHECK(bt_ctl_resets(&RB.bt), "link gate: after a detach the controller still has the link");
    uint16_t up = RB.bt.readies;
    pass();
    CHECK(bt_ctl_resets(&RB.bt) && RB.bt.readies == up, "link gate: and until its reset is through");
    for (int n = 0; n < 100000 && RB.bt.readies == up; n++) pass();
    CHECK(RB.bt.readies != up && !bt_ctl_resets(&RB.bt), "link gate: then no more");
}

// ---- link mode payload reads that do not wait: the bus is leased between passes ----

static uint8_t g_pkt[16][965];
static uint32_t g_pkt_n;

// One ACL record with a payload pattern of its own, kept to compare with what the link reads.
static const uint8_t *link_queue_pat(void) {
    uint8_t *p = g_pkt[g_pkt_n++ & 15u];
    for (uint32_t i = 8; i < sizeof g_pkt[0]; i++) p[i] = (uint8_t)(i * 7u + g_pkt_n * 13u);
    p[0] = 0x0B; p[1] = 0x20;
    p[2] = (uint8_t)(sizeof g_pkt[0] - 4); p[3] = (uint8_t)((sizeof g_pkt[0] - 4) >> 8);
    p[4] = (uint8_t)(sizeof g_pkt[0] - 8); p[5] = (uint8_t)((sizeof g_pkt[0] - 8) >> 8);
    p[6] = 0x41; p[7] = 0x00;
    fake_bt_queue(&F, 2, p, sizeof g_pkt[0]);
    return p;
}

// Passes until the link holds the bus with a read in flight.
static bool link_until_lease(void) {
    for (int n = 0; n < 200 && !RB.bus.lease; n++) pass();
    return RB.bus.lease == RADIO_LEASE_BT && RB.bus.state == RADIO_BUS_RUN;
}

// Passes until the record is whole in rx (read, not yet handed on); true if it matches what was queued.
static bool link_record_ok(const uint8_t *p) {
    uint32_t recs = g_link.rx_recs;
    for (int n = 0; n < 2000 && !(g_link.rx_len && g_link.rx_stage != LINK_RX_READ) && g_link.rx_recs == recs; n++)
        pass();
    bool ok = g_link.rx_len == sizeof g_pkt[0] && memcmp(g_link.rx + BT_RING_REC_HDR, p, sizeof g_pkt[0]) == 0;
    link_wait_recs(recs + 1u, 20000.0);
    return ok && g_link.rx_recs == recs + 1u;
}

// Every refusal a held lease owes, and a service pass that touches nothing. False on any slip.
static bool lease_excludes(void) {
    _Alignas(4) uint8_t junk[8];
    RadioSeg s = { junk, 8, 1, 0 };
    uint32_t v, t = F.txns, w = F.win_writes;
    bool ok = radio_reg_read(&RB.bus, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4, &v) == RADIO_ERR_BUSY &&
              radio_bus_start(&RB.bus, radio_cmd(false, RADIO_FN_BUS, 0x14, 4), &s, 1) == RADIO_ERR_BUSY &&
              radio_f2_read_start(&RB.bus, 8, junk, 8) == RADIO_ERR_BUSY && radio_bus_finish(&RB.bus) == RADIO_ERR_BUSY &&
              radio_bus_quiesce(&RB.bus, 10) == RADIO_ERR_BUSY;
    radio_svc_poll(&RB.svc);
    return ok && F.txns == t && F.win_writes == w && RB.bus.lease == RADIO_LEASE_BT;
}

static void test_bt_async_rx(void) {
    link_connected();
    g_pkt_n = 0;

    // Ten records (the 4 KB ring wraps twice) beside Wi-Fi traffic: every leased pass excludes the
    // rest of the bus, every record arrives intact, and no pass gets long.
    uint32_t ev = RB.svc.stats.events, aborts = F.aborts, e0 = RB.bt.bus_errors;
    fake_queue_event(&F, 16, 400);
    CHECK(radio_iovar_set(&RB.svc, "gpioout", vgpio, 8) == RADIO_OK, "async rx: ioctl queued");
    int leased = 0, slips = 0, good = 0, r = RADIO_PENDING;
    double worst = 0;
    uint16_t len;
    int32_t st;
    for (int k = 0; k < 10; k++) {
        const uint8_t *p = link_queue_pat();
        uint32_t recs = g_link.rx_recs;
        bool seen = false, ok = false;
        for (int n = 0; n < 2000 && g_link.rx_recs == recs; n++) {
            double t0 = F.now;
            radio_boot_poll(&RB);
            if (F.now - t0 > worst) worst = F.now - t0;
            fake_advance(&F, PASS_US);
            if (!radio_ioctl_idle(&RB.svc)) r = radio_ioctl_poll(&RB.svc, &len, &st);   // as wireless.c does
            if (RB.bus.lease) {
                leased++;
                if (!lease_excludes()) slips++;
            }
            if (!seen && g_link.rx_len && g_link.rx_stage != LINK_RX_READ) {
                seen = true;
                ok = g_link.rx_len == sizeof g_pkt[0] && memcmp(g_link.rx + BT_RING_REC_HDR, p, sizeof g_pkt[0]) == 0;
            }
        }
        if (ok && g_link.rx_recs == recs + 1u) good++;
    }
    CHECK(good == 10, "async rx: %d of 10 records intact across the ring wrap", good);
    CHECK(leased >= 10 * 15 && slips == 0, "async rx: %d leased pass ends, %d let another transaction through", leased, slips);
    CHECK(RB.svc.stats.events == ev + 1 && r == RADIO_OK, "async rx: Wi-Fi event received and ioctl answered alongside");
    CHECK(worst < 250.0, "async rx: worst pass %.0f us", worst);
    CHECK(F.aborts == aborts && RB.bt.bus_errors == e0, "async rx: no aborts or errors");

    // A bench pause started under a lease runs once the read is collected; the record survives.
    const uint8_t *p = link_queue_pat();
    CHECK(link_until_lease(), "async rx: lease before the pause");
    pause_run(1, 1);
    CHECK(link_record_ok(p), "async rx: record intact around the pause");

    // A quiesce (flash write) runs the read to its end and keeps it for the holder; quiet until resume.
    p = link_queue_pat();
    CHECK(link_until_lease(), "async rx: lease before the quiesce");
    CHECK(radio_svc_quiesce(&RB.svc, 1000) == RADIO_OK && RB.bus.state == RADIO_BUS_DONE && !F.in_txn,
          "async rx: quiesce settles the read, CS high");
    uint32_t t = F.txns;
    passes(30);
    CHECK(F.txns == t && !RB.bus.lease, "async rx: collected while quiesced, no transaction");
    radio_svc_resume(&RB.svc);
    CHECK(link_record_ok(p), "async rx: record intact after the quiesce");

    // A read that hangs under a quiesce is aborted; the chunk is read again after resume.
    p = link_queue_pat();
    CHECK(link_until_lease(), "async rx: lease before the hung quiesce");
    F.seg_end = F.now + 1e9;
    CHECK(radio_svc_quiesce(&RB.svc, 300) == RADIO_ERR_TIMEOUT && F.aborts == aborts + 1 && RB.bus.state == RADIO_BUS_IDLE,
          "async rx: quiesce aborts a hung read");
    passes(5);
    radio_svc_resume(&RB.svc);
    CHECK(link_record_ok(p) && RB.bt.bus_errors == e0 + 1, "async rx: record intact after the abort (errors +%u)",
          RB.bt.bus_errors - e0);

    // A read that hangs between passes times out on its own.
    p = link_queue_pat();
    CHECK(link_until_lease(), "async rx: lease before the hang");
    F.seg_end = F.now + 1e9;
    double h0 = F.now;
    for (int n = 0; n < 200 && RB.bt.bus_errors == e0 + 1; n++) pass();
    CHECK(RB.bt.bus_errors == e0 + 2 && F.aborts == aborts + 2 && F.now - h0 < 2000.0 + 3 * PASS_US,
          "async rx: hung read aborted after %.0f us", F.now - h0);
    CHECK(link_record_ok(p), "async rx: record intact after the timeout");

    // A status error in the read's own status word: counted, the chunk read again.
    p = link_queue_pat();
    CHECK(link_until_lease(), "async rx: lease before the status error");
    RB.bt.xfer[(RADIO_F1_PAD_BYTES + RB.bt.xfer_n) / 4u] |= RADIO_ST_HOST_ERR;
    uint32_t se = RB.bus.status_errors;
    pass();
    CHECK(RB.bt.bus_errors == e0 + 3 && RB.bus.status_errors == se + 1, "async rx: status error counted");
    CHECK(link_record_ok(p), "async rx: record intact after the status error");

    // A send asked for under a lease goes out within a few passes.
    passes(100);
    link_queue_pat();
    CHECK(link_until_lease(), "async rx: lease before the send");
    uint32_t h2b = F.bt_h2b_recs;
    bt_host_set_scan(&g_lh, BT_SCAN_PAGE);
    int n = 0;
    while (F.bt_h2b_recs == h2b && n++ < 50) pass();
    CHECK(F.bt_h2b_recs == h2b + 1u && n <= 4, "async rx: the command went out in %d passes under a stream", n);
    link_wait_recs(g_link.rx_recs + 1u, 20000.0);
    for (n = 0; n < 1000 && g_lh.waiting; n++) pass();

    // A radio restart mid-read drops the lease with the link; Bluetooth comes back.
    link_queue_pat();
    CHECK(link_until_lease(), "async rx: lease before the restart");
    uint32_t ab = F.aborts;
    radio_boot_restart(&RB, false);
    CHECK(!RB.bus.lease && RB.bus.state == RADIO_BUS_IDLE && F.aborts == ab + 1, "async rx: restart drops the lease");
    CHECK(boot(false) == RADIO_STATE_UP && bt_run(3e6), "async rx: Wi-Fi and Bluetooth back after the restart");
    link_force();
    p = link_queue_pat();
    CHECK(link_record_ok(p), "async rx: a record after the restart");

    // Detach mid-read ends it at once: the link's memory is reused as soon as detach returns.
    link_queue_pat();
    CHECK(link_until_lease(), "async rx: lease before the detach");
    ab = F.aborts;
    F.seg_end = F.now + 1e9;   // still moving when detach comes
    bt_ctl_detach(&RB.bt, &RB.bus);
    CHECK(!RB.bus.lease && RB.bus.state == RADIO_BUS_IDLE && !F.in_txn && F.aborts == ab + 1,
          "async rx: detach aborts the read in flight");
    memset(&g_link, 0xEE, sizeof g_link);
    passes(2000);
    CHECK(RB.bt.state == BT_STATE_READY && !RB.bus.lease, "async rx: controller READY again without the link");
    CHECK(F.violations == 0, "async rx: no violations (%s)", F.first_violation);
    printf("async rx: %d leased pass ends, worst pass %.0f us\n", leased, worst);
}

// ---- poll gate: the service only when due, and the main loop's deadline ----

// A declined radio_svc_due() must mean radio_svc_poll() would do nothing: run it anyway and compare.
static bool svc_skip_ok(int *declined) {
    if (radio_svc_due(&RB.svc, fake_ops.now_us(&F))) return true;
    static RadioSvc a;
    static RadioBus b;
    memcpy(&a, &RB.svc, sizeof a);
    memcpy(&b, &RB.bus, sizeof b);
    uint32_t t = F.txns;
    radio_svc_poll(&RB.svc);
    (*declined)++;
    return F.txns == t && memcmp(&a, &RB.svc, sizeof a) == 0 && memcmp(&b, &RB.bus, sizeof b) == 0;
}

static void test_svc_due(void) {
    link_connected();
    int declined = 0, bad = 0, n = 0;
    uint16_t len;
    int32_t st;
    // Records, Wi-Fi events and frames, an ioctl and quiet stretches, checked before every pass.
    for (int k = 0; k < 30; k++) {
        if (k % 3 == 0) link_queue_pat();
        if (k % 4 == 1) fake_queue_event(&F, 16, 200);
        if (k % 5 == 2) fake_queue_data(&F, 300);
        if (k % 7 == 3 && radio_ioctl_idle(&RB.svc)) radio_iovar_set(&RB.svc, "gpioout", vgpio, 8);
        for (int i = 0; i < 300; i++, n++) {
            if (!svc_skip_ok(&declined)) bad++;
            pass();
            if (!radio_ioctl_idle(&RB.svc)) radio_ioctl_poll(&RB.svc, &len, &st);
        }
    }
    CHECK(bad == 0 && declined > n / 2, "service gate: %d of %d passes declined, %d declined calls acted", declined, n, bad);
    CHECK(F.violations == 0, "service gate: no violations (%s)", F.first_violation);
    printf("service gate: %d of %d passes skip the service\n", declined, n);
    bt_ctl_detach(&RB.bt, &RB.bus);
}

#define LEASE_HOLD_US RADIO_LEASE_WAIT_US
#define HK_US         5000u // IDLE_HK_US (wireless.c)

typedef struct {
    uint32_t due, polls, nobus, passes, early;   // early: polls inside a lease's hold-off
    double first_poll;                           // time of the first poll after mark, -1 until then
} Gate;
static Gate G;

// One main-loop pass as wireless_tick() and wireless_poll() make it, housekeeping aside.
static void gated_pass(void) {
    uint32_t now = fake_ops.now_us(&F);
    const RadioBus *b = &RB.bus;
    bool go = b->wait_us ? (uint16_t)(now - b->wait_t0) >= b->wait_us
                         : (int32_t)(now - G.due) >= 0 || fake_ops.irq_line(&F);
    G.passes++;
    if (go) {
        if (b->lease && (uint16_t)(now - b->wait_t0) < LEASE_HOLD_US) G.early++;
        if (G.first_poll < 0) G.first_poll = F.now;
        uint32_t x = RB.bus.transfers;
        radio_boot_up_pass(&RB, false);
        G.due = radio_boot_poll_due(&RB, fake_ops.now_us(&F), HK_US);
        G.polls++;
        G.nobus += RB.bus.transfers == x;
    }
    fake_advance(&F, PASS_US);
}

static void gated_for(double us) {
    double t0 = F.now;
    while (F.now - t0 < us) gated_pass();
}

static double gated_until_recs(uint32_t want, double max_us) {
    double t0 = F.now;
    while (g_link.rx_recs < want && F.now - t0 < max_us) gated_pass();
    return F.now - t0;
}

static void test_poll_gate(void) {
    link_connected();
    memset(&G, 0, sizeof G);
    G.first_poll = -1;
    G.due = fake_ops.now_us(&F);
    gated_for(20000.0);

    // Connected and idle: polls only for the ring safety check and the interrupt backstop, each with bus work.
    Gate g0 = G;
    uint32_t irq0 = RB.svc.stats.irq_polls, r0 = F.bt_b2h_in_reads;
    gated_for(2e6);
    double polls = (G.polls - g0.polls) / 2.0, nobus = (G.nobus - g0.nobus) / 2.0;
    double ring = (F.bt_b2h_in_reads - r0) / 2.0, irq = (RB.svc.stats.irq_polls - irq0) / 2.0;
    CHECK(polls < 330.0 && nobus == 0.0, "poll gate: idle connected %.0f polls/s, %.0f/s with no bus transaction", polls, nobus);
    CHECK(ring > 150.0 && ring < 260.0 && irq > 90.0 && irq < 110.0,
          "poll gate: safety ring reads %.0f/s, interrupt backstop reads %.0f/s", ring, irq);

    // The backstop keeps its 10 ms with the line low: the longest gap between interrupt register reads.
    double last = F.now, gap = 0;
    uint32_t ip = RB.svc.stats.irq_polls;
    while (F.now - last < 50000.0 && gap < 1e6) {
        gated_pass();
        if (RB.svc.stats.irq_polls != ip) {
            if (F.now - last > gap) gap = F.now - last;
            ip = RB.svc.stats.irq_polls;
            last = F.now;
            if (G.passes - g0.passes > 40000u) break;
        }
    }
    CHECK(gap <= RADIO_IRQ_BACKSTOP_US + 2 * PASS_US, "poll gate: interrupt backstop every %.0f us at most", gap);

    // A stream at an iPhone's packet rate: each record polled on its interrupt within a pass, received
    // as fast as ungated, and no poll inside a lease's hold-off.
    uint32_t recs = g_link.rx_recs;
    double worst_rx = 0, worst_wake = 0, s0 = F.now;
    g0 = G;
    for (int k = 0; k < 86; k++) {
        fake_advance(&F, 123.0 * (k % 7));
        link_queue_acl();
        G.first_poll = -1;
        double q = F.now, dt = gated_until_recs(recs + 1u + (uint32_t)k, 20000.0);
        if (G.first_poll >= 0 && G.first_poll - q > worst_wake) worst_wake = G.first_poll - q;
        if (dt > worst_rx) worst_rx = dt;
        while (F.now - s0 < 23220.0 * (k + 1)) gated_pass();
    }
    double sec = (F.now - s0) / 1e6;
    CHECK(g_link.rx_recs == recs + 86u, "poll gate: 86 packets received (%u)", g_link.rx_recs - recs);
    CHECK(worst_wake <= PASS_US + 1.0 && worst_rx < 3000.0,
          "poll gate: interrupt polled after %.0f us, record in %.0f us at worst", worst_wake, worst_rx);
    CHECK(G.early == 0, "poll gate: %u polls inside a lease hold-off", G.early);
    double stream_polls = (G.polls - g0.polls) / sec, stream_nobus = (G.nobus - g0.nobus) / sec;
    CHECK(stream_nobus <= 86.0 / sec + 1.0, "poll gate: streaming, %.0f polls/s, %.0f/s with no bus transaction (dispatch)",
          stream_polls, stream_nobus);

    // A leased read is collected once done, polled each pass past its hold-off (a fake read outlasts 38 us).
    double worst_lease = 0;
    link_queue_acl();
    for (int n = 0; n < 3000 && g_link.rx_recs == recs + 86u; n++) {
        uint16_t t0 = RB.bus.wait_t0;
        bool held = RB.bus.lease != 0;
        gated_pass();
        if (held && !RB.bus.lease) {
            double age = (double)(uint16_t)(fake_ops.now_us(&F) - t0);
            if (age > worst_lease) worst_lease = age;
        }
    }
    CHECK(worst_lease > 0 && worst_lease <= LEASE_HOLD_US + 2 * PASS_US + 1.0, "poll gate: leased read collected %.0f us after its start",
          worst_lease);

    // Missed interrupts: the safety timer alone still finds each record within 5 ms.
    F.bt_no_fc = true;
    double worst = 0;
    for (int k = 0; k < 20; k++) {
        recs = g_link.rx_recs;
        gated_for(777.0 * (k % 9));
        link_queue_acl();
        double dt = gated_until_recs(recs + 1u, 50000.0);
        CHECK(g_link.rx_recs == recs + 1u, "poll gate: missed interrupt %d still received", k);
        if (dt > worst) worst = dt;
    }
    F.bt_no_fc = false;
    CHECK(worst < 5000.0 + 2500.0, "poll gate: worst receive %.0f us with no interrupt", worst);

    // A send queued from outside a poll: within a few passes after wireless_wake(), within the ring
    // check's 5 ms without it. The reply comes on its interrupt.
    for (int w = 0; w < 2; w++) {
        gated_for(3000.0);
        uint32_t h2b = F.bt_h2b_recs;
        bt_host_set_scan(&g_lh, w ? 0 : BT_SCAN_PAGE);
        if (w == 0) G.due = fake_ops.now_us(&F);   // wireless_wake()
        double t0 = F.now;
        while (F.bt_h2b_recs == h2b && F.now - t0 < 20000.0) gated_pass();
        double sent = F.now - t0;
        CHECK(F.bt_h2b_recs == h2b + 1u && sent <= (w ? 5000.0 + 2 * PASS_US : 4 * PASS_US),
              "poll gate: send %s out in %.0f us", w ? "without a wake" : "after a wake", sent);
        t0 = F.now;
        while (g_lh.waiting && F.now - t0 < 20000.0) gated_pass();
        CHECK(!g_lh.waiting && F.now - t0 < 1500.0, "poll gate: its reply in %.0f us", F.now - t0);
    }

    // Wi-Fi: an event frame raises the line and is read at once; an ioctl started outside a poll
    // (with a wake) is answered while the radio is not idle, so every pass polls.
    uint32_t ev = RB.svc.stats.events;
    gated_for(3000.0);
    fake_queue_event(&F, 16, 200);
    double t0 = F.now;
    while (RB.svc.stats.events == ev && F.now - t0 < 20000.0) gated_pass();
    CHECK(RB.svc.stats.events == ev + 1 && F.now - t0 <= 6 * PASS_US, "poll gate: Wi-Fi event read in %.0f us", F.now - t0);
    gated_for(3000.0);
    CHECK(radio_iovar_set(&RB.svc, "gpioout", vgpio, 8) == RADIO_OK, "poll gate: ioctl queued");
    G.due = fake_ops.now_us(&F);
    uint16_t len;
    int32_t st;
    int r = RADIO_PENDING;
    t0 = F.now;
    while (r == RADIO_PENDING && F.now - t0 < 50000.0) {
        gated_pass();
        r = radio_ioctl_poll(&RB.svc, &len, &st);
    }
    CHECK(r == RADIO_OK && F.now - t0 < 2000.0, "poll gate: ioctl answered in %.0f us", F.now - t0);

    // Not connected: the interrupt backstop, the 10 ms ring check and the 5 ms housekeeping interval.
    g_lh.connected = false;
    gated_for(20000.0);
    g0 = G;
    gated_for(1e6);
    CHECK(G.polls - g0.polls <= 310u, "poll gate: not connected, %u polls/s", G.polls - g0.polls);
    CHECK(RB.bt.bus_errors == 0 && RB.bt.ring.faults == 0 && g_link.rx_drops == 0, "poll gate: no ring errors");
    CHECK(F.violations == 0, "poll gate: no violations (%s)", F.first_violation);
    printf("poll gate: idle connected %.0f polls/s (%.0f ring, %.0f backstop reads/s), streaming %.0f polls/s; "
           "interrupt polled within %.0f us, lease collected %.0f us after start, worst %.0f us with no interrupt\n",
           polls, ring, irq, stream_polls, worst_wake, worst_lease, worst);
    bt_ctl_detach(&RB.bt, &RB.bus);
}

typedef void (*BtInject)(void);
static uint8_t g_bt_bad[8192];
static void bi_none(void) {}
static void bi_mismatch(void) {   // the fake expects a patch with one data byte changed
    memcpy(g_bt_bad, syn_bt, syn_bt_len);
    g_bt_bad[syn_bt_len - 6] ^= 0xFF;
    F.expect_btfw = g_bt_bad;
}
static void bi_no_ring(void) { F.bt_ring_base = 0; }
static void bi_mute(void) { F.bt_mute_op = 0x1001; }
static void bi_status(void) { F.bt_fail_op = 0x1005; F.bt_fail_status = 0x0C; }
static void bi_bdaddr(void) { F.bt_ignore_bdaddr = true; }
static void bi_hw_error(void) { F.bt_hw_error_at = 4; }
static void bi_corrupt(void) { F.bt_corrupt_b2h_at = 3; }
static void bi_reset_mute(void) { F.bt_mute_op = 0x0C03; }

static void expect_bt_fail(const char *what, const RadioBlobs *b, BtInject inj, uint8_t err, uint8_t step) {
    bt_setup(b);
    inj();
    boot(false);
    check_up(what);
    bt_run(3e6);
    BtCtl *c = &RB.bt;
    CHECK(c->state == BT_STATE_ERROR && c->error == err && c->error_step == step,
          "%s: Bluetooth state %u error %u step %u, expected error %u step %u", what, c->state, c->error,
          c->error_step, err, step);
    CHECK(RB.state == RADIO_STATE_UP && F.powered, "%s: Wi-Fi stays UP", what);
    CHECK(c->worst_us <= BT_CALL_BUDGET_US, "%s: worst bt_ctl_poll %u us", what, c->worst_us);
    // Wi-Fi keeps working, and Bluetooth stays down without touching the bus.
    CHECK(radio_iovar_set(&RB.svc, "gpioout", vgpio, 8) == RADIO_OK, "%s: Wi-Fi ioctl queued", what);
    uint16_t len;
    int32_t st;
    int r = RADIO_PENDING, n = 0;
    while ((r = radio_ioctl_poll(&RB.svc, &len, &st)) == RADIO_PENDING && n++ < 10000) pass();
    CHECK(r == RADIO_OK, "%s: Wi-Fi ioctl answered after the Bluetooth failure", what);
    uint32_t cmds = F.bt_cmds, wr = F.bt_host_ctrl_writes + F.bt_patch_writes;
    passes(2000);
    CHECK(c->state == BT_STATE_ERROR && F.bt_cmds == cmds && F.bt_host_ctrl_writes + F.bt_patch_writes == wr,
          "%s: stays in ERROR, nothing more sent", what);
    CHECK(F.violations == 0, "%s: no contract violations (%s)", what, F.first_violation);
}

static void test_bt_faults(void) {
    RadioBlobs b = g_blobs;
    expect_bt_fail("BT firmware never ready", &b, bi_mismatch, BT_E_FW_TIMEOUT, BT_STEP_FW_READY);
    CHECK(RB.bt.polls >= 10, "firmware-ready timeout after %u polls", RB.bt.polls);
    expect_bt_fail("BT ring base 0", &b, bi_no_ring, BT_E_NO_RING, BT_STEP_RING);
    expect_bt_fail("BT no HCI response", &b, bi_mute, BT_E_HCI_TIMEOUT, BT_STEP_HCI);
    CHECK(RB.bt.error_detail == 0x1001, "HCI timeout names opcode 0x%04X", RB.bt.error_detail);
    expect_bt_fail("BT reset unanswered", &b, bi_reset_mute, BT_E_HCI_TIMEOUT, BT_STEP_HCI);
    CHECK(RB.bt.error_detail == 0x0C03, "HCI timeout names HCI_Reset");
    expect_bt_fail("BT HCI status error", &b, bi_status, BT_E_HCI, BT_STEP_HCI);
    CHECK(RB.bt.error_detail == ((BT_HCI_E_STATUS << 8) | 0x0C), "HCI status detail 0x%04X", RB.bt.error_detail);
    expect_bt_fail("BT BD_ADDR not applied", &b, bi_bdaddr, BT_E_HCI, BT_STEP_HCI);
    CHECK(RB.bt.error_detail >> 8 == BT_HCI_E_BDADDR, "BD_ADDR detail 0x%04X", RB.bt.error_detail);
    static const uint8_t otp[6] = { 0xac, 0x1f, 0x12, 0xa2, 0x43, 0x43 };
    CHECK(memcmp(RB.bt.hci.info.bd_addr, otp, 6) == 0, "the OTP default address came back");
    expect_bt_fail("BT Hardware Error", &b, bi_hw_error, BT_E_HCI, BT_STEP_HCI);
    CHECK(RB.bt.error_detail >> 8 == BT_HCI_E_HW_ERROR && RB.bt.hci.hw_error_code == 0x42,
          "Hardware Error detail 0x%04X", RB.bt.error_detail);
    expect_bt_fail("BT corrupt B2H index", &b, bi_corrupt, BT_E_RING, BT_STEP_HCI);

    RadioBlobs nb = b;
    nb.btfw = NULL;
    nb.btfw_len = 0;
    expect_bt_fail("BT missing patch", &nb, bi_none, BT_E_NO_PATCH, BT_STEP_CHECK);
    CHECK(F.bt_patch_writes == 0 && F.sdio_intmask == 0xF0 && !F.bt_woken, "missing patch: nothing written");

    static uint8_t trunc[640];
    memcpy(trunc, syn_bt, syn_bt_len);
    nb = b;
    nb.btfw = trunc;
    nb.btfw_len = syn_bt_len - 4;   // terminator gone
    expect_bt_fail("BT patch without terminator", &nb, bi_none, BT_E_PATCH_FORMAT, BT_STEP_CHECK);
    CHECK(F.bt_patch_writes == 0, "malformed patch: nothing written");
    static uint8_t typed[640];
    memcpy(typed, syn_bt, syn_bt_len);
    typed[1 + syn_bt[0] + 1 + 6 + 3] = 2;   // second record becomes type 2
    nb.btfw = typed;
    nb.btfw_len = syn_bt_len;
    expect_bt_fail("BT patch with a type 2 record", &nb, bi_none, BT_E_PATCH_FORMAT, BT_STEP_CHECK);
    static uint8_t nover[640];
    memcpy(nover, syn_bt, syn_bt_len);
    nover[nover[0]] = 'X';   // version string not terminated
    nb.btfw = nover;
    expect_bt_fail("BT patch version unterminated", &nb, bi_none, BT_E_PATCH_FORMAT, BT_STEP_CHECK);

    // A failed bring-up keeps its error; the next Wi-Fi restart brings Bluetooth up.
    bt_setup(&b);
    F.bt_mute_op = 0x1001;
    boot(false);
    bt_run(3e6);
    F.bt_mute_op = 0;
    boot(false);
    CHECK(bt_run(3e6) && RB.bt.error == BT_E_HCI_TIMEOUT && RB.bt.boots == 2 && RB.bt.readies == 1,
          "Bluetooth READY after a restart, last error kept");
    CHECK(F.violations == 0, "retry: no violations (%s)", F.first_violation);
}

static void test_bt_restart_each_step(void) {
    static const uint8_t steps[] = { BT_STEP_CHECK, BT_STEP_IRQ, BT_STEP_WAKE, BT_STEP_PATCH, BT_STEP_FW_READY,
                                     BT_STEP_RING, BT_STEP_AWAKE, BT_STEP_HOST_READY, BT_STEP_HCI };
    for (unsigned i = 0; i < sizeof steps; i++) {
        bt_setup(&g_blobs);
        boot(false);
        // Slow bus calls so each slice ends after one access and every sub-step is visible.
        F.op_us = 30.0;
        bool at = bt_until_step(steps[i]);
        if (at && steps[i] == BT_STEP_PATCH) passes(3);
        if (at && steps[i] == BT_STEP_HCI) passes(30);
        CHECK(at && RB.bt.step == steps[i], "restart test: reached step %u (at %u state %u)", steps[i], RB.bt.step,
              RB.bt.state);
        F.op_us = 0.3;
        boot(false);
        check_up("restart during Bluetooth");
        CHECK(bt_run(3e6) && RB.bt.boots == 2 && RB.bt.readies == 1 && RB.bt.error == BT_E_NONE,
              "restart at step %u: Bluetooth READY again (state %u error %u)", steps[i], RB.bt.state, RB.bt.error);
        CHECK(F.violations == 0, "restart at step %u: no violations (%s)", steps[i], F.first_violation);
    }
}

static void test_bt_main_loop_gap(const RadioBlobs *b, const char *what) {
    // 30 ms stalls during the patch and the firmware-ready wait do not fail the bring-up.
    bt_setup(b);
    boot(false);
    int patch_gaps = 0, ready_gaps = 0, n = 0;
    while (RB.bt.state == BT_STATE_BOOTING && n++ < 100000) {
        if (RB.bt.step == BT_STEP_PATCH) patch_gaps++;
        if (RB.bt.step == BT_STEP_FW_READY) ready_gaps++;
        if (RB.bt.step == BT_STEP_PATCH || RB.bt.step == BT_STEP_FW_READY) fake_advance(&F, 30000.0);
        pass();
    }
    CHECK(patch_gaps >= 2 && ready_gaps >= 5, "%s: stalled %d patch and %d firmware-ready passes", what,
          patch_gaps, ready_gaps);
    check_bt_ready(what);
    CHECK(F.aborts == 0, "no transfer aborted (%u)", F.aborts);
}

static void test_bt_quiesce(void) {
    static const uint8_t steps[] = { BT_STEP_PATCH, BT_STEP_FW_READY, BT_STEP_HCI };
    bt_setup(&g_blobs);
    boot(false);
    for (unsigned i = 0; i < sizeof steps; i++) {
        CHECK(bt_until_step(steps[i]), "quiesce: reached step %u", steps[i]);
        CHECK(radio_svc_quiesce(&RB.svc, 5000) == RADIO_OK, "quiesce at step %u", steps[i]);
        uint32_t txns = F.txns, wr = F.bt_patch_writes;
        uint16_t off = RB.bt.patch_off, polls = RB.bt.polls;
        uint8_t step = RB.bt.step;
        passes(500);
        CHECK(F.txns == txns && F.bt_patch_writes == wr && RB.bt.patch_off == off && RB.bt.polls == polls &&
              RB.bt.step == step, "step %u: nothing moves while quiesced", steps[i]);
        radio_svc_resume(&RB.svc);
    }
    bt_run(3e6);
    check_bt_ready("Bluetooth after quiesces");
}

#ifndef RADIO_BOOT_TEST_NO_MAIN
int main(int argc, char **argv) {
    make_synthetic();
    make_synthetic_bt();
    RadioBlobs syn = { syn_fw, syn_fw_len, syn_clm, syn_clm_len, syn_nvram, syn_nvram_len, syn_bt, syn_bt_len };
    g_blobs = syn;
    test_crc();
    test_boot_ok(&syn, "synthetic boot");
    test_unpadded_responses();
    test_faults();
    test_verify();
    test_pause();
    test_heartbeat();
    test_quiesce();
    test_restart();
    test_main_loop_gap();
    test_frames();
    test_credit_stall();
    test_async_boot();
    test_bt_patch_facts(syn_bt, syn_bt_len, false);
    test_bt_ok(&syn, "synthetic Bluetooth");
    test_bt_irq_line();
    test_bt_stagger();
    test_bt_link_gate();
#ifdef DSPI_BT_DUO
    test_bt_link_duo();
#endif
    test_bt_async_rx();
    test_svc_due();
    test_poll_gate();
    test_bt_faults();
    test_bt_restart_each_step();
    test_bt_main_loop_gap(&syn, "Bluetooth with main-loop stalls");
    test_bt_quiesce();

    if (argc == 5) {
        RadioBlobs real = { 0 };
        real.fw = load(argv[1], &real.fw_len);
        real.clm = load(argv[2], &real.clm_len);
        real.nvram = load(argv[3], &real.nvram_len);
        real.btfw = load(argv[4], &real.btfw_len);
        if (real.fw && real.clm && real.nvram && real.btfw) {
            g_blobs = real;
            test_boot_ok(&real, "real-blob boot");
            test_verify();
            test_pause();
            test_bt_patch_facts(real.btfw, real.btfw_len, true);
            test_bt_ok(&real, "real Bluetooth patch");
            test_bt_main_loop_gap(&real, "real patch with main-loop stalls");
        } else {
            printf("real blobs not readable, skipped\n");
        }
        free((void *)real.fw);
        free((void *)real.clm);
        free((void *)real.nvram);
        free((void *)real.btfw);
    }
    fake_free(&F);
    free(syn_fw);
    free(syn_clm);
    free(syn_nvram);
    return test_summary("radio_boot_test");
}
#endif
