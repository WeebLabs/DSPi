/*
 * bt_host_test.c: scripted HCI traces through the Bluetooth host (bt_host.c, bt_l2cap.c, bt_sdp.c,
 * bt_avdtp.c): configuration, connection, Just Works pairing and bonds, L2CAP with security,
 * SDP with continuation, AVDTP signalling, media statistics, fragmentation both ways, fuzz.
 */
#include <stdlib.h>
#include <string.h>

#include "bt_host.h"
#include "bt_auto.h"
#include "bt_hci.h"
#include "bt_play.h"
#include "sbc_dec.h"
#include "sbc_bench_frames.h"
#include "test_util.h"
#include "via_duo.h"   // last: with -DTEST_VIA_DUO the host calls below go through the splitter

static BtHost g_h;
static uint8_t g_out[1100], g_type;
static uint16_t g_n;
static uint32_t g_now = 1000;
static const uint8_t k_phone[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
static const uint8_t k_other[6] = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06 };
#define HANDLE 0x000Bu
// The configuration script before the scan write: BR/EDR, then the three LE steps (bt_le.c).
#define SCRIPT_OPS 0x0C01, 0x0C56, 0x080F, 0x0C24, 0x0C13, 0x0C52, 0x0C47, 0x0C43, 0x0C18, 0x0C6D, 0x2001, 0x2024
#define T_BT 5u   // the Bluetooth input as the return tests number it
// media_aac and aac_off (the AAC cases set their own), then the BLE control callbacks, off here, and start_ok.
#if defined(DSPI_BT_APTX)
#define AAC_OPS , NULL, false, NULL, false, NULL, NULL, NULL, false, NULL
#elif defined(DSPI_BT_AAC)
#define AAC_OPS , NULL, false, NULL, NULL, NULL, false, NULL
#else
#define AAC_OPS , NULL, NULL, NULL, false, NULL
#endif

// ---- test bond store and callbacks ----
static uint8_t g_bond_addr[6], g_bond_key[16], g_bond_type;
static int g_bonds_new, g_have_bond, g_frames_seen;
static uint8_t g_frame[SBC_FRAME_MAX];
static uint16_t g_frame_len;

static bool bond_find(void *ctx, const uint8_t a[6], uint8_t key[16]) {
    (void)ctx;
    if (!g_have_bond || memcmp(a, g_bond_addr, 6)) return false;
    memcpy(key, g_bond_key, 16);
    return true;
}
static void bond_new(void *ctx, const uint8_t a[6], const uint8_t key[16], uint8_t type) {
    (void)ctx;
    memcpy(g_bond_addr, a, 6);
    memcpy(g_bond_key, key, 16);
    g_bond_type = type;
    g_have_bond = 1;
    g_bonds_new++;
}
static char g_bt_name[32] = "DSPi Test";
static void name(char out[32]) { memcpy(out, g_bt_name, 32); }
static void set_name(const char *s) {
    memset(g_bt_name, 0, sizeof g_bt_name);
    memcpy(g_bt_name, s, strlen(s) < 32 ? strlen(s) : 32);
}

// A playout following the stream as bt_audio.c sync_stream() does: a new start restarts it, anything
// but streaming lets it drain. RP2040-sized ring, pulled every millisecond while it is ready.
static BtPlay g_play;
static uint8_t g_play_ring[10000];
static bool g_follow;
static uint16_t g_follow_starts;
static uint32_t g_pull_us, g_pull_acc;
static void follow_stream(void) {
    if (g_h.av.state == BT_AV_STREAMING) {
        if (g_h.ms.starts != g_follow_starts) {
            g_follow_starts = g_h.ms.starts;
            bt_play_start(&g_play, 44100, 128, g_pull_us);
        }
    } else if (g_play.state != BT_PLAY_IDLE && !g_play.ending) {
        bt_play_end(&g_play);
    }
}
static void play_until(uint32_t t) {
    while ((int32_t)(t - g_pull_us) > 0) {
        g_pull_us += 1000u;
        follow_stream();
        g_pull_acc += 44100u;
        uint32_t n = g_pull_acc / 1000u;
        g_pull_acc -= n * 1000u;
        if (bt_play_ready(&g_play)) {
            int16_t l[48], r[48];
            bt_play_pull(&g_play, l, r, n, g_pull_us);
        }
        bt_play_tick(&g_play, g_pull_us);
    }
}

static int g_media_pkts;
static uint32_t g_sbc_lost, g_sbc_unsure;   // SBC loss reports: frames, and reports unsure or unknown
static void media(void *ctx, const uint8_t *f, uint16_t flen, uint8_t cnt) {
    (void)ctx;
    if (!f) {
        g_sbc_lost += flen & (uint16_t)~BT_LOST_UNSURE;
        g_sbc_unsure += (flen & BT_LOST_UNSURE) != 0;
        if (g_follow) {
            follow_stream();
            bt_play_lost(&g_play, flen);
        }
        return;
    }
    memcpy(g_frame, f, flen);
    g_frame_len = flen;
    g_frames_seen += cnt;
    g_media_pkts++;
    if (g_follow) {
        follow_stream();
        bt_play_push(&g_play, f, flen, cnt, g_now);
    }
}

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void wr16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}
static uint16_t be16(const uint8_t *p) { return (uint16_t)(p[0] << 8 | p[1]); }

static bool tx(void) {
    g_n = bt_host_tx(&g_h, g_out, sizeof g_out, &g_type);
    return g_n != 0;
}

static void evt(uint8_t code, const uint8_t *p, uint8_t n) {
    uint8_t e[260];
    e[0] = code;
    e[1] = n;
    memcpy(e + 2, p, n);
    bt_host_rx(&g_h, BT_PKT_EVT, e, (uint16_t)(2u + n), g_now);
}

static void cc(uint16_t op, uint8_t status, const uint8_t *ret, uint8_t rn) {
    uint8_t p[64] = { 1 };
    wr16(p + 1, op);
    p[3] = status;
    if (rn) memcpy(p + 4, ret, rn);
    evt(HCI_EVT_CMD_COMPLETE, p, (uint8_t)(4u + rn));
}

static void cs(uint16_t op, uint8_t status) {
    uint8_t p[4] = { status, 1 };
    wr16(p + 2, op);
    evt(HCI_EVT_CMD_STATUS, p, 4);
}

// Next packet must be command op; answered with Command Complete or Status as the opcode takes.
static void expect_cmd(uint16_t op, int line) {
    bool got = tx();
    CHECK(got && g_type == BT_PKT_CMD && rd16(g_out) == op, "line %d: want command 0x%04X, got type %d op 0x%04X",
          line, op, got ? g_type : -1, got ? rd16(g_out) : 0);
}
#define EXPECT_CMD(op) expect_cmd(op, __LINE__)

static void nocp(uint16_t n) {
    uint8_t p[5] = { 1 };
    wr16(p + 1, HANDLE);
    wr16(p + 3, n);
    evt(0x13, p, 5);
}

// Phone side: one L2CAP PDU on cid as ACL fragments of at most frag bytes.
static void phone_pdu(uint16_t cid, const uint8_t *pl, uint16_t n, uint16_t frag) {
    uint8_t pdu[1100], acl[1100];
    wr16(pdu, n);
    wr16(pdu + 2, cid);
    memcpy(pdu + 4, pl, n);
    uint16_t total = (uint16_t)(n + 4u);
    for (uint16_t off = 0; off < total; off = (uint16_t)(off + frag)) {
        uint16_t len = (uint16_t)(total - off < frag ? total - off : frag);
        wr16(acl, (uint16_t)(HANDLE | (off ? 0x1000u : 0x2000u)));
        wr16(acl + 2, len);
        memcpy(acl + 4, pdu + off, len);
        bt_host_rx(&g_h, BT_PKT_ACL, acl, (uint16_t)(4u + len), g_now);
    }
}

// Host side: the next L2CAP PDU, reassembled from ACL packets; credits returned after each.
static uint8_t g_pdu[2048];
static uint16_t g_pdu_n, g_pdu_cid;
static int g_acl_pkts;
static bool host_pdu(void) {
    uint16_t have = 0, want = 0;
    g_acl_pkts = 0;
    while (tx()) {
        if (g_type != BT_PKT_ACL) {
            CHECK(0, "unexpected command 0x%04X while waiting for ACL", rd16(g_out));
            return false;
        }
        g_acl_pkts++;
        CHECK((rd16(g_out) & 0x0FFFu) == HANDLE, "ACL handle");
        uint16_t len = rd16(g_out + 2);
        CHECK(len + 4u == g_n && len <= g_h.acl_mtu, "ACL length %u of %u (mtu %u)", len, g_n, g_h.acl_mtu);
        bool first = (rd16(g_out) & 0x3000u) == 0x2000u;
        CHECK(first == (have == 0), "packet boundary flags");
        memcpy(g_pdu + have, g_out + 4, len);
        have = (uint16_t)(have + len);
        nocp(1);
        if (have >= 4) want = (uint16_t)(rd16(g_pdu) + 4u);
        if (want && have >= want) break;
    }
    if (!want || have != want) return false;
    g_pdu_n = (uint16_t)(want - 4u);
    g_pdu_cid = rd16(g_pdu + 2);
    memmove(g_pdu, g_pdu + 4, g_pdu_n);
    return true;
}

// ---- signalling helpers (phone side) ----
static uint8_t g_ident = 0x10;
static void sigcmd(uint8_t code, const uint8_t *d, uint16_t n) {
    uint8_t s[300];
    s[0] = code;
    s[1] = g_ident++;
    wr16(s + 2, n);
    memcpy(s + 4, d, n);
    phone_pdu(1, s, (uint16_t)(4u + n), 1021);
}

// Opens a channel from the phone: returns our CID (0 if refused). rcid is the phone's.
static uint16_t open_chan(uint16_t psm, uint16_t rcid, uint16_t mtu) {
    uint8_t d[12];
    wr16(d, psm);
    wr16(d + 2, rcid);
    sigcmd(0x02, d, 4);
    CHECK(host_pdu() && g_pdu_cid == 1 && g_pdu[0] == 0x03, "connection response");
    uint16_t lcid = rd16(g_pdu + 4);
    if (rd16(g_pdu + 8) != 0) return 0;
    CHECK(rd16(g_pdu + 6) == rcid, "response echoes the phone CID");
    CHECK(host_pdu() && g_pdu[0] == 0x04 && rd16(g_pdu + 4) == rcid, "our configuration request");
    uint8_t our_ident = g_pdu[1];
    uint16_t our_mtu = rd16(g_pdu + 4 + 4 + 2);
    CHECK(our_mtu == (psm == BT_PSM_AVDTP && rcid == 0x0081 ? BT_L2_MTU_MEDIA : BT_L2_MTU_SIG), "our MTU %u", our_mtu);
    // Phone's configuration request with an MTU option and a flush timeout hint.
    wr16(d, lcid);
    wr16(d + 2, 0);
    d[4] = 0x01; d[5] = 2; wr16(d + 6, mtu);
    d[8] = 0x82; d[9] = 2; wr16(d + 10, 0xFFFF);
    sigcmd(0x04, d, 12);
    CHECK(host_pdu() && g_pdu[0] == 0x05 && rd16(g_pdu + 4) == rcid && rd16(g_pdu + 8) == 0, "configuration accepted");
    // Accept ours.
    uint8_t r[6];
    wr16(r, lcid);
    wr16(r + 2, 0);
    wr16(r + 4, 0);
    uint8_t s[10] = { 0x05, our_ident };
    wr16(s + 2, 6);
    memcpy(s + 4, r, 6);
    phone_pdu(1, s, 10, 1021);
    return lcid;
}

static void config_script(void) {
    static const uint16_t ops[] = { SCRIPT_OPS };
    for (unsigned i = 0; i < sizeof ops / sizeof ops[0]; i++) {
        EXPECT_CMD(ops[i]);
        if (ops[i] == 0x0C13) CHECK(g_out[2] == 248 && !memcmp(g_out + 3, "DSPi Test", 10), "local name");
        if (ops[i] == 0x0C52) CHECK(g_out[4] == 10 && g_out[5] == 0x09 && !memcmp(g_out + 6, "DSPi Test", 9) &&
                                    g_out[15] == 3 && g_out[16] == 0x03 && rd16(g_out + 17) == 0x110B, "EIR");
        if (ops[i] == 0x0C24) CHECK(g_out[3] == 0x28 && g_out[4] == 0x04 && g_out[5] == 0x24, "class of device");
        if (ops[i] == 0x0C18) CHECK(g_out[2] == 2 && rd16(g_out + 3) == 0x1400, "page timeout 3.2 s");
        CHECK(!tx(), "one command at a time");
        cc(ops[i], 0, NULL, 0);
    }
    EXPECT_CMD(0x0C1A);
    CHECK(g_out[3] == 0x03, "discoverable and connectable");
    cc(0x0C1A, 0, NULL, 0);
    CHECK(g_h.state == BT_HOST_READY && !tx(), "ready, nothing more to send");
}

static void connect(const uint8_t addr[6]) {
    uint8_t p[11];
    memcpy(p, addr, 6);
    p[6] = 0x28; p[7] = 0x04; p[8] = 0x5A;   // a phone
    p[9] = 0x01;
    evt(0x04, p, 10);
    EXPECT_CMD(0x0409);
    CHECK(!memcmp(g_out + 3, addr, 6) && g_out[9] == 0x01, "accept, stay peripheral");
    cs(0x0409, 0);
    uint8_t c[11] = { 0 };
    wr16(c + 1, HANDLE);
    memcpy(c + 3, addr, 6);
    c[9] = 0x01;
    evt(0x03, c, 11);
    CHECK(g_h.connected && g_h.handle == HANDLE, "connected");
}

// On the link's own handle: security events for another handle are ignored (the fuzz reconnects on others).
static void encrypt(uint8_t key_size) {
    uint8_t e[4] = { 0 };
    wr16(e + 1, g_h.handle);
    e[3] = 1;
    evt(0x08, e, 4);
    EXPECT_CMD(0x1408);
    uint8_t r[3];
    wr16(r, g_h.handle);
    r[2] = key_size;
    cc(0x1408, 0, r, 3);
}

static void pairing(void) {
    uint8_t p[23];
    memcpy(p, k_phone, 6);
    evt(0x17, p, 6);   // link key request: no bond yet
    EXPECT_CMD(0x040C);
    cc(0x040C, 0, p, 6);
    evt(0x31, p, 6);   // IO capability request
    EXPECT_CMD(0x042B);
    CHECK(g_out[9] == 0x03 && g_out[10] == 0 && g_out[11] == 0x04, "NoInputNoOutput, general bonding");
    cc(0x042B, 0, p, 6);
    memset(p + 6, 0, 4);
    evt(0x33, p, 10);   // user confirmation: Just Works
    EXPECT_CMD(0x042C);
    cc(0x042C, 0, p, 6);
    uint8_t sp[7] = { 0 };
    memcpy(sp + 1, k_phone, 6);
    evt(0x36, sp, 7);
    memcpy(p, k_phone, 6);
    for (int i = 0; i < 16; i++) p[6 + i] = (uint8_t)(0xA0 + i);
    p[22] = 0x04;   // unauthenticated combination key (P-192)
    evt(0x18, p, 23);
    CHECK(g_bonds_new == 1 && g_bond_type == 4 && g_bond_key[15] == 0xAF, "bond handed to the store");
    uint8_t ac[3] = { 0 };
    wr16(ac + 1, HANDLE);
    evt(0x06, ac, 3);
    CHECK(!tx(), "authentication the phone asked for needs nothing from us");
    encrypt(16);
    CHECK(g_h.encrypted && g_h.key_size == 16, "encrypted");
}

static void sdp_tests(uint16_t lcid) {
    // ServiceSearchAttributeRequest: Audio Sink, every attribute, 48 bytes per reply.
    uint8_t q[32] = { 0x06, 0x00, 0x01, 0, 0, 0x35, 0x03, 0x19, 0x11, 0x0B, 0x00, 0x30, 0x35, 0x05, 0x0A, 0x00,
                      0x00, 0xFF, 0xFF, 0x00 };
    uint8_t all[600];
    uint16_t have = 0;
    int parts = 0;
    uint8_t cont[3] = { 0 };
    for (;;) {
        uint16_t cl = cont[0] ? 3u : 1u;
        memcpy(q + 19, cont, cl);
        q[3] = 0;
        q[4] = (uint8_t)(14u + cl);
        phone_pdu(lcid, q, (uint16_t)(19u + cl), 1021);
        if (!host_pdu() || g_pdu[0] != 0x07) {
            CHECK(0, "SSA reply part %d", parts);
            return;
        }
        uint16_t cnt = be16(g_pdu + 5);
        CHECK(cnt <= 0x30, "part within the byte limit");
        memcpy(all + have, g_pdu + 7, cnt);
        have = (uint16_t)(have + cnt);
        parts++;
        uint8_t *c = g_pdu + 7 + cnt;
        if (c[0] == 0) break;
        CHECK(c[0] == 2 && parts < 20, "continuation state");
        memcpy(cont, c, 3);
    }
    CHECK(parts > 1, "continuation used (%d parts)", parts);
    CHECK(all[0] == 0x35 && all[1] + 2u == have && all[2] == 0x35, "one record list (%u bytes)", have);
    const uint8_t want_proto[] = { 0x19, 0x00, 0x19, 0x09, 0x01, 0x03 };
    bool found = false;
    for (uint16_t i = 0; i + sizeof want_proto <= have; i++) found |= !memcmp(all + i, want_proto, sizeof want_proto);
    CHECK(found, "AVDTP 1.3 in the protocol list");
    // ServiceSearchRequest for L2CAP: the SDP server, A2DP and both AVRCP records.
    uint8_t ss[] = { 0x02, 0x00, 0x02, 0x00, 0x08, 0x35, 0x03, 0x19, 0x01, 0x00, 0x00, 0x10, 0x00 };
    phone_pdu(lcid, ss, sizeof ss, 1021);
    CHECK(host_pdu() && g_pdu[0] == 0x03 && be16(g_pdu + 5) == 4 && be16(g_pdu + 7) == 4 &&
              g_pdu[12] == 0x00 && g_pdu[14] == 0x01 && g_pdu[16] == 0x01 && g_pdu[20] == 0x03 && g_pdu[24] == 0x04,
          "search: four handles");
    // 128-bit form of the Device ID UUID.
    uint8_t s128[] = { 0x02, 0x00, 0x03, 0x00, 0x16, 0x35, 0x11, 0x1C, 0x00, 0x00, 0x12, 0x00, 0x00, 0x00, 0x10,
                       0x00, 0x80, 0x00, 0x00, 0x80, 0x5F, 0x9B, 0x34, 0xFB, 0x00, 0x05, 0x00 };
    phone_pdu(lcid, s128, sizeof s128, 1021);
    CHECK(host_pdu() && be16(g_pdu + 7) == 1 && g_pdu[12] == 0x02, "128-bit UUID search");
    // ServiceAttributeRequest: Device ID vendor and product.
    uint8_t sa[] = { 0x04, 0x00, 0x04, 0x00, 0x0E, 0x00, 0x01, 0x00, 0x02, 0x00, 0x40, 0x35, 0x05, 0x0A, 0x02,
                     0x01, 0x02, 0x02, 0x00 };
    phone_pdu(lcid, sa, sizeof sa, 1021);
    CHECK(host_pdu() && g_pdu[0] == 0x05 && be16(g_pdu + 5) == 14 && be16(g_pdu + 13) == 0x2E8B &&
              be16(g_pdu + 19) == 0xFEAA, "Device ID vendor and product");
    // Errors: unknown handle, bad continuation, truncated PDU.
    sa[8] = 0x09;
    phone_pdu(lcid, sa, sizeof sa, 1021);
    CHECK(host_pdu() && g_pdu[0] == 0x01 && be16(g_pdu + 5) == 0x0002, "invalid handle");
    sa[8] = 0x02;
    uint8_t sab[21];
    memcpy(sab, sa, 18);
    sab[18] = 2; sab[19] = 0x03; sab[20] = 0xE8;
    sab[4] = 0x10;
    phone_pdu(lcid, sab, sizeof sab, 1021);
    CHECK(host_pdu() && g_pdu[0] == 0x01 && be16(g_pdu + 5) == 0x0005, "invalid continuation");
    uint8_t tr[] = { 0x06, 0x00, 0x05, 0x00, 0x20, 0x35 };
    phone_pdu(lcid, tr, sizeof tr, 1021);
    CHECK(host_pdu() && g_pdu[0] == 0x01 && be16(g_pdu + 5) == 0x0004, "PDU size error");
}

// start_ok as bt_audio.c answers it: false while an AirPlay stream plays.
static bool g_ap_playing;
static int g_start_asks;
static bool t_start_ok(void *ctx) {
    (void)ctx;
    g_start_asks++;
    return !g_ap_playing;
}

// AVDTP command from the phone on the signalling channel; returns the reply's message type.
static uint8_t g_label;
static uint8_t av(uint16_t lcid, uint8_t sig, const uint8_t *d, uint16_t n) {
    uint8_t p[64] = { (uint8_t)(g_label << 4), sig };
    memcpy(p + 2, d, n);
    phone_pdu(lcid, p, (uint16_t)(2u + n), 1021);
    bool got = host_pdu();
    CHECK(got && (g_pdu[0] >> 4) == g_label && g_pdu[1] == sig, "AVDTP reply to signal %u", sig);
    g_label = (uint8_t)((g_label + 1u) & 15u);
    return got ? (uint8_t)(g_pdu[0] & 3u) : 0xFF;
}

static uint16_t g_seq = 100;
static uint32_t g_ts = 5000;
static void media_packet(uint16_t lcid, int frames, uint16_t frag) {
    uint8_t p[1100];
    p[0] = 0x80; p[1] = 96;
    p[2] = (uint8_t)(g_seq >> 8); p[3] = (uint8_t)g_seq;
    p[4] = (uint8_t)(g_ts >> 24); p[5] = (uint8_t)(g_ts >> 16); p[6] = (uint8_t)(g_ts >> 8); p[7] = (uint8_t)g_ts;
    memset(p + 8, 0x5A, 4);
    p[12] = (uint8_t)frames;
    for (int i = 0; i < frames; i++) memcpy(p + 13 + 119 * i, k_sbc_bench[i % SBC_BENCH_FRAMES], 119);
    phone_pdu(lcid, p, (uint16_t)(13 + 119 * frames), frag);
    g_seq++;
    g_ts += 128u * (uint32_t)frames;
}

// An iPhone-like start: 400 ms of audio in a 25 ms burst, then a packet each 20.3 ms with up to 25 ms of
// jitter and RTP time in units unrelated to samples. Only a 90 ms stall and the jitter should count.
static void burst_then_steady(uint16_t sig, uint16_t med, const uint8_t *seid) {
    CHECK(av(sig, 0x09, seid, 1) == 2, "suspend before the burst run");
    CHECK(av(sig, 0x07, seid, 1) == 2 && g_h.av.state == BT_AV_STREAMING, "streaming again");
    memset(&g_h.ms, 0, sizeof g_h.ms);
    uint32_t t0 = g_now + 1000u, prev = 0, ts = 77;
    for (int i = 0; i < 1000; i++) {
        uint32_t t;
        if (i < 20) {
            t = t0 + (uint32_t)i * 1250u;
        } else {
            uint32_t due = t0 + 400000u + (uint32_t)(i - 20) * 20317u;
            t = due + (uint32_t)((i * 7919) % 26) * 1000u + (i == 500 ? 90000u : 0u);
        }
        if (t < prev + 300u) t = prev + 300u;
        prev = t;
        g_now = t;
        g_ts = ts;
        media_packet(med, 7, 679);
        ts += 7;   // one tick per SBC frame, as some senders count
    }
    const BtMediaStats *m = &g_h.ms;
    CHECK(m->packets == 1000 && m->frame_errs == 0, "burst run counted (%u)", m->packets);
    CHECK(m->worst_late_us >= 85000u && m->worst_late_us <= 115000u, "burst run worst lateness %u us", m->worst_late_us);
    CHECK(m->hyp_ev[1] == 1 && m->hyp_miss[1] <= 4, "40 ms: only the stall (%u in %u runs)", m->hyp_miss[1], m->hyp_ev[1]);
    CHECK(m->hyp_ev[2] == 1 && m->hyp_miss[4] == 0 && m->hyp_miss[6] == 0,
          "60 ms late once, 150 and 300 ms never (%u %u %u)", m->hyp_ev[2], m->hyp_miss[4], m->hyp_miss[6]);
    uint32_t late26 = 0;
    for (unsigned i = 0; i < BT_HYP; i++) late26 += m->hyp_miss[i];
    CHECK(m->hyp_miss[0] >= 120u && m->hyp_miss[0] <= 200u, "20 ms: the 21 to 25 ms jitter, about 5 in 26 (%u late)", m->hyp_miss[0]);
    CHECK(m->rtp_q8 == 2u, "RTP ticks per sample seen as 7/896 (Q8 %u)", m->rtp_q8);
    printf("burst run: worst %u us, late at 20/40/60/100/150 ms: %u %u %u %u %u, total %u\n", m->worst_late_us,
           m->hyp_miss[0], m->hyp_miss[1], m->hyp_miss[2], m->hyp_miss[3], m->hyp_miss[4], late26);
}

// One media packet every 23.22 ms, 8 frames of 965 bytes as the iPhone sends them, the playout pulled in between.
static void stream(uint16_t med, int pkts, uint32_t *ready_us) {
    for (int i = 0; i < pkts; i++) {
        g_now += 23220u;
        play_until(g_now);
        media_packet(med, 8, 679);
        if (ready_us && !*ready_us && bt_play_ready(&g_play)) *ready_us = g_now;
    }
}
static void idle_for(uint32_t us) {
    g_now += us;
    play_until(g_now);
}

// Pause and resume from the phone: each AVDTP START is a new stream whatever its RTP sequence and time
// do, and a phone that stops without a SUSPEND and comes back with a jump recovers on its own.
static void resume_tests(uint16_t sig, uint16_t med, const uint8_t *seid) {
    BtMediaStats *m = &g_h.ms;
    bt_play_init(&g_play, g_play_ring, sizeof g_play_ring);
    g_follow = true;
    g_pull_us = g_now;
    g_follow_starts = g_h.ms.starts;
    CHECK(av(sig, 0x09, seid, 1) == 2, "resume: suspend the earlier stream");
    CHECK(av(sig, 0x07, seid, 1) == 2, "resume: first start");
    g_seq = 7000;
    g_ts = 0;
    uint32_t t0 = g_now, ready = 0;
    stream(med, 60, &ready);
    CHECK(g_play.state == BT_PLAY_RUN && ready && ready - t0 <= 260000u, "first stream plays (state %u, ready after %u us)",
          g_play.state, ready ? ready - t0 : 0u);
    printf("resume: first stream ready %u ms after its first packet\n", ready ? (ready - t0 - 23220u) / 1000u : 0u);
    CHECK(av(sig, 0x09, seid, 1) == 2, "resume: phone pauses");
    idle_for(1000000u);
    CHECK(g_play.state == BT_PLAY_IDLE, "drained to idle after the suspend (state %u)", g_play.state);

    // The sequence restarts where the first stream began (the hardware trace), continues, jumps far
    // forward, or jumps back a little; the timestamp restarts or jumps with it.
    static const char *const what[] = { "restarts", "continues", "jumps forward 30000", "jumps back 20" };
    for (int c = 0; c < 4; c++) {
        uint16_t reorder0 = m->reorder;
        uint32_t pushed0 = g_play.st.pushed;
        CHECK(av(sig, 0x07, seid, 1) == 2, "resume %d: start", c);
        if (c == 0) g_seq = 7000, g_ts = 0;
        if (c == 2) g_seq = (uint16_t)(g_seq + 30000u), g_ts += 0x40000000u;
        if (c == 3) g_seq = (uint16_t)(g_seq - 20u), g_ts -= 20000u;
        t0 = g_now;
        ready = 0;
        stream(med, 30, &ready);
        CHECK(g_play.state == BT_PLAY_RUN && ready && ready - t0 <= 260000u && m->reorder == reorder0 &&
              g_play.st.pushed - pushed0 == 240u,
              "resume when the sequence %s: state %u, fill %u frames, ready after %u us, %u reordered, %u frames pushed",
              what[c], g_play.state, bt_play_fill_samples(&g_play) / 128u, ready ? ready - t0 : 0u,
              (unsigned)(m->reorder - reorder0), g_play.st.pushed - pushed0);
        printf("resume, sequence %s: ready %u ms after the first packet\n", what[c], ready ? (ready - t0 - 23220u) / 1000u : 0u);
        CHECK(av(sig, 0x09, seid, 1) == 2, "resume %d: pause", c);
        idle_for(1000000u);
        CHECK(g_play.state == BT_PLAY_IDLE, "resume %d: drained", c);
    }

    // No SUSPEND: the phone stops for 3 s and comes back, its sequence continuing, restarted, or a few back.
    CHECK(m->resyncs == 0 && m->seq_drops == 0, "a start needs no resync (%u, %u dropped)", m->resyncs, m->seq_drops);
    for (int c = 0; c < 3; c++) {
        uint32_t pushed0 = g_play.st.pushed;
        uint16_t reorder0 = m->reorder;
        uint8_t resyncs0 = m->resyncs;
        CHECK(av(sig, 0x07, seid, 1) == 2, "silent stop %d: start", c);
        stream(med, 40, NULL);
        CHECK(g_play.state == BT_PLAY_RUN, "silent stop %d: playing before the stop", c);
        idle_for(3000000u);
        CHECK(g_play.state == BT_PLAY_REFILL, "silent stop %d: refilling in the silence (state %u)", c, g_play.state);
        if (c) g_seq = (uint16_t)(g_seq - (c == 1 ? 40u : 5u)), g_ts = 0;
        t0 = g_now;
        ready = 0;
        uint32_t run = 0, back = 0;
        for (; back < 30 && !run; back++) {
            stream(med, 1, NULL);
            if (g_play.state == BT_PLAY_RUN) run = g_now;
        }
        stream(med, 10, NULL);
        back += 10;
        CHECK(run && run - t0 <= 260000u && g_play.state == BT_PLAY_RUN && m->reorder == reorder0,
              "silent stop, sequence %s: running %u us after the first packet back (state %u, %u reordered)",
              c ? "moved back" : "continued", run ? run - t0 : 0u, g_play.state, (unsigned)(m->reorder - reorder0));
        printf("silent stop, sequence %s: running %u ms after the first packet back\n", c ? "moved back" : "continued",
               run ? (run - t0 - 23220u) / 1000u : 0u);
        CHECK(m->resyncs == resyncs0 + (c ? 1u : 0u), "silent stop %d: %u resyncs", c, m->resyncs - resyncs0);
        CHECK(g_play.st.pushed - pushed0 == 8u * (40u + back), "silent stop %d: every packet reached the playout (%u frames)", c,
              g_play.st.pushed - pushed0);
        CHECK(av(sig, 0x09, seid, 1) == 2, "silent stop %d: pause", c);
        idle_for(1000000u);
    }

    // Within one stream, no gap: a stray jump costs the one packet that made it; a second packet that
    // follows it confirms a real jump. Ordinary loss and duplicates are as before.
    CHECK(av(sig, 0x07, seid, 1) == 2, "jumps: start");
    stream(med, 30, NULL);
    uint16_t drops0 = m->seq_drops;
    uint8_t resyncs0 = m->resyncs;
    for (int c = 0; c < 2; c++) {
        uint32_t pushed0 = g_play.st.pushed;
        g_seq = (uint16_t)(c ? g_seq + 5000u : g_seq - 5000u);
        stream(med, 20, NULL);
        CHECK(g_play.state == BT_PLAY_RUN && g_play.st.pushed - pushed0 == 8u * 19u,
              "jump %s within a stream: one packet withheld (%u frames pushed, state %u)", c ? "forward" : "back",
              g_play.st.pushed - pushed0, g_play.state);
    }
    CHECK(m->resyncs == resyncs0 + 2u && m->seq_drops == drops0 + 2u, "two jumps: %u resyncs, %u packets discarded",
          m->resyncs - resyncs0, m->seq_drops - drops0);
    uint32_t gaps0 = m->gaps;
    uint16_t reorder0 = m->reorder;
    g_seq = (uint16_t)(g_seq + 3u);
    stream(med, 2, NULL);
    g_seq = (uint16_t)(g_seq - 1u);
    stream(med, 1, NULL);
    CHECK(m->gaps == gaps0 + 3u && m->reorder == reorder0 + 1u, "loss and a duplicate as before (%u gaps, %u reordered)",
          m->gaps - gaps0, (unsigned)(m->reorder - reorder0));
    g_follow = false;
}

#ifdef DSPI_BT_AAC
static void bt_aac_tests(uint16_t sig);
#endif
#if defined(DSPI_BT_APTX)
#define DISCOVER_LEN 10u   // the AAC, aptX HD and aptX endpoints follow SEID 1
#elif defined(DSPI_BT_AAC)
#define DISCOVER_LEN 6u   // the AAC endpoint follows SEID 1
#else
#define DISCOVER_LEN 4u
#endif
// AirPlay playing: Start refused with BAD_STATE, nothing counted as a stream start, link and channels kept,
// while every other signal is still answered. Once AirPlay stops the next Start is accepted. Ends OPEN.
static void start_hold_tests(uint16_t sig, const uint8_t *seid) {
    CHECK(g_h.av.state == BT_AV_OPEN && g_h.av.media, "hold: from an open stream");
    uint16_t starts = g_h.ms.starts, rej = g_h.n[BT_N_AV_REJECTS];
    g_h.ops.start_ok = t_start_ok;
    g_ap_playing = true;
    g_start_asks = 0;
    for (int i = 0; i < 3; i++)
        CHECK(av(sig, 0x07, seid, 1) == 3 && g_pdu_n == 4 && g_pdu[2] == seid[0] && g_pdu[3] == 0x31 &&
                  g_h.av.state == BT_AV_OPEN, "AirPlay playing: Start %d refused with BAD_STATE", i);
    CHECK(g_h.ms.starts == starts && g_h.n[BT_N_AV_REJECTS] == rej + 3 && g_start_asks == 3 && g_h.err == BT_HE_AVDTP &&
              g_h.err_status == 0x07, "refused starts: none counted, each a reject (asked %d)", g_start_asks);
    CHECK(av(sig, 0x04, seid, 1) == 2 && av(sig, 0x01, NULL, 0) == 2, "refused starts: other signals still answered");
    CHECK(g_h.connected && g_h.encrypted && g_h.av.sig && g_h.av.media && g_h.av.state == BT_AV_OPEN,
          "refused starts: link and both channels kept, stream open");
    g_ap_playing = false;   // the AirPlay stream ended: no setting changes
    CHECK(av(sig, 0x07, seid, 1) == 2 && g_h.av.state == BT_AV_STREAMING && g_h.ms.starts == starts + 1u,
          "AirPlay stopped: the next Start is accepted");
    g_h.ops.start_ok = NULL;
    CHECK(av(sig, 0x09, seid, 1) == 2 && av(sig, 0x07, seid, 1) == 2 && g_h.av.state == BT_AV_STREAMING,
          "no start_ok: Start always accepted");
    CHECK(av(sig, 0x09, seid, 1) == 2, "suspended again");
}

static void avdtp_tests(void) {
    uint16_t sig = open_chan(BT_PSM_AVDTP, 0x0080, 672);
    CHECK(sig != 0 && g_h.av.sig, "AVDTP signalling channel open");
    CHECK(av(sig, 0x01, NULL, 0) == 2 && g_pdu_n == DISCOVER_LEN && g_pdu[2] == 0x04 && g_pdu[3] == 0x08,
          "discover: SEID 1, audio sink");
    uint8_t seid[1] = { 1 << 2 };
    CHECK(av(sig, 0x02, seid, 1) == 2 && g_pdu_n == 12 && g_pdu[4] == 7 && g_pdu[8] == 0x3F && g_pdu[11] == 53,
          "capabilities: SBC at 44.1 and 48 kHz, bitpool up to 53");
    uint8_t bad[1] = { 5 << 2 };
    CHECK(av(sig, 0x02, bad, 1) == 3 && g_pdu[2] == 0x12, "bad SEID rejected");
    CHECK(av(sig, 0x06, seid, 1) == 3, "open before configuration rejected");
    uint8_t cfg[12] = { 1 << 2, 2 << 2, 0x01, 0, 0x07, 6, 0, 0, 0x21, 0x15, 2, 53 };
    cfg[9] = 0x14;   // 16 blocks, 8 subbands, but no allocation method chosen
    CHECK(av(sig, 0x03, cfg, 12) == 3 && g_pdu[2] == 0x07 && g_pdu[3] == 0x29, "config without allocation rejected");
    cfg[9] = 0x15;
    cfg[11] = 64;
    CHECK(av(sig, 0x03, cfg, 12) == 3, "bitpool 64 rejected");
    cfg[11] = 53;
    cfg[8] = 0x41;   // 32 kHz: not offered
    CHECK(av(sig, 0x03, cfg, 12) == 3 && g_pdu[3] == 0x29, "32 kHz rejected");
    cfg[8] = 0x21;
    CHECK(av(sig, 0x03, cfg, 12) == 2 && g_h.av.state == BT_AV_CONFIGURED, "configured");
    CHECK(av(sig, 0x03, cfg, 12) == 3 && g_pdu[3] == 0x13, "second configuration: in use");
    CHECK(av(sig, 0x04, seid, 1) == 2 && g_pdu[8] == 0x21 && g_pdu[9] == 0x15, "get configuration");
    CHECK(av(sig, 0x07, seid, 1) == 3, "start before open rejected");
    CHECK(av(sig, 0x06, seid, 1) == 2 && g_h.av.state == BT_AV_OPEN, "open");
    uint16_t med = open_chan(BT_PSM_AVDTP, 0x0081, 895);
    CHECK(med != 0 && g_h.av.media, "media channel open");
    CHECK(av(sig, 0x0D, seid, 1) == 1, "delay report: general reject");
    start_hold_tests(sig, seid);
    CHECK(av(sig, 0x07, seid, 1) == 2 && g_h.av.state == BT_AV_STREAMING, "streaming");
    // 7 frames per packet every 20.3 ms in two ACL fragments; packet 30 arrives 70 ms late,
    // sequence number 40 is skipped, the rest are on time. 200 packets is about 4 s.
    uint32_t prev = 0;
    for (int i = 0; i < 200; i++) {
        uint32_t due = 50000u + (uint32_t)i * 20317u;
        g_now = due + (i == 30 ? 70000u : 0u) + (uint32_t)(i % 3) * 1000u;
        if (g_now < prev + 500u) g_now = prev + 500u;   // a late packet holds back the ones behind it
        prev = g_now;
        if (i == 40) {   // packet 40 lost: its sequence number and its 896 samples of RTP time
            g_seq++;
            g_ts += 896;
        }
        media_packet(med, 7, 679);
        CHECK(!tx(), "media needs no reply");
    }
    const BtMediaStats *m = &g_h.ms;
    CHECK(m->packets == 200 && m->frames == 1400 && m->frame_errs == 0, "media counted: %u packets %u frames %u errors",
          m->packets, m->frames, m->frame_errs);
    CHECK(m->gaps == 1 && m->reorder == 0, "one sequence gap (%u)", m->gaps);
    CHECK(g_sbc_lost == 7 && !g_sbc_unsure && m->lost == 7 && !m->lost_unsure, "the lost packet's 7 frames reported, sure "
          "(%u, %u unsure)", g_sbc_lost, g_sbc_unsure);
    CHECK(m->smallest == 4u + 13u + 833u - 4u && m->largest == m->smallest, "packet sizes %u..%u", m->smallest, m->largest);
    CHECK(m->worst_late_us >= 68000u && m->worst_late_us <= 72000u, "worst lateness %u us", m->worst_late_us);
    CHECK(m->hyp_miss[0] == 3 && m->hyp_miss[1] == 2 && m->hyp_miss[2] == 1 && m->hyp_miss[3] == 0,
          "late at 20, 40 and 60 ms (%u %u %u %u)", m->hyp_miss[0], m->hyp_miss[1], m->hyp_miss[2], m->hyp_miss[3]);
    CHECK(m->hyp_ev[0] == 1 && m->hyp_ev[2] == 1 && m->hist[3] == 1 && m->hist[0] == 3 && m->hist[1] + m->hist[2] == 195,
          "gap histogram %u %u %u %u", m->hist[0], m->hist[1], m->hist[2], m->hist[3]);
    CHECK(m->last_hdr[0] == 0xBD && m->last_hdr[1] == 53, "SBC header seen: 0x%02X bitpool %u", m->last_hdr[0], m->last_hdr[1]);
    CHECK(g_media_pkts == 200 && g_frames_seen == 1400 && g_frame_len == 119, "every packet to playout (%d packets, %d frames)",
          g_media_pkts, g_frames_seen);
    static SbcDec dec;
    int32_t o0[128], o1[128];
    CHECK(sbc_dec_frame(&dec, g_frame, g_frame_len, o0, o1) == 128, "handed frames decode");
    g_seq--;   // the last packet again: a duplicate never reaches playout
    media_packet(med, 7, 679);
    CHECK(m->reorder == 1 && g_media_pkts == 200, "duplicate dropped (%u)", m->reorder);
    // A broken payload: frame count that does not match the bytes.
    uint8_t junk[40] = { 0x80, 96, 0, 0 };
    junk[12] = 3;
    junk[13] = 0x9C;
    junk[2] = (uint8_t)(g_seq >> 8);
    junk[3] = (uint8_t)g_seq++;
    phone_pdu(med, junk, sizeof junk, 1021);
    CHECK(m->frame_errs == 1 && g_sbc_lost == 7, "bad payload counted, nothing reported yet");
    // A rename mid-stream: name and EIR go out between media packets; link, channels and stream untouched.
    uint32_t pk0 = m->packets;
    uint16_t disc0 = g_h.n[BT_N_DISCONNECTS], l2c0 = g_h.n[BT_N_L2_CONNS];
    int media0 = g_media_pkts;
    set_name("Streaming Rename");
    bt_host_rename(&g_h);
    g_now += 20317u;
    media_packet(med, 7, 679);
    // The duplicate above took a packet's RTP time with it: the refused packet held 7 frames, within its bounds.
    CHECK(g_sbc_lost == 14 && !g_sbc_unsure, "the refused packet: its 7 frames from RTP time, sure (%u, %u unsure)", g_sbc_lost,
          g_sbc_unsure);
    EXPECT_CMD(0x0C13);
    CHECK(!memcmp(g_out + 3, "Streaming Rename", 17), "mid-stream rename: local name");
    g_now += 20317u;
    media_packet(med, 7, 679);
    cc(0x0C13, 0, NULL, 0);
    EXPECT_CMD(0x0C52);
    CHECK(g_out[5] == 0x09 && !memcmp(g_out + 6, "Streaming Rename", 16), "mid-stream rename: EIR");
    cc(0x0C52, 0, NULL, 0);
    g_now += 20317u;
    media_packet(med, 7, 679);
    CHECK(!tx(), "mid-stream rename: nothing else sent");
    CHECK(g_h.connected && g_h.encrypted && g_h.av.state == BT_AV_STREAMING && g_h.av.media && g_h.av.sig,
          "mid-stream rename: link, channels and stream untouched");
    CHECK(m->packets == pk0 + 3 && g_media_pkts == media0 + 3 && g_h.n[BT_N_DISCONNECTS] == disc0 &&
          g_h.n[BT_N_L2_CONNS] == l2c0, "mid-stream rename: media kept flowing (%u packets)", m->packets - pk0);
    set_name("DSPi Test");
    burst_then_steady(sig, med, seid);
    resume_tests(sig, med, seid);
    CHECK(av(sig, 0x09, seid, 1) == 2 && g_h.av.state == BT_AV_OPEN, "suspend");
    start_hold_tests(sig, seid);   // after a suspend, as after a pause on the phone
    CHECK(av(sig, 0x08, seid, 1) == 2 && g_h.av.state == BT_AV_IDLE, "close");
    uint8_t dr[4];
    wr16(dr, med);
    wr16(dr + 2, 0x0081);
    sigcmd(0x06, dr, 4);
    CHECK(host_pdu() && g_pdu[0] == 0x07 && !g_h.av.media, "media channel released");
    CHECK(av(sig, 0x0A, seid, 1) == 2, "abort accepted");
#ifdef DSPI_BT_AAC
    bt_aac_tests(sig);
#endif
}

// Vendor Read Raw RSSI every BT_RSSI_EVERY ticks while the link is up and encrypted, only into an idle command queue.
static void rssi_tests(void) {
    CHECK(g_h.rssi == BT_RSSI_NONE, "no reading before the first ask");
    uint32_t t = 0x40500000u, tick = 0x100000u;   // tick 5: clear of the zeroed rssi_at
    uint8_t r[3];
    wr16(r, HANDLE);
    bool enc = g_h.encrypted;
    g_h.encrypted = false;
    bt_host_rssi_kick(&g_h, t);
    CHECK(!tx(), "not before the link is encrypted");
    g_h.encrypted = enc;
    bt_host_rssi_kick(&g_h, t);
    EXPECT_CMD(0xFC48);
    CHECK(g_out[2] == 2 && rd16(g_out + 3) == HANDLE, "raw RSSI ask on the phone's handle");
    bt_host_rssi_kick(&g_h, t + 5u * tick);
    CHECK(!tx(), "never a second ask while one is out");
    r[2] = (uint8_t)-58;
    cc(0xFC48, 0, r, 3);
    CHECK(g_h.rssi == -58, "the dBm reading lands (%d)", g_h.rssi);
    bt_host_rssi_kick(&g_h, t + tick);
    CHECK(!tx(), "not again within BT_RSSI_EVERY");
    bt_host_rssi_kick(&g_h, t + BT_RSSI_EVERY * tick);
    EXPECT_CMD(0xFC48);
    uint8_t err = g_h.err;
    uint16_t fails = g_h.n[BT_N_CMD_FAILS];
    cc(0xFC48, 0x02, r, 3);
    CHECK(g_h.rssi == -58 && g_h.err == err && g_h.n[BT_N_CMD_FAILS] == fails + 1u,
          "a failed ask is counted, keeps the last reading and is never the last error");
    bt_host_rename(&g_h);   // something else waits in the queue: no ask goes in behind or ahead of it
    bt_host_rssi_kick(&g_h, t + 2u * BT_RSSI_EVERY * tick);
    int cmds = 0;
    while (tx()) {
        CHECK(g_type == BT_PKT_CMD && rd16(g_out) != 0xFC48, "only the rename's commands (0x%04X)", rd16(g_out));
        cc(rd16(g_out), 0, NULL, 0);
        cmds++;
    }
    CHECK(cmds >= 2, "the rename went out (%d commands)", cmds);
}

static void second_phone(void) {
    uint8_t p[10];
    memcpy(p, k_other, 6);
    p[6] = p[7] = p[8] = 0;
    p[9] = 0x01;
    evt(0x04, p, 10);
    EXPECT_CMD(0x040A);
    CHECK(g_out[9] == 0x0D, "second phone rejected: limited resources");
    cs(0x040A, 0);
}

static void disconnect(void) {
    uint8_t d[4] = { 0 };
    wr16(d + 1, HANDLE);
    d[3] = 0x13;
    evt(0x05, d, 4);
    CHECK(!g_h.connected && g_h.disc_reason == 0x13 && !g_h.av.sig && g_h.ch[0].state == BT_CH_FREE, "link down");
    CHECK(g_h.rssi == BT_RSSI_NONE, "link down: no signal reading");
}

static void security_paths(void) {
    // Bonded phone reconnects: the stored key answers; AVDTP waits for encryption.
    connect(k_phone);
    uint8_t p[6];
    memcpy(p, k_phone, 6);
    evt(0x17, p, 6);
    EXPECT_CMD(0x040B);
    CHECK(!memcmp(g_out + 9, g_bond_key, 16), "stored key sent");
    cc(0x040B, 0, p, 6);
    uint8_t d[4];
    wr16(d, BT_PSM_AVDTP);
    wr16(d + 2, 0x0090);
    sigcmd(0x02, d, 4);
    EXPECT_CMD(0x0411);
    cs(0x0411, 0);
    CHECK(host_pdu() && g_pdu[0] == 0x03 && rd16(g_pdu + 8) == 1 && rd16(g_pdu + 10) == 1, "pending: authentication");
    uint8_t ac[3] = { 0 };
    wr16(ac + 1, HANDLE);
    evt(0x06, ac, 3);
    EXPECT_CMD(0x0413);
    cs(0x0413, 0);
    encrypt(16);
    CHECK(host_pdu() && g_pdu[0] == 0x03 && rd16(g_pdu + 8) == 0, "connection now accepted");
    CHECK(host_pdu() && g_pdu[0] == 0x04, "and configuration begins");
    disconnect();
    // A key shorter than 7 bytes: disconnect and refuse the channel.
    connect(k_phone);
    sigcmd(0x02, d, 4);
    EXPECT_CMD(0x0411);
    cs(0x0411, 0);
    CHECK(host_pdu() && rd16(g_pdu + 8) == 1, "pending");
    evt(0x06, ac, 3);
    EXPECT_CMD(0x0413);
    cs(0x0413, 0);
    encrypt(5);
    EXPECT_CMD(0x0406);
    CHECK(g_out[5] == 0x05, "disconnect: authentication failure");
    cs(0x0406, 0);
    CHECK(host_pdu() && rd16(g_pdu + 8) == 3, "security block");
    disconnect();
    // Legacy PIN pairing is refused.
    connect(k_phone);
    evt(0x16, p, 6);
    EXPECT_CMD(0x040E);
    cc(0x040E, 0, p, 6);
    // Unknown PSMs (AVCTP browsing among them), echo, information, unknown signalling code.
    wr16(d, 0x001B);
    sigcmd(0x02, d, 4);
    CHECK(host_pdu() && rd16(g_pdu + 8) == 2, "PSM not supported: AVCTP browsing");
    wr16(d, 0x0003);
    sigcmd(0x02, d, 4);
    CHECK(host_pdu() && rd16(g_pdu + 8) == 2, "PSM not supported: RFCOMM");
    uint8_t e[3] = { 1, 2, 3 };
    sigcmd(0x08, e, 3);
    CHECK(host_pdu() && g_pdu[0] == 0x09 && g_pdu_n == 7 && g_pdu[6] == 3, "echo");
    uint8_t it[2] = { 2, 0 };
    sigcmd(0x0A, it, 2);
    CHECK(host_pdu() && g_pdu[0] == 0x0B && rd16(g_pdu + 6) == 0 && g_pdu_n == 12, "extended features");
    sigcmd(0x7E, e, 3);
    CHECK(host_pdu() && g_pdu[0] == 0x01 && rd16(g_pdu + 4) == 0, "command not understood");
    // ERTM asked for: counter-proposal of basic mode.
    uint16_t lcid;
    wr16(d, BT_PSM_SDP);
    wr16(d + 2, 0x00A0);
    sigcmd(0x02, d, 4);
    CHECK(host_pdu() && rd16(g_pdu + 8) == 0, "SDP accepted");
    lcid = rd16(g_pdu + 4);
    CHECK(host_pdu() && g_pdu[0] == 0x04, "our configuration");
    uint8_t cr[15] = { 0 };
    wr16(cr, lcid);
    cr[4] = 0x04; cr[5] = 9; cr[6] = 0x03;
    sigcmd(0x04, cr, 15);
    CHECK(host_pdu() && g_pdu[0] == 0x05 && rd16(g_pdu + 8) == 1 && g_pdu[10] == 0x04 && g_pdu[12] == 0, "basic mode only");
    disconnect();
}

static void fragmentation_and_credits(void) {
    connect(k_phone);
    encrypt(16);
    uint16_t lcid = open_chan(BT_PSM_SDP, 0x0050, 672);
    g_h.acl_mtu = 27;   // force fragmentation of our replies
    uint8_t q[] = { 0x06, 0x00, 0x09, 0x00, 0x0F, 0x35, 0x03, 0x19, 0x11, 0x0B, 0x01, 0x00, 0x35, 0x05, 0x0A,
                    0x00, 0x00, 0xFF, 0xFF, 0x00 };
    phone_pdu(lcid, q, sizeof q, 9);   // and of the request
    CHECK(host_pdu() && g_pdu[0] == 0x07 && g_acl_pkts > 4, "reply in %d ACL packets", g_acl_pkts);
    CHECK(g_h.n[BT_N_ACL_FRAGS_OUT] > 0, "fragments counted");
    g_h.acl_mtu = 1021;
    // Credits: three echo replies go out, the fourth waits for Number Of Completed Packets.
    uint8_t e[2] = { 7, 7 };
    for (int i = 0; i < 4; i++) sigcmd(0x08, e, 2);
    int sent = 0;
    while (tx()) sent++;
    CHECK(sent == 3, "three ACL credits (%d sent)", sent);
    nocp(2);
    CHECK(tx() && !tx(), "one more after credits come back");
    nocp(5);
    CHECK(g_h.acl_credits == 3, "credits capped at 3");
    disconnect();
}

// Sink delay the host reports (0.1 ms), as bt_audio.c's delay_get would give it.
static uint16_t g_delay = 2400;
static int g_delay_calls;
static uint16_t t_delay(void *ctx) {
    (void)ctx;
    g_delay_calls++;
    return g_delay;
}

#ifdef DSPI_BT_AAC
// ---- AAC sink (DSPI_BT_AAC): negotiation and LATM element assembly from RTP packets ----

// What media_aac hands on, rebuilt: each element must arrive whole, in order, exactly as sent.
static uint8_t g_el[1700];
static uint16_t g_el_need, g_el_have;
static uint32_t g_el_done, g_el_gaps, g_el_aborts, g_el_bad, g_el_hash = 2166136261u;
static uint32_t g_el_lost, g_el_unsure;   // BT_AAC_LOST: elements counted lost, reports flagged unsure
static void t_media_aac(void *ctx, const uint8_t *d, uint16_t n, uint16_t need, uint8_t flags) {
    (void)ctx;
    if (flags & BT_AAC_ABORT) {
        g_el_aborts++;
        g_el_need = 0;
        return;
    }
    if (flags & BT_AAC_LOST) {   // only between elements, the open one aborted first
        if (g_el_need || n) g_el_bad++;
        g_el_lost += need & ~BT_AAC_UNSURE;
        g_el_unsure += (need & BT_AAC_UNSURE) != 0;
        return;
    }
    if (flags & BT_AAC_BEGIN) {
        if (g_el_need) g_el_bad++;   // a start while one is open: the host must abort first
        g_el_need = need;
        g_el_have = 0;
        g_el_gaps += (flags & BT_AAC_GAP) != 0;
    }
    if (!g_el_need || g_el_have + n > g_el_need || need != g_el_need) {
        g_el_bad++;
        return;
    }
    memcpy(g_el + g_el_have, d, n);
    g_el_have = (uint16_t)(g_el_have + n);
    if (g_el_have < g_el_need) return;
    for (uint16_t i = 0; i < g_el_need; i++) g_el_hash = (g_el_hash ^ g_el[i]) * 16777619u;
    g_el_done++;
    g_el_need = 0;
}

// An element in the iPhone's LATM form around len payload bytes (configuration sfi 4 or 3), into out.
static const uint8_t k_smc44[9] = { 0x47, 0xFC, 0x00, 0x00, 0xB0, 0x90, 0x80, 0x03, 0x00 };
static uint16_t aac_elem(uint8_t *out, uint16_t len, int k, bool r48) {
    uint16_t o = 9;
    memcpy(out, k_smc44, 9);
    if (r48) out[4] = 0xB0, out[5] = 0x88;   // the ASC's sampling index 3: 48 kHz
    for (uint16_t i = 0; i < len / 255u; i++) out[o++] = 0xFF;
    out[o++] = (uint8_t)(len % 255u);
    for (uint16_t i = 0; i < len; i++) out[o++] = (uint8_t)(k * 13 + i * 7);
    return o;
}
static uint32_t g_want_hash = 2166136261u;
static void want(const uint8_t *e, uint16_t n) {
    for (uint16_t i = 0; i < n; i++) g_want_hash = (g_want_hash ^ e[i]) * 16777619u;
}

static void aac_rtp(uint16_t med, const uint8_t *pl, uint16_t n, bool marker) {
    uint8_t p[1700];
    p[0] = 0x80;
    p[1] = (uint8_t)(96u | (marker ? 0x80u : 0u));
    p[2] = (uint8_t)(g_seq >> 8); p[3] = (uint8_t)g_seq;
    p[4] = (uint8_t)(g_ts >> 24); p[5] = (uint8_t)(g_ts >> 16); p[6] = (uint8_t)(g_ts >> 8); p[7] = (uint8_t)g_ts;
    memset(p + 8, 0x5A, 4);
    memcpy(p + 12, pl, n);
    phone_pdu(med, p, (uint16_t)(12u + n), 679);
    g_seq++;
}

// One element in parts packets cut at the given offsets (0 terminated); markers per mk; bit i of drop loses packet i.
enum { AMK_NONE, AMK_LAST, AMK_ALL };
static void aac_send(uint16_t med, const uint8_t *e, uint16_t n, const uint16_t *cuts, int mk, unsigned drop) {
    uint16_t a = 0;
    for (int i = 0;; i++) {
        uint16_t b = cuts && cuts[i] ? cuts[i] : n;
        if (drop >> i & 1u) g_seq++;
        else aac_rtp(med, e + a, (uint16_t)(b - a), mk == AMK_ALL || (mk == AMK_LAST && b == n));
        a = b;
        if (b == n) break;
    }
    g_ts += 1024u;
    g_now += 23220u;
}

static uint8_t av_cfg_aac(uint16_t sig, uint8_t obj, uint8_t f1, uint8_t f2, uint32_t br) {
    uint8_t c[14] = { 2 << 2, 1 << 2, 0x01, 0, 0x07, 8, 0x00, 0x02, obj, f1, f2, (uint8_t)(0x80u | br >> 16), (uint8_t)(br >> 8),
                      (uint8_t)br };
    return av(sig, 0x03, c, 14);
}

static void release_med(uint16_t med) {
    uint8_t dr[4];
    wr16(dr, med);
    wr16(dr + 2, 0x0081);
    sigcmd(0x06, dr, 4);
    CHECK(host_pdu() && g_pdu[0] == 0x07 && !g_h.av.media, "AAC: media channel released");
}

#ifdef DSPI_BT_APTX
// ---- aptX HD sink (DSPI_BT_APTX): the vendor endpoint and its packets (AOSP's layout) ----
static uint32_t g_ax_bytes, g_ax_pkts, g_ax_lost, g_ax_unsure, g_ax_hash = 2166136261u, g_ax_want = 2166136261u;
static void t_media_aptx(void *ctx, const uint8_t *d, uint16_t n, uint16_t lost) {
    (void)ctx;
    if (!d) {
        g_ax_lost += lost & ~BT_LOST_UNSURE;
        g_ax_unsure += (lost & BT_LOST_UNSURE) != 0;
        return;
    }
    g_ax_pkts++;
    g_ax_bytes += n;
    for (uint16_t i = 0; i < n; i++) g_ax_hash = (g_ax_hash ^ d[i]) * 16777619u;
}

static uint8_t av_cfg_aptx(uint16_t sig, uint8_t losc, uint32_t vendor, uint16_t codec, uint8_t cfg, bool dr) {
    uint8_t c[19] = { 3 << 2, 1 << 2, 0x01, 0, 0x07, losc, 0x00, 0xFF, (uint8_t)vendor, (uint8_t)(vendor >> 8),
                      (uint8_t)(vendor >> 16), (uint8_t)(vendor >> 24), (uint8_t)codec, (uint8_t)(codec >> 8), cfg, 0, 0, 0, 0 };
    uint8_t m[21];
    memcpy(m, c, 19);
    m[19] = 0x08;   // delay reporting
    m[20] = 0;
    return dr ? av(sig, 0x03, m, 21) : av(sig, 0x03, c, (uint16_t)(6u + losc));
}

// One packet: the RTP header and blocks whole blocks of 6 B, time 4 samples a block; drop loses it.
static void aptx_pkt(uint16_t med, unsigned blocks, int k, bool drop, bool r48) {
    uint8_t p[12 + 6 * 120];
    p[0] = 0x80;
    p[1] = 96;
    p[2] = (uint8_t)(g_seq >> 8); p[3] = (uint8_t)g_seq;
    p[4] = (uint8_t)(g_ts >> 24); p[5] = (uint8_t)(g_ts >> 16); p[6] = (uint8_t)(g_ts >> 8); p[7] = (uint8_t)g_ts;
    memset(p + 8, 0x5A, 4);
    for (unsigned i = 0; i < 6u * blocks; i++) p[12 + i] = (uint8_t)(k * 31 + i * 3);
    if (!drop) {
        for (unsigned i = 0; i < 6u * blocks; i++) g_ax_want = (g_ax_want ^ p[12 + i]) * 16777619u;
        phone_pdu(med, p, (uint16_t)(12u + 6u * blocks), 895);
    }
    g_seq++;
    g_ts += 4u * blocks;
    g_now += blocks * 4u * 1000000u / (r48 ? 48000u : 44100u);
}

static uint8_t av_cfg_lo(uint16_t sig, uint8_t losc, uint32_t vendor, uint16_t codec, uint8_t cfg, bool dr) {
    uint8_t c[19] = { 4 << 2, 1 << 2, 0x01, 0, 0x07, losc, 0x00, 0xFF, (uint8_t)vendor, (uint8_t)(vendor >> 8),
                      (uint8_t)(vendor >> 16), (uint8_t)(vendor >> 24), (uint8_t)codec, (uint8_t)(codec >> 8), cfg, 0, 0, 0, 0 };
    uint8_t m[21];
    memcpy(m, c, 6u + losc);
    m[6u + losc] = 0x08;   // delay reporting
    m[7u + losc] = 0;
    return dr ? av(sig, 0x03, m, (uint16_t)(8u + losc)) : av(sig, 0x03, c, (uint16_t)(6u + losc));
}

// One plain aptX packet: the codewords alone, no RTP header (AOSP), blocks of 4 B; drop loses it.
static void aptx_lo_pkt(uint16_t med, unsigned blocks, int k, bool drop) {
    uint8_t p[4 * 168];
    for (unsigned i = 0; i < 4u * blocks; i++) p[i] = (uint8_t)(k * 29 + i * 5);
    if (!drop) {
        for (unsigned i = 0; i < 4u * blocks; i++) g_ax_want = (g_ax_want ^ p[i]) * 16777619u;
        phone_pdu(med, p, (uint16_t)(4u * blocks), 895);
    }
    g_now += blocks * 4u * 1000000u / 48000u;
}

// Plain aptX on SEID 4: the endpoint, its configuration, and packets that carry no sequence number or time.
static void bt_aptx_lo_tests(uint16_t sig) {
    const uint8_t s3[1] = { 3 << 2 }, s4[1] = { 4 << 2 };
    static const uint8_t caps[13] = { 0x01, 0, 0x07, 9, 0x00, 0xFF, 0x4F, 0, 0, 0, 0x01, 0x00, 0x32 };
    BtMediaStats *m = &g_h.ms;
    CHECK(g_h.av.state == BT_AV_IDLE, "aptX: idle after aptX HD");
    CHECK(av(sig, 0x02, s4, 1) == 2 && g_pdu_n == 15 && !memcmp(g_pdu + 2, caps, 13),
          "aptX: SEID 4 offers vendor 0x0000004F codec 0x0001, 44.1/48 kHz stereo, nothing after (AOSP layout)");
    CHECK(av(sig, 0x0C, s4, 1) == 2 && g_pdu_n == 17 && !memcmp(g_pdu + 2, caps, 13) && g_pdu[15] == 0x08,
          "aptX: Get All Capabilities adds delay reporting");
    g_h.ops.aptx_off = true;
    CHECK(av(sig, 0x01, NULL, 0) == 2 && g_pdu_n == 6, "aptX off: discover hides SEIDs 3 and 4 both");
    CHECK(av(sig, 0x02, s4, 1) == 3 && g_pdu[2] == 0x12, "aptX off: SEID 4 capabilities refused (bad SEID)");
    CHECK(av_cfg_lo(sig, 9, 0x4F, 0x01, 0x22, false) == 3 && g_pdu[3] == 0x12 && g_h.av.state == BT_AV_IDLE,
          "aptX off: configuration of SEID 4 refused (bad SEID)");
    g_h.ops.aptx_off = false;
    static const struct { uint8_t losc; uint32_t vendor; uint16_t codec; uint8_t cfg; const char *what; } bad[] = {
        { 9, 0x4F, 0x01, 0x32, "two rates" }, { 9, 0x4F, 0x01, 0x21, "mono" }, { 9, 0x4F, 0x01, 0x82, "16 kHz" },
        { 13, 0xD7, 0x24, 0x22, "aptX HD" }, { 13, 0x4F, 0x01, 0x22, "aptX with 4 more bytes" },
        { 9, 0x4F, 0x02, 0x22, "codec 2 of vendor 0x4F" }, { 9, 0xD7, 0x01, 0x22, "codec 1 of vendor 0xD7" },
    };
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++)
        CHECK(av_cfg_lo(sig, bad[i].losc, bad[i].vendor, bad[i].codec, bad[i].cfg, false) == 3 && g_pdu[3] == 0x29 &&
              g_h.av.state == BT_AV_IDLE, "aptX: %s rejected (unsupported configuration)", bad[i].what);
    CHECK(av_cfg_aptx(sig, 9, 0x4F, 0x01, 0x22, false) == 3 && g_h.av.state == BT_AV_IDLE, "aptX: its element on SEID 3 rejected");
    CHECK(av_cfg_lo(sig, 9, 0x4F, 0x01, 0x22, false) == 2 && g_h.av.codec == BT_CODEC_APTX && g_h.av.aptx == 0x22 &&
          g_h.av.int_seid == 1, "aptX: 44.1 kHz stereo configured on SEID 4");
    CHECK(av(sig, 0x01, NULL, 0) == 2 && g_pdu_n == 10 && (g_pdu[6] & 2) && (g_pdu[8] & 2), "aptX: every endpoint in use");
    CHECK(av(sig, 0x04, s4, 1) == 2 && g_pdu_n == 15 && !memcmp(g_pdu + 2, caps, 12) && g_pdu[14] == 0x22,
          "aptX: get configuration answers the plain element with the configured rate");
    CHECK(av(sig, 0x04, s3, 1) == 3, "aptX: SEID 3 is not the configured endpoint");
    CHECK(av(sig, 0x0A, s4, 1) == 2 && g_h.av.state == BT_AV_IDLE, "aptX: abort");
    CHECK(av_cfg_lo(sig, 9, 0x4F, 0x01, 0x12, true) == 2 && g_h.av.aptx == 0x12 && (g_h.av.dr & BT_DR_ON),
          "aptX: 48 kHz with delay reporting accepted");
    bt_av_kick(&g_h, g_now);
    CHECK(host_pdu() && g_pdu[1] == 0x0D, "aptX: the first delay report");
    uint8_t dra[2] = { (uint8_t)(g_pdu[0] & 0xF0u) | 2u, 0x0D };
    phone_pdu(sig, dra, 2, 1021);
    CHECK(av(sig, 0x04, s4, 1) == 2 && g_pdu_n == 17 && g_pdu[14] == 0x12 && g_pdu[15] == 0x08,
          "aptX: get configuration with delay reporting");
    CHECK(av(sig, 0x06, s4, 1) == 2, "aptX: open");
    uint16_t med = open_chan(BT_PSM_AVDTP, 0x0081, 895);
    CHECK(av(sig, 0x07, s4, 1) == 2 && g_h.av.state == BT_AV_STREAMING, "aptX: streaming");
    memset(m, 0, sizeof *m);
    int sbc0 = g_media_pkts;
    g_ax_bytes = g_ax_pkts = g_ax_lost = g_ax_unsure = 0;
    g_ax_hash = g_ax_want = 2166136261u;
    for (int k = 0; k < 100; k++) aptx_lo_pkt(med, 168, k, false);
    CHECK(g_ax_pkts == 100 && g_ax_hash == g_ax_want && m->frames == 100u * 168u && !g_ax_lost && !g_ax_unsure &&
          g_media_pkts == sbc0 && !m->frame_errs, "aptX: 100 packets handed on whole, no header taken off, blocks counted");
    aptx_lo_pkt(med, 168, 200, true);
    aptx_lo_pkt(med, 168, 201, false);
    CHECK(!g_ax_lost && !g_ax_unsure && !m->lost, "aptX: a lost packet cannot be seen (no sequence number)");
    uint8_t odd[7] = { 1, 2, 3, 4, 5, 6, 7 };
    uint32_t p0 = g_ax_pkts;
    phone_pdu(med, odd, 7, 895);
    CHECK(m->frame_errs == 1 && g_ax_unsure == 1 && g_ax_pkts == p0 && !g_ax_lost,
          "aptX: 7 bytes (not whole blocks) refused and reported as an unknown loss");
    g_now += BT_APTX_GAP_US;
    aptx_lo_pkt(med, 168, 202, false);
    CHECK(g_ax_unsure == 2 && g_ax_pkts == p0 + 1 && g_ax_hash == g_ax_want,
          "aptX: a packet after a 250 ms arrival gap reported as following an unknown loss, then handed on");
    g_now += BT_APTX_GAP_US - 20000u;
    aptx_lo_pkt(med, 168, 203, false);
    CHECK(g_ax_unsure == 2, "aptX: a 230 ms gap is not a loss");
    // A media PDU whose second ACL fragment never comes: L2CAP gives it up at the next start, an unknown loss.
    uint8_t acl[4 + 4 + 200];
    wr16(acl, HANDLE | 0x2000u);
    wr16(acl + 2, 4u + 200u);
    wr16(acl + 4, 600);
    wr16(acl + 6, med);
    memset(acl + 8, 0x11, 200);
    bt_host_rx(&g_h, BT_PKT_ACL, acl, sizeof acl, g_now);
    uint16_t drops = g_h.n[BT_N_REASM_DROPS];
    aptx_lo_pkt(med, 168, 204, false);
    CHECK(g_h.n[BT_N_REASM_DROPS] == drops + 1u && g_ax_unsure == 3 && g_ax_hash == g_ax_want,
          "aptX: a partial media PDU given up is an unknown loss; the next packet is whole");
    CHECK(av(sig, 0x09, s4, 1) == 2 && av(sig, 0x08, s4, 1) == 2 && g_h.av.state == BT_AV_IDLE, "aptX: suspend and close");
    release_med(med);
    CHECK(av(sig, 0x0A, s4, 1) == 2, "aptX: abort accepted");
}

static void bt_aptx_tests(uint16_t sig) {
    const uint8_t s1[1] = { 1 << 2 }, s3[1] = { 3 << 2 };
    static const uint8_t caps[17] = { 0x01, 0, 0x07, 13, 0x00, 0xFF, 0xD7, 0, 0, 0, 0x24, 0x00, 0x32, 0, 0, 0, 0 };
    BtMediaStats *m = &g_h.ms;
    uint16_t (*dg)(void *) = g_h.ops.delay_get;
    g_h.ops.media_aptx = t_media_aptx;
    g_h.ops.delay_get = t_delay;
    CHECK(g_h.av.state == BT_AV_IDLE, "aptX HD: idle after the AAC stream");
    CHECK(av(sig, 0x01, NULL, 0) == 2 && g_pdu_n == 10 && g_pdu[2] == (1 << 2) && g_pdu[4] == (2 << 2) && g_pdu[6] == (3 << 2) &&
          g_pdu[7] == 0x08 && g_pdu[8] == (4 << 2) && g_pdu[9] == 0x08, "aptX HD: discover lists SEIDs 1 to 4 as free audio sinks");
    CHECK(av(sig, 0x02, s3, 1) == 2 && g_pdu_n == 19 && !memcmp(g_pdu + 2, caps, 17),
          "aptX HD: SEID 3 offers vendor 0x000000D7 codec 0x0024, 44.1/48 kHz stereo, reserved bytes zero (AOSP layout)");
    CHECK(av(sig, 0x0C, s3, 1) == 2 && g_pdu_n == 21 && !memcmp(g_pdu + 2, caps, 17) && g_pdu[19] == 0x08,
          "aptX HD: Get All Capabilities adds delay reporting");

    g_h.ops.aptx_off = true;
    CHECK(av(sig, 0x01, NULL, 0) == 2 && g_pdu_n == 6 && g_pdu[4] == (2 << 2), "aptX HD off: discover lists SEIDs 1 and 2");
    CHECK(av(sig, 0x02, s3, 1) == 3 && g_pdu[2] == 0x12, "aptX HD off: SEID 3 capabilities refused (bad SEID)");
    CHECK(av_cfg_aptx(sig, 13, 0xD7, 0x24, 0x22, false) == 3 && g_pdu[3] == 0x12 && g_h.av.state == BT_AV_IDLE,
          "aptX HD off: configuration of SEID 3 refused (bad SEID)");
    g_h.ops.aac_off = true;
    CHECK(av(sig, 0x01, NULL, 0) == 2 && g_pdu_n == 4, "both off: discover lists SEID 1 only");
    g_h.ops.aac_off = false;
    g_h.ops.aptx_off = false;

    static const struct { uint8_t losc; uint32_t vendor; uint16_t codec; uint8_t cfg; const char *what; } bad[] = {
        { 13, 0xD7, 0x24, 0x32, "two rates" },   { 13, 0xD7, 0x24, 0x02, "no rate" },  { 13, 0xD7, 0x24, 0x21, "mono" },
        { 13, 0xD7, 0x24, 0x20, "no channel mode" }, { 13, 0xD7, 0x24, 0x42, "32 kHz" }, { 13, 0xD7, 0x24, 0x23, "mono and stereo" },
        { 13, 0x4F, 0x01, 0x22, "aptX (not HD)" }, { 9, 0x4F, 0x01, 0x22, "aptX (not HD), its 7-byte element" },
        { 13, 0xD7, 0x01, 0x22, "codec 1 of vendor 0xD7" }, { 13, 0x12D, 0x24, 0x22, "codec 0x24 of another vendor" },
        { 9, 0xD7, 0x24, 0x22, "aptX HD without the reserved bytes" },
    };
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++)
        CHECK(av_cfg_aptx(sig, bad[i].losc, bad[i].vendor, bad[i].codec, bad[i].cfg, false) == 3 && g_pdu[3] == 0x29 &&
              g_h.av.state == BT_AV_IDLE, "aptX HD: %s rejected (unsupported configuration)", bad[i].what);
    uint8_t sbc_on3[12] = { 3 << 2, 1 << 2, 0x01, 0, 0x07, 6, 0x00, 0x00, 0x21, 0x15, 2, 53 };
    CHECK(av(sig, 0x03, sbc_on3, 12) == 3 && g_h.av.state == BT_AV_IDLE, "aptX HD: SBC on SEID 3 rejected");

    CHECK(av_cfg_aptx(sig, 13, 0xD7, 0x24, 0x12, true) == 2 && g_h.av.codec == BT_CODEC_APTX_HD && g_h.av.aptx == 0x12 &&
          (g_h.av.dr & BT_DR_ON) && g_h.av.sbc[0] == 0, "aptX HD: 48 kHz stereo with delay reporting accepted");
    g_delay_calls = 0;
    bt_av_kick(&g_h, g_now);
    CHECK(host_pdu() && g_pdu[1] == 0x0D && g_pdu[2] == (1 << 2) && g_pdu[3] == g_delay >> 8 && g_pdu[4] == (g_delay & 0xFF),
          "aptX HD: the first delay report goes to the phone's endpoint");
    uint8_t dra[2] = { (uint8_t)(g_pdu[0] & 0xF0u) | 2u, 0x0D };
    phone_pdu(sig, dra, 2, 1021);
    CHECK(av(sig, 0x01, NULL, 0) == 2 && g_pdu_n == 10 && (g_pdu[2] & 2) && (g_pdu[4] & 2) && (g_pdu[6] & 2) && (g_pdu[8] & 2),
          "aptX HD: one configured endpoint puts all four in use");
    uint8_t sbc_cfg[12] = { 1 << 2, 1 << 2, 0x01, 0, 0x07, 6, 0, 0, 0x21, 0x15, 2, 53 };
    CHECK(av(sig, 0x03, sbc_cfg, 12) == 3 && g_pdu[3] == 0x13, "aptX HD: SEID 1 then refused, in use");
    CHECK(av_cfg_aptx(sig, 13, 0xD7, 0x24, 0x22, false) == 3 && g_pdu[3] == 0x13, "aptX HD: SEID 3 again refused, in use");
    CHECK(av(sig, 0x02, s3, 1) == 2 && g_pdu_n == 19, "aptX HD: capabilities answered while configured");
    CHECK(av(sig, 0x04, s3, 1) == 2 && g_pdu_n == 21 && !memcmp(g_pdu + 2, caps, 12) && g_pdu[14] == 0x12 && g_pdu[19] == 0x08,
          "aptX HD: get configuration answers the element with the configured rate, and delay reporting");
    CHECK(av(sig, 0x0A, s3, 1) == 2 && g_h.av.state == BT_AV_IDLE, "aptX HD: abort");
    CHECK(av_cfg_aptx(sig, 13, 0xD7, 0x24, 0x22, false) == 2 && g_h.av.aptx == 0x22, "aptX HD: 44.1 kHz configured");
    uint8_t rc[2 + 15] = { 3 << 2, 0x07, 13, 0x00, 0xFF, 0xD7, 0, 0, 0, 0x24, 0x00, 0x12, 0, 0, 0, 0 };
    CHECK(av(sig, 0x05, rc, 16) == 3 && g_pdu[2] == 0x07 && g_pdu[3] == 0x29 && g_h.av.aptx == 0x22,
          "aptX HD: reconfigure refused as for every endpoint, the configuration kept");
    CHECK(av(sig, 0x06, s3, 1) == 2 && g_h.av.state == BT_AV_OPEN, "aptX HD: open");
    uint16_t med = open_chan(BT_PSM_AVDTP, 0x0081, 895);
    CHECK(av(sig, 0x07, s3, 1) == 2 && g_h.av.state == BT_AV_STREAMING, "aptX HD: streaming");
    memset(m, 0, sizeof *m);
    int sbc0 = g_media_pkts;
    g_ax_bytes = g_ax_pkts = g_ax_lost = g_ax_unsure = 0;
    g_ax_hash = g_ax_want = 2166136261u;
    // AOSP's 44.1 kHz pattern: 108 blocks, then 99 with three of 102 in each 80.
    for (int k = 0; k < 160; k++) aptx_pkt(med, !(k % 80) ? 108u : k % 20 ? 99u : 102u, k, false, false);
    CHECK(g_ax_pkts == 160 && g_ax_hash == g_ax_want && m->frames == 2u * (108u + 3u * 102u + 76u * 99u) && !g_ax_lost,
          "aptX HD: 160 packets handed on intact, blocks counted (%u)", m->frames);
    CHECK(g_media_pkts == sbc0, "aptX HD: nothing reaches the SBC path");
    // A lost packet: its blocks reported, from RTP time over the learned step, before the next packet.
    uint32_t lost0 = g_ax_lost;
    aptx_pkt(med, 99, 500, false, false);
    aptx_pkt(med, 99, 501, true, false);
    aptx_pkt(med, 99, 502, false, false);
    CHECK(g_ax_lost == lost0 + 99 && !g_ax_unsure && m->lost == g_ax_lost, "aptX HD: one lost packet: 99 blocks reported (%u)",
          g_ax_lost - lost0);
    aptx_pkt(med, 99, 503, true, false);
    aptx_pkt(med, 102, 504, true, false);
    aptx_pkt(med, 99, 505, false, false);
    CHECK(g_ax_lost == lost0 + 99 + 201 && !g_ax_unsure, "aptX HD: two lost of mixed sizes: 201 blocks from RTP time (%u)",
          g_ax_lost - lost0 - 99);
    // Not whole blocks: refused, counted, its time reported with the next packet's loss count.
    uint32_t fe0 = m->frame_errs, p0 = g_ax_pkts;
    uint8_t odd[12 + 7] = { 0x80, 96 };
    odd[2] = (uint8_t)(g_seq >> 8); odd[3] = (uint8_t)g_seq;
    odd[4] = (uint8_t)(g_ts >> 24); odd[5] = (uint8_t)(g_ts >> 16); odd[6] = (uint8_t)(g_ts >> 8); odd[7] = (uint8_t)g_ts;
    phone_pdu(med, odd, sizeof odd, 895);
    g_seq++;
    g_ts += 4u * 99u;
    aptx_pkt(med, 99, 506, false, false);
    CHECK(m->frame_errs == fe0 + 1 && g_ax_pkts == p0 + 1 && g_ax_lost == lost0 + 300 + 99,
          "aptX HD: a 7-byte payload refused and its time counted as lost (%u)", g_ax_lost - lost0 - 300);

    // aptX HD to SBC and back: each stream takes its own path.
    CHECK(av(sig, 0x09, s3, 1) == 2 && av(sig, 0x08, s3, 1) == 2 && g_h.av.state == BT_AV_IDLE, "aptX HD: suspend and close");
    release_med(med);
    CHECK(av(sig, 0x03, sbc_cfg, 12) == 2 && g_h.av.codec == BT_CODEC_SBC && av(sig, 0x06, s1, 1) == 2, "aptX HD to SBC: open");
    med = open_chan(BT_PSM_AVDTP, 0x0081, 895);
    CHECK(av(sig, 0x07, s1, 1) == 2, "aptX HD to SBC: start");
    p0 = g_ax_pkts;
    for (int i = 0; i < 5; i++) {
        g_now += 20317u;
        media_packet(med, 7, 679);
    }
    CHECK(g_media_pkts == sbc0 + 5 && g_ax_pkts == p0, "aptX HD to SBC: SBC packets to the SBC path only");
    CHECK(av(sig, 0x09, s1, 1) == 2 && av(sig, 0x08, s1, 1) == 2, "SBC: suspend and close");
    release_med(med);
    CHECK(av_cfg_aptx(sig, 13, 0xD7, 0x24, 0x12, false) == 2 && av(sig, 0x06, s3, 1) == 2, "SBC to aptX HD: open");
    med = open_chan(BT_PSM_AVDTP, 0x0081, 895);
    CHECK(av(sig, 0x07, s3, 1) == 2, "SBC to aptX HD: start");
    for (int k = 0; k < 5; k++) aptx_pkt(med, 108, 600 + k, false, true);
    CHECK(g_ax_pkts == p0 + 5 && g_ax_hash == g_ax_want && g_media_pkts == sbc0 + 5, "SBC to aptX HD: aptX packets only");
    CHECK(av(sig, 0x09, s3, 1) == 2 && av(sig, 0x08, s3, 1) == 2, "aptX HD: suspend and close");
    release_med(med);
    CHECK(av(sig, 0x0A, s3, 1) == 2, "aptX HD: abort accepted");
    bt_aptx_lo_tests(sig);
    g_h.ops.media_aptx = NULL;
    g_h.ops.delay_get = dg;
}
#endif

static void bt_aac_tests(uint16_t sig) {
    const uint8_t s1[1] = { 1 << 2 }, s2[1] = { 2 << 2 };
#ifdef DSPI_BT_APTX
    g_h.ops.aptx_off = true;   // the AAC cases as the AAC build runs them; bt_aptx_tests() follows
#endif
    static const uint8_t caps[12] = { 0x01, 0, 0x07, 8, 0x00, 0x02, 0xC0, 0x01, 0x8C, 0x83, 0xE8, 0x00 };
    BtMediaStats *m = &g_h.ms;
    g_h.ops.media_aac = t_media_aac;
    CHECK(g_h.av.state == BT_AV_IDLE, "AAC: idle after the SBC stream");
    CHECK(av(sig, 0x01, NULL, 0) == 2 && g_pdu_n == 6 && g_pdu[2] == (1 << 2) && g_pdu[3] == 0x08 && g_pdu[4] == (2 << 2) &&
          g_pdu[5] == 0x08, "AAC: discover lists SEID 1 and SEID 2 as free sinks");
    CHECK(av(sig, 0x02, s2, 1) == 2 && g_pdu_n == 14 && !memcmp(g_pdu + 2, caps, 12),
          "AAC: SEID 2 offers MPEG-2/4 LC, 44.1/48 kHz, mono/stereo, VBR, 256 kbit/s");

    // The AAC-off setting hides the endpoint: discover, capabilities and configuration all refuse it.
    g_h.ops.aac_off = true;
    CHECK(av(sig, 0x01, NULL, 0) == 2 && g_pdu_n == 4 && g_pdu[2] == (1 << 2), "AAC off: discover lists SEID 1 only");
    CHECK(av(sig, 0x02, s2, 1) == 3 && g_pdu[2] == 0x12, "AAC off: SEID 2 capabilities refused (bad SEID)");
    CHECK(av_cfg_aac(sig, 0x80, 0x01, 0x04, 256000) == 3 && g_pdu[3] == 0x12 && g_h.av.state == BT_AV_IDLE,
          "AAC off: configuration of SEID 2 refused (bad SEID)");
    g_h.ops.aac_off = false;

    // Set Configuration takes one of each and a bitrate up to ours.
    static const struct { uint8_t obj, f1, f2; uint32_t br; const char *what; } bad[] = {
        { 0xC0, 0x01, 0x04, 256000, "two object types" }, { 0x20, 0x01, 0x04, 256000, "MPEG-4 LTP" },
        { 0x00, 0x01, 0x04, 256000, "no object type" },   { 0x80, 0x01, 0x84, 256000, "two rates" },
        { 0x80, 0x02, 0x04, 256000, "32 kHz" },           { 0x80, 0x00, 0x04, 256000, "no rate" },
        { 0x80, 0x00, 0x44, 256000, "64 kHz" },           { 0x80, 0x01, 0x0C, 256000, "mono and stereo" },
        { 0x80, 0x01, 0x00, 256000, "no channels" },      { 0x80, 0x01, 0x04, 256001, "bitrate past 256,000" },
        { 0x80, 0x01, 0x04, 320000, "320 kbit/s" },
    };
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++)
        CHECK(av_cfg_aac(sig, bad[i].obj, bad[i].f1, bad[i].f2, bad[i].br) == 3 && g_pdu[2] == 0x07 && g_pdu[3] == 0x29 &&
              g_h.av.state == BT_AV_IDLE, "AAC: %s rejected (unsupported configuration)", bad[i].what);
    uint8_t short_cfg[12] = { 2 << 2, 1 << 2, 0x01, 0, 0x07, 6, 0x00, 0x02, 0x80, 0x01, 0x04, 0x83 };
    CHECK(av(sig, 0x03, short_cfg, 12) == 3 && g_h.av.state == BT_AV_IDLE, "AAC: a 4-byte AAC element rejected");
    uint8_t sbc_on_aac[12] = { 2 << 2, 1 << 2, 0x01, 0, 0x07, 6, 0x00, 0x00, 0x21, 0x15, 2, 53 };
    CHECK(av(sig, 0x03, sbc_on_aac, 12) == 3 && g_h.av.state == BT_AV_IDLE, "AAC: SBC on SEID 2 rejected");
    CHECK(av_cfg_aac(sig, 0x40, 0x00, 0x88, 0) == 2 && g_h.av.codec == BT_CODEC_AAC && g_h.av.aac[0] == 0x40,
          "AAC: MPEG-4 LC, 48 kHz mono, bitrate 0 (unknown) accepted");
    CHECK(av(sig, 0x01, NULL, 0) == 2 && g_pdu_n == 6 && g_pdu[2] == (1 << 2 | 2) && g_pdu[4] == (2 << 2 | 2),
          "AAC: one configured endpoint puts both in use");
    uint8_t sbc_cfg[12] = { 1 << 2, 1 << 2, 0x01, 0, 0x07, 6, 0, 0, 0x21, 0x15, 2, 53 };
    CHECK(av(sig, 0x03, sbc_cfg, 12) == 3 && g_pdu[3] == 0x13, "AAC: SEID 1 then refused, in use");
    CHECK(av_cfg_aac(sig, 0x80, 0x01, 0x04, 256000) == 3 && g_pdu[3] == 0x13, "AAC: SEID 2 again refused, in use");
    CHECK(av(sig, 0x02, s2, 1) == 2 && g_pdu_n == 14, "AAC: capabilities answered while configured");
    CHECK(av(sig, 0x0A, s2, 1) == 2 && g_h.av.state == BT_AV_IDLE, "AAC: abort");
    CHECK(av_cfg_aac(sig, 0x80, 0x01, 0x04, 256000) == 2 && g_h.av.codec == BT_CODEC_AAC && g_h.av.sbc[0] == 0 &&
          g_h.av.latm.sfi == 4 && g_h.av.latm.chans == 2, "AAC: the iPhone's configuration accepted, the parser set to it");
    static const uint8_t got[6] = { 0x80, 0x01, 0x04, 0x83, 0xE8, 0x00 };
    CHECK(!memcmp(g_h.av.aac, got, 6), "AAC: configuration stored");
    CHECK(av(sig, 0x04, s2, 1) == 2 && g_pdu_n == 14 && g_pdu[4] == 0x07 && g_pdu[5] == 8 && g_pdu[7] == 0x02 &&
          !memcmp(g_pdu + 8, got, 6), "AAC: get configuration answers the AAC element");
    CHECK(av(sig, 0x06, s2, 1) == 2 && g_h.av.state == BT_AV_OPEN, "AAC: open");
    uint16_t med = open_chan(BT_PSM_AVDTP, 0x0081, 895);
    CHECK(av(sig, 0x07, s2, 1) == 2 && g_h.av.state == BT_AV_STREAMING, "AAC: streaming");
    memset(m, 0, sizeof *m);
    int sbc0 = g_media_pkts;
    uint8_t e[1800], e2[400];
    uint16_t n;
    uint32_t done0;

    // Whole elements, one a packet, markers set: each arrives as sent, and time counts 1,024 a frame.
    for (int k = 0; k < 10; k++) {
        n = aac_elem(e, (uint16_t)(600 + k * 17), k, false);
        want(e, n);
        aac_send(med, e, n, NULL, AMK_LAST, 0);
    }
    CHECK(g_el_done == 10 && g_el_hash == g_want_hash && !g_el_bad && m->aac_elems == 10 && m->frames == 10,
          "AAC: ten whole elements handed on intact (%u, bad %u)", g_el_done, g_el_bad);
    CHECK(g_el_gaps == 1, "AAC: the first element after the start flags the discontinuity (%u)", g_el_gaps);
    CHECK(g_media_pkts == sbc0, "AAC: nothing reaches the SBC path");

    // Fragmented: three packets, marker on the last, none, and on every packet (the extra ones counted).
    static const uint16_t cut3[] = { 300, 650, 0 };
    for (int mk = AMK_NONE; mk <= AMK_ALL; mk++) {
        uint16_t mis0 = m->aac_mark_mis;
        done0 = g_el_done;
        for (int k = 0; k < 4; k++) {
            n = aac_elem(e, 900, 20 + k, false);
            want(e, n);
            aac_send(med, e, n, cut3, mk, 0);
        }
        CHECK(g_el_done == done0 + 4 && g_el_hash == g_want_hash && !g_el_bad, "AAC: fragmented, marker mode %d: 4 intact", mk);
        CHECK(m->aac_mark_mis == mis0 + (mk == AMK_ALL ? 8u : 0u), "AAC: marker mode %d: %u markers on unfinished elements",
              mk, m->aac_mark_mis - mis0);
    }
    // The header itself split: 5 bytes, then the rest; and two elements in one packet.
    static const uint16_t cut_hdr[] = { 5, 7, 0 };
    done0 = g_el_done;
    n = aac_elem(e, 700, 40, false);
    want(e, n);
    aac_send(med, e, n, cut_hdr, AMK_NONE, 0);
    uint16_t n2 = aac_elem(e, 200, 41, false);
    uint16_t n3 = aac_elem(e2, 150, 42, false);
    want(e, n2);
    want(e2, n3);
    memcpy(e + n2, e2, n3);
    aac_send(med, e, (uint16_t)(n2 + n3), NULL, AMK_LAST, 0);
    CHECK(g_el_done == done0 + 3 && g_el_hash == g_want_hash && !g_el_bad, "AAC: split header and two to a packet: intact");
    // A long element: 1,500 payload bytes, the length in escapes.
    n = aac_elem(e, 1500, 43, false);
    want(e, n);
    aac_send(med, e, n, (const uint16_t[]){ 600, 1200, 0 }, AMK_LAST, 0);
    CHECK(g_el_done == done0 + 4 && g_el_hash == g_want_hash, "AAC: 1,500 B element across three packets");

    // A drop inside an element: the open one aborted, its remaining packets skipped, the next flagged.
    uint32_t ab0 = g_el_aborts, gaps0 = g_el_gaps, lost0 = g_el_lost, uns0 = g_el_unsure;
    uint16_t sk0 = m->aac_skipped, he0 = m->aac_hdr_errs;
    done0 = g_el_done;
    n = aac_elem(e, 900, 50, false);
    aac_send(med, e, n, cut3, AMK_LAST, 2u);   // the middle packet lost
    n = aac_elem(e, 800, 51, false);
    want(e, n);
    aac_send(med, e, n, cut3, AMK_LAST, 0);
    CHECK(g_el_done == done0 + 1 && g_el_hash == g_want_hash && g_el_aborts == ab0 + 1 && g_el_gaps == gaps0 + 1 &&
          m->aac_skipped == sk0 + 1 && m->aac_hdr_errs == he0 && !g_el_bad,
          "AAC: middle packet lost: aborted, tail skipped, next intact (aborts %u skipped %u)", g_el_aborts - ab0,
          m->aac_skipped - sk0);
    CHECK(g_el_lost == lost0 + 1 && g_el_unsure == uns0, "AAC: middle packet lost: one element reported lost (%u)",
          g_el_lost - lost0);
    // The first packet lost: the rest of that element cannot start one; skipped, never counted an error.
    done0 = g_el_done;
    sk0 = m->aac_skipped;
    n = aac_elem(e, 900, 52, false);
    aac_send(med, e, n, cut3, AMK_NONE, 1u);
    n = aac_elem(e, 500, 53, false);
    want(e, n);
    aac_send(med, e, n, NULL, AMK_NONE, 0);
    CHECK(g_el_done == done0 + 1 && g_el_hash == g_want_hash && m->aac_hdr_errs == he0 && m->aac_skipped >= sk0 + 1 && !g_el_bad,
          "AAC: first packet lost: the tail skipped (%u), next intact", m->aac_skipped - sk0);
    CHECK(g_el_lost == lost0 + 2 && g_el_unsure == uns0, "AAC: first packet lost: one element reported lost");
    // A whole element lost between two: nothing to abort, the next flagged.
    gaps0 = g_el_gaps;
    n = aac_elem(e, 500, 54, false);
    aac_send(med, e, n, NULL, AMK_LAST, 1u);
    n = aac_elem(e, 500, 55, false);
    want(e, n);
    aac_send(med, e, n, NULL, AMK_LAST, 0);
    CHECK(g_el_hash == g_want_hash && g_el_gaps == gaps0 + 1, "AAC: a lost element: next intact and flagged");
    CHECK(g_el_lost == lost0 + 3 && g_el_unsure == uns0 && m->lost == g_el_lost, "AAC: a lost element: reported lost");

    // Malformed LATM and a StreamMuxConfig of another rate: refused at the header, counted, no element.
    done0 = g_el_done;
    he0 = m->aac_hdr_errs;
    n = aac_elem(e, 500, 60, false);
    e[1] = 0xFF;   // numSubFrames and programs non-zero: unsupported
    aac_send(med, e, n, NULL, AMK_LAST, 0);
    n = aac_elem(e, 500, 61, true);   // 48 kHz StreamMuxConfig on a 44.1 kHz stream
    aac_send(med, e, n, NULL, AMK_LAST, 0);
    n = aac_elem(e, 500, 62, false);
    e[9] = 0;   // payload length 0
    aac_send(med, e, n, NULL, AMK_LAST, 0);
    CHECK(g_el_done == done0 && m->aac_hdr_errs == he0 + 3 && !g_el_bad, "AAC: malformed, other configuration, zero length: "
          "%u header errors, nothing handed on", m->aac_hdr_errs - he0);
    n = aac_elem(e, 1700, 63, false);   // past BT_AAC_ELEM_MAX
    aac_send(med, e, 1600, (const uint16_t[]){ 800, 0 }, AMK_NONE, 0);
    CHECK(g_el_done == done0 && m->aac_hdr_errs == he0 + 4, "AAC: an element over 1,600 B refused");
    gaps0 = g_el_gaps;
    n = aac_elem(e, 500, 64, false);
    want(e, n);
    aac_send(med, e, n, NULL, AMK_LAST, 0);
    CHECK(g_el_done == done0 + 1 && g_el_hash == g_want_hash && g_el_gaps == gaps0 + 1, "AAC: next good element flagged and intact");
    CHECK(g_el_lost == lost0 + 7, "AAC: the four refused elements count as lost, so their time is kept (%u)", g_el_lost - lost0 - 3);
    CHECK(m->aac_rate.bytes > 0 || m->aac_rate.bps > 0, "AAC: bitrate window counting");

    // Random cuts, markers and losses: whatever arrives whole is exact, nothing is handed on twice or torn.
    uint32_t rs = 99u, lost = 0;
    for (int k = 0; k < 2000; k++) {
        rs = rs * 1103515245u + 12345u;
        uint16_t len = (uint16_t)(100u + (rs >> 8) % 1450u);
        n = aac_elem(e, len, 100 + k, false);
        uint16_t c[1600] = { 0 };   // pieces of 1 to 900 bytes: packets stay inside the media MTU
        int parts = 0;
        for (uint32_t at = 0, r = rs;; parts++) {
            r = r * 1664525u + 1013904223u;
            at += 1u + (r >> 8) % (n - at > 900u || (r >> 30) ? 900u : n - at);
            if (at >= n) break;
            c[parts] = (uint16_t)at;
        }
        unsigned drop = (rs >> 28) == 0 ? 1u << ((rs >> 12) % (unsigned)(parts + 1)) : 0u;
        if (!drop) want(e, n);
        else lost++;
        aac_send(med, e, n, c, (int)((rs >> 16) % 3u), drop);
    }
    CHECK(g_el_hash == g_want_hash && !g_el_bad, "AAC fuzz: 2000 elements, %u with a lost packet, every whole one exact", lost);

    // useSameStreamMux elements after one with the configuration: taken, bit-aligned as LATM has them.
    done0 = g_el_done;
    for (int k = 0; k < 3; k++) {
        uint8_t raw[700];
        uint16_t rn = aac_elem(raw, 640, 300 + k, false), o = 0;
        e[0] = 0;
        uint32_t acc = 1, nb = 1;   // useSameStreamMux = 1, then the length and payload bytes of raw
        for (uint16_t i = 9; i < rn; i++) {
            acc = acc << 8 | raw[i];
            nb += 8;
            while (nb >= 8) e[o++] = (uint8_t)(acc >> (nb - 8)), nb -= 8;
        }
        if (nb) e[o++] = (uint8_t)(acc << (8 - nb));
        if (k == 0) {
            want(raw, rn);
            aac_send(med, raw, rn, NULL, AMK_LAST, 0);
        }
        want(e, o);
        aac_send(med, e, o, NULL, AMK_LAST, 0);
    }
    CHECK(g_el_done == done0 + 4 && g_el_hash == g_want_hash && !g_h.av.smc_all, "AAC: same-mux elements handed on intact");

    // SBC to AAC and back: each stream takes its own path.
    CHECK(av(sig, 0x09, s2, 1) == 2 && av(sig, 0x08, s2, 1) == 2 && g_h.av.state == BT_AV_IDLE, "AAC: suspend and close");
    release_med(med);
    CHECK(av(sig, 0x03, sbc_cfg, 12) == 2 && g_h.av.codec == BT_CODEC_SBC, "AAC to SBC: SEID 1 configured");
    CHECK(av(sig, 0x06, s1, 1) == 2, "AAC to SBC: open");
    med = open_chan(BT_PSM_AVDTP, 0x0081, 895);
    CHECK(av(sig, 0x07, s1, 1) == 2, "AAC to SBC: start");
    done0 = g_el_done;
    sbc0 = g_media_pkts;
    for (int i = 0; i < 5; i++) {
        g_now += 20317u;
        media_packet(med, 7, 679);
    }
    CHECK(g_media_pkts == sbc0 + 5 && g_el_done == done0, "AAC to SBC: SBC packets to the SBC path only");
    CHECK(av(sig, 0x09, s1, 1) == 2 && av(sig, 0x08, s1, 1) == 2, "SBC: suspend and close");
    release_med(med);
    CHECK(av_cfg_aac(sig, 0x80, 0x01, 0x04, 0) == 2 && g_h.av.codec == BT_CODEC_AAC && av(sig, 0x06, s2, 1) == 2,
          "SBC to AAC: SEID 2 configured and open");
    med = open_chan(BT_PSM_AVDTP, 0x0081, 895);
    CHECK(av(sig, 0x07, s2, 1) == 2, "SBC to AAC: start");
    for (int k = 0; k < 5; k++) {
        n = aac_elem(e, 640, 200 + k, false);
        want(e, n);
        aac_send(med, e, n, cut3, AMK_LAST, 0);
    }
    CHECK(g_el_done == done0 + 5 && g_el_hash == g_want_hash && g_media_pkts == sbc0 + 5, "SBC to AAC: AAC elements only");
    CHECK(av(sig, 0x09, s2, 1) == 2 && av(sig, 0x08, s2, 1) == 2, "AAC: suspend and close");
    release_med(med);
    CHECK(av(sig, 0x0A, s2, 1) == 2, "AAC: abort accepted");
    g_h.ops.media_aac = NULL;
#ifdef DSPI_BT_APTX
    g_h.ops.aptx_off = false;
    bt_aptx_tests(sig);
#endif
}

#endif


static uint32_t g_rng = 99;
static uint32_t rnd(void) {
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}

static void drain(void) {
    while (tx())
        if (g_type == BT_PKT_ACL) nocp(1);
        else cc(rd16(g_out), 0, NULL, 0), cs(rd16(g_out), 0);
}

// Opens a channel with no checks (the fuzz keeps one of each kind open most of the time).
static void open_quiet(uint16_t psm, uint16_t rcid) {
    uint8_t d[8];
    wr16(d, psm);
    wr16(d + 2, rcid);
    sigcmd(0x02, d, 4);
    drain();
    for (unsigned i = 0; i < BT_L2_CHANS; i++) {
        BtL2Chan *c = &g_h.ch[i];
        if (c->state != BT_CH_CONFIG || c->rcid != rcid) continue;
        wr16(d, c->lcid);
        wr16(d + 2, 0);
        sigcmd(0x04, d, 4);
        uint8_t r[10] = { 0x05, 0x99, 6, 0 };
        wr16(r + 4, c->lcid);
        phone_pdu(1, r, 10, 1021);
    }
    drain();
}

static void fuzz(int rounds) {
    uint8_t b[1100];
    unsigned rc_rounds = 0;
    for (int r = 0; r < rounds; r++) {
        rc_rounds += g_h.rc.ch != 0;
        if (!g_h.connected) {
            uint8_t c[11] = { 0 };
            wr16(c + 1, HANDLE);
            memcpy(c + 3, k_phone, 6);
            c[9] = 0x01;
            evt(0x03, c, 11);
            g_h.encrypted = true;
            open_quiet(BT_PSM_SDP, 0x0040);
            open_quiet(BT_PSM_AVDTP, 0x0041);
            if (rnd() & 1) {   // a configured, open stream with its media channel
                uint8_t cfg[14] = { 1 << 2, 2 << 2, 0x01, 0, 0x07, 6, 0, 0, 0x21, 0x15, 2, 53, 0x08, 0 };
                uint8_t sq[16] = { 0x00, 0x03 };
                memcpy(sq + 2, cfg, 14);
                uint16_t sig = g_h.av.sig ? g_h.ch[g_h.av.sig - 1].lcid : 0;
                phone_pdu(sig, sq, rnd() & 1 ? 16 : 14, 1021);   // with delay reporting, or without
                uint8_t op[3] = { 0x10, 0x06, 1 << 2 };
                phone_pdu(sig, op, 3, 1021);
                drain();
                open_quiet(BT_PSM_AVDTP, 0x0042);
                uint8_t st[3] = { 0x20, 0x07, 1 << 2 };
                phone_pdu(sig, st, 3, 1021);
            }
            if (rnd() & 1) open_quiet(BT_PSM_AVCTP, 0x0043);
        }
        int kind = (int)(rnd() % 6);
        uint16_t n = (uint16_t)(rnd() % 300);
        for (uint16_t i = 0; i < n; i++) b[i] = (uint8_t)rnd();
        if (kind == 0) {   // raw event
            bt_host_rx(&g_h, BT_PKT_EVT, b, n, g_now);
        } else if (kind == 1) {   // raw ACL
            if (n >= 2) wr16(b, (uint16_t)(HANDLE | (rnd() & 0x3000u)));
            bt_host_rx(&g_h, BT_PKT_ACL, b, n, g_now);
        } else if (kind == 2) {   // signalling command with a valid frame
            sigcmd((uint8_t)(rnd() % 12), b, (uint16_t)(n % 40));
        } else {   // payload on an open channel (SDP, AVDTP signalling or media, AVCTP)
            if (g_h.rc.ch && n >= 14 && (rnd() & 1)) {   // mostly well-formed AVRCP, to reach the PDUs
                static const uint8_t pdus[6] = { 0x10, 0x31, 0x50, 0x20, 0x40, 0x41 };
                b[0] &= 0xF2;
                b[1] = 0x11; b[2] = 0x0E;
                b[3] = (uint8_t)(rnd() & 3u ? rnd() % 4u : b[3]);
                b[4] = 0x48; b[5] = rnd() & 3u ? 0x00 : 0x7C; b[6] = 0x00; b[7] = 0x19; b[8] = 0x58;
                b[9] = pdus[rnd() % 6u]; b[10] = 0; b[11] = 0; b[12] = (uint8_t)(rnd() & 1u ? n - 13u : rnd() % 8u);
                b[13] = rnd() & 1u ? 0x0D : b[13];
            }
            for (unsigned i = 0; i < BT_L2_CHANS; i++)
                if (g_h.ch[i].state == BT_CH_OPEN && (rnd() & 1)) phone_pdu(g_h.ch[i].lcid, b, n, (uint16_t)(1 + rnd() % 400));
            if (kind == 5) {
                uint8_t d[4] = { rnd() & 1 ? BT_PSM_AVDTP : BT_PSM_AVCTP, 0, (uint8_t)rnd(), 0x00 };
                sigcmd(0x02, d, 4);
            }
        }
        if (rnd() % 16 == 0) (void)bt_rc_pass(&g_h, (uint8_t)(rnd() % (BT_PT_COUNT + 1u)));
        if (rnd() % 8 == 0) g_delay = (uint16_t)rnd();
        g_now += rnd() % 50000u;
        if (rnd() % 4 == 0) bt_host_tick(&g_h, g_now);
        drain();
        if (rnd() % 50 == 0) disconnect();
    }
    printf("fuzz: %u of %d rounds with AVCTP open\n", rc_rounds, rounds);
}

// True when g_out is Write_Local_Name or Write_EIR carrying exactly want as the name.
static bool name_is(const char *want) {
    size_t k = strlen(want);
    if (rd16(g_out) == 0x0C13) return g_out[2] == 248 && !memcmp(g_out + 3, want, k) && g_out[3 + k] == 0;
    return rd16(g_out) == 0x0C52 && g_out[2] == 241 && g_out[4] == k + 1 && g_out[5] == 0x09 &&
           !memcmp(g_out + 6, want, k) && g_out[6 + k] == 3 && g_out[7 + k] == 0x03;
}

// Answers commands until none is due; counts name and EIR writes, each checked against want.
static void run_out(const char *want, int *names, int *eirs, int *total, int line) {
    *names = *eirs = *total = 0;
    while (tx()) {
        CHECK(g_type == BT_PKT_CMD, "line %d: commands only", line);
        uint16_t op = rd16(g_out);
        if (op == 0x0C13 || op == 0x0C52) {
            CHECK(name_is(want), "line %d: 0x%04X carries \"%s\"", line, op, want);
            *(op == 0x0C13 ? names : eirs) += 1;
        }
        (*total)++;
        CHECK(!tx(), "line %d: one command at a time", line);
        cc(op, 0, NULL, 0);
    }
}

// The script up to and including the command at index stop, left unanswered.
static void script_until(const BtHostOps *ops, unsigned stop) {
    static const uint16_t seq[] = { SCRIPT_OPS };
    bt_host_init(&g_h, ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    for (unsigned i = 0; i <= stop; i++) {
        EXPECT_CMD(seq[i]);
        if (i < stop) cc(seq[i], 0, NULL, 0);
    }
}

// SYS.DEVICE_NAME renames (bt_host_rename): only what the controller already has goes again, through the
// command queue; the script's step sequence is never disturbed and repeated renames coalesce.
static void rename_tests(const BtHostOps *ops) {
    int nm, ei, tot;
    set_name("DSPi Test");
    bt_host_init(&g_h, ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    config_script();

    // Ready: exactly name then EIR, nothing else.
    set_name("Renamed Unit");
    uint16_t cmds0 = g_h.n[BT_N_CMDS];
    bt_host_rename(&g_h);
    EXPECT_CMD(0x0C13);
    CHECK(name_is("Renamed Unit") && !tx(), "ready: local name first, one at a time");
    cc(0x0C13, 0, NULL, 0);
    EXPECT_CMD(0x0C52);
    CHECK(name_is("Renamed Unit"), "ready: then the EIR");
    cc(0x0C52, 0, NULL, 0);
    CHECK(!tx() && g_h.n[BT_N_CMDS] == cmds0 + 2 && g_h.state == BT_HOST_READY, "ready: two commands and no more");

    // Two renames before any send: one pair, with the last name.
    set_name("First");
    bt_host_rename(&g_h);
    set_name("Second");
    bt_host_rename(&g_h);
    run_out("Second", &nm, &ei, &tot, __LINE__);
    CHECK(nm == 1 && ei == 1 && tot == 2, "coalesced: one pair (%d %d %d)", nm, ei, tot);

    // A rename while the previous name write is out: that write is stale, so both go again.
    set_name("Third");
    bt_host_rename(&g_h);
    EXPECT_CMD(0x0C13);
    set_name("Fourth");
    bt_host_rename(&g_h);
    cc(0x0C13, 0, NULL, 0);
    EXPECT_CMD(0x0C52);
    CHECK(name_is("Fourth"), "rename during a rename: the EIR already has the latest");
    cc(0x0C52, 0, NULL, 0);
    run_out("Fourth", &nm, &ei, &tot, __LINE__);
    CHECK(nm == 1 && ei == 0 && tot == 1, "rename during a rename: the stale name write is redone (%d %d)", nm, ei);

    // Cleared: the fallback.
    set_name("");
    bt_host_rename(&g_h);
    run_out("DSPi", &nm, &ei, &tot, __LINE__);
    CHECK(nm == 1 && ei == 1 && tot == 2, "cleared: fallback name and EIR");

    // UTF-8: a name the 31-byte cut splits loses the partial character, never sends half of it.
    char u[40];
    memset(u, 'a', 29);
    memcpy(u + 29, "\xE2\x82\xAC", 4);   // the euro sign's third byte falls past 31
    set_name(u);
    bt_host_rename(&g_h);
    u[29] = 0;
    run_out(u, &nm, &ei, &tot, __LINE__);
    CHECK(nm == 1 && ei == 1, "UTF-8: three-byte character cut at 31 dropped whole");
    memset(u, 'b', 28);
    memcpy(u + 28, "\xE2\x82\xAC", 4);   // exactly 31 bytes: kept
    set_name(u);
    bt_host_rename(&g_h);
    run_out(u, &nm, &ei, &tot, __LINE__);
    CHECK(nm == 1 && ei == 1, "UTF-8: a character ending at byte 31 kept");
    memset(u, 'c', 30);
    memcpy(u + 30, "\xC3\xA9", 3);   // two-byte character from byte 30
    set_name(u);
    bt_host_rename(&g_h);
    u[30] = 0;
    run_out(u, &nm, &ei, &tot, __LINE__);
    CHECK(nm == 1 && ei == 1, "UTF-8: two-byte character cut at 31 dropped whole");
    set_name("\xE2\x82");   // nothing but a partial character: the fallback
    bt_host_rename(&g_h);
    run_out("DSPi", &nm, &ei, &tot, __LINE__);
    CHECK(nm == 1 && ei == 1, "UTF-8: a lone partial character falls back");

    // Before the script reaches the name: nothing queued, the script reads the new name once.
    set_name("Old");
    script_until(ops, 1);
    set_name("Early");
    bt_host_rename(&g_h);
    CHECK(g_h.cmdq_len == 0, "early rename: nothing queued");
    cc(0x0C56, 0, NULL, 0);
    run_out("Early", &nm, &ei, &tot, __LINE__);
    CHECK(nm == 1 && ei == 1 && tot == 11 && g_h.state == BT_HOST_READY, "early rename: no duplicate (%d %d %d)", nm, ei, tot);

    // The name write out: it is redone after it, the script's EIR reads the new name, the steps carry on.
    set_name("Old");
    script_until(ops, 4);
    set_name("Middle");
    bt_host_rename(&g_h);
    cc(0x0C13, 0, NULL, 0);
    EXPECT_CMD(0x0C13);
    CHECK(name_is("Middle"), "mid-script: the name again, from the queue");
    cc(0x0C13, 0, NULL, 0);
    EXPECT_CMD(0x0C52);
    CHECK(name_is("Middle"), "mid-script: the script's EIR has the new name");
    cc(0x0C52, 0, NULL, 0);
    EXPECT_CMD(0x0C47);
    cc(0x0C47, 0, NULL, 0);
    EXPECT_CMD(0x0C43);
    cc(0x0C43, 0, NULL, 0);
    static const uint16_t rest[] = { 0x0C18, 0x0C6D, 0x2001, 0x2024, 0x0C1A };
    for (unsigned i = 0; i < 5; i++) {
        EXPECT_CMD(rest[i]);
        cc(rest[i], 0, NULL, 0);
    }
    CHECK(g_h.state == BT_HOST_READY && !tx(), "mid-script: ready, nothing more");

    // The EIR write out: both go again before the rest of the script.
    set_name("Old");
    script_until(ops, 5);
    set_name("Late");
    bt_host_rename(&g_h);
    cc(0x0C52, 0, NULL, 0);
    static const uint16_t after[] = { 0x0C13, 0x0C52, 0x0C47, 0x0C43, 0x0C18, 0x0C6D, 0x2001, 0x2024, 0x0C1A };
    for (unsigned i = 0; i < 9; i++) {
        EXPECT_CMD(after[i]);
        if (i < 2) CHECK(name_is("Late"), "late in the script: 0x%04X has the new name", after[i]);
        CHECK(g_h.state == BT_HOST_CONFIG || i == 8, "late in the script: still configuring until the scan write");
        cc(after[i], 0, NULL, 0);
    }
    CHECK(g_h.state == BT_HOST_READY && !tx(), "late in the script: ready, nothing more");

    // A host that has not started: nothing to do.
    memset(&g_h, 0, sizeof g_h);
    bt_host_rename(&g_h);
    CHECK(g_h.cmdq_len == 0 && !tx(), "idle host: nothing queued");
    set_name("DSPi Test");
}

// Unreachable (bt_audio.c reach_sync()): scan 0, the link dropped with one Disconnect, a page that still
// arrives rejected; a failed Disconnect is retried, one for an unknown handle takes the link down.
static void reach_tests(const BtHostOps *ops) {
    bt_host_init(&g_h, ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    config_script();
    connect(k_phone);
    bt_host_set_scan(&g_h, 0);
    EXPECT_CMD(0x0C1A);
    CHECK(g_out[3] == 0 && !tx(), "unreachable: scan 0 written");
    cc(0x0C1A, 0, NULL, 0);
    bt_host_disconnect(&g_h);
    EXPECT_CMD(0x0406);
    CHECK(rd16(g_out + 3) == HANDLE && g_out[5] == 0x13 && g_h.disc_sent, "unreachable: Disconnect, user ended");
    bt_host_disconnect(&g_h);
    CHECK(!tx() && g_h.cmdq_len == 0, "unreachable: one Disconnect while it is out");
    cs(0x0406, 0);
    bt_host_disconnect(&g_h);
    CHECK(!tx(), "unreachable: none again before the link is down");
    disconnect();
    CHECK(!g_h.disc_sent, "unreachable: the flag goes with the link");
    bt_host_disconnect(&g_h);
    CHECK(!tx() && g_h.cmdq_len == 0, "unreachable: no link, nothing sent");

    uint16_t rej = g_h.n[BT_N_CONN_REJECTS];
    uint8_t p[10];
    memcpy(p, k_phone, 6);
    p[6] = p[7] = p[8] = 0;
    p[9] = 0x01;
    evt(0x04, p, 10);
    EXPECT_CMD(0x040A);
    CHECK(g_h.n[BT_N_CONN_REJECTS] == rej + 1u && !g_h.connected, "unreachable: a page that still arrives is rejected");
    cs(0x040A, 0);

    // Reachable again: the stored scan, and a phone is accepted.
    bt_host_set_scan(&g_h, BT_SCAN_PAGE);
    EXPECT_CMD(0x0C1A);
    CHECK(g_out[3] == BT_SCAN_PAGE, "reachable again: connectable written");
    cc(0x0C1A, 0, NULL, 0);
    connect(k_phone);
    bt_host_disconnect(&g_h);
    EXPECT_CMD(0x0406);
    cs(0x0406, 0x0C);   // command disallowed: the link stays, the next call sends again
    CHECK(g_h.connected && !g_h.disc_sent, "failed Disconnect: link kept, retry owed");
    bt_host_disconnect(&g_h);
    EXPECT_CMD(0x0406);
    cs(0x0406, 0x02);   // unknown connection: already gone
    CHECK(!g_h.connected && !g_h.disc_sent, "Disconnect of an unknown handle: link down");
    CHECK(!tx(), "nothing more to send");
}

// ---- reconnect: paging bonded phones and the initiator path (bt_host.c ini_kick) ----
static const uint8_t k_bonds[3][6] = { { 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6 }, { 0xB1, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6 },
                                       { 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6 } };
static uint8_t g_rc_bonds = 3;
static bool rc_bond_at(void *ctx, uint8_t i, uint8_t a[6]) {
    (void)ctx;
    if (i >= g_rc_bonds) return false;
    memcpy(a, k_bonds[i], 6);
    return true;
}
static bool rc_bond_find(void *ctx, const uint8_t a[6], uint8_t key[16]) {
    (void)ctx;
    for (unsigned i = 0; i < g_rc_bonds; i++)
        if (!memcmp(a, k_bonds[i], 6)) {
            memset(key, 0x40 + (int)i, 16);
            return true;
        }
    return false;
}

static void expect_page(const uint8_t a[6], int line) {
    expect_cmd(0x0405, line);
    CHECK(g_out[2] == 13 && !memcmp(g_out + 3, a, 6) && rd16(g_out + 9) == 0xCC18 && g_out[11] == 0x01 &&
              g_out[15] == 0x01, "line %d: Create_Connection to the bond, R1, role switch allowed", line);
    CHECK(!memcmp(g_h.peer, a, 6), "line %d: the paged address reads back", line);
}
#define EXPECT_PAGE(a) expect_page(a, __LINE__)

// The script with bonds: the round's first page goes ahead of the scan write.
static void rc_ready(const BtHostOps *ops) {
    static const uint16_t seq[] = { SCRIPT_OPS };
    bt_host_init(&g_h, ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    for (unsigned i = 0; i < sizeof seq / sizeof seq[0]; i++) {
        EXPECT_CMD(seq[i]);
        cc(seq[i], 0, NULL, 0);
    }
    EXPECT_PAGE(k_bonds[0]);
    cs(0x0405, 0);
    EXPECT_CMD(0x0C1A);
    cc(0x0C1A, 0, NULL, 0);
    CHECK(g_h.state == BT_HOST_READY && !tx() && g_h.ini == (BT_INI(BT_INI_PAGE, 0) | BT_INI_SENT), "paging the newest bond");
}

static void conn_complete(const uint8_t a[6], uint8_t status, uint16_t handle) {
    uint8_t c[11] = { status };
    wr16(c + 1, handle);
    memcpy(c + 3, a, 6);
    c[9] = 0x01;
    evt(0x03, c, 11);
}

static void conn_request(const uint8_t a[6]) {
    uint8_t p[10];
    memcpy(p, a, 6);
    p[6] = 0x28; p[7] = 0x04; p[8] = 0x5A;
    p[9] = 0x01;
    evt(0x04, p, 10);
}

// The paged phone answered: authentication with its stored key, then encryption.
static void rc_secure(unsigned bond) {
    EXPECT_CMD(0x0411);
    cs(0x0411, 0);
    uint8_t p[6];
    memcpy(p, k_bonds[bond], 6);
    evt(0x17, p, 6);
    EXPECT_CMD(0x040B);
    CHECK(g_out[9] == 0x40 + bond, "the bond's own key");
    cc(0x040B, 0, p, 6);
    uint8_t ac[3] = { 0 };
    wr16(ac + 1, HANDLE);
    evt(0x06, ac, 3);
    EXPECT_CMD(0x0413);
    cs(0x0413, 0);
    encrypt(16);
}

static void l2_reply(uint8_t code, uint8_t ident, const uint8_t *d, uint16_t n) {
    uint8_t s[40] = { code, ident };
    wr16(s + 2, n);
    memcpy(s + 4, d, n);
    phone_pdu(1, s, (uint16_t)(4u + n), 1021);
}

// Our Connection Request for AVDTP: returns our CID, its ident in *ident.
static uint16_t our_conn_req(uint8_t *ident) {
    CHECK(host_pdu() && g_pdu_cid == 1 && g_pdu[0] == 0x02 && rd16(g_pdu + 4) == BT_PSM_AVDTP, "our AVDTP Connection Request");
    *ident = g_pdu[1];
    return rd16(g_pdu + 6);
}

static void conn_rsp(uint8_t ident, uint16_t pcid, uint16_t lcid, uint16_t result) {
    uint8_t r[8];
    wr16(r, pcid);
    wr16(r + 2, lcid);
    wr16(r + 4, result);
    wr16(r + 6, 0);
    l2_reply(0x03, ident, r, 8);
}

// The phone accepts our channel, then configuration both ways. Returns our CID.
static uint16_t phone_accepts(uint16_t pcid, uint16_t want_mtu) {
    uint8_t ident;
    uint16_t lcid = our_conn_req(&ident);
    conn_rsp(ident, pcid, lcid, 1);
    CHECK(!tx(), "pending: nothing from us");
    conn_rsp(ident, pcid, lcid, 0);
    CHECK(host_pdu() && g_pdu[0] == 0x04 && rd16(g_pdu + 4) == pcid && rd16(g_pdu + 10) == want_mtu, "our configuration (MTU %u)",
          rd16(g_pdu + 10));
    uint8_t our_ident = g_pdu[1];
    uint8_t d[8];
    wr16(d, lcid);
    wr16(d + 2, 0);
    d[4] = 0x01; d[5] = 2; wr16(d + 6, 895);
    sigcmd(0x04, d, 8);
    CHECK(host_pdu() && g_pdu[0] == 0x05 && rd16(g_pdu + 4) == pcid && rd16(g_pdu + 8) == 0, "phone's configuration accepted");
    uint8_t r[6];
    wr16(r, lcid);
    wr16(r + 2, 0);
    wr16(r + 4, 0);
    l2_reply(0x05, our_ident, r, 6);
    return lcid;
}

// Our AVDTP command on the signalling channel: label = phase.
static void expect_av_cmd(uint8_t label, uint8_t sig, int line) {
    bool got = host_pdu();
    CHECK(got && g_pdu_cid == 0x0070 && g_pdu[0] == (uint8_t)(label << 4) && g_pdu[1] == sig,
          "line %d: our AVDTP command %u label %u (got 0x%02X 0x%02X)", line, sig, label, got ? g_pdu[0] : 0, got ? g_pdu[1] : 0);
}
#define EXPECT_AV(label, sig) expect_av_cmd(label, sig, __LINE__)

static void phone_av_rsp(uint16_t lcid, uint8_t label, uint8_t sig, uint8_t msg, const uint8_t *d, uint16_t n) {
    uint8_t p[64] = { (uint8_t)(label << 4 | msg), sig };
    memcpy(p + 2, d, n);
    phone_pdu(lcid, p, (uint16_t)(2u + n), 1021);
}

// Endpoints: 1 in use, 2 a source (AAC, as Get Capabilities shows), 4 a sink, 6 an SBC source.
static const uint8_t k_seps[8] = { 1 << 2 | 2, 0x00, 2 << 2, 0x00, 4 << 2, 0x08, 6 << 2, 0x00 };
static const uint8_t k_aac[10] = { 0x01, 0, 0x07, 6, 0x00, 0x02, 0x80, 0x01, 0x8C, 0x84 };
static const uint8_t k_phone_sbc[10] = { 0x01, 0, 0x07, 6, 0x00, 0x00, 0xFF, 0xFF, 2, 250 };

// From a paged phone's answer to the signalling channel open and our Discover out. Returns our CID.
static uint16_t rc_to_discover(unsigned bond) {
    conn_complete(k_bonds[bond], 0, HANDLE);
    CHECK(g_h.connected && BT_INI_PH(g_h.ini) == BT_INI_AUTH, "paged phone connected: ours to drive");
    rc_secure(bond);
    uint16_t sig = phone_accepts(0x0070, BT_L2_MTU_SIG);
    CHECK(g_h.av.sig, "signalling channel open");
    EXPECT_AV(BT_INI_DISCOVER, 0x01);
    return sig;
}

#ifdef DSPI_BT_AAC
// Initiator: AAC preferred, SBC as the fallback; the setting off leaves the SBC search alone.
static const uint8_t k_aac_caps[12] = { 0x01, 0, 0x07, 8, 0x00, 0x02, 0xC0, 0x01, 0x8C, 0x83, 0xE8, 0x00 };
static void rc_aac_tests(const BtHostOps *ops0) {
    BtHostOps ops = *ops0;
#ifdef DSPI_BT_APTX
    ops.aptx_off = true;   // the AAC build's cases; rc_aptx_tests() covers the aptX HD pass
#endif
    static const uint8_t seps[4] = { 3 << 2, 0x00, 5 << 2, 0x00 };   // 3 an SBC source, 5 an AAC one
    static const uint8_t want_aac[14] = { 5 << 2, 2 << 2, 0x01, 0, 0x07, 8, 0x00, 0x02, 0x80, 0x01, 0x04, 0x83, 0xE8, 0x00 };
    static const uint8_t want_sbc[12] = { 3 << 2, 1 << 2, 0x01, 0, 0x07, 6, 0x00, 0x00, 0x21, 0x15, 2, 53 };
    for (int c = 0; c < 3; c++) {   // 0 AAC taken, 1 AAC refused (SBC found on the way), 2 the setting off
        ops.aac_off = c == 2;
        rc_ready(&ops);
        uint16_t sig = rc_to_discover(0);
        phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, seps, 4);
        EXPECT_AV(BT_INI_CAPS, 0x02);
        CHECK(g_pdu[2] == 3 << 2, "AAC initiator %d: SEID 3 asked first", c);
        phone_av_rsp(sig, BT_INI_CAPS, 0x02, 2, k_phone_sbc, 10);
        if (c < 2) {
            EXPECT_AV(BT_INI_CAPS, 0x02);
            CHECK(g_pdu[2] == 5 << 2, "AAC initiator %d: SBC kept in hand, SEID 5 asked without a new Discover", c);
            phone_av_rsp(sig, BT_INI_CAPS, 0x02, 2, k_aac_caps, 12);
            EXPECT_AV(BT_INI_SETCONF, 0x03);
            CHECK(g_pdu_n == 16 && !memcmp(g_pdu + 2, want_aac, 14) && g_h.av.codec == BT_CODEC_AAC,
                  "AAC initiator %d: Set Configuration MPEG-2 LC 44.1 kHz stereo VBR 256 kbit/s", c);
            if (c == 0) {
                phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 2, NULL, 0);
                EXPECT_AV(BT_INI_OPEN, 0x06);
                CHECK(g_pdu[2] == 5 << 2 && g_h.av.codec == BT_CODEC_AAC && g_h.av.latm.sfi == 4, "AAC initiator: open SEID 5");
                disconnect();
                continue;
            }
            uint8_t er[2] = { 0x07, 0x29 };
            phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 3, er, 2);
        }
        EXPECT_AV(BT_INI_SETCONF, 0x03);
        CHECK(g_pdu_n == 14 && !memcmp(g_pdu + 2, want_sbc, 12) && g_h.av.codec == BT_CODEC_SBC,
              "AAC initiator %d: SBC Set Configuration of SEID 3", c);
        phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 2, NULL, 0);
        EXPECT_AV(BT_INI_OPEN, 0x06);
        CHECK(g_pdu[2] == 3 << 2 && g_h.av.sbc[0] == 0x21, "AAC initiator %d: open SEID 3 on SBC", c);
        disconnect();
    }
    // AAC first and refused before any SBC source was seen: the SBC search starts over from a Discover.
    ops.aac_off = false;
    static const uint8_t seps2[4] = { 2 << 2, 0x00, 6 << 2, 0x00 };
    rc_ready(&ops);
    uint16_t sig = rc_to_discover(0);
    phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, seps2, 4);
    EXPECT_AV(BT_INI_CAPS, 0x02);
    phone_av_rsp(sig, BT_INI_CAPS, 0x02, 2, k_aac_caps, 12);
    EXPECT_AV(BT_INI_SETCONF, 0x03);
    uint8_t er[2] = { 0x07, 0x29 };
    phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 3, er, 2);
    EXPECT_AV(BT_INI_DISCOVER, 0x01);
    phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, seps2, 4);
    EXPECT_AV(BT_INI_CAPS, 0x02);
    phone_av_rsp(sig, BT_INI_CAPS, 0x02, 2, k_aac_caps, 12);
    EXPECT_AV(BT_INI_DISCOVER, 0x01);
    phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, seps2, 4);
    EXPECT_AV(BT_INI_CAPS, 0x02);
    CHECK(g_pdu[2] == 6 << 2, "AAC refused first: SBC search reaches SEID 6");
    phone_av_rsp(sig, BT_INI_CAPS, 0x02, 2, k_phone_sbc, 10);
    EXPECT_AV(BT_INI_SETCONF, 0x03);
    CHECK(g_pdu[2] == 6 << 2 && g_pdu[3] == 1 << 2 && g_h.av.codec == BT_CODEC_SBC, "AAC refused first: SBC on SEID 6");
    disconnect();
}
#endif

#ifdef DSPI_BT_APTX
// Initiator with aptX HD: one Capabilities round over every source, then aptX HD, else the AAC source seen, else SBC.
static void rc_aptx_tests(const BtHostOps *ops0) {
    BtHostOps ops = *ops0;
    static const uint8_t seps[6] = { 3 << 2, 0x00, 5 << 2, 0x00, 7 << 2, 0x00 };   // SBC, AAC, aptX HD sources
    static const uint8_t k_ax[17] = { 0x01, 0, 0x07, 13, 0x00, 0xFF, 0xD7, 0, 0, 0, 0x24, 0x00, 0x32, 0, 0, 0, 0 };
    static const uint8_t want_ax[19] = { 7 << 2, 3 << 2, 0x01, 0, 0x07, 13, 0x00, 0xFF, 0xD7, 0, 0, 0, 0x24, 0x00, 0x22, 0, 0, 0, 0 };
    static const uint8_t want_aac[6] = { 5 << 2, 2 << 2, 0x01, 0, 0x07, 8 };
    static const uint8_t want_sbc[4] = { 3 << 2, 1 << 2, 0x01, 0 };
    // 0 aptX HD taken, 1 aptX HD refused (AAC taken), 2 aptX HD off, 3 both off, 4 aptX HD refused with AAC off.
    for (int c = 0; c < 5; c++) {
        ops.aptx_off = c == 2 || c == 3;
        ops.aac_off = c == 3 || c == 4;
        rc_ready(&ops);
        uint16_t sig = rc_to_discover(0);
        phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, seps, 6);
        if (!ops.aptx_off) {
            static const uint8_t *answer[3] = { k_phone_sbc, k_aac_caps, k_ax };
            static const uint16_t len[3] = { 10, 12, 17 };
            for (int s = 0; s < 3; s++) {
                EXPECT_AV(BT_INI_CAPS, 0x02);
                CHECK(g_pdu[2] == (3 + 2 * s) << 2, "aptX initiator %d: SEID %d asked in the first round", c, 3 + 2 * s);
                phone_av_rsp(sig, BT_INI_CAPS, 0x02, 2, answer[s], len[s]);
            }
            EXPECT_AV(BT_INI_SETCONF, 0x03);
            CHECK(g_pdu_n == 2u + 19u && !memcmp(g_pdu + 2, want_ax, 19) && g_h.av.codec == BT_CODEC_APTX_HD,
                  "aptX initiator %d: Set Configuration aptX HD 44.1 kHz stereo on SEID 7", c);
            if (c == 0) {
                phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 2, NULL, 0);
                EXPECT_AV(BT_INI_OPEN, 0x06);
                CHECK(g_pdu[2] == 7 << 2 && g_h.av.codec == BT_CODEC_APTX_HD && g_h.av.aptx == 0x22, "aptX initiator: open SEID 7");
                disconnect();
                continue;
            }
            uint8_t er[2] = { 0x07, 0x29 };
            phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 3, er, 2);
            EXPECT_AV(BT_INI_SETCONF, 0x03);
            if (c == 1) {
                CHECK(!memcmp(g_pdu + 2, want_aac, 6) && g_h.av.codec == BT_CODEC_AAC,
                      "aptX initiator 1: refused, the AAC source seen in the same round configured, no new Discover");
            } else {
                CHECK(!memcmp(g_pdu + 2, want_sbc, 4) && g_h.av.codec == BT_CODEC_SBC,
                      "aptX initiator 4: refused with AAC off, the SBC source seen configured");
            }
            disconnect();
            continue;
        }
        EXPECT_AV(BT_INI_CAPS, 0x02);   // aptX HD off: exactly the AAC build's initiator
        CHECK(g_pdu[2] == 3 << 2, "aptX initiator %d: setting off, SEID 3 asked first as without aptX", c);
        disconnect();
    }
    // Plain aptX: kept from the same round, below aptX HD and above AAC. 0 both offered (aptX HD taken), 1 plain
    // aptX taken, 2 plain aptX refused (the AAC source seen configured).
    static const uint8_t seps4[8] = { 3 << 2, 0x00, 5 << 2, 0x00, 7 << 2, 0x00, 9 << 2, 0x00 };
    static const uint8_t k_lo[13] = { 0x01, 0, 0x07, 9, 0x00, 0xFF, 0x4F, 0, 0, 0, 0x01, 0x00, 0x32 };
    static const uint8_t want_lo[15] = { 7 << 2, 4 << 2, 0x01, 0, 0x07, 9, 0x00, 0xFF, 0x4F, 0, 0, 0, 0x01, 0x00, 0x22 };
    for (int c = 0; c < 3; c++) {
        ops.aptx_off = ops.aac_off = false;
        rc_ready(&ops);
        uint16_t sig = rc_to_discover(0);
        int n = c ? 3 : 4;
        phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, seps4, (uint16_t)(2 * n));
        static const uint8_t *answer[4] = { k_phone_sbc, k_aac_caps, k_lo, k_ax };
        static const uint16_t len[4] = { 10, 12, 13, 17 };
        for (int s = 0; s < n; s++) {
            EXPECT_AV(BT_INI_CAPS, 0x02);
            CHECK(g_pdu[2] == (3 + 2 * s) << 2, "aptX plain initiator %d: SEID %d asked in the first round", c, 3 + 2 * s);
            phone_av_rsp(sig, BT_INI_CAPS, 0x02, 2, answer[s], len[s]);
        }
        EXPECT_AV(BT_INI_SETCONF, 0x03);
        if (c == 0) {
            uint8_t w[19];
            memcpy(w, want_ax, 19);
            w[0] = 9 << 2;
            CHECK(g_pdu_n == 2u + 19u && !memcmp(g_pdu + 2, w, 19) && g_h.av.codec == BT_CODEC_APTX_HD,
                  "aptX plain initiator 0: a source with both: aptX HD on SEID 9");
            disconnect();
            continue;
        }
        CHECK(g_pdu_n == 2u + 15u && !memcmp(g_pdu + 2, want_lo, 15) && g_h.av.codec == BT_CODEC_APTX,
              "aptX plain initiator %d: Set Configuration aptX 44.1 kHz stereo on SEID 7, our SEID 4", c);
        if (c == 1) {
            phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 2, NULL, 0);
            EXPECT_AV(BT_INI_OPEN, 0x06);
            CHECK(g_pdu[2] == 7 << 2 && g_h.av.codec == BT_CODEC_APTX && g_h.av.aptx == 0x22, "aptX plain initiator: open SEID 7");
        } else {
            uint8_t er[2] = { 0x07, 0x29 };
            phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 3, er, 2);
            EXPECT_AV(BT_INI_SETCONF, 0x03);
            CHECK(!memcmp(g_pdu + 2, want_aac, 6) && g_h.av.codec == BT_CODEC_AAC,
                  "aptX plain initiator 2: refused, the AAC source seen in the same round configured");
        }
        disconnect();
    }
}
#endif

#ifdef WL_SHARE_WIFI_STREAMS
// The Wi-Fi stream hold (wl_share.h): Write_Scan_Enable goes to 0 and a page round stops, none starting
// while held. The wanted scan and the link stay (bt_audio.c drops the link: classic_drop_tests()).
static void scan_hold_tests(void) {
    BtHostOps plain = { bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, NULL, NULL, NULL, NULL AAC_OPS };
    bt_host_init(&g_h, &plain, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    config_script();
    connect(k_phone);
    bt_host_scan_hold(&g_h, true);
    EXPECT_CMD(0x0C1A);
    CHECK(g_out[3] == 0 && g_h.connected && (g_h.scan & 3u) == 3u, "held: scan 0 written, the link kept, scan 3 still wanted");
    cc(0x0C1A, 0, NULL, 0);
    bt_host_set_scan(&g_h, BT_SCAN_INQUIRY | BT_SCAN_PAGE);   // reach_sync() with nothing changed
    CHECK(!tx() && bt_host_scan_held(&g_h), "the same wanted scan under the hold: nothing sent, still held");
    bt_host_scan_hold(&g_h, false);
    EXPECT_CMD(0x0C1A);
    CHECK(g_out[3] == 3 && g_h.connected, "hold over: scan 3 written, the link kept");
    cc(0x0C1A, 0, NULL, 0);
    CHECK(!tx(), "nothing more");

    BtHostOps ops = { rc_bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, rc_bond_at, NULL, NULL, NULL AAC_OPS };
    rc_ready(&ops);
    bt_host_scan_hold(&g_h, true);
    EXPECT_CMD(0x0408);
    CHECK(!memcmp(g_out + 3, k_bonds[0], 6) && BT_INI_PH(g_h.ini) == BT_INI_CANCEL, "held during a round: the page cancelled");
    cc(0x0408, 0, k_bonds[0], 6);
    EXPECT_CMD(0x0C1A);
    CHECK(g_out[3] == 0, "then scan 0");
    cc(0x0C1A, 0, NULL, 0);
    conn_complete(k_bonds[0], 0x02, 0);
    CHECK(!tx() && g_h.ini == 0 && g_h.retry == 0, "round over under the hold: no next page, no retry");
    bt_host_scan_hold(&g_h, true);
    CHECK(!tx() && g_h.ini == 0, "held again: nothing");
    bt_host_scan_hold(&g_h, false);
    EXPECT_CMD(0x0C1A);
    CHECK(g_out[3] == 3 && g_h.ini == 0, "hold over with no link: scan 3 written, no new round");
    cc(0x0C1A, 0, NULL, 0);
    CHECK(!tx(), "nothing more");

    // A retry waiting when the hold comes is dropped: the tick pages nobody.
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0x04, 0);
    EXPECT_PAGE(k_bonds[1]);
    cs(0x0405, 0);
    conn_complete(k_bonds[1], 0x04, 0);
    EXPECT_PAGE(k_bonds[2]);
    cs(0x0405, 0);
    conn_complete(k_bonds[2], 0x04, 0);
    CHECK(!tx() && BT_INI_PH(g_h.ini) == BT_INI_WAIT && (g_h.retry & BT_RETRY_ON), "round over, retry waiting");
    bt_host_scan_hold(&g_h, true);
    EXPECT_CMD(0x0C1A);
    cc(0x0C1A, 0, NULL, 0);
    g_now += BT_RETRY_TIMEOUT_US * 2u;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx() && g_h.ini == 0 && g_h.retry == 0, "held: the retry is gone, no page at its time");

    // A wanted change under the hold starts no round; the written scan stays 0.
    bt_host_set_scan(&g_h, BT_SCAN_INQUIRY);
    CHECK(!tx() && (g_h.scan & 3u) == BT_SCAN_INQUIRY && bt_host_scan_held(&g_h), "unreachable under the hold: 0 already written");
    bt_host_set_scan(&g_h, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    CHECK(!tx() && g_h.ini == 0 && bt_host_scan_held(&g_h), "reachable again under the hold: no round, no scan write");
    bt_host_scan_hold(&g_h, false);
    EXPECT_CMD(0x0C1A);
    CHECK(g_out[3] == 3 && g_h.ini == 0, "hold over: scan 3, still no round (the board never pages for the hold)");
    cc(0x0C1A, 0, NULL, 0);
    bt_host_init(&g_h, &ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    CHECK(!bt_host_scan_held(&g_h), "a controller restart clears the hold (bt_audio.c's gate sets it again)");
    bt_host_scan_hold(&g_h, true);   // set again during the script, as reach_sync() does
    static const uint16_t seq[] = { SCRIPT_OPS };
    for (unsigned i = 0; i < sizeof seq / sizeof seq[0]; i++) {
        EXPECT_CMD(seq[i]);
        cc(seq[i], 0, NULL, 0);
    }
    EXPECT_CMD(0x0C1A);
    CHECK(g_out[3] == 0 && g_h.state == BT_HOST_READY && g_h.ini == 0, "ready under the hold: scan 0, no round");
    cc(0x0C1A, 0, NULL, 0);
    CHECK(!tx(), "nothing more");
}

// bt_audio.c reach_sync() under the hold: wl_share_bt_drop() decides, bt_host_disconnect() sends.
static void drop_pass(WlHold *w) {
    if (wl_share_bt_drop(w, g_h.connected, g_h.av.state == BT_AV_STREAMING, g_h.disc_sent, g_now)) bt_host_disconnect(&g_h);
}

static void classic_drop_tests(void) {
    BtHostOps plain = { bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, NULL, NULL, NULL, NULL AAC_OPS };
    WlHold w = { 0 };
    bt_host_init(&g_h, &plain, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    config_script();
    connect(k_phone);
    g_now = 1000000u;
    drop_pass(&w);
    CHECK(!tx() && g_h.connected, "no hold: the link stays");
    wl_share_hold_pass(&w, true, true, g_now);
    bt_host_scan_hold(&g_h, true);
    drop_pass(&w);
    EXPECT_CMD(0x0406);
    CHECK(rd16(g_out + 3) == HANDLE && g_out[5] == 0x13 && g_h.disc_sent, "held: Disconnect, remote user terminated");
    cs(0x0406, 0x0C);   // refused: the next is due one to two seconds on, never at once
    CHECK(!g_h.disc_sent && g_h.connected, "a failed Disconnect leaves the link up");
    EXPECT_CMD(0x0C1A);
    cc(0x0C1A, 0, NULL, 0);
    for (int i = 0; i < 50; i++) {
        g_now += 10000u;
        drop_pass(&w);
    }
    CHECK(!tx(), "no retry within the same tick window");
    g_now += 2u << 20;
    wl_share_hold_pass(&w, true, true, g_now);
    drop_pass(&w);
    EXPECT_CMD(0x0406);
    CHECK(g_out[5] == 0x13, "retried after WL_SHARE_DROP_TICKS");
    cs(0x0406, 0);
    drop_pass(&w);
    CHECK(!tx(), "one out: nothing more");
    uint8_t d[4] = { 0 };
    wr16(d + 1, HANDLE);
    d[3] = 0x16;   // local host terminated, as the controller reports our own Disconnect
    evt(0x05, d, 4);
    CHECK(!g_h.connected && g_h.ini == 0 && !tx(), "down: no page back, no scan write (still held)");
    drop_pass(&w);

    // A phone getting in under the hold (a scan 0 not yet written): dropped once it is up, whatever the gap.
    connect(k_phone);
    drop_pass(&w);
    EXPECT_CMD(0x0406);
    CHECK(g_out[5] == 0x13, "a link up under the hold goes too");
    cs(0x0406, 0);
    evt(0x05, d, 4);

    // A playing A2DP stream keeps its link (AirPlay is refused while it plays).
    connect(k_phone);
    g_h.av.state = BT_AV_STREAMING;
    g_now += 3u << 20;
    drop_pass(&w);
    CHECK(!tx() && g_h.connected, "streaming: kept");
    g_h.av.state = BT_AV_OPEN;
    drop_pass(&w);
    EXPECT_CMD(0x0406);
    CHECK(g_out[5] == 0x13, "the stream suspended under the hold: dropped");
    cs(0x0406, 0);
    evt(0x05, d, 4);

    // The hold over: a link stays, and BLE never sees any of it (another handle, bt_le_test.c).
    g_now += WL_SHARE_HOLD_US;
    wl_share_hold_pass(&w, false, true, g_now);
    bt_host_scan_hold(&g_h, false);
    EXPECT_CMD(0x0C1A);
    CHECK(g_out[3] == 3, "hold over: scan 3 written");
    cc(0x0C1A, 0, NULL, 0);
    connect(k_phone);
    drop_pass(&w);
    CHECK(!tx() && g_h.connected && !w.dropped, "no hold: the phone's own reconnect stays");
    disconnect();
}
#endif

static void reconnect_tests(void) {
    BtHostOps ops = { rc_bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, rc_bond_at, NULL, NULL, NULL AAC_OPS };
    uint16_t conns0, sig;

    // 1. The newest bond answers: through Open and the media channel; the phone then starts.
    rc_ready(&ops);
    conns0 = g_h.n[BT_N_CONNS];
    sig = rc_to_discover(0);
    CHECK(g_h.n[BT_N_CONNS] == conns0 + 1u, "one connection counted");
    phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, k_seps, 8);
    EXPECT_AV(BT_INI_CAPS, 0x02);
    CHECK(g_pdu[2] == 2 << 2, "capabilities of the first free source, SEID 2");
    phone_av_rsp(sig, BT_INI_CAPS, 0x02, 2, k_aac, 10);
#ifdef DSPI_BT_AAC
    EXPECT_AV(BT_INI_CAPS, 0x02);   // a malformed AAC element: the next listed source, no second Discover
#else
    EXPECT_AV(BT_INI_DISCOVER, 0x01);   // not SBC: discover again for the next
    phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, k_seps, 8);
    EXPECT_AV(BT_INI_CAPS, 0x02);
#endif
    CHECK(g_pdu[2] == 6 << 2, "then SEID 6 (the sink at 4 skipped)");
    phone_av_rsp(sig, 3, 0x02, 2, k_phone_sbc, 10);   // a stale label: ignored
    CHECK(!tx(), "an answer with another label is not ours");
    phone_av_rsp(sig, BT_INI_CAPS, 0x02, 2, k_phone_sbc, 10);
    EXPECT_AV(BT_INI_SETCONF, 0x03);
    static const uint8_t want_cfg[12] = { 6 << 2, 1 << 2, 0x01, 0, 0x07, 6, 0x00, 0x00, 0x21, 0x15, 2, 53 };
    CHECK(g_pdu_n == 14 && !memcmp(g_pdu + 2, want_cfg, 12) && g_h.av.state == BT_AV_CONFIGURED,
          "Set Configuration: 44.1 kHz joint stereo, 16 blocks, 8 subbands, loudness, bitpool 2..53");
    phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 2, NULL, 0);
    EXPECT_AV(BT_INI_OPEN, 0x06);
    CHECK(g_pdu[2] == 6 << 2, "Open the phone's endpoint");
    phone_av_rsp(sig, BT_INI_OPEN, 0x06, 2, NULL, 0);
    CHECK(g_h.av.state == BT_AV_OPEN, "open");
    uint16_t med = phone_accepts(0x0071, BT_L2_MTU_MEDIA);
    CHECK(g_h.av.media && g_h.ini == 0 && !tx(), "media channel open, procedure done, nothing more");
    uint16_t starts0 = g_h.ms.starts;
    uint8_t seid[1] = { 1 << 2 };
    CHECK(av(sig, 0x07, seid, 1) == 2 && g_h.av.state == BT_AV_STREAMING && g_h.ms.starts == starts0 + 1u,
          "the phone starts: one stream start counted");
    uint32_t pk0 = g_h.ms.packets;
    g_now += 20000u;
    media_packet(med, 7, 679);
    CHECK(g_h.ms.packets == pk0 + 1u, "media flows");
    // 9. A link that was up going down is never paged again.
    disconnect();
    CHECK(!tx() && g_h.ini == 0, "no page after a disconnect");

    // 2. Page timeouts: each bond once, newest first, then the round ends.
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0x04, 0);
    CHECK(g_h.err == BT_HE_PAGE && g_h.err_status == 0x04 && g_h.err_op == 0x0405, "page timeout noted");
    EXPECT_PAGE(k_bonds[1]);
    cs(0x0405, 0x0C);   // refused outright: on to the next
    EXPECT_PAGE(k_bonds[2]);
    cs(0x0405, 0);
    conn_complete(k_bonds[2], 0x04, 0);
    CHECK(!tx() && g_h.ini == BT_INI(BT_INI_WAIT, 0) && g_h.retry == (BT_RETRY_ON | BT_RETRY_QUIET) && !g_h.connected,
          "round over after the last bond; the newest, timed out, waits for its retry");
    // A controller restart brings the host back to ready: one more round.
    rc_ready(&ops);

    // 3. Unreachable: the page cancelled ahead of the scan write; reachable again starts a fresh round.
    bt_host_set_scan(&g_h, BT_SCAN_INQUIRY);
    EXPECT_CMD(0x0408);
    CHECK(!memcmp(g_out + 3, k_bonds[0], 6) && BT_INI_PH(g_h.ini) == BT_INI_CANCEL, "Create_Connection_Cancel");
    cc(0x0408, 0, k_bonds[0], 6);
    EXPECT_CMD(0x0C1A);
    cc(0x0C1A, 0, NULL, 0);
    conn_complete(k_bonds[0], 0x02, 0);
    CHECK(!tx() && g_h.ini == 0, "cancelled: no next page");
    bt_host_set_scan(&g_h, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    EXPECT_PAGE(k_bonds[0]);
    cs(0x0405, 0);
    EXPECT_CMD(0x0C1A);
    cc(0x0C1A, 0, NULL, 0);
    // The race: the page completes after the cancel went out. It is dropped, not adopted.
    bt_host_set_scan(&g_h, 0);
    EXPECT_CMD(0x0408);
    cc(0x0408, 0x0B, k_bonds[0], 6);   // already connected
    EXPECT_CMD(0x0C1A);
    cc(0x0C1A, 0, NULL, 0);
    conn_complete(k_bonds[0], 0, 0x0C);
    EXPECT_CMD(0x0406);
    CHECK(rd16(g_out + 3) == 0x0C && !g_h.connected && g_h.ini == 0, "late success past a cancel: disconnected");
    cs(0x0406, 0);
    CHECK(!tx(), "nothing more");

    // 4. A phone calling in during a page wins: cancel, then accept; the late page completion is dropped.
    bt_host_set_scan(&g_h, BT_SCAN_PAGE);
    EXPECT_PAGE(k_bonds[0]);
    cs(0x0405, 0);
    EXPECT_CMD(0x0C1A);
    cc(0x0C1A, 0, NULL, 0);
    conn_request(k_other);
    EXPECT_CMD(0x0408);
    cc(0x0408, 0, k_bonds[0], 6);
    EXPECT_CMD(0x0409);
    cs(0x0409, 0);
    conn_complete(k_bonds[0], 0, 0x0C);
    EXPECT_CMD(0x0406);
    CHECK(rd16(g_out + 3) == 0x0C && !g_h.connected, "the page that completed anyway is dropped");
    cs(0x0406, 0);
    conn_complete(k_other, 0, HANDLE);
    CHECK(g_h.connected && !memcmp(g_h.peer, k_other, 6) && g_h.ini == 0 && !tx(),
          "the calling phone connected, as acceptor (nothing initiated)");
    disconnect();
    CHECK(!tx(), "and no page after it goes");
    // The paged phone itself calls in: its link is kept whichever completes.
    bt_host_set_scan(&g_h, 0);
    EXPECT_CMD(0x0C1A);
    cc(0x0C1A, 0, NULL, 0);
    bt_host_set_scan(&g_h, BT_SCAN_PAGE);
    EXPECT_PAGE(k_bonds[0]);
    cs(0x0405, 0);
    EXPECT_CMD(0x0C1A);
    cc(0x0C1A, 0, NULL, 0);
    conn_request(k_bonds[0]);
    EXPECT_CMD(0x0408);
    cc(0x0408, 0, k_bonds[0], 6);
    EXPECT_CMD(0x0409);
    cs(0x0409, 0);
    conn_complete(k_bonds[0], 0, HANDLE);
    CHECK(g_h.connected && g_h.ini == 0 && !tx(), "same phone: link kept, the phone drives");
    conn_complete(k_bonds[0], 0x0B, 0);
    CHECK(g_h.connected && !tx(), "the other attempt failing changes nothing");
    disconnect();

    // 5. The paged phone forgot us: no pairing from a page, off the link, then the next bond.
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0, HANDLE);
    EXPECT_CMD(0x0411);
    cs(0x0411, 0);
    uint8_t p[7];
    memcpy(p, k_bonds[0], 6);
    evt(0x31, p, 6);   // the phone wants to pair
    EXPECT_CMD(0x0434);
    CHECK(!memcmp(g_out + 3, k_bonds[0], 6) && g_out[9] == 0x18, "IO capability negative reply: pairing not allowed");
    cc(0x0434, 0, p, 6);
    uint8_t ac[3] = { 0x06 };   // PIN or key missing
    wr16(ac + 1, HANDLE);
    evt(0x06, ac, 3);
    EXPECT_CMD(0x0406);
    CHECK(g_out[5] == 0x05 && BT_INI_PH(g_h.ini) == BT_INI_NEXT, "authentication failed: disconnect");
    cs(0x0406, 0);
    CHECK(!tx(), "no page while the link is up");
    disconnect();
    EXPECT_PAGE(k_bonds[1]);
    cs(0x0405, 0);
    conn_complete(k_bonds[1], 0x04, 0);
    EXPECT_PAGE(k_bonds[2]);
    cs(0x0405, 0);
    conn_complete(k_bonds[2], 0x04, 0);
    CHECK(!tx() && g_h.ini == 0, "round over");

    // 6. L2CAP: pending then refused. The link stays for the phone to drive.
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0, HANDLE);
    rc_secure(0);
    uint8_t ident;
    uint16_t lcid = our_conn_req(&ident);
    conn_rsp(ident, 0, lcid, 1);
    CHECK(!tx() && g_h.ini == (BT_INI(BT_INI_L2SIG, 0) | BT_INI_SENT), "pending: waiting");
    uint16_t rej0 = g_h.n[BT_N_L2_REJECTS];
    conn_rsp(ident, 0, lcid, 4);
    CHECK(!tx() && g_h.ini == 0 && g_h.connected && g_h.ch[0].state == BT_CH_FREE && g_h.n[BT_N_L2_REJECTS] == rej0 + 1u &&
              g_h.err == BT_HE_L2CAP, "refused: procedure over, link up");
    // The phone then opens AVDTP itself: plain acceptor.
    uint16_t asig = open_chan(BT_PSM_AVDTP, 0x0090, 672);
    CHECK(asig && g_h.av.sig && g_h.ini == 0, "phone opens signalling itself");
    disconnect();

    // L2CAP collision: the phone's own Connection Request while ours waits. Ours is abandoned; its late
    // success is disconnected.
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0, HANDLE);
    rc_secure(0);
    lcid = our_conn_req(&ident);
    asig = open_chan(BT_PSM_AVDTP, 0x0090, 672);
    CHECK(asig && asig != lcid && g_h.av.sig && g_h.ini == 0, "the phone's channel signals");
    conn_rsp(ident, 0x0091, lcid, 0);
    CHECK(host_pdu() && g_pdu[0] == 0x06 && rd16(g_pdu + 4) == 0x0091 && rd16(g_pdu + 6) == lcid,
          "our late channel: Disconnect Request");
    CHECK(!tx(), "nothing more");
    disconnect();

    // 7. AVDTP collision: the phone discovers while our Discover is out. We stay acceptor.
    rc_ready(&ops);
    sig = rc_to_discover(0);
    CHECK(av(sig, 0x01, NULL, 0) == 2 && g_h.ini == 0, "phone's Discover answered, our procedure stopped");
    phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, k_seps, 8);
    CHECK(!tx(), "our late Discover answer: ignored");
    uint8_t cfg[12] = { 1 << 2, 2 << 2, 0x01, 0, 0x07, 6, 0, 0, 0x21, 0x15, 2, 53 };
    CHECK(av(sig, 0x03, cfg, 12) == 2 && g_h.av.state == BT_AV_CONFIGURED, "phone configures as before");
    CHECK(av(sig, 0x06, seid, 1) == 2 && g_h.av.state == BT_AV_OPEN && !tx(), "and opens");
    disconnect();
    // Past our Set Configuration the phone's own is refused (in use) and ours goes on.
    rc_ready(&ops);
    sig = rc_to_discover(0);
    phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, k_seps + 6, 2);
    EXPECT_AV(BT_INI_CAPS, 0x02);
    phone_av_rsp(sig, BT_INI_CAPS, 0x02, 2, k_phone_sbc, 10);
    EXPECT_AV(BT_INI_SETCONF, 0x03);
    CHECK(av(sig, 0x03, cfg, 12) == 3 && g_pdu[3] == 0x13 && BT_INI_PH(g_h.ini) == BT_INI_SETCONF,
          "phone's Set Configuration in use; ours stands");
    phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 2, NULL, 0);
    EXPECT_AV(BT_INI_OPEN, 0x06);
    disconnect();

    // 8. The phone rejects our Set Configuration; one with no SBC source at all.
    rc_ready(&ops);
    sig = rc_to_discover(0);
    phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, k_seps + 6, 2);
    EXPECT_AV(BT_INI_CAPS, 0x02);
    phone_av_rsp(sig, BT_INI_CAPS, 0x02, 2, k_phone_sbc, 10);
    EXPECT_AV(BT_INI_SETCONF, 0x03);
    uint8_t e[2] = { 0x07, 0x29 };
    phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 3, e, 2);
    CHECK(!tx() && g_h.ini == 0 && g_h.av.state == BT_AV_IDLE && g_h.connected && g_h.av.sig && g_h.err == BT_HE_AVDTP,
          "rejected: idle, link and channel up, nothing more");
    disconnect();
    rc_ready(&ops);
    sig = rc_to_discover(0);
    phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, k_seps, 2);   // only an endpoint in use
    CHECK(!tx() && g_h.ini == 0 && g_h.connected, "no usable source: ends cleanly");
    phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, k_seps, 8);
    CHECK(!tx(), "and does not loop");
    disconnect();

#ifdef DSPI_BT_AAC
    rc_aac_tests(&ops);
#endif
#ifdef DSPI_BT_APTX
    rc_aptx_tests(&ops);
#endif
    // 10. Back-pressure: a full command queue holds the next page until it drains.
    rc_ready(&ops);
    int filled = 0;
    while (bt_host_cmd(&g_h, 0xFC3F, NULL, 0)) filled++;
    conn_complete(k_bonds[0], 0x04, 0);
    CHECK(g_h.ini == BT_INI(BT_INI_PAGE, 1), "next page owed, not queued");
    int seen = 0;
    while (tx()) {
        uint16_t op = rd16(g_out);
        if (op == 0x0405) {
            CHECK(!memcmp(g_out + 3, k_bonds[1], 6), "the owed page goes once the queue drains");
            seen++;
            cs(op, 0);
        } else {
            cc(op, 0, NULL, 0);
        }
    }
    CHECK(filled > 10 && seen == 1 && g_h.ini == (BT_INI(BT_INI_PAGE, 1) | BT_INI_SENT), "page sent once (%d filled)", filled);
    bt_host_set_scan(&g_h, 0);
    EXPECT_CMD(0x0408);
    cc(0x0408, 0, k_bonds[1], 6);
    EXPECT_CMD(0x0C1A);
    cc(0x0C1A, 0, NULL, 0);
    conn_complete(k_bonds[1], 0x02, 0);
    CHECK(!tx() && g_h.ini == 0, "back-pressure: cancelled cleanly");
}

// ---- reconnect retry: a phone still holding the link we lost answers 0x0B or ignores pages until it lets go ----
#define RETRY_WAITING (g_h.ini == BT_INI(BT_INI_WAIT, 0) && !tx())
static void retry_page(unsigned bond, uint32_t wait, int line) {
    g_now += wait - 1u;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx(), "line %d: not before the retry interval", line);
    g_now += 1u;
    bt_host_tick(&g_h, g_now);
    expect_page(k_bonds[bond], line);
    CHECK(g_h.retry & BT_RETRY_OUT, "line %d: the page out is the retry", line);
}
#define RETRY_PAGE(b) retry_page(b, BT_RETRY_EXISTS_US, __LINE__)
#define RETRY_PAGE_T(b) retry_page(b, BT_RETRY_TIMEOUT_US, __LINE__)

static void retry_tests(void) {
    BtHostOps ops = { rc_bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, rc_bond_at, NULL, NULL, NULL AAC_OPS };

    // 1. The newest bond refuses with 0x0B: the others still get their single page first, then it is
    // retried every 3 s until the 40 s window is spent (13 pages) and the window ends.
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0x0B, 0);
    CHECK(g_h.retry == (BT_RETRY_ON | 0) && g_h.retry_left == BT_RETRY_WINDOW_S - BT_RETRY_EXISTS_S && g_h.err_status == 0x0B, "bond 0 armed for retry");
    EXPECT_PAGE(k_bonds[1]);
    cs(0x0405, 0);
    conn_complete(k_bonds[1], 0x0B, 0);   // a second refusal in the round: a single attempt
    EXPECT_PAGE(k_bonds[2]);
    cs(0x0405, 0);
    conn_complete(k_bonds[2], 0x04, 0);
    CHECK(RETRY_WAITING && (g_h.retry & BT_INI_ARG) == 0, "round over: waiting to retry bond 0 only");
    unsigned pages = 0;
    while (BT_INI_PH(g_h.ini) == BT_INI_WAIT) {
        RETRY_PAGE(0);
        pages++;
        if (pages & 1u) {
            cs(0x0405, 0x0B);   // our controller's refusal counts the same
        } else {
            cs(0x0405, 0);
            conn_complete(k_bonds[0], 0x0B, 0);
        }
        CHECK(!tx(), "no other bond paged by the retry");
    }
    CHECK(pages == 13u && g_h.ini == 0 && g_h.retry == 0, "window over after %u retry pages", pages);
    g_now += 10u * BT_RETRY_EXISTS_US;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx(), "nothing after the window");

    // 2. The newest bond ignores the page (0x04): after the others, 3 retry pages 10 s apart, then over.
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0x04, 0);
    CHECK(g_h.retry == (BT_RETRY_ON | BT_RETRY_QUIET) && g_h.retry_left == BT_RETRY_WINDOW_S - BT_RETRY_TIMEOUT_S,
          "timeout on the newest: armed, spaced wide");
    for (unsigned b = 1; b < 3; b++) {
        EXPECT_PAGE(k_bonds[b]);
        cs(0x0405, 0);
        conn_complete(k_bonds[b], 0x04, 0);   // timeouts past index 0: one page each
    }
    CHECK(RETRY_WAITING && (g_h.retry & BT_INI_ARG) == 0, "waiting to retry bond 0");
    pages = 0;
    while (BT_INI_PH(g_h.ini) == BT_INI_WAIT) {
        RETRY_PAGE_T(0);
        pages++;
        cs(0x0405, 0);
        conn_complete(k_bonds[0], 0x04, 0);
    }
    CHECK(pages == 3u && g_h.ini == 0 && g_h.retry == 0 && !tx(), "timeouts: %u retry pages, then over", pages);
    bt_host_tick(&g_h, g_now + 10u * BT_RETRY_TIMEOUT_US);
    CHECK(!tx(), "nothing after the window");

    // Mixed outcomes: each retry spaced by the latest, all from one 40 s budget (6 retry pages here).
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0x04, 0);
    for (unsigned b = 1; b < 3; b++) {
        EXPECT_PAGE(k_bonds[b]);
        cs(0x0405, 0);
        conn_complete(k_bonds[b], 0x0C, 0);
    }
    static const uint8_t outcome[6] = { 0x0B, 0x04, 0x0B, 0x0B, 0x0B, 0x0B };
    static const uint32_t wait[6] = { BT_RETRY_TIMEOUT_US, BT_RETRY_EXISTS_US, BT_RETRY_TIMEOUT_US, BT_RETRY_EXISTS_US,
                                      BT_RETRY_EXISTS_US, BT_RETRY_EXISTS_US };
    for (unsigned k = 0; k < 6; k++) {
        CHECK(RETRY_WAITING, "mixed: waiting before retry %u", k);
        retry_page(0, wait[k], __LINE__);
        cs(0x0405, 0);
        conn_complete(k_bonds[0], outcome[k], 0);
    }
    CHECK(!tx() && g_h.ini == 0 && g_h.retry == 0 && g_h.err_status == 0x0B, "mixed: window spent after 6 retry pages");
    // A retry page failing otherwise ends it at once.
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0x0B, 0);
    for (unsigned b = 1; b < 3; b++) {
        EXPECT_PAGE(k_bonds[b]);
        cs(0x0405, 0);
        conn_complete(k_bonds[b], 0x04, 0);
    }
    RETRY_PAGE(0);
    cs(0x0405, 0x0C);
    CHECK(!tx() && g_h.ini == 0 && g_h.retry == 0, "other failure on the retry: over");

    // Multi-bond: only index 0 retries on a timeout, and a 0x0B later in the round takes the retry over.
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0x0C, 0);
    EXPECT_PAGE(k_bonds[1]);
    cs(0x0405, 0);
    conn_complete(k_bonds[1], 0x04, 0);
    EXPECT_PAGE(k_bonds[2]);
    cs(0x0405, 0);
    conn_complete(k_bonds[2], 0x04, 0);
    CHECK(!tx() && g_h.ini == 0 && g_h.retry == 0, "timeouts past index 0: no retry");
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0x04, 0);
    EXPECT_PAGE(k_bonds[1]);
    cs(0x0405, 0);
    conn_complete(k_bonds[1], 0x0B, 0);
    CHECK(g_h.retry == (BT_RETRY_ON | 1) && g_h.retry_left == BT_RETRY_WINDOW_S - BT_RETRY_EXISTS_S, "0x0B on bond 1 takes over");
    EXPECT_PAGE(k_bonds[2]);
    cs(0x0405, 0);
    conn_complete(k_bonds[2], 0x0B, 0);
    CHECK(g_h.retry == (BT_RETRY_ON | 1), "a second 0x0B does not");
    RETRY_PAGE(1);
    cs(0x0405, 0);
    conn_complete(k_bonds[1], 0, HANDLE);
    CHECK(g_h.connected && BT_INI_PH(g_h.ini) == BT_INI_AUTH && g_h.retry == 0, "bond 1 answers its retry");
    EXPECT_CMD(0x0411);
    cs(0x0411, 0);
    disconnect();
    CHECK(!tx(), "no page after that link");

    // A timed-out newest bond: unreachable during its wait drops it.
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0x04, 0);
    EXPECT_PAGE(k_bonds[1]);
    cs(0x0405, 0);
    bt_host_set_scan(&g_h, 0);
    EXPECT_CMD(0x0408);
    cc(0x0408, 0, k_bonds[1], 6);
    EXPECT_CMD(0x0C1A);
    cc(0x0C1A, 0, NULL, 0);
    conn_complete(k_bonds[1], 0x02, 0);
    CHECK(!tx() && g_h.ini == 0 && g_h.retry == 0, "unreachable mid-round: no retry left");
    bt_host_tick(&g_h, g_now + 2u * BT_RETRY_TIMEOUT_US);
    CHECK(!tx(), "and none sent");

    // 3. The retried phone lets go: connected and driven; a key refusal then ends the round, no next bond.
    g_rc_bonds = 1;
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0x0B, 0);
    CHECK(RETRY_WAITING, "one bond: waiting at once");
    RETRY_PAGE(0);
    cs(0x0405, 0);
    conn_complete(k_bonds[0], 0, HANDLE);
    CHECK(g_h.connected && BT_INI_PH(g_h.ini) == BT_INI_AUTH && g_h.retry == 0, "retry answered: ours to drive");
    EXPECT_CMD(0x0411);
    cs(0x0411, 0);
    uint8_t ac[3] = { 0x06 };
    wr16(ac + 1, HANDLE);
    evt(0x06, ac, 3);
    EXPECT_CMD(0x0406);
    CHECK(g_h.ini == 0, "authentication failed: no next bond after a retry");
    cs(0x0406, 0);
    disconnect();
    g_now += 2u * BT_RETRY_EXISTS_US;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx(), "never paged again after that link");
    // And the full path through to Discover.
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0x0B, 0);
    RETRY_PAGE(0);
    cs(0x0405, 0);
    rc_to_discover(0);
    disconnect();
    bt_host_tick(&g_h, g_now + 2u * BT_RETRY_EXISTS_US);
    CHECK(!tx() && g_h.ini == 0, "link up then down: no retry");

    // 4. Unreachable while waiting: the retry is dropped; back to reachable is a fresh round.
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0x0B, 0);
    bt_host_set_scan(&g_h, BT_SCAN_INQUIRY);
    EXPECT_CMD(0x0C1A);
    cc(0x0C1A, 0, NULL, 0);
    CHECK(g_h.ini == 0 && g_h.retry == 0, "unreachable: wait dropped");
    bt_host_tick(&g_h, g_now + 2u * BT_RETRY_EXISTS_US);
    CHECK(!tx(), "no retry page");
    bt_host_set_scan(&g_h, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    EXPECT_PAGE(k_bonds[0]);
    CHECK(g_h.retry == 0, "a fresh round");
    cs(0x0405, 0);
    EXPECT_CMD(0x0C1A);
    cc(0x0C1A, 0, NULL, 0);
    // Unreachable while a retry page is out: cancelled, then over.
    conn_complete(k_bonds[0], 0x0B, 0);
    RETRY_PAGE(0);
    cs(0x0405, 0);
    bt_host_set_scan(&g_h, 0);
    EXPECT_CMD(0x0408);
    cc(0x0408, 0, k_bonds[0], 6);
    EXPECT_CMD(0x0C1A);
    cc(0x0C1A, 0, NULL, 0);
    conn_complete(k_bonds[0], 0x02, 0);
    CHECK(!tx() && g_h.ini == 0 && g_h.retry == 0, "retry page cancelled: over");
    bt_host_tick(&g_h, g_now + 2u * BT_RETRY_EXISTS_US);
    CHECK(!tx(), "and stays over");

    // 5. A phone calling in while we wait wins; its link going down brings no retry.
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0x0B, 0);
    conn_request(k_other);
    EXPECT_CMD(0x0409);
    cs(0x0409, 0);
    CHECK(g_h.ini == 0 && g_h.retry == 0, "incoming: wait dropped");
    conn_complete(k_other, 0, HANDLE);
    CHECK(g_h.connected && g_h.ini == 0 && !tx(), "acceptor link, nothing initiated");
    bt_host_tick(&g_h, g_now + 2u * BT_RETRY_EXISTS_US);
    CHECK(!tx(), "no retry page while linked");
    disconnect();
    bt_host_tick(&g_h, g_now + 4u * BT_RETRY_EXISTS_US);
    CHECK(!tx() && g_h.ini == 0, "nor after the link goes");
    g_rc_bonds = 3;

    // 6. A bond list shrunk under the wait: the retry finds no bond and ends.
    rc_ready(&ops);
    conn_complete(k_bonds[0], 0x0B, 0);
    for (unsigned b = 1; b < 3; b++) {
        EXPECT_PAGE(k_bonds[b]);
        cs(0x0405, 0);
        conn_complete(k_bonds[b], 0x04, 0);
    }
    g_rc_bonds = 0;
    g_now += BT_RETRY_EXISTS_US;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx() && g_h.ini == 0 && g_h.retry == 0, "bond gone: retry over");
    g_rc_bonds = 3;
}

// Random answers along the reconnect path: pages, security, our channel requests, AVDTP replies.
static uint8_t t_vol_get(void *ctx, uint8_t known);
static uint8_t t_vol_set(void *ctx, uint8_t v);
static void rc_fuzz(int rounds) {   // with volume offered, so the AVCTP open fallback takes part
    BtHostOps ops = { rc_bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, rc_bond_at, t_vol_get, t_vol_set, t_delay AAC_OPS };
    uint8_t b[300];
    unsigned phases[16] = { 0 }, gones = 0, returns = 0;
    uint8_t ret = BT_AUTO_NONE, target = 0;
    bool auto_on = true;
    rc_ready(&ops);
    for (int r = 0; r < rounds; r++) {
        if (!g_h.connected && !g_h.ini) {
            bt_host_set_scan(&g_h, 0);
            drain();
            bt_host_set_scan(&g_h, BT_SCAN_PAGE);
            drain();
        }
        uint8_t ph = BT_INI_PH(g_h.ini);
        if (!g_h.connected && (ph == BT_INI_PAGE || ph == BT_INI_CANCEL)) {
            conn_complete(g_h.peer, rnd() % 4 ? 0 : ph == BT_INI_PAGE ? (rnd() & 1 ? 0x04 : 0x0B) : 0x02, rnd() % 4 ? HANDLE : 0x0C);
            drain();
        } else if (g_h.av.sig && ph >= BT_INI_DISCOVER && ph <= BT_INI_OPEN && (g_h.ini & BT_INI_SENT) && (rnd() & 1)) {
            static const uint8_t sigs[4] = { 0x01, 0x02, 0x03, 0x06 };   // a phone answering us properly, mostly
            uint16_t lc = g_h.ch[g_h.av.sig - 1].lcid;
            uint8_t msg = rnd() % 5 ? 2 : 3, e2[2] = { 0, 0x31 }, caps[12];
            memcpy(caps, rnd() % 3 ? k_phone_sbc : k_aac, 10);
            caps[10] = 0x08;
            caps[11] = 0;
            uint8_t csig = (g_h.ini & 1u) ? 0x02 : 0x0C;
            if (ph == BT_INI_CAPS && !(g_h.ini & 1u) && rnd() % 4 == 0) msg = 1;   // AVDTP 1.0: General Reject
            if (ph == BT_INI_DISCOVER) phone_av_rsp(lc, ph, 0x01, msg, k_seps, 8);
            else if (ph == BT_INI_CAPS) phone_av_rsp(lc, ph, msg == 1 && (rnd() & 1) ? 0 : csig, msg, caps, msg == 1 ? 0 : rnd() & 1 ? 12 : 10);
            else phone_av_rsp(lc, ph, sigs[ph - BT_INI_DISCOVER], msg, e2, msg == 2 ? 0 : 2);
            drain();
        } else if (g_h.connected && ph == BT_INI_AUTH && (rnd() & 1)) {
            uint8_t ac[3] = { rnd() % 3 ? 0 : 0x06 };
            wr16(ac + 1, g_h.handle);
            evt(0x06, ac, 3);
            drain();
        }
        uint16_t n = (uint16_t)(rnd() % 60);
        for (uint16_t i = 0; i < n; i++) b[i] = (uint8_t)rnd();
        unsigned kind = rnd() % 8;
        if (kind == 0) {
            bt_host_rx(&g_h, BT_PKT_EVT, b, n, g_now);
        } else if (kind == 1 && g_h.connected) {
            encrypt(16);
        } else if (kind == 2 && g_h.av.sig) {   // an answer or command on signalling, label near ours
            b[0] = (uint8_t)((rnd() % 3 ? BT_INI_PH(g_h.ini) : rnd()) << 4 | (rnd() & 3u));
            b[1] = (uint8_t)(rnd() % 14);
            if (n < 2) n = 2;
            if (rnd() & 1) memcpy(b + 2, k_seps, n - 2u < 8u ? n - 2u : 8u);
            phone_pdu(g_h.ch[g_h.av.sig - 1].lcid, b, n, 1021);
        } else if (kind == 3) {
            for (unsigned i = 0; i < BT_L2_CHANS; i++) {
                BtL2Chan *c = &g_h.ch[i];
                if (c->state == BT_CH_WAIT) conn_rsp(rnd() % 4 ? c->ident : (uint8_t)rnd(), (uint16_t)(0x70 + i), c->lcid, (uint16_t)(rnd() % 3 ? 0 : rnd() % 5));
                else if (c->state == BT_CH_CONFIG) {
                    uint8_t d[4];
                    wr16(d, c->lcid);
                    wr16(d + 2, 0);
                    sigcmd(0x04, d, 4);
                    uint8_t rr[10] = { 0x05, g_h.l2_ident, 6, 0 };
                    wr16(rr + 4, c->lcid);
                    phone_pdu(1, rr, 10, 1021);
                }
            }
        } else if (kind == 4) {
            sigcmd((uint8_t)(rnd() % 12), b, (uint16_t)(n % 40));
        } else if (kind == 5 && rnd() % 8 == 0) {
            uint8_t d[4] = { 0 };
            wr16(d + 1, g_h.handle);
            d[3] = 0x13;
            evt(0x05, d, 4);
        } else if (kind == 6) {
            bt_host_set_scan(&g_h, (uint8_t)(rnd() & 3u));
        } else {
            conn_request(rnd() & 1 ? k_other : k_bonds[rnd() % 3]);
        }
        if (g_h.av.sig && rnd() % 16 == 0) {   // the phone answering a delay report, or a transport press
            uint8_t rr[2] = { (uint8_t)(BT_DR_LABEL << 4 | (rnd() % 3 ? 2u : 3u)), 0x0D };
            phone_pdu(g_h.ch[g_h.av.sig - 1].lcid, rr, 2, 1021);
        }
        if (rnd() % 16 == 0) (void)bt_rc_pass(&g_h, (uint8_t)(rnd() % (BT_PT_COUNT + 1u)));
        if (g_h.rc.ch && rnd() % 8 == 0) {   // the phone answering our now playing commands, any way at all
            b[0] = (uint8_t)((BT_RC_LBL_STATUS + rnd() % (16u - BT_RC_LBL_STATUS)) << 4 | (rnd() & 0x0Du) | 2u);
            b[1] = 0x11, b[2] = 0x0E, b[4] = 0x48, b[5] = 0x00, b[6] = 0x00, b[7] = 0x19, b[8] = 0x58;
            b[9] = (const uint8_t[]){ 0x20, 0x31, 0x30 }[rnd() % 3];
            if (n < 14) n = 14;
            phone_pdu(g_h.ch[g_h.rc.ch - 1].lcid, b, n, 1021);
            uint32_t p = bt_rc_np_pos(&g_h, g_now);
            CHECK(strnlen(g_h.np.title, BT_NP_TITLE) < BT_NP_TITLE && strnlen(g_h.np.album, BT_NP_ALBUM) < BT_NP_ALBUM &&
                      (g_h.np.len_ms == BT_NP_UNKNOWN || p == BT_NP_UNKNOWN || p <= g_h.np.len_ms) &&
                      (!(g_h.np.pf & BT_NP_POS_STALE) || (g_h.np.pf & BT_NP_POS_OUT)),
                  "fuzz: now playing text terminated, position within the length, stale only while out");
        }
        if (rnd() % 8 == 0) g_delay = (uint16_t)(2000u + rnd() % 1000u);
        g_now += rnd() % 50000u;
        if (rnd() % 4 == 0) g_now += rnd() % BT_RETRY_EXISTS_US;
        bt_host_tick(&g_h, g_now);
        drain();
        CHECK(!g_h.retry || !g_h.connected, "fuzz: no retry armed while linked");
        phases[BT_INI_PH(g_h.ini) & 15u]++;
        // The return rule alongside: the auto switch arms on a stream, a hand choice or auto off drops it.
        bool gone = bt_auto_link_gone(&g_h, true);
        if (gone) {
            bool open = false;
            for (unsigned i = 0; i < BT_L2_CHANS; i++) open |= g_h.ch[i].state != BT_CH_FREE;
            CHECK(!open && !g_h.av.sig && !g_h.rc.ch && g_h.av.state == BT_AV_IDLE, "fuzz: gone with nothing of the link left");
            gones++;
        }
        unsigned act = rnd() % 32;
        if ((g_h.av.state == BT_AV_STREAMING || act == 2) && auto_on) ret = bt_auto_arm(ret, target, T_BT), target = T_BT;
        else if (act == 0) ret = BT_AUTO_NONE, target = (uint8_t)(rnd() % 6);   // a hand choice
        else if (act == 1) auto_on = !auto_on;
        uint8_t was = ret, back = bt_auto_return(&ret, auto_on, target, T_BT, gone);
        CHECK(!back || (gone && auto_on && target == T_BT && back == was && ret == BT_AUTO_NONE),
              "fuzz: a return only with the link gone, auto switch on and Bluetooth playing, spent once");
        CHECK(!was || ret == was || ret == BT_AUTO_NONE, "fuzz: the arm only kept or dropped by the return rule");
        if (back) target = (uint8_t)(back - 1u), returns++;
    }
    printf("reconnect fuzz: rounds ending in each phase:");
    for (unsigned i = 0; i <= BT_INI_WAIT; i++) printf(" %u", phases[i]);
    printf("\n");
    printf("reconnect fuzz: %u rounds with the link gone, %u returns\n", gones, returns);
}

// ---- AVRCP absolute volume (bt_avrcp.c) ----

// A DSPi user volume of levels 0..60 (1 dB each), as bt_audio.c maps it; g_level_max models an owner
// (LG Sound Sync) holding it down, so the value actually set differs from the phone's.
static uint8_t g_level = 30, g_level_max = 60;
static int g_vol_sets;
static uint8_t t_vol_get(void *ctx, uint8_t known) {
    (void)ctx;
    return known <= 127u && bt_rc_level(known, 60) == g_level ? known : bt_rc_vol(g_level, 60);
}
static uint8_t t_vol_set(void *ctx, uint8_t v) {
    g_vol_sets++;
    uint8_t l = bt_rc_level(v, 60);
    g_level = l > g_level_max ? g_level_max : l;
    return t_vol_get(ctx, v);
}

static uint16_t g_rc_lcid, g_rc_pcid;
static void rc_send(uint8_t b0, const uint8_t *f, uint16_t n) {
    uint8_t p[700] = { b0, 0x11, 0x0E };
    memcpy(p + 3, f, n);
    phone_pdu(g_rc_lcid, p, (uint16_t)(3u + n), 1021);
}
static void rc_cmd(uint8_t label, const uint8_t *f, uint16_t n) { rc_send((uint8_t)(label << 4), f, n); }

static void rc_reply(uint8_t label, const uint8_t *want, uint16_t wn, int line) {
    bool got = host_pdu();
    CHECK(got && g_pdu_cid == g_rc_pcid && g_pdu[0] == (uint8_t)(label << 4 | 2) && g_pdu[1] == 0x11 && g_pdu[2] == 0x0E &&
              g_pdu_n == 3u + wn && !memcmp(g_pdu + 3, want, wn),
          "line %d: AVRCP reply label %u (got %d bytes, 0x%02X 0x%02X 0x%02X 0x%02X)", line, label, got ? g_pdu_n : -1,
          g_pdu[0], g_pdu[3], g_pdu[4], g_pdu[5]);
}
#define RC_REPLY(label, ...)                                  \
    do {                                                      \
        const uint8_t w_[] = { __VA_ARGS__ };                 \
        rc_reply(label, w_, (uint16_t)sizeof w_, __LINE__);   \
    } while (0)
#define RC_CMD(label, ...)                                    \
    do {                                                      \
        const uint8_t c_[] = { __VA_ARGS__ };                 \
        rc_cmd(label, c_, (uint16_t)sizeof c_);               \
    } while (0)

// Our vendor-dependent command (Controller role): label, command type, PDU, parameters.
static void expect_ct(uint8_t label, uint8_t ct, uint8_t pdu, const uint8_t *d, uint8_t n, int line) {
    bool got = host_pdu();
    uint8_t want[40] = { (uint8_t)(label << 4), 0x11, 0x0E, ct, 0x48, 0x00, 0x00, 0x19, 0x58, pdu, 0x00, 0x00, n };
    memcpy(want + 13, d, n);
    CHECK(got && g_pdu_cid == g_rc_pcid && g_pdu_n == 13u + n && !memcmp(g_pdu, want, 13u + n),
          "line %d: our AVRCP command label %u PDU 0x%02X (got %d bytes, 0x%02X 0x%02X)", line, label, pdu,
          got ? g_pdu_n : -1, g_pdu[0], g_pdu[9]);
}
#define EXPECT_CT(label, ct, pdu, ...)                                    \
    do {                                                                  \
        const uint8_t d_[] = { __VA_ARGS__ };                             \
        expect_ct(label, ct, pdu, d_, (uint8_t)sizeof d_, __LINE__);      \
    } while (0)
// The registrations that follow every AVCTP open: track changed (label 11), play status (12), and the
// playback position (13) with its interval in seconds.
#define EXPECT_POS_REG() EXPECT_CT(BT_RC_LBL_POS, 0x03, 0x31, 0x05, 0, 0, 0, BT_NP_POS_IVL_S)
#define EXPECT_NP_REGS()                                                   \
    do {                                                                   \
        EXPECT_CT(BT_RC_LBL_TRACK, 0x03, 0x31, 0x02, 0, 0, 0, 0);          \
        EXPECT_CT(BT_RC_LBL_PLAY, 0x03, 0x31, 0x01, 0, 0, 0, 0);           \
        EXPECT_POS_REG();                                                  \
    } while (0)
#define EXPECT_ATTR_REQ()                                                                                         \
    EXPECT_CT(BT_RC_LBL_ATTR, 0x01, 0x20, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 3, 0, 0, 0, 7)
#define EXPECT_STATUS_REQ() expect_ct(BT_RC_LBL_STATUS, 0x01, 0x30, (const uint8_t *)"", 0, __LINE__)

static unsigned avctp_chans(void) {
    unsigned k = 0;
    for (unsigned i = 0; i < BT_L2_CHANS; i++) k += g_h.ch[i].state != BT_CH_FREE && g_h.ch[i].psm == BT_PSM_AVCTP;
    return k;
}

static void avrcp_mapping(void) {
    static const uint8_t tops[] = { 60, 1, 30, 100, 127 };
    for (unsigned t = 0; t < sizeof tops; t++) {
        uint8_t top = tops[t];
        bool mono = true, inv = true;
        for (unsigned v = 1; v <= 127; v++) mono &= bt_rc_level((uint8_t)v, top) >= bt_rc_level((uint8_t)(v - 1), top);
        for (unsigned l = 0; l <= top; l++) {
            inv &= bt_rc_level(bt_rc_vol((uint8_t)l, top), top) == l;
            if (l) mono &= bt_rc_vol((uint8_t)l, top) > bt_rc_vol((uint8_t)(l - 1), top);
        }
        CHECK(bt_rc_level(0, top) == 0 && bt_rc_level(127, top) == top && bt_rc_vol(0, top) == 0 && bt_rc_vol(top, top) == 127,
              "mapping endpoints, top %u: 0 silent, 127 at 0 dB", top);
        CHECK(mono && inv, "mapping monotonic and each inverts the other, top %u", top);
    }
    CHECK(bt_rc_level(255, 60) == 60 && bt_rc_vol(200, 60) == 127, "mapping clamps out-of-range input");
    CHECK(bt_rc_level(64, 60) == 30 && bt_rc_vol(30, 60) == 64 && bt_rc_level(8, 60) == 4, "mapping linear in dB: 64 is -30 dB");
}

// SDP: both AVRCP records whole, and the bumped database state.
static void avrcp_sdp(uint16_t lcid) {
    uint8_t q[] = { 0x06, 0x00, 0x30, 0x00, 0x0F, 0x35, 0x03, 0x19, 0x11, 0x0E, 0x02, 0x00, 0x35, 0x05, 0x0A,
                    0x00, 0x00, 0xFF, 0xFF, 0x00 };
    phone_pdu(lcid, q, sizeof q, 1021);
    CHECK(host_pdu() && g_pdu[0] == 0x07 && g_pdu[7 + be16(g_pdu + 5)] == 0, "AVRCP search answered in one part");
    static const uint8_t tg[] = { 0x35, 0x40, 0x09, 0x00, 0x00, 0x0A, 0x00, 0x01, 0x00, 0x03, 0x09, 0x00, 0x01, 0x35, 0x03,
                                  0x19, 0x11, 0x0C, 0x09, 0x00, 0x04, 0x35, 0x10, 0x35, 0x06, 0x19, 0x01, 0x00, 0x09, 0x00,
                                  0x17, 0x35, 0x06, 0x19, 0x00, 0x17, 0x09, 0x01, 0x04, 0x09, 0x00, 0x05, 0x35, 0x03, 0x19,
                                  0x10, 0x02, 0x09, 0x00, 0x09, 0x35, 0x08, 0x35, 0x06, 0x19, 0x11, 0x0E, 0x09, 0x01, 0x06,
                                  0x09, 0x03, 0x11, 0x09, 0x00, 0x02 };
    static const uint8_t ct[] = { 0x35, 0x43, 0x09, 0x00, 0x00, 0x0A, 0x00, 0x01, 0x00, 0x04, 0x09, 0x00, 0x01, 0x35, 0x06,
                                  0x19, 0x11, 0x0E, 0x19, 0x11, 0x0F, 0x09, 0x00, 0x04, 0x35, 0x10, 0x35, 0x06, 0x19, 0x01,
                                  0x00, 0x09, 0x00, 0x17, 0x35, 0x06, 0x19, 0x00, 0x17, 0x09, 0x01, 0x04, 0x09, 0x00, 0x05,
                                  0x35, 0x03, 0x19, 0x10, 0x02, 0x09, 0x00, 0x09, 0x35, 0x08, 0x35, 0x06, 0x19, 0x11, 0x0E,
                                  0x09, 0x01, 0x06, 0x09, 0x03, 0x11, 0x09, 0x00, 0x01 };
    uint16_t cnt = be16(g_pdu + 5);
    const uint8_t *a = g_pdu + 7;
    CHECK(sizeof tg == 66 && sizeof ct == 69 && cnt == 2u + sizeof tg + sizeof ct && a[0] == 0x35 && a[1] == cnt - 2u &&
              !memcmp(a + 2, tg, sizeof tg) && !memcmp(a + 2 + sizeof tg, ct, sizeof ct),
          "0x110E matches the Target (66 B, Category 2) and the Controller (69 B, Category 1) byte for byte (%u)", cnt);
    // The Target alone by its class; every record from PublicBrowseRoot (as iOS asks) fits one scratch.
    uint8_t ss[] = { 0x02, 0x00, 0x31, 0x00, 0x08, 0x35, 0x03, 0x19, 0x11, 0x0C, 0x00, 0x10, 0x00 };
    phone_pdu(lcid, ss, sizeof ss, 1021);
    CHECK(host_pdu() && be16(g_pdu + 7) == 1 && be16(g_pdu + 11) == 0x0003, "0x110C finds the Target only");
    uint8_t all[] = { 0x06, 0x00, 0x32, 0x00, 0x0F, 0x35, 0x03, 0x19, 0x10, 0x02, 0x02, 0x00, 0x35, 0x05, 0x0A,
                      0x00, 0x00, 0xFF, 0xFF, 0x00 };
    phone_pdu(lcid, all, sizeof all, 1021);
    bool ok = host_pdu() && g_pdu[0] == 0x07;
    uint16_t total = ok ? be16(g_pdu + 5) : 0, recs = 0;
    for (uint16_t o = 3; ok && o < total;) {   // the outer sequence's records
        uint16_t l = g_pdu[7 + o] == 0x35 ? (uint16_t)(2u + g_pdu[8 + o]) : 0u;
        if (!l) break;
        recs++;
        o = (uint16_t)(o + l);
    }
    CHECK(ok && g_pdu[7] == 0x36 && recs == 5, "browse root: all five records (%u, %u bytes)", recs, total);
    uint8_t st[] = { 0x04, 0x00, 0x33, 0x00, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x35, 0x03, 0x09, 0x02, 0x01, 0x00 };
    phone_pdu(lcid, st, sizeof st, 1021);
    CHECK(host_pdu() && g_pdu[0] == 0x05 && be16(g_pdu + 5) == 10 && g_pdu[12] == 0x0A && g_pdu[16] == 0x02,
          "ServiceDatabaseState bumped to 2");
}

// Our PASS THROUGH press and release (Controller role): label, operation, then the release bit.
static void expect_pass(uint8_t label, uint8_t op, int line) {
    for (int k = 0; k < 2; k++, label = (uint8_t)((label + 1u) % BT_RC_PT_LABELS)) {
        bool got = host_pdu();
        uint8_t want[8] = { (uint8_t)(label << 4), 0x11, 0x0E, 0x00, 0x48, 0x7C, (uint8_t)(op | (k ? 0x80u : 0u)), 0x00 };
        CHECK(got && g_pdu_cid == g_rc_pcid && g_pdu_n == 8 && !memcmp(g_pdu, want, 8),
              "line %d: pass-through %s 0x%02X label %u (got %d bytes, 0x%02X 0x%02X)", line, k ? "release" : "press", op, label,
              got ? g_pdu_n : -1, g_pdu[0], g_pdu[6]);
    }
}
#define EXPECT_PASS(label, op) expect_pass(label, op, __LINE__)

static void pass_through_tests(void) {
    CHECK(bt_rc_pass(&g_h, BT_PT_NONE) == -1 && bt_rc_pass(&g_h, BT_PT_COUNT) == -1 && !tx(), "no such action: refused");
    uint8_t l = g_h.rc.pt & 15u;
    CHECK(bt_rc_pass(&g_h, BT_PT_PLAY) == 1, "play queued");
    EXPECT_PASS(l, 0x44);
    RC_CMD(5, 0x00, 0x48, 0x7C, 0x44, 0x00);   // the phone's own press still answered NOT_IMPLEMENTED in between
    RC_REPLY(5, 0x08, 0x48, 0x7C, 0x44, 0x00);
    rc_send((uint8_t)(l << 4 | 2), (const uint8_t[]){ 0x09, 0x48, 0x7C, 0x44, 0x00 }, 5);
    CHECK(!tx() && (g_h.rc.pt >> 4) == 9, "press accepted, no reply to a response");
    rc_send((uint8_t)(((l + 1) % BT_RC_PT_LABELS) << 4 | 2), (const uint8_t[]){ 0x0A, 0x48, 0x7C, 0xC4, 0x00 }, 5);
    CHECK(!tx() && (g_h.rc.pt >> 4) == 9, "the release's answer does not overwrite the press's");
    const uint8_t ops[5] = { 0x44, 0x46, 0x45, 0x4B, 0x4C };
    for (uint8_t a = BT_PT_PLAY; a <= BT_PT_PREV; a++) {
        l = g_h.rc.pt & 15u;
        CHECK(bt_rc_pass(&g_h, a) == 1, "action %u queued", a);
        EXPECT_PASS(l, ops[a - 1]);
    }
    // Toggle: play while not streaming; pause while streaming, until the phone accepts a pause on this stream.
    uint8_t st0 = g_h.av.state;
    uint16_t starts0 = g_h.ms.starts;
    CHECK(!bt_rc_toggle_pauses(&g_h), "not streaming: toggle plays");
    l = g_h.rc.pt & 15u;
    bt_rc_pass(&g_h, BT_PT_TOGGLE);
    EXPECT_PASS(l, 0x44);
    g_h.av.state = BT_AV_STREAMING;
    CHECK(bt_rc_toggle_pauses(&g_h), "streaming: toggle pauses");
    l = g_h.rc.pt & 15u;
    bt_rc_pass(&g_h, BT_PT_TOGGLE);
    EXPECT_PASS(l, 0x46);
    rc_send((uint8_t)(l << 4 | 2), (const uint8_t[]){ 0x0F, 0x48, 0x7C, 0x46, 0x00 }, 5);
    CHECK((g_h.rc.pt >> 4) == 15 && bt_rc_toggle_pauses(&g_h), "interim: not yet a pause");
    rc_send((uint8_t)(l << 4 | 2), (const uint8_t[]){ 0x09, 0x48, 0x7C, 0x46, 0x00 }, 5);
    CHECK(!bt_rc_toggle_pauses(&g_h), "pause accepted, the stream still running: toggle plays");
    l = g_h.rc.pt & 15u;
    bt_rc_pass(&g_h, BT_PT_TOGGLE);
    EXPECT_STATUS_REQ();   // the guess went to playing at the interim: the position is asked for (never answered here)
    EXPECT_PASS(l, 0x44);
    rc_send((uint8_t)(l << 4 | 2), (const uint8_t[]){ 0x09, 0x48, 0x7C, 0x44, 0x00 }, 5);
    CHECK(bt_rc_toggle_pauses(&g_h), "play accepted: toggle pauses again");
    l = g_h.rc.pt & 15u;
    bt_rc_pass(&g_h, BT_PT_STOP);
    EXPECT_PASS(l, 0x45);
    rc_send((uint8_t)(l << 4 | 2), (const uint8_t[]){ 0x09, 0x48, 0x7C, 0x45, 0x00 }, 5);
    CHECK(!bt_rc_toggle_pauses(&g_h), "stop accepted: toggle plays");
    g_h.ms.starts++;   // the phone starts a new stream (from its own screen)
    CHECK(bt_rc_toggle_pauses(&g_h), "a new stream: the old pause no longer counts");
    for (int i = 0; i < 9; i++) {   // labels wrap at 12, clear of the now playing commands' 12 to 15
        l = g_h.rc.pt & 15u;
        CHECK(l < BT_RC_PT_LABELS, "press label %u below the fixed labels", l);
        bt_rc_pass(&g_h, BT_PT_NEXT);
        EXPECT_PASS(l, 0x4B);
    }
    g_h.av.state = st0;
    g_h.ms.starts = starts0;
}

static void avrcp_tests(void) {
    BtHostOps ops = { bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, NULL, t_vol_get, t_vol_set, NULL AAC_OPS };
    avrcp_mapping();

    // Not encrypted: pending, and refused (security block) when authentication fails.
    bt_host_init(&g_h, &ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    config_script();
    connect(k_phone);
    uint8_t d[4];
    wr16(d, BT_PSM_AVCTP);
    wr16(d + 2, 0x0060);
    sigcmd(0x02, d, 4);
    EXPECT_CMD(0x0411);
    cs(0x0411, 0);
    CHECK(host_pdu() && g_pdu[0] == 0x03 && rd16(g_pdu + 8) == 1 && rd16(g_pdu + 10) == 1, "AVCTP unencrypted: pending");
    uint8_t ac[3] = { 0x05 };
    wr16(ac + 1, HANDLE);
    evt(0x06, ac, 3);
    CHECK(host_pdu() && g_pdu[0] == 0x03 && rd16(g_pdu + 8) == 3 && !g_h.rc.ch && !avctp_chans(),
          "AVCTP refused when the link cannot be encrypted");
    disconnect();

    // Encrypted: SDP, then the phone's AVCTP channel.
    connect(k_phone);
    encrypt(16);
    avrcp_sdp(open_chan(BT_PSM_SDP, 0x0040, 672));
    g_rc_pcid = 0x0060;
    g_rc_lcid = open_chan(BT_PSM_AVCTP, g_rc_pcid, 672);
    CHECK(g_rc_lcid && g_h.rc.ch && g_h.ch[g_h.rc.ch - 1].lcid == g_rc_lcid, "AVCTP open on the encrypted link");
    EXPECT_NP_REGS();   // left unanswered here: the Target tests below see no now playing traffic
    CHECK(open_chan(BT_PSM_AVCTP, 0x0061, 672) == 0 && rd16(g_pdu + 8) == 4 && avctp_chans() == 1, "a second AVCTP channel: no resources");

    // Unit and subunit info, capabilities.
    RC_CMD(1, 0x01, 0xFF, 0x30, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF);
    RC_REPLY(1, 0x0C, 0xFF, 0x30, 0x07, 0x48, 0x00, 0x19, 0x58);
    RC_CMD(2, 0x01, 0xFF, 0x31, 0x07, 0xFF, 0xFF, 0xFF, 0xFF);
    RC_REPLY(2, 0x0C, 0xFF, 0x31, 0x07, 0x48, 0xFF, 0xFF, 0xFF);
    RC_CMD(3, 0x01, 0x48, 0x00, 0x00, 0x19, 0x58, 0x10, 0x00, 0x00, 0x01, 0x02);
    RC_REPLY(3, 0x0C, 0x48, 0x00, 0x00, 0x19, 0x58, 0x10, 0x00, 0x00, 0x05, 0x02, 0x01, 0x00, 0x19, 0x58);
    RC_CMD(4, 0x01, 0x48, 0x00, 0x00, 0x19, 0x58, 0x10, 0x00, 0x00, 0x01, 0x03);
    RC_REPLY(4, 0x0C, 0x48, 0x00, 0x00, 0x19, 0x58, 0x10, 0x00, 0x00, 0x03, 0x03, 0x01, 0x0D);
    RC_CMD(5, 0x01, 0x48, 0x00, 0x00, 0x19, 0x58, 0x10, 0x00, 0x00, 0x01, 0x05);
    RC_REPLY(5, 0x0A, 0x48, 0x00, 0x00, 0x19, 0x58, 0x10, 0x00, 0x00, 0x01, 0x01);
    RC_CMD(6, 0x00, 0x48, 0x00, 0x00, 0x19, 0x58, 0x10, 0x00, 0x00, 0x01, 0x03);   // CONTROL, not STATUS
    RC_REPLY(6, 0x0A, 0x48, 0x00, 0x00, 0x19, 0x58, 0x10, 0x00, 0x00, 0x01, 0x00);

    // Registration: INTERIM with the DSPi's volume; one CHANGED on a local change, then none until re-registered.
    g_level = 30;
    RC_CMD(7, 0x03, 0x48, 0x00, 0x00, 0x19, 0x58, 0x31, 0x00, 0x00, 0x05, 0x0D, 0x00, 0x00, 0x00, 0x00);
    RC_REPLY(7, 0x0F, 0x48, 0x00, 0x00, 0x19, 0x58, 0x31, 0x00, 0x00, 0x02, 0x0D, 64);
    bt_host_tick(&g_h, g_now);
    CHECK(!tx() && (g_h.rc.reg & BT_RC_REG), "nothing changed: nothing sent, registration held");
    g_level = 40;
    bt_host_tick(&g_h, g_now);
    RC_REPLY(7, 0x0D, 0x48, 0x00, 0x00, 0x19, 0x58, 0x31, 0x00, 0x00, 0x02, 0x0D, bt_rc_vol(40, 60));
    g_level = 50;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx() && !(g_h.rc.reg & BT_RC_REG), "registration spent: no second CHANGED");
    RC_CMD(8, 0x03, 0x48, 0x00, 0x00, 0x19, 0x58, 0x31, 0x00, 0x00, 0x05, 0x0D, 0x00, 0x00, 0x00, 0x00);
    RC_REPLY(8, 0x0F, 0x48, 0x00, 0x00, 0x19, 0x58, 0x31, 0x00, 0x00, 0x02, 0x0D, bt_rc_vol(50, 60));
    bt_host_tick(&g_h, g_now);
    CHECK(!tx(), "re-registered with the current volume: nothing more");

    // SetAbsoluteVolume: applied through the ops, the phone's own value acknowledged, no echo.
    int sets0 = g_vol_sets;
    RC_CMD(9, 0x00, 0x48, 0x00, 0x00, 0x19, 0x58, 0x50, 0x00, 0x00, 0x01, 100);
    RC_REPLY(9, 0x09, 0x48, 0x00, 0x00, 0x19, 0x58, 0x50, 0x00, 0x00, 0x01, 100);
    CHECK(g_vol_sets == sets0 + 1 && g_level == 47 && (g_h.rc.flags & BT_RC_SET), "phone's 100 sets level 47 (%u)", g_level);
    bt_host_tick(&g_h, g_now);
    CHECK(!tx() && (g_h.rc.reg & BT_RC_REG), "the phone's own change is not echoed; registration still held");
    RC_CMD(10, 0x00, 0x48, 0x00, 0x00, 0x19, 0x58, 0x50, 0x00, 0x00, 0x01, 0xFF);   // reserved bit 7 set
    RC_REPLY(10, 0x09, 0x48, 0x00, 0x00, 0x19, 0x58, 0x50, 0x00, 0x00, 0x01, 0x7F);
    CHECK(g_level == 60, "127: 0 dB");
    RC_CMD(11, 0x00, 0x48, 0x00, 0x00, 0x19, 0x58, 0x50, 0x00, 0x00, 0x01, 0);
    RC_REPLY(11, 0x09, 0x48, 0x00, 0x00, 0x19, 0x58, 0x50, 0x00, 0x00, 0x01, 0);
    CHECK(g_level == 0, "0: silent");
    g_level_max = 50;   // another owner holds the volume down: the answer is what was actually set
    RC_CMD(12, 0x00, 0x48, 0x00, 0x00, 0x19, 0x58, 0x50, 0x00, 0x00, 0x01, 127);
    RC_REPLY(12, 0x09, 0x48, 0x00, 0x00, 0x19, 0x58, 0x50, 0x00, 0x00, 0x01, bt_rc_vol(50, 60));
    g_level_max = 60;
    RC_CMD(13, 0x00, 0x48, 0x00, 0x00, 0x19, 0x58, 0x50, 0x00, 0x00, 0x02, 50, 0);   // wrong length
    RC_REPLY(13, 0x0A, 0x48, 0x00, 0x00, 0x19, 0x58, 0x50, 0x00, 0x00, 0x01, 0x01);
    // A slider drag: a burst of commands, every one answered with its own value, the last one applied.
    for (uint8_t i = 0; i < 12; i++) RC_CMD(i, 0x00, 0x48, 0x00, 0x00, 0x19, 0x58, 0x50, 0x00, 0x00, 0x01, (uint8_t)(10u * i));
    for (uint8_t i = 0; i < 12; i++) RC_REPLY(i, 0x09, 0x48, 0x00, 0x00, 0x19, 0x58, 0x50, 0x00, 0x00, 0x01, (uint8_t)(10u * i));
    CHECK(!tx() && g_level == bt_rc_level(110, 60), "burst: twelve answers, level of the last (%u)", g_level);

    // Everything else, answered properly.
    RC_CMD(1, 0x01, 0x48, 0x00, 0x00, 0x19, 0x58, 0x20, 0x00, 0x00, 0x01, 0x00);   // GetElementAttributes
    RC_REPLY(1, 0x0A, 0x48, 0x00, 0x00, 0x19, 0x58, 0x20, 0x00, 0x00, 0x01, 0x00);
    CHECK(g_h.err == BT_HE_AVRCP && g_h.err_status == 0x20, "unknown PDU noted");
    RC_CMD(2, 0x03, 0x48, 0x00, 0x00, 0x19, 0x58, 0x31, 0x00, 0x00, 0x05, 0x01, 0x00, 0x00, 0x00, 0x00);
    RC_REPLY(2, 0x0A, 0x48, 0x00, 0x00, 0x19, 0x58, 0x31, 0x00, 0x00, 0x01, 0x01);   // playback status: not ours
    CHECK(g_h.rc.reg == (BT_RC_REG | 8), "an unsupported registration leaves the volume one held");
    RC_CMD(3, 0x00, 0x48, 0x7C, 0x44, 0x00);   // PASS THROUGH play
    RC_REPLY(3, 0x08, 0x48, 0x7C, 0x44, 0x00);
    RC_CMD(4, 0x00, 0x48, 0x7C, 0x41, 0x00);   // PASS THROUGH volume up
    RC_REPLY(4, 0x08, 0x48, 0x7C, 0x41, 0x00);
    RC_CMD(5, 0x01, 0x48, 0x00, 0x00, 0x11, 0x22, 0x10, 0x00, 0x00, 0x01, 0x03);   // another company
    RC_REPLY(5, 0x08, 0x48, 0x00, 0x00, 0x11, 0x22, 0x10, 0x00, 0x00, 0x01, 0x03);
    RC_CMD(6, 0x01, 0x48, 0x00, 0x00, 0x19, 0x58, 0x10, 0x01, 0x00, 0x01, 0x03);   // AVRCP packet type start
    RC_REPLY(6, 0x0A, 0x48, 0x00, 0x00, 0x19, 0x58, 0x10, 0x00, 0x00, 0x01, 0x00);
    uint8_t ipid[3] = { 0x70, 0x11, 0x0F };   // another profile: header back with IPID, no body
    phone_pdu(g_rc_lcid, ipid, 3, 1021);
    CHECK(host_pdu() && g_pdu_n == 3 && g_pdu[0] == 0x73 && g_pdu[1] == 0x11 && g_pdu[2] == 0x0F, "invalid PID: IPID");
    rc_send(0x82, (const uint8_t[]){ 0x09, 0x48, 0x00 }, 3);   // a response from the phone
    CHECK(!tx(), "responses ignored");
    // AVCTP fragments: start, a stray continue of another label, end; one NOT_IMPLEMENTED after the end.
    uint8_t st[16] = { 0x94, 3, 0x11, 0x0E, 0x01, 0x48, 0x00, 0x00, 0x19, 0x58, 0x20 };
    phone_pdu(g_rc_lcid, st, 16, 1021);
    uint8_t co[8] = { 0xA8, 1, 2, 3 }, en[8] = { 0x9C, 4, 5, 6 };
    phone_pdu(g_rc_lcid, co, 8, 1021);
    co[0] = 0x98;
    phone_pdu(g_rc_lcid, co, 8, 1021);
    CHECK(!tx(), "fragments: nothing until the end");
    phone_pdu(g_rc_lcid, en, 8, 1021);
    RC_REPLY(9, 0x08, 0x48, 0x00);
    phone_pdu(g_rc_lcid, en, 8, 1021);
    CHECK(!tx(), "a second end: nothing");

    pass_through_tests();

    // Back-pressure: with no credits the queue fills; the ACCEPTED and a CHANGED wait, then go in order.
    g_h.acl_credits = 0;
    uint16_t full0 = g_h.n[BT_N_QUEUE_FULL];
    uint8_t e[64] = { 0 };
    for (int i = 0; i < 40 && g_h.n[BT_N_QUEUE_FULL] == full0; i++) sigcmd(0x08, e, 64);
    full0 = g_h.n[BT_N_QUEUE_FULL];
    for (int i = 0; i < 40 && g_h.n[BT_N_QUEUE_FULL] == full0; i++) sigcmd(0x08, e, 0);   // the last bytes too
    CHECK(g_h.n[BT_N_QUEUE_FULL] > full0 && g_h.aclq_len + 24u > BT_ACLQ_BYTES, "queue full (%u B)", g_h.aclq_len);
    uint8_t pt0 = g_h.rc.pt;
    CHECK(bt_rc_pass(&g_h, BT_PT_NEXT) == 0 && g_h.rc.pt == pt0, "press with no room for press and release: neither queued");
    RC_CMD(3, 0x00, 0x48, 0x00, 0x00, 0x19, 0x58, 0x50, 0x00, 0x00, 0x01, 20);
    CHECK(g_level == bt_rc_level(20, 60) && g_h.rc.acc == 1u << 3, "applied, answer owed");
    g_level = 55;
    bt_host_tick(&g_h, g_now);
    CHECK(g_h.rc.reg == (BT_RC_REG | 8), "CHANGED owed, registration held");
    g_h.acl_credits = 3;
    int got = 0;
    while (tx()) {
        uint16_t cid = rd16(g_out + 6);
        if (cid == g_rc_pcid) {
            uint8_t *f = g_out + 8 + 3;
            if (got == 0) CHECK((g_out[8] >> 4) == 3 && f[0] == 0x09 && f[6] == 0x50 && f[10] == 20, "owed ACCEPTED first");
            if (got == 1) CHECK((g_out[8] >> 4) == 8 && f[0] == 0x0D && f[11] == bt_rc_vol(55, 60), "then the CHANGED");
            got++;
        }
        nocp(1);
    }
    CHECK(got == 2 && !g_h.rc.acc && !g_h.rc.reg, "both owed replies sent once (%d)", got);

    // Link down and host restart reset AVRCP.
    disconnect();
    CHECK(!g_h.rc.ch && !g_h.rc.reg && !g_h.rc.acc && !g_h.rc.flags && !avctp_chans(), "link down resets AVRCP");
    CHECK(bt_rc_pass(&g_h, BT_PT_PLAY) == -1 && !tx(), "no AVCTP channel: a press is refused, nothing sent");
    g_h.rc.reg = BT_RC_REG;
    g_h.rc.acc = 5;
    bt_host_init(&g_h, &ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    CHECK(!g_h.rc.reg && !g_h.rc.acc && !g_h.rc.ch, "host restart resets AVRCP");
}

// ---- Now playing (Controller): registrations, GetElementAttributes, the toggle from play status ----

// The phone's answer to our vendor-dependent command: code, PDU, AVRCP packet type, declared parameter length.
static void np_rsp(uint8_t label, uint8_t code, uint8_t pdu, uint8_t pkt, uint16_t len, const uint8_t *d, uint16_t n) {
    uint8_t f[690] = { code, 0x48, 0x00, 0x00, 0x19, 0x58, pdu, pkt, (uint8_t)(len >> 8), (uint8_t)len };
    memcpy(f + 10, d, n);
    rc_send((uint8_t)(label << 4 | 2), f, (uint16_t)(10u + n));
}
#define NP_EVT(label, code, ...)                                                   \
    do {                                                                           \
        const uint8_t e_[] = { __VA_ARGS__ };                                      \
        np_rsp(label, code, 0x31, 0, (uint16_t)sizeof e_, e_, (uint16_t)sizeof e_); \
    } while (0)
#define TRACK_ID 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF

// One attribute at b + o: ID, UTF-8 (0x006A), the declared length, then n bytes of s. Returns the end.
static uint16_t np_attr(uint8_t *b, uint16_t o, uint32_t id, const char *s, uint16_t n, uint16_t declared) {
    const uint8_t hd[8] = { (uint8_t)(id >> 24), (uint8_t)(id >> 16), (uint8_t)(id >> 8), (uint8_t)id, 0, 0x6A,
                            (uint8_t)(declared >> 8), (uint8_t)declared };
    memcpy(b + o, hd, 8);
    memcpy(b + o + 8, s, n);
    return (uint16_t)(o + 8u + n);
}
// A whole STABLE answer of the attributes given (NULL: absent).
static void np_attrs(const char *t, const char *a, const char *al) {
    uint8_t b[600] = { 0 };
    uint16_t o = 1;
    const char *s[3] = { t, a, al };
    for (unsigned i = 0; i < 3; i++) {
        if (!s[i]) continue;
        b[0]++;
        o = np_attr(b, o, i + 1u, s[i], (uint16_t)strlen(s[i]), (uint16_t)strlen(s[i]));
    }
    np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 0, o, b, o);
}
static bool np_is(const char *t, const char *a, const char *al) {
    return !strcmp(g_h.np.title, t) && !strcmp(g_h.np.artist, a) && !strcmp(g_h.np.album, al);
}
static bool np_zero_tail(void) {   // every field NUL-terminated within its size and zero after
    const char *f[3] = { g_h.np.title, g_h.np.artist, g_h.np.album };
    const uint8_t cap[3] = { BT_NP_TITLE, BT_NP_ARTIST, BT_NP_ALBUM };
    for (unsigned i = 0; i < 3; i++) {
        size_t l = strnlen(f[i], cap[i]);
        if (l >= cap[i]) return false;
        for (size_t k = l; k < cap[i]; k++)
            if (f[i][k]) return false;
    }
    return true;
}
static void np_title(const char *s, uint16_t n, uint16_t declared) {   // the title alone, as the only attribute
    uint8_t b[600] = { 1 };
    uint16_t o = np_attr(b, 1, 1, s, n, declared);
    np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 0, o, b, o);
}

static void now_playing_tests(void) {
    BtHostOps ops = { bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, NULL, t_vol_get, t_vol_set, NULL AAC_OPS };
    bt_host_init(&g_h, &ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    config_script();
    connect(k_phone);
    encrypt(16);
    g_rc_pcid = 0x0060;
    g_rc_lcid = open_chan(BT_PSM_AVCTP, g_rc_pcid, 672);
    EXPECT_NP_REGS();
    CHECK(!tx() && g_h.np.flags == (BT_NP_EV(0, BT_NP_OUT) | BT_NP_EV(1, BT_NP_OUT) | BT_NP_EV(2, BT_NP_OUT)),
          "AVCTP open: all three registrations out");
    g_h.av.state = BT_AV_STREAMING;   // only around the toggle checks: the tick would act on it
    CHECK(bt_rc_toggle_pauses(&g_h), "no play status yet: the toggle guesses from the stream");
    g_h.av.state = BT_AV_IDLE;

    // Track INTERIM fetches the text and asks for the position at once; play INTERIM gives the status.
    NP_EVT(BT_RC_LBL_TRACK, 0x0F, 0x02, TRACK_ID);
    EXPECT_ATTR_REQ();
    EXPECT_STATUS_REQ();   // never answered in these tests: progress_tests() covers its answers
    NP_EVT(BT_RC_LBL_PLAY, 0x0F, 0x01, 0x02);
    CHECK(!tx() && (g_h.np.flags & BT_NP_PS_KNOWN) && g_h.np.ps == 2, "play INTERIM: paused, nothing sent");
    g_h.av.state = BT_AV_STREAMING;
    CHECK(!bt_rc_toggle_pauses(&g_h), "paused by the phone's word while still streaming: toggle plays");
    g_h.av.state = BT_AV_IDLE;
    uint8_t seq = g_h.np.seq;
    np_attrs("Song", "Artist", "Album");
    CHECK(np_is("Song", "Artist", "Album") && g_h.np.seq == (uint8_t)(seq + 1) && !(g_h.np.flags & BT_NP_ATTR_OUT) && !tx(),
          "attributes stored, seq moved once");
    np_attrs("Song", "Artist", "Album");
    CHECK(g_h.np.seq == (uint8_t)(seq + 1), "the same answer again: seq still");

    // Track CHANGED: registered again, fetched again; the INTERIM that follows fetches once more after the answer.
    NP_EVT(BT_RC_LBL_TRACK, 0x0D, 0x02, TRACK_ID);
    EXPECT_CT(BT_RC_LBL_TRACK, 0x03, 0x31, 0x02, 0, 0, 0, 0);
    EXPECT_ATTR_REQ();
    NP_EVT(BT_RC_LBL_TRACK, 0x0F, 0x02, TRACK_ID);
    CHECK(!tx() && (g_h.np.flags & BT_NP_ATTR_OWED), "a request out: the next one waits");
    np_attrs("Next", "Artist", NULL);
    CHECK(np_is("Next", "Artist", "") && g_h.np.seq == (uint8_t)(seq + 2), "album gone, title new");
    EXPECT_ATTR_REQ();
    np_attrs("Next", "Artist", NULL);
    CHECK(!tx() && g_h.np.seq == (uint8_t)(seq + 2), "answered, unchanged");

    // Play CHANGED: registered again, the toggle follows; seeking counts as playing.
    static const uint8_t ps_want[6] = { 0, 1, 0, 1, 1, 0 };
    const uint8_t ps_val[6] = { 0, 1, 2, 3, 4, 0xFF };
    for (unsigned i = 0; i < 6; i++) {
        NP_EVT(BT_RC_LBL_PLAY, 0x0D, 0x01, ps_val[i]);
        EXPECT_CT(BT_RC_LBL_PLAY, 0x03, 0x31, 0x01, 0, 0, 0, 0);
        NP_EVT(BT_RC_LBL_PLAY, 0x0F, 0x01, ps_val[i]);
        CHECK(!tx() && bt_rc_toggle_pauses(&g_h) == ps_want[i], "play status 0x%02X: toggle %s", ps_val[i],
              ps_want[i] ? "pauses" : "plays");
    }
    NP_EVT(BT_RC_LBL_PLAY, 0x0D, 0x01, 0x01);
    EXPECT_CT(BT_RC_LBL_PLAY, 0x03, 0x31, 0x01, 0, 0, 0, 0);
    uint8_t l = g_h.rc.pt & 15u;
    bt_rc_pass(&g_h, BT_PT_TOGGLE);
    EXPECT_PASS(l, 0x46);
    NP_EVT(BT_RC_LBL_PLAY, 0x0F, 0x02, 0x01);
    CHECK(!tx() && !(g_h.np.flags & BT_NP_EV(1, BT_NP_HELD)), "an INTERIM naming the other event: ignored");
    NP_EVT(BT_RC_LBL_PLAY, 0x0F, 0x01, 0x01);

    // Cuts at the field size land on a character boundary: 2-, 3- and 4-byte characters split, and one that fits.
    char s[200];
    struct { unsigned pad; const char *ch; unsigned want; } cuts[] = {
        { 62, "\xC3\xA9", 62 }, { 61, "\xE2\x82\xAC", 61 }, { 60, "\xF0\x9F\x98\x80", 60 }, { 60, "\xE2\x82\xAC", 63 },
        { 59, "\xF0\x9F\x98\x80", 63 }, { 63, "\xC3\xA9", 63 },
    };
    for (unsigned i = 0; i < sizeof cuts / sizeof cuts[0]; i++) {
        memset(s, 'a', cuts[i].pad);
        strcpy(s + cuts[i].pad, cuts[i].ch);
        strcat(s, "tail");
        np_title(s, (uint16_t)strlen(s), (uint16_t)strlen(s));
        CHECK(strlen(g_h.np.title) == cuts[i].want && !memcmp(g_h.np.title, s, cuts[i].want) && np_zero_tail(),
              "title cut %u: %zu bytes kept, want %u", i, strlen(g_h.np.title), cuts[i].want);
    }
    memset(s, 'b', 46);
    strcpy(s + 46, "\xC3\xA9");
    uint8_t b[600] = { 1 };
    uint16_t o = np_attr(b, 1, 2, s, 48, 48);
    np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 0, o, b, o);
    CHECK(strlen(g_h.np.artist) == 46 && g_h.np.title[0] == 0 && np_zero_tail(), "artist cut at 47 on a boundary");
    np_title("abc\xC3", 4, 10);   // the packet ends inside the value, mid character
    CHECK(!strcmp(g_h.np.title, "abc"), "cut by the packet end: the split character dropped");
    np_title("ab\0cd", 5, 5);
    CHECK(!strcmp(g_h.np.title, "ab") && np_zero_tail(), "an embedded NUL ends the value");
    np_title("\xE2\x82\xAC", 3, 3);
    CHECK(!strcmp(g_h.np.title, "\xE2\x82\xAC"), "a whole character, not cut: kept");

    // An AVRCP start: the first packet kept, the rest abandoned with AbortContinuingResponse.
    memset(s, 'x', 200);
    memcpy(s, "Long \xC3\xA9", 7);
    b[0] = 1;
    o = np_attr(b, 1, 1, s, 7, 300);
    np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 1, o, b, o);
    CHECK(!strcmp(g_h.np.title, "Long \xC3\xA9"), "AVRCP start: the first packet's part kept");
    EXPECT_CT(BT_RC_LBL_ABORT, 0x00, 0x41, 0x20);
    seq = g_h.np.seq;
    np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 2, 20, (const uint8_t *)"yyyyyyyyyyyyyyyyyyyy", 20);
    np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 3, 20, (const uint8_t *)"zzzzzzzzzzzzzzzzzzzz", 20);
    CHECK(!tx() && g_h.np.seq == seq && !strcmp(g_h.np.title, "Long \xC3\xA9"), "AVRCP continue and end: ignored");
    np_rsp(BT_RC_LBL_ABORT, 0x09, 0x41, 0, 0, NULL, 0);
    CHECK(!tx() && g_h.np.seq == seq, "the abort's answer: nothing");

    // An AVCTP-fragmented answer: the first fragment read, its continue and end dropped.
    {
        uint8_t p[300] = { BT_RC_LBL_ATTR << 4 | 0x04 | 0x02, 3, 0x11, 0x0E, 0x0C, 0x48, 0x00, 0x00, 0x19, 0x58, 0x20, 0x00 };
        uint8_t a[200] = { 1 };
        uint16_t an = np_attr(a, 1, 1, "Fragged", 7, 500);
        p[12] = 0x01, p[13] = 0xF5;   // the whole answer's length, past this fragment
        memcpy(p + 14, a, an);
        phone_pdu(g_rc_lcid, p, (uint16_t)(14u + an), 1021);
        CHECK(!strcmp(g_h.np.title, "Fragged") && !tx(), "AVCTP start: the first fragment read, no abort");
        seq = g_h.np.seq;
        uint8_t c[40] = { BT_RC_LBL_ATTR << 4 | 0x08 | 0x02 };
        memset(c + 1, 'q', 39);
        phone_pdu(g_rc_lcid, c, 40, 1021);
        c[0] = BT_RC_LBL_ATTR << 4 | 0x0C | 0x02;
        phone_pdu(g_rc_lcid, c, 40, 1021);
        CHECK(!tx() && g_h.np.seq == seq && !strcmp(g_h.np.title, "Fragged"), "AVCTP continue and end: dropped");
        p[1] = 0;   // a start too short for its header
        phone_pdu(g_rc_lcid, p, 3, 1021);
        CHECK(!tx() && g_h.np.seq == seq, "a 3-byte AVCTP start: dropped");
    }

    // Malformed answers: none reaches past what arrived, and those not ours change nothing.
    np_attrs("Base", "Who", "Where");
    seq = g_h.np.seq;
    b[0] = 9;   // the count says nine, one arrives
    o = np_attr(b, 1, 1, "Base", 4, 4);
    np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 0, o, b, o);
    CHECK(np_is("Base", "", "") && g_h.np.seq == (uint8_t)(seq + 1), "a count that lies: what arrived, the rest absent");
    np_attrs("Base", "Who", "Where");
    seq = g_h.np.seq;
    b[0] = 1;
    o = np_attr(b, 1, 1, "Base", 4, 0xFFFF);
    np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 0, 0xFFFF, b, o);
    CHECK(np_is("Base", "", "") && np_zero_tail(), "value length 0xFFFF and parameter length 0xFFFF: clipped");
    b[0] = 3;   // a duplicate and an unknown ID: the first title kept, artist from the third
    o = np_attr(b, 1, 1, "First", 5, 5);
    o = np_attr(b, o, 1, "Second", 6, 6);
    o = np_attr(b, o, 6, "Genre", 5, 5);
    np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 0, o, b, o);
    CHECK(np_is("First", "", ""), "duplicate ID: the first kept; ID 6 ignored");
    b[0] = 2;
    o = np_attr(b, 1, 2, "Who", 3, 3);
    b[o++] = 0, b[o++] = 0, b[o++] = 0;   // a header cut short after a whole attribute
    np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 0, o, b, o);
    CHECK(np_is("", "Who", ""), "a header cut short: ignored");
    seq = g_h.np.seq;
    np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 0, 0, NULL, 0);
    CHECK(np_is("", "", "") && g_h.np.seq == (uint8_t)(seq + 1), "no parameters: nothing to show");
    np_attrs("Base", "Who", "Where");
    seq = g_h.np.seq;
    rc_send(BT_RC_LBL_ATTR << 4 | 2, (const uint8_t[]){ 0x0C, 0x48, 0x00, 0x00, 0x19, 0x58, 0x20, 0x00, 0x00 }, 9);
    np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x31, 0, 1, (const uint8_t[]){ 0 }, 1);   // wrong PDU for the label
    {
        uint8_t f[20] = { 0x0C, 0x48, 0x00, 0x00, 0x11, 0x22, 0x20, 0x00, 0x00, 0x01, 0x00 };   // another company
        rc_send(BT_RC_LBL_ATTR << 4 | 2, f, 11);
        f[4] = 0x19, f[5] = 0x58, f[2] = 0x7C;   // not vendor-dependent
        rc_send(BT_RC_LBL_ATTR << 4 | 2, f, 11);
        f[2] = 0x00;
        rc_send(BT_RC_LBL_ATTR << 4 | 3, f, 11);   // IPID set
        f[0] = 0x01;
        rc_send(BT_RC_LBL_ATTR << 4, f, 11);   // a command, not a response: the Target refuses it
        CHECK(host_pdu() && g_pdu[0] == (BT_RC_LBL_ATTR << 4 | 2) && g_pdu[3] == 0x0A, "a command on the attribute label: the Target's REJECTED");
    }
    uint8_t pt0 = g_h.rc.pt;
    np_rsp(BT_RC_LBL_PLAY, 0x0C, 0x20, 0, 1, (const uint8_t[]){ 0 }, 1);    // attributes on the play label
    np_rsp(BT_RC_LBL_TRACK, 0x0C, 0x20, 0, 1, (const uint8_t[]){ 0 }, 1);   // and on the track label
    rc_send(BT_RC_LBL_TRACK << 4 | 2, (const uint8_t[]){ 0x09, 0x48, 0x7C, 0x44, 0x00 }, 5);   // a pass answer on 12
    rc_send(BT_RC_LBL_PLAY << 4 | 2, (const uint8_t[]){ 0x09, 0x48, 0x7C, 0x46, 0x00 }, 5);
    CHECK(!tx() && g_h.np.seq == seq && np_is("Base", "Who", "Where") && g_h.rc.pt == pt0,
          "short, wrong PDU, wrong company, pass-through, IPID, wrong label: all ignored");

    // A refused attribute request clears the text.
    np_rsp(BT_RC_LBL_ATTR, 0x0A, 0x20, 0, 1, (const uint8_t[]){ 0x01 }, 1);
    CHECK(np_is("", "", "") && g_h.np.seq == (uint8_t)(seq + 1), "REJECTED: text cleared");

    // A request never answered is given up after about three seconds, then sent again.
    NP_EVT(BT_RC_LBL_TRACK, 0x0D, 0x02, TRACK_ID);
    EXPECT_CT(BT_RC_LBL_TRACK, 0x03, 0x31, 0x02, 0, 0, 0, 0);
    EXPECT_ATTR_REQ();
    NP_EVT(BT_RC_LBL_TRACK, 0x0F, 0x02, TRACK_ID);
    g_now += 1000000;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx() && (g_h.np.flags & BT_NP_ATTR_OUT), "one second: still waiting");
    g_now += 2300000;
    bt_host_tick(&g_h, g_now);
    EXPECT_ATTR_REQ();
    EXPECT_STATUS_REQ();   // the one the track change owed, behind the first, which timed out too
    np_attrs("Late", "", "");
    CHECK(np_is("Late", "", ""), "the retry's answer stored");

    // Track events refused: the text once, then again at each play status change.
    NP_EVT(BT_RC_LBL_TRACK, 0x0A, 0x02);
    EXPECT_ATTR_REQ();
    CHECK(g_h.np.flags & BT_NP_EV(0, BT_NP_OFF), "track refused: off for this channel");
    np_attrs("Once", "", "");
    NP_EVT(BT_RC_LBL_TRACK, 0x0D, 0x02, TRACK_ID);
    CHECK(!tx(), "track off: a CHANGED is not ours");
    NP_EVT(BT_RC_LBL_PLAY, 0x0D, 0x01, 0x02);
    EXPECT_CT(BT_RC_LBL_PLAY, 0x03, 0x31, 0x01, 0, 0, 0, 0);
    EXPECT_ATTR_REQ();
    np_attrs("Twice", "", "");
    CHECK(np_is("Twice", "", "") && !bt_rc_toggle_pauses(&g_h), "fetched on the play change; paused");
    // Play events refused (NOT_IMPLEMENTED): the toggle goes back to its guess from the stream.
    NP_EVT(BT_RC_LBL_PLAY, 0x08, 0x01);
    g_h.av.state = BT_AV_STREAMING;
    CHECK(!tx() && !(g_h.np.flags & BT_NP_PS_KNOWN) && bt_rc_toggle_pauses(&g_h), "play status gone: streaming, so pause");
    g_h.av.state = BT_AV_IDLE;

    // Owed registrations wait out a full queue, then go in order.
    g_h.np.flags = BT_NP_EV(0, BT_NP_HELD);
    g_h.acl_credits = 0;
    uint16_t full0 = g_h.n[BT_N_QUEUE_FULL];
    uint8_t e[64] = { 0 };
    for (int i = 0; i < 40 && g_h.n[BT_N_QUEUE_FULL] == full0; i++) sigcmd(0x08, e, 64);
    full0 = g_h.n[BT_N_QUEUE_FULL];
    for (int i = 0; i < 40 && g_h.n[BT_N_QUEUE_FULL] == full0; i++) sigcmd(0x08, e, 0);
    NP_EVT(BT_RC_LBL_TRACK, 0x0D, 0x02, TRACK_ID);
    CHECK((g_h.np.flags & BT_NP_EV(0, BT_NP_OWED)) && (g_h.np.flags & BT_NP_ATTR_OWED), "queue full: both owed");
    g_h.acl_credits = 3;
    int got = 0;
    while (tx()) {
        if (rd16(g_out + 6) == g_rc_pcid) {
            uint8_t lb = g_out[8] >> 4, pdu = g_out[8 + 3 + 6];
            if (got == 0) CHECK(lb == BT_RC_LBL_TRACK && pdu == 0x31, "the registration first (%u 0x%02X)", lb, pdu);
            if (got == 1) CHECK(lb == BT_RC_LBL_ATTR && pdu == 0x20, "then the request (%u 0x%02X)", lb, pdu);
            got++;
        }
        nocp(1);
    }
    CHECK(got == 2 && (g_h.np.flags & BT_NP_ATTR_OUT), "both sent once (%d)", got);
    np_attrs("Kept", "Who", "");

    // bt_host_init and link down clear the text and move seq; the toggle guesses again.
    seq = g_h.np.seq;
    disconnect();
    CHECK(np_is("", "", "") && g_h.np.seq == (uint8_t)(seq + 1) && !g_h.np.flags && !g_h.rc.ch, "link down: text gone, seq moved");
}

// ---- Now playing progress: GetPlayStatus, the playing time attribute and the position anchor ----

#define U32_BE(v) (uint8_t)((v) >> 24), (uint8_t)((v) >> 16), (uint8_t)((v) >> 8), (uint8_t)(v)
static void np_status_rsp(uint8_t code, uint32_t len, uint32_t pos, uint8_t ps) {
    const uint8_t d[9] = { U32_BE(len), U32_BE(pos), ps };
    np_rsp(BT_RC_LBL_STATUS, code, 0x30, 0, 9, d, 9);
}
// A title and a playing time (attribute 7) of n bytes, declared as declared (more than n: cut by the packet end).
static void np_attrs_ms(const char *ms, uint16_t n, uint16_t declared) {
    uint8_t b[600] = { 2 };
    uint16_t o = np_attr(b, 1, 1, "T", 1, 1);
    o = np_attr(b, o, 7, ms, n, declared);
    np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 0, o, b, o);
}
static uint32_t pos_now(void) { return bt_rc_np_pos(&g_h, g_now); }
static void align_now(void) { g_now = (g_now | 0xFFFFFu) + 1u; }   // the request clock's 2^20 us tick starts here
// The heartbeat: a tick every 0.5 s for us, everything sent drained unanswered. Returns the GetPlayStatus count.
static int tick_for(uint32_t us) {
    int asks = 0;
    for (uint32_t t = 0; t < us; t += 500000u) {
        g_now += 500000u;
        bt_host_tick(&g_h, g_now);
        while (tx()) {
            if (g_type != BT_PKT_ACL) {
                cc(rd16(g_out), 0, NULL, 0), cs(rd16(g_out), 0);
                continue;
            }
            if (rd16(g_out + 6) == g_rc_pcid && (g_out[8] >> 4) == BT_RC_LBL_STATUS && g_out[8 + 3 + 6] == 0x30) asks++;
            nocp(1);
        }
    }
    return asks;
}
// A play status CHANGED: registered again and asked; then the INTERIM of the new registration.
static void np_play_change(uint8_t ps, int line) {
    NP_EVT(BT_RC_LBL_PLAY, 0x0D, 0x01, ps);
    expect_ct(BT_RC_LBL_PLAY, 0x03, 0x31, (const uint8_t[]){ 0x01, 0, 0, 0, 0 }, 5, line);
    expect_ct(BT_RC_LBL_STATUS, 0x01, 0x30, (const uint8_t *)"", 0, line);
    NP_EVT(BT_RC_LBL_PLAY, 0x0F, 0x01, ps);
    CHECK(!tx(), "line %d: the INTERIM after a change asks nothing more", line);
}
#define NP_PLAY_CHANGE(ps) np_play_change(ps, __LINE__)
#define NP_U BT_NP_UNKNOWN

static void progress_tests(void) {
    BtHostOps ops = { bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, NULL, t_vol_get, t_vol_set, NULL AAC_OPS };
    bt_host_init(&g_h, &ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    config_script();
    connect(k_phone);
    encrypt(16);
    g_rc_pcid = 0x0062;
    g_rc_lcid = open_chan(BT_PSM_AVCTP, g_rc_pcid, 672);
    EXPECT_NP_REGS();
    // The fallback when the phone refuses the position event (pos_event_tests() covers the refusal itself).
    g_h.np.flags = (uint16_t)((g_h.np.flags & ~BT_NP_EV(2, BT_NP_OUT)) | BT_NP_EV(2, BT_NP_OFF));
    CHECK(!tx() && pos_now() == NP_U && g_h.np.len_ms == NP_U && !g_h.np.pf, "AVCTP open: no progress, nothing asked yet");

    // The first play report asks once; the answer anchors the position, which runs while playing.
    align_now();
    uint32_t t0 = g_now;
    NP_EVT(BT_RC_LBL_PLAY, 0x0F, 0x01, 0x01);
    EXPECT_STATUS_REQ();
    CHECK(!tx() && (g_h.np.pf & BT_NP_POS_OUT) && (g_h.np.pf & BT_NP_RUN), "play INTERIM playing: one request, running");
    np_status_rsp(0x0C, 225000, 83000, 1);
    CHECK(!tx() && g_h.np.len_ms == 225000 && pos_now() == 83000 && !(g_h.np.pf & (BT_NP_POS_OWED | BT_NP_POS_OUT)),
          "answer: length and position stored");
    g_now = t0 + 1500000;
    CHECK(pos_now() == 84500, "1.5 s on, playing: 84.5 s (%u)", pos_now());
    g_now = t0 + 10400000;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx(), "10.4 s after the ask: no periodic ask yet");
    g_now = t0 + 10500000;
    bt_host_tick(&g_h, g_now);
    EXPECT_STATUS_REQ();
    CHECK(pos_now() == 93500, "the periodic ask leaves the anchor running (%u)", pos_now());
    np_status_rsp(0x0C, 225000, 150000, 1);   // the phone was seeked meanwhile
    CHECK(pos_now() == 150000, "a seek on the phone: the answer moves the position");

    // Pause: frozen at the change at once, then the phone's own figure; no periodic asks while paused.
    g_now += 2000000;
    NP_PLAY_CHANGE(0x02);
    CHECK(!(g_h.np.pf & BT_NP_RUN) && pos_now() == 152000, "paused: frozen where it was (%u)", pos_now());
    g_now += 5000000;
    CHECK(pos_now() == 152000, "paused 5 s: still frozen");
    np_status_rsp(0x0C, 225000, 151800, 2);
    CHECK(pos_now() == 151800 && g_h.np.ps == 2, "the phone's position while paused");
    CHECK(tick_for(60000000) == 0 && pos_now() == 151800, "paused a minute: no asks, no movement");

    // Resume: runs from the frozen position at once, then the phone's figure.
    NP_PLAY_CHANGE(0x01);
    g_now += 2000000;
    CHECK((g_h.np.pf & BT_NP_RUN) && pos_now() == 153800, "resumed: running from the pause (%u)", pos_now());
    np_status_rsp(0x0C, 225000, 154000, 1);
    CHECK(pos_now() == 154000, "resumed: the phone's figure");

    // A request out when the state changes: its answer is dropped and the request goes again.
    NP_EVT(BT_RC_LBL_PLAY, 0x0D, 0x01, 0x02);
    EXPECT_CT(BT_RC_LBL_PLAY, 0x03, 0x31, 0x01, 0, 0, 0, 0);
    EXPECT_STATUS_REQ();
    NP_EVT(BT_RC_LBL_PLAY, 0x0F, 0x01, 0x02);
    NP_EVT(BT_RC_LBL_PLAY, 0x0D, 0x01, 0x01);
    EXPECT_CT(BT_RC_LBL_PLAY, 0x03, 0x31, 0x01, 0, 0, 0, 0);
    CHECK(!tx() && (g_h.np.pf & BT_NP_POS_STALE) && (g_h.np.pf & BT_NP_POS_OWED), "changed while out: stale, owed again");
    uint32_t before = pos_now();
    np_status_rsp(0x0C, 225000, 99999, 2);
    CHECK(pos_now() == before && g_h.np.ps == 1 && (g_h.np.pf & BT_NP_RUN), "the stale answer: dropped, still playing");
    EXPECT_STATUS_REQ();
    np_status_rsp(0x0C, 225000, 160000, 1);
    NP_EVT(BT_RC_LBL_PLAY, 0x0F, 0x01, 0x01);
    CHECK(!tx() && pos_now() == 160000, "the fresh answer stored");

    // Attribute 7 beats the play status length; without it the play status length stands.
    NP_EVT(BT_RC_LBL_TRACK, 0x0F, 0x02, TRACK_ID);
    EXPECT_ATTR_REQ();
    CHECK(!tx(), "track INTERIM with the position known: no ask");
    np_attrs("A", "B", "C");
    CHECK(g_h.np.len_ms == 225000 && !(g_h.np.pf & BT_NP_LEN_ATTR), "no playing time: the play status length stands");
    NP_EVT(BT_RC_LBL_TRACK, 0x0D, 0x02, TRACK_ID);
    CHECK(pos_now() == NP_U && g_h.np.len_ms == NP_U, "track CHANGED: length and position cleared at once");
    EXPECT_CT(BT_RC_LBL_TRACK, 0x03, 0x31, 0x02, 0, 0, 0, 0);
    EXPECT_ATTR_REQ();
    EXPECT_STATUS_REQ();
    np_attrs_ms("180000", 6, 6);
    CHECK(g_h.np.len_ms == 180000 && (g_h.np.pf & BT_NP_LEN_ATTR) && pos_now() == NP_U, "attribute 7: the length");
    np_status_rsp(0x0C, 999999, 1000, 1);
    CHECK(g_h.np.len_ms == 180000 && pos_now() == 1000, "the play status length does not replace attribute 7");
    NP_EVT(BT_RC_LBL_TRACK, 0x0F, 0x02, TRACK_ID);
    EXPECT_ATTR_REQ();
    np_attrs("T", NULL, NULL);
    CHECK(g_h.np.len_ms == NP_U && !(g_h.np.pf & BT_NP_LEN_ATTR), "attribute 7 gone: its length goes with it");
    CHECK(!tx() && pos_now() == 1000, "position untouched by attributes");

    // Attribute 7 parsing.
    static const struct { const char *s; uint16_t n, declared; uint32_t want; } ms[] = {
        { "225013", 6, 6, 225013 }, { "", 0, 0, NP_U }, { "abc", 3, 3, NP_U }, { "12a", 3, 3, NP_U }, { "0", 1, 1, NP_U },
        { "000123", 6, 6, 123 }, { "4294967294", 10, 10, 4294967294u }, { "4294967295", 10, 10, NP_U },
        { "99999999999", 11, 11, NP_U }, { "18446744073709551617", 20, 20, NP_U }, { "123\0junk", 8, 8, 123 },
        { " 123", 4, 4, NP_U }, { "-5", 2, 2, NP_U }, { "1.5", 3, 3, NP_U }, { "123", 3, 6, NP_U },
        { "\xC3\xA9", 2, 2, NP_U }, { "1", 1, 1, 1 },
    };
    for (unsigned i = 0; i < sizeof ms / sizeof ms[0]; i++) {
        np_attrs_ms("777", 3, 3);
        np_attrs_ms(ms[i].s, ms[i].n, ms[i].declared);
        CHECK(g_h.np.len_ms == ms[i].want && !!(g_h.np.pf & BT_NP_LEN_ATTR) == (ms[i].want != NP_U),
              "playing time %u: %u, want %u", i, g_h.np.len_ms, ms[i].want);
    }

    // Four attributes cut short: text kept, a cut or missing playing time leaves the play status length.
    g_h.np.len_ms = 200000;
    g_h.np.pf &= (uint8_t)~BT_NP_LEN_ATTR;
    {
        uint8_t b[600] = { 4 };
        char al[200];
        memset(al, 'm', sizeof al);
        uint16_t o = np_attr(b, 1, 1, "Title", 5, 5);
        o = np_attr(b, o, 2, "Artist", 6, 6);
        o = np_attr(b, o, 3, "Album", 5, 5);
        o = np_attr(b, o, 7, "2400", 2, 6);   // the AVRCP start ends inside the playing time
        np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 1, o, b, o);
        CHECK(np_is("Title", "Artist", "Album") && g_h.np.len_ms == 200000, "playing time cut: text kept, length kept");
        EXPECT_CT(BT_RC_LBL_ABORT, 0x00, 0x41, 0x20);
        o = np_attr(b, 1, 1, "Title", 5, 5);
        o = np_attr(b, o, 2, "Artist", 6, 6);
        o = np_attr(b, o, 3, al, 150, 400);   // a long album runs past the end: no playing time at all
        np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 1, o, b, o);
        CHECK(strlen(g_h.np.album) == BT_NP_ALBUM - 1u && g_h.np.len_ms == 200000 && np_zero_tail(),
              "a long album pushes attribute 7 out: album cut, length kept");
        EXPECT_CT(BT_RC_LBL_ABORT, 0x00, 0x41, 0x20);
        o = np_attr(b, 1, 1, "Title", 5, 5);
        o = np_attr(b, o, 2, "Artist", 6, 6);
        o = np_attr(b, o, 3, "Album", 5, 5);
        o = np_attr(b, o, 7, "240000", 6, 6);
        b[o++] = 0, b[o++] = 0;   // a fifth header cut short
        np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, 0, o, b, o);
        CHECK(g_h.np.len_ms == 240000 && !tx(), "four whole attributes, then junk: the length from attribute 7");
    }
    np_attrs_ms("180000", 6, 6);

    // Clamp: the position stops at a known length.
    NP_PLAY_CHANGE(0x01);
    g_h.np.pf &= (uint8_t)~BT_NP_LEN_ATTR;
    np_status_rsp(0x0C, 10000, 9000, 1);
    g_now += 5000000;
    CHECK(pos_now() == 10000, "5 s on with 1 s left: clamped to the length (%u)", pos_now());

    // Not supported: 0xFFFFFFFF, REJECTED and NOT_IMPLEMENTED stop the periodic asks, not the asks at changes.
    NP_PLAY_CHANGE(0x01);
    np_status_rsp(0x0C, NP_U, NP_U, 1);
    CHECK(pos_now() == NP_U && g_h.np.len_ms == NP_U && (g_h.np.pf & BT_NP_NOSUP) && (g_h.np.pf & BT_NP_RUN),
          "0xFFFFFFFF: no position, no length, no periodic asks");
    CHECK(tick_for(30000000) == 0, "playing 30 s without a position: no asks");
    NP_PLAY_CHANGE(0x02);
    np_status_rsp(0x0A, 0, 0, 0);
    CHECK(pos_now() == NP_U && (g_h.np.pf & BT_NP_NOSUP) && !(g_h.np.pf & BT_NP_POS_OUT), "REJECTED: nothing learned");
    g_h.np.pf &= (uint8_t)~BT_NP_NOSUP;   // only to test the next refusal: it holds for the channel
    NP_PLAY_CHANGE(0x01);
    np_status_rsp(0x08, 0, 0, 0);
    CHECK(pos_now() == NP_U && (g_h.np.pf & BT_NP_NOSUP), "NOT_IMPLEMENTED: no periodic asks");
    g_h.np.pf &= (uint8_t)~BT_NP_NOSUP;

    // Short and malformed answers. Only a whole STABLE single packet with the PDU, on its own label, is read.
    NP_PLAY_CHANGE(0x01);
    np_status_rsp(0x0C, 300000, 5000, 1);
    NP_PLAY_CHANGE(0x01);
    {
        const uint8_t d[9] = { U32_BE(300000u), U32_BE(7777u), 1 };
        np_rsp(BT_RC_LBL_STATUS, 0x0C, 0x30, 1, 9, d, 9);    // an AVRCP start
        np_rsp(BT_RC_LBL_STATUS, 0x0C, 0x20, 0, 9, d, 9);    // the wrong PDU
        np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x30, 0, 9, d, 9);      // the right PDU on the attribute label
        np_rsp(BT_RC_LBL_TRACK, 0x0C, 0x30, 0, 9, d, 9);     // and on a registration label
        rc_send(BT_RC_LBL_STATUS << 4 | 3, (const uint8_t[]){ 0x0C, 0x48, 0x00, 0x00, 0x19, 0x58, 0x30, 0, 0, 9 }, 10);   // IPID
        CHECK(!tx() && (g_h.np.pf & BT_NP_POS_OUT) && pos_now() != 7777 && g_h.np.len_ms == 300000,
              "start, wrong PDU, wrong label, IPID: ignored, still waiting");
        np_rsp(BT_RC_LBL_STATUS, 0x0C, 0x30, 0, 9, d, 5);    // declares 9, 5 arrive
        CHECK(!(g_h.np.pf & BT_NP_POS_OUT) && pos_now() != 7777 && g_h.np.len_ms == 300000, "short: the request ends, nothing learned");
        np_rsp(BT_RC_LBL_STATUS, 0x0C, 0x30, 0, 9, d, 9);
        CHECK(pos_now() != 7777, "an answer nobody asked for: ignored");
        NP_PLAY_CHANGE(0x01);
        np_rsp(BT_RC_LBL_STATUS, 0x0F, 0x30, 0, 9, d, 9);    // INTERIM is no answer to a STATUS command
        CHECK(!(g_h.np.pf & BT_NP_POS_OUT) && pos_now() != 7777, "INTERIM: the request ends, nothing learned");
        NP_PLAY_CHANGE(0x01);
        np_rsp(BT_RC_LBL_STATUS, 0x0C, 0x30, 0, 0xFFFF, d, 9);   // a parameter length that lies, all 9 there
        CHECK(pos_now() == 7777, "a parameter length past the packet: clipped to what arrived, read");
    }

    // Timeout: about three seconds, then given up; a request owed behind it goes then.
    align_now();
    NP_PLAY_CHANGE(0x02);
    g_now += 2000000;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx() && (g_h.np.pf & BT_NP_POS_OUT), "2 s: still waiting");
    g_now += 1200000;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx() && !(g_h.np.pf & BT_NP_POS_OUT), "3.2 s: given up, paused so nothing resent");
    np_status_rsp(0x0C, 300000, 1, 2);
    CHECK(pos_now() != 1, "the late answer: ignored");
    align_now();
    NP_PLAY_CHANGE(0x01);
    NP_EVT(BT_RC_LBL_PLAY, 0x0D, 0x01, 0x02);
    EXPECT_CT(BT_RC_LBL_PLAY, 0x03, 0x31, 0x01, 0, 0, 0, 0);
    CHECK(!tx(), "changed with one out: owed behind it");
    NP_EVT(BT_RC_LBL_PLAY, 0x0F, 0x01, 0x02);
    g_now += 3200000;
    bt_host_tick(&g_h, g_now);
    EXPECT_STATUS_REQ();
    np_status_rsp(0x0C, 300000, 42000, 2);
    CHECK(pos_now() == 42000, "the resend after the timeout answered");
    NP_PLAY_CHANGE(0x01);
    CHECK(tick_for(11000000) == 1, "playing, the phone silent: asked again about every 10.5 s");

    // 32-bit microsecond wrap: two hours of play with the phone silent, crossing it twice, still exact.
    g_now = 0xFFFFFFFFu - 700000u;
    NP_PLAY_CHANGE(0x01);
    np_status_rsp(0x0C, 0, 1000, 1);   // length 0: unknown, nothing clamps
    CHECK(g_h.np.len_ms == NP_U, "length 0: unknown");
    for (int h = 0; h < 2; h++) tick_for(3600000000u);
    CHECK(pos_now() == 1000u + 7200000u, "two hours across two wraps: %u", pos_now());
    // A pause across a wrap stays frozen; play resumes from it.
    NP_PLAY_CHANGE(0x02);
    np_status_rsp(0x0C, 0, 500000, 2);
    tick_for(3600000000u);
    tick_for(1200000000u);
    CHECK(pos_now() == 500000, "paused 80 minutes across a wrap: frozen (%u)", pos_now());
    NP_PLAY_CHANGE(0x01);
    g_now += 1000;
    CHECK(pos_now() == 500001, "resumed: runs on from the pause (%u)", pos_now());
    np_status_rsp(0x0C, 0, 500000, 1);

    // Play events refused: the stream guess drives the clock; the phone's play status in the answer is not stored.
    NP_EVT(BT_RC_LBL_PLAY, 0x08, 0x01);
    EXPECT_STATUS_REQ();   // the guess (not streaming) stopped the clock: asked
    CHECK(!(g_h.np.flags & BT_NP_PS_KNOWN) && !(g_h.np.pf & BT_NP_RUN), "play status refused: the guess, not streaming");
    np_status_rsp(0x0C, 0, 600000, 1);
    CHECK(!(g_h.np.flags & BT_NP_PS_KNOWN) && !(g_h.np.pf & BT_NP_RUN) && pos_now() == 600000,
          "the answer's play status ignored once play events are refused");
    g_h.av.state = BT_AV_STREAMING;
    bt_host_tick(&g_h, g_now);
    EXPECT_STATUS_REQ();
    np_status_rsp(0x0C, 0, 600000, 2);
    g_now += 3000;
    CHECK((g_h.np.pf & BT_NP_RUN) && pos_now() == 600003, "streaming: the clock runs (%u)", pos_now());
    g_h.av.state = BT_AV_IDLE;
    bt_host_tick(&g_h, g_now);
    EXPECT_STATUS_REQ();
    g_now += 5000;
    CHECK(!(g_h.np.pf & BT_NP_RUN) && pos_now() == 600003, "the stream stops: frozen (%u)", pos_now());

    disconnect();
    CHECK(pos_now() == NP_U && g_h.np.len_ms == NP_U && !g_h.np.pf, "link down: progress cleared");
}

// ---- The playback position event (0x05): registered with the others, it replaces the periodic asks ----

static void pos_event_tests(void) {
    BtHostOps ops = { bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, NULL, t_vol_get, t_vol_set, NULL AAC_OPS };
    bt_host_init(&g_h, &ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    config_script();
    connect(k_phone);
    encrypt(16);
    g_rc_pcid = 0x0063;
    g_rc_lcid = open_chan(BT_PSM_AVCTP, g_rc_pcid, 672);
    EXPECT_NP_REGS();   // the third registration: event 0x05 with a 30 s interval on label 13
    CHECK(!tx() && (g_h.np.flags & BT_NP_EV(2, BT_NP_OUT)), "position registration out");
    CHECK(!(g_h.np.flags & BT_NP_EV(2, BT_NP_HELD | BT_NP_OFF)), "registration out: neither held nor refused");

    // Its INTERIM anchors the position; the play INTERIM's first ask still goes once.
    align_now();
    uint32_t t0 = g_now;
    NP_EVT(BT_RC_LBL_PLAY, 0x0F, 0x01, 0x01);
    EXPECT_STATUS_REQ();
    NP_EVT(BT_RC_LBL_POS, 0x0F, 0x05, U32_BE(83000u));
    CHECK(!tx() && (g_h.np.flags & BT_NP_EV(2, BT_NP_HELD)) && pos_now() == 83000 && (g_h.np.pf & BT_NP_RUN),
          "position INTERIM: anchored at 83 s, running, nothing sent");
    np_status_rsp(0x0C, 225000, 83000, 1);
    g_now = t0 + 1500000;
    CHECK(pos_now() == 84500, "1.5 s on: 84.5 s (%u)", pos_now());
    CHECK(tick_for(60000000) == 0, "registered, playing a minute with no CHANGED: no periodic asks");

    // CHANGED (the interval, or a seek): the payload is the new anchor; registered again, no GetPlayStatus.
    uint32_t t1 = g_now;
    uint8_t seq = g_h.np.seq;
    NP_EVT(BT_RC_LBL_POS, 0x0D, 0x05, U32_BE(150000u));
    CHECK(pos_now() == 150000 && (g_h.np.flags & BT_NP_EV(2, BT_NP_OUT)), "CHANGED: anchored at the payload, registered again");
    EXPECT_POS_REG();
    CHECK(!tx(), "CHANGED: only the registration goes");
    NP_EVT(BT_RC_LBL_POS, 0x0F, 0x05, U32_BE(150000u));
    g_now = t1 + 2000000;
    CHECK(!tx() && pos_now() == 152000, "the new INTERIM: still running from the anchor (%u)", pos_now());
    NP_EVT(BT_RC_LBL_POS, 0x0D, 0x05, U32_BE(10000u));   // a seek backwards
    EXPECT_POS_REG();
    CHECK(!tx() && pos_now() == 10000, "seek back: the payload wins (%u)", pos_now());
    NP_EVT(BT_RC_LBL_POS, 0x0F, 0x05, U32_BE(10000u));
    CHECK(g_h.np.seq == seq, "position events and seeks leave the text count alone, so no notify event");

    // Paused: the anchor freezes; a CHANGED while paused anchors without running.
    NP_PLAY_CHANGE(0x02);
    np_status_rsp(0x0C, 225000, 10000, 2);
    NP_EVT(BT_RC_LBL_POS, 0x0D, 0x05, U32_BE(20000u));
    EXPECT_POS_REG();
    g_now += 5000000;
    CHECK(pos_now() == 20000 && !(g_h.np.pf & BT_NP_RUN), "paused: a CHANGED anchors, frozen (%u)", pos_now());
    NP_EVT(BT_RC_LBL_POS, 0x0F, 0x05, U32_BE(20000u));
    CHECK(tick_for(60000000) == 0, "paused a minute, registered: no asks");
    NP_PLAY_CHANGE(0x01);
    np_status_rsp(0x0C, 225000, 20000, 1);

    // 0xFFFFFFFF: no track selected. Unknown, but the event stays registered and the asks stay off.
    NP_EVT(BT_RC_LBL_POS, 0x0D, 0x05, U32_BE(0xFFFFFFFFu));
    EXPECT_POS_REG();
    NP_EVT(BT_RC_LBL_POS, 0x0F, 0x05, U32_BE(0xFFFFFFFFu));
    CHECK(pos_now() == NP_U && !(g_h.np.pf & BT_NP_NOSUP) && (g_h.np.flags & BT_NP_EV(2, BT_NP_HELD)),
          "0xFFFFFFFF: position unknown, not refused");
    CHECK(tick_for(30000000) == 0, "unknown while registered: no periodic asks");

    // Short, the wrong event ID, and an answer on another label: ignored.
    NP_EVT(BT_RC_LBL_POS, 0x0D, 0x05, 0, 0, 1);
    NP_EVT(BT_RC_LBL_POS, 0x0D, 0x01, U32_BE(5000u));
    NP_EVT(BT_RC_LBL_TRACK, 0x0D, 0x05, U32_BE(5000u));
    CHECK(pos_now() == NP_U && (g_h.np.flags & BT_NP_EV(2, BT_NP_HELD)), "short, wrong event, wrong label: ignored");
    while (tx()) nocp(1);   // the wrong label's track event is not ours to judge here

    // Refused: REJECTED leaves it off, and GetPlayStatus runs every 10.5 s while playing in its place.
    NP_EVT(BT_RC_LBL_POS, 0x0D, 0x05, U32_BE(40000u));
    EXPECT_POS_REG();
    NP_EVT(BT_RC_LBL_POS, 0x0A, 0x05);
    CHECK((g_h.np.flags & BT_NP_EV(2, BT_NP_OFF)) && !(g_h.np.flags & BT_NP_EV(2, BT_NP_HELD | BT_NP_OUT)) &&
              (g_h.np.flags & BT_NP_PS_KNOWN),
          "REJECTED: off; the play status stays known");
    EXPECT_STATUS_REQ();   // the fallback: the last ask was over 10.5 s ago, so the first one is due at once
    np_status_rsp(0x0C, 225000, 40000, 1);
    CHECK(!tx() && pos_now() == 40000, "refused: one ask, answered");
    align_now();
    CHECK(tick_for(22000000) == 2, "refused, playing 22 s: asked every 10.5 s");
    disconnect();

    // NOT_IMPLEMENTED on a fresh channel with nothing known: one ask at once, then periodic.
    connect(k_phone);
    encrypt(16);
    g_rc_lcid = open_chan(BT_PSM_AVCTP, g_rc_pcid, 672);
    EXPECT_NP_REGS();
    NP_EVT(BT_RC_LBL_POS, 0x08, 0x05);
    EXPECT_STATUS_REQ();
    CHECK((g_h.np.flags & BT_NP_EV(2, BT_NP_OFF)), "NOT_IMPLEMENTED: off, the first ask goes");
    disconnect();
    CHECK(!g_h.np.flags, "link down: the registrations go with it");
}

// ---- Bluetooth return on disconnect: when the link counts as gone, and the arm the auto switch keeps ----

static bool t_gone(void) { return bt_auto_link_gone(&g_h, true); }
static void return_tests(void) {
    // The rule, as bt_audio.c drives it: armed only by a move, spent once, dropped by anything else.
    uint8_t ret = BT_AUTO_NONE;   // a reboot: zeroed .bss is nothing armed
    CHECK(bt_auto_return(&ret, true, T_BT, T_BT, true) == BT_AUTO_NONE, "reboot: nothing to return to");
    ret = bt_auto_arm(ret, T_BT, T_BT);
    CHECK(ret == BT_AUTO_NONE, "Bluetooth chosen by hand, then a stream start: not armed");
    ret = bt_auto_arm(ret, 0, T_BT);
    CHECK(ret == 1, "auto switch from USB: armed with USB");
    ret = bt_auto_arm(ret, T_BT, T_BT);
    CHECK(ret == 1, "pause and resume on Bluetooth: the arm kept");
    CHECK(bt_auto_return(&ret, true, T_BT, T_BT, false) == BT_AUTO_NONE && ret == 1, "link up (paused, suspended): held");
    CHECK(bt_auto_return(&ret, true, T_BT, T_BT, true) == 1 && ret == BT_AUTO_NONE, "link gone: back to USB, spent");
    CHECK(bt_auto_return(&ret, true, T_BT, T_BT, true) == BT_AUTO_NONE, "spent: nothing a second time");
    ret = bt_auto_arm(ret, 3, T_BT);
    CHECK(bt_auto_return(&ret, false, T_BT, T_BT, true) == BT_AUTO_NONE && ret == BT_AUTO_NONE, "auto switch off: dropped");
    ret = bt_auto_arm(ret, 3, T_BT);
    CHECK(bt_auto_return(&ret, true, 2, T_BT, true) == BT_AUTO_NONE && ret == BT_AUTO_NONE,
          "another input playing or queued: dropped, nothing requested");
    ret = bt_auto_arm(ret, 3, T_BT);
    uint8_t r = bt_auto_return(&ret, true, T_BT, T_BT, true);
    CHECK(r == 4 && ret == BT_AUTO_NONE, "the previous input (3) is requested once; if refused, Bluetooth stays");
    ret = bt_auto_arm(BT_AUTO_NONE, 0, T_BT);
    CHECK(bt_auto_flags(NULL, ret) == BT_NOTE_F_ARMED && bt_auto_flags(NULL, BT_AUTO_NONE) == 0, "the armed flag");

    // When the link is gone: the real host through its states.
    BtHostOps ops = { bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, NULL, NULL, NULL, NULL AAC_OPS };
    bt_host_init(&g_h, &ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    CHECK(!t_gone(), "host configuring (a controller restart): held");
    config_script();
    CHECK(t_gone() && !bt_auto_link_gone(&g_h, false), "ready, no phone: gone, but never with the controller down");
    connect(k_phone);
    encrypt(16);
    CHECK(!t_gone() && bt_auto_play(&g_h) != 0, "connected: held");
    uint16_t sig = open_chan(BT_PSM_AVDTP, 0x0080, 895);
    uint8_t cfg[12] = { 1 << 2, 2 << 2, 0x01, 0, 0x07, 6, 0, 0, 0x21, 0x15, 2, 53 }, seid[1] = { 1 << 2 };
    CHECK(av(sig, 0x03, cfg, 12) == 2 && av(sig, 0x06, seid, 1) == 2, "configured and opened");
    open_chan(BT_PSM_AVDTP, 0x0081, 895);
    CHECK(av(sig, 0x07, seid, 1) == 2 && g_h.av.state == BT_AV_STREAMING && !t_gone(), "streaming: held");
    CHECK(bt_auto_flags(&g_h, 1) == (BT_NOTE_F_CONNECTED | BT_NOTE_F_STREAMING | BT_NOTE_F_ARMED), "flags while streaming");
    CHECK(av(sig, 0x09, seid, 1) == 2 && g_h.av.state != BT_AV_STREAMING && !t_gone(), "suspended (a pause): held");
    CHECK(av(sig, 0x08, seid, 1) == 2 && !t_gone(), "media closed: held while the link stays");
    disconnect();
    CHECK(t_gone() && bt_auto_play(&g_h) == 0 && bt_auto_flags(&g_h, 0) == 0, "the phone disconnects: gone");

    // A reconnect round, a stale-link retry waiting to page, and the retry window ending.
    BtHostOps rops = { rc_bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, rc_bond_at, NULL, NULL, NULL AAC_OPS };
    rc_ready(&rops);
    CHECK(!t_gone(), "paging the newest bond: held");
    conn_complete(k_bonds[0], 0x0B, 0);   // the controller still holds a stale link to it
    CHECK(!t_gone(), "0x0B: retry armed, the round goes on: held");
    for (unsigned b = 1; b < 3; b++) {
        EXPECT_PAGE(k_bonds[b]);
        cs(0x0405, 0);
        conn_complete(k_bonds[b], 0x04, 0);
    }
    CHECK(RETRY_WAITING && !t_gone(), "round over, waiting to retry: held");
    RETRY_PAGE(0);
    CHECK(!t_gone(), "the retry page out: held");
    cs(0x0405, 0);
    conn_complete(k_bonds[0], 0x00, HANDLE);
    CHECK(g_h.connected && !t_gone(), "the retry reaches the phone: held, no return then a second switch");
    disconnect();
    while (tx()) {}   // the reconnect's own steps: not under test here
    rc_ready(&rops);
    conn_complete(k_bonds[0], 0x0B, 0);
    for (unsigned b = 1; b < 3; b++) {
        EXPECT_PAGE(k_bonds[b]);
        cs(0x0405, 0);
        conn_complete(k_bonds[b], 0x04, 0);
    }
    RETRY_PAGE(0);
    cs(0x0405, 0x0C);
    CHECK(!tx() && g_h.ini == 0 && g_h.retry == 0 && t_gone(), "the retry ends without the phone: gone");
}

// Valid UTF-8 from a small pool of 1- to 4-byte characters; the length in bytes.
static uint16_t np_rand_utf8(char *s, uint16_t max) {
    static const char *pool[] = { "a", "Z", " ", "\xC3\xA9", "\xC5\x93", "\xE2\x80\x94", "\xE6\x97\xA5", "\xF0\x9F\x8E\xB5", "\xF0\x9D\x84\x9E" };
    uint16_t n = 0;
    while (n < max) {
        const char *c = pool[rnd() % (sizeof pool / sizeof pool[0])];
        size_t k = strlen(c);
        if (n + k > max) break;
        memcpy(s + n, c, k);
        n = (uint16_t)(n + k);
    }
    return n;
}
// The longest prefix of v within cap - 1 bytes that ends on a character boundary.
static uint16_t np_expect(const char *v, uint16_t n, uint8_t cap) {
    uint16_t k = n < cap - 1u ? n : (uint16_t)(cap - 1u);
    while (k && k < n && ((uint8_t)v[k] & 0xC0u) == 0x80u) k--;
    return k;
}

// Random answers on the fixed labels; every well-formed attribute answer checked against an oracle.
static void np_fuzz(int rounds) {
    BtHostOps ops = { bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, NULL, t_vol_get, t_vol_set, NULL AAC_OPS };
    bt_host_init(&g_h, &ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    config_script();
    connect(k_phone);
    encrypt(16);
    g_rc_pcid = 0x0061;
    g_rc_lcid = open_chan(BT_PSM_AVCTP, g_rc_pcid, 672);
    EXPECT_NP_REGS();
    static const uint8_t pdus[5] = { 0x20, 0x31, 0x41, 0x10, 0x30 }, codes[6] = { 0x0C, 0x0D, 0x0F, 0x0A, 0x08, 0x09 };
    int oracles = 0, bad = 0, pos_oracles = 0, ev_oracles = 0, asks = 0;
    for (int r = 0; r < rounds; r++) {
        uint8_t b[600] = { 0 };
        char v[3][200];
        uint16_t vn[3] = { 0, 0, 0 }, o = 1;
        unsigned kind = rnd() % 5;
        if (kind == 0) {   // a well-formed STABLE answer: the oracle
            const uint8_t cap[3] = { BT_NP_TITLE, BT_NP_ARTIST, BT_NP_ALBUM };
            bool last_cut = rnd() & 1, with_ms = !last_cut && (rnd() & 1);
            for (unsigned i = 0; i < 3; i++) {
                vn[i] = np_rand_utf8(v[i], (uint16_t)(rnd() % 120));
                uint16_t declared = (uint16_t)(i == 2 && last_cut ? vn[i] + rnd() % 300 : vn[i]);
                o = np_attr(b, o, i + 1u, v[i], vn[i], declared);
            }
            b[0] = 3;
            uint32_t ms = 1u + rnd() % 3600000u, len0 = g_h.np.len_ms;
            bool attr0 = (g_h.np.pf & BT_NP_LEN_ATTR) != 0;
            char d[12];
            if (with_ms) {   // never after a cut album, which would swallow it
                int dn = snprintf(d, sizeof d, "%u", ms);
                o = np_attr(b, o, 7, d, (uint16_t)dn, (uint16_t)dn);
                b[0] = 4;
            }
            np_rsp(BT_RC_LBL_ATTR, 0x0C, 0x20, (uint8_t)(rnd() % 4 == 0), (uint16_t)(rnd() & 1 ? o : 0xFFFF), b, o);
            const char *f[3] = { g_h.np.title, g_h.np.artist, g_h.np.album };
            bool ok = np_zero_tail();
            for (unsigned i = 0; i < 3; i++) {
                uint16_t k = np_expect(v[i], vn[i], cap[i]);
                ok &= strlen(f[i]) == k && !memcmp(f[i], v[i], k);
            }
            uint32_t want = with_ms ? ms : attr0 ? BT_NP_UNKNOWN : len0;
            ok &= g_h.np.len_ms == want;
            if (!ok) bad++;
            oracles++;
        } else if (kind == 1 && (g_h.np.pf & (BT_NP_POS_OUT | BT_NP_POS_STALE)) == BT_NP_POS_OUT) {
            // A well-formed GetPlayStatus answer to the request out: the position oracle.
            uint32_t len = rnd() % 8 ? rnd() % 600000u : (rnd() & 1 ? 0u : BT_NP_UNKNOWN);
            uint32_t pos = rnd() % 8 ? rnd() % 700000u : BT_NP_UNKNOWN;
            uint32_t len_want = g_h.np.pf & BT_NP_LEN_ATTR ? g_h.np.len_ms : len ? len : BT_NP_UNKNOWN;
            np_status_rsp(0x0C, len, pos, (uint8_t)(rnd() % 5));
            uint32_t p_want = pos == BT_NP_UNKNOWN ? pos : len_want != BT_NP_UNKNOWN && pos > len_want ? len_want : pos;
            if (g_h.np.len_ms != len_want || bt_rc_np_pos(&g_h, g_now) != p_want || (g_h.np.pf & BT_NP_POS_OUT)) bad++;
            pos_oracles++;
        } else if (kind == 2 && (g_h.np.flags & BT_NP_EV(2, BT_NP_OUT | BT_NP_HELD)) && rnd() % 2) {
            // A well-formed position event: its payload is the anchor, whatever the play state.
            uint32_t pos = rnd() % 8 ? rnd() % 700000u : BT_NP_UNKNOWN;
            NP_EVT(BT_RC_LBL_POS, rnd() & 1 ? 0x0F : 0x0D, 0x05, U32_BE(pos));
            uint32_t len = g_h.np.len_ms, want = pos != BT_NP_UNKNOWN && len != BT_NP_UNKNOWN && pos > len ? len : pos;
            if (bt_rc_np_pos(&g_h, g_now) != want) bad++;
            pos_oracles++, ev_oracles++;
        } else {   // anything on a fixed label: any packet type, code, PDU, length
            uint8_t f[300], hn = 3;
            uint16_t n = (uint16_t)(rnd() % 120);
            for (uint16_t i = 0; i < n; i++) f[i] = (uint8_t)rnd();
            uint8_t p[310] = { (uint8_t)((BT_RC_LBL_STATUS + rnd() % (16u - BT_RC_LBL_STATUS)) << 4 | (rnd() & 3u) << 2 | 2u | (rnd() % 8 == 0)) };
            if (((p[0] >> 2) & 3u) == 1u) p[1] = (uint8_t)rnd(), hn = 4;
            p[hn - 2] = 0x11, p[hn - 1] = rnd() % 16 ? 0x0E : 0x0F;
            if (n >= 10 && rnd() % 4) {
                const uint8_t hd[10] = { codes[rnd() % 6], 0x48, 0x00, 0x00, 0x19, 0x58, pdus[rnd() % 5], (uint8_t)(rnd() & 3u),
                                         (uint8_t)(rnd() % 3 ? 0 : rnd()), (uint8_t)rnd() };
                memcpy(f, hd, 10);
                if (rnd() & 1) f[10] = (uint8_t)(rnd() % 6), f[11] = 0, f[12] = 0, f[13] = 0, f[14] = (uint8_t)(rnd() % 5);
            }
            memcpy(p + hn, f, n);
            phone_pdu(g_rc_lcid, p, (uint16_t)(hn + n), 1021);
            CHECK(np_zero_tail(), "fuzz round %d: fields NUL-terminated and zero after", r);
        }
        if (rnd() % 8 == 0) (void)bt_rc_pass(&g_h, (uint8_t)(1u + rnd() % BT_PT_COUNT));
        if (rnd() % 16 == 0) g_h.av.state = rnd() & 1 ? BT_AV_STREAMING : BT_AV_IDLE;   // the toggle's guess moves
        if (rnd() % 4 == 0) g_now += rnd() % 2000000u;
        while (tx()) {   // what the answers above queued
            if (g_type == BT_PKT_ACL && rd16(g_out + 6) == g_rc_pcid && (g_out[8] & 0x02u) == 0 && g_out[8 + 3 + 2] == 0x7C)
                CHECK((g_out[8] >> 4) < BT_RC_PT_LABELS, "fuzz: press label %u below the fixed labels", g_out[8] >> 4);
            if (g_type == BT_PKT_ACL) nocp(1);
            else cc(rd16(g_out), 0, NULL, 0), cs(rd16(g_out), 0);
        }
        bool out = (g_h.np.pf & BT_NP_POS_OUT) && (uint8_t)((g_now >> 20) - g_h.np.pos_at) < BT_NP_ATTR_WAIT;   // not timed out
        bt_host_tick(&g_h, g_now);
        uint32_t p = bt_rc_np_pos(&g_h, g_now);
        CHECK((g_h.np.len_ms == BT_NP_UNKNOWN || p == BT_NP_UNKNOWN || p <= g_h.np.len_ms) &&
                  (!(g_h.np.pf & BT_NP_POS_STALE) || (g_h.np.pf & BT_NP_POS_OUT)) &&
                  (p == BT_NP_UNKNOWN || !(g_h.np.pf & BT_NP_RUN) || (int32_t)(g_now - g_h.np.pos_us) < (int32_t)BT_NP_ROLL_US),
              "fuzz round %d: position within the length, stale only while out, anchor never near a wrap", r);
        while (tx()) {   // presses below the fixed labels; one GetPlayStatus at a time
            if (g_type == BT_PKT_ACL && rd16(g_out + 6) == g_rc_pcid && (g_out[8] & 0x02u) == 0 && g_out[8 + 3 + 2] == 0x7C)
                CHECK((g_out[8] >> 4) < BT_RC_PT_LABELS, "fuzz: press label %u below the fixed labels", g_out[8] >> 4);
            if (g_type == BT_PKT_ACL && rd16(g_out + 6) == g_rc_pcid && (g_out[8] >> 4) == BT_RC_LBL_STATUS &&
                g_out[8 + 3 + 6] == 0x30) {
                CHECK(!out, "fuzz round %d: GetPlayStatus sent while one was out", r);
                out = true;
                asks++;
            }
            if (g_type == BT_PKT_ACL) nocp(1);
            else cc(rd16(g_out), 0, NULL, 0), cs(rd16(g_out), 0);
        }
    }
    CHECK(bad == 0, "now playing fuzz: %d of %d well-formed answers stored as the oracle says", oracles + pos_oracles - bad,
          oracles + pos_oracles);
    printf("now playing fuzz: %d rounds, %d attribute, %d play status and %d position event answers checked against the "
           "oracle, %d asks, seq %u\n", rounds, oracles, pos_oracles - ev_oracles, ev_oracles, asks, g_h.np.seq);
    disconnect();
}

// Reconnect: the paged phone's A2DP up through the media channel, with volume offered.
static const uint8_t k_sbc_sep[2] = { 6 << 2, 0x00 };
static void rc_a2dp_up(const BtHostOps *ops) {
    rc_ready(ops);
    uint16_t sig = rc_to_discover(0);
    phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, k_sbc_sep, 2);
    EXPECT_AV(BT_INI_CAPS, 0x02);
    phone_av_rsp(sig, BT_INI_CAPS, 0x02, 2, k_phone_sbc, 10);
    EXPECT_AV(BT_INI_SETCONF, 0x03);
    phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 2, NULL, 0);
    EXPECT_AV(BT_INI_OPEN, 0x06);
    phone_av_rsp(sig, BT_INI_OPEN, 0x06, 2, NULL, 0);
    phone_accepts(0x0071, BT_L2_MTU_MEDIA);
    CHECK(g_h.av.media && g_h.ini == 0 && !tx() && (g_h.rc.flags & BT_RC_ARMED), "reconnected, AVCTP fallback armed");
}

// Our AVCTP Connection Request; its ident in *ident, our CID returned.
static uint16_t our_avctp_req(uint8_t *ident) {
    CHECK(host_pdu() && g_pdu_cid == 1 && g_pdu[0] == 0x02 && rd16(g_pdu + 4) == BT_PSM_AVCTP, "our AVCTP Connection Request");
    *ident = g_pdu[1];
    return rd16(g_pdu + 6);
}

static void avrcp_reconnect_tests(void) {
    BtHostOps ops = { rc_bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, rc_bond_at, t_vol_get, t_vol_set, NULL AAC_OPS };
    uint8_t ident;

    // 1. The phone opens AVCTP itself (Android does, as A2DP acceptor too): the DSPi never opens one.
    rc_a2dp_up(&ops);
    g_now += 1000000u;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx(), "1 s in: waiting for the phone");
    g_rc_pcid = 0x0062;
    g_rc_lcid = open_chan(BT_PSM_AVCTP, g_rc_pcid, 672);
    CHECK(g_h.rc.ch && avctp_chans() == 1, "the phone's AVCTP open");
    EXPECT_NP_REGS();
    g_now += 10000000u;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx(), "never opened by the DSPi as well");
    disconnect();

    // 2. The phone opens none: the DSPi does, 3 s after the media channel; then registration works.
    rc_a2dp_up(&ops);
    g_now += BT_RC_OPEN_US - 100000u;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx(), "not before 3 s");
    g_now += 200000u;
    bt_host_tick(&g_h, g_now);
    uint16_t lcid = our_avctp_req(&ident);
    conn_rsp(ident, 0x0072, lcid, 0);
    CHECK(host_pdu() && g_pdu[0] == 0x04 && rd16(g_pdu + 4) == 0x0072, "our configuration");
    uint8_t our_ident = g_pdu[1], dd[8], r6[6];
    wr16(dd, lcid);
    wr16(dd + 2, 0);
    dd[4] = 0x01; dd[5] = 2; wr16(dd + 6, 672);
    sigcmd(0x04, dd, 8);
    CHECK(host_pdu() && g_pdu[0] == 0x05 && rd16(g_pdu + 8) == 0, "phone's configuration accepted");
    wr16(r6, lcid);
    wr16(r6 + 2, 0);
    wr16(r6 + 4, 0);
    l2_reply(0x05, our_ident, r6, 6);
    CHECK(g_h.rc.ch && avctp_chans() == 1 && g_h.ch[g_h.rc.ch - 1].lcid == lcid, "our AVCTP open");
    g_rc_lcid = lcid;
    g_rc_pcid = 0x0072;
    EXPECT_NP_REGS();
    g_level = 20;
    RC_CMD(0, 0x03, 0x48, 0x00, 0x00, 0x19, 0x58, 0x31, 0x00, 0x00, 0x05, 0x0D, 0x00, 0x00, 0x00, 0x00);
    RC_REPLY(0, 0x0F, 0x48, 0x00, 0x00, 0x19, 0x58, 0x31, 0x00, 0x00, 0x02, 0x0D, bt_rc_vol(20, 60));
    g_now += 10000000u;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx(), "one AVCTP open per link");
    disconnect();

    // 3. Collision, the phone refusing ours (AOSP, its own outgoing in progress): the phone's channel is the one.
    rc_a2dp_up(&ops);
    g_now += BT_RC_OPEN_US + 1000u;
    bt_host_tick(&g_h, g_now);
    lcid = our_avctp_req(&ident);
    g_rc_pcid = 0x0063;
    g_rc_lcid = open_chan(BT_PSM_AVCTP, g_rc_pcid, 672);
    EXPECT_NP_REGS();
    CHECK(g_rc_lcid && g_h.rc.ch && avctp_chans() == 1, "collision: the phone's accepted, ours given up");
    conn_rsp(ident, 0, lcid, 4);
    CHECK(!tx() && g_h.rc.ch && avctp_chans() == 1, "the phone's refusal of ours changes nothing");
    disconnect();

    // 4. Collision, the phone accepting ours as well (a passive Target): ours is disconnected at once.
    rc_a2dp_up(&ops);
    g_now += BT_RC_OPEN_US + 1000u;
    bt_host_tick(&g_h, g_now);
    lcid = our_avctp_req(&ident);
    g_rc_pcid = 0x0064;
    g_rc_lcid = open_chan(BT_PSM_AVCTP, g_rc_pcid, 672);
    EXPECT_NP_REGS();
    conn_rsp(ident, 0x0074, lcid, 0);
    CHECK(host_pdu() && g_pdu[0] == 0x06 && rd16(g_pdu + 4) == 0x0074 && rd16(g_pdu + 6) == lcid,
          "the late success of ours is disconnected");
    CHECK(!tx() && g_h.rc.ch && avctp_chans() == 1 && g_h.ch[g_h.rc.ch - 1].rcid == g_rc_pcid, "one AVCTP channel, the phone's");
    RC_CMD(1, 0x01, 0xFF, 0x30, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF);
    RC_REPLY(1, 0x0C, 0xFF, 0x30, 0x07, 0x48, 0x00, 0x19, 0x58);
    disconnect();

    // 5. The phone refuses our AVCTP: not asked again on this link.
    rc_a2dp_up(&ops);
    g_now += BT_RC_OPEN_US + 1000u;
    bt_host_tick(&g_h, g_now);
    lcid = our_avctp_req(&ident);
    conn_rsp(ident, 0, lcid, 2);
    g_now += 10000000u;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx() && !g_h.rc.ch && !avctp_chans() && g_h.connected, "refused: the link stays, no second request");
    disconnect();
}

// ---- AVDTP delay reporting (bt_avdtp.c) ----

static void expect_dr(uint8_t seid, uint16_t v, int line) {
    bool got = host_pdu();
    CHECK(got && g_pdu_n == 5 && g_pdu[0] == (uint8_t)(BT_DR_LABEL << 4) && g_pdu[1] == 0x0D && g_pdu[2] == (uint8_t)(seid << 2) &&
              be16(g_pdu + 3) == v,
          "line %d: delay report SEID %u %u (got %d bytes 0x%02X 0x%02X, %u)", line, seid, v, got ? g_pdu_n : -1, g_pdu[0], g_pdu[1],
          got ? be16(g_pdu + 3) : 0);
}
#define EXPECT_DR(seid, v) expect_dr(seid, v, __LINE__)

static void dr_acceptor_tests(void) {
    BtHostOps ops = { bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, NULL, NULL, NULL, t_delay AAC_OPS };
    bt_host_init(&g_h, &ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    config_script();
    connect(k_phone);
    encrypt(16);
    uint16_t sig = open_chan(BT_PSM_AVDTP, 0x0080, 672);
    uint8_t seid[1] = { 1 << 2 };
    CHECK(av(sig, 0x02, seid, 1) == 2 && g_pdu_n == 12, "Get Capabilities: no delay reporting (an AVDTP 1.3 category)");
    CHECK(av(sig, 0x0C, seid, 1) == 2 && g_pdu_n == 14 && g_pdu[12] == 0x08 && g_pdu[13] == 0,
          "Get All Capabilities: delay reporting last, LOSC 0");
    uint8_t cfg[16] = { 1 << 2, 3 << 2, 0x01, 0, 0x07, 6, 0, 0, 0x21, 0x15, 2, 53, 0x08, 1 };
    CHECK(av(sig, 0x03, cfg, 15) == 3 && g_pdu[2] == 0x08 && g_pdu[3] == 0x29, "delay reporting with a body: rejected");
    cfg[13] = 0;
    g_delay = 2400;
    g_delay_calls = 0;
    CHECK(av(sig, 0x03, cfg, 14) == 2 && (g_h.av.dr & BT_DR_ON), "Set Configuration with delay reporting accepted");
    EXPECT_DR(3, 2400);
    CHECK(!tx() && g_h.av.dr == (BT_DR_ON | BT_DR_SENT) && g_h.av.dr_sent == 2400 && g_delay_calls == 1,
          "the initial report, right after the accept, once");
    CHECK(av(sig, 0x04, seid, 1) == 2 && g_pdu_n == 14 && g_pdu[12] == 0x08 && g_pdu[13] == 0, "Get Configuration shows it");
    phone_av_rsp(sig, BT_DR_LABEL, 0x0D, 2, NULL, 0);
    CHECK(!tx() && (g_h.av.dr & BT_DR_ACK) && !(g_h.av.dr & BT_DR_NAK), "the phone accepted it");
    // Follow: nothing within the gap; under the step only a look; a real move once the gap has passed.
    g_delay = 2600;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx() && g_delay_calls == 1, "within the gap: the delay is not even read");
    g_now += 2200000u;
    g_delay = 2410;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx() && g_delay_calls == 2, "1 ms move: not sent");
    g_delay = 2600;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx() && g_delay_calls == 2, "the look restarts the gap");
    g_now += 2200000u;
    bt_host_tick(&g_h, g_now);
    EXPECT_DR(3, 2600);
    CHECK(!(g_h.av.dr & (BT_DR_ACK | BT_DR_NAK)), "a new report clears the old answer");
    phone_av_rsp(sig, BT_DR_LABEL, 0x0D, 3, (const uint8_t[]){ 0x31 }, 1);
    CHECK((g_h.av.dr & BT_DR_NAK) && !(g_h.av.dr & BT_DR_ACK), "the phone rejected it");
    phone_av_rsp(sig, BT_DR_LABEL, 0x0C, 2, NULL, 0);
    CHECK(!tx() && (g_h.av.dr & BT_DR_NAK), "another signal on our label is not the report's answer");
    for (int i = 0; i < 10; i++) {   // a delay swinging every tick: one report per gap at most
        g_now += 300000u;
        g_delay = (uint16_t)(i & 1 ? 2000 : 3000);
        bt_host_tick(&g_h, g_now);
        drain();
    }
    CHECK(g_h.ms.packets == 0, "no media");
    CHECK(av(sig, 0x0D, seid, 1) == 1, "a delay report from the phone (a source's signal): general reject");
    // Reported in OPEN and STREAMING too; IDLE stops it.
    CHECK(av(sig, 0x06, seid, 1) == 2 && g_h.av.state == BT_AV_OPEN, "open");
    g_now += 2200000u;
    g_delay = 3500;
    bt_host_tick(&g_h, g_now);
    EXPECT_DR(3, 3500);
    CHECK(av(sig, 0x0A, seid, 1) == 2 && g_h.av.state == BT_AV_IDLE, "abort");
    g_now += 2200000u;
    g_delay = 4500;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx(), "idle: nothing reported");
    // A configuration without delay reporting reports nothing.
    g_delay_calls = 0;
    CHECK(av(sig, 0x03, cfg, 12) == 2 && !g_h.av.dr, "configured without delay reporting");
    g_now += 2200000u;
    bt_host_tick(&g_h, g_now);
    CHECK(!tx() && !g_delay_calls, "not configured: never read, never sent");
    CHECK(av(sig, 0x04, seid, 1) == 2 && g_pdu_n == 12, "Get Configuration without it");
    CHECK(av(sig, 0x0A, seid, 1) == 2, "abort");
    // The initial report waits for queue room, then goes.
    g_h.acl_credits = 0;
    uint8_t e[64] = { 0 };
    uint16_t full0 = g_h.n[BT_N_QUEUE_FULL];
    for (int i = 0; i < 40 && g_h.n[BT_N_QUEUE_FULL] == full0; i++) sigcmd(0x08, e, 64);
    full0 = g_h.n[BT_N_QUEUE_FULL];
    for (int i = 0; i < 40 && g_h.n[BT_N_QUEUE_FULL] == full0; i++) sigcmd(0x08, e, 0);
    uint8_t pk[20] = { (uint8_t)(g_label << 4), 0x03 };   // no room for an echo reply: none for the report either
    memcpy(pk + 2, cfg, 14);
    phone_pdu(sig, pk, 16, 1021);
    CHECK(g_h.av.state == BT_AV_CONFIGURED && (g_h.av.dr & (BT_DR_ON | BT_DR_SENT)) == BT_DR_ON, "configured, the report owed");
    g_h.acl_credits = 3;
    drain();   // each completed packet event in: the owed report goes once it fits
    CHECK((g_h.av.dr & BT_DR_SENT) && g_h.av.dr_sent == g_delay, "owed report sent once room came back");
    disconnect();
    CHECK(!g_h.av.dr, "link down clears delay reporting");
}

static void dr_initiator_tests(void) {
    BtHostOps ops = { rc_bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, rc_bond_at, NULL, NULL, t_delay AAC_OPS };
    uint8_t caps[12];
    memcpy(caps, k_phone_sbc, 10);
    caps[10] = 0x08;
    caps[11] = 0;
    static const uint8_t want_cfg[14] = { 6 << 2, 1 << 2, 0x01, 0, 0x07, 6, 0x00, 0x00, 0x21, 0x15, 2, 53, 0x08, 0 };

    // 1. The phone offers delay reporting: configured with it, the initial report before Open.
    rc_ready(&ops);
    uint16_t sig = rc_to_discover(0);
    phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, k_sbc_sep, 2);
    EXPECT_AV(BT_INI_CAPS, 0x0C);
    CHECK(g_pdu[2] == 6 << 2, "Get All Capabilities of SEID 6");
    phone_av_rsp(sig, BT_INI_CAPS, 0x02, 2, caps, 12);   // Get Capabilities' signal: not the answer we wait for
    CHECK(!tx(), "an answer to the wrong signal is ignored");
    phone_av_rsp(sig, BT_INI_CAPS, 0x0C, 2, caps, 12);
    EXPECT_AV(BT_INI_SETCONF, 0x03);
    CHECK(g_pdu_n == 16 && !memcmp(g_pdu + 2, want_cfg, 14), "Set Configuration with delay reporting");
    g_delay = 1900;
    phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 2, NULL, 0);
    EXPECT_DR(6, 1900);
    EXPECT_AV(BT_INI_OPEN, 0x06);
    phone_av_rsp(sig, BT_DR_LABEL, 0x0D, 2, NULL, 0);
    CHECK((g_h.av.dr & BT_DR_ACK) && BT_INI_PH(g_h.ini) == BT_INI_OPEN, "report accepted mid-procedure, Open still awaited");
    phone_av_rsp(sig, BT_INI_OPEN, 0x06, 2, NULL, 0);
    phone_accepts(0x0071, BT_L2_MTU_MEDIA);
    CHECK(g_h.av.media && g_h.ini == 0 && !tx(), "reconnected");
    disconnect();

    // 2. Get All Capabilities answered without delay reporting: configured without it, no report.
    rc_ready(&ops);
    sig = rc_to_discover(0);
    phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, k_sbc_sep, 2);
    EXPECT_AV(BT_INI_CAPS, 0x0C);
    phone_av_rsp(sig, BT_INI_CAPS, 0x0C, 2, k_phone_sbc, 10);
    EXPECT_AV(BT_INI_SETCONF, 0x03);
    CHECK(g_pdu_n == 14 && !memcmp(g_pdu + 2, want_cfg, 12), "Set Configuration without delay reporting");
    phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 2, NULL, 0);
    EXPECT_AV(BT_INI_OPEN, 0x06);
    CHECK(!g_h.av.dr, "no delay reporting");
    disconnect();

    // 3. An AVDTP 1.0 phone: General Reject (signal 0 or its own), then plain Get Capabilities for the same SEID.
    for (int k = 0; k < 3; k++) {
        rc_ready(&ops);
        sig = rc_to_discover(0);
        phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, k_sbc_sep, 2);
        EXPECT_AV(BT_INI_CAPS, 0x0C);
        if (k == 0) phone_av_rsp(sig, BT_INI_CAPS, 0x00, 1, NULL, 0);
        else if (k == 1) phone_av_rsp(sig, BT_INI_CAPS, 0x0C, 1, NULL, 0);
        else phone_av_rsp(sig, BT_INI_CAPS, 0x0C, 3, (const uint8_t[]){ 0x19 }, 1);   // NOT_SUPPORTED_COMMAND
        EXPECT_AV(BT_INI_CAPS, 0x02);
        CHECK(g_pdu[2] == 6 << 2, "retried as Get Capabilities, same SEID (%d)", k);
        phone_av_rsp(sig, BT_INI_CAPS, 0x00, 1, NULL, 0);
        CHECK(!tx(), "a General Reject without the signal is not the plain retry's answer (%d)", k);
        phone_av_rsp(sig, BT_INI_CAPS, 0x02, 3, (const uint8_t[]){ 0x12 }, 1);
        EXPECT_AV(BT_INI_DISCOVER, 0x01);   // the plain retry refused too: the next endpoint
        disconnect();
    }

    // 4. Get Capabilities fallback answered with SBC: configured without delay reporting even if listed.
    rc_ready(&ops);
    sig = rc_to_discover(0);
    phone_av_rsp(sig, BT_INI_DISCOVER, 0x01, 2, k_sbc_sep, 2);
    EXPECT_AV(BT_INI_CAPS, 0x0C);
    phone_av_rsp(sig, BT_INI_CAPS, 0x0C, 1, NULL, 0);
    EXPECT_AV(BT_INI_CAPS, 0x02);
    phone_av_rsp(sig, BT_INI_CAPS, 0x02, 2, caps, 12);
    EXPECT_AV(BT_INI_SETCONF, 0x03);
    CHECK(g_pdu_n == 14, "after Get Capabilities: no delay reporting asked");
    phone_av_rsp(sig, BT_INI_SETCONF, 0x03, 2, NULL, 0);
    EXPECT_AV(BT_INI_OPEN, 0x06);
    disconnect();
}

// An unset device name reads back empty; the controller must still get a non-empty name and EIR.
static void empty_name_fn(char out[32]) { memset(out, 0, 32); }
static void empty_name(void) {
    BtHostOps ops = { NULL, NULL, empty_name_fn, NULL, NULL, 0, 0, NULL, NULL, NULL, NULL AAC_OPS };
    bt_host_init(&g_h, &ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    static const uint16_t ops_seq[] = { SCRIPT_OPS };
    for (unsigned i = 0; i < sizeof ops_seq / sizeof ops_seq[0]; i++) {
        EXPECT_CMD(ops_seq[i]);
        if (ops_seq[i] == 0x0C13) CHECK(!memcmp(g_out + 3, "DSPi", 5), "empty name: local name falls back");
        if (ops_seq[i] == 0x0C52) CHECK(g_out[4] == 5 && g_out[5] == 0x09 && !memcmp(g_out + 6, "DSPi", 4) &&
                                        g_out[10] == 3 && g_out[11] == 0x03 && rd16(g_out + 12) == 0x110B,
                                        "empty name: EIR carries the fallback");
        cc(ops_seq[i], 0, NULL, 0);
    }
}

int main(int argc, char **argv) {
    BtHostOps ops = { bond_find, bond_new, name, media, NULL, 0xFEAA, 0x0110, NULL, NULL, NULL, NULL AAC_OPS };
    bt_host_init(&g_h, &ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    CHECK(g_h.acl_credits == 3, "ACL credits capped at three");
    config_script();
    connect(k_phone);
    second_phone();
    pairing();
    uint16_t lcid = open_chan(BT_PSM_SDP, 0x0040, 672);
    CHECK(lcid >= 0x0040, "SDP channel");
    sdp_tests(lcid);
    rssi_tests();
    avdtp_tests();
    disconnect();
    security_paths();
    fragmentation_and_credits();
    bt_host_set_scan(&g_h, BT_SCAN_PAGE);
    EXPECT_CMD(0x0C1A);
    CHECK(g_out[3] == 0x02, "connectable only");
    cc(0x0C1A, 0, NULL, 0);
    g_h.ops.delay_get = t_delay;   // the fuzz takes delay reporting and transport presses in as well
    fuzz(argc > 1 ? atoi(argv[1]) : 20000);
    printf("fuzz: media packets %u, SDP requests %u, AVDTP signals %u\n", g_h.ms.packets, g_h.n[BT_N_SDP_REQS],
           g_h.n[BT_N_AV_SIGNALS]);
    printf("bt_host: counters events %u acl in %u out %u commands %u fails %u l2 rejects %u av rejects %u\n",
           g_h.n[BT_N_EVENTS], g_h.n[BT_N_ACL_IN], g_h.n[BT_N_ACL_OUT], g_h.n[BT_N_CMDS], g_h.n[BT_N_CMD_FAILS],
           g_h.n[BT_N_L2_REJECTS], g_h.n[BT_N_AV_REJECTS]);
    g_h.ms.starts = 9;   // a controller restart (radio restart) runs the host's init again under the same lease
    bt_host_init(&g_h, &ops, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, 8);
    CHECK(g_h.ms.starts == 9, "stream starts survive a host restart, so the playout sees the next start (%u)", g_h.ms.starts);
    rename_tests(&ops);
    reach_tests(&ops);
    reconnect_tests();
#ifdef WL_SHARE_WIFI_STREAMS
    scan_hold_tests();
    classic_drop_tests();
#endif
    retry_tests();
    rc_fuzz(argc > 1 ? atoi(argv[1]) : 20000);
    printf("reconnect fuzz: connections %u, L2CAP connections %u, AVDTP signals %u\n", g_h.n[BT_N_CONNS], g_h.n[BT_N_L2_CONNS], g_h.n[BT_N_AV_SIGNALS]);
    avrcp_tests();
    avrcp_reconnect_tests();
    now_playing_tests();
    progress_tests();
    pos_event_tests();
    return_tests();
    np_fuzz(argc > 1 ? atoi(argv[1]) : 20000);
    dr_acceptor_tests();
    dr_initiator_tests();
    empty_name();   // last: it re-initialises the shared host
    return test_summary("bt_host_test");
}
