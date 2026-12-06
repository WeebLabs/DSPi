/*
 * ctrl_wire_test.c: UDP control framing against a stub dispatcher that records its calls.
 * Header parse, token reject, SET dedupe, BUSY retry, DISCOVER silence while disabled, the
 * reply cap for unauthenticated senders, the bad-token limiter, the peer and notifications.
 */
#include <stdlib.h>
#include <string.h>

#include "ctrl_wire.h"
#include "test_util.h"

static uint32_t t_now;
static uint8_t  tx[600];
static uint16_t tx_len;
static int      tx_count;
static CtrlAddr tx_to;
static bool     tx_full;      // no packet buffer: tx_buf() returns NULL
static int      n_sets, n_gets, n_get_dones;
static uint8_t  set_status = 0x00;
static uint8_t  last_payload[600];
static uint16_t last_plen;
static uint8_t  reply_data[512];
static int      peer_on;
static uint8_t  note[8] = { 0x02, 0x01, 0x03, 0x04 };
static int      notes_pending, commits;

static uint8_t s_get(uint8_t bReq, uint16_t wValue, uint16_t wIndex, uint16_t wLength,
                     const uint8_t **resp, uint16_t *len) {
    (void)bReq; (void)wValue; (void)wIndex;
    n_gets++;
    for (unsigned i = 0; i < sizeof reply_data; i++) reply_data[i] = (uint8_t)i;
    *resp = reply_data;
    *len = wLength < 300 ? wLength : 300;
    return 0;
}
static uint8_t s_set(uint8_t bReq, uint16_t wValue, uint16_t wIndex, const uint8_t *p, uint16_t n) {
    (void)bReq; (void)wValue; (void)wIndex;
    n_sets++;
    memcpy(last_payload, p, n);
    last_plen = n;
    // A handler that reuses the packet buffer must not corrupt a small payload already copied out.
    memset(tx, 0xEE, sizeof tx);
    return set_status;
}
static void s_get_done(void) { n_get_dones++; }
// Placeholder serial, in the USB serial string's form: 16 upper-case hex characters, no NUL.
static const char SERIAL[] = "0123456789ABCDEF";
static void s_discover(uint8_t out[CTRL_WIRE_DISCOVER_LEN]) {
    memset(out, 0x5A, CTRL_WIRE_DISCOVER_LEN);
    memcpy(out + 48, SERIAL, 16);
}
static void s_peer(bool on) { peer_on += on ? 1 : -1; }
static uint16_t s_peek(uint8_t *out, uint16_t max) {
    if (!notes_pending || max < sizeof note) return 0;
    memcpy(out, note, sizeof note);
    return sizeof note;
}
static void s_commit(void) { notes_pending--; commits++; }
static uint8_t *s_tx_buf(void *ctx, uint16_t *cap) {
    (void)ctx;
    *cap = 572;
    return tx_full ? NULL : tx;
}
static bool s_tx_send(void *ctx, const CtrlAddr *to, uint16_t len) {
    (void)ctx;
    tx_len = len;
    tx_to = *to;
    tx_count++;
    return true;
}
static uint32_t s_now(void *ctx) { (void)ctx; return t_now; }

static const CtrlWireOps ops = { s_get, s_set, s_get_done, s_discover, s_peer, s_peek, s_commit,
                                 s_tx_buf, s_tx_send, s_now };

static const uint8_t TOKEN[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
static const CtrlAddr A = { 0xC0A80105u, 50000, { 2, 0, 0, 0, 0, 1 } };
static const CtrlAddr B = { 0xC0A80106u, 50001, { 2, 0, 0, 0, 0, 2 } };

static uint16_t req(uint8_t *d, uint8_t type, uint16_t seq, const uint8_t *tok, uint8_t bReq,
                    uint16_t wv, uint16_t wi, uint16_t wl, const uint8_t *pl, uint16_t plen) {
    d[0] = 0xA5; d[1] = type; d[2] = (uint8_t)seq; d[3] = (uint8_t)(seq >> 8);
    memcpy(d + 4, tok ? tok : (const uint8_t[8]){ 0 }, 8);
    d[12] = bReq; d[13] = 0;
    d[14] = (uint8_t)wv; d[15] = (uint8_t)(wv >> 8);
    d[16] = (uint8_t)wi; d[17] = (uint8_t)(wi >> 8);
    d[18] = (uint8_t)wl; d[19] = (uint8_t)(wl >> 8);
    if (plen) memcpy(d + 20, pl, plen);
    return (uint16_t)(20 + plen);
}

// Sends one request in its own buffer, as the IP layer would (in place in tx: the worst case).
static int xsend(CtrlWire *w, const CtrlAddr *from, bool bcast, uint8_t type, uint16_t seq, const uint8_t *tok,
                uint16_t wl, const uint8_t *pl, uint16_t plen) {
    int before = tx_count;
    uint16_t n = req(tx, type, seq, tok, 0x14, 0x0007, 0x0102, wl, pl, plen);
    ctrl_wire_rx(w, &ops, NULL, from, bcast, tx, n);
    return tx_count - before;
}

static uint8_t rstatus(void) { return tx[4]; }
static uint16_t rlen(void) { return (uint16_t)(tx[6] | (tx[7] << 8)); }

static void fresh(CtrlWire *w, bool enabled, const uint8_t *tok) {
    ctrl_wire_init(w);
    ctrl_wire_config(w, &ops, enabled, 0, tok);
    n_sets = n_gets = n_get_dones = commits = 0;
    set_status = 0;
    tx_full = false;
    peer_on = 0;
    notes_pending = 0;
}

static void test_parse_and_get(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    CHECK(w.port == CTRL_WIRE_PORT_DEFAULT, "port 0 means the default");
    CHECK(xsend(&w, &A, false, CW_GET, 0x1234, TOKEN, 16, NULL, 0) == 1, "GET answered");
    CHECK(tx[0] == 0xA5 && tx[1] == 0x82 && tx[2] == 0x34 && tx[3] == 0x12 && rstatus() == 0 && rlen() == 16 &&
          tx_len == 24, "GET reply header");
    CHECK(tx[8] == 0 && tx[8 + 15] == 15, "GET reply payload");
    CHECK(n_gets == 1 && n_get_dones == 1 && tx_to.ip == A.ip && tx_to.port == A.port && tx_to.mac[5] == 1,
          "GET dispatched once, reply to sender");
    // wLength 0 or above the chunk cap is capped at CTRL_WIRE_CHUNK_MAX.
    xsend(&w, &A, false, CW_GET, 2, TOKEN, 0, NULL, 0);
    CHECK(rlen() == 300, "GET wLength 0 capped by the stub only");
    // Malformed: short, bad sync, unknown type, broadcast GET, GET with a payload.
    int ran = n_gets;
    uint8_t d[64];
    uint16_t n = req(d, CW_GET, 3, TOKEN, 0x14, 0, 0, 0, NULL, 0);
    ctrl_wire_rx(&w, &ops, NULL, &A, false, d, 19);
    d[0] = 0x5A;
    ctrl_wire_rx(&w, &ops, NULL, &A, false, d, n);
    d[0] = 0xA5; d[1] = 0x03;
    ctrl_wire_rx(&w, &ops, NULL, &A, false, d, n);
    CHECK(n_gets == ran && w.st.malformed == 3, "short, bad sync and unknown type dropped silently");
    CHECK(xsend(&w, &A, true, CW_GET, 4, TOKEN, 8, NULL, 0) == 0 && n_gets == ran, "broadcast GET ignored");
    uint8_t one = 1;
    CHECK(xsend(&w, &A, false, CW_GET, 5, TOKEN, 1, &one, 1) == 1 && rstatus() == 0x07 && n_gets == ran,
          "GET with a payload is a frame error");
}

static void test_token(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    uint8_t bad[8];
    memcpy(bad, TOKEN, 8);
    bad[7] ^= 0x80;
    CHECK(xsend(&w, &A, false, CW_GET, 1, bad, 8, NULL, 0) == 1 && rstatus() == 0x08 && rlen() == 0 &&
          tx_len == 8 && n_gets == 0, "wrong token: AUTH, nothing run, 8-byte reply");
    CHECK(xsend(&w, &A, false, CW_SET, 2, NULL, 0, NULL, 0) == 1 && rstatus() == 0x08 && n_sets == 0,
          "zero token rejected");
    fresh(&w, true, NULL);
    CHECK(xsend(&w, &A, false, CW_GET, 1, NULL, 8, NULL, 0) == 1 && rstatus() == 0x08 && n_gets == 0,
          "no provisioned token: a zero token does not match");
    CHECK(ctrl_wire_token_eq(TOKEN, TOKEN, 8) && !ctrl_wire_token_eq(TOKEN, bad, 8), "compare");
}

static void test_disabled(void) {
    CtrlWire w;
    fresh(&w, false, TOKEN);
    CHECK(xsend(&w, &A, true, CW_DISCOVER, 1, NULL, 0, NULL, 0) == 0, "DISCOVER silent while disabled");
    CHECK(xsend(&w, &A, false, CW_GET, 2, NULL, 8, NULL, 0) == 0, "bad token silent while disabled");
    CHECK(xsend(&w, &A, false, CW_GET, 3, TOKEN, 8, NULL, 0) == 1 && rstatus() == 0x09 && n_gets == 0,
          "token holder learns DISABLED");
    ctrl_wire_config(&w, &ops, true, 0, TOKEN);
    CHECK(xsend(&w, &A, true, CW_DISCOVER, 4, NULL, 0, NULL, 0) == 1 && tx[1] == 0x90 && rlen() == 64 &&
          tx_len == CTRL_WIRE_REPLY_HDR + 64u, "DISCOVER answered while enabled, 64 B payload");
    // A host that knows only the 48 B layout reads the first 48 bytes: same fields at the same offsets.
    const uint8_t *p = tx + CTRL_WIRE_REPLY_HDR;
    CHECK(CTRL_WIRE_VERSION == 1u && p[0] == 1 && p[1] == 0x5A && p[7] == 3 &&
          (p[14] | p[15] << 8) == CTRL_WIRE_PORT_DEFAULT && p[16] == 0x5A && p[47] == 0x5A,
          "old host: wire version 1 and the 48 B fields unchanged");
    CHECK(memcmp(p + 48, SERIAL, 16) == 0, "new host: serial at 48, 16 ASCII characters");
}

static void test_reply_cap(void) {
    // Every reply an unauthenticated sender can cause is at most the DISCOVER size.
    CtrlWire w;
    fresh(&w, true, TOKEN);
    uint8_t bad[8] = { 9 };
    int max = 0;
    for (int t = 0; t < 4; t++) {
        uint8_t type = (const uint8_t[]){ CW_SET, CW_GET, CW_DISCOVER, CW_HELLO }[t];
        tx_len = 0;
        xsend(&w, &B, false, type, (uint16_t)t, bad, 0, NULL, 0);
        if (tx_len > max) max = tx_len;
    }
    CHECK(max == CTRL_WIRE_REPLY_HDR + CTRL_WIRE_DISCOVER_LEN, "unauthenticated replies capped at %d", max);
    CHECK(n_gets == 0 && n_sets == 0 && peer_on == 0, "nothing run, no peer");
}

static void test_dedupe_and_busy(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    uint8_t p[4] = { 1, 2, 3, 4 };
    xsend(&w, &A, false, CW_SET, 10, TOKEN, 4, p, 4);
    CHECK(n_sets == 1 && rstatus() == 0 && tx[1] == 0x81 && last_plen == 4 && last_payload[3] == 4,
          "SET ran, payload copied before the buffer was reused");
    xsend(&w, &A, false, CW_SET, 10, TOKEN, 4, p, 4);
    CHECK(n_sets == 1 && rstatus() == 0 && w.st.dedupe == 1, "repeated SET answered from the saved status");
    xsend(&w, &B, false, CW_SET, 10, TOKEN, 4, p, 4);
    CHECK(n_sets == 2, "same sequence from another address runs");
    set_status = 0x16;
    xsend(&w, &A, false, CW_SET, 11, TOKEN, 4, p, 4);
    xsend(&w, &A, false, CW_SET, 11, TOKEN, 4, p, 4);
    CHECK(n_sets == 3 && rstatus() == 0x16, "a refusal is saved too");
    // BUSY is not saved: the retry with the same sequence runs.
    set_status = 0x01;
    xsend(&w, &A, false, CW_SET, 12, TOKEN, 4, p, 4);
    CHECK(n_sets == 4 && rstatus() == 0x01, "BUSY reported");
    set_status = 0x17;
    xsend(&w, &A, false, CW_SET, 12, TOKEN, 4, p, 4);
    set_status = 0;
    xsend(&w, &A, false, CW_SET, 12, TOKEN, 4, p, 4);
    CHECK(n_sets == 6 && rstatus() == 0, "BUSY retries run until done");
    xsend(&w, &A, false, CW_SET, 12, TOKEN, 4, p, 4);
    CHECK(n_sets == 6, "then deduplicated");
    // wLength must match the payload; a payload above the chunk cap is OVERSIZE.
    xsend(&w, &A, false, CW_SET, 13, TOKEN, 5, p, 4);
    CHECK(n_sets == 6 && rstatus() == 0x07, "length mismatch is a frame error");
    static uint8_t big[CTRL_WIRE_CHUNK_MAX + 1];
    uint8_t d[600];
    uint16_t n = req(d, CW_SET, 14, TOKEN, 0x41, 0, 0x0200, sizeof big, big, sizeof big);
    ctrl_wire_rx(&w, &ops, NULL, &A, false, d, n);
    CHECK(n_sets == 6 && rstatus() == 0x06, "oversize SET refused");
    // A large (chunk) payload is passed in place, not truncated.
    n = req(d, CW_SET, 15, TOKEN, 0x41, 0, 0x0200, 512, big, 512);
    ctrl_wire_rx(&w, &ops, NULL, &A, false, d, n);
    CHECK(n_sets == 7 && last_plen == 512, "512-byte chunk SET dispatched whole");
    // A switch-off and on forgets the saved SET.
    ctrl_wire_config(&w, &ops, false, 0, TOKEN);
    ctrl_wire_config(&w, &ops, true, 0, TOKEN);
    xsend(&w, &A, false, CW_SET, 12, TOKEN, 4, p, 4);
    CHECK(n_sets == 8, "config change clears the dedupe record");
    // No packet buffer: the SET still runs once, the reply is lost, the retry is deduplicated.
    tx_full = true;
    xsend(&w, &A, false, CW_SET, 20, TOKEN, 4, p, 4);
    tx_full = false;
    CHECK(n_sets == 9 && w.st.tx_lost == 1, "reply lost");
    xsend(&w, &A, false, CW_SET, 20, TOKEN, 4, p, 4);
    CHECK(n_sets == 9 && rstatus() == 0, "retry after a lost reply does not run twice");
}

static void test_limiter(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    t_now = 1000;
    uint8_t bad[8] = { 7 };
    int replies = 0;
    for (int i = 0; i < 20; i++) replies += xsend(&w, &A, false, CW_GET, (uint16_t)i, bad, 8, NULL, 0);
    CHECK(replies == CTRL_WIRE_LIMIT_BAD && w.st.limited == 20 - CTRL_WIRE_LIMIT_BAD, "8 bad tokens per window");
    CHECK(xsend(&w, &A, false, CW_GET, 99, TOKEN, 8, NULL, 0) == 1 && n_gets == 1 && rstatus() == 0,
          "valid token from a limited address served at once");
    uint8_t p[2] = { 1, 2 };
    CHECK(xsend(&w, &A, false, CW_SET, 98, TOKEN, 2, p, 2) == 1 && n_sets == 1 && rstatus() == 0,
          "valid SET from a limited address served");
    CHECK(xsend(&w, &A, false, CW_GET, 97, bad, 8, NULL, 0) == 0 && w.st.limited == 20 - CTRL_WIRE_LIMIT_BAD + 1,
          "a valid request does not reset the limit");
    CHECK(xsend(&w, &B, false, CW_GET, 100, TOKEN, 8, NULL, 0) == 1 && n_gets == 2, "other addresses unaffected");
    // Many spoofed addresses: four slots, then one shared bucket.
    int allowed = 0;
    for (uint32_t ip = 1; ip <= 40; ip++) {
        CtrlAddr x = A;
        x.ip = 0x0A000000u + ip;
        for (int k = 0; k < 4; k++) allowed += xsend(&w, &x, false, CW_GET, (uint16_t)k, bad, 8, NULL, 0);
    }
    CHECK(allowed <= (int)(CTRL_WIRE_LIMIT_SLOTS * CTRL_WIRE_LIMIT_BAD + CTRL_WIRE_LIMIT_BAD),
          "AUTH replies per window bounded (%d)", allowed);
    // Slots and shared bucket all saturated: a token holder in a slot, or in the bucket, still gets in.
    CHECK(xsend(&w, &A, false, CW_GET, 102, TOKEN, 8, NULL, 0) == 1 && n_gets == 3, "slot holder served");
    CtrlAddr c = B;
    c.ip = 0xC0A801F0u;
    CHECK(xsend(&w, &c, false, CW_GET, 103, bad, 8, NULL, 0) == 0, "bucket saturated: bad token from a new address muted");
    CHECK(xsend(&w, &c, false, CW_GET, 104, TOKEN, 8, NULL, 0) == 1 && n_gets == 4 && rstatus() == 0 &&
          tx_to.ip == c.ip, "valid token from a bucket address served");
    t_now += CTRL_WIRE_LIMIT_US;
    CHECK(xsend(&w, &A, false, CW_GET, 101, bad, 8, NULL, 0) == 1 && rstatus() == 0x08, "the next window answers AUTH again");
}

// While disabled a valid token still learns DISABLED after a bad burst; bad tokens stay silent.
static void test_limiter_disabled(void) {
    CtrlWire w;
    fresh(&w, false, TOKEN);
    t_now = 1000;
    uint8_t bad[8] = { 3 };
    int replies = 0;
    for (int i = 0; i < 20; i++) replies += xsend(&w, &A, false, CW_GET, (uint16_t)i, bad, 8, NULL, 0);
    CHECK(replies == 0, "bad tokens silent while disabled");
    CHECK(xsend(&w, &A, false, CW_GET, 50, TOKEN, 8, NULL, 0) == 1 && rstatus() == 0x09 && n_gets == 0,
          "token holder learns DISABLED after a bad burst");
}

static void test_peer(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    t_now = 5000000;
    notes_pending = 2;
    ctrl_wire_poll(&w, &ops, NULL);
    CHECK(commits == 0, "no peer, no notification");
    CHECK(xsend(&w, &A, false, CW_HELLO, 1, TOKEN, 0, NULL, 0) == 1 && tx[1] == 0xA0 && rstatus() == 0 &&
          peer_on == 1 && w.has_peer, "HELLO registers the peer");
    int before = tx_count;
    ctrl_wire_poll(&w, &ops, NULL);
    CHECK(tx_count == before + 1 && tx[0] == 0xA5 && tx[1] == 0x40 && tx[4] == 8 && tx[5] == 0 && tx_len == 14 &&
          tx[6] == 0x02 && tx_to.ip == A.ip && commits == 1, "one notification per poll, 6-byte header");
    tx_full = true;
    ctrl_wire_poll(&w, &ops, NULL);
    tx_full = false;
    CHECK(commits == 1, "no buffer: kept for the next poll");
    ctrl_wire_poll(&w, &ops, NULL);
    CHECK(commits == 2, "sent once the buffer is free");
    // A new HELLO from another address replaces the peer with a fresh consumer.
    xsend(&w, &B, false, CW_HELLO, 2, TOKEN, 0, NULL, 0);
    CHECK(w.peer.ip == B.ip && peer_on == 1, "most recent HELLO wins");
    t_now += CTRL_WIRE_PEER_US - 1;
    ctrl_wire_poll(&w, &ops, NULL);
    CHECK(w.has_peer, "alive just before 10 s");
    t_now += 1;
    ctrl_wire_poll(&w, &ops, NULL);
    CHECK(!w.has_peer && peer_on == 0, "expires 10 s after its last request");
    // A bad-token HELLO registers nothing.
    uint8_t bad[8] = { 1 };
    xsend(&w, &A, false, CW_HELLO, 3, bad, 0, NULL, 0);
    CHECK(!w.has_peer && peer_on == 0, "bad HELLO ignored");
}

// Random datagrams: never crash, never run anything without the token.
static void test_fuzz(long n) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    srand(7);
    uint8_t d[600];
    for (long i = 0; i < n; i++) {
        uint16_t len = (uint16_t)(rand() % 600);
        for (uint16_t k = 0; k < len; k++) d[k] = (uint8_t)rand();
        if (len > 1 && (i & 1)) d[0] = 0xA5;
        if (len > 12 && (i & 2)) memcpy(d + 4, (i & 4) ? TOKEN : (const uint8_t[8]){ 1 }, 8);
        CtrlAddr x = A;
        x.ip = (uint32_t)rand();
        t_now += (uint32_t)(rand() % 1000);
        bool tok = len >= 12 && memcmp(d + 4, TOKEN, 8) == 0;
        int g = n_gets, s = n_sets;
        ctrl_wire_rx(&w, &ops, NULL, &x, (i % 7) == 0, d, len);
        if (!tok && (n_gets != g || n_sets != s)) {
            CHECK(0, "fuzz: ran without the token");
            break;
        }
        ctrl_wire_poll(&w, &ops, NULL);
    }
    CHECK(1, "fuzz finished");
}

int main(int argc, char **argv) {
    test_parse_and_get();
    test_token();
    test_disabled();
    test_reply_cap();
    test_dedupe_and_busy();
    test_limiter();
    test_limiter_disabled();
    test_peer();
    test_fuzz(argc > 1 ? atol(argv[1]) : 200000);
    return test_summary("ctrl_wire_test");
}
